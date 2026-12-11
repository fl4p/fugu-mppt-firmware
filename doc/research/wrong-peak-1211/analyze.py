#!/usr/bin/env python3
"""Wrong-peak / off-MPP loss between global sweeps, fry + flat, from the converter's own snapshots.

Inputs (see fetch.py): <cache>/<dev>_tm.pkl (1-s telemetry), <cache>/<dev>_sw.pkl (Influx `sweep` curves),
<cache>/lines.txt (havan console log lines of fry/flat).

Snapshots (each measures, within seconds, how much more power the best known point gives than the operating point):
  sweep: g = mpp_P / Pc(V_pre), Pc = the sweep's own P-V curve at the pre-sweep Vin (median Vin 12..2 s before
         `Start sweep`). Light-normalised: both numbers come from the same ~8 s sweep. r = P_pre / Pc(V_pre) is
         kept as a light-change check. hump = "other" when the curve dips below 0.92 Pc(V_pre) between V_pre and
         mpp_V (P&O cannot climb there), else "same".
  scan:  g = max(best candidate probe x, near probe ratios, 1); moved when the scan moved (candidate or near move).
Interval A -> B (consecutive snapshots of one device): gap power at B is P0_B (g_B - 1).
  A right (sweep, a moving scan, or g_A = 1): estimate = gap * dt / 2 (gap growing from 0), bound = gap * dt
  A wrong and not moved: (gap_A + gap_B) / 2 * dt for both.
Valid interval: >= 90 % of its seconds in MPPT (mppt_state 4, no cv_lim_idx), no reboot, dt <= 35 min.

  MPLBACKEND=Agg .venv/bin/python3 analyze.py --cache /tmp/wp1211 --out /tmp/wp1211/out
"""
import argparse
import os
import re

import numpy as np
import pandas as pd

RX = re.compile(r"^(\S+ \S+),\d+\s+(\w+): I \((\d+)\) mppt: (.*)$")
SCAN = re.compile(r"scan: P ([\d.]+)->([\d.]+) W at ([\d.]+)V, (\d+) probes, best x([\d.]+) at ([\d.]+)V(.*)")
ALL = re.compile(r"([\d.]+)Vx([\d.]+)")
NEAR = re.compile(r"scan near: v0 ([\d.]+) V, -[\d.]+V (x[\d.]+|n/a), \+[\d.]+V (x[\d.]+|n/a), ref ([\d.]+)->([\d.]+) W(.*)")
LAND = re.compile(r"sweep landed ([\d.]+) V ([\d.]+) W, MPP ([\d.]+) V ([\d.]+) W")
RET = re.compile(r"sweep return: landed ([\d.]+) V ([\d.]+) W")
VERD = re.compile(r"sweep (verified|flagged): landed ([\d.]+) W, off by ([+-]?\d+) %")


def parse(path):
    ev = []
    last_scan = {}
    for ln in open(path, errors="replace"):
        m = RX.match(ln.strip())
        if not m:
            continue
        t, dev, up, msg = pd.Timestamp(m[1], tz="UTC"), m[2], int(m[3]), m[4]
        if (s := SCAN.match(msg)):
            d = dict(t=t, dev=dev, up=up, kind="scan", p0=float(s[1]), p1=float(s[2]), v0=float(s[3]),
                     nprobe=int(s[4]), x=float(s[5]), vb=float(s[6]), moving=", moving" in s[7],
                     light="light changed" in s[7], probes=[float(v) for v, _ in ALL.findall(s[7])])
            ev.append(d)
            last_scan[dev] = d
        elif msg.startswith("scan: all"):
            if dev in last_scan and abs((t - last_scan[dev]["t"]).total_seconds()) < 2:
                last_scan[dev]["probes"] = [float(v) for v, _ in ALL.findall(msg)]
        elif (s := NEAR.match(msg)):
            f = lambda z: float(z[1:]) if z.startswith("x") else np.nan
            ev.append(dict(t=t, dev=dev, up=up, kind="near", v0=float(s[1]), xm=f(s[2]), xp=f(s[3]),
                           pa=float(s[4]), p0=float(s[5]), drift="drift" in s[6], nearonly="near only" in s[6],
                           moving="moving" in s[6]))
        elif msg.startswith("Start sweep"):
            ev.append(dict(t=t, dev=dev, up=up, kind="sweep"))
        elif (s := LAND.match(msg)):
            ev.append(dict(t=t, dev=dev, up=up, kind="landed", vl=float(s[1]), pl=float(s[2]), vm=float(s[3]),
                           pm=float(s[4])))
        elif (s := RET.match(msg)):
            ev.append(dict(t=t, dev=dev, up=up, kind="landed", vl=float(s[1]), pl=float(s[2])))
        elif (s := VERD.match(msg)):
            ev.append(dict(t=t, dev=dev, up=up, kind="verdict", verdict=s[1], off=int(s[3])))
    e = pd.DataFrame(ev)
    return e.drop_duplicates(subset=["t", "dev", "kind", "up"])


def humps(V, P, voc):
    """Local maxima of the binned curve, firmware rule (end < 0.92 peak, next > 1.08 low), V < 0.93 voc."""
    o = np.argsort(-V)
    V, P = V[o], pd.Series(P[o]).rolling(3, center=True, min_periods=1).median().values
    out, peak, pv, low, inpk = [], -1, 0, None, True
    for v, p in zip(V, P):
        if v > 0.93 * voc:
            continue
        if inpk:
            if p > peak:
                peak, pv = p, v
            elif p < 0.92 * peak:
                out.append((pv, peak))
                inpk, low = False, p
        else:
            if p < low:
                low = p
            elif p > 1.08 * low:
                inpk, peak, pv = True, p, v
    if inpk and peak > 0:
        out.append((pv, peak))
    return out


def curve_at(V, P, v):
    if not np.isfinite(v) or v < V.min() - 0.5 or v > V.max() + 0.5:
        return np.nan
    o = np.argsort(V)
    return float(np.interp(v, V[o], P[o]))


def other_hump(V, P, v0, vm, hs):
    """True when P&O starting at v0 would meet a local maximum before mpp_V: v0 and mpp_V lie in different
    segments between the curve's valleys (firmware maxima rule), or the path from v0 dips 8 % below its running max."""
    o = np.argsort(V)
    V, P = V[o], P[o]
    pk = sorted(v for v, _ in hs)
    valleys = []
    for a, b in zip(pk[:-1], pk[1:]):
        m = (V > a) & (V < b)
        if m.any():
            valleys.append(V[m][np.argmin(P[m])])
    seg = lambda v: sum(v > x for x in valleys)
    if seg(v0) != seg(vm):
        return True
    path = (V <= max(v0, vm)) & (V >= min(v0, vm))
    pp = P[path] if v0 < vm else P[path][::-1]
    if len(pp) < 2:
        return False
    rm = np.maximum.accumulate(pp)
    return bool((pp < 0.92 * rm).any())


def sweep_snap(tm, sw_curves, t, dev, bias):
    pre = tm.loc[t - pd.Timedelta(seconds=12):t - pd.Timedelta(seconds=2)]
    pre60 = tm.loc[t - pd.Timedelta(seconds=60):t - pd.Timedelta(seconds=2)]
    r = dict(t=t, kind="sweep", ok_pre=False)
    if len(pre) >= 6:
        r.update(ok_pre=bool(pre.mppt.all()) and pre60.mppt.mean() >= 0.95, P0=pre.P.median(),
                 v0=pre.Ui.median(), lim_pre=bool(pre60.lim.any()))
    c = sw_curves[(sw_curves.index > t) & (sw_curves.index < t + pd.Timedelta(seconds=75))]
    if len(c):
        c = c.iloc[0]
        V, P = c.V, c.P
        r.update(curve=True, mpp_V=c.mpp_V, mpp_P=c.mpp_P, land=c.land, flag=c.flag, voc=V.max(),
                 nhump=c.nh, humps=c.hs)
        if r.get("ok_pre"):
            pc = curve_at(V, P, r["v0"])
            r["Pc"] = pc
            if np.isfinite(pc) and pc > 1:
                r["g_raw"] = c.mpp_P / pc
                r["g"] = max(r["g_raw"] / bias, 1.0)
                r["rlight"] = r["P0"] / pc
                far = abs(r["v0"] - c.mpp_V) > 0.15 * c.mpp_V and r["g"] > 1.1
                r["hump"] = "other" if far or other_hump(V, P, r["v0"], c.mpp_V, c.hsa) else "same"
                r["dim"] = c.mpp_P < 50
    return r


def build(dev, ev, tm, sw, bias=1.0):
    tm = tm.copy()
    tm["lim"] = tm.nlim.notna()
    st = tm[["smin", "smax"]].ffill()
    tm["mppt"] = (st.smin == 4) & (st.smax == 4) & ~tm.lim
    curves = []
    for t0, g in sw.groupby("t0"):
        h = g[g.i == 0].iloc[0]
        V, P = g.V.values.astype(float), g.P.values.astype(float)
        hs = humps(V, P, V.max())
        sig = [x for x in hs if x[1] >= 0.3 * h.mpp_P]
        curves.append(dict(t=pd.Timestamp(t0, unit="ms", tz="UTC"), V=V, P=P, mpp_V=h.mpp_V, mpp_P=h.mpp_P,
                           land=h.land, flag=h.flag, nh=len(sig), hs=sig, hsa=hs))
    cv = pd.DataFrame(curves).set_index("t").sort_index()
    e = ev[ev.dev == dev].sort_values("t").reset_index(drop=True)
    snaps = []
    pending_near = None
    for _, r in e.iterrows():
        if r.kind == "near":
            pending_near = r
            continue
        if r.kind == "sweep":
            s = sweep_snap(tm, cv, r.t, dev, bias)
            s["up"] = r.up
            s["moved"] = True
            snaps.append(s)
        elif r.kind == "scan":
            gn, nmove, nside = 1.0, False, None
            if pending_near is not None and 0 <= (r.t - pending_near.t).total_seconds() < 20:
                pn = pending_near
                xs = [x for x in (pn.xm, pn.xp) if np.isfinite(x)]
                if xs and not pn.drift:
                    gn = max(max(xs), 1.0)
                nmove = bool(pn.moving)
            gc = r.x if r.nprobe > 0 else 0
            g = max(gc, gn, 1.0)
            snaps.append(dict(t=r.t, up=r.up, kind="scan", P0=r.p0, v0=r.v0, g=g, g_cand=gc, g_near=gn,
                              moved=bool(r.moving or nmove), cand_move=bool(r.moving), near_move=nmove,
                              vb=r.vb, light=r.light, probes=r.probes if isinstance(r.probes, list) else [],
                              nprobe=r.nprobe))
            pending_near = None
    for _, r in e[(e.kind == "near") & e.nearonly].iterrows():
        xs = [x for x in (r.xm, r.xp) if np.isfinite(x)]
        g = max(max(xs), 1.0) if xs and not r.drift else 1.0
        snaps.append(dict(t=r.t, up=r.up, kind="near", P0=r.p0, v0=r.v0, g=g, g_cand=0, g_near=g,
                          moved=bool(r.moving), cand_move=False, near_move=bool(r.moving), probes=[], nprobe=0))
    s = pd.DataFrame(snaps).sort_values("t").reset_index(drop=True)
    return s, tm, cv


def intervals(s, tm):
    out = []
    for k in range(1, len(s)):
        a, b = s.iloc[k - 1], s.iloc[k]
        dt = (b.t - a.t).total_seconds()
        gb, ga = b.get("g"), a.get("g")
        if b.up < a.up or dt > 35 * 60 or dt < 5:
            continue
        seg = tm.loc[a.t:b.t]
        if len(seg) < 0.8 * dt:
            continue
        mfrac = seg.mppt.mean()
        ok = mfrac >= 0.9 and np.isfinite(gb if gb is not None else np.nan)
        gb = gb if (gb is not None and np.isfinite(gb)) else np.nan
        ga = ga if (ga is not None and np.isfinite(ga)) else 1.0
        lb = (gb - 1) * b.P0 if gb > 1 else 0.0
        a_wrong = a.kind != "sweep" and not a.moved and ga > 1
        if a_wrong:
            est = hi = ((ga - 1) * a.P0 + lb) / 2 * dt / 3600
        else:
            est, hi = lb * dt / 2 / 3600, lb * dt / 3600
        sc = s.iloc[k - 1:k + 1]
        out.append(dict(t0=a.t, t1=b.t, dt=dt, kind_a=a.kind, kind_b=b.kind, g_b=gb, P0_b=b.P0, v0_b=b.v0,
                        mpp_V=b.get("mpp_V", np.nan), hump=b.get("hump", None), rlight=b.get("rlight", np.nan),
                        cand_move=b.get("cand_move", False), near_move=b.get("near_move", False),
                        g_cand=b.get("g_cand", np.nan), g_near=b.get("g_near", np.nan), vb=b.get("vb", np.nan),
                        mfrac=mfrac, lim_s=int(seg.lim.sum()), ok=bool(ok), a_wrong=a_wrong,
                        L_est=est if ok else 0.0, L_hi=hi if ok else 0.0,
                        E=seg.P.sum() / 3600, E_mppt=seg.P[seg.mppt].sum() / 3600,
                        Pmin=seg.P.min(), Pmax=seg.P.max()))
    return pd.DataFrame(out)


def classify(iv, s, dev):
    """Mechanism of each lossy interval."""
    mech = []
    for _, r in iv.iterrows():
        if r.L_hi <= 0:
            mech.append("")
            continue
        if r.kind_b == "sweep":
            if r.hump == "other":
                # scans since the previous sweep: did any probe land within 10 % of mpp_V? (lower probes sit at 0.97 m s)
                prev = s[(s.kind == "sweep") & (s.t < r.t1)]
                tp = prev.t.max() if len(prev) else r.t0
                sc = s[(s.t > tp) & (s.t < r.t1) & (s.kind == "scan")]
                near = [(abs(v - r.mpp_V), v) for p in sc.probes for v in p]
                probed = any(d < 0.10 * r.mpp_V for d, _ in near)
                if r.lim_s > 0.05 * r["dt"]:
                    m = "other hump, limiter in interval"
                elif not len(sc):
                    m = "other hump, no scan since last sweep"
                elif not probed:
                    m = "other hump, scans never probed it (grid/floor gap)"
                else:
                    m = "other hump, probed but not better then (grew)"
            else:
                m = "same hump, off MPP" + (" (limiter in interval)" if r.lim_s > 0.05 * r["dt"] else "")
        else:
            if r.g_cand >= r.g_near and r.g_cand > 1:
                m = "other hump, found by scan" + (" (moved)" if r.cand_move else " (not moved)")
            else:
                m = "same hump, near probe" + (" (moved)" if r.near_move else " (not moved)")
        mech.append(m)
    iv["mech"] = mech
    return iv


def episodes(iv):
    """Merge consecutive lossy valid intervals into episodes."""
    eps, cur = [], None
    for _, r in iv.iterrows():
        lossy = r.ok and r.L_hi > 0
        if lossy and cur is not None and r.t0 == cur["t1"]:
            cur["t1"] = r.t1
            cur["L_est"] += r.L_est
            cur["L_hi"] += r.L_hi
            cur["E"] += r.E
            cur["rows"].append(r)
            cur["g_max"] = max(cur["g_max"], r.g_b)
        elif lossy:
            if cur:
                eps.append(cur)
            cur = dict(t0=r.t0, t1=r.t1, L_est=r.L_est, L_hi=r.L_hi, E=r.E, rows=[r], g_max=r.g_b)
        else:
            if cur:
                eps.append(cur)
            cur = None
    if cur:
        eps.append(cur)
    return eps


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cache", default="/tmp/wp1211")
    ap.add_argument("--out", default="/tmp/wp1211/out")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    ev = parse(f"{a.cache}/lines.txt")
    ev = ev[ev.t >= pd.Timestamp("2026-12-01", tz="UTC")]
    for dev in ("fry", "flat"):
        tm = pd.read_pickle(f"{a.cache}/{dev}_tm.pkl")
        sw = pd.read_pickle(f"{a.cache}/{dev}_sw.pkl")
        s, tm, cv = build(dev, ev, tm, sw)
        x = s[(s.kind == "sweep") & s.g_raw.notna()]
        bias = x.g_raw[(x.v0 - x.mpp_V).abs() < 1.5].median()
        s, tm, cv = build(dev, ev, pd.read_pickle(f"{a.cache}/{dev}_tm.pkl"), sw, bias)
        print(dev, "curve bias (median g_raw at |V_pre - mpp_V| < 1.5 V)", round(bias, 4))
        iv = classify(intervals(s, tm), s, dev)
        s.drop(columns=[c for c in ("humps",) if c in s]).to_pickle(f"{a.out}/{dev}_snaps.pkl")
        s.to_csv(f"{a.out}/{dev}_snaps.csv", index=False)
        iv.to_csv(f"{a.out}/{dev}_intervals.csv", index=False)
        iv.to_pickle(f"{a.out}/{dev}_intervals.pkl")
        cv.to_pickle(f"{a.out}/{dev}_curves.pkl")
        tm[["P", "Ui", "Uo", "mppt", "lim"]].to_pickle(f"{a.out}/{dev}_tm2.pkl")
        print(f"== {dev}: {len(s)} snapshots ({(s.kind == 'sweep').sum()} sweeps, {(s.kind == 'scan').sum()} scans, "
              f"{(s.kind == 'near').sum()} near-only), {len(iv)} intervals, {iv.ok.sum()} valid, "
              f"{iv.dt[iv.ok].sum() / 3600:.1f} h valid")


if __name__ == "__main__":
    main()
