#!/usr/bin/env python3
"""Wrong-peak loss from the converter's own snapshots: every peak scan (log `scan: P`) and every sweep (telemetry
right before vs right after it) measures, within seconds, how much better another hump is than the operating point.

Snapshot ratio g (1 = on the best known hump):
  scan:  best probe x, when > 1 (the probes sit at other humps, near probes are not counted)
  sweep: P 25..35 s after the sweep start / P 12..2 s before, when the landing Vin is > 5 V from the pre-sweep Vin
         (another hump); else 1 (same hump; the rest is P&O offset and drift)
Interval loss between snapshots A -> B, P0 = power at the snapshot (before its probes):
  B wrong, A right (or A moved):  estimate P0B (gB - 1) dt / 2 (gap growing from 0), bound P0B (gB - 1) dt
  B wrong, A wrong (not moved):   (P0A (gA - 1) + P0B (gB - 1)) / 2 dt for both
Valid interval: >= 90 % of its seconds in MPPT state, >= 90 % clear (flat on the clear-sky shape, see analyze.py),
no reboot, at most 35 min.

  MPLBACKEND=Agg .venv/bin/python3 snapshots.py --log /tmp/shade/mppt_lines.txt --cache /tmp/shade
"""
import argparse
import os
import re
import sys

import numpy as np
import pandas as pd
import pvlib

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze import AM_AZ, PM_AZ, clear_mask, site_from_env  # noqa: E402

RX = re.compile(r"^(\S+ \S+),\d+\s+(\w+): I \((\d+)\) mppt: (.*)$")
SCAN = re.compile(r"scan: P ([\d.]+)->([\d.]+) W at ([\d.]+)V, (\d+) probes, best x([\d.]+) at ([\d.]+)V(.*)")


def parse(path):
    ev = []
    for ln in open(path, errors="replace"):
        m = RX.match(ln.strip())
        if not m:
            continue
        t, dev, up, msg = pd.Timestamp(m[1], tz="UTC"), m[2], int(m[3]), m[4]
        s = SCAN.match(msg)
        if s:
            ev.append(dict(t=t, dev=dev, up=up, kind="scan", p0=float(s[1]), p1=float(s[2]), v0=float(s[3]),
                           nprobe=int(s[4]), x=float(s[5]), vb=float(s[6]), moving=", moving" in s[7],
                           light="light changed" in s[7]))
        elif msg.startswith("Start sweep"):
            ev.append(dict(t=t, dev=dev, up=up, kind="sweep"))
    return pd.DataFrame(ev).drop_duplicates(["t", "dev", "kind"])


def sweep_ratio(tm, t):
    pre = tm.loc[t - pd.Timedelta(seconds=12):t - pd.Timedelta(seconds=2)]
    post = tm.loc[t + pd.Timedelta(seconds=25):t + pd.Timedelta(seconds=35)]
    if len(pre) < 6 or len(post) < 6 or (pre.smax != 4).any() or (post.smin != 4).any():
        return np.nan, np.nan, np.nan, np.nan
    pp, pa, vp, va = pre.P.median(), post.P.median(), pre.Ui.median(), post.Ui.median()
    return pa / pp if pp > 5 else np.nan, vp, va, pp


def run(dev, ev, tm, clear, lat, lon):
    e = ev[ev.dev == dev].sort_values("t").reset_index(drop=True)
    tm = tm.copy()
    tm["clear"] = clear
    tm["mppt"] = (tm.smin == 4) & (tm.smax == 4)
    rows = []
    for i, r in e.iterrows():
        if r.kind == "sweep":
            g, vp, va, pp = sweep_ratio(tm, r.t)
            far = np.isfinite(vp) and abs(va - vp) > 5
            rows.append(dict(t=r.t, up=r.up, kind="sweep", g=(g if far and g > 1 else 1.0) if np.isfinite(g) else np.nan,
                             g_raw=g, v0=vp, vb=va, P0=pp, moved=True))
        else:
            g = r.x if r.x > 1 else 1.0
            rows.append(dict(t=r.t, up=r.up, kind="scan", g=g, g_raw=r.x, v0=r.v0, vb=r.vb, P0=r.p0,
                             moved=bool(r.moving)))
    s = pd.DataFrame(rows)
    out = []
    for k in range(1, len(s)):
        a, b = s.iloc[k - 1], s.iloc[k]
        dt = (b.t - a.t).total_seconds()
        if b.up < a.up or dt > 35 * 60 or dt < 5 or not np.isfinite(b.g) or not np.isfinite(a.g):
            continue
        seg = tm.loc[a.t:b.t]
        if len(seg) < 0.8 * dt:
            continue
        ok = seg.mppt.mean() >= 0.9 and seg.clear.mean() >= 0.9
        P = seg.P[seg.mppt].mean()
        # after a sweep the tracker starts on the sweep's best hump; after a move on the new one
        a_wrong = a.kind == "scan" and not a.moved and a.g > 1
        lb = (b.g - 1) * b.P0 if b.g > 1 else 0.0  # lost power at B [W]
        if a_wrong:
            est = hi = ((a.g - 1) * a.P0 + lb) / 2 * dt / 3600
        else:
            est, hi = lb * dt / 2 / 3600, lb * dt / 3600
        out.append(dict(t0=a.t, t1=b.t, dt=dt, kind_b=b.kind, g_b=b.g, g_raw=b.g_raw, v0=b.v0, vb=b.vb, P=P, ok=ok,
                        L_est=est, L_hi=hi, E=P * dt / 3600))
    iv = pd.DataFrame(out)
    az = pvlib.solarposition.get_solarposition(iv.t1, lat, lon).azimuth.values
    iv["win"] = np.where(az < AM_AZ, "am", np.where(az > PM_AZ, "pm", "mid"))
    iv["day"] = iv.t1.dt.date
    return s, iv


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--log", default="/tmp/shade/mppt_lines.txt")
    ap.add_argument("--cache", default="/tmp/shade")
    ap.add_argument("--out", default=".")
    a = ap.parse_args()
    lat, lon = site_from_env()
    ev = parse(a.log)
    flat_tm = pd.read_pickle(f"{a.cache}/flat_tm.pkl")
    for dev in ("fry", "flat"):
        tm = pd.read_pickle(f"{a.cache}/{dev}_tm.pkl")
        clear = clear_mask(flat_tm, tm.index, lat, lon)
        s, iv = run(dev, ev, tm, clear, lat, lon)
        s.to_csv(f"{a.out}/{dev}_snapshots.csv", index=False)
        iv.to_csv(f"{a.out}/{dev}_intervals.csv", index=False)
        v = iv[iv.ok]
        print(f"\n== {dev}: {len(s)} snapshots, {len(iv)} intervals, {len(v)} valid")
        agg = v.groupby(["day", "win"]).agg(n=("dt", "size"), hours=("dt", lambda x: x.sum() / 3600),
                                            E=("E", "sum"), wrong=("g_b", lambda x: (x > 1).sum()),
                                            L_est=("L_est", "sum"), L_hi=("L_hi", "sum"))
        print(agg.round(2).to_string())
        tot = v.groupby("win").agg(hours=("dt", lambda x: x.sum() / 3600), E=("E", "sum"), L_est=("L_est", "sum"),
                                   L_hi=("L_hi", "sum"), n=("dt", "size"), wrong=("g_b", lambda x: (x > 1).sum()))
        tot["pct_est"] = 100 * tot.L_est / tot.E
        tot["pct_hi"] = 100 * tot.L_hi / tot.E
        print(tot.round(3).to_string())
        big = v[v.L_hi > 0.3].sort_values("L_hi", ascending=False)
        print(big.assign(t0=big.t0.dt.strftime("%m-%d %H:%M:%S"), t1=big.t1.dt.strftime("%H:%M:%S"))
              .drop(columns=["day", "ok"]).round(3).head(40).to_string())


if __name__ == "__main__":
    main()
