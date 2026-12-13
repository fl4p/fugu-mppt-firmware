#!/usr/bin/env python3
"""One day's morning wrong-peak check, fry + flat: floor-probe outcomes and loss between sweeps (analyze.py method).

  .venv/bin/python3 doc/research/wrong-peak-1211/daily.py --date 2026-12-14 [--from 6 --to 11] [--log FILE]

Without --log, the day's lines come from the havan console log (all rotations) over `ssh havan-ts`.
VERDICT per device:
  WRONG-PEAK  an other-hump episode in the window with >= --min-wh estimated loss (exit 1)
  FLOOR-MOVE  a scan moved to its floor probe ('F'): the 1672 fix acted
  NO-TEST     sweeps and scans ran, no other-hump loss: the morning did not exercise the fix
  UNVERIFIED  no telemetry, no sweep with a curve, or no scan in the window (exit 2)
"""
import argparse
import os
import re
import subprocess
import sys

import numpy as np
import pandas as pd

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
import analyze  # noqa: E402
import fetch  # noqa: E402

FLOOR = re.compile(r"^(\S+ \S+),\d+\s+(\w+): I \((\d+)\) mppt: scan: floor ([\d.]+)V, share ([\d.]+)V, m0 (\d+), m1\.\. (\S+)")
BIAS = {"fry": 1.0014, "flat": 1.0128}  # 12-01..12-11 study, used when the day has < 3 same-hump sweeps


def day_lines(date, log):
    if log:
        src = open(log, errors="replace").read().splitlines()
    else:
        r = subprocess.run(["ssh", "-o", "ConnectTimeout=20", "havan-ts",
                            f"grep -h -a '^{date} ' ~/pv/fugu_console.log ~/pv/fugu_console.log.[0-9] ~/pv/fugu_console.log.[0-9][0-9]"],
                           capture_output=True, text=True, errors="replace", timeout=300)
        if r.returncode not in (0, 1):
            sys.exit(f"UNVERIFIED: havan log read failed (ssh rc {r.returncode}): {r.stderr.strip()[:200]}")
        src = r.stdout.splitlines()
    return sorted({ln for ln in src if ln.startswith(date) and " mppt: " in ln})


def floor_scans(lines, dev, ev, a, b):
    """Each `scan: floor` line of dev in [a, b) with the verdict that follows it (within 15 s)."""
    sc = ev[(ev.dev == dev) & (ev.kind == "scan")].sort_values("t")
    out = []
    for ln in lines:
        m = FLOOR.match(ln)
        if not m or m[2] != dev:
            continue
        t = pd.Timestamp(m[1], tz="UTC")
        if not a <= t < b:
            continue
        fl, mask = float(m[4]), m[7]
        r = dict(t=t, floor=fl, mask=mask, F="F" in mask, xF=np.nan, moved_F=False, verdict=False)
        nx = sc[(sc.t >= t) & (sc.t < t + pd.Timedelta(seconds=15))]
        if len(nx):
            v = nx.iloc[0]
            r["verdict"] = True
            if r["F"]:
                # probe ratios are on the `scan: all` line; the floor probe is the one at the floor voltage
                lm = [x for x in lines if x.startswith(str(v.t)[:19]) and f" {dev}: " in x and "scan: all" in x]
                pr = analyze.ALL.findall(lm[0]) if lm else []
                xs = [float(x) for vv, x in pr if abs(float(vv) - fl) < 0.15]
                if xs:
                    r["xF"] = xs[0]
                r["moved_F"] = bool(v.moving) and abs(v.vb - fl) < 0.15
        out.append(r)
    return pd.DataFrame(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--date", required=True)
    ap.add_argument("--from", dest="h0", type=float, default=6)
    ap.add_argument("--to", dest="h1", type=float, default=11)
    ap.add_argument("--min-wh", type=float, default=1.0)
    ap.add_argument("--log", help="console log file instead of havan")
    o = ap.parse_args()
    day = pd.Timestamp(o.date, tz="UTC")
    a, b = day + pd.Timedelta(hours=o.h0), day + pd.Timedelta(hours=o.h1)
    lines = day_lines(o.date, o.log)
    tmp = f"/tmp/wp-daily-{o.date}-{os.getpid()}.txt"
    with open(tmp, "w") as f:
        f.write("\n".join(lines) + "\n")
    ev = analyze.parse(tmp)
    os.unlink(tmp)
    cl = fetch.client()
    rc = 0
    print(f"morning wrong-peak check {o.date} {a:%H:%M}-{b:%H:%M} UTC")
    for dev in ("fry", "flat"):
        tm = fetch.fetch_tm(cl, dev, day)
        sw = fetch.fetch_sw(cl, dev, day, day + pd.Timedelta(days=1))
        fs = floor_scans(lines, dev, ev, a, b) if len(ev) else pd.DataFrame()
        nF = int(fs.F.sum()) if len(fs) else 0
        xF = fs.xF.max() if nF else np.nan
        nmove = int(fs.moved_F.sum()) if len(fs) else 0
        nsc = int(((ev.dev == dev) & (ev.kind == "scan") & (ev.t >= a) & (ev.t < b)).sum()) if len(ev) else 0
        head = (f"{dev}: {nsc} scans, {len(fs)} floor lines, {nF} with floor probe 'F' (best x{xF:.3f})" if nF
                else f"{dev}: {nsc} scans, {len(fs)} floor lines, no floor probe")
        if tm.empty or sw.empty or not len(ev) or not len(ev[ev.dev == dev]):
            print(f"{head}\n  VERDICT UNVERIFIED: telemetry rows {len(tm)}, sweep points {len(sw)}, "
                  f"log events {len(ev[ev.dev == dev]) if len(ev) else 0}")
            rc = max(rc, 2)
            continue
        s, tm2, _ = analyze.build(dev, ev, tm, sw)
        x = s[(s.kind == "sweep") & s.g_raw.notna()] if "g_raw" in s else s[:0]
        same = x.g_raw[(x.v0 - x.mpp_V).abs() < 1.5]
        bias = same.median() if len(same) >= 3 else BIAS[dev]
        s, tm2, _ = analyze.build(dev, ev, tm, sw, bias)
        iv = analyze.classify(analyze.intervals(s, tm2), s, dev)
        win = iv[(iv.t1 > a) & (iv.t0 < b)] if len(iv) else iv
        sws = s[(s.kind == "sweep") & (s.t >= a) & (s.t < b)]
        nsw_curve = int((sws.get("curve") == True).sum()) if "curve" in sws else 0  # noqa: E712
        L = win.L_est.sum() if len(win) else 0.0
        oh = win[win.mech.str.startswith("other hump")] if len(win) else win
        Loh = oh.L_est.sum() if len(oh) else 0.0
        E = tm2.loc[a:b].P.sum() / 3600
        print(f"{head}, {nmove} moved to it")
        print(f"  {len(sws)} sweeps ({nsw_curve} with curve), yield {E:.0f} Wh, loss est {L:.1f} Wh, "
              f"other hump {Loh:.1f} Wh, valid {win.dt[win.ok].sum() / 3600 if len(win) else 0:.1f} h")
        for _, r in oh.iterrows():
            print(f"    {r.t0:%H:%M}-{r.t1:%H:%M} at {r.v0_b:.1f} V, sweep MPP {r.mpp_V:.1f} V, g {r.g_b:.3f}, "
                  f"{r.L_est:.1f} Wh: {r.mech}")
        for _, r in fs[fs.moved_F].iterrows() if len(fs) else []:
            print(f"    floor move {r.t:%H:%M:%S} to {r.floor:.1f} V x{r.xF:.3f}")
        if not nsc or nsw_curve == 0:
            v = "UNVERIFIED"
            rc = max(rc, 2)
        elif Loh >= o.min_wh:
            v = "WRONG-PEAK"
            rc = max(rc, 1)
        elif nmove:
            v = "FLOOR-MOVE"
        else:
            v = "NO-TEST"
        print(f"  VERDICT {v}")
    sys.exit(rc)


if __name__ == "__main__":
    main()
