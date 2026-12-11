#!/usr/bin/env python3
"""Top episodes after the extended onset (report.py x): Vin and P paths, flat's P as a light reference for fry.
  .venv/bin/python3 top.py --out /tmp/wp1211/out
"""
import argparse
import os
import sys

import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze import episodes  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/tmp/wp1211/out")
    ap.add_argument("-n", type=int, default=12)
    a = ap.parse_args()
    tms = {d: pd.read_pickle(f"{a.out}/{d}_tm2.pkl") for d in ("fry", "flat")}
    allep = []
    for d in ("fry", "flat"):
        iv = pd.read_pickle(f"{a.out}/{d}_intervals_x.pkl")
        s = pd.read_pickle(f"{a.out}/{d}_snaps.pkl")
        iv["L_est"], iv["L_hi"] = iv.L_est_x, iv.L_hi_x
        for e in episodes(iv):
            rows = pd.DataFrame(e["rows"])
            t0 = e["t0"]
            if rows.mech.str.contains("never probed|no scan since").any():
                prev = s[(s.kind == "sweep") & (s.t < e["t1"])]
                t0 = min(t0, prev.t.max())
            last = rows.iloc[-1]
            e.update(dev=d, t0x=t0, mech="; ".join(dict.fromkeys(rows.mech)), kinds=",".join(rows.kind_b),
                     g_end=last.g_b, P0=last.P0_b, best=last.mpp_V if last.kind_b == "sweep" else last.vb,
                     lim=rows.lim_s.sum())
            allep.append(e)
    df = pd.DataFrame(allep).drop(columns=["rows"]).sort_values("L_est", ascending=False)
    df.to_csv(f"{a.out}/episodes_x.csv", index=False)
    for dev in ("fry", "flat"):
        x = df[df.dev == dev]
        print(f"{dev}: {len(x)} episodes, est {x.L_est.sum():.1f} Wh, bound {x.L_hi.sum():.1f} Wh; top-5 share "
              f"est {100 * x.L_est.head(5).sum() / x.L_est.sum():.0f} %, bound "
              f"{100 * x.sort_values('L_hi', ascending=False).L_hi.head(5).sum() / x.L_hi.sum():.0f} %")
    for _, e in df.head(a.n).iterrows():
        tm = tms[e.dev].loc[e.t0x:e.t1]
        ref = tms["flat"].loc[e.t0x:e.t1]
        print(f"\n{e.dev} {e.t0x:%m-%d %H:%M}-{e.t1:%H:%M} UTC  est {e.L_est:.1f} Wh, bound {e.L_hi:.1f}; end gap "
              f"x{e.g_end:.2f} at {e.P0:.0f} W, best {e.best:.1f} V, limiter {e.lim} s  [{e.kinds}]\n   {e.mech}")
        print("   Vin/3min:", " ".join(f"{z:.0f}" for z in tm.Ui.resample("180s").median().dropna()))
        print("   P  /3min:", " ".join(f"{z:.0f}" for z in tm.P.resample("180s").median().dropna()))
        if e.dev == "fry":
            print("   flat P  :", " ".join(f"{z:.0f}" for z in ref.P.resample("180s").median().dropna()))


if __name__ == "__main__":
    main()
