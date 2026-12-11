#!/usr/bin/env python3
"""1-s telemetry (P, Ui, Uo, mppt_state, cv_lim_idx) and sweep curves for fry/flat -> pickles.

  .venv/bin/python3 fetch.py --since 2026-12-01 --until 2026-12-12 --out /tmp/wp1211
"""
import argparse, os, sys
import pandas as pd
MAIN = "/Users/fab/dev/pv/fugu-mppt-firmware"
sys.path.insert(0, os.path.join(MAIN, "etc"))
from pv_orientation import client  # noqa: E402


def fetch_tm(cl, dev, day):
    a, b = day + pd.Timedelta(hours=6), day + pd.Timedelta(hours=18)
    q = (f"SELECT mean(P) AS P, mean(Ui) AS Ui, mean(Uo) AS Uo, min(mppt_state) AS smin, max(mppt_state) AS smax, "
         f"min(cv_lim_idx) AS lmin, count(cv_lim_idx) AS nlim, count(P) AS n FROM mppt WHERE device='{dev}' "
         f"AND time >= '{a.isoformat()}' AND time < '{b.isoformat()}' GROUP BY time(1s) fill(none)")
    df = pd.DataFrame(cl.query(q, epoch="s").get_points())
    if df.empty:
        return df
    df.index = pd.to_datetime(df.pop("time"), unit="s", utc=True)
    return df


def fetch_sw(cl, dev, a, b):
    q = (f"SELECT i, V, P, mpp_V, mpp_P, n, flag, land FROM sweep WHERE device='{dev}' "
         f"AND time >= '{a.isoformat()}' AND time < '{b.isoformat()}'")
    df = pd.DataFrame(cl.query(q, epoch="ms").get_points())
    if not df.empty:
        df["t0"] = df.time - df.i
    return df


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--since", default="2026-12-01")
    ap.add_argument("--until", default="2026-12-12")
    ap.add_argument("--out", default="/tmp/wp1211")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    cl = client()
    s, u = pd.Timestamp(a.since, tz="UTC"), pd.Timestamp(a.until, tz="UTC")
    for dev in ("fry", "flat"):
        tm = pd.concat([fetch_tm(cl, dev, d) for d in pd.date_range(s, u - pd.Timedelta(days=1), freq="D")])
        tm.to_pickle(f"{a.out}/{dev}_tm.pkl")
        sw = fetch_sw(cl, dev, s, u)
        sw.to_pickle(f"{a.out}/{dev}_sw.pkl")
        print(dev, len(tm), "tm rows,", sw.t0.nunique() if len(sw) else 0, "sweeps", flush=True)


if __name__ == "__main__":
    main()
