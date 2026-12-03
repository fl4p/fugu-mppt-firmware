#!/usr/bin/env python3
"""Yield levers for fry/flat: loss breakdown (potential vs actual) and tilt study on a satellite year.

  .venv/bin/python3 doc/research/pv-orientation/yield_analysis.py
"""
import os
import sys

os.environ.setdefault("MPLBACKEND", "Agg")
import numpy as np
import pandas as pd

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", "..", ".."))
sys.path.insert(0, os.path.join(ROOT, "etc"))
import pv_orientation as P  # noqa: E402

# seamless-satellite fits, doc/research/pv-orientation/fit.json
FIT = {"flat": dict(k=0.7085, tilt=79.1, az=180.7, win=(0.0, 231.0)),
       "fry": dict(k=0.6369, tilt=90.0, az=179.2, win=(139.0, 210.0))}
SINCE, UNTIL = pd.Timestamp("2026-11-01", tz="UTC"), pd.Timestamp("2026-12-02 18:00", tz="UTC")


def fetch(cl, dev):
    rows = []
    for day in pd.date_range(SINCE, UNTIL, freq="D"):
        a, b = day + pd.Timedelta(hours=6), min(day + pd.Timedelta(hours=19), UNTIL)
        q = (f"SELECT mean(P) AS P, min(mppt_state) AS smin, max(mppt_state) AS smax FROM mppt "
             f"WHERE device='{dev}' AND time >= '{a.isoformat()}' AND time < '{b.isoformat()}' "
             f"GROUP BY time(5m) fill(none)")
        rows += list(cl.query(q, epoch="s").get_points())
    df = pd.DataFrame(rows)
    df.index = pd.to_datetime(df.pop("time"), unit="s", utc=True) + pd.Timedelta(minutes=2.5)
    return df


def losses(cl, lat, lon, irr):
    out = {}
    for dev, f in FIT.items():
        df = fetch(cl, dev)
        sky = P.Sky(lat, lon, 50, df.index, irr=irr, min_kt=0.0)
        pot = f["k"] * sky.poa(f["tilt"], f["az"])
        pot = np.where(np.isfinite(pot) & (sky.elev > 0), pot, 0.0)
        act = df.P.clip(lower=0).fillna(0).values
        saz = np.degrees(sky.saz)
        limited = (df.smin.fillna(0).values < 4) & (df.smin.fillna(-1).values >= 1)  # CV/CC/CP
        off = df.smin.isna().values | (df.smin.fillna(0).values == 0)
        shaded = (saz < f["win"][0]) | (saz > f["win"][1])
        gap = np.maximum(pot - act, 0)
        h = 5 / 60
        d = pd.DataFrame({"pot": pot * h, "act": act * h,
                          "curtailed": np.where(limited, gap, 0) * h,
                          "shaded": np.where(~limited & ~off & shaded, gap, 0) * h,
                          "off": np.where(off & ~limited, gap, 0) * h,
                          "other": np.where(~limited & ~off & ~shaded, gap, 0) * h}, index=df.index)
        out[dev] = d.resample("1D").sum() / 1000  # kWh
    return out


def tilt_study(lat, lon, model="eumetsat_sarah3", a="2025-01-01", b="2025-12-31"):
    yr = P.fetch_irr(lat, lon, pd.Timestamp(a, tz="UTC"), pd.Timestamp(b, tz="UTC"), model)
    t = pd.date_range(yr.index.min() - pd.Timedelta(hours=1), yr.index.max(), freq="10min")
    t = t[(t.hour >= 5) & (t.hour <= 20)]
    sky = P.Sky(lat, lon, 50, t, irr=yr, min_kt=0.0)
    sky.dni, sky.dhi, sky.ghi = (np.nan_to_num(x) for x in (sky.dni, sky.dhi, sky.ghi))
    rows = {}
    for tilt in (0, 15, 25, 30, 35, 40, 50, 60, 70, 80, 90):
        e = pd.Series(np.nan_to_num(sky.poa(tilt, 180.0)) * (10 / 60) / 1000, index=t)  # kWh/m2
        m = e.resample("MS").sum()
        rows[tilt] = dict(year=e.sum(), nov_jan=m[m.index.month.isin([11, 12, 1])].mean(),
                          worst_month=m.min(), mar=m[m.index.month == 3].sum(), jun=m[m.index.month == 6].sum())
    return pd.DataFrame(rows).T, yr.index.min(), yr.index.max()


def main():
    lat, lon = P.site_from_env()
    cl = P.client()
    irr = P.fetch_irr(lat, lon, SINCE, UNTIL, "satellite_radiation_seamless")
    for dev, d in losses(cl, lat, lon, irr).items():
        tot = d.sum()
        print(f"\n{dev}  {SINCE.date()}..{UNTIL.date()}  kWh: potential {tot.pot:.1f}, actual {tot.act:.1f} "
              f"({100 * tot.act / tot.pot:.0f} %)")
        for c in ("curtailed", "shaded", "off", "other"):
            print(f"  {c:10s} {tot[c]:6.1f} kWh  ({100 * tot[c] / tot.pot:4.1f} % of potential)")
        print("  per day kWh (pot / act / curtailed / shaded):")
        print("   " + "  ".join(f"{i.strftime('%m-%d')} {r.pot:.1f}/{r.act:.1f}/{r.curtailed:.1f}/{r.shaded:.1f}"
                                for i, r in d.iterrows()))
    ts, a, b = tilt_study(lat, lon)
    print(f"\nsouth-facing POA, SARAH3 year {a.date()}..{b.date()} (kWh/m2):")
    print(ts.round(1).to_string())


if __name__ == "__main__":
    main()
