#!/usr/bin/env python3
"""Wrong-local-peak time and energy for fry/flat from 1-s telemetry and the bracketing sweep curves.

Each sweep curve (P vs V) is split into humps: peaks of prominence >= PROM x its MPP power on a 0.5 V grid, the
basin of each reaching to the lowest point between neighbouring peaks. For a tracking second, r = MPP power / peak
power of the hump that holds the (5-s median) Vin, on the sweep before (r_a) and after (r_b). The second is on a
wrong peak when r_b > 1 + THR (the hump it sits on is not the global one at the next sweep).

  lost energy, estimate: P (r_t - 1), r_t linear in time from r_a to r_b (crossover time unknown)
  lower bound:            P (min(r_a, r_b) - 1) where both sweeps agree (both > 1 + THR)
  upper bound:            P (r_b - 1)

Only seconds in MPPT state (no CV/CC, no limiter), outside sweeps (+-40 s), in clear sky (flat's 1-min power on the
clear-sky shape, see clear_mask), with both bracketing sweeps unflagged, full range and at most 40 min apart.

  MPLBACKEND=Agg .venv/bin/python3 analyze.py --cache /tmp/shade --out .
"""
import argparse
import os
import sys

os.environ.setdefault("MPLBACKEND", "Agg")
import numpy as np
import pandas as pd
import pvlib
from scipy.signal import find_peaks

MAIN = "/Users/fab/dev/pv/fugu-mppt-firmware"
sys.path.insert(0, os.path.join(MAIN, "etc"))
from pv_orientation import site_from_env  # noqa: E402

PROM, THR = 0.05, 0.03
FLAT_TILT, FLAT_AZ, FLAT_SHADE_AZ = 79.0, 181.0, 232.0
AM_AZ, PM_AZ = 136.0, 211.0  # fry shade: sun azimuth below / above


def humps(V, P):
    """(grid, peak power of the hump per grid point, MPP power, MPP V, peaks [(V, P)])"""
    o = np.argsort(V)
    V, P = V[o], P[o]
    g = np.arange(np.ceil(V[0] * 2) / 2, V[-1], 0.5)
    y = np.interp(g, V, P)
    y = pd.Series(y).rolling(3, center=True, min_periods=1).median().values
    pm = y.max()
    pk, _ = find_peaks(np.r_[0, y, 0], prominence=PROM * pm)
    pk = pk - 1
    if not len(pk):
        pk = np.array([int(np.argmax(y))])
    loc = np.empty_like(y)
    bounds = [0] + [pk[i] + int(np.argmin(y[pk[i]:pk[i + 1] + 1])) for i in range(len(pk) - 1)] + [len(y)]
    for i, p in enumerate(pk):
        loc[bounds[i]:bounds[i + 1]] = y[p]
    return g, loc, pm, g[int(np.argmax(y))], [(g[p], y[p]) for p in pk]


def load_sweeps(sw):
    out = []
    for t0, s in sw.groupby("t0"):
        s = s.dropna(subset=["V", "P"]).sort_values("i")
        if len(s) < 20:
            continue
        p0 = s.iloc[0]
        V, P = s.V.values.astype(float), s.P.values.astype(float)
        ok = V.min() < 0.6 * V.max() and P.max() > 20 and (p0.flag in ("", None) or pd.isna(p0.flag))
        g, loc, pm, vm, pks = humps(V, P)
        t_end = pd.Timestamp(t0 + s.i.max(), unit="ms", tz="UTC")
        out.append(dict(t=pd.Timestamp(t0, unit="ms", tz="UTC"), t_end=t_end, ok=bool(ok and p0.flag != "light"),
                        flag=p0.flag, g=g, loc=loc, pm=pm, vm=vm, npk=len(pks),
                        pks=";".join(f"{v:.0f}V/{p:.0f}W" for v, p in pks)))
    return out


def r_of(sw, v):
    r = sw["pm"] / np.interp(v, sw["g"], sw["loc"], left=np.nan, right=np.nan)
    return np.where(np.isfinite(r), r, 1.0)


def clear_mask(flat_tm, idx, lat, lon, tol=0.05, win=11):
    """1-min flat power over its clear-sky plane-of-array irradiance (Ineichen, Perez-free isotropic sky) is
    steady: every minute in a +-5 min window within tol of the window's linear trend, flat tracking (state 4)."""
    m = flat_tm.resample("1min").agg({"P": "median", "smin": "min", "smax": "max"})
    loc = pvlib.location.Location(lat, lon)
    cs = loc.get_clearsky(m.index, model="ineichen")
    sp = loc.get_solarposition(m.index)
    # flat's plane from doc/research/pv-orientation/fit.json (mpp fit)
    poa = pvlib.irradiance.get_total_irradiance(FLAT_TILT, FLAT_AZ, sp.apparent_zenith, sp.azimuth, cs.dni, cs.ghi,
                                                cs.dhi).poa_global
    ok = (m.smin >= 4) & (sp.apparent_elevation > 5)  # 5: a sweep or scan in that minute, the median skips it
    x = (m.P / poa.where(poa > 50)).where(ok)

    def steady(a):
        t = np.arange(len(a))
        k = np.isfinite(a)
        if k.sum() < len(a) - 2:  # up to 2 minutes limited (CV) or missing
            return 0.0
        c = np.polyfit(t[k], a[k], 1)
        return float(np.max(np.abs(a[k] / np.polyval(c, t[k]) - 1)) < tol)

    st = x.rolling(win, center=True, min_periods=1).apply(steady, raw=True).fillna(0)
    # level: not uniformly overcast (smooth but dim): ratio >= 0.75 x that day's 90th percentile
    lvl = x >= 0.75 * x.groupby(x.index.date).transform(lambda s: s.quantile(0.9))
    c = ((st > 0) & lvl).astype(float)
    # flat's own dusk shade (sun azimuth > FLAT_SHADE_AZ) breaks its power shape: those minutes take the clear status
    # of the 30 min before that shade starts
    late = sp.azimuth > FLAT_SHADE_AZ
    for d in np.unique(m.index.date):
        day = m.index.date == d
        lt = day & late.values
        if lt.any():
            t1 = m.index[lt][0]
            pre = c[(m.index >= t1 - pd.Timedelta(minutes=30)) & (m.index < t1)]
            c[lt] = float(len(pre) > 20 and pre.mean() >= 0.9)
    return c.reindex(idx.floor("1min")).to_numpy(dtype=float, na_value=0) > 0


def analyse(dev, tm, sws, clear, az):
    tm = tm.copy()
    tm["vin"] = tm.Ui.rolling(5, center=True, min_periods=1).median()
    tm["clear"] = clear
    tm["az"] = az
    track = (tm.smin == 4) & (tm.smax == 4) & (tm.n >= 20)  # cv_lim_idx is set in state 4 too: not a filter
    in_sw = np.zeros(len(tm), bool)
    ti = tm.index.values
    for s in sws:
        in_sw |= (ti >= (s["t"] - pd.Timedelta(seconds=5)).to_datetime64()) & (
                ti <= (s["t_end"] + pd.Timedelta(seconds=40)).to_datetime64())
    tm["valid"] = track & ~in_sw & tm.clear
    tm["ra"] = np.nan
    tm["rb"] = np.nan
    tm["w"] = np.nan
    tm["pair"] = -1
    for k in range(len(sws) - 1):
        a, b = sws[k], sws[k + 1]
        if not (a["ok"] and b["ok"]) or b["t"] - a["t_end"] > pd.Timedelta(minutes=40):
            continue
        sel = (ti > a["t_end"].to_datetime64()) & (ti < b["t"].to_datetime64())
        if not sel.any():
            continue
        v = tm.vin.values[sel]
        tm.loc[sel, "ra"] = r_of(a, v)
        tm.loc[sel, "rb"] = r_of(b, v)
        tt = (ti[sel] - a["t_end"].to_datetime64()) / (b["t"] - a["t_end"]).to_timedelta64()
        tm.loc[sel, "w"] = tt
        tm.loc[sel, "pair"] = k
    v = tm.valid & tm.ra.notna()
    r_est = (1 - tm.w) * tm.ra + tm.w * tm.rb
    both = (tm.ra > 1 + THR) & (tm.rb > 1 + THR)
    tm["wrong"] = v & (tm.rb > 1 + THR)
    tm["L_est"] = np.where(v & (r_est > 1 + THR), tm.P * (r_est - 1), 0.0) / 3600
    tm["L_lo"] = np.where(v & both, tm.P * (np.minimum(tm.ra, tm.rb) - 1), 0.0) / 3600
    tm["L_hi"] = np.where(tm.wrong, tm.P * (tm.rb - 1), 0.0) / 3600
    tm["E"] = tm.P.clip(lower=0) / 3600
    tm["Ev"] = np.where(v, tm.E, 0.0)
    tm["win"] = np.where(tm.az < AM_AZ, "am", np.where(tm.az > PM_AZ, "pm", "mid"))
    return tm


def episodes(tm, min_s=20):
    """wrong seconds merged into episodes across gaps up to 60 s (invalid seconds, probes) within one sweep pair"""
    w = tm[tm.wrong]
    if w.empty:
        return pd.DataFrame()
    brk = (w.index.to_series().diff() > pd.Timedelta(seconds=60)) | (w.pair.diff() != 0)
    out = []
    for _, seg in w.groupby(brk.cumsum().values):
        if len(seg) >= min_s:
            out.append(dict(start=seg.index[0], end=seg.index[-1], dur_s=len(seg), vin=seg.vin.median(),
                            P=seg.P.median(), rb=seg.rb.median(), ra=seg.ra.median(), L_est=seg.L_est.sum(),
                            L_lo=seg.L_lo.sum(), L_hi=seg.L_hi.sum(), win=seg.win.iloc[0]))
    return pd.DataFrame(out)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cache", default="/tmp/shade")
    ap.add_argument("--out", default=".")
    a = ap.parse_args()
    lat, lon = site_from_env()
    flat_tm = pd.read_pickle(f"{a.cache}/flat_tm.pkl")
    res = {}
    for dev in ("fry", "flat"):
        tm = pd.read_pickle(f"{a.cache}/{dev}_tm.pkl")
        sws = load_sweeps(pd.read_pickle(f"{a.cache}/{dev}_sw.pkl"))
        az = pvlib.solarposition.get_solarposition(tm.index, lat, lon).azimuth.values
        clear = clear_mask(flat_tm, tm.index, lat, lon)
        tm = analyse(dev, tm, sws, clear, az)
        res[dev] = tm
        pd.DataFrame([{k: v for k, v in s.items() if k not in ("g", "loc")} for s in sws]).to_csv(
            f"{a.out}/{dev}_sweeps.csv", index=False)
        ep = episodes(tm)
        ep.to_csv(f"{a.out}/{dev}_episodes.csv", index=False)
        tm[["P", "vin", "smin", "lim", "clear", "valid", "ra", "rb", "wrong", "L_est", "L_lo", "L_hi", "win"]].to_pickle(
            f"{a.cache}/{dev}_res.pkl")
        d = tm.groupby([tm.index.date, "win"]).agg(E=("E", "sum"), Ev=("Ev", "sum"), wrong_s=("wrong", "sum"),
                                                     valid_s=("valid", "sum"), L_est=("L_est", "sum"),
                                                     L_lo=("L_lo", "sum"), L_hi=("L_hi", "sum"))
        print(f"\n== {dev}")
        print(d.round(1).to_string())
        tot = tm.groupby(tm.index.date).agg(E=("E", "sum"), L_est=("L_est", "sum"), L_lo=("L_lo", "sum"),
                                             L_hi=("L_hi", "sum"))
        print(tot.round(1).to_string())
        if len(ep):
            print(ep.assign(start=ep.start.dt.strftime("%m-%d %H:%M:%S"), end=ep.end.dt.strftime("%H:%M:%S"))
                  .round(2).to_string())


if __name__ == "__main__":
    main()
