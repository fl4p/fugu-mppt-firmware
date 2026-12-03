#!/usr/bin/env python3
"""Estimate PV array tilt and azimuth from converter data and the sun position.

Signals:
  sweep  low-voltage end of each global sweep (`sweep` measurement): ~Isc
  mpp    output power while the tracker holds the MPP (`mppt`, mppt_state=4). Power, not
         P/Ui: the tracker wanders on the flat top, which moves Impp by ~7 % but P by <1 %.
         P falls ~0.35 %/K with cell temperature, which this does not model.
Both ~proportional to plane-of-array irradiance, each fitted as y = k * E_poa(tilt, az):
Hay-Davies transposition, ASHRAE IAM on the beam, beam and diffuse from the Ineichen clear-sky shape
scaled per hour to satellite irradiance (Open-Meteo satellite archive, site rounded to 0.1 deg;
--irr none: clear sky with the Linke turbidity climatology). Only steady samples in clear hours that
sit near the model are kept (clouds and charger limiting only lower the signal).

Site: --lat/--lon, else PV_SITE_LAT/PV_SITE_LON from the env or etc/site.env (gitignored).
Azimuth: 180 = south, 90 = east, 270 = west.

  .venv/bin/python3 etc/pv_orientation.py --device fry,flat --since 2026-11-01
"""
import argparse
import json
import os
import sys
from datetime import datetime, timezone

os.environ.setdefault("MPLBACKEND", "Agg")
import numpy as np
import pandas as pd
import pvlib
from scipy.optimize import least_squares

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from charge_watch import _env  # noqa: E402

MPP_STATE = 4
BIN = "2m"


def site_from_env():
    for ln in open(os.path.join(HERE, "site.env")) if os.path.exists(os.path.join(HERE, "site.env")) else ():
        k, _, v = ln.strip().removeprefix("export ").partition("=")
        if k.startswith("PV_SITE_"):
            os.environ.setdefault(k, v.strip("'\""))
    lat, lon = os.environ.get("PV_SITE_LAT"), os.environ.get("PV_SITE_LON")
    return (float(lat), float(lon)) if lat and lon else (None, None)


def client():
    _env()
    import influxdb
    return influxdb.InfluxDBClient("tm.fabi.me", 8086, os.environ["INFLUX_HA_VAN_USER"],
                                   os.environ["INFLUX_HA_VAN_PASS"], "ha_van", timeout=120)


def fetch_mpp(cl, dev, since, until):
    """2-min bins of P/Ui; one query per day, daylight hours only."""
    rows = []
    for day in pd.date_range(since.normalize(), until, freq="D", tz="UTC"):
        a, b = max(day + pd.Timedelta(hours=6), since), min(day + pd.Timedelta(hours=19), until)
        if a >= b:
            continue
        q = (f"SELECT median(P) AS P, median(Ui) AS Ui, min(mppt_state) AS smin, max(mppt_state) AS smax, "
             f"count(P) AS n FROM mppt WHERE device='{dev}' AND time >= '{a.isoformat()}' "
             f"AND time < '{b.isoformat()}' GROUP BY time({BIN}) fill(none)")
        rows += list(cl.query(q, epoch="s").get_points())
    df = pd.DataFrame(rows)
    if df.empty:
        return df
    df.index = pd.to_datetime(df.pop("time"), unit="s", utc=True) + pd.Timedelta(minutes=1)
    return df


def fetch_sweeps(cl, dev, since, until):
    q = (f"SELECT V, P, i FROM sweep WHERE device='{dev}' AND time >= '{since.isoformat()}' "
         f"AND time < '{until.isoformat()}'")
    df = pd.DataFrame(cl.query(q, epoch="ms").get_points())
    if df.empty:
        return df
    df["t0"] = df.time - df.i
    out = []
    for t0, g in df.groupby("t0"):
        g = g.dropna(subset=["V", "P"]).sort_values("V")
        g = g[(g.V > 1) & (g.P > 0)]
        if len(g) < 10 or g.V.iloc[0] > 0.6 * g.V.iloc[-1]:  # limited sweep, no Isc plateau
            continue
        span = g.V.iloc[-1] - g.V.iloc[0]
        lo = g[g.V <= g.V.iloc[0] + 0.15 * span].head(8)
        if len(lo) < 3:
            lo = g.head(3)
        i_low = float(np.median(lo.P / lo.V))
        m = g.loc[g.P.idxmax()]
        i75 = float(np.interp(0.75 * g.V.iloc[-1], g.V, g.P / g.V)) / i_low  # bypass step drops it
        out.append(dict(t=pd.Timestamp(t0, unit="ms", tz="UTC"), I=i_low, Vlow=float(lo.V.median()),
                        Vmpp=float(m.V), Pmpp=float(m.P), plateau=float(m.P / m.V / i_low), i75=i75))
    return pd.DataFrame(out).set_index("t") if out else pd.DataFrame()


def steady_bins(mpp, max_rough):
    """Bins whose median P sits on a smooth line with both neighbours, all tracking (sweeps allowed:
    the median ignores their dip; CV/CC limiting is not)."""
    clean = (mpp.smin == MPP_STATE) & (mpp.n >= 20)
    s = mpp.P.where(clean).asfreq("2min")
    r = (s.shift(1) - 2 * s + s.shift(-1)).abs() / s
    return (r < max_rough).reindex(mpp.index).fillna(False).astype(bool)


IRR_URL = ("https://satellite-api.open-meteo.com/v1/archive?latitude={la}&longitude={lo}&start_date={a}"
           "&end_date={b}&hourly=shortwave_radiation,direct_normal_irradiance,diffuse_radiation&models={m}")


def fetch_irr(lat, lon, since, until, model):
    """Hourly GHI/DNI/DHI, mean of the hour ending at the label; cached in ~/.cache/pv_orientation."""
    la, lo = round(lat, 1), round(lon, 1)
    a, b = since.date().isoformat(), until.date().isoformat()
    cache = os.path.expanduser(f"~/.cache/pv_orientation/{model}_{la}_{lo}_{a}_{b}.json")
    if os.path.exists(cache) and until < pd.Timestamp.now(tz="UTC") - pd.Timedelta(days=3):
        j = json.load(open(cache))
    else:
        import requests
        j = requests.get(IRR_URL.format(la=la, lo=lo, a=a, b=b, m=model), timeout=300,
                         headers={"User-Agent": "Mozilla/5.0"}).json()
        if "hourly" not in j:
            raise RuntimeError(f"open-meteo {model}: {j.get('reason', j)}")
        os.makedirs(os.path.dirname(cache), exist_ok=True)
        json.dump(j, open(cache, "w"))
    h = j["hourly"]
    df = pd.DataFrame({"ghi": h["shortwave_radiation"], "dni": h["direct_normal_irradiance"],
                       "dhi": h["diffuse_radiation"]}, index=pd.to_datetime(h["time"], utc=True))
    return df.dropna()


def _clearsky(lat, lon, alt, times, tl_scale):
    loc = pvlib.location.Location(lat, lon, altitude=alt)
    sp = loc.get_solarposition(times)
    tl = pvlib.clearsky.lookup_linke_turbidity(times, lat, lon) * tl_scale
    am = pvlib.atmosphere.get_relative_airmass(sp.apparent_zenith)
    ama = pvlib.atmosphere.get_absolute_airmass(am, pvlib.atmosphere.alt2pres(alt))
    dni_extra = pvlib.irradiance.get_extra_radiation(times)
    cs = pvlib.clearsky.ineichen(sp.apparent_zenith, ama, tl, alt, dni_extra).fillna(0)
    return sp, cs, dni_extra


class Sky:
    def __init__(self, lat, lon, alt, times, tl_scale=1.0, albedo=0.2, irr=None, min_kt=0.8):
        sp, cs, dni_extra = _clearsky(lat, lon, alt, times, tl_scale)
        self.elev = sp.apparent_elevation.values
        z = np.radians(sp.apparent_zenith.values)
        self.cz, self.sz = np.cos(z), np.sin(z)
        self.saz = np.radians(sp.azimuth.values)
        self.dni, self.dhi = cs.dni.values, cs.dhi.values
        self.ok = np.ones(len(times), bool)
        if irr is not None:
            f_dni, f_dhi, self.ok = self._hourly_scale(lat, lon, alt, times, tl_scale, irr, min_kt)
            self.dni, self.dhi = self.dni * f_dni, self.dhi * f_dhi
        self.ghi = self.dni * self.cz + self.dhi
        self.ai = self.dni / dni_extra.values
        self.albedo = albedo

    @staticmethod
    def _hourly_scale(lat, lon, alt, times, tl_scale, irr, min_kt):
        """Per-hour satellite/clear-sky ratios for beam and diffuse, interpolated between hour
        midpoints; ok = the sample's hour has GHI >= min_kt * clear sky."""
        fine = pd.date_range(times.min().floor("h") - pd.Timedelta(hours=1),
                             times.max().ceil("h") + pd.Timedelta(hours=1), freq="1min")
        fine = fine[(fine.hour >= 5) & (fine.hour <= 20)]
        _, csf, _ = _clearsky(lat, lon, alt, fine, tl_scale)
        csm = csf.resample("1h", label="right", closed="right").mean().reindex(irr.index)
        with np.errstate(divide="ignore", invalid="ignore"):
            fd = (irr.dni / csm.dni.where(csm.dni > 20)).clip(0, 2)
            fh = (irr.dhi / csm.dhi.where(csm.dhi > 10)).clip(0, 5)
            kt = irr.ghi / csm.ghi.where(csm.ghi > 20)
        mid = (irr.index - pd.Timedelta(minutes=30)).asi8 / 1e9
        ts = times.asi8 / 1e9

        def interp(f):
            v = f.notna().values
            return np.interp(ts, mid[v], f.values[v]) if v.any() else np.full(len(ts), np.nan)

        hour = times.ceil("h")
        ok = (kt.reindex(hour).values >= min_kt) & fd.reindex(hour).notna().values
        return interp(fd), interp(fh), ok

    def poa(self, tilt, az, idx=slice(None)):
        """Effective POA (W/m2); tilt/az in degrees, broadcast against the sample axis (last)."""
        t, a = np.radians(np.asarray(tilt, float))[..., None], np.radians(np.asarray(az, float))[..., None]
        cz, sz, saz = self.cz[idx], self.sz[idx], self.saz[idx]
        caoi = np.clip(cz * np.cos(t) + sz * np.sin(t) * np.cos(saz - a), 0, 1)
        iam = np.clip(1 - 0.05 * (1 / np.maximum(caoi, 1e-3) - 1), 0, 1)
        rb = caoi / np.maximum(cz, 0.0175)
        ai, dhi = self.ai[idx], self.dhi[idx]
        sky = dhi * (ai * rb + (1 - ai) * (1 + np.cos(t)) / 2)
        gnd = self.ghi[idx] * self.albedo * (1 - np.cos(t)) / 2
        return self.dni[idx] * caoi * iam + 0.95 * (sky + gnd)


def grid_cost(sky, I, mask, tilts, azs, clip=0.1):
    idx = np.flatnonzero(mask)
    y = I[idx]
    cost = np.full((len(tilts), len(azs)), np.inf)
    kk = np.zeros_like(cost)
    for i, t in enumerate(tilts):
        E = sky.poa(np.full(len(azs), t), azs, idx)  # (A, N)
        ok = E > 20
        ratio = np.where(ok, y / np.where(ok, E, 1), np.nan)
        k = np.nanmedian(ratio, axis=1)
        r = y / (k[:, None] * E) - 1
        r = np.where(ok, np.minimum(r * r, clip * clip), clip * clip)
        cost[i], kk[i] = r.mean(axis=1), k
    return cost, kk


def refine(sky, I, mask, p0):
    idx = np.flatnonzero(mask)
    y = I[idx]

    def res(p):
        return p[0] * sky.poa(p[1], p[2], idx) / y - 1

    sol = least_squares(res, p0, bounds=([0, 0, 0], [np.inf, 90, 360]), loss="soft_l1", f_scale=0.03)
    J = sol.jac
    s2 = np.sum(sol.fun ** 2) / max(len(y) - 3, 1)
    try:
        cov = np.linalg.inv(J.T @ J) * s2
        err = np.sqrt(np.diag(cov))
    except np.linalg.LinAlgError:
        err = np.full(3, np.nan)
    return sol.x, err, float(np.sqrt(np.mean(sol.fun ** 2)))


def fit(sky, I, base, tilts, azs):
    """Grid search + residual clip loop + least-squares polish. Returns dict."""
    mask, best = base.copy(), None
    for tol in (None, 0.10, 0.06, 0.04):
        if tol is not None:
            r = res_all(sky, I, best)
            mask = base & (np.abs(r) < tol)
        if mask.sum() < 20:
            return None
        cost, kk = grid_cost(sky, I, mask, tilts, azs)
        i, j = np.unravel_index(np.argmin(cost), cost.shape)
        best = np.array([kk[i, j], tilts[i], azs[j]])
    p, err, rms = refine(sky, I, mask, best)
    r = res_all(sky, I, p)
    mask = base & (np.abs(r) < 0.04)
    p, err, rms = refine(sky, I, mask, p)
    cost, kk = grid_cost(sky, I, mask, tilts, azs)
    return dict(k=p[0], tilt=p[1], az=p[2] % 360, err=err, rms=rms, mask=mask, cost=cost)


def res_all(sky, I, p):
    E = sky.poa(p[1], p[2])
    with np.errstate(divide="ignore", invalid="ignore"):
        return np.where(E > 20, I / (p[0] * E) - 1, np.nan)


def profile(cost, tilts, azs):
    """Min cost over azimuth per tilt and over tilt per azimuth (relative to the minimum)."""
    m = cost.min()
    return (cost.min(axis=1) / m, cost.min(axis=0) / m)


def per_day(sky, I, mask, times, p, min_n=15, min_span_h=3.0):
    out = []
    days = times.normalize()
    for d in np.unique(days):
        m = mask & (days == d)
        n = int(m.sum())
        if n < min_n:
            continue
        tt = times[m]
        span = (tt.max() - tt.min()).total_seconds() / 3600
        if span < min_span_h:
            continue
        q, err, rms = refine(sky, I, m, p)
        out.append(dict(day=str(pd.Timestamp(d).date()), n=n, span_h=round(span, 1), k=q[0], tilt=q[1],
                        az=q[2] % 360, rms=rms))
    return out


def shade_window(sw, lat, lon, alt, margin=3.0, max_i75=0.82, min_i=1.0, az_tol=3.0):
    """Sun-azimuth window without partial shading. A sweep with a bypass step (i75 < max_i75, at
    least min_i A, sun above 3 deg) counts once another day shows one within az_tol; those bound
    the window on each side of south."""
    loc = pvlib.location.Location(lat, lon, altitude=alt)
    sp = loc.get_solarposition(sw.index)
    sh = (sw.i75.values < max_i75) & (sw.I.values >= min_i) & (sp.apparent_elevation.values > 3)
    az, day = sp.azimuth.values, sw.index.normalize()
    rep = np.array([sh[k] and any(sh[j] and day[j] != day[k] and abs(az[j] - az[k]) <= az_tol
                                  for j in range(len(az))) for k in range(len(az))], bool)
    am, pm = az[rep & (az < 180)], az[rep & (az >= 180)]
    return (am.max() + margin if len(am) else 0.0, pm.min() - margin if len(pm) else 360.0), int(rep.sum())


def run(dev, src, df, args, lat, lon, tilts, azs, win=(0.0, 360.0), irrs=None):
    times = df.index
    irr = irrs[args.irr] if irrs else None
    sky = Sky(lat, lon, args.alt, times, args.tl_scale, args.albedo, irr, args.min_kt)
    I = df.I.values.astype(float)
    saz = np.degrees(sky.saz)
    base = (sky.elev > args.min_elev) & np.isfinite(I) & (I > 0.2) & df.steady.values & sky.ok
    base &= (saz > win[0]) & (saz < win[1])
    if "plateau" in df:
        base &= df.plateau.values < 0.97
    r = fit(sky, I, base, tilts, azs)
    if r is None:
        return None
    r["days"] = per_day(sky, I, r["mask"], times, np.array([r["k"], r["tilt"], r["az"]]))
    sens = {}
    p0 = np.array([r["k"], r["tilt"], r["az"]])
    for tls in (0.8, 1.25):
        s2 = Sky(lat, lon, args.alt, times, args.tl_scale * tls, args.albedo, irr, args.min_kt)
        q, _, _ = refine(s2, I, r["mask"] & s2.ok, p0)
        sens[f"TLx{tls}"] = dict(tilt=q[1], az=q[2] % 360, k=q[0])
    for m, other in (irrs or {}).items():
        if m == args.irr:
            continue
        s2 = Sky(lat, lon, args.alt, times, args.tl_scale, args.albedo, other, args.min_kt)
        q, _, _ = refine(s2, I, r["mask"] & s2.ok, p0)
        sens[m[:12]] = dict(tilt=q[1], az=q[2] % 360, k=q[0])
    for alb in (0.1, 0.35):
        s2 = Sky(lat, lon, args.alt, times, args.tl_scale, alb, irr, args.min_kt)
        q, _, _ = refine(s2, I, r["mask"] & s2.ok, p0)
        sens[f"albedo={alb}"] = dict(tilt=q[1], az=q[2] % 360, k=q[0])
    r["sens"] = sens
    r["n_base"], r["n_used"] = int(base.sum()), int(r["mask"].sum())
    r["n_days_used"] = int(len(np.unique(times[r["mask"]].normalize())))
    r["sky"], r["I"], r["times"] = sky, I, times
    return r


def plot(dev, results, tilts, azs, path):
    import matplotlib.pyplot as plt
    srcs = [s for s in ("sweep", "mpp") if results.get(s)]
    fig, axs = plt.subplots(len(srcs), 2, figsize=(14, 4.2 * len(srcs)), squeeze=False,
                            gridspec_kw=dict(width_ratios=[2.2, 1]))
    for row, s in zip(axs, srcs):
        r = results[s]
        t, I, m = r["times"], r["I"], r["mask"]
        mod = r["k"] * r["sky"].poa(r["tilt"], r["az"])
        hours = t.hour + t.minute / 60
        days = t.normalize()
        used_days = np.unique(days[m])
        ax = row[0]
        for n, d in enumerate(used_days):
            sel = days == d
            off = n * 15
            ax.plot(hours[sel] + off, I[sel], ".", ms=2, color="0.6")
            ax.plot(hours[sel & m] + off, I[sel & m], ".", ms=3, color="C0")
            ax.plot(hours[sel] + off, mod[sel], "-", lw=1, color="C3")
        ax.set_xticks([n * 15 + 12 for n in range(len(used_days))])
        ax.set_xticklabels([str(pd.Timestamp(d).date())[5:] for d in used_days], rotation=90, fontsize=7)
        ax.set_ylabel("I (A)" if s == "sweep" else "P (W)")
        ax.set_title(f"{dev} {s}: grey all, blue used, red model "
                     f"(tilt {r['tilt']:.1f}°, az {r['az']:.1f}°); each day 06-19 UTC")
        ax = row[1]
        c = np.log10(r["cost"] / r["cost"].min())
        im = ax.pcolormesh(azs, tilts, c, shading="auto", cmap="viridis_r", vmax=1.0)
        ax.contour(azs, tilts, r["cost"] / r["cost"].min(), levels=[1.1, 1.5, 2.0], colors="w", linewidths=0.7)
        ax.plot(r["az"], r["tilt"], "r+", ms=12)
        ax.set_xlabel("azimuth (°, 180 = S)")
        ax.set_ylabel("tilt (°)")
        ax.set_title("log10(cost/min); contours 1.1, 1.5, 2x")
        fig.colorbar(im, ax=ax)
    fig.tight_layout()
    fig.savefig(path, dpi=110)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--device", default="fry,flat")
    ap.add_argument("--since", default="2026-11-01")
    ap.add_argument("--until", default=None)
    ap.add_argument("--source", default="sweep,mpp")
    ap.add_argument("--lat", type=float)
    ap.add_argument("--lon", type=float)
    ap.add_argument("--alt", type=float, default=50.0, help="site altitude m (minor effect)")
    ap.add_argument("--albedo", type=float, default=0.2)
    ap.add_argument("--tl-scale", type=float, default=1.0, help="scale the Linke turbidity climatology")
    ap.add_argument("--min-elev", type=float, default=8.0, help="ignore samples with the sun below this (°)")
    ap.add_argument("--rough", type=float, default=0.015, help="max 2-min |2nd difference|/value around a sample")
    ap.add_argument("--irr", default="satellite_radiation_seamless",
                    help="Open-Meteo satellite model for hourly irradiance, or 'none' (clear sky only)")
    ap.add_argument("--irr-alt", default="eumetsat_sarah3,eumetsat_lsa_saf_msg",
                    help="other satellite models, fitted as a sensitivity check")
    ap.add_argument("--min-kt", type=float, default=0.8, help="min satellite GHI / clear-sky GHI of an hour")
    ap.add_argument("--no-shade", dest="shade", action="store_false",
                    help="keep samples outside the unshaded sun-azimuth window")
    ap.add_argument("--out", default=None, help="dir for <device>.png and fit.json")
    a = ap.parse_args()
    lat, lon = (a.lat, a.lon) if a.lat is not None else site_from_env()
    if lat is None:
        sys.exit("no site: pass --lat/--lon or set PV_SITE_LAT/PV_SITE_LON (env or etc/site.env)")
    since = pd.Timestamp(a.since, tz="UTC")
    until = pd.Timestamp(a.until, tz="UTC") if a.until else pd.Timestamp.now(tz="UTC")
    tilts, azs = np.arange(0, 91, 2.0), np.arange(0, 360, 3.0)
    cl = client()
    irrs = None
    if a.irr != "none":
        irrs = {m: fetch_irr(lat, lon, since, until, m) for m in [a.irr] + [x for x in a.irr_alt.split(",") if x]}
    summary = {}
    for dev in a.device.split(","):
        mpp = fetch_mpp(cl, dev, since, until)
        if mpp.empty:
            print(f"{dev}: no mppt data")
            continue
        steady_bin = steady_bins(mpp, a.rough)
        res = {}
        sw = fetch_sweeps(cl, dev, since, until)
        win, nsh = shade_window(sw, lat, lon, a.alt) if not sw.empty and a.shade else ((0.0, 360.0), 0)
        print(f"\n{dev}: {nsh} sweeps with a recurring bypass step; unshaded sun azimuth {win[0]:.0f}-{win[1]:.0f}°")
        for s in a.source.split(","):
            if s == "mpp":
                df = mpp[steady_bin].copy()
                df["I"] = df.P
                df["steady"] = True
            else:
                df = sw.copy()
                if df.empty:
                    print(f"{dev}: no sweeps")
                    continue
                st = steady_bin.asfreq("2min").astype(float)
                ctr = df.index.floor("2min") + pd.Timedelta(minutes=1)
                # >= 3 steady bins within +-7 min of the sweep, none of the clean ones rough
                cnt = st.rolling(7, center=True, min_periods=1).sum().reindex(ctr)
                df["steady"] = (cnt >= 3).fillna(False).values
            if df.empty:
                continue
            r = run(dev, s, df, a, lat, lon, tilts, azs, win, irrs)
            if r is None:
                print(f"{dev} {s}: too few clear samples")
                continue
            res[s] = r
            tp, ap_ = profile(r["cost"], tilts, azs)
            ok_t = tilts[tp < 1.1]
            ok_a = azs[ap_ < 1.1]
            print(f"{dev} [{s}] n={r['n_used']}/{r['n_base']} steady samples on {r['n_days_used']} days, "
                  f"rms {100 * r['rms']:.1f} %")
            print(f"  tilt {r['tilt']:5.1f}° ±{r['err'][1]:.1f}   azimuth {r['az']:5.1f}° ±{r['err'][2]:.1f}   "
                  f"k {r['k'] * 1000:.2f} {'A' if s == 'sweep' else 'W'} per kW/m2   (formal 1σ)")
            print(f"  grid cost < 1.1x min: tilt {ok_t.min():.0f}-{ok_t.max():.0f}°, "
                  f"azimuth {ok_a.min():.0f}-{ok_a.max():.0f}°")
            for k_, v in r["sens"].items():
                print(f"  {k_:12s} tilt {v['tilt']:5.1f}  az {v['az']:5.1f}  k {v['k'] * 1000:.2f}")
            for d in r["days"]:
                print(f"  day {d['day']} n={d['n']:4d} span {d['span_h']:4.1f} h  tilt {d['tilt']:5.1f}  "
                      f"az {d['az']:5.1f}  k {d['k'] * 1000:.2f}  rms {100 * d['rms']:.1f} %")
            summary.setdefault(dev, {})[s] = dict(
                tilt=r["tilt"], az=r["az"], k_A_per_kWm2=r["k"] * 1000, err_tilt=r["err"][1], err_az=r["err"][2],
                rms=r["rms"], n_used=r["n_used"], n_base=r["n_base"], n_days=r["n_days_used"],
                shade_window=list(win), tilt_range_1p1=[float(ok_t.min()), float(ok_t.max())],
                az_range_1p1=[float(ok_a.min()), float(ok_a.max())], sens=r["sens"], days=r["days"])
        if a.out and res:
            os.makedirs(a.out, exist_ok=True)
            plot(dev, res, tilts, azs, os.path.join(a.out, f"{dev}.png"))
    if a.out:
        os.makedirs(a.out, exist_ok=True)
        meta = dict(generated=datetime.now(timezone.utc).isoformat(timespec="seconds"), since=str(since),
                    until=str(until), min_elev=a.min_elev, albedo=a.albedo, tl_scale=a.tl_scale, rough=a.rough, irr=a.irr, min_kt=a.min_kt)
        with open(os.path.join(a.out, "fit.json"), "w") as f:
            json.dump(dict(meta=meta, fits=summary), f, indent=1, default=float)


if __name__ == "__main__":
    main()
