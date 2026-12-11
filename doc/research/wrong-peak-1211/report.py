#!/usr/bin/env python3
"""Tables from analyze.py outputs: per-day loss vs yield, mechanisms, multi-peak stats, top episodes.
  .venv/bin/python3 report.py --out /tmp/wp1211/out
"""
import argparse
import sys, os
import numpy as np
import pandas as pd
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from analyze import episodes  # noqa: E402
pd.set_option("display.width", 250)
pd.set_option("display.max_colwidth", 60)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default="/tmp/wp1211/out")
    a = ap.parse_args()
    allep = []
    for dev in ("fry", "flat"):
        iv = pd.read_pickle(f"{a.out}/{dev}_intervals.pkl")
        s = pd.read_pickle(f"{a.out}/{dev}_snaps.pkl")
        tm = pd.read_pickle(f"{a.out}/{dev}_tm2.pkl")
        cv = pd.read_pickle(f"{a.out}/{dev}_curves.pkl")
        print(f"\n######## {dev}")
        day = tm.groupby(tm.index.date)
        d = pd.DataFrame(dict(E=day.P.sum() / 3600, E_mppt=day.apply(lambda x: x.P[x.mppt].sum() / 3600),
                              h_mppt=day.mppt.sum() / 3600))
        iv["day"] = iv.t1.dt.date
        v = iv[iv.ok]
        g = v.groupby("day")
        d["h_cov"] = g.dt.sum() / 3600
        d["E_cov"] = g.E.sum()
        d["L_est"] = g.L_est.sum()
        d["L_hi"] = g.L_hi.sum()
        bad = iv[~iv.ok & (iv.g_b > 1.02)]
        d["n_excl_gap"] = bad.groupby("day").size()
        d = d.fillna(0)
        d["pct_est"] = 100 * d.L_est / d.E
        d["pct_hi"] = 100 * d.L_hi / d.E
        tot = d.sum(numeric_only=True)
        tot["pct_est"] = 100 * tot.L_est / tot.E
        tot["pct_hi"] = 100 * tot.L_hi / tot.E
        d.loc["total"] = tot
        print(d.round(2).to_string())
        # by mechanism
        m = v[v.L_hi > 0].copy()
        m["dim"] = m.P0_b < 50
        print("\nby mechanism (valid lossy intervals):")
        print(m.groupby("mech").agg(n=("dt", "size"), L_est=("L_est", "sum"), L_hi=("L_hi", "sum"),
                                    g_med=("g_b", "median")).round(2).sort_values("L_hi", ascending=False).to_string())
        print("\nby gap size:")
        m["gbin"] = pd.cut(m.g_b, [1, 1.01, 1.03, 1.1, 1.3, 100])
        print(m.groupby("gbin", observed=True).agg(n=("dt", "size"), L_est=("L_est", "sum"), L_hi=("L_hi", "sum")).round(2).to_string())
        print("dim (P0<50 W) share: L_est", round(m.L_est[m.dim].sum(), 2), "L_hi", round(m.L_hi[m.dim].sum(), 2))
        # sweep curve stats
        sw = s[s.kind == "sweep"]
        cvb = cv[cv.mpp_P >= 50]
        print(f"\ncurves: {len(cv)}, bright (mpp_P>=50 W) {len(cvb)}, with >=2 significant maxima (>=30 % mpp_P) "
              f"{(cvb.nh >= 2).sum()} ({100 * (cvb.nh >= 2).mean():.0f} %), >=3 {(cvb.nh >= 3).sum()}")
        x = sw[sw.g_raw.notna()]
        xb = x[~x.dim.astype(bool)]
        print(f"sweeps with a pre-sweep reading on the curve: {len(x)} (bright {len(xb)}); bright pre point on another "
              f"hump: {(xb.hump == 'other').sum()}, of those gain >5 %: {((xb.hump == 'other') & (xb.g > 1.05)).sum()}; "
              f"same hump gain >5 %: {((xb.hump == 'same') & (xb.g > 1.05)).sum()}, >2 %: {((xb.hump == 'same') & (xb.g > 1.02)).sum()}")
        print("bright sweep g quantiles (bias-corrected):", xb.g.quantile([.5, .75, .9, .95]).round(3).tolist())
        multi_hours = cvb.groupby(cvb.index.hour).nh.apply(lambda z: f"{(z >= 2).sum()}/{len(z)}")
        print("multi-peak curves by UTC hour:", multi_hours.to_dict())
        print("\nscans: n", (s.kind == "scan").sum(), "cand moves", s.cand_move.sum(), "near moves", s.near_move.sum())
        # episodes
        eps = episodes(iv)
        for e in eps:
            e["dev"] = dev
            rows = pd.DataFrame(e["rows"])
            e["mech"] = "; ".join(sorted(set(rows.mech)))
            e["kinds"] = ",".join(rows.kind_b)
            seg = tm.loc[e["t0"]:e["t1"]]
            e["Vin_path"] = " ".join(f"{z:.0f}" for z in seg.Ui.resample("120s").median().dropna().values[:20])
            e["P_path"] = " ".join(f"{z:.0f}" for z in seg.P.resample("120s").median().dropna().values[:20])
            last = rows.iloc[-1]
            e["mpp_V_end"] = last.mpp_V
            e["v_best"] = last.mpp_V if last.kind_b == "sweep" else last.vb
            e["g_end"] = last.g_b
            e["lim_s"] = rows.lim_s.sum()
            e["P0_end"] = last.P0_b
            e["dur_min"] = (e["t1"] - e["t0"]).total_seconds() / 60
        allep += eps
        tot_hi = sum(e["L_hi"] for e in eps)
        tot_est = sum(e["L_est"] for e in eps)
        top = sorted(eps, key=lambda e: -e["L_est"])[:5]
        print(f"\nepisodes {len(eps)}, total est {tot_est:.1f} Wh (bound {tot_hi:.1f}); top-5 share est "
              f"{100 * sum(e['L_est'] for e in top) / tot_est:.0f} %, bound {100 * sum(e['L_hi'] for e in sorted(eps, key=lambda e: -e['L_hi'])[:5]) / tot_hi:.0f} %")
    df = pd.DataFrame(allep).drop(columns=["rows"])
    df = df.sort_values("L_est", ascending=False)
    df.to_csv(f"{a.out}/episodes.csv", index=False)
    print("\nTOP episodes")
    for _, e in df.head(15).iterrows():
        print(f"{e.dev:4s} {e.t0:%m-%d %H:%M}-{e.t1:%H:%M} ({e.dur_min:.0f} min) est {e.L_est:.1f} Wh bound {e.L_hi:.1f} "
              f"g_end {e.g_end:.2f} P0 {e.P0_end:.0f} W best@{e.v_best:.1f} V lim_s {e.lim_s} [{e.kinds}] {e.mech}")
        print(f"      Vin(2min): {e.Vin_path}")
        print(f"      P  (2min): {e.P_path}")


if __name__ == "__main__" and not (len(sys.argv) > 1 and sys.argv[1] == "x"):
    main()


def extended(out="/tmp/wp1211/out"):
    """Episodes whose end sweep found a hump no scan had probed since the previous sweep: the onset is unknown, so
    spread the gap from the previous sweep (gap 0 there, it landed on the global MPP): est = gap * T / 2, bound =
    gap * T. Replaces the intervals inside [previous sweep, B]."""
    for dev in ("fry", "flat"):
        iv = pd.read_pickle(f"{out}/{dev}_intervals.pkl")
        s = pd.read_pickle(f"{out}/{dev}_snaps.pkl")
        tm = pd.read_pickle(f"{out}/{dev}_tm2.pkl")
        iv["L_est_x"], iv["L_hi_x"] = iv.L_est, iv.L_hi
        rows = []
        for i, r in iv[iv.ok & iv.mech.str.contains("never probed|no scan since")].iterrows():
            prev = s[(s.kind == "sweep") & (s.t < r.t1)]
            if not len(prev):
                continue
            tp = prev.t.max()
            seg = tm.loc[tp:r.t1]
            T = (r.t1 - tp).total_seconds()
            gap = (r.g_b - 1) * r.P0_b
            inside = (iv.t0 >= tp) & (iv.t1 <= r.t1)
            old_e, old_h = iv.loc[inside, "L_est"].sum(), iv.loc[inside, "L_hi"].sum()
            iv.loc[inside, ["L_est_x", "L_hi_x"]] = 0.0
            iv.loc[i, "L_est_x"], iv.loc[i, "L_hi_x"] = gap * T / 2 / 3600, gap * T / 3600
            rows.append(dict(t_prev=tp, t1=r.t1, T_min=T / 60, mppt=seg.mppt.mean(), gap_W=gap, P0=r.P0_b,
                             g=r.g_b, mpp_V=r.mpp_V, v0=r.v0_b, old_est=old_e, old_hi=old_h,
                             ext_est=gap * T / 2 / 3600, ext_hi=gap * T / 3600))
        print(f"\n== {dev} extended onset for grid/floor-gap episodes")
        print(pd.DataFrame(rows).round(2).to_string())
        iv["day"] = iv.t1.dt.date
        v = iv[iv.ok]
        d = v.groupby("day")[["L_est", "L_hi", "L_est_x", "L_hi_x"]].sum()
        day = tm.groupby(tm.index.date)
        d["E"] = day.P.sum() / 3600
        d.loc["total"] = d.sum()
        d["pct_x_est"] = 100 * d.L_est_x / d.E
        d["pct_x_hi"] = 100 * d.L_hi_x / d.E
        print(d.round(2).to_string())
        iv.to_pickle(f"{out}/{dev}_intervals_x.pkl")


if __name__ == "__main__" and len(sys.argv) > 1 and sys.argv[1] == "x":
    extended()
