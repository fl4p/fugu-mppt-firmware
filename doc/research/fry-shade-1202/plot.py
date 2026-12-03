#!/usr/bin/env python3
"""Two fry examples: the shaded afternoon of 2026-12-02 and the shaded morning of 2026-11-28.

  MPLBACKEND=Agg .venv/bin/python3 plot.py --cache /tmp/shade --out ..
"""
import argparse
import os
import sys

os.environ.setdefault("MPLBACKEND", "Agg")
import matplotlib.pyplot as plt
import pandas as pd

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from snapshots import parse  # noqa: E402

C_P, C_V, C_MOVE, C_SW = "#1f5fa8", "#c0632b", "#2a8a4a", "#7a3fa0"


def panel(ax, tm, ev, sw, a, b, title):
    t = tm.loc[a:b]
    t = t[t.smin >= 4]
    p = t.P.rolling(5, center=True).median()
    ax.plot(p.index, p, color=C_P, lw=1.2, label="output power P")
    ax.set_ylabel("P [W]", color=C_P)
    ax2 = ax.twinx()
    ax2.plot(t.index, t.Ui.rolling(5, center=True).median(), color=C_V, lw=0.9, alpha=0.8, label="Vin")
    ax2.set_ylabel("Vin [V]", color=C_V)
    e = ev[(ev.t >= a) & (ev.t <= b) & (ev.kind == "scan")]
    for _, r in e.iterrows():
        ax.axvline(r.t, color=C_MOVE if r.moving else "#999999", lw=1.4 if r.moving else 0.6,
                   ls="-" if r.moving else ":")
        if r.moving:
            ax.annotate(f"x{r.x:.2f}", (r.t, ax.get_ylim()[1]), xytext=(2, -12), textcoords="offset points",
                        fontsize=8, color=C_MOVE)
    s = sw[(sw.t >= a) & (sw.t <= b)]
    ax.scatter(s.t, s.mpp_P, marker="^", color=C_SW, zorder=5, s=36, label="sweep MPP")
    for _, r in s.iterrows():
        ax.annotate(f"{r.mpp_V:.0f} V", (r.t, r.mpp_P), xytext=(4, 4), textcoords="offset points", fontsize=8,
                    color=C_SW)
    ax.set_title(title, fontsize=10, loc="left")
    ax.grid(alpha=0.25)
    ax.legend(loc="lower left", fontsize=8, frameon=False)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--cache", default="/tmp/shade")
    ap.add_argument("--log", default="/tmp/shade/mppt_lines.txt")
    ap.add_argument("--out", default="..")
    a = ap.parse_args()
    tm = pd.read_pickle(f"{a.cache}/fry_tm.pkl")  # own cache written by fetch.py
    ev = parse(a.log)
    ev = ev[ev.dev == "fry"]
    sw = pd.read_pickle(f"{a.cache}/fry_sw.pkl")
    sw = sw[sw.i == 0].assign(t=lambda d: pd.to_datetime(d.t0, unit="ms", utc=True))
    fig, ax = plt.subplots(2, 1, figsize=(10, 7.5))
    panel(ax[0], tm, ev, sw, pd.Timestamp("2026-12-02 14:30", tz="UTC"), pd.Timestamp("2026-12-02 16:40", tz="UTC"),
          "(a) fry 2026-12-02 afternoon shade (UTC): green = scan that moved to another peak, grey = scan that stayed")
    panel(ax[1], tm, ev, sw, pd.Timestamp("2026-11-28 08:15", tz="UTC"), pd.Timestamp("2026-11-28 09:00", tz="UTC"),
          "(b) fry 2026-11-28 morning shade: no scan below 50 W until a rising-light scan (+19 %) fired the 08:40 sweep")
    fig.tight_layout()
    fig.savefig(f"{a.out}/2026-12-02-fry-shade-tracking.png", dpi=110)


if __name__ == "__main__":
    main()
