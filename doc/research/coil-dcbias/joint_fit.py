"""Joint fit of measure-coil L(Ipk) bins over buck and boost runs of one coil.

Model per bin: L_app = g_topo * L0 * (1 + s*(I - Iref)) / (1 + 2*dl_topo*Von/(I*L0))
(firmware's on-time offset model 1/L_i = c0 (1 + 2 dl fsw / D_i), D_i = I L fsw / Von).
"""

import numpy as np
from scipy.optimize import least_squares

# (topo, fsw kHz, Von V, [(Ilo, Ihi, L uH, noise %)])
FRY = [
    ("buck", 39, 51.2, [(2.3, 3.2, 75.98, .8), (3.2, 4.0, 77.53, .7), (4.1, 5.0, 77.04, .7)]),          # 11-28 default
    ("buck", 39, 51.5, [(2.3, 3.2, 75.29, .6), (3.2, 4.1, 76.74, .6), (4.1, 4.9, 76.50, .6)]),          # 11-28 sync
    ("buck", 21.5, 51.3, [(2.9, 3.6, 76.79, .5), (3.8, 4.5, 77.26, .4), (4.6, 5.4, 77.26, .4), (5.5, 6.3, 76.58, .3)]),
    ("buck", 39, 50.9, [(2.3, 3.2, 76.55, .7), (3.3, 4.1, 77.79, .7), (4.1, 5.0, 77.05, .6)]),          # 11-27
    ("buck", 21.5, 50.7, [(2.9, 3.6, 77.95, .5), (3.7, 4.6, 78.45, .4), (4.7, 5.4, 78.12, .4), (5.5, 6.4, 77.42, .3)]),
    ("boost", 39, 26.6, [(2.2, 3.2, 75.51, .9), (3.3, 4.4, 74.48, .6), (4.4, 5.5, 73.66, .5)]),         # 12-02 18:24
    ("boost", 39, 26.6, [(2.2, 3.2, 75.61, .7), (3.3, 4.3, 74.63, .5), (4.4, 5.5, 73.82, .5)]),         # 12-02 20:19
    ("boost", 39, 26.5, [(2.2, 3.2, 75.67, .8), (3.3, 4.3, 74.61, .5), (4.4, 5.5, 73.80, .5)]),         # 11-30
    ("boost", 21.5, 26.6, [(3.5, 4.3, 75.35, .6), (4.4, 5.2, 74.51, .4), (5.4, 6.2, 74.03, .3), (6.3, 7.1, 73.46, .3),
                           (7.3, 8.3, 72.99, .3)]),
    ("boost", 21.5, 26.5, [(3.5, 4.3, 75.09, .7), (4.4, 5.2, 74.32, .5), (5.4, 6.1, 73.90, .4), (6.3, 7.1, 73.39, .3),
                           (7.3, 8.2, 72.97, .2)]),
]
FLAT = [  # buck default only (sync runs distorted, see doc/lab)
    ("buck", 39, 51.0, [(2.6, 3.5, 49.97, 1.2), (3.6, 4.6, 50.04, .7), (4.7, 5.7, 50.16, .6)]),        # 11-28
    ("buck", 39, 51.0, [(2.6, 3.5, 49.81, 1.1), (3.7, 4.6, 49.98, .7), (4.7, 5.7, 50.04, .5)]),        # 11-27
    ("boost", 39, 26.6, [(3.6, 4.5, 49.75, 1.0), (4.6, 5.5, 48.95, .9), (5.7, 6.7, 48.12, .9), (6.7, 7.9, 48.08, .8)]),
    ("boost", 39, 26.6, [(3.6, 4.5, 49.87, .9), (4.6, 5.5, 49.04, .9), (5.7, 6.7, 48.18, .9), (6.7, 7.9, 48.20, .8)]),
    ("boost", 39, 26.5, [(3.6, 4.5, 49.80, .9), (4.6, 5.5, 48.97, .9), (5.7, 6.7, 48.16, .9), (6.7, 7.9, 48.16, .8)]),
    ("boost", 21.5, 26.6, [(6.0, 7.2, 49.11, .6), (7.4, 8.6, 48.80, .6), (8.9, 10.0, 48.53, .6), (10.3, 11.5, 48.34, .6),
                           (11.8, 12.9, 47.93, .6)]),
    ("boost", 21.5, 26.5, [(6.0, 7.1, 49.08, .6), (7.4, 8.6, 48.82, .6), (8.9, 10.0, 48.53, .6), (10.2, 11.5, 48.36, .6),
                           (11.8, 12.9, 47.95, .6)]),
]


def rows(runs):
    out = []
    for topo, f, von, bins in runs:
        for lo, hi, l, n in bins:
            out.append((topo == "boost", f, von, (lo + hi) / 2, l, l * n / 100))
    return np.array(out, float)


def model(p, r):
    L0, s, gb, dlb, dlB = p
    boost, von, i = r[:, 0], r[:, 2], r[:, 3]
    dl = np.where(boost > 0, dlB, dlb) * 1e-9
    g = np.where(boost > 0, gb, 1.0)
    return g * L0 * (1 + s / 100 * (i - 5)) / (1 + 2 * dl * von / (i * L0 * 1e-6))


def fit(name, runs, fix):
    r = rows(runs)
    p0 = np.array([r[:, 4].mean(), 0.0, 1.0, 0.0, 0.0])
    free = [k for k in range(5) if k not in fix]

    def res(q):
        p = p0.copy()
        p[free] = q
        for k, v in fix.items():
            p[k] = v
        return (model(p, r) - r[:, 4]) / r[:, 5]

    sol = least_squares(res, p0[free])
    p = p0.copy()
    p[free] = sol.x
    for k, v in fix.items():
        p[k] = v
    J = sol.jac
    dof = max(1, len(r) - len(free))
    chi2 = float(np.sum(sol.fun ** 2))
    cov = np.linalg.pinv(J.T @ J) * max(1.0, chi2 / dof)
    err = np.full(5, np.nan)
    err[free] = np.sqrt(np.diag(cov))
    names = ["L0 uH", "slope %/A", "boost/buck gain", "dl buck ns", "dl boost ns"]
    fixs = ", ".join(f"{names[k]}={v}" for k, v in fix.items()) or "none"
    print(f"{name}: fixed {fixs}; chi2/dof {chi2:.1f}/{dof}")
    for k in range(5):
        print(f"   {names[k]:16s} {p[k]:9.3f} +- {err[k]:.3f}")


if __name__ == "__main__":
    for name, runs in (("fry", FRY), ("flat", FLAT)):
        fit(name, runs, {})                 # all free
        fit(name, runs, {2: 1.0})           # no gain gap: offsets must explain the level
        fit(name, runs, {3: 0.0, 4: 0.0})   # no on-time offsets: gain + slope only
        print()
