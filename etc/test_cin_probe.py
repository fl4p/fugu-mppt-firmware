#!/usr/bin/env python3
"""Host test of etc/cin_probe.py's fit on synthetic telemetry.

A buck in DCM (the low-power regime the probe runs in) at a staircase duty triangle (cin_probe.schedule): the
input caps integrate I_pv(V) - I_conv(V, D), the panel I = Isc (1 - exp((V - Voc)/Vt)), I_conv = D^2 Tsw (V - Vout)
/ 2L. The measured P is eta V I_conv, with a lag tau and an irradiance drift; V and P get noise and a median of 3,
sampled every 20 ms; duty steps land with host latency jitter. Checks the fitted C_in
against the true one, also with lag, drift and noise, and that the fit fails loudly without an up pass.

    .venv/bin/python3 etc/test_cin_probe.py
"""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import cin_probe as cp  # noqa: E402

VOUT, PMAX, ETA, L, TSW = 26.5, 1330, 0.97, 76.5e-6, 1 / 39e3


def med3(x):
    y = x.copy()
    y[1:-1] = np.median(np.stack([x[:-2], x[1:-1], x[2:]]), axis=0)
    return y


def synth(c=1e-3, tau=0.0, drift=0.0, sp=0.0, sv=0.0, isc=0.25, voc=60.0, d_a=330, d_b=410, passes=5,
          pass_s=1.0, step_ms=50, jitter_ms=8.0, seed=1):
    """DCM buck at a staircase duty: C dV/dt = I_pv(V) - I_conv, I_conv = D^2 Tsw (V - Vout) / 2L."""
    rng = np.random.default_rng(seed)
    seq = cp.schedule(d_a, d_b, passes, pass_s, step_ms / 1e3)
    seq = [seq[0]] * 40 + seq + [seq[-1]] * 20
    dt = 5e-5
    n = int(len(seq) * step_ms / 1e3 / dt)
    t = np.arange(n) * dt
    ts = np.arange(len(seq)) * step_ms / 1e3 + np.abs(rng.normal(0, jitter_ms / 1e3, len(seq)))  # host latency
    d = np.array(seq)[np.clip(np.searchsorted(ts, t, side="right") - 1, 0, len(seq) - 1)]
    g = 1 + drift * (t - t.mean())
    v, pin = np.empty(n), np.empty(n)
    x = voc * 0.95
    for i in range(n):
        dd = d[i] / PMAX
        ic = dd * dd * TSW * max(x - VOUT, 0) / (2 * L)
        ipv = g[i] * isc * (1 - np.exp((x - voc) / 1.5))
        v[i], pin[i] = x, x * ic
        x += dt * (ipv - ic) / c
    pm = ETA * np.interp(t - tau, t, pin)
    k = np.arange(int(1.0 / dt) + 37, n, int(0.02 / dt))
    vs = med3(v[k] + rng.normal(0, sv, len(k))) if sv else med3(v[k])
    ps = med3(pm[k] + rng.normal(0, sp, len(k))) if sp else med3(pm[k])
    return t[k] + 1.8e9, vs, ps, d[k].astype(float)


def run_fit(fit_tau=False, **kw):
    t, v, p, d = synth(**kw)
    return cp.analyse(t, v, p, d, eta=ETA, tau=None if fit_tau else 0.0)


class T(unittest.TestCase):
    def check(self, c, tol, **kw):
        f = run_fit(c=c, **kw)
        got = f["etaC"][0] / ETA
        self.assertLess(abs(got - c), tol * c, f"C {got * 1e3:.3f} mF vs {c * 1e3:.3f}")
        return f

    def test_clean(self):
        self.check(1e-3, 0.08)

    def test_values(self):
        for c in (0.47e-3, 2.2e-3):
            self.check(c, 0.08)

    def test_lag(self):
        self.check(1e-3, 0.12, tau=0.005)  # fixed tau=0 tolerates a few ms
        f = self.check(1e-3, 0.15, tau=0.03, fit_tau=True, d_a=250)  # across the MPP
        self.assertGreater(f["tau"][0], 0.01)

    def test_drift(self):
        self.check(1e-3, 0.12, drift=0.01)

    def test_noise(self):
        errs = []
        for s in range(6):
            f = run_fit(c=1e-3, sp=0.07, sv=0.05, seed=s, tau=0.005, drift=0.003)
            errs.append(f["etaC"][0] / ETA - 1e-3)
            self.assertTrue(np.isfinite(f["etaC"][1]))
        self.assertLess(abs(np.mean(errs)), 0.15e-3, f"bias {np.mean(errs) * 1e3:.3f} mF")
        self.assertLess(np.std(errs), 0.3e-3)

    def test_weak_signal_flagged(self):
        f = run_fit(c=0.05e-3)  # cap term ~0.2 % of P
        self.assertFalse(f["reliable"])
        self.assertTrue(run_fit(c=1e-3)["reliable"])

    def test_negative_c_flagged(self):
        t, v, p, d = synth()
        q = np.gradient(v ** 2 / 2, t)  # flip a 1 mF cap term: large signal, nonphysical sign
        f = cp.analyse(t, v, p + 2 * ETA * 1e-3 * q, d)
        self.assertLess(f["etaC"][0], 0)
        self.assertGreater(f["signal"], cp.MIN_SIGNAL)
        self.assertFalse(f["reliable"])

    def test_one_direction_fails(self):
        t, v, p, d = synth(passes=1)
        with self.assertRaises(SystemExit):
            cp.analyse(t, v, p, d)


if __name__ == "__main__":
    unittest.main()
