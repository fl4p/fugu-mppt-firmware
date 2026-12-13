import os
import sys

import numpy as np
import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "..", "etc"))
import cin_probe  # noqa: E402


def synth(legs, c=1e-3, leg_s=1.0, dt=0.02, lo=50.0, hi=60.0):
    """Triangle Vin sweep with P = P0 - C*V*dV/dt (eta 1), duty mirrors Vin."""
    n = int(leg_s / dt)
    v = np.concatenate([np.linspace(hi, lo, n) if k % 2 == 0 else np.linspace(lo, hi, n) for k in range(legs)])
    t = np.arange(len(v)) * dt
    p = 6.0 - c * v * np.gradient(v, t)
    return t, v, p, 100.0 - v


def test_probe_window_fits():
    t, v, p, d = synth(5)
    f = cin_probe.analyse(t, v, p, d, eta=1.0, drift=False)
    assert f["etaC"][0] == pytest.approx(1e-3, rel=0.05)


def test_two_legs_refused():
    t, v, p, d = synth(2, leg_s=13.0)
    with pytest.raises(SystemExit, match="the fit needs 4"):
        cin_probe.analyse(t, v, p, d, eta=1.0, drift=False)


def test_tracker_oscillation_refused():
    t, v, p, d = synth(16, leg_s=1.25, lo=53.3, hi=56.7)
    with pytest.raises(SystemExit, match="not a cin-probe"):
        cin_probe.analyse(t, v, p, d, eta=1.0, drift=False)
