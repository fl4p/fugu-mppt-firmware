#!/usr/bin/env python3
"""A per scope unit of the iout channel from captures that carry telemetry.json: 1 s bin means of the scope's iout
against the InfluxDB `mppt` I over the same seconds, least-squares line (the scope sends |INA226 current register| / 3).

  lsb_fit.py DATA_DIR CAPDIR...
"""
import datetime as dt, glob, json, os, sys
import numpy as np

I_LSB = 35 / 32768 * 3


def fit(p):
    cj = json.load(open(p + '/capture.json'))
    f, = glob.glob(p + '/iout_*.npz')
    x = np.load(f)['v'].astype(float)
    fs, t0 = cj['channels']['iout']['rate_hz'], cj['t_start']
    s = json.load(open(p + '/telemetry.json'))['results'][0]['series'][0]
    ci = s['columns'].index('I')
    tt = np.array([dt.datetime.fromisoformat(r[0].replace('Z', '+00:00')).timestamp() for r in s['values']])
    tel = np.array([r[ci] if r[ci] is not None else np.nan for r in s['values']], float)
    ts = t0 + np.arange(x.size) / fs
    bins = np.arange(max(ts[0], tt[0]), min(ts[-1], tt[-1]) - 1, 1.0)
    a = np.array([x[(ts >= b) & (ts < b + 1)].mean() for b in bins])
    b = np.array([np.nanmean(tel[(tt >= q) & (tt < q + 1)]) if ((tt >= q) & (tt < q + 1)).any() else np.nan for q in bins])
    ok = np.isfinite(a) & np.isfinite(b)
    k, c = np.polyfit(a[ok], b[ok], 1)
    r = np.corrcoef(a[ok], b[ok])[0, 1]
    return ok.sum(), k, c, r, a[ok].mean(), b[ok].mean()


if __name__ == '__main__':
    for d in sys.argv[2:]:
        n, k, c, r, am, bm = fit(os.path.join(sys.argv[1], d))
        print(f"{d}: n {n} s, I = {c:+.3f} A + {k * 1e3:+.2f} mA x scope (r {r:+.3f}); means scope {am:.1f}, I {bm:.3f} A,"
              f" mean ratio {bm / am * 1e3:.2f} mA/unit (I_LSB {I_LSB * 1e3:.2f})")
