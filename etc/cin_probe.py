#!/usr/bin/env python3
"""Input capacitance from Vin ramps in both directions (down-up-down hysteresis).

The converter's measured power while Vin ramps is the panel's plus what the input caps release:
P = eta * (P_pv(V) + s * C * d(V^2/2)/dt), s = +1 Vin falling, -1 rising. Bins of Vin give
P_meas(pass, bin) = P0(bin) + s * (eta*C * q + tau * P'(bin) * r) + drift, q = |dV^2/2| / T and
r = |dV| / T over the bin, tau the lag of P behind Vin. The fit is linear in P0, eta*C and a linear
irradiance drift. tau is fixed (default 0: both signals are a median of 3, a few ms lag is ~1 % of the
cap term) and trades off against C unless the bins straddle the MPP (--fit-tau).

Telemetry samples (median of 3, every 20 ms) only see the cap's energy when Vin settles slower than
that after each duty step. That holds in DCM (low power: tens of ms); a fast CCM settle hides it.

The cap term does not grow with power, so run it at low power (dawn, dusk, a few to ~30 W) with
passes of ~1 s: at 1 mF, 50 V and 15 V/s it is ~0.75 W.

    cin_probe.py plan --device fry --vin-hi 0.92 --vin-lo 0.7     # duties for Vin fractions of Voc (Influx)
    cin_probe.py run --ip 192.168.1.220 --d-a 400 --d-b 620 -o /tmp/cin.json   # needs lock.sh fry
    cin_probe.py fit --run /tmp/cin.json [--plot /tmp/cin.png]
    cin_probe.py fit --device fry --start 2026-12-08T16:50:00Z --end 2026-12-08T16:50:12Z

`run` drives `dc` in a triangle d_a -> d_b -> d_a ... (d_a = the higher Vin), then sends `mppt`
(also on error or Ctrl-C). Data come from the 20 ms `mppt` telemetry in InfluxDB (Ui, P, pwm_duty).

Limits of `run` (fry, 2026-12-07): a `dc` round trip takes ~300 ms, so passes are several seconds long
and the cap term is ~1 % of P, below the noise at a few W. Each `dc` is a full manual-mode transition
that also releases the charger's Vout pin (float -> vout_max). A ramp fast enough for a usable signal
needs the firmware to run it; `fit` works on any window with Vin ramps both ways.
"""
import argparse
import json
import os
import signal
import sys
import time
from datetime import datetime, timezone

import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)


# ---------------------------------------------------------------- data

def influx():
    from charge_watch import _env
    _env()
    import influxdb
    return influxdb.InfluxDBClient("tm.fabi.me", 8086, os.environ.get("INFLUX_HA_VAN_USER"),
                                   os.environ.get("INFLUX_HA_VAN_PASS"), "ha_van", timeout=30)


def _iso(t):
    return datetime.fromtimestamp(t, timezone.utc).strftime("%Y-%m-%dT%H:%M:%S.%fZ")


def _epoch(s):
    if isinstance(s, (int, float)):
        return float(s)
    return datetime.fromisoformat(s.replace("Z", "+00:00")).timestamp()


def fetch(device, t0, t1):
    """Telemetry points in [t0, t1] (epoch s) as arrays t, V (Ui), P, duty."""
    q = (f"SELECT Ui,P,pwm_duty FROM mppt WHERE device='{device}' "
         f"AND time >= '{_iso(t0)}' AND time <= '{_iso(t1)}' ORDER BY time")
    pts = [p for p in influx().query(q, epoch="ns").get_points()
           if p["Ui"] is not None and p["P"] is not None and p["pwm_duty"] is not None]
    if not pts:
        raise SystemExit(f"no telemetry for {device} in {_iso(t0)}..{_iso(t1)}")
    a = lambda k: np.array([p[k] for p in pts], float)
    return a("time") / 1e9, a("Ui"), a("P"), a("pwm_duty")


# ---------------------------------------------------------------- analysis

def _smooth(x, n):
    if len(x) < n:
        return x.copy()
    k = np.ones(n) / n
    pad = n // 2
    return np.convolve(np.pad(x, (pad, n - 1 - pad), mode="edge"), k, mode="valid")


def passes(t, d, min_pts=8):
    """Split by duty direction: [(i0, i1, s)], s = +1 duty rising (buck: Vin falling)."""
    ds = np.sign(np.diff(_smooth(d, 5)))
    out, i0, cur = [], 0, 0
    for i, s in enumerate(ds):
        if s == 0:
            continue
        if cur == 0:
            cur, i0 = s, i
        elif s != cur:
            # a short blip back does not end the pass
            j = i + 1 + np.flatnonzero(ds[i + 1:i + 4] == cur)
            if len(j):
                continue
            if i - i0 >= min_pts:
                out.append((i0, i + 1, int(cur)))
            cur, i0 = s, i
    if cur and len(d) - 1 - i0 >= min_pts:
        out.append((i0, len(d), int(cur)))
    return out


def bin_table(t, v, p, segs, nbins=8, trim=0.12):
    """Rows (pass, s, t_mid, Vmid, Pmean, q, r) for each pass over common Vin bins."""
    vs = _smooth(v, 5)
    lo = max(vs[a:b].min() for a, b, _ in segs)
    hi = min(vs[a:b].max() for a, b, _ in segs)
    if hi <= lo:
        raise SystemExit(f"passes share no Vin range ({lo:.2f} > {hi:.2f} V)")
    span = hi - lo
    edges = np.linspace(lo + trim * span, hi - trim * span, nbins + 1)
    ep = np.concatenate(([0.0], np.cumsum(0.5 * (p[1:] + p[:-1]) * np.diff(t))))  # energy, trapezoid
    rows = []
    for k, (a, b, _) in enumerate(segs):
        tt, vv = t[a:b], vs[a:b]
        sv = 1 if vv[-1] < vv[0] else -1  # Vin falling
        if sv > 0:
            env = np.minimum.accumulate(vv)
            tc = np.interp(edges, env[::-1], tt[::-1])
        else:
            env = np.maximum.accumulate(vv)
            tc = np.interp(edges, env, tt)
        for j in range(nbins):
            ta, tb = sorted((tc[j], tc[j + 1]))
            T = tb - ta
            if T <= 0:
                continue
            e0, e1 = edges[j], edges[j + 1]
            pmean = (np.interp(tb, t, ep) - np.interp(ta, t, ep)) / T
            rows.append((k, sv, 0.5 * (ta + tb), 0.5 * (e0 + e1), pmean,
                         abs(e1 * e1 - e0 * e0) / (2 * T), abs(e1 - e0) / T))
    return np.array(rows), edges


def fit(rows, drift=True, tau=0.0):
    """Least squares; returns dict with eta*C, tau (fixed unless None), drift and their 1-sigma errors."""
    kp, s, tm, vm, pm, q, r = rows.T
    vb = np.unique(vm)
    kb = np.searchsorted(vb, vm)
    pbar = np.array([pm[kb == j].mean() for j in range(len(vb))])
    dp = np.gradient(pbar, vb) if len(vb) > 1 else np.zeros_like(pbar)
    cols = [(kb == j).astype(float) for j in range(len(vb))]
    names = [f"P0_{j}" for j in range(len(vb))]
    y = pm - (0 if tau is None else s * dp[kb] * r * tau)
    cols.append(s * q)
    names.append("etaC")
    if tau is None:
        cols.append(s * dp[kb] * r)
        names.append("tau")
    if drift:
        cols.append((tm - tm.mean()) * pbar[kb])
        names.append("drift")
    A = np.column_stack(cols)
    x, *_ = np.linalg.lstsq(A, y, rcond=None)
    res = y - A @ x
    dof = max(len(y) - len(x), 1)
    s2 = float(res @ res) / dof
    try:
        cov = s2 * np.linalg.inv(A.T @ A)
        err = np.sqrt(np.clip(np.diag(cov), 0, None))
    except np.linalg.LinAlgError:
        err = np.full(len(x), np.nan)
    out: dict = {n: (float(v), float(e)) for n, v, e in zip(names, x, err) if not n.startswith("P0_")}
    if tau is not None:
        out["tau"] = (float(tau), 0.0)
    out.update(rms=float(np.sqrt(s2)), n=int(len(pm)), dof=int(dof), vbins=vb, pbar=pbar,
               signal=float(np.median(np.abs(x[names.index("etaC")] * q) / np.maximum(pm, 1e-6))),
               resid=res)
    return out


def analyse(t, v, p, d, nbins=8, eta=0.97, drift=True, plot=None, tau=0.0):
    segs = passes(t, d)
    ns = [s for *_, s in segs]
    if 1 not in ns or -1 not in ns:
        raise SystemExit(f"need passes in both directions, got {ns}")
    rows, edges = bin_table(t, v, p, segs, nbins)
    f = fit(rows, drift, tau)
    c, ce = f["etaC"]
    tau, te = f["tau"]
    print(f"passes: {len(segs)} ({''.join('D' if s > 0 else 'U' for s in ns)} in Vin), "
          f"Vin bins {edges[0]:.2f}..{edges[-1]:.2f} V x{nbins}, rows {f['n']}")
    print(f"C_in  = {c / eta * 1e3:.3f} +- {ce / eta * 1e3:.3f} mF  (eta*C {c * 1e3:.3f}, eta {eta})")
    print(f"tau   = {tau * 1e3:.2f} +- {te * 1e3:.2f} ms  (P behind Vin{'' if te else ', fixed'})")
    if "drift" in f:
        print(f"drift = {f['drift'][0] * 100:.3f} +- {f['drift'][1] * 100:.3f} %/s")
    print(f"rms residual {f['rms']:.3f} W, cap term / P median {f['signal'] * 100:.1f} %")
    for k, (a, b, s) in enumerate(segs):
        dv = (v[b - 1] - v[a]) / max(t[b - 1] - t[a], 1e-3)
        print(f"  pass {k}: {'D' if s > 0 else 'U'} {t[b - 1] - t[a]:.2f} s, Vin {v[a]:.1f}->{v[b - 1]:.1f} V "
              f"({dv:+.1f} V/s), P {p[a:b].mean():.2f} W")
    if plot:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
        fig, ax = plt.subplots(1, 2, figsize=(12, 4.5))
        for k, (a, b, s) in enumerate(segs):
            ax[0].plot(v[a:b], p[a:b], ".", ms=3, label=f"pass {k} {'D' if s > 0 else 'U'}")
        for e in edges:
            ax[0].axvline(e, color="0.85", lw=0.6)
        ax[0].set_xlabel("Vin [V]"), ax[0].set_ylabel("P [W]"), ax[0].legend(fontsize=7)
        ax[0].set_title(f"C_in {c / eta * 1e3:.2f} ± {ce / eta * 1e3:.2f} mF, τ {tau * 1e3:.1f} ms")
        ax[1].plot(t - t[0], v, lw=0.8, label="Vin")
        a2 = ax[1].twinx()
        a2.plot(t - t[0], p, lw=0.6, color="C1", label="P")
        ax[1].set_xlabel("t [s]"), ax[1].set_ylabel("Vin [V]"), a2.set_ylabel("P [W]")
        fig.tight_layout()
        fig.savefig(plot, dpi=110)
        print(f"plot: {plot}")
    return f


# ---------------------------------------------------------------- device

def schedule(d_a, d_b, npass, pass_s, step_s):
    n = max(2, round(pass_s / step_s))
    ramp = np.linspace(d_a, d_b, n + 1)
    seq = [int(round(x)) for x in ramp]
    for k in range(1, npass):
        r = ramp[::-1] if k % 2 else ramp
        seq += [int(round(x)) for x in r[1:]]
    return seq


def cmd_run(args):
    import fugu_console as fc
    fc.load_env_file()
    if args.d_a >= args.d_b:
        raise SystemExit("--d-a (higher Vin) must be the smaller duty")
    seq = schedule(args.d_a, args.d_b, args.passes, args.pass_s, args.step_ms / 1e3)
    targs = argparse.Namespace(ble_proxy=None, ble=None, address=None, name=args.name, adapter=None,
                               mqtt=args.mqtt, mqtt_port=int(os.environ.get("MQTT_PORT", "1883")),
                               mqtt_user=os.environ.get("MQTT_USER", "pv"),
                               mqtt_pass=os.environ.get("MQTT_PASS"), mqtt_readonly=False,
                               tls=None, ip=args.ip, port=args.port, baud=115200, tele=False)
    if args.mqtt and not args.name:
        raise SystemExit("--mqtt needs --name")
    guard = fc.LockGuard(note="cin_probe ramp", transport=fc.transport_label(targs))
    con = fc.Console(fc.make_transport(targs), wait_banner=bool(args.ip))
    host = fc.query_hostname(con, timeout=6.0)
    if not host:
        raise SystemExit("could not read the hostname")
    if not guard.allowed(f"dc {seq[0]}", host):
        return 1
    print(f"{host}: {len(seq)} steps, duty {args.d_a}<->{args.d_b}, {args.passes} passes of {args.pass_s} s")
    log, ok, restored = [], False, False

    def restore(*_):
        nonlocal restored
        if restored:
            return
        restored = True
        guard.record("mppt", host)
        r = con.command("mppt", timeout=6)
        print(f"mppt -> {'OK' if r.ok else 'FAILED: ' + r.text.strip()}")

    signal.signal(signal.SIGTERM, lambda *_: (restore(), sys.exit(143)))
    try:
        guard.record(f"dc {seq[0]} (cin_probe, {len(seq)} steps)", host)
        r = con.command(f"dc {seq[0]}", timeout=6)
        if not r.ok:
            raise RuntimeError(f"dc {seq[0]}: {r.text.strip()}")
        time.sleep(args.settle)
        # one at a time: each dc is a full manual-mode transition with ~3 log lines; a pipelined burst
        # (20/s over telnet) ran fry out of heap (wifi/tcpip alloc failures, 2026-12-07)
        t0 = time.time()
        for i, d in enumerate(seq):
            tw = t0 + i * args.step_ms / 1e3
            if time.time() < tw:
                time.sleep(tw - time.time())
            r = con.command(f"dc {d}", timeout=3)
            log.append((time.time(), d))
            if not r.ok:
                raise RuntimeError(f"dc {d}: {r.text.strip() or 'no reply'}")
        print(f"ramp done in {log[-1][0] - t0:.2f} s (plan {(len(seq) - 1) * args.step_ms / 1e3:.2f} s)")
        ok = True
    except (Exception, KeyboardInterrupt) as e:
        print(f"aborted: {e}", file=sys.stderr)
    finally:
        restore()
        con.close()
        guard.close()
    if log:
        meta = dict(device=host, t0=log[0][0] - args.settle - 0.5, t1=log[-1][0] + 0.5, d_a=args.d_a,
                    d_b=args.d_b, passes=args.passes, pass_s=args.pass_s, step_ms=args.step_ms,
                    steps=log, complete=ok)
        with open(args.out, "w") as f:
            json.dump(meta, f)
        print(f"run record: {args.out} (fit after the telemetry lands: cin_probe.py fit --run {args.out})")
    return 0 if ok else 1


def cmd_plan(args):
    q = (f"SELECT Ui,P,pwm_duty FROM mppt WHERE device='{args.device}' AND time > now() - {args.since} "
         f"ORDER BY time")
    pts = [x for x in influx().query(q).get_points() if None not in (x["Ui"], x["pwm_duty"], x["P"])]
    if not pts:
        raise SystemExit("no telemetry")
    v = np.array([x["Ui"] for x in pts])
    d = np.array([x["pwm_duty"] for x in pts])
    p = np.array([x["P"] for x in pts])
    voc = v[d == 0].max() if (d == 0).any() else v.max()
    on = d > 0
    print(f"{args.device}: {len(pts)} points, Voc ~{voc:.1f} V, P now {p[-1]:.1f} W, max {p.max():.1f} W, "
          f"duty seen {d[on].min() if on.any() else 0:.0f}..{d.max():.0f}")
    for f in (args.vin_hi, args.vin_lo):
        vt = f * voc
        m = on & (np.abs(v - vt) < max(0.5, 0.01 * voc))
        print(f"  Vin {f:.2f} Voc = {vt:.1f} V: duty " +
              (f"{np.median(d[m]):.0f} (n={m.sum()}, P {np.median(p[m]):.1f} W)" if m.any() else "not seen"))
    return 0


def cmd_fit(args):
    if args.run:
        meta = json.load(open(args.run))
        dev, t0, t1 = meta["device"], meta["t0"], meta["t1"]
    else:
        dev, t0, t1 = args.device, _epoch(args.start), _epoch(args.end)
    t, v, p, d = fetch(dev, t0, t1)
    analyse(t, v, p, d, args.bins, args.eta, not args.no_drift, args.plot, None if args.fit_tau else args.tau)
    return 0


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    r = sub.add_parser("run", help="drive the duty triangle")
    r.add_argument("--ip"), r.add_argument("-p", "--port"), r.add_argument("--name")
    r.add_argument("--mqtt", nargs="?", const=os.environ.get("MQTT_HOST"))
    r.add_argument("--d-a", type=int, required=True, help="low duty (high Vin) end")
    r.add_argument("--d-b", type=int, required=True, help="high duty (low Vin) end")
    r.add_argument("--passes", type=int, default=5)
    r.add_argument("--pass-s", type=float, default=1.0)
    r.add_argument("--step-ms", type=float, default=50)
    r.add_argument("--settle", type=float, default=1.0)
    r.add_argument("-o", "--out", default="/tmp/cin_probe.json")
    pl = sub.add_parser("plan", help="duties for Vin fractions of Voc from recent telemetry")
    pl.add_argument("--device", required=True), pl.add_argument("--since", default="30m")
    pl.add_argument("--vin-hi", type=float, default=0.92), pl.add_argument("--vin-lo", type=float, default=0.7)
    f = sub.add_parser("fit", help="fit C_in from telemetry")
    f.add_argument("--run"), f.add_argument("--device"), f.add_argument("--start"), f.add_argument("--end")
    f.add_argument("--bins", type=int, default=8), f.add_argument("--eta", type=float, default=0.97)
    f.add_argument("--no-drift", action="store_true"), f.add_argument("--plot")
    f.add_argument("--tau", type=float, default=0.0, help="fixed lag of P behind Vin [s]")
    f.add_argument("--fit-tau", action="store_true", help="fit the lag (needs a range across the MPP)")
    args = ap.parse_args()
    return {"run": cmd_run, "plan": cmd_plan, "fit": cmd_fit}[args.cmd](args)


if __name__ == "__main__":
    sys.exit(main())
