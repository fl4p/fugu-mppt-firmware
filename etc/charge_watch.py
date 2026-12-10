#!/usr/bin/env python3
"""Read-only charge watch for fry/flat: charger state from InfluxDB, error lines from the havan console log.

Never talks to the converters. Per device it prints the last telemetry age, power, Vout, the charger state
(`chg`), the balance counter (`bal`/--hold), the BMS highest cell (latest and max over --since), its age
and Ah since full. Flags: cell above --vmax, BMS data stale (the firmware omits vcell then), no telemetry, silent for 120 s
(20 min below 5 W, where telemetry thins to ~4 points/h), no charger row while converting,
and console log lines `ota_mqtt.RE_FAULT` matches (ADC stall, INA timeout, loop latency, protection backoff
other than sweep-no-mpp/term-restored and an idle (< 0.5 A) minpulse-M stop at dusk, panic, non-SW reset), and
the charger's stale-BMS lines (stale-full hold-off, its releases, a restored latch dropped for BMS data n/a).
A failed InfluxDB query or log read is a flag too, never OK. Exit 1 when anything is flagged.

  .venv/bin/python3 etc/charge_watch.py                       # fry,flat, last 30 min
  .venv/bin/python3 etc/charge_watch.py --follow 300 --hold 14400
"""
import argparse
import os
import re
import subprocess
import sys
import time
from datetime import datetime, timezone

CHG = {0: "charging", 1: "CV hold", 2: "balance hold", 3: "partial hold", 4: "cold-blocked", 5: "float"}
SILENT_S = 120
IDLE_W, IDLE_SILENT_S = 5.0, 1200  # idle converters send ~4 points/h, the every-40th charger row far less

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ota_mqtt import RE_FAULT  # noqa: E402  same fault lines the OTA verify watch flags
# the buck's LS min pulse stop (mppt.h) at dusk, Vin near Vout and ~0 A: designed, not a fault
MINPULSE = re.compile(r"\(I ([-\d.]+)\) at the LS min pulse ratio limit")
MINPULSE_IDLE_A, MINPULSE_PAIR_S = 0.5, 1.0
LOG_LINE = re.compile(r"^(\S+ \S+)\s+(\S+): (.*)$")
# the charger reacting to a stale BMS feed: hold-off, its releases and renewed hold-offs, a restored latch dropped
STALE = re.compile(r"BMS cells stale near full|stale-full hold-off released|stale-full: converter held off again|"
                   r"restored termination released: BMS data n/a")


def since_s(since):
    """'30m' -> 1800 (s, m, h, d)."""
    m = re.fullmatch(r"(\d+)([smhd])", since)
    if not m:
        raise ValueError(f"--since {since!r}: expected <n>s|m|h|d")
    return int(m[1]) * {"s": 1, "m": 60, "h": 3600, "d": 86400}[m[2]]


def _log_t(ts):
    try:
        return datetime.strptime(ts, "%Y-%m-%d %H:%M:%S,%f").replace(tzinfo=timezone.utc).timestamp()
    except ValueError:
        return None


def log_coverage(lines):
    """(first line time, {device: last line time}) of the log lines (UTC epoch s)."""
    first, last = None, {}
    for ln in lines:
        m = LOG_LINE.match(ln)
        t = m and _log_t(m[1])
        if t:
            first = first or t
            last[m[2]] = t
    return first, last


def log_flags(lines, devices, t_min, now):
    """Flags for a log that does not reach back to t_min or has gone quiet for a device."""
    first, last = log_coverage(lines)
    if first is None:
        return {d: ["log: no timestamped lines"] for d in devices}
    out = {d: [] for d in devices}
    for d in devices:
        if first > t_min:
            out[d].append(f"log covers only {(now - first) / 60:.0f} of {(now - t_min) / 60:.0f} min")
        t = last.get(d)
        if t is None or now - t > SILENT_S:
            out[d].append("log: no line from this device in the scanned log" if t is None
                          else f"log: last line {now - t:.0f}s ago")
    return out


def log_errors(lines, devices, t_min=0.0):
    """{device: [(ts, msg)]} for fault lines of the given devices logged at or after t_min (UTC epoch s)."""
    out = {d: [] for d in devices}
    idle_stop = {}
    for ln in lines:
        m = LOG_LINE.match(ln)
        t = m and _log_t(m[1])
        if m and m[2] in out and "LS min pulse ratio limit" in m[3]:
            mp = MINPULSE.search(m[3])
            try:
                idle = bool(mp) and abs(float(mp[1])) < MINPULSE_IDLE_A
            except ValueError:
                idle = False
            idle_stop[m[2]] = t if idle and t else None
        if m and t_min and t and t < t_min:
            continue
        f = m and m[2] in out and (RE_FAULT.search(m[3]) or STALE.search(m[3]))
        if f and f[0].lower() != "rebooting":  # an OTA or `restart` reboot; the reset reason line follows
            ts = idle_stop.pop(m[2], None) if "[minpulse-M]" in m[3] else None
            if ts and t and 0 <= t - ts <= MINPULSE_PAIR_S:
                continue
            out[m[2]].append((m[1], m[3].strip()))
    return out


def flags(row, vmax, now):
    """Flags for one device row (dict from query()); empty list = OK."""
    f = []
    if row.get("error"):
        return [f"influx: {row['error']}"]
    t = row.get("t_last")
    if t is None:
        return ["no telemetry"]
    p = row.get("P")
    idle = p is not None and p < IDLE_W
    if now - t > (IDLE_SILENT_S if idle else SILENT_S):
        f.append(f"silent {now - t:.0f}s (BLE backup link, CLAUDE.md)")
    if row.get("chg") is None and not idle:
        f.append("no charger row in window")
    vc, vmx = row.get("vcell"), row.get("vcell_max")
    if vc is None and row.get("chg") is not None:
        f.append("no BMS cell voltage (stale)")
    for v in (vc, vmx):
        if v is not None and v > vmax:
            f.append(f"cell {v:.3f} V > {vmax:.2f}")
            break
    return f


def _env():
    """INFLUX_HA_VAN_* from the main checkout's .claude/memory/secrets.env unless already set."""
    if os.environ.get("INFLUX_HA_VAN_USER"):
        return
    here = os.path.dirname(os.path.abspath(__file__))
    try:
        common = subprocess.run(["git", "-C", here, "rev-parse", "--path-format=absolute", "--git-common-dir"],
                                capture_output=True, text=True).stdout.strip()
    except OSError:
        common = ""
    for root in (os.path.join(here, ".."), os.path.dirname(common) if common else None):
        try:
            for ln in open(os.path.join(root, ".claude", "memory", "secrets.env")):
                k, _, v = ln.strip().removeprefix("export ").partition("=")
                if k.startswith("INFLUX_HA_VAN_"):
                    os.environ.setdefault(k, v.strip("'\""))
            return
        except (OSError, TypeError):
            pass


def _ts(s):
    return datetime.fromisoformat(s.replace("Z", "+00:00")).timestamp()


def query(devices, since):
    _env()
    if not os.environ.get("INFLUX_HA_VAN_USER"):
        return {d: {"error": "no INFLUX_HA_VAN_USER/_PASS (env or .claude/memory/secrets.env)"} for d in devices}
    try:
        import influxdb
    except ImportError as e:
        return {d: {"error": str(e)} for d in devices}
    cl = influxdb.InfluxDBClient("tm.fabi.me", 8086, os.environ.get("INFLUX_HA_VAN_USER"),
                                 os.environ.get("INFLUX_HA_VAN_PASS"), "ha_van", timeout=20)
    rows = {}
    for d in devices:
        row = {}
        try:
            w = f"device='{d}' AND time > now() - {since}"
            last = list(cl.query(f"SELECT P,Uo,I FROM mppt WHERE {w} ORDER BY time DESC LIMIT 1").get_points())
            if last:
                row.update(t_last=_ts(last[0]["time"]), P=last[0]["P"], Uo=last[0]["Uo"], I=last[0]["I"])
            c = list(cl.query(f"SELECT chg,bal,vcell,bms_age,ah_full FROM mppt WHERE {w} AND chg >= 0 "
                              f"ORDER BY time DESC LIMIT 1").get_points())
            if c:
                row.update({k: c[0][k] for k in ("chg", "bal", "vcell", "bms_age", "ah_full")}, t_chg=_ts(c[0]["time"]))
            mx = list(cl.query(f"SELECT max(vcell) FROM mppt WHERE {w}").get_points())
            row["vcell_max"] = mx[0]["max"] if mx else None
        except Exception as e:
            row = {"error": f"{type(e).__name__}: {e}"}
        rows[d] = row
    return rows


def read_log(host, n):
    r = subprocess.run(["ssh", "-o", "ConnectTimeout=10", "-o", "BatchMode=yes", host,
                        f"cd pv && cat $(ls fugu_console.log.1 2>/dev/null) fugu_console.log | tail -n {int(n)}"], capture_output=True, text=True, timeout=60)
    if r.returncode != 0:
        raise RuntimeError(r.stderr.strip()[-200:] or f"ssh exit {r.returncode}")
    return r.stdout.splitlines()


def fmt(v, f):
    return "-" if v is None else format(v, f)


def run_once(a, devices):
    now = time.time()
    rows = query(devices, a.since)
    try:
        lines = read_log(a.log_host, a.log_lines)
        t_min = now - since_s(a.since)
        errs, lfl = log_errors(lines, devices, t_min), log_flags(lines, devices, t_min, now)
    except Exception as e:
        errs, lfl = {d: [] for d in devices}, {d: [f"log unread: {e}"] for d in devices}
    bad = False
    print(datetime.now(timezone.utc).strftime("%Y-%m-%d %H:%M:%SZ"))
    for d in devices:
        r = rows[d]
        fl = flags(r, a.vmax, now)
        fl += lfl[d]
        fl += [f"log {ts}: {msg[:120]}" for ts, msg in errs[d][-a.max_log:]]
        if len(errs[d]) > a.max_log:
            fl.append(f"log: {len(errs[d]) - a.max_log} more error lines")
        bad |= bool(fl)
        chg = r.get("chg")
        st = CHG.get(int(chg), f"?{chg}") if chg is not None else "-"
        bal = f" bal {fmt(r.get('bal'), '.0f')}/{a.hold}s" if chg == 2 or (r.get("bal") or 0) > 0 else ""
        age = f"{max(0, now - r['t_last']):.0f}s" if r.get("t_last") else "-"
        print(f"  {d:5} {'OK  ' if not fl else 'FLAG'} age {age:>5}  P {fmt(r.get('P'), '6.1f')} W  "
              f"Vout {fmt(r.get('Uo'), '.2f')}  {st}{bal}  vcell {fmt(r.get('vcell'), '.3f')} "
              f"(max {fmt(r.get('vcell_max'), '.3f')}/{a.since})  bms {fmt(r.get('bms_age'), '.0f')}s  "
              f"ah_full {fmt(r.get('ah_full'), '.1f')}")
        for x in fl:
            print(f"        ! {x}")
    return bad


def main():
    ap = argparse.ArgumentParser(description="Read-only charge watch for fry/flat")
    ap.add_argument("--device", default="fry,flat")
    ap.add_argument("--since", default="30m", help="InfluxDB window for the latest rows and max vcell")
    ap.add_argument("--vmax", type=float, default=3.55, help="flag a BMS cell above this (V)")
    ap.add_argument("--hold", type=int, default=7200, help="balance hold length (charger.conf balance_hold_s)")
    ap.add_argument("--log-host", default="havan-ts")
    ap.add_argument("--log-lines", type=int, default=80000, help="console log lines to scan (current + .1 file; ~5600/h)")
    ap.add_argument("--max-log", type=int, default=5, help="error lines shown per device")
    ap.add_argument("--follow", type=int, metavar="S", help="repeat every S seconds")
    a = ap.parse_args()
    devices = [d for d in a.device.split(",") if d]
    since_s(a.since)
    while True:
        bad = run_once(a, devices)
        if not a.follow:
            return 1 if bad else 0
        time.sleep(a.follow)


if __name__ == "__main__":
    sys.exit(main())
