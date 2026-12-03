#!/usr/bin/env python3
"""Unattended measure-coil runs on havan: dc 0, measure-coil, mppt per step, mppt always last.

Runs next to the broker, so a sleeping client machine cannot strand a converter in manual
duty 0. Each step: gate (deadline, panel voltage), `dc 0`, the measure-coil command, wait for
its end, then `mppt` until a status line shows the device out of manual mode (the firmware
refuses `mppt` and prints no status line while a measurement runs, so this keeps trying for
`restore_s`). A fault, abort or refusal stops the remaining steps. Every touched device gets
`mppt` on exit, also on exceptions and SIGTERM.

`--boost HOST[=PRECHARGE]` runs HOST's steps in boost (battery to panel): before its first step
the device gets `converter.conf topo boost` and `tracker.conf target_duty_cycle 0` and restarts;
after its last step (or on any exit) both are reverted and it restarts again, then `mppt`.
PRECHARGE (e.g. `psu 28`) is sent before each step for a board whose firmware precharge does not
close the backflow switch. A step counts as done only with a result line (`L = ` or `peak LS`):
the firmware prints `done` after a refusal too.

The step `vincal [d0 d1 step]` (boost hosts only, after the precharge) calibrates the panel-side voltage:
`ovset 60`, `bf 1`, `sync forced!`, then rising duty steps (default 0.10-0.50 by 0.05 of the timer period that `pwm-freq`
reports), each read with `sensor avg`; then `dc 0` (an immediate stop), `sync off`, `ovset 0`, `bf 0`. In forced
CCM at low current Vbat/Vpanel = (1 - c)/k - D/k, so the slope gives the panel reading's gain k whatever the duty
offset c. It never steps the panel side past 58 V (below a dark string's forward knee) and logs `vincal: k=...`.

The marker file says `ok` only when every step ended and every device was restored.
`--watchdog` sends `mppt` to the listed devices unless the marker says `ok`: the backstop for
a runner that was killed, hung, or could not restore.

    coil_night.py --env fugu-tools/mqtt.env --step "fry:measure-coil l0" --step "flat:measure-coil l0"
    coil_night.py --env fugu-tools/mqtt.env --boost "fry=psu 28" --boost flat --step "fry:measure-coil l0" ...
    coil_night.py --env fugu-tools/mqtt.env --watchdog fry,flat --marker /tmp/coil-night.done
"""
import argparse
import datetime as dt
import math
import os
import queue
import re
import signal
import socket
import sys
import time

TOPIC = "pv/log/+"
DONE_RE = re.compile(r"measure-coil: done")
ABORT_RE = re.compile(r"aborting|did not follow|stop conversion first|expects|restore failed|still on after")
FAULT_RE = re.compile(r"TRIP|shutdown|ADC stall|timeout!|latency high|Vout-OV|panic|Never got a sample")
VIN_RE = re.compile(r"\bV=\s*(-?[\d.]+)/")
VV_RE = re.compile(r"\bV=\s*(-?[\d.]+)/\s*(-?[\d.]+)")
RESULT_RE = re.compile(r"measure-coil: (L = |peak LS )")
BOOTED_RE = re.compile(r"main: setup\(\) done")
SENS_RE = re.compile(r"sens: (.*)")
PERIOD_RE = re.compile(r"pwm-freq [\d.]+ Hz period_ticks=(\d+) ")
SYNC_RE = re.compile(r"forced pwm (on \(ungated\)|\w+) \(D=(-?[\d.]+)")
HEALTH_RE = re.compile(r"ADC stall|timeout!|latency high|panic|Never got a sample")  # not a converter protection
VINCAL_LIMIT = 58.0  # V, panel side: below a dark string's forward knee; ovset 60 backs it up
VINCAL_KMAX, VINCAL_CMAX = 1.1, 0.03  # prediction envelope: panel/battery reading ratio, duty offset
CONF_RE = re.compile(r"Conf '[^']*/(converter\.conf:topo|tracker\.conf:target_duty_cycle)' = '([^']*)'")


def parse_sens(line):
    """{name: value} from a `sensor avg` line (`sens: vin=26.6100 vout=33.2000 ...`), None for any other line."""
    m = SENS_RE.search(line)
    if not m:
        return None
    out = {}
    for kv in m.group(1).split():
        k, _, v = kv.partition("=")
        try:
            out[k] = float(v)
        except ValueError:
            pass
    return out


def sens_ok(v):
    """A `sensor avg` reading usable for vincal: finite vin/vout/iin, battery 18..32 V, panel side 0..65 V."""
    try:
        return 18 < v["vin"] < 32 and 0 < v["vout"] < 65 and math.isfinite(v["iin"])
    except (KeyError, TypeError):
        return False


def vincal_duties(cmd):
    """Duty steps of `vincal [d0 d1 step]` (fractions of the PWM period); ValueError unless 0 < d0 < d1 <= 0.6 and
    step > 0. The last step never passes d1."""
    nums = [float(t) for t in cmd.split()[1:]]
    if len(nums) > 3:
        raise ValueError(f"vincal: at most d0 d1 step, got {cmd!r}")
    d0, d1, st = (nums + [0.10, 0.50, 0.05][len(nums):])[:3]
    if not (math.isfinite(d0 + d1 + st) and 0 < d0 < d1 <= 0.6 and st > 0):
        raise ValueError(f"vincal: need 0 < d0 < d1 <= 0.6 and step > 0, got {cmd!r}")
    out = [round(d0 + i * st, 4) for i in range(int((d1 - d0) / st + 1e-9) + 1)]
    return [d for d in out if d <= d1 + 1e-9]


def fit_vincal(rows, r_bound=0.05):
    """Panel/battery reading-gain ratio k from forced-CCM boost steps at low current.
    rows: (D, Vl battery, Vh panel read, Il battery current); D = ctrl counts / full timer period (`dutyCtrlEff`).
    Model: Vl = Vh_true (1 - D - c), Vh_read = k Vh_true, so Vl/Vh = (1 - c)/k - D/k: the slope in D gives k
    whatever the duty offset c. A battery reading error g scales the result to k/g, so k is a panel gain only
    with a meter-checked battery side. A path drop R Il scales every Vh like k and cannot be fitted with it; `drop`
    bounds that error (r_bound ohm, Il fitted as I0 + I1 D).
    Returns (dict k, ek (1 sigma), c, drop, rms, n, None) or (None, reason)."""
    n = len(rows)
    if n < 4:
        return None, f"{n} steps, need 4"
    if not all(math.isfinite(v) for r in rows for v in r) or any(r[2] <= 0 or r[1] <= 0 for r in rows):
        return None, "non-finite or non-positive reading"
    d = [r[0] for r in rows]
    y = [r[1] / r[2] for r in rows]
    il = [r[3] for r in rows]
    if max(d) - min(d) < 0.15:
        return None, "duty span under 0.15"
    md, my, mi = sum(d) / n, sum(y) / n, sum(il) / n
    sxx = sum((x - md) ** 2 for x in d)
    a = sum((x - md) * (v - my) for x, v in zip(d, y)) / sxx
    b = my - a * md
    i1 = sum((x - md) * (v - mi) for x, v in zip(d, il)) / sxx
    i0 = mi - i1 * md
    ss = sum((v - (a * x + b)) ** 2 for x, v in zip(d, y))
    rms = math.sqrt(ss / (n - 2))
    if a >= 0:
        return None, f"slope {a:+.4f} not negative: not forced CCM"
    k = -1.0 / a
    ek = rms / math.sqrt(sxx) * k * k
    if not 0.9 < k < 1.1:
        return None, f"k={k:.4f} outside 0.9..1.1"
    if ek > 0.003:
        return None, f"k={k:.4f} too uncertain (+-{ek:.4f})"
    vl = sum(r[1] for r in rows) / n
    return dict(k=k, ek=ek, c=1 - b * k, drop=r_bound * (abs(i0) + abs(i1)) / vl, rms=rms, n=n), None


def deadline_ts(hm, now):
    """Next UTC occurrence of `hm` (minutes after midnight) after `now`."""
    t = dt.datetime.fromtimestamp(now, dt.timezone.utc)
    d = t.replace(hour=hm // 60, minute=hm % 60, second=0, microsecond=0)
    if d <= t:
        d += dt.timedelta(days=1)
    return d.timestamp()


def watchdog_needed(marker):
    try:
        with open(marker) as f:
            return f.read().strip() != "ok"
    except FileNotFoundError:
        return True


def marker_boost(text):
    """Hosts a marker lists as still in boost topology (`boost=a,b`)."""
    for w in text.split():
        if w.startswith("boost=") and len(w) > 6:
            return w[6:].split(",")
    return []


def runner_alive(text):
    """True when a marker `running <pid> ...` names a live coil_night process."""
    parts = text.split()
    if len(parts) < 2 or parts[0] != "running" or not parts[1].isdigit():
        return False
    try:
        with open(f"/proc/{parts[1]}/cmdline", "rb") as f:
            return b"coil_night" in f.read()
    except OSError:
        return False


def interrupted_runs(directory):
    """(path, hosts, boost hosts) of every marker left at `running <pid> <hosts>` (a run that died)
    or naming hosts still in boost."""
    found = []
    for name in sorted(os.listdir(directory)) if os.path.isdir(directory) else []:
        path = os.path.join(directory, name)
        with open(path) as f:
            text = f.read()
        parts, boost = text.split(), marker_boost(text)
        if runner_alive(text):
            continue
        if len(parts) >= 3 and parts[0] == "running":
            found.append((path, parts[2].split(","), boost))
        elif boost:
            found.append((path, boost, boost))
    return found


class Runner:
    def __init__(self, send, rx, out, clock=time.time, ack_s=15.0, status_s=60.0, restore_s=1200.0,
                 boot_s=90.0, pre_s=30.0, boost=None, on_boost=None, settle_s=4.0, reads=3):
        self.send, self.rx, self.out, self.clock = send, rx, out, clock
        self.ack_s, self.status_s, self.restore_s = ack_s, status_s, restore_s
        self.boot_s, self.pre_s = boot_s, pre_s
        self.settle_s, self.reads = settle_s, reads
        self.faults = set()  # hosts that printed a FAULT_RE line (any read, also one an OK wait consumed)
        self.abort = None  # host whose waits end at its first fault line (vincal while driving)
        self.fault_lines = {}  # host -> fault lines seen since the last reset
        self.boost = boost or {}  # host -> precharge command ("" = firmware precharge)
        self.on_boost = on_boost  # called with the hosts left in boost whenever that set changes
        self.touched, self.flipped, self.gave_up = [], [], set()

    def log(self, msg):
        self.out(f"{dt.datetime.now(dt.timezone.utc):%Y-%m-%d %H:%M:%S} {msg}")

    def lines(self, host, timeout):
        """Yields `host`'s lines until `timeout` s pass; other hosts' lines are dropped."""
        end = self.clock() + timeout
        while True:
            left = end - self.clock()
            if left <= 0:
                return
            try:
                h, ln = self.rx.get(timeout=min(left, 1.0))
            except queue.Empty:
                continue
            if h == host:
                if FAULT_RE.search(ln):
                    self.faults.add(host)
                    self.fault_lines.setdefault(host, []).append(ln.strip())
                    if self.abort == host:
                        yield ln
                        return
                yield ln

    def send_acked(self, host, cmd, tries=3, ack_s=None):
        ack = f"received serial command: '{cmd}'"
        for i in range(tries):
            self.send(host, cmd)
            for ln in self.lines(host, ack_s or self.ack_s):
                if ack in ln:
                    return True
            self.log(f"{host}: no ack for {cmd!r} (try {i + 1}/{tries})")
        return False

    def send_ok(self, host, cmd):
        """Sends until the device prints `OK: cmd` (True) or `ERR: cmd` (False), 3 tries."""
        for i in range(3):
            if self.abort == host and host in self.faults:
                return False
            self.send(host, cmd)
            for ln in self.lines(host, self.ack_s):
                if f"OK: {cmd}" in ln:
                    return True
                if f"ERR: {cmd}" in ln:
                    self.log(f"{host}: {ln.strip()}")
                    return False
            self.log(f"{host}: no result for {cmd!r} (try {i + 1}/3)")
        return False

    def vin(self, host):
        for ln in self.lines(host, self.status_s):
            m = VIN_RE.search(ln)
            if m:
                return float(m.group(1))
        return None

    def set_topo(self, host, topo):
        """Writes the topology and the boost duty hold, restarts, True once the rebooted device reads both back.
        Boost: the hold is written (and confirmed) first, so a boot in boost never sweeps."""
        if topo == "boost":
            for c in ("tracker.conf target_duty_cycle 0", "converter.conf topo boost"):
                if not self.send_ok(host, f"set-config {c}"):
                    return False
            want = {"converter.conf:topo": "boost", "tracker.conf:target_duty_cycle": "0"}
        else:  # receipt only: a key already deleted answers ERR; the read-back decides
            for c in ("set-config converter.conf topo buck", "del-config tracker.conf target_duty_cycle"):
                if not self.send_acked(host, c):
                    return False
            want = {"converter.conf:topo": "buck", "tracker.conf:target_duty_cycle": ""}
        booted = False
        for _ in range(2):
            self.send(host, "restart")
            if any(BOOTED_RE.search(ln) for ln in self.lines(host, self.boot_s)):
                booted = True
                break
        if not booted:
            self.log(f"{host}: no boot within {self.boot_s:g} s after restart")
            return False
        # setup() done comes before the sensor calibration; a command then fails (`psu: RT transition timed out`)
        if not any(VV_RE.search(ln) for ln in self.lines(host, self.boot_s)):
            self.log(f"{host}: no valid status line within {self.boot_s:g} s after boot")
            return False
        got = {}
        for key in want:
            f, k = key.split(":")
            if self.send_acked(host, f"get-config {f} {k}"):
                for ln in self.lines(host, self.ack_s):
                    m = CONF_RE.search(ln)
                    if m and m.group(1) == key:
                        got[key] = m.group(2)
                        break
        self.log(f"{host}: after restart {got}")
        return got == want

    def _boost_changed(self):
        if self.on_boost:
            self.on_boost(list(self.flipped))

    def unflip(self, host):
        """Back to buck, retried for up to restore_s (a running measurement refuses the restart)."""
        end = self.clock() + self.restore_s
        while self.clock() < end:
            if self.set_topo(host, "buck"):
                self.flipped.remove(host)
                self._boost_changed()
                return True
            self.log(f"{host}: revert to buck failed, retrying")
        self.log(f"{host}: RESTORE FAILED, device may still be in boost topology")
        return False

    def restore(self, host):
        """Reverts a boost flip, then `mppt` until a status line shows the device out of manual mode,
        each for up to restore_s."""
        if host in self.gave_up:  # already failed for restore_s in this run; the watchdog follows
            return False
        if host in self.flipped and not self.unflip(host):
            self.gave_up.add(host)
            return False
        end = self.clock() + self.restore_s
        while self.clock() < end:
            if self.send_acked(host, "mppt", tries=1):
                for ln in self.lines(host, self.status_s):
                    if VIN_RE.search(ln):
                        if "MANU" not in ln:
                            self.log(f"{host}: restored: {ln.strip()}")
                            if host in self.touched:
                                self.touched.remove(host)
                            return True
                        break
            self.log(f"{host}: still manual or silent after mppt, retrying")
        self.log(f"{host}: RESTORE FAILED, device may be at manual duty 0")
        self.gave_up.add(host)
        return False

    def step(self, host, cmd, max_vin, deadline, step_s):
        """Returns 'ok', 'skip' or 'fault'. A boost host stays flipped afterwards; run() reverts it."""
        if deadline is not None and self.clock() >= deadline:
            self.log(f"{host}: past the deadline, skipping {cmd!r}")
            return "skip"
        v = None
        if host not in self.flipped:  # flipped: the dark check passed before the flip, the panel side is precharged now
            v = self.vin(host)
            if v is None or v >= max_vin:
                self.log(f"{host}: panel voltage {v} (limit {max_vin} V), skipping {cmd!r}")
                return "skip"
            if deadline is not None and self.clock() >= deadline:
                self.log(f"{host}: past the deadline, skipping {cmd!r}")
                return "skip"
        if host not in self.touched:
            self.touched.append(host)
        if host in self.boost and host not in self.flipped:
            self.flipped.append(host)  # before sending: the set-config may land although its ack is lost
            self._boost_changed()
            if not self.set_topo(host, "boost"):
                return "fault"  # run() reverts
        result = self._measure(host, cmd, v, step_s)
        if host not in self.flipped and not self.restore(host):
            result = "fault"
        return result

    def precharge(self, host, cmd):
        """Sends `cmd` (until `OK:`, 3 tries 10 s apart) and waits for a status line with the panel side
        (boost Vout) 1 V above the battery."""
        for i in range(3):
            if self.send_ok(host, cmd):
                break
            self.log(f"{host}: {cmd!r} failed (try {i + 1}/3)")
            for _ in self.lines(host, 10 * self.ack_s / 15):
                pass
        else:
            return False
        for ln in self.lines(host, self.pre_s):
            m = VV_RE.search(ln)
            if m and float(m.group(2)) > float(m.group(1)) + 1:
                self.log(f"{host}: precharged: {ln.strip()}")
                return True
        self.log(f"{host}: {cmd!r} did not precharge within {self.pre_s:g} s")
        return False

    def _measure(self, host, cmd, v, step_s):
        pre = self.boost.get(host) if host in self.flipped else None
        vincal = cmd.split()[0] == "vincal"
        if vincal:
            self.faults.discard(host)
            self.fault_lines[host] = []
        if pre and not self.precharge(host, pre):
            return "fault"
        if not self.send_acked(host, "dc 0"):
            self.log(f"{host}: 'dc 0' not acknowledged")
            return "fault"
        if vincal:
            seen = self.fault_lines.get(host, [])
            for ln in seen:
                self.log(f"{host}: during the precharge: {ln}")
            if any(HEALTH_RE.search(ln) for ln in seen):
                self.log(f"{host}: vincal: sensor/system fault during the precharge, refusing")
                return "fault"
            self.faults.discard(host)  # converter trips while precharging are its PSU control at work
            return self._vincal(host, cmd)
        # sent once: a resend would start a second run or be refused as "already running"
        if not self.send_acked(host, cmd, tries=1, ack_s=2 * self.ack_s):
            self.log(f"{host}: {cmd!r} not acknowledged")
            return "fault"
        self.log(f"{host}: running {cmd!r} (Vin {v} V)")
        result, got = "ok", False
        for ln in self.lines(host, step_s):
            if "measure-coil" in ln or FAULT_RE.search(ln) or ABORT_RE.search(ln) or "ERR:" in ln:
                self.out(f"{host}: {ln.rstrip()}")
            if FAULT_RE.search(ln) or ABORT_RE.search(ln):
                result = "fault"
            if f"ERR: {cmd}" in ln:
                return "fault"
            got = got or bool(RESULT_RE.search(ln))
            if DONE_RE.search(ln):
                if not got:
                    self.log(f"{host}: {cmd!r} ended without a result")
                    return "fault"
                return result
        self.log(f"{host}: {cmd!r} did not finish within {step_s:g} s")
        return "fault"

    def read_sens(self, host):
        """Averages of `sensor avg`, None when no reply."""
        self.send(host, "sensor avg")
        for ln in self.lines(host, self.ack_s):
            v = parse_sens(ln)
            if v is not None:
                return v
        return None

    def _faulted(self, host, wait_s):
        """Reads host lines for wait_s (printing fault lines); True once host has printed a fault line."""
        for ln in self.lines(host, wait_s):
            if FAULT_RE.search(ln):
                self.out(f"{host}: {ln.rstrip()}")
        return host in self.faults

    def sync_state(self, host):
        """(state, D) from a bare `sync`: state engaged/armed/arming/off/..., D = the device's dutyCtrlEff."""
        self.send(host, "sync")
        for ln in self.lines(host, self.ack_s):
            m = SYNC_RE.search(ln)
            if m:
                return m.group(1), float(m.group(2))
        return None, None

    def _vincal(self, host, cmd):
        """Panel/battery voltage-reading ratio from a forced-CCM boost duty sweep at low current (host must be in
        boost, precharged, at `dc 0`). Steps rise only; cleanup stops with dc 0 before anything else."""
        if host not in self.flipped:
            self.log(f"{host}: vincal needs --boost {host}")
            return "fault"
        try:
            duties = vincal_duties(cmd)
        except ValueError as e:
            self.log(f"{host}: {e}")
            return "fault"
        if host in self.faults:
            self.log(f"{host}: vincal: fault line after the precharge, refusing: {self.fault_lines.get(host)}")
            return "fault"
        period = None  # dutyCtrlEff's denominator, the timer period (pwmMax + LS->HS dead band): a k error 1:1
        if self.send_acked(host, "pwm-freq"):
            for ln in self.lines(host, self.ack_s):
                m = PERIOD_RE.search(ln)
                if m:
                    period = int(m.group(1))
                    break
        if not period:
            self.log(f"{host}: vincal: no timer period from `pwm-freq`, refusing")
            return "fault"
        v0 = self.read_sens(host)  # forced CCM onto an uncharged panel side would short it to the battery
        if host in self.faults:
            self.log(f"{host}: vincal: fault line after the precharge, refusing: {self.fault_lines.get(host)}")
            return "fault"
        # `dc 0` opened the backflow switch and the dark string drains the panel side; closing it again charges that
        # side from the battery through the coil, ~dV sqrt(C/L): fine from 2 V below the battery, not from a dark 7 V
        if not sens_ok(v0) or not v0["vout"] >= v0["vin"] - 2.0:
            self.log(f"{host}: vincal: panel side not precharged ({v0}), refusing (use --boost {host}=psu 28)")
            return "fault"
        rows, result, ref = [], "ok", (0.0, v0["vin"] * VINCAL_KMAX)  # (D, Vh) the next step is predicted from
        try:
            self.abort = host
            # `forced!`: engaged from the first ramp count. Plain `forced` waits for D above Vl/Vh, and the diode-emulating
            # boost meanwhile pumps the open panel side in DCM up to the dark string's knee (fry 12-03: 59 V at D=0.10)
            for c in ("ovset 60", "bf 1", "sync forced!"):
                if not self.send_ok(host, c) or host in self.faults:
                    self.log(f"{host}: vincal: {c!r} failed")
                    return "fault"
            for d in duties:
                n = int(round(d * period))
                d = n / period
                dp, vp = ref  # forced CCM: Vh ~ Vl/(1-D-c), c up to VINCAL_CMAX; a first step also k up to VINCAL_KMAX
                if vp * (1 - dp - VINCAL_CMAX) / (1 - d - VINCAL_CMAX) * 1.01 > VINCAL_LIMIT:
                    self.log(f"{host}: vincal: D={d:.4f} could put the panel side over {VINCAL_LIMIT} V, stopping")
                    break
                if not self.send_ok(host, f"dc {n}"):
                    return "fault"
                if self._faulted(host, self.settle_s):
                    self.log(f"{host}: vincal: fault line at D={d:.3f}, stopping")
                    return "fault"
                st, deff = self.sync_state(host)  # forced! is engaged from the first count: anything else stops at once
                if host in self.faults:
                    self.log(f"{host}: vincal: fault line at D={d:.3f}, stopping")
                    return "fault"
                if st not in ("engaged", "on (ungated)") or deff is None or abs(deff - d) > 0.0015:  # %.3f readout; a period off by 32 ct is 0.004 at 0.5
                    self.log(f"{host}: vincal: forced PWM {st} at D={deff} (sent {d:.4f}), stopping")
                    return "fault"
                got = []
                for _ in range(self.reads):  # spaced by the reply time
                    got.append(self.read_sens(host))
                    if host in self.faults:
                        self.log(f"{host}: vincal: fault line at D={d:.3f}, stopping")
                        return "fault"
                    if not sens_ok(got[-1]):
                        self.log(f"{host}: vincal: bad sensor reading at D={d:.3f}: {got[-1]}")
                        return "fault"
                vl, vh, il = (sum(g[k] for g in got) / len(got) for k in ("vin", "vout", "iin"))
                rows.append((d, vl, vh, il))
                ref = (d, vh)
                self.log(f"{host}: vincal D={d:.4f} Vbat={vl:.4f} Vpanel={vh:.4f} Ibat={il:.3f}")
                if vh > VINCAL_LIMIT or vh < vl:
                    self.log(f"{host}: vincal: panel side {vh:.2f} V outside {vl:.2f}..{VINCAL_LIMIT} V, stopping")
                    result = "fault" if vh < vl else result
                    break
        finally:  # dc 0 first: it stops the converter at once (sync off first would boost-pump the open panel side)
            self.abort = None  # the stop must go out whatever faulted
            stopped = any(self.send_ok(host, "dc 0") for _ in range(2))
            if stopped:
                for c in ("sync off", "ovset 0", "bf 0"):
                    if not self.send_ok(host, c):
                        self.log(f"{host}: vincal cleanup {c!r} failed")
                        result = "fault"
            else:  # keep forced PWM and ovset 60: the topology revert's restart clears both
                self.log(f"{host}: vincal cleanup 'dc 0' failed, forced PWM, ovset 60 and backflow left as they are")
                result = "fault"
            if host in self.faults:
                result = "fault"
        f, why = fit_vincal(rows)
        if not f:
            self.log(f"{host}: vincal: no result: {why}")
            return "fault"
        self.log(f"{host}: vincal: k={f['k']:.5f} +-{f['ek']:.5f} (panel/battery reading ratio "
                 f"{100 * (f['k'] - 1):+.2f} %), c={f['c'] * 1e3:+.1f}e-3, path drop <= {100 * f['drop']:.2f} %, "
                 f"rms {f['rms'] * 1e6:.0f}e-6, n={f['n']}; with a meter-checked battery side hv_v_gain x {1 / f['k']:.5f}")
        return result

    def run(self, steps, max_vin=10.0, deadline=None, step_s=480.0):
        """True only when no step faulted and every touched device was restored."""
        ok = True
        try:
            for i, (host, cmd) in enumerate(steps):
                res = self.step(host, cmd, max_vin, deadline, step_s)
                nxt = steps[i + 1][0] if i + 1 < len(steps) else None
                if host in self.flipped and nxt != host and not self.restore(host):
                    res = "fault"
                if res == "fault":
                    self.log("fault: remaining steps cancelled")
                    ok = False
                    break
        finally:
            stop = None
            for host in list(self.touched):  # restore failed or was interrupted
                try:
                    ok = self.restore(host) and ok
                except SystemExit as e:  # first SIGTERM: finish this restore, exit afterwards
                    stop = e
                    ok = self.restore(host) and False
            if stop:
                raise stop
        return ok and not self.touched


def parse_hm(s):
    h, m = s.split(":")
    return int(h) * 60 + int(m)


def load_env(path):
    for ln in open(path):
        ln = ln.strip()
        if ln and not ln.startswith("#") and "=" in ln:
            k, v = ln.split("=", 1)
            os.environ.setdefault(k.replace("export ", "").strip(), v.strip().strip("'\""))


def connect(rx):
    import paho.mqtt.client as mqtt
    from paho.mqtt.enums import CallbackAPIVersion
    c = mqtt.Client(CallbackAPIVersion.VERSION2, client_id=f"coil-night-{socket.gethostname()}-{os.urandom(3).hex()}")
    c.username_pw_set(os.environ.get("MQTT_USER", "pv"), os.environ["MQTT_PASS"])
    c.reconnect_delay_set(1, 30)

    def on_connect(cl, _u, _f, rc, _p=None):
        if not rc.is_failure:
            cl.subscribe(TOPIC)

    def on_message(_c, _u, msg):
        host = msg.topic.split("/")[2]
        for ln in msg.payload.decode("utf-8", "replace").splitlines():
            rx.put((host, ln))

    c.on_connect, c.on_message = on_connect, on_message
    c.connect(os.environ.get("MQTT_CONSOLE_HOST", "localhost"), int(os.environ.get("MQTT_PORT", "1883")), 30)
    c.loop_start()
    return c


def main():
    ap = argparse.ArgumentParser(description=(__doc__ or "").split("\n")[0])
    ap.add_argument("--env", action="append", default=[], help="env file(s) with MQTT_USER/MQTT_PASS/MQTT_PORT")
    ap.add_argument("--step", action="append", default=[], metavar="HOST:CMD", help="run in order (repeatable)")
    ap.add_argument("--max-vin", type=float, default=10.0, help="skip a step when the panel side is at or above this")
    ap.add_argument("--deadline", help="UTC HH:MM (next occurrence) after which no step starts")
    ap.add_argument("--step-timeout", type=float, default=480.0)
    ap.add_argument("--marker", default=os.path.expanduser("~/pv/coil-night/run.state"),
                    help="'running <pid> <hosts>' during the run, 'ok' only after a clean run")
    ap.add_argument("--watchdog", metavar="HOSTS", help="send mppt to these hosts unless --marker says ok")
    ap.add_argument("--boost", action="append", default=[], metavar="HOST[=PRECHARGE]",
                    help="run HOST's steps in boost topology; PRECHARGE (e.g. 'psu 28') is sent before each step")
    ap.add_argument("--boot-check", metavar="DIR", help="restore the hosts of every run in DIR left at 'running'")
    a = ap.parse_args()
    for e in a.env:
        load_env(os.path.expanduser(e))

    def out(s):
        print(s, flush=True)

    def on_term(*_):
        signal.signal(signal.SIGTERM, signal.SIG_IGN)  # a second TERM must not cut the restore
        sys.exit(3)

    rx = queue.Queue()
    client = connect(rx)

    def send(host, cmd):
        client.publish(f"pv/log/{host}/cmd", cmd, qos=1)

    r = Runner(send, rx, out, boost=dict((b.split("=", 1) + [""])[:2] for b in a.boost))

    def boost_tag():
        return f" boost={','.join(r.flipped)}" if r.flipped else ""

    if a.boot_check:
        ok = True
        for path, hosts, flipped in interrupted_runs(a.boot_check):
            r.flipped = list(flipped)
            r.log(f"boot-check: {path} not finished, restoring {','.join(hosts)}{boost_tag()}")
            ok = all([r.restore(h) for h in hosts]) and ok
            with open(path, "w") as f:
                f.write(("ok" if ok else "fault") + boost_tag() + "\n")
        return 0 if ok else 1
    if a.watchdog:
        if not watchdog_needed(a.marker):
            r.log(f"watchdog: {a.marker} says ok, nothing to do")
            return 0
        with open(a.marker) if os.path.exists(a.marker) else open(os.devnull) as f:
            text = f.read()
        if runner_alive(text):
            r.log(f"watchdog: the run in {a.marker} is still alive, leaving it alone")
            return 1
        r.flipped = marker_boost(text)
        hosts = list(dict.fromkeys(a.watchdog.split(",") + r.flipped))
        r.log(f"watchdog: {a.marker} not ok, restoring {','.join(hosts)}{boost_tag()}")
        ok = all([r.restore(h) for h in hosts])
        with open(a.marker, "w") as f:
            f.write(("ok" if ok else "fault") + boost_tag() + "\n")
        return 0 if ok else 1

    steps = [tuple(s.split(":", 1)) for s in a.step]
    os.makedirs(os.path.dirname(os.path.abspath(a.marker)), exist_ok=True)
    head = f"running {os.getpid()} {','.join(dict.fromkeys(h for h, _ in steps))}"

    def write_running(_flipped=None):
        with open(a.marker, "w") as f:
            f.write(head + boost_tag() + "\n")

    write_running()
    r.on_boost = write_running
    signal.signal(signal.SIGTERM, on_term)
    deadline = deadline_ts(parse_hm(a.deadline), time.time()) if a.deadline else None
    ok = r.run(steps, a.max_vin, deadline, a.step_timeout)
    with open(a.marker, "w") as f:
        f.write(("ok" if ok else "fault") + boost_tag() + "\n")
    r.log(f"run {'ok' if ok else 'FAULT'}")
    client.loop_stop()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
