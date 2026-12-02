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

The marker file says `ok` only when every step ended and every device was restored.
`--watchdog` sends `mppt` to the listed devices unless the marker says `ok`: the backstop for
a runner that was killed, hung, or could not restore.

    coil_night.py --env fugu-tools/mqtt.env --step "fry:measure-coil l0" --step "flat:measure-coil l0"
    coil_night.py --env fugu-tools/mqtt.env --boost "fry=psu 28" --boost flat --step "fry:measure-coil l0" ...
    coil_night.py --env fugu-tools/mqtt.env --watchdog fry,flat --marker /tmp/coil-night.done
"""
import argparse
import datetime as dt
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
CONF_RE = re.compile(r"Conf '[^']*/(converter\.conf:topo|tracker\.conf:target_duty_cycle)' = '([^']*)'")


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
                 boot_s=90.0, pre_s=30.0, boost=None, on_boost=None):
        self.send, self.rx, self.out, self.clock = send, rx, out, clock
        self.ack_s, self.status_s, self.restore_s = ack_s, status_s, restore_s
        self.boot_s, self.pre_s = boot_s, pre_s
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
        if pre and not self.precharge(host, pre):
            return "fault"
        if not self.send_acked(host, "dc 0"):
            self.log(f"{host}: 'dc 0' not acknowledged")
            return "fault"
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
