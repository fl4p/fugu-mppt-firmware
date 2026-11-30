#!/usr/bin/env python3
"""Unattended measure-coil runs on havan: dc 0, measure-coil, mppt per step, mppt always last.

Runs next to the broker, so a sleeping client machine cannot strand a converter in manual
duty 0. Each step: gate (deadline, panel voltage), `dc 0`, the measure-coil command, wait for
its end, then `mppt` until a status line shows the device out of manual mode (the firmware
refuses `mppt` and prints no status line while a measurement runs, so this keeps trying for
`restore_s`). A fault, abort or refusal stops the remaining steps. Every touched device gets
`mppt` on exit, also on exceptions and SIGTERM.

The marker file says `ok` only when every step ended and every device was restored.
`--watchdog` sends `mppt` to the listed devices unless the marker says `ok`: the backstop for
a runner that was killed, hung, or could not restore.

    coil_night.py --env fugu-tools/mqtt.env --step "fry:measure-coil l0" --step "flat:measure-coil l0"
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
ABORT_RE = re.compile(r"aborting|did not follow|stop conversion first|expects")
FAULT_RE = re.compile(r"TRIP|shutdown|ADC stall|timeout!|latency high|Vout-OV|panic|Never got a sample")
VIN_RE = re.compile(r"\bV=\s*(-?[\d.]+)/")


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


def interrupted_runs(directory):
    """(marker path, hosts) of every marker left at `running <pid> <hosts>`, i.e. a run that died."""
    found = []
    for name in sorted(os.listdir(directory)) if os.path.isdir(directory) else []:
        path = os.path.join(directory, name)
        with open(path) as f:
            parts = f.read().split()
        if len(parts) >= 3 and parts[0] == "running":
            found.append((path, parts[2].split(",")))
    return found


class Runner:
    def __init__(self, send, rx, out, clock=time.time, ack_s=15.0, status_s=60.0, restore_s=1200.0):
        self.send, self.rx, self.out, self.clock = send, rx, out, clock
        self.ack_s, self.status_s, self.restore_s = ack_s, status_s, restore_s
        self.touched = []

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

    def vin(self, host):
        for ln in self.lines(host, self.status_s):
            m = VIN_RE.search(ln)
            if m:
                return float(m.group(1))
        return None

    def restore(self, host):
        """`mppt` until a status line shows the device out of manual mode, for up to restore_s."""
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
        return False

    def step(self, host, cmd, max_vin, deadline, step_s):
        """Returns 'ok', 'skip' or 'fault'."""
        if deadline is not None and self.clock() >= deadline:
            self.log(f"{host}: past the deadline, skipping {cmd!r}")
            return "skip"
        v = self.vin(host)
        if v is None or v >= max_vin:
            self.log(f"{host}: panel voltage {v} (limit {max_vin} V), skipping {cmd!r}")
            return "skip"
        if deadline is not None and self.clock() >= deadline:
            self.log(f"{host}: past the deadline, skipping {cmd!r}")
            return "skip"
        if host not in self.touched:
            self.touched.append(host)
        result = self._measure(host, cmd, v, step_s)
        if not self.restore(host):
            result = "fault"
        return result

    def _measure(self, host, cmd, v, step_s):
        if not self.send_acked(host, "dc 0"):
            self.log(f"{host}: 'dc 0' not acknowledged")
            return "fault"
        # sent once: a resend would start a second run or be refused as "already running"
        if not self.send_acked(host, cmd, tries=1, ack_s=2 * self.ack_s):
            self.log(f"{host}: {cmd!r} not acknowledged")
            return "fault"
        self.log(f"{host}: running {cmd!r} (Vin {v} V)")
        result = "ok"
        for ln in self.lines(host, step_s):
            if "measure-coil" in ln or FAULT_RE.search(ln) or ABORT_RE.search(ln) or "ERR:" in ln:
                self.out(f"{host}: {ln.rstrip()}")
            if FAULT_RE.search(ln) or ABORT_RE.search(ln):
                result = "fault"
            if f"ERR: {cmd}" in ln:
                return "fault"
            if DONE_RE.search(ln):
                return result
        self.log(f"{host}: {cmd!r} did not finish within {step_s:g} s")
        return "fault"

    def run(self, steps, max_vin=10.0, deadline=None, step_s=480.0):
        """True only when no step faulted and every touched device was restored."""
        ok = True
        try:
            for host, cmd in steps:
                if self.step(host, cmd, max_vin, deadline, step_s) == "fault":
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

    r = Runner(send, rx, out)
    if a.boot_check:
        ok = True
        for path, hosts in interrupted_runs(a.boot_check):
            r.log(f"boot-check: {path} was left running, restoring {','.join(hosts)}")
            ok = all([r.restore(h) for h in hosts]) and ok
            with open(path, "w") as f:
                f.write("ok\n" if ok else "fault\n")
        return 0 if ok else 1
    if a.watchdog:
        if not watchdog_needed(a.marker):
            r.log(f"watchdog: {a.marker} says ok, nothing to do")
            return 0
        r.log(f"watchdog: {a.marker} not ok, restoring {a.watchdog}")
        return 0 if all([r.restore(h) for h in a.watchdog.split(",")]) else 1

    steps = [tuple(s.split(":", 1)) for s in a.step]
    os.makedirs(os.path.dirname(os.path.abspath(a.marker)), exist_ok=True)
    with open(a.marker, "w") as f:
        f.write(f"running {os.getpid()} {','.join(dict.fromkeys(h for h, _ in steps))}\n")
    signal.signal(signal.SIGTERM, on_term)
    deadline = deadline_ts(parse_hm(a.deadline), time.time()) if a.deadline else None
    ok = r.run(steps, a.max_vin, deadline, a.step_timeout)
    with open(a.marker, "w") as f:
        f.write("ok\n" if ok else "fault\n")
    r.log(f"run {'ok' if ok else 'FAULT'}")
    client.loop_stop()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
