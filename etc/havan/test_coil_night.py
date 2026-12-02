#!/usr/bin/env python3
"""Host tests for coil_night.Runner against a fake device. Run: python3 etc/havan/test_coil_night.py"""
import os
import queue
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from coil_night import Runner, deadline_ts, interrupted_runs, watchdog_needed  # noqa: E402


class Dev:
    """Fake converter: acks commands, logs a status line, finishes measure-coil unless told not to."""

    def __init__(self, rx, host="fry", vin=6.8, drop=(), finish=True, fault=False, dead_after=None,
                 busy_s=0.0, end_line="measure-coil: done, manual PWM at duty 0 ('mppt' resumes tracking)"):
        self.rx, self.host, self.vin = rx, host, vin
        self.drop, self.finish, self.fault, self.dead_after = set(drop), finish, fault, dead_after
        self.busy_s, self.end_line, self.busy = busy_s, end_line, False
        self.manual, self.sent = False, []

    def _finish_later(self):
        time.sleep(self.busy_s)
        self.rx.put((self.host, self.end_line))
        self.busy = False
        self.status()

    def status(self):
        if self.busy:  # the firmware prints no status line while measuring
            return
        st = " MANU,0" if self.manual else "START,1"
        self.rx.put((self.host, f"V={self.vin:.2f}/26.30 I=0.00/0.00A 0.0W st={st} lag=0"))

    def send(self, host, cmd):
        assert host == self.host
        self.sent.append(cmd)
        if self.dead_after is not None and len(self.sent) > self.dead_after:
            return
        if cmd in self.drop:
            self.status()
            return
        self.rx.put((host, f"I (1) main: received serial command: '{cmd}'"))
        if cmd == "dc 0":
            self.manual = True
        elif cmd == "mppt":
            if self.busy:  # refused while measuring, no status line
                return
            self.manual = False
        elif cmd.startswith("measure-coil"):
            self.rx.put((host, "measure-coil L0: fsw=38996 boost"))
            if self.busy_s:
                self.busy = True
                threading.Thread(target=self._finish_later, daemon=True).start()
                return
            if self.fault:
                self.rx.put((host, "E (2) mppt: Vout-OV TRIP"))
            elif self.finish:
                self.rx.put((host, "measure-coil: L = 74.6 uH"))
                self.rx.put((host, self.end_line))
        self.status()


def runner(dev, rx):
    out = []
    r = Runner(dev.send, rx, out.append, ack_s=0.3, status_s=0.3, restore_s=1.5)
    dev.status()  # the first status line the gate reads
    return r, out


def test_normal_step_ends_in_mppt():
    rx = queue.Queue()
    d = Dev(rx)
    r, out = runner(d, rx)
    assert r.run([("fry", "measure-coil l0")], step_s=1)
    assert d.sent == ["dc 0", "measure-coil l0", "mppt"], d.sent
    assert not d.manual and any("74.6" in o for o in out)


def test_unacked_command_after_dc0_still_restores():
    # the 2026-11-30 failure: dc 0 arrived, measure-coil did not, the device stayed in manual
    rx = queue.Queue()
    d = Dev(rx, drop={"measure-coil l0"})
    r, _ = runner(d, rx)
    r.run([("fry", "measure-coil l0")], step_s=1)
    assert d.sent[-1] == "mppt" and not d.manual, d.sent


def test_unfinished_measurement_is_a_fault_and_restores():
    rx = queue.Queue()
    d = Dev(rx, finish=False)
    r, _ = runner(d, rx)
    t = time.time()
    assert not r.run([("fry", "measure-coil l0"), ("fry", "measure-coil l0 f=21500")], step_s=0.5)
    assert time.time() - t < 5
    assert "measure-coil l0 f=21500" not in d.sent and d.sent[-1] == "mppt" and not d.manual, d.sent


def test_fault_line_cancels_remaining_steps():
    rx = queue.Queue()
    d = Dev(rx, fault=True)
    r, _ = runner(d, rx)
    assert not r.run([("fry", "measure-coil l0"), ("fry", "measure-coil l0 f=21500")], step_s=1)
    assert d.sent == ["dc 0", "measure-coil l0", "mppt"] and not d.manual, d.sent


def test_daylight_skips_without_sending():
    rx = queue.Queue()
    d = Dev(rx, vin=45.0)
    r, _ = runner(d, rx)
    r.run([("fry", "measure-coil l0")], step_s=1)
    assert d.sent == [], d.sent


def test_past_deadline_skips_without_sending():
    rx = queue.Queue()
    d = Dev(rx)
    r, _ = runner(d, rx)
    r.run([("fry", "measure-coil l0")], deadline=time.time() - 1, step_s=1)
    assert d.sent == [], d.sent


def test_silent_device_skips_without_sending():
    rx = queue.Queue()
    d = Dev(rx)
    r = Runner(d.send, rx, [].append, ack_s=0.3, status_s=0.3, restore_s=1.5)  # no status line at all
    r.run([("fry", "measure-coil l0")], step_s=1)
    assert d.sent == [], d.sent


def test_exception_mid_step_restores():
    rx = queue.Queue()
    d = Dev(rx)
    r, _ = runner(d, rx)
    real = d.send

    def send(host, cmd):
        if cmd.startswith("measure-coil"):
            raise RuntimeError("broker gone")
        real(host, cmd)

    r.send = send
    try:
        r.run([("fry", "measure-coil l0")], step_s=1)
    except RuntimeError:
        pass
    assert d.sent[-1] == "mppt" and not d.manual, d.sent


def test_device_that_stops_answering_reports_restore_failure():
    rx = queue.Queue()
    d = Dev(rx, dead_after=2)  # acks dc 0 and the command, then nothing
    r, out = runner(d, rx)
    assert not r.run([("fry", "measure-coil l0")], step_s=0.5)
    assert any("RESTORE FAILED" in o for o in out)


def test_restore_outlasts_a_measurement_that_runs_past_the_step_timeout():
    # measuring: mppt refused, no status line; afterwards the firmware sits at manual duty 0
    rx = queue.Queue()
    d = Dev(rx, busy_s=2.0)
    r, out = runner(d, rx)
    r.restore_s = 6
    assert not r.run([("fry", "measure-coil l0"), ("flat", "measure-coil l0")], step_s=0.5)
    assert not d.manual and d.sent[-1] == "mppt" and not r.touched, d.sent
    assert d.sent.count("measure-coil l0") == 1


def test_abort_line_is_a_fault_and_cancels_remaining_steps():
    rx = queue.Queue()
    d = Dev(rx, end_line="measure-coil: converter disabled (protection?); aborting")
    d.rx = rx
    r, _ = runner(d, rx)
    orig = d.send

    def send(host, cmd):
        orig(host, cmd)
        if cmd == "measure-coil l0":
            rx.put((host, "measure-coil: done, manual PWM at duty 0 ('mppt' resumes tracking)"))
    r.send = send
    assert not r.run([("fry", "measure-coil l0"), ("fry", "measure-coil l0 f=21500")], step_s=1)
    assert "measure-coil l0 f=21500" not in d.sent and not d.manual, d.sent


def test_refusal_is_a_fault():
    rx = queue.Queue()
    d = Dev(rx, end_line="ERR: measure-coil l0 converter still on")
    r, _ = runner(d, rx)
    assert not r.run([("fry", "measure-coil l0"), ("fry", "measure-coil l0 f=21500")], step_s=1)
    assert "measure-coil l0 f=21500" not in d.sent and not d.manual, d.sent


def test_watchdog_acts_unless_marker_says_ok():
    with tempfile.TemporaryDirectory() as tmp:
        m = os.path.join(tmp, "marker")
        assert watchdog_needed(m)
        for text, need in (("running 123\n", True), ("fault\n", True), ("ok\n", False)):
            with open(m, "w") as f:
                f.write(text)
            assert watchdog_needed(m) == need, text


def test_deadline_crosses_midnight():
    import datetime as dt
    t = dt.datetime(2026, 11, 30, 23, 30, tzinfo=dt.timezone.utc).timestamp()
    assert deadline_ts(5 * 60, t) - t == 5.5 * 3600
    t2 = dt.datetime(2026, 12, 1, 0, 30, tzinfo=dt.timezone.utc).timestamp()
    assert deadline_ts(5 * 60, t2) - t2 == 4.5 * 3600


def test_first_sigterm_during_final_restore_finishes_it():
    rx = queue.Queue()
    d = Dev(rx)
    r, _ = runner(d, rx)
    r.touched = ["fry"]
    d.manual = True
    real = r.restore
    calls = []

    def restore(host):
        calls.append(host)
        if len(calls) == 1:
            raise SystemExit(3)  # TERM lands inside the restore
        return real(host)
    r.restore = restore
    try:
        r.run([], step_s=1)
        raise AssertionError("the SystemExit must be re-raised after the restore")
    except SystemExit:
        pass
    assert calls == ["fry", "fry"] and not d.manual and d.sent[-1] == "mppt", (calls, d.sent)


def test_boot_check_finds_runs_left_running():
    with tempfile.TemporaryDirectory() as tmp:
        for name, text in (("a.state", "running 12 fry,flat\n"), ("b.state", "ok\n"), ("c.state", "fault\n")):
            with open(os.path.join(tmp, name), "w") as f:
                f.write(text)
        assert interrupted_runs(tmp) == [(os.path.join(tmp, "a.state"), ["fry", "flat"])]
    assert interrupted_runs("/nonexistent-dir") == []


if __name__ == "__main__":
    tests = [v for k, v in sorted(globals().items()) if k.startswith("test_")]
    fails = 0
    for t in tests:
        try:
            t()
            print(f"  [PASS] {t.__name__}")
        except Exception as e:
            fails += 1
            print(f"  [FAIL] {t.__name__}: {e!r}")
    print(f"\n{len(tests) - fails}/{len(tests)} passed")
    sys.exit(1 if fails else 0)
