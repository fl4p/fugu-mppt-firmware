#!/usr/bin/env python3
"""Host tests for coil_night.Runner against a fake device. Run: python3 etc/havan/test_coil_night.py"""
import os
import queue
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from coil_night import Runner, deadline_ts, interrupted_runs, runner_alive, watchdog_needed  # noqa: E402


class Dev:
    """Fake converter: acks commands, logs a status line, finishes measure-coil unless told not to."""

    def __init__(self, rx, host="fry", vin=6.8, drop=(), finish=True, fault=False, dead_after=None,
                 busy_s=0.0, end_line="measure-coil: done, manual PWM at duty 0 ('mppt' resumes tracking)",
                 refuse=False, pre_ok=True, boots=99, fail=(), psu_errs=0):
        self.rx, self.host, self.vin = rx, host, vin
        self.topo, self.conf_topo, self.hold, self.refuse, self.pre_ok, self.boots = \
            "buck", "buck", None, refuse, pre_ok, boots
        self.fail, self.swept, self.psu_errs = set(fail), False, psu_errs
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
        v = f"{self.vin:.2f}/26.30" if self.topo == "buck" else f"26.30/{self.vin:.2f}"  # boost: Vin is the battery
        self.rx.put((self.host, f"V={v} I=0.00/0.00A 0.0W st={st} lag=0"))

    def send(self, host, cmd):
        assert host == self.host
        self.sent.append(cmd)
        if self.dead_after is not None and len(self.sent) > self.dead_after:
            return
        if cmd in self.drop:
            self.status()
            return
        self.rx.put((host, f"I (1) main: received serial command: '{cmd}'"))
        if cmd in self.fail:
            self.rx.put((host, f"ERR: {cmd}"))
            return
        if cmd == "dc 0":
            self.manual = True
        elif cmd == "mppt":
            if self.busy:  # refused while measuring, no status line
                return
            self.manual = False
        elif cmd.startswith("set-config converter.conf topo "):
            self.conf_topo = cmd.split()[-1]
        elif cmd == "set-config tracker.conf target_duty_cycle 0":
            self.hold = 0
        elif cmd == "del-config tracker.conf target_duty_cycle":
            if self.hold is None:
                self.rx.put((host, f"ERR: {cmd}"))
                return
            self.hold = None
        elif cmd == "restart":  # the firmware restarts also mid-measurement
            self.busy = False
            self.topo = self.conf_topo
            self.manual = self.hold == 0
            if self.topo == "boost" and self.hold is None:
                self.swept = True  # boots into a sweep from the battery into the panel side
            if self.boots <= 0:
                return
            self.boots -= 1
            self.rx.put((host, "I (7435) main: setup() done."))
            self.rx.put((host, "V= nan/  nan I= nan/  nanA st= MANU,1"))  # before the sensor calibration
            self.status()
            return
        elif cmd == "get-config converter.conf topo":
            self.rx.put((host, f"Conf '/littlefs/conf/converter.conf:topo' = '{self.conf_topo}'"))
        elif cmd == "get-config tracker.conf target_duty_cycle":
            v = "" if self.hold is None else str(self.hold)
            self.rx.put((host, f"Conf '/littlefs/conf/tracker.conf:target_duty_cycle' = '{v}'"))
        elif cmd.startswith("psu "):
            if self.psu_errs:  # just after boot: "psu: RT transition timed out"
                self.psu_errs -= 1
                self.rx.put((host, f"ERR: {cmd}"))
                return
            if self.pre_ok and self.topo == "boost":
                self.vin = 28.0
        elif cmd.startswith("measure-coil"):
            if self.refuse:
                self.rx.put((host, f"measure-coil: need Vin>Vout+1 (Vin={self.vin:.2f} Vout=26.56)"))
                self.rx.put((host, self.end_line))
                self.manual = True
                self.status()
                return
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
        if not cmd.startswith("measure-coil"):
            self.rx.put((host, f"OK: {cmd}"))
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
        with open(os.path.join(tmp, "d.state"), "w") as f:
            f.write("fault boost=fry\n")
        with open(os.path.join(tmp, "e.state"), "w") as f:
            f.write("running 13 fry,flat boost=flat\n")
        assert interrupted_runs(tmp) == [(os.path.join(tmp, "a.state"), ["fry", "flat"], []),
                                         (os.path.join(tmp, "d.state"), ["fry"], ["fry"]),
                                         (os.path.join(tmp, "e.state"), ["fry", "flat"], ["flat"])]
    assert interrupted_runs("/nonexistent-dir") == []



def boost_runner(dev, rx, boost):
    r, out = runner(dev, rx)
    r.boot_s, r.pre_s, r.restore_s, r.boost = 0.5, 0.5, 2.0, boost
    seen = []
    r.on_boost = seen.append
    return r, out, seen


def test_refusal_without_result_is_a_fault():
    # 2026-12-01: every step printed "need Vin>Vout+1" then "done", and the run said ok
    rx = queue.Queue()
    d = Dev(rx, refuse=True)
    r, out = runner(d, rx)
    assert not r.run([("fry", "measure-coil l0"), ("fry", "measure-coil l0 f=21500")], step_s=1)
    assert "measure-coil l0 f=21500" not in d.sent and not d.manual, d.sent
    assert any("without a result" in o for o in out)


def test_boost_flips_once_measures_and_reverts():
    rx = queue.Queue()
    d = Dev(rx)
    r, out, seen = boost_runner(d, rx, {"fry": "psu 28"})
    assert r.run([("fry", "measure-coil l0"), ("fry", "measure-coil l0 f=21500")], step_s=1), out
    rb = ["restart", "get-config converter.conf topo", "get-config tracker.conf target_duty_cycle"]
    flip = ["set-config tracker.conf target_duty_cycle 0", "set-config converter.conf topo boost"] + rb
    back = ["set-config converter.conf topo buck", "del-config tracker.conf target_duty_cycle"] + rb
    meas = lambda c: ["psu 28", "dc 0", c]
    assert d.sent == flip + meas("measure-coil l0") + meas("measure-coil l0 f=21500") + back + ["mppt"], d.sent
    assert d.topo == "buck" and d.hold is None and not d.manual and seen == [["fry"], []] and not d.swept


def test_boost_without_precharge_command_uses_firmware_precharge():
    rx = queue.Queue()
    d = Dev(rx, host="flat")
    r, _, _ = boost_runner(d, rx, {"flat": ""})
    assert r.run([("flat", "measure-coil l0")], step_s=1)
    assert "psu 28" not in " ".join(d.sent) and d.topo == "buck" and d.hold is None


def test_boost_precharge_failure_reverts():
    rx = queue.Queue()
    d = Dev(rx, pre_ok=False)
    r, out, seen = boost_runner(d, rx, {"fry": "psu 28"})
    assert not r.run([("fry", "measure-coil l0")], step_s=1)
    assert "measure-coil l0" not in d.sent and d.topo == "buck" and d.hold is None and not d.manual, d.sent
    assert seen[-1] == []


def test_boost_device_that_never_boots_back_is_reported_in_boost():
    rx = queue.Queue()
    d = Dev(rx, boots=1)  # comes up in boost, never again
    r, out, seen = boost_runner(d, rx, {"fry": ""})
    assert not r.run([("fry", "measure-coil l0")], step_s=1)
    assert r.flipped == ["fry"] and seen[-1] == ["fry"]
    assert any("still be in boost" in o for o in out)


def test_boost_flip_not_confirmed_is_a_fault_and_reverts():
    rx = queue.Queue()
    d = Dev(rx, drop={"set-config converter.conf topo boost"})
    r, _, seen = boost_runner(d, rx, {"fry": ""})
    assert not r.run([("fry", "measure-coil l0")], step_s=1)
    assert "measure-coil l0" not in d.sent and d.topo == "buck" and d.hold is None and not d.manual, d.sent
    assert seen[-1] == [] and not d.swept


def test_failed_hold_write_never_restarts_into_boost():
    # littlefs full: the hold write answers ERR; a boost boot without it would sweep
    rx = queue.Queue()
    d = Dev(rx, fail={"set-config tracker.conf target_duty_cycle 0"})
    r, _, seen = boost_runner(d, rx, {"fry": ""})
    assert not r.run([("fry", "measure-coil l0")], step_s=1)
    assert "set-config converter.conf topo boost" not in d.sent and not d.swept, d.sent
    assert d.topo == "buck" and not d.manual and seen[-1] == []


def test_failed_hold_delete_is_not_reported_restored():
    rx = queue.Queue()
    d = Dev(rx, fail={"del-config tracker.conf target_duty_cycle"})
    r, out, seen = boost_runner(d, rx, {"fry": ""})
    assert not r.run([("fry", "measure-coil l0")], step_s=1)
    assert r.flipped == ["fry"] and seen[-1] == ["fry"] and d.hold == 0


def test_boost_host_then_buck_host_reverts_before_moving_on():
    rx = queue.Queue()
    d = Dev(rx, host="fry")
    r, _, _ = boost_runner(d, rx, {"fry": ""})
    sent = []
    real = d.send

    def send(host, cmd):
        sent.append((host, cmd))
        if host == "fry":
            real(host, cmd)
        elif cmd == "dc 0":
            rx.put((host, "I (1) main: received serial command: 'dc 0'"))
    r.send = send
    r.run([("fry", "measure-coil l0"), ("flat", "measure-coil l0")], step_s=1)
    i_rev = sent.index(("fry", "set-config converter.conf topo buck"))
    assert all(h == "fry" for h, _ in sent[:i_rev + 1])


def test_watchdog_restore_reverts_boost_from_marker():
    rx = queue.Queue()
    d = Dev(rx)
    d.topo = d.conf_topo = "boost"
    d.hold, d.manual = 0, True
    r, _, _ = boost_runner(d, rx, {})
    r.flipped = ["fry"]
    assert r.restore("fry") and d.topo == "buck" and d.hold is None and not d.manual and not r.flipped



def test_live_runner_is_left_alone():
    assert not runner_alive("running 999999999 fry") and not runner_alive("ok") and not runner_alive("")
    if os.path.isdir("/proc"):  # Linux (havan): this process's cmdline names test_coil_night
        assert runner_alive(f"running {os.getpid()} fry boost=fry")
        with tempfile.TemporaryDirectory() as tmp:
            with open(os.path.join(tmp, "a.state"), "w") as f:
                f.write(f"running {os.getpid()} fry boost=fry\n")
            assert interrupted_runs(tmp) == []



def test_precharge_refused_once_after_boot_is_retried():
    # 2026-12-02 18:22: psu 28 right after the boost restart answered ERR (RT transition timed out)
    rx = queue.Queue()
    d = Dev(rx, psu_errs=1)
    r, out, _ = boost_runner(d, rx, {"fry": "psu 28"})
    assert r.run([("fry", "measure-coil l0")], step_s=1), out
    assert d.sent.count("psu 28") == 2 and d.topo == "buck" and not d.manual and not d.swept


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
