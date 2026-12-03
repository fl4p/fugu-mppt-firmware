#!/usr/bin/env python3
"""Host tests for coil_night.Runner against a fake device. Run: python3 etc/havan/test_coil_night.py"""
import os
import queue
import sys
import tempfile
import threading
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from coil_night import (Runner, deadline_ts, fit_vincal, interrupted_runs, parse_sens, runner_alive,  # noqa: E402
                        vincal_duties, watchdog_needed)


class Dev:
    """Fake converter: acks commands, logs a status line, finishes measure-coil unless told not to."""

    def __init__(self, rx, host="fry", vin=6.8, drop=(), finish=True, fault=False, dead_after=None,
                 busy_s=0.0, end_line="measure-coil: done, manual PWM at duty 0 ('mppt' resumes tracking)",
                 refuse=False, pre_ok=True, boots=99, fail=(), psu_errs=0, k=1.0087, c=0.012, trip_at=None,
                 gate=0.0, no_dt=False, d_err=0.0, pre_fault=False, pre_trip=False, pf_ticks=None, decay_to=25.8,
                 drop_ungated=False, trip_no_ok=False, nan_at=None, pre_v=28.0):
        self.rx, self.host, self.vin = rx, host, vin
        self.topo, self.conf_topo, self.hold, self.refuse, self.pre_ok, self.boots = \
            "buck", "buck", None, refuse, pre_ok, boots
        self.fail, self.swept, self.psu_errs = set(fail), False, psu_errs
        self.drop, self.finish, self.fault, self.dead_after = set(drop), finish, fault, dead_after
        self.busy_s, self.end_line, self.busy = busy_s, end_line, False
        self.manual, self.sent = False, []
        self.k, self.c, self.trip_at, self.forced = k, c, trip_at, False  # vincal plant: panel gain, duty offset
        self.duty, self.period = 0, 4103 + 32  # pwmMax + LS->HS dead band
        self.gate, self.no_dt, self.d_err = gate, no_dt, d_err  # engage duty, `dt` silent, reported-D error
        self.ungated, self.drop_ungated = False, drop_ungated  # drop_ungated: forced! acts like plain forced
        self.pre_trip, self.pf_ticks, self.decay_to = pre_trip, pf_ticks, decay_to  # decay_to: panel side after dc 0  # pf_ticks: a wrong period in the pwm-freq readout
        self.pre_fault, self.trip_no_ok, self.nan_at, self.pre_v = pre_fault, trip_no_ok, nan_at, pre_v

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
            self.duty = 0
            if self.topo == "boost" and self.decay_to is not None and self.vin > self.decay_to:
                self.vin = self.decay_to  # backflow switch open: the dark string drains the panel side (fry 12-03)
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
                self.vin = self.pre_v
            if self.pre_trip:  # as on fry 12-03: input-open guard, then the PSU overshoot retry
                self.rx.put((host, "E (33005) MPPT: Boost D=75% but Vout 7.58 < Vin 25.98 at I 0.00: input open, shutdown"))
                self.rx.put((host, "W (43417) mppt: PSU fast retry [Vout-OV] (trip 1)"))
            if self.pre_fault:
                self.rx.put((host, "E (3) mppt: ADC stall 60 ms, shutdown"))
        elif cmd == "dt":  # MCPWM with the dead-time module bypassed, as fry and flat
            self.rx.put((host, "W (1) main: dt: module bypassed at boot (board.conf pwm_deadtime_hl_ns=0)"))
            self.rx.put((host, f"ERR: {cmd}"))
            return
        elif cmd == "pwm-freq":
            if self.no_dt:
                return
            self.rx.put((host, f"pwm-freq 38996.00 Hz period_ticks={self.pf_ticks or self.period} res=160000000 "
                               f"pwmMax={self.period} hs_off=0 maxHS=3692 nominal=39000"))
        elif cmd == "sync":
            d = self.duty / self.period
            st = "off" if not self.forced else ("on (ungated)" if self.ungated else "armed")
            self.rx.put((host, f"sync rect on, forced pwm {st} (D={d + self.d_err:.3f}, engage>=0.541) pwmLS=0"))
        elif cmd in ("sync forced", "sync forced!"):
            self.forced = True
            self.ungated = cmd.endswith("!") and not self.drop_ungated
        elif cmd == "sync off":
            self.forced = False
            if self.duty and self.topo == "boost":  # diode-emulating boost into the open panel side pumps it up
                self.vin = 61.0
                self.rx.put((host, "E (2) mppt: Vout-OV TRIP"))
                self.duty = 0
        elif cmd == "dc 0":
            self.duty = 0
            self.ungated = False  # disable() clears the forced! override
        elif cmd.startswith("dc ") and self.forced and not self.ungated:
            # gated forced PWM stays armed: the diode-emulating boost pumps the open panel side in DCM to the dark
            # string's knee (fry 12-03: 59 V at D=0.10, engage threshold 0.54)
            self.duty = int(cmd.split()[1])
            self.vin = 59.0
        elif cmd.startswith("dc ") and self.forced:
            self.duty = int(cmd.split()[1])
            d = self.duty / self.period
            if self.trip_at is not None and d >= self.trip_at:
                self.rx.put((host, "E (2) mppt: Vout-OV TRIP"))
                if self.trip_no_ok:
                    return
            self.vin = self.k * (26.30 - 0.02 * 0.3) / (1 - d - self.c)  # read panel side
        elif cmd == "sensor avg":
            bad = self.nan_at is not None and self.duty / self.period >= self.nan_at
            vo = "nan" if bad else f"{self.vin:.4f}"
            self.rx.put((host, f"sens: vin=26.3000 iin=0.3000 vout={vo} iout=0.1000 ntc=20.0"))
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


def test_parse_sens_and_duties():
    assert parse_sens("I (1) sens: vin=26.6100 vout=33.2 iin=0.300 ") == {"vin": 26.61, "vout": 33.2, "iin": 0.3}
    assert parse_sens("V=26.6/33.2") is None
    d = vincal_duties("vincal")
    assert d[0] == 0.1 and d[-1] == 0.5 and len(d) == 9
    assert vincal_duties("vincal 0.2 0.4 0.1") == [0.2, 0.3, 0.4]
    assert vincal_duties("vincal 0.1 0.6 0.3") == [0.1, 0.4]  # never past d1
    for bad in ("vincal 0.5 0.2 0.05", "vincal 0.1 0.7", "vincal 0.1 0.5 -0.1", "vincal 0 0.5", "vincal nan 0.5",
                "vincal 0.1 0.5 0.05 9"):
        try:
            vincal_duties(bad)
        except ValueError:
            continue
        raise AssertionError(bad)


def test_fit_vincal_recovers_gain_with_offset_and_loss():
    import random
    random.seed(1)
    k, c, R = 1.0087, 0.015, 0.03
    rows = []
    for i in range(9):
        d = 0.1 + 0.05 * i
        il = 0.2 + 0.4 * d
        vl = 26.6
        vh = k * (vl - R * il) / (1 - d - c) * (1 + random.gauss(0, 2e-5))
        rows.append((d, vl, vh, il))
    f, why = fit_vincal(rows)
    # the R Il drop (0.006-0.012 V of 26.6) is absorbed into k: within the reported bound
    assert why is None and abs(f["k"] - k) < 3e-4 + f["drop"] * k and abs(f["c"] - c) < 3e-3 and f["ek"] < 3e-4, f
    assert fit_vincal(rows[:3])[0] is None
    assert fit_vincal([(0.1 + 0.01 * i, 26.6, 30, 0.2) for i in range(6)])[0] is None  # span under 0.15


def test_fit_vincal_rejects_implausible_data():
    d = [0.1 + 0.05 * i for i in range(9)]
    flat = [(x, 26.3, 28.0, 0.2) for x in d]  # panel side not following D: zero slope
    assert "not negative" in fit_vincal(flat)[1]
    wrong = [(x, 26.3, 30.0 - 10 * x, 0.2) for x in d]  # falls with D
    assert fit_vincal(wrong)[0] is None
    off = [(x, 26.3, 1.3 * 26.3 / (1 - x), 0.2) for x in d]  # k 1.3
    assert "outside" in fit_vincal(off)[1]
    noisy = [(x, 26.3, 26.3 / (1 - x) * (1 + (0.03 if i % 2 else -0.03)), 0.2) for i, x in enumerate(d)]
    assert "uncertain" in fit_vincal(noisy)[1]
    assert fit_vincal([(x, 26.3, float("nan"), 0.2) for x in d])[0] is None


def vincal_run(pre="psu 28", **kw):
    rx = queue.Queue()
    dev = Dev(rx, **kw)
    r = Runner(dev.send, rx, [].append, ack_s=0.3, status_s=0.3, restore_s=1.5, boot_s=0.5, pre_s=0.5,
               boost={"fry": pre}, settle_s=0.05, reads=1)
    out = []
    r.out = out.append
    dev.status()
    ok = r.run([("fry", "vincal")])
    return ok, dev, out


def test_vincal_sweeps_up_cleans_up_and_reports_gain():
    ok, dev, out = vincal_run()
    assert ok, out
    sent = dev.sent
    i0 = sent.index("sync forced!")
    assert sent.index("ovset 60") < sent.index("bf 1") < i0
    dcs = [int(c.split()[1]) for c in sent[i0:] if c.startswith("dc ") and c != "dc 0"]
    assert dcs == sorted(dcs) and len(dcs) == 9  # rising only
    tail = sent[len(sent) - 1 - sent[::-1].index("dc 0") - 0:]
    assert sent.index("sync off") > i0 and tail[:4] == ["dc 0", "sync off", "ovset 0", "bf 0"], sent
    assert dcs[-1] == round(0.5 * 4135)  # D scaled by the period `pwm-freq` reports
    res = [o for o in out if "vincal: k=" in o]
    assert res and "k=1.008" in res[0] and not any("TRIP" in o for o in out), out
    assert dev.topo == "buck" and not dev.manual  # reverted and restored


def test_vincal_fault_mid_sweep_stops_at_once_and_restores():
    ok, dev, out = vincal_run(trip_at=0.3)
    assert not ok
    trip = next(c for c in dev.sent if c.startswith("dc ") and int(c.split()[1]) >= 0.3 * 4135)
    after = dev.sent[dev.sent.index(trip) + 1:]
    assert after[:4] == ["dc 0", "sync off", "ovset 0", "bf 0"], dev.sent  # no more reads first
    assert dev.topo == "buck" and not dev.manual


def test_vincal_failed_stop_keeps_forced_pwm_and_ov_limit():
    ok, dev, out = vincal_run(fail={"dc 0"})
    assert not ok
    after = dev.sent[dev.sent.index("sync forced!"):]
    assert not {"sync off", "ovset 0", "bf 0"} & set(after[:after.index("restart")] if "restart" in after else after), dev.sent
    assert not any("TRIP" in o for o in out) and dev.vin < 60, out  # the open panel side was never pumped
    assert any("dc 0' failed" in o for o in out), out


def test_vincal_needs_the_timer_period():
    ok, dev, out = vincal_run(no_dt=True)
    assert not ok and "sync forced!" not in dev.sent
    assert any("no timer period" in o for o in out), out


def test_vincal_catches_a_wrong_period_from_the_device_duty():
    ok, dev, out = vincal_run(pf_ticks=4103)  # 32 ct short: sent D runs 0.8 % high
    assert not ok and not any("vincal: k=" in o for o in out), out
    assert any("forced PWM on (ungated) at D=" in o for o in out), out


def test_vincal_needs_forced_pwm_engaged_at_the_sent_duty():
    ok, dev, out = vincal_run(drop_ungated=True)  # stays armed and pumps the panel side to 59 V, as fry 12-03
    assert not ok and not any("vincal: k=" in o for o in out), out
    assert any("forced PWM armed" in o for o in out), out
    assert len([c for c in dev.sent if c.startswith("dc ") and c != "dc 0"]) == 1, dev.sent  # no second step
    first = next(c for c in dev.sent if c.startswith("dc ") and c != "dc 0")
    after = dev.sent[dev.sent.index(first) + 1:]
    assert after[:2] == ["sync", "dc 0"], dev.sent  # one sync check, then the stop
    assert dev.vin < 60, dev.vin
    ok, dev, out = vincal_run(d_err=0.01)  # device runs another duty than sent
    assert not ok and not any("vincal: k=" in o for o in out), out


def test_vincal_stops_above_the_panel_limit():
    ok, dev, out = vincal_run(k=1.0, c=0.0)  # 0.50 -> 52.6 V, under the limit
    assert ok and f"dc {round(0.5 * 4135)}" in dev.sent
    ok, dev, out = vincal_run(k=1.09, c=0.0)  # 0.45 -> 52.1 V; 0.50 predicted 58.2 V with the c envelope: never sent
    assert ok, out
    assert f"dc {round(0.45 * 4135)}" in dev.sent and f"dc {round(0.5 * 4135)}" not in dev.sent
    assert any("could put the panel side over" in o for o in out), out


def test_vincal_checks_the_first_step_too():
    rx = queue.Queue()
    dev = Dev(rx)
    r = Runner(dev.send, rx, [].append, ack_s=0.3, status_s=0.3, restore_s=1.5, boot_s=0.5, pre_s=0.5,
               boost={"fry": "psu 28"}, settle_s=0.05, reads=1)
    out = []
    r.out = out.append
    dev.status()
    assert not r.run([("fry", "vincal 0.55 0.6 0.05")])  # 26.3/(1-0.55) = 58.4 V
    assert not any(c.startswith("dc ") and c != "dc 0" for c in dev.sent), dev.sent
    assert any("could put the panel side over" in o for o in out), out


def test_vincal_trip_without_ok_is_not_resent():
    ok, dev, out = vincal_run(trip_at=0.3, trip_no_ok=True)
    assert not ok
    trip = next(c for c in dev.sent if c.startswith("dc ") and int(c.split()[1]) >= 0.3 * 4135)
    assert dev.sent.count(trip) == 1, dev.sent
    after = dev.sent[dev.sent.index(trip) + 1:]
    assert after[:4] == ["dc 0", "sync off", "ovset 0", "bf 0"], dev.sent


def test_vincal_refuses_after_a_precharge_fault():
    ok, dev, out = vincal_run(pre_fault=True)
    assert not ok and "sync forced!" not in dev.sent, dev.sent


def test_vincal_runs_after_converter_trips_in_the_precharge():
    ok, dev, out = vincal_run(pre_trip=True)
    assert ok, out
    assert any("during the precharge: E (33005) MPPT: Boost" in o for o in out), out
    assert any("vincal: k=" in o for o in out), out


def test_vincal_stops_on_a_bad_sample():
    ok, dev, out = vincal_run(nan_at=0.1)
    assert not ok
    assert len([c for c in dev.sent if c.startswith("dc ") and c != "dc 0"]) == 1, dev.sent
    assert any("bad sensor reading" in o for o in out), out


def test_vincal_needs_the_panel_side_near_the_battery_after_dc_0():
    ok, dev, out = vincal_run(decay_to=24.0)  # 2.3 V below 26.3
    assert not ok and "sync forced!" not in dev.sent and "bf 1" not in dev.sent, dev.sent
    ok, dev, out = vincal_run(decay_to=25.8)  # as fry: 27.7 V precharge, 25.83 V a second after dc 0
    assert ok, out


def test_vincal_needs_boost():
    rx = queue.Queue()
    dev = Dev(rx)
    r, out = runner(dev, rx)
    assert not r.run([("fry", "vincal")])
    assert "sync forced!" not in dev.sent


def test_vincal_refuses_an_uncharged_panel_side():
    ok, dev, out = vincal_run(pre="")  # no precharge: panel side at the dark 6.8 V
    assert not ok
    assert "sync forced!" not in dev.sent and not any(c.startswith("dc ") and c != "dc 0" for c in dev.sent)
    assert any("not precharged" in o for o in out), out
    assert dev.topo == "buck" and not dev.manual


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
