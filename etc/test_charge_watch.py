"""Tests for etc/charge_watch.py's pure parts (no network)."""
import os
import sys
from datetime import datetime, timezone

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import charge_watch as cw  # noqa: E402

LOG = [
    "2026-11-30 17:27:48,285      fry: I (47739) mppt: backoff 60s [sweep-no-mpp]",
    "2026-11-30 17:29:23,306     flat: W (14991917) mppt: backoff 5s [minpulse-M]",
    "2026-11-30 17:38:49,718      fry: I (709286) ota: OTA Succeed, Rebooting...",
    "2026-11-30 17:38:49,771      fry: Rebooting",
    "2026-11-30 17:38:58,008      fry: ina22x: i2c_hs_freq=380000 on, self-test bad/us: plain 0/136",
    "2026-11-30 17:39:01,776      fry: reset reason: SW",
    "2026-11-30 17:40:00,000      fry: reset reason: BROWNOUT",
    "2026-11-30 17:41:00,000      fry: E (1) main: ADC stall 120 ms, shutdown",
    "2026-11-30 17:42:00,000 bench139c: ADC stall 50 ms, shutdown",
]


def test_log_errors():
    e = cw.log_errors(LOG, ["fry", "flat"])
    assert [m for _, m in e["fry"]] == ["reset reason: BROWNOUT", "E (1) main: ADC stall 120 ms, shutdown"]
    assert [m for _, m in e["flat"]] == ["W (14991917) mppt: backoff 5s [minpulse-M]"]


def test_minpulse():
    L = ["2026-11-30 17:29:23,297     flat: W (1) mppt: Vout 26.40 / Vin 30.22 (I 0.03) at the LS min pulse ratio limit, shutdown",
         "2026-11-30 17:29:23,306     flat: W (2) mppt: backoff 5s [minpulse-M]",
         "2026-11-30 17:30:23,297     flat: W (3) mppt: Vout 26.40 / Vin 27.22 (I 4.10) at the LS min pulse ratio limit, shutdown",
         "2026-11-30 17:30:23,306     flat: W (4) mppt: backoff 5s [minpulse-M]",
         "2026-11-30 17:31:23,306     flat: W (5) mppt: backoff 5s [minpulse-M]"]
    assert [m for _, m in cw.log_errors(L, ["flat"])["flat"]] == [
        "W (4) mppt: backoff 5s [minpulse-M]", "W (5) mppt: backoff 5s [minpulse-M]"]
    stale = ["2026-11-30 17:29:23,297     flat: W (1) mppt: Vout 26.40 / Vin 30.22 (I 0.03) at the LS min pulse ratio limit, shutdown",
             "2026-11-30 17:29:23,306     flat: (9): PWM disabled (duty cycle was 941)",
             "2026-11-30 23:31:00,000     flat: W (6) mppt: backoff 5s [minpulse-M]"]
    assert len(cw.log_errors(stale, ["flat"])["flat"]) == 1  # orphan backoff long after an idle stop
    t = datetime(2026, 11, 30, 17, 40, tzinfo=timezone.utc).timestamp()
    pair_then_orphan = L[:2] + [stale[2]]
    assert len(cw.log_errors(pair_then_orphan, ["flat"], t)["flat"]) == 1
    assert cw.log_errors(L[:1] + stale[1:2] + L[1:2], ["flat"])["flat"] == []  # PWM line in between
    other = L[:1] + ["2026-11-30 17:29:23,306      fry: W (7) mppt: backoff 5s [minpulse-M]"]
    assert len(cw.log_errors(other, ["flat", "fry"])["fry"]) == 1


def test_log_window():
    t = datetime(2026, 11, 30, 17, 40, tzinfo=timezone.utc).timestamp()
    e = cw.log_errors(LOG, ["fry", "flat"], t)
    assert [m for _, m in e["fry"]] == ["reset reason: BROWNOUT", "E (1) main: ADC stall 120 ms, shutdown"]
    assert e["flat"] == []


def test_flags():
    now = 1000.0
    ok = dict(t_last=990.0, P=300.0, chg=0, vcell=3.40, vcell_max=3.45, bms_age=5)
    assert cw.flags(ok, 3.55, now) == []
    assert cw.flags({}, 3.55, now) == ["no telemetry"]
    assert cw.flags({"error": "x"}, 3.55, now) == ["influx: x"]
    assert any("cell 3.600" in f for f in cw.flags({**ok, "vcell_max": 3.60}, 3.55, now))
    assert any("cell 3.700" in f for f in cw.flags({**ok, "vcell": 3.70, "vcell_max": 3.70}, 3.55, now))
    assert any("stale" in f for f in cw.flags({**ok, "vcell": None}, 3.55, now))
    assert any("silent" in f for f in cw.flags({**ok, "t_last": 100.0}, 3.55, now))
    assert any("no charger row" in f for f in cw.flags({**ok, "chg": None}, 3.55, now))
    idle = {**ok, "P": 0.0, "t_last": now - 600, "chg": None, "vcell": None}
    assert cw.flags(idle, 3.55, now) == []
    assert any("silent" in f for f in cw.flags({**idle, "t_last": now - 1300}, 3.55, now))
    assert any("cell 3.600" in f for f in cw.flags({**idle, "vcell_max": 3.60}, 3.55, now))
    assert any("silent" in f for f in cw.flags({**ok, "P": None, "t_last": now - 600}, 3.55, now))


def test_log_flags():
    t = lambda h, m: datetime(2026, 11, 30, h, m, tzinfo=timezone.utc).timestamp()
    now = t(17, 42)
    f = cw.log_flags(LOG, ["fry", "flat"], t(17, 30), now)
    assert f["fry"] == [] and f["flat"] == ["log: last line 757s ago"]
    f = cw.log_flags(LOG, ["fry"], t(16, 0), now)
    assert f["fry"] and "covers only" in f["fry"][0]
    assert cw.log_flags(LOG, ["fry"], t(17, 30), t(18, 0))["fry"] == ["log: last line 1140s ago"]
    assert cw.log_flags(LOG, ["x"], t(17, 30), now)["x"] == ["log: no line from this device in the scanned log"]
    assert cw.log_flags(["garbage"], ["fry"], 0, now)["fry"] == ["log: no timestamped lines"]


def test_since():
    assert cw.since_s("30m") == 1800 and cw.since_s("2h") == 7200
    try:
        cw.since_s("30")
        assert False
    except ValueError:
        pass


def test_stale_full():
    L = ["2026-12-10 16:34:54,539      fry: W (891224) charger: restored termination released: BMS data n/a",
         "2026-12-10 16:35:10,000     flat: W (1) charger: BMS cells stale near full (vcell 3.338, terminated): converter held off",
         "2026-12-10 16:35:10,001     flat: I (2) mppt: backoff 4s [stale-full]",
         "2026-12-10 17:05:10,000     flat: W (3) charger: stale-full hold-off released (idle Vout, Vout 25.90, 36.8 Ah)",
         "2026-12-10 17:15:10,000     flat: W (4) charger: stale-full: converter held off again (run time)",
         "2026-12-10 17:20:00,000     flat: W (5) charger: stale-full hold-off ended: cells fresh"]
    e = cw.log_errors(L, ["fry", "flat"])
    assert len(e["fry"]) == 1 and "BMS data n/a" in e["fry"][0][1]
    assert [m.split(": ", 1)[1][:24] for _, m in e["flat"]] == [
        "BMS cells stale near ful", "stale-full hold-off rele", "stale-full: converter he"]


if __name__ == "__main__":
    for k, f in list(globals().items()):
        if k.startswith("test_"):
            f()
    print("ok")
