// Host test for the terminated / no-Vout-authority pinning in BatteryCharger (src/charge/charger.h).
//
//   clang++ -std=gnu++20 -fexceptions -I test/host-stub -I test/host-stub/arduino-shim -I src \
//       test/host-stub/charger-term-test.cpp -o /tmp/charger-term-test && /tmp/charger-term-test
//
#include <cassert>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <memory>
#include <optional>
using std::min;
using std::max;
#include "mock.h"
#include "charge/charger.h"
#include "control/pd_control.h"
#include "lfp_pack.h"

time_us loopWallClockUs_ = 0;
MqttService MQTT;
void MqttService::subscribeTopic(const std::string &, MqttMsgCallback) {}
bool MqttService::init(const ConfFile &) { return true; }
void MqttService::close() {}
bool MqttService::onStart() { return false; }
void MqttService::onStop() {}
void MqttService::onTick() {}
void MqttService::_handleEvent(esp_event_base_t, int32_t, void *) {}
void MqttService::_invokeForTest(const std::string &, const char *, int) {}
float strntof(const char *dat, int len) { return strtof(std::string(dat, len).c_str(), nullptr); }
volatile uint32_t loopWallTicks_ = 0;

static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("  FAIL: " __VA_ARGS__); printf("\n"); ++g_fail; } } while (0)

static BatChargerParams params() {
    BatChargerParams p;
    p.Vbat_max = 29.0f;
    p.Vbat_fallback = 26.8f;
    p.cv_eoc = 3.5f;
    p.cv_min = 3.35f;
    p.n_cells = 8;
    p.Cbat = 280.f;
    p.tail_c_rate = 0.05f;
    p.Iout_lim = 40.f;
    p.recharge_dod = 0.15f;
    p.vout_offset_max = 0.6f;
    return p;
}

static void frames(BatteryCharger &c, float vcell, float ibat, int n, bool authority) {
    for (int i = 0; i < n; ++i) {
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        c.batSt.setVcellHigh(vcell);
        c.batSt.updateBatCurrent(ibat);
        c.update(26.7f, 0.f, authority);
    }
}

static void latch(BatteryCharger &c, bool authority) {
    c.termCond.reset();
    frames(c, c.params.cv_min + 0.10f, 0.1f, 20, authority);
}

static const float FLOOR = 26.8f - 0.6f;

static void test_idle_full_pack_yields() {
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    latch(c, true);
    CHECK((bool) c.termCond, "terminated");
    frames(c, 3.36f, 0.1f, 10, false);
    CHECK(std::fabs(c.Vout_max() - FLOOR) < 0.02f, "yield to floor at ~0 A, got %.3f", c.Vout_max());
}

static void test_discharging_pack_joins_with_hysteresis() {
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    latch(c, true);
    frames(c, 3.33f, -4.f, 15, false);
    CHECK(std::fabs(c.Vout_max() - 26.8f) < 0.02f, "join at float while discharging, got %.3f", c.Vout_max());
    frames(c, 3.33f, -0.3f, 15, false);
    CHECK(std::fabs(c.Vout_max() - 26.8f) < 0.02f, "stay joined inside the hysteresis band, got %.3f", c.Vout_max());
    frames(c, 3.36f, 2.f, 15, false);
    CHECK(std::fabs(c.Vout_max() - FLOOR) < 0.02f, "leave when the pack charges, got %.3f", c.Vout_max());
    CHECK((bool) c.termCond, "still terminated");
}

// the start gate: a full pack holds a stopped converter off unless it discharges (the join, with its hysteresis) with
// the cell below float; stale ibat holds it off again
static void test_full_holds_off_unless_discharging() {
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    latch(c, true);
    frames(c, 3.34f, 0.1f, 5, false);
    CHECK(c.fullHoldsOff(), "full at ~0 A: held off");
    frames(c, 3.40f, -2.f, 5, false);
    CHECK(c.fullHoldsOff(), "discharging 2 A, cell above float: held off");
    frames(c, 3.33f, -2.f, 5, false);
    CHECK(!c.fullHoldsOff(), "discharging 2 A, cell below float: may start");
    frames(c, 3.33f, 0.3f, 5, true); // started: authority, inside the hysteresis band
    CHECK(!c.fullHoldsOff(), "running at float: still may run");
    frames(c, 3.34f, 0.3f, 5, false);
    CHECK(!c.fullHoldsOff(), "stopped inside the hysteresis band: may start");
    frames(c, 3.34f, 1.f, 5, false);
    CHECK(c.fullHoldsOff(), "pack charging 1 A: held off");
    frames(c, 3.33f, -2.f, 8, false);
    CHECK(!c.fullHoldsOff(), "precondition: discharging");
    for (int i = 0; i < 60; ++i) { // ibat stops for 240 s
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        c.batSt.setVcellHigh(3.33f);
        c.update(26.7f, 0.f, false);
    }
    CHECK(c.fullHoldsOff(), "stale ibat: held off");
    CHECK((bool) c.termCond, "still terminated");
}

// joined on a discharging pack: the output-current limit caps the start (own iout + 2 A) and integrates -0.25 ibat per
// ibat frame; it ends when the pack is no longer full
static void test_join_current_limit() {
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    latch(c, true);
    frames(c, 3.33f, -2.f, 5, false);
    CHECK(c.Iout_max() <= 2.f + 1e-3f, "off, joined: start capped at 2 A, got %.2f", c.Iout_max());
    auto run = [&](float ibat, float iout, int n) {
        for (int i = 0; i < n; ++i) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            c.batSt.setVcellHigh(3.33f);
            c.batSt.updateBatCurrent(ibat);
            c.update(26.7f, iout, true);
        }
    };
    run(2.f, 4.f, 1);
    const float a = c.Iout_max();
    run(2.f, 4.f, 2);
    CHECK(std::fabs(c.Iout_max() - (a - 1.f)) < 1e-3f, "charging 2 A: limit falls 0.5 A per frame, %.2f -> %.2f", a,
          c.Iout_max());
    run(-1.f, 3.f, 20);
    CHECK(std::fabs(c.Iout_max() - 5.f) < 1e-3f, "discharging: limit rises to iout + 2 A, got %.2f", c.Iout_max());
    run(5.f, 3.f, 40);
    CHECK(std::fabs(c.Iout_max() - 0.25f) < 1e-3f, "floor 0.25 A, got %.2f", c.Iout_max());
    run(-2.f, 3.f, 20);
    for (int i = 0; i < 60; ++i) { // running, ibat stops for 240 s, cells stay fresh
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        c.batSt.setVcellHigh(3.33f);
        c.update(26.7f, 3.f, true);
    }
    CHECK(std::fabs(c.Iout_max() - 0.25f) < 1e-3f, "running, stale ibat: limit at the floor, got %.2f", c.Iout_max());
    c.termCond.reset();
    run(5.f, 3.f, 1);
    CHECK(c.Iout_max() > 5.f, "released: no join limit, got %.2f", c.Iout_max());

    // the update that joins must not allow a start before the limit is in place
    BatteryCharger d; d.params = params(); setWallClockUs(1'000'000ULL);
    latch(d, true);
    frames(d, 3.33f, 0.1f, 5, false);
    for (int i = 0; i < 5; ++i) {
        frames(d, 3.33f, -2.f, 1, false);
        CHECK(d.fullHoldsOff() || d.Iout_max() <= 2.f + 1e-3f, "join frame %d: start allowed with limit %.2f", i,
              d.Iout_max());
    }
    CHECK(!d.fullHoldsOff(), "joined: may start");
    // the pack starts charging: a start allowed on any frame keeps the limit once running
    bool started = false;
    for (int i = 0; i < 12 && !started; ++i) {
        frames(d, 3.33f, 2.f, 1, false);
        if (d.batSt.ibatSmoothed() <= 0.5f || d.fullHoldsOff()) continue; // the frame that leaves the join
        started = true;
        for (int k = 0; k < 3; ++k) { // running, its Vout reads 0.9 V low
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            d.batSt.setVcellHigh(3.33f);
            d.batSt.updateBatCurrent(2.f);
            d.update(25.8f, 0.25f, d.chargeHold());
        }
        CHECK(d.Iout_max() <= 2.25f + 1e-3f, "started while leaving, frame %d: limit %.2f", i, d.Iout_max());
    }
    CHECK(started || d.fullHoldsOff(), "pack charging, stopped: held off again");
    for (int k = 0; k < 3; ++k) { // a start just before the leave runs on after it: the limit stays
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        d.batSt.setVcellHigh(3.33f);
        d.batSt.updateBatCurrent(2.f);
        d.update(25.8f, 0.25f, true);
    }
    CHECK(d.Iout_max() <= 2.25f + 1e-3f, "running after the leave: limit %.2f", d.Iout_max());
}

static void test_join_never_exceeds_float() {
    // disabled converter at night (no authority), long discharge: the pin must not wind up
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    latch(c, true);
    float hi = 0;
    for (int k = 0; k < 200; ++k) { frames(c, 3.31f, -8.f, 1, false); hi = std::max(hi, c.Vout_max()); }
    CHECK(hi <= 26.8f + 1e-3f, "pin never above float, max %.3f", hi);
}

static void test_stale_ibat_yields() {
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    latch(c, true);
    frames(c, 3.33f, -4.f, 15, false);
    for (int i = 0; i < 60; ++i) { // cell frames continue, ibat stops for 240 s
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        c.batSt.setVcellHigh(3.33f);
        c.update(26.7f, 0.f, false);
    }
    CHECK(std::fabs(c.Vout_max() - FLOOR) < 0.02f, "stale ibat falls back to yield, got %.3f", c.Vout_max());
}

static void test_regain_authority_after_unglided_latch() {
    // termination latched while this unit had no authority: no float glide was ever started
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    latch(c, false);
    CHECK((bool) c.termCond, "terminated without authority");
    frames(c, 3.34f, 0.f, 3, true); // regains authority, cells below cv_min (no EOC feedback)
    CHECK(c.Vout_max() <= 26.8f + 0.02f, "float target, not Vbat_max, got %.3f", c.Vout_max());
}

static void test_not_terminated_releases_high() {
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    frames(c, 3.30f, -4.f, 10, false);
    CHECK(!(bool) c.termCond, "not terminated");
    CHECK(std::fabs(c.Vout_max() - 29.f) < 0.02f, "no authority, not full: release to Vbat_max, got %.3f", c.Vout_max());
}

// cell frames stop while bulk charging at vout; returns the pin after `sec` seconds of staleness.
// releaseEvery: a stuck-watchdog pin release every n s; voutAfter: bus once frames stop
static float staleAfter(float vcell, float vout, int sec, bool term = false, int releaseEvery = 0,
                        float voutAfter = NAN, float *maxPin = nullptr) {
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    if (term) latch(c, true); else c.termCond.reset();
    for (int i = 0; i < 40; ++i) {
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        c.batSt.setVcellHigh(vcell);
        c.batSt.updateBatCurrent(term ? 0.f : 20.f);
        c.update(vout, 0.f, true);
    }
    if (std::isfinite(voutAfter)) vout = voutAfter;
    float hi = 0;
    for (int t = 1; t <= sec; ++t) {
        setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
        if (releaseEvery && t % releaseEvery == 0) c.releaseVoutPinning("test");
        c.update(t > 200 && releaseEvery ? c.Vout_max() : vout, 0.f, true); // bus follows the cap
        // settled value: just before the next release (a release jumps to Vbat_max and glides back, as before)
        if (t > 200 && (!releaseEvery || t % releaseEvery == releaseEvery - 1)) hi = std::max(hi, c.Vout_max());
    }
    if (maxPin) *maxPin = hi;
    return c.Vout_max();
}

static float rampAt(int sec) { // expected cap: 27.4 V at 180 s ramping to 26.8 V at 780 s
    return 27.4f - 0.6f * std::min(1.f, std::max(0.f, (sec * 1.f - 180.f) / 600.f));
}

static void test_stale_cells_hold_bus() {
    float v = staleAfter(3.38f, 27.3f, 120);
    CHECK(v > 28.9f, "fresh within expiry: bulk pin, got %.3f", v);
    for (int sec: {200, 400, 700}) {
        v = staleAfter(3.38f, 27.3f, sec);
        CHECK(std::fabs(v - rampAt(sec)) < 0.04f, "gap %d s: ramp %.3f, got %.3f", sec, rampAt(sec), v);
    }
    v = staleAfter(3.38f, 27.3f, 800);
    CHECK(std::fabs(v - 26.8f) < 0.02f, "long gap: float fallback, got %.3f", v);
    v = staleAfter(3.40f, 27.3f, 200);
    CHECK(std::fabs(v - 26.8f) < 0.02f, "cell at cv_min + 0.05: float fallback, got %.3f", v);
    v = staleAfter(3.45f, 27.3f, 200);
    CHECK(std::fabs(v - 26.8f) < 0.02f, "cell above the plateau: float fallback, got %.3f", v);
    v = staleAfter(3.38f, 26.5f, 200);
    CHECK(std::fabs(v - 26.8f) < 0.02f, "bus below float: never under the fallback, got %.3f", v);
    v = staleAfter(3.36f, 27.3f, 200, true);
    CHECK(std::fabs(v - 26.8f) < 0.02f, "terminated: float fallback, got %.3f", v);
    float hi = 0;
    staleAfter(3.38f, 27.3f, 760, false, 36, NAN, &hi);
    CHECK(hi <= 27.4f + 0.01f, "pin releases must not ratchet the cap, max %.3f", hi);
    v = staleAfter(3.38f, 27.3f, 200, false, 0, 27.0f);
    CHECK(v < 27.4f - 0.05f, "bus dropping as the gap begins: lower cap, got %.3f", v);
}

// 11-14: a cloud cut the charge current from ~45 A to ~1 A; the highest cell was still relaxing
// (3.362 V) and the line had dropped to cv_min at once, so both chargers latched "full".
static void test_cloud_dip_does_not_latch() {
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    frames(c, 3.41f, 45.f, 150, true);
    CHECK(!(bool) c.termCond, "bulk at 45 A below cv_eoc keeps charging");
    frames(c, 3.362f, 1.f, 25, true); // 100 s into the dip
    CHECK(!(bool) c.termCond, "relaxing cell in a dip does not latch");
    frames(c, 3.345f, 1.f, 150, true);
    CHECK(!(bool) c.termCond, "relaxed below cv_min: still charging");
}

static void test_low_current_above_line_still_latches() {
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    frames(c, 3.41f, 45.f, 150, true);
    frames(c, 3.362f, 1.f, 90, true); // 6 min: line back at ~3.37
    CHECK(!(bool) c.termCond, "not yet at 6 min");
    frames(c, 3.375f, 1.f, 60, true);
    CHECK((bool) c.termCond, "a cell that stays above the line at tail current latches");
}

// ---- CV hold ----

static BatChargerParams holdParams(uint32_t maxS = 5400) {
    BatChargerParams p = params();
    p.cv_ceiling = 3.55f;
    p.cv_hold_max_s = maxS;
    return p;
}

// 8s pack (lfp_pack.h) + cable: bus = pack.emf() + ibat * 8 r0 + iout * R_BUS. Each converter is a CV source at its pin
// (R_SRC output resistance) limited to its PV current and Iout_max(). Its Vout sensor reads off[i] from the bus, so it
// regulates the true bus to Vout_max() - off[i]. 1 s steps (loopLF), ibat frames every 4 s, cell frames every 12 s.
struct Plant {
    static constexpr float R_BUS = 0.02f, R_SRC = 0.005f;
    LfpPack pack;
    BmsFeed bms;
    float iload = 0.f, ipv[3] = {35.f, 35.f, 35.f};
    float off[3] = {0.f, 0.f, 0.f};
    bool flatOff = false; // unit 1 reads -0.1 V while unit 0 converts, else -0.9 V (fry/flat 11-23)
    float ibat = 0, vbus = 0, iout[3] = {0, 0, 0};
    bool sweep = false; // mppt.isSweeping() of every unit
    int t = 0;

    void solve(BatteryCharger **c, int n) {
        const float e = pack.emf(), rPack = LfpPack::N * pack.r0;
        float lo = e - 5, hi = e + 5;
        auto src = [&](int i, float v) {
            return std::clamp((c[i]->Vout_max() - off[i] - v) / R_SRC, 0.f, std::min(ipv[i], c[i]->Iout_max()));
        };
        for (int k = 0; k < 60; ++k) {
            float v = 0.5f * (lo + hi), sum = 0;
            for (int i = 0; i < n; ++i) sum += src(i, v);
            float vb = v - sum * R_BUS;
            float need = (vb - e) / rPack + iload;
            (sum > need ? lo : hi) = v;
        }
        vbus = 0.5f * (lo + hi);
        float sum = 0;
        for (int i = 0; i < n; ++i) sum += (iout[i] = src(i, vbus));
        ibat = sum - iload;
    }

    [[nodiscard]] float vcell() const { return pack.vcellHigh(ibat); }

    void run(BatteryCharger **c, int n, int sec, bool psu = false) {
        for (int k = 0; k < sec; ++k) {
            ++t;
            setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
            if (flatOff) off[1] = iout[0] > 1.f ? -0.1f : -0.9f;
            solve(c, n);
            pack.step(ibat, 1.f);
            bms.poll(t, ibat, vcell());
            for (int i = 0; i < n; ++i) {
                bms.deliver(*c[i]);
                // main.cpp lfControl(): any running converter has authority while the charger holds
                c[i]->update(vbus + off[i], iout[i], iout[i] > 0.3f || (c[i]->chargeHold() && ipv[i] > 0), psu, sweep);
            }
        }
    }
    void run(BatteryCharger &c, int sec, bool psu = false) { BatteryCharger *a[1] = {&c}; run(a, 1, sec, psu); }

    int untilHold(BatteryCharger &c, int maxS = 3600) {
        for (int k = 0; k < maxS; ++k) {
            run(c, 1);
            if (c.termCond.cvHold() || (bool) c.termCond) return k;
        }
        return -1;
    }
};

static void test_hold_off_latches_on_second_frame() {
    for (uint32_t maxS: {0u, 5400u}) {
        BatteryCharger c; c.params = holdParams(maxS); setWallClockUs(1'000'000ULL);
        c.termCond.reset();
        frames(c, 3.45f, 30.f, 10, true);
        CHECK(!(bool) c.termCond && !c.termCond.cvHold(), "below the line: charging (max %u)", maxS);
        frames(c, 3.52f, 30.f, 1, true);
        CHECK(!(bool) c.termCond && !c.termCond.cvHold(), "1 frame over the line: nothing yet (max %u)", maxS);
        frames(c, 3.52f, 30.f, 1, true);
        if (!maxS) CHECK((bool) c.termCond && !c.termCond.cvHold(), "off: latched on the 2nd frame");
        else CHECK(!(bool) c.termCond && c.termCond.cvHold(), "on: hold entered on the 2nd frame");
    }
}

static void test_hold_converges_and_tail_latches() {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Plant pl;
    int k = pl.untilHold(c);
    CHECK(k >= 0 && c.termCond.cvHold(), "hold entered (after %d s, ibat %.1f A)", k, pl.ibat);
    CHECK(c.Vout_max() == 29.f && std::fabs(c.Iout_max() - pl.iout[0]) < 2.f,
          "entry: pin at Vbat_max, current limit at the output current (%.1f / %.1f A)", c.Iout_max(), pl.iout[0]);
    pl.run(c, 600);
    float vmax = 0, vmin = 9, iAtLatch = NAN;
    int tailT = 0, latchedAt = -1;
    for (int s = 0; s < 7200 && latchedAt < 0; s += 12) {
        pl.run(c, 12);
        if (c.termCond.cvHold()) { vmax = std::max(vmax, pl.vcell()); vmin = std::min(vmin, pl.vcell()); }
        tailT = pl.ibat < 14.f ? tailT + 12 : 0;
        if ((bool) c.termCond) { latchedAt = s; iAtLatch = pl.ibat; }
    }
    printf("  hold: cell %.3f..%.3f, tail latch %d s after settling at %.1f A\n", vmin, vmax, latchedAt, iAtLatch);
    CHECK(vmax <= 3.5f + 0.02f && vmin >= 3.5f - 0.02f, "cell held at cv_eoc +- band: %.3f..%.3f", vmin, vmax);
    CHECK(latchedAt >= 0, "tail latched");
    CHECK(iAtLatch < 14.f && tailT >= 170, "latched on the tail: ibat %.1f A, below tail for %d s", iAtLatch, tailT);
    CHECK(c.batSt.coulombCounter.updateDepth() < 1.f, "tail latch marks full");
    pl.run(c, 60);
    CHECK(c.Vout_max() <= 26.8f + 0.02f, "float (or below) after the latch: %.3f", c.Vout_max());
}

static void test_hold_load_step_no_latch() {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Plant pl;
    pl.untilHold(c);
    pl.run(c, 300);
    pl.iload = 30.f; // PV-limited: ibat ~5 A, the cell drops below the band
    float limHi = 0;
    for (int s = 0; s < 1800; s += 12) { pl.run(c, 12); limHi = std::max(limHi, c.Iout_max() - pl.iout[0]); }
    CHECK(pl.ibat < 14.f && pl.vcell() < 3.48f, "load: ibat %.1f A, cell %.3f", pl.ibat, pl.vcell());
    CHECK(!(bool) c.termCond && c.termCond.cvHold(), "low current below the band does not latch");
    CHECK(limHi <= 2.f + 0.01f, "limit not wound up: at most %.2f A above the output current", limHi);
    pl.iload = 0.f;
    float vmax = 0;
    int out = 0;
    for (int s = 0; s < 600; ++s) {
        pl.run(c, 1);
        vmax = std::max(vmax, pl.vcell());
        if (s >= 60 && std::fabs(pl.vcell() - 3.5f) > 0.015f) ++out;
    }
    printf("  load off: cell peak %.3f, %d s out of +-15 mV after 60 s\n", vmax, out);
    CHECK(vmax < 3.55f && !(bool) c.termCond && out == 0, "load gone: no ceiling trip (max %.3f), back in band", vmax);

    // load step during the hold with PV to spare: the current limit follows, the cell stays near cv_eoc
    pl.iload = 5.f;
    float vlo = 9;
    vmax = 0;
    for (int s = 0; s < 600; s += 12) {
        pl.run(c, 12);
        if (s >= 60) vlo = std::min(vlo, pl.vcell()), vmax = std::max(vmax, pl.vcell());
    }
    printf("  5 A load: cell %.3f..%.3f, iout %.1f A\n", vlo, vmax, pl.iout[0]);
    CHECK(vlo >= 3.5f - 0.015f && vmax <= 3.5f + 0.015f, "load on: cell back at cv_eoc: %.3f..%.3f", vlo, vmax);
}

static void test_hold_timeout() {
    BatteryCharger c; c.params = holdParams(600); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    frames(c, 3.45f, 30.f, 10, true); // ibat smoothing warm-up
    frames(c, 3.52f, 30.f, 2, true);
    CHECK(c.termCond.cvHold(), "in hold");
    int n = 0;
    while (!(bool) c.termCond && n < 400) { frames(c, 3.50f, 30.f, 1, true); ++n; } // 4 s frames
    CHECK((bool) c.termCond && n * 4 > 600 && n * 4 <= 612, "timeout latched after %d s", n * 4);
}

static void test_hold_stale_latches() {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Plant pl;
    pl.untilHold(c);
    pl.run(c, 120);
    pl.bms.cells = false;
    pl.run(c, 170);
    CHECK(c.termCond.cvHold() && !(bool) c.termCond, "still holding within expiry");
    pl.run(c, 30);
    CHECK(c.termCond.stalePaused() && !(bool) c.termCond && !c.termCond.cvHold(), "stale cell data pauses the hold");
    CHECK(c.state() == 1, "paused: chg reports the hold (%u)", c.state());
    pl.run(c, 30);
    CHECK(c.Vout_max() < 28.f, "stale fallback towards float: %.3f", c.Vout_max());
    pl.run(c, 530); // 760 s stale
    CHECK(c.termCond.stalePaused() && !(bool) c.termCond, "within the pause: not latched");
    pl.run(c, 40);
    CHECK((bool) c.termCond && !c.termCond.stalePaused() && !c.termCond.cvHold(), "stale 600 s into the pause latches");
    CHECK(c.lastFullUs() == 0, "stale latch: not marked full");
}

// BMS frames (cells and ibat) stop gapS s from atS s into a plain CV hold (no balance run; field 12-01: 4 min
// LAN/MQTT outage early in a hold latched it). The hold pauses at the float fallback and resumes on fresh data with
// its clock kept, then ends on the tail; a gap longer than the expiry + STALE_PAUSE_S latches without marking full.
static void test_hold_stale_pause(int atS, int gapS) {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Plant pl;
    CHECK(pl.untilHold(c) >= 0, "pause %d/%d: hold", atS, gapS);
    pl.run(c, atS);
    CHECK(c.termCond.cvHold() && !(bool) c.termCond, "pause %d/%d: in the hold", atS, gapS);
    pl.bms.cells = pl.bms.ibatOn = false;
    int latchedAt = -1, pausedS = 0, pausedAt = -1;
    uint32_t held0 = 0, held1 = 0;
    float pinHi = 0.f, ibatHi = -99.f;
    for (int s = 0; s < gapS; ++s) {
        pl.run(c, 1);
        if (c.termCond.stalePaused()) {
            if (pausedAt < 0) pausedAt = s, held0 = c.termCond.cvHoldS();
            held1 = c.termCond.cvHoldS();
            ++pausedS;
            if (s >= pausedAt + 10) pinHi = std::max(pinHi, c.Vout_max()), ibatHi = std::max(ibatHi, pl.ibat);
        }
        if (latchedAt < 0 && (bool) c.termCond) latchedAt = s;
    }
    printf("  plain hold, gap %d s at %d s: paused at %d s for %d s, latched at %d s, pin <= %.3f, ibat <= %.1f A\n", gapS,
           atS, pausedAt, pausedS, latchedAt, pinHi, ibatHi);
    CHECK(pausedAt >= 175 && pausedAt <= 200, "gap %d: paused at the expiry (%d s)", gapS, pausedAt);
    CHECK(pinHi <= 26.8f + 0.02f, "gap %d: paused at the float fallback (pin %.3f)", gapS, pinHi);
    CHECK(ibatHi < 2.f, "gap %d: no charge while paused (ibat %.1f A)", gapS, ibatHi);
    CHECK(held0 >= (uint32_t) (atS + pausedAt) && held1 == held0, "gap %d: hold time frozen in the pause (%u -> %u s)",
          gapS, held0, held1);
    if (gapS > 800) {
        CHECK(latchedAt >= 775 && latchedAt <= 800, "long gap: latched after expiry + pause (%d s)", latchedAt);
        CHECK(c.lastFullUs() == 0, "long gap: not marked full");
        pl.bms.cells = pl.bms.ibatOn = true;
        pl.run(c, 120);
        CHECK((bool) c.termCond && !c.termCond.cvHold() && c.Vout_max() <= 26.8f + 0.02f,
              "long gap: still terminated at float with fresh data (%.3f)", c.Vout_max());
        return;
    }
    CHECK(latchedAt < 0 && c.termCond.stalePaused(), "short gap: paused, not latched (latched at %d s)", latchedAt);
    pl.bms.cells = pl.bms.ibatOn = true;
    int back = -1;
    for (int s = 0; s < 60 && back < 0; ++s)
        if (pl.run(c, 1), c.termCond.cvHold()) back = s;
    const uint32_t heldS = c.termCond.cvHoldS();
    CHECK(back >= 0 && back <= 13 && !(bool) c.termCond && !c.termCond.stalePaused(), "short gap: resumed after %d s",
          back);
    CHECK(heldS >= held0 && heldS <= held0 + back + 2, "short gap: hold time kept without the pause (%u s, %u s before)",
          heldS, held0);
    float vmax = 0.f, iAtLatch = NAN;
    int held = 0;
    for (; held < 7200 && !(bool) c.termCond; ++held) pl.run(c, 1), vmax = std::max(vmax, pl.vcell());
    iAtLatch = pl.ibat;
    printf("  plain hold, gap %d s: resumed after %d s, latched %d s later at %.1f A, cell max %.3f\n", gapS, back, held,
           iAtLatch, vmax);
    CHECK((bool) c.termCond && iAtLatch < 14.f && c.lastFullUs() != 0, "short gap: tail latch marks full (%.1f A)",
          iAtLatch);
    CHECK(c.batSt.coulombCounter.updateDepth() < 1.f, "short gap: Ah reference reset at the tail");
    CHECK(vmax <= 3.5f + 0.02f, "short gap: cell held at cv_eoc after the resume (max %.3f)", vmax);
}

static void test_hold_ceiling_latches() {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    frames(c, 3.45f, 30.f, 10, true); // ibat smoothing warm-up
    frames(c, 3.52f, 30.f, 2, true);
    CHECK(c.termCond.cvHold(), "in hold");
    frames(c, 3.56f, 30.f, 1, true);
    CHECK(!(bool) c.termCond, "1 frame at the ceiling: not yet");
    frames(c, 3.56f, 30.f, 1, true);
    CHECK((bool) c.termCond && !c.termCond.cvHold(), "ceiling latches in the hold");
}

static void test_hold_cloudy_exit() {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Plant pl;
    pl.untilHold(c);
    pl.run(c, 300);
    pl.ipv[0] = 0.f;
    pl.iload = 5.f;
    pl.pack.setMean(3.33f); // sun gone, relaxed pack discharging
    pl.run(c, 12 * 6);
    CHECK(!(bool) c.termCond && !c.termCond.cvHold(), "left the hold without latching");
    pl.run(c, 10);
    CHECK(c.Vout_max() > 28.9f, "back to bulk: %.3f", c.Vout_max());
}

static void test_hold_two_units_converge(bool lag) {
    BatteryCharger a, b; a.params = holdParams(); b.params = holdParams(); setWallClockUs(1'000'000ULL);
    a.termCond.reset(); b.termCond.reset();
    Plant pl;
    pl.bms.lagI = lag;
    pl.ipv[0] = 25.f; pl.ipv[1] = 25.f;
    BatteryCharger *u[2] = {&a, &b};
    for (int k = 0; k < 3600 && !(a.termCond.cvHold() && b.termCond.cvHold()); ++k) pl.run(u, 2, 1);
    CHECK(a.termCond.cvHold() && b.termCond.cvHold(), "both in hold");
    pl.run(u, 2, 600);
    float vmax = 0, vmin = 9;
    for (int s = 0; s < 1800 && !(bool) a.termCond; s += 12) {
        pl.run(u, 2, 12);
        vmax = std::max(vmax, pl.vcell()); vmin = std::min(vmin, pl.vcell());
    }
    printf("  two units%s: cell %.3f..%.3f, ilim %.1f/%.1f A\n", lag ? " (ibat 1 frame late)" : "", vmin, vmax,
           a.Iout_max(), b.Iout_max());
    CHECK(vmax <= 3.5f + 0.015f && vmin >= 3.5f - 0.015f, "two units hold cv_eoc +- band: %.3f..%.3f", vmin, vmax);
    for (int s = 0; s < 7200 && !((bool) a.termCond && (bool) b.termCond); s += 12) pl.run(u, 2, 12);
    CHECK((bool) a.termCond && (bool) b.termCond, "both latch on the tail (ibat %.1f A)", pl.ibat);
}

static void test_hold_psu_freezes_pin() {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Plant pl;
    pl.untilHold(c);
    pl.run(c, 1);
    float lim = c.Iout_max();
    pl.run(c, 240, true);
    CHECK(c.Iout_max() == lim && c.Vout_max() == 29.f, "psu mode: hold limit frozen %.2f -> %.2f A", lim, c.Iout_max());
}

// a sweep in the hold (converter off, then ramping from 0) must not pull the limit down to iout + 2 A; without the
// sweep flag the same dip does (the PV-limited anti-wind-up)
static void test_hold_sweep_keeps_limit(bool flag) {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Plant pl;
    pl.untilHold(c);
    pl.run(c, 600);
    const float lim = c.Iout_max(), i0 = pl.iout[0];
    pl.sweep = flag;
    pl.ipv[0] = 0.f;
    pl.run(c, 6); // calibration + the low part of the ramp
    const float limSw = c.Iout_max();
    pl.ipv[0] = 35.f;
    pl.run(c, 4);
    pl.sweep = false;
    pl.run(c, 4);
    if (flag) {
        CHECK(limSw == lim, "sweep: limit kept %.2f -> %.2f A", lim, limSw);
        CHECK(pl.iout[0] > 0.9f * i0 && c.Iout_max() <= lim + 2.f, "sweep: back at %.2f A (before %.2f A), limit %.2f A",
              pl.iout[0], i0, c.Iout_max());
    } else CHECK(limSw <= 2.f + 0.01f, "no sweep flag: limit collapses to %.2f A (iout + 2 A)", limSw);
}

// clouds in the hold: no wind-up of the current limit, no overshoot when the sun returns
static void test_hold_pv_limited_recovers() {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Plant pl;
    pl.untilHold(c);
    pl.run(c, 600);
    pl.ipv[0] = 4.f;
    float limHi = 0;
    for (int s = 0; s < 1800; s += 4) { pl.run(c, 4); limHi = std::max(limHi, c.Iout_max() - pl.iout[0]); }
    CHECK(c.termCond.cvHold() && pl.vcell() < 3.49f, "cloud: in hold, cell %.3f below target", pl.vcell());
    CHECK(limHi <= 2.f + 0.01f && c.Iout_max() < 7.f, "cloud: limit %.2f A, at most %.2f A above iout", c.Iout_max(), limHi);
    pl.ipv[0] = 35.f;
    float vmax = 0;
    int s = 0, back = -1;
    for (; s < 1200; s += 12) {
        pl.run(c, 12);
        vmax = std::max(vmax, pl.vcell());
        if (back < 0 && pl.vcell() >= 3.5f - 0.005f) back = s;
    }
    printf("  sun back: cell max %.3f, at cv_eoc after %d s\n", vmax, back);
    CHECK(vmax <= 3.5f + 0.015f, "sun back: no overshoot, max %.3f", vmax);
    CHECK(back >= 0 && back < 600, "sun back: cell at cv_eoc after %d s", back);
}

template<class F> static std::string captured(F f);

// review 12-02: hold 30 s, BMS stale until 300 s into the pause, cv_hold_max_s maxS. The pause must not count as hold
// time: a timeout latch marks the pack full, so it needs maxS of time in the hold (a version counting the pause timed
// out 107 s after the resume at maxS 600)
static void test_hold_pause_not_held(uint32_t maxS) {
    BatteryCharger c; c.params = holdParams(maxS); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Plant pl;
    pl.untilHold(c);
    int held = 0;
    for (int s = 0; s < 30; ++s) pl.run(c, 1), held += c.termCond.cvHold();
    pl.bms.cells = pl.bms.ibatOn = false;
    for (int s = 0; s < 900 && !c.termCond.stalePaused(); ++s) pl.run(c, 1), held += c.termCond.cvHold();
    pl.run(c, 300);
    CHECK(c.termCond.stalePaused(), "pause %u: paused", maxS);
    pl.bms.cells = pl.bms.ibatOn = true;
    bool timeout = false;
    const std::string out = captured([&] {
        for (int s = 0; s < 1800 && !(bool) c.termCond; ++s) pl.run(c, 1), held += c.termCond.cvHold();
    });
    timeout = strstr(out.c_str(), "cv hold timeout") != nullptr;
    printf("  cv_hold_max_s %u, 300 s pause: latched %d (%s), marked full %d after %d s in the hold\n", maxS,
           (int) (bool) c.termCond, timeout ? "timeout" : "tail", (int) (c.lastFullUs() != 0), held);
    CHECK((bool) c.termCond, "pause %u: latched", maxS);
    CHECK(!timeout || held >= (int) maxS - 2, "pause %u: timeout marks full after %d s in the hold", maxS, held);
}

// cell frames stop in the hold: stale pause, the limit goes, the existing stale fallback holds the bus
static void test_hold_stale_releases_limit() {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Plant pl;
    pl.untilHold(c);
    pl.run(c, 300);
    CHECK(c.Iout_max() < 30.f, "hold limits the current: %.1f A", c.Iout_max());
    float lim = c.Iout_max();
    pl.bms.cells = false;
    pl.run(c, 170);
    CHECK(c.termCond.cvHold() && c.Iout_max() <= lim + 2.f, "within expiry: still limited %.1f A", c.Iout_max());
    pl.run(c, 30);
    CHECK(c.termCond.stalePaused() && c.Iout_max() >= 40.f - 1e-3f, "stale: paused, limit released (%.1f A)",
          c.Iout_max());
    float bus = pl.vbus;
    pl.run(c, 2);
    CHECK(c.Vout_max() <= bus + 0.05f, "stale: pin at the bus, no output step (%.3f, bus %.3f)", c.Vout_max(), bus);
    pl.run(c, 30);
    CHECK(std::fabs(c.Vout_max() - 26.8f) < 0.02f, "stale: float fallback %.3f", c.Vout_max());
}

// ---- ibat_pack_max ----

// two units on one BMS in bulk (40 A of PV, 2 A load), cap 20 A, iout_max 20 A each: the pack current converges on the
// cap, every unit backs off; PV below the cap releases it; stale ibat falls back to iout_max, no step to the floor
static void test_pack_cap_two_units(bool lag) {
    BatteryCharger a, b; a.params = params(); b.params = params(); setWallClockUs(1'000'000ULL);
    a.params.Iout_lim = b.params.Iout_lim = 20.f;
    a.params.Ibat_pack_max = b.params.Ibat_pack_max = 20.f;
    a.termCond.reset(); b.termCond.reset();
    Plant pl;
    pl.pack.set(3.25f, 0.f);
    pl.bms.lagI = lag;
    pl.ipv[0] = pl.ipv[1] = 20.f;
    pl.iload = 2.f;
    BatteryCharger *u[2] = {&a, &b};
    float imax = 0;
    for (int s = 0; s < 120; ++s) { pl.run(u, 2, 1); if (s >= 40) imax = std::max(imax, pl.ibat); }
    float imin = 99;
    imax = 0;
    for (int s = 0; s < 600; ++s) { pl.run(u, 2, 1); imax = std::max(imax, pl.ibat); imin = std::min(imin, pl.ibat); }
    printf("  pack cap two units%s: ibat %.2f..%.2f A (cap 20), ilim %.1f/%.1f A\n", lag ? " (ibat 1 frame late)" : "",
           imin, imax, a.Iout_max(), b.Iout_max());
    CHECK(!(bool) a.termCond && !a.termCond.cvHold(), "bulk");
    CHECK(imax <= 20.6f && imin >= 18.5f, "cap: ibat %.2f..%.2f A around 20 A", imin, imax);
    CHECK(std::isfinite(a.packCapIlim()) && std::isfinite(b.packCapIlim()) && a.Iout_max() + b.Iout_max() < 24.f,
          "both units back off: %.1f + %.1f A", a.Iout_max(), b.Iout_max());
    // stale ibat: the limit holds until the 180 s expiry (no step to the floor), then iout_max applies again
    const float l0 = a.Iout_max();
    float lmin = 99;
    pl.bms.ibatOn = false;
    for (int s = 0; s < 170; ++s) { pl.run(u, 2, 1); lmin = std::min(lmin, a.Iout_max()); }
    CHECK(lmin >= l0 - 0.01f, "stale within expiry: limit held %.2f (was %.2f)", lmin, l0);
    pl.run(u, 2, 20);
    CHECK(!a.ibatFresh() && std::isnan(a.packCapIlim()) && a.Iout_max() == 20.f, "stale: iout_max again, %.2f A",
          a.Iout_max());
    // fresh again above the cap: engages from the own iout, no step
    pl.bms.ibatOn = true;
    float lo = 99;
    for (int s = 0; s < 8; ++s) { pl.run(u, 2, 1); lo = std::min(lo, a.Iout_max()); }
    CHECK(lo > 5.f && std::isfinite(a.packCapIlim()), "fresh again: re-engaged from iout, min ilim %.2f A", lo);
    pl.run(u, 2, 300);
    CHECK(std::fabs(pl.ibat - 20.f) < 1.f, "fresh again: ibat %.2f A at the cap", pl.ibat);
    // PV below the cap: no wind-up, released; back above: caught again
    pl.ipv[0] = pl.ipv[1] = 6.f;
    pl.run(u, 2, 120);
    CHECK(std::isnan(a.packCapIlim()) && std::isnan(b.packCapIlim()) && a.Iout_max() == 20.f,
          "PV-limited: released, ilim %.2f A", a.Iout_max());
    pl.ipv[0] = pl.ipv[1] = 20.f;
    float peak = 0;
    int over = 0;
    for (int s = 0; s < 60; ++s) { pl.run(u, 2, 1); peak = std::max(peak, pl.ibat); over += pl.ibat > 21.f; }
    CHECK(over <= (lag ? 20 : 5), "sun back: %d s above the cap + 1 A", over); // lag: 6 s to engage, 22 A on recovery
    imax = 0;
    for (int s = 0; s < 300; ++s) { pl.run(u, 2, 1); imax = std::max(imax, pl.ibat); }
    printf("  sun back: ibat peak %.1f A, %d s above 21 A, then at most %.2f A\n", peak, over, imax);
    CHECK(imax <= 20.6f, "sun back: ibat at most %.2f A", imax);
}

// engaged cap, load off: 1-3 units at 40 A output (20 A load, pack at the 20 A cap), then the load drops to 0. The pack
// current returns to the cap within a few frames, not by 0.25 x error steps, and stays stable (BMS 1 frame late too)
static void test_pack_cap_load_drop(int n, bool lag, float noise = 0.f) {
    BatteryCharger u[3];
    BatteryCharger *pu[3] = {&u[0], &u[1], &u[2]};
    setWallClockUs(1'000'000ULL);
    for (int i = 0; i < n; ++i) {
        u[i].params = params();
        u[i].params.Iout_lim = 40.f;
        u[i].params.Ibat_pack_max = 20.f;
        u[i].termCond.reset();
    }
    Plant pl;
    pl.pack.set(3.25f, 0.f);
    pl.bms.lagI = lag;
    pl.bms.noiseI = noise;
    for (float &i: pl.ipv) i = 44.f / (float) n;
    pl.run(pu, n, 300);
    pl.iload = 20.f;
    pl.run(pu, n, 900);
    bool engaged = true;
    for (int i = 0; i < n; ++i) engaged &= std::isfinite(u[i].packCapIlim());
    const float before = pl.ibat;
    pl.iload = 0.f;
    int over = 0, last = 0;
    float peak = 0, dip = 99;
    for (int s = 0; s < 900; ++s) {
        pl.run(pu, n, 1);
        peak = std::max(peak, pl.ibat);
        dip = std::min(dip, pl.ibat);
        if (pl.ibat > 21.f + noise) ++over, last = s + 1;
    }
    float hi = 0, lo = 99;
    for (int s = 0; s < 600; ++s) { pl.run(pu, n, 1); hi = std::max(hi, pl.ibat); lo = std::min(lo, pl.ibat); }
    printf("  pack cap load drop, %d unit%s%s%s: ibat %.1f A before, peak %.1f A, %d s above 21 A (last at %d s), "
           "dip %.1f A, then %.2f..%.2f A\n", n, n > 1 ? "s" : "", lag ? " (ibat 1 frame late)" : "",
           noise > 0 ? " (ibat noise)" : "", before, peak, over, last, dip, lo, hi);
    CHECK(engaged && std::fabs(before - 20.f) < 1.f, "load drop %d%s: engaged at the cap before, %.2f A", n,
          lag ? " lag" : "", before);
    CHECK(last <= (lag ? 16 : 12), "load drop %d%s: back within cap + 1 A after %d s", n, lag ? " lag" : "", last);
    CHECK(hi <= 20.6f + noise && lo >= 17.f - noise && dip >= 15.f, "load drop %d%s: dip %.2f, stable %.2f..%.2f A", n,
          lag ? " lag" : "", dip, lo, hi);
}

// below the cap it does nothing; unset is off
static void test_pack_cap_below_and_unset() {
    BatteryCharger a; a.params = params(); setWallClockUs(1'000'000ULL);
    a.params.Iout_lim = 20.f;
    a.params.Ibat_pack_max = 25.f;
    a.termCond.reset();
    Plant pl;
    pl.pack.set(3.25f, 0.f);
    pl.ipv[0] = 20.f;
    pl.run(a, 300);
    CHECK(std::isnan(a.packCapIlim()) && a.Iout_max() == 20.f && pl.ibat > 19.5f, "below the cap: no effect, %.2f A",
          a.Iout_max());
    BatteryCharger b; b.params = params();
    b.params.Iout_lim = 20.f;
    b.termCond.reset();
    Plant q;
    q.pack.set(3.25f, 0.f);
    q.ipv[0] = 20.f;
    q.iload = -10.f; // a sibling feeds 10 A more
    q.run(b, 300);
    CHECK(std::isnan(b.packCapIlim()) && b.Iout_max() == 20.f, "unset: off at ibat %.1f A", q.ibat);
}

// CV hold with a cap: the stricter target wins (cap below the hold's current, and the hold below the cap)
static void test_pack_cap_cv_hold(float cap) {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Plant pl;
    topOfCharge(pl.pack, -20.f);
    pl.ipv[0] = 35.f;
    CHECK(pl.untilHold(c) >= 0 && c.termCond.cvHold(), "cap %.0f: in hold", cap);
    pl.run(c, 60);
    c.params.Ibat_pack_max = cap; // as set at boot: a low cap would hold the bulk below the hold
    float imax = 0, vmax = 0;
    for (int s = 0; s < 900 && !(bool) c.termCond; ++s) {
        pl.run(c, 1);
        if (s >= 120) imax = std::max(imax, pl.ibat), vmax = std::max(vmax, pl.vcell());
    }
    printf("  pack cap %.0f A in the CV hold: ibat max %.2f A, cell max %.3f\n", cap, imax, vmax);
    CHECK(imax <= cap + 0.6f, "cap %.0f in hold: ibat max %.2f A", cap, imax);
    CHECK(vmax <= 3.5f + 0.015f, "cap %.0f in hold: cell max %.3f", cap, vmax);
}

// ---- top balancing ----

static BatChargerParams balParams(uint32_t holdS = 1800, uint32_t maxS = 0) {
    BatChargerParams p = holdParams(maxS);
    p.balance_interval_s = 30 * 86400;
    p.balance_hold_s = holdS;
    return p;
}

// load off in the hold with PV to spare (two units, balance run): the pack current steps by the load between two
// cell frames. The ohmic step until the next ibat frame cannot be avoided; from that frame on, the prediction cuts it
// (origin/main: the hold loop sheds G of it per frame, cell 3.543 V after the first frame, ibat 21.6 A)
static void test_hold_load_drop_capped() {
    BatteryCharger a, b; a.params = balParams(7200); b.params = balParams(7200); setWallClockUs(1'000'000ULL);
    a.termCond.reset(); b.termCond.reset();
    a.balanceNow(); b.balanceNow();
    Plant pl;
    topOfCharge(pl.pack);
    pl.ipv[0] = pl.ipv[1] = 30.f;
    BatteryCharger *u[2] = {&a, &b};
    for (int k = 0; k < 3600 && !(a.termCond.cvHold() && b.termCond.cvHold()); ++k) pl.run(u, 2, 1);
    pl.run(u, 2, 300);
    pl.iload = 30.f;
    pl.run(u, 2, 600); // the limits follow the load
    const float i0 = pl.ibat, v0 = pl.vcell();
    const uint32_t f0 = a.batSt.ibat_t;
    pl.iload = 0.f;
    float vmax = 0, vAfter = 0, iAfter = 0;
    bool seen = false;
    for (int s = 0; s < 30; ++s) {
        pl.run(u, 2, 1);
        vmax = std::max(vmax, pl.vcell());
        if (seen) vAfter = std::max(vAfter, pl.vcell()), iAfter = std::max(iAfter, pl.ibat);
        seen |= a.batSt.ibat_t != f0; // the units act on it in this step, the plant follows in the next
    }
    printf("  load drop 30 A: ibat %.1f A, cell %.3f -> max %.3f; from the next ibat frame cell <= %.3f, ibat <= %.1f A\n",
           i0, v0, vmax, vAfter, iAfter);
    CHECK(v0 > 3.49f && a.termCond.cvHold() && b.termCond.cvHold() && vAfter < 3.53f && iAfter < 15.f,
          "load drop: cell %.3f, from the next ibat frame %.3f V (< 3.53), %.1f A (< 15)", v0, vAfter, iAfter);
}

// Manual BMS frames, 1 s ticks: an ibat frame (i >= 0) and/or a cell frame (v > 0), the unit at its limit or at iout
struct Frames {
    BatteryCharger &c;
    float bus, iout = INFINITY; // INFINITY: the unit at its own limit
    bool sweep = false, psu = false;
    void tick(float i, float v, bool iFirst = false) { // iFirst: the ibat frame 1 ms before the cell frame
        setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
        if (i >= 0) c.batSt.updateBatCurrent(i);
        if (iFirst) setWallClockUs(loopWallClockUs_ + 1000ULL);
        if (v > 0) c.batSt.setVcellHigh(v);
        c.update(bus, std::isinf(iout) ? c.Iout_max() : iout, true, psu, sweep);
    }
};

// in the hold at 5 A / 3.500 V, ibat steps by di. The cell frame between the ibat frames before and after the step
// shows vStep (same 1: the cell frame and the step arrive in one tick, 2: the ibat frame 1 ms before the cell frame).
// Limit change after the first ibat frame after the step, after the third (same ibat), and after the next cell frame
// at vNext (psu: a PSU-mode tick and a normal one before that cell frame; fixIout: iout stays at the limit before)
struct StepRes { float first, second, next; };
static StepRes stepAtCellFrame(float di, float vStep, int same = 0, float vNext = 0.f, bool psu = false,
                               bool fixIout = false) {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Plant pl;
    pl.ipv[0] = 25.f;
    CHECK(pl.untilHold(c) >= 0, "hold");
    pl.run(c, 300);
    Frames f{c, pl.vbus};
    for (int k = 0; k < 24; ++k) f.tick(k % 4 ? -1.f : 5.f, k % 12 ? 0.f : 3.500f); // steady at 5 A, 3.500 V
    const float lim0 = c.Iout_max();
    if (fixIout) f.iout = lim0;
    StepRes r{};
    if (same) {
        f.tick(5.f, 0.f), f.tick(-1.f, 0.f), f.tick(-1.f, 0.f), f.tick(5.f + di, 3.500f + vStep, same == 2);
    } else
        f.tick(5.f, 0.f), f.tick(-1.f, 3.500f + vStep), f.tick(-1.f, 0.f), f.tick(5.f + di, 0.f);
    r.first = c.Iout_max() - lim0;
    for (int k = 0; k < 8; ++k) f.tick(k % 4 == 3 ? 5.f + di : -1.f, 0.f);
    r.second = c.Iout_max() - lim0;
    if (psu) f.psu = true, f.tick(-1.f, 0.f), f.psu = false, f.tick(-1.f, 0.f);
    if (vNext > 0) f.tick(-1.f, vNext), f.tick(5.f + di, 0.f);
    r.next = c.Iout_max() - lim0;
    printf("  +%.0f A step, cell frame %s it +%.0f mV: limit %.1f A, %+.1f / %+.1f A after the 1st / 3rd ibat frame, "
           "%+.1f A after a cell frame at %.3f\n", di, same == 2 ? "after" : same ? "with" : "next to", vStep * 1e3f,
           lim0, r.first, r.second, r.next, vNext);
    return r;
}

// a pack-current step between the ibat frames around a cell frame: counted once if the cell shows it, else predicted
// from the first ibat frame after it. The cap relaxes on the next cell frame by its room below cv_eoc + 10 mV
// and is cut once per cell frame, however many ibat frames repeat the step
static void test_hold_step_in_cell_frame() {
    const StepRes in = stepAtCellFrame(10.f, 0.008f), in2 = stepAtCellFrame(15.f, 0.012f);
    const StepRes out = stepAtCellFrame(15.f, 0.f, 0, 3.490f), same = stepAtCellFrame(15.f, 0.f, 1);
    const StepRes high = stepAtCellFrame(0.f, 0.030f), near = stepAtCellFrame(15.f, 0.f, 1, 3.505f, false, true);
    const StepRes hiStep = stepAtCellFrame(15.f, 0.030f, 2); // the cell shows the step, 20 mV over cv_eoc + 10 mV
    const StepRes hiIn = stepAtCellFrame(15.f, 0.030f), lowR = stepAtCellFrame(15.f, 0.017f, 2); // 1.13 mOhm
    const StepRes psu = stepAtCellFrame(15.f, 0.f, 1, 0.f, true);
    CHECK(in.second > -10.f, "step in the cell frame counted twice: limit %+.1f A", in.second);
    CHECK(out.first < in2.first - 3.f, "step after the cell frame missed on the first ibat frame: %+.1f A (%+.1f A)",
          out.first, in2.first);
    CHECK(same.first < in2.first - 3.f, "step with the cell frame missed: %+.1f A (%+.1f A)", same.first, in2.first);
    CHECK(out.next > in2.second - 1.f, "cap not relaxed by the next cell frame: %+.1f A (%+.1f A)", out.next, in2.second);
    CHECK(near.next > near.second + 1.5f && near.next < near.second + 5.f,
          "cell frame 5 mV below cv_eoc + 10 mV: cap %+.1f A -> %+.1f A (+3.3 A)", near.second, near.next);
    CHECK(std::fabs(hiStep.first - hiIn.first) < 1.f && hiStep.first < -3.f,
          "step in a cell frame after it in one tick: %+.1f A (%+.1f A with the frame between)", hiStep.first, hiIn.first);
    CHECK(lowR.first > -6.f && lowR.first < -2.f, "cell rose 1.13 mOhm x step: cut %+.1f A at R_OHM (-4.0 A)", lowR.first);
    CHECK(psu.next > psu.second + 1.f, "cap kept after a PSU-mode tick: %+.1f A -> %+.1f A", psu.second, psu.next);
    CHECK(high.second > -6.f, "cell above cv_eoc + 10 mV without a step: cut %+.1f A (the hold loop's job)", high.second);
    CHECK(hiStep.first < -8.f, "cell frame 20 mV over cv_eoc + 10 mV after a 15 A step: cut %+.1f A", hiStep.first);
}

// bulk, cell 3.465 V (below the approach band), ibat 10 -> 50 A, this unit carries iout of it: 40 A at R_OHM is 60 mV,
// 10 A above cv_eoc + 10 mV, cut by its share, once per cell frame. A discharging or unknown own output never caps
static void test_bulk_ibat_step_share() {
    for (float io : {25.f, 50.f, 60.f, -5.f, NAN, -25.f}) { // -25: 25 A during a sweep
        BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
        c.termCond.reset();
        Frames f{c, 27.8f, 10.f};
        for (int k = 0; k < 400; ++k) f.tick(k % 4 ? -1.f : 10.f, k % 12 ? 0.f : 3.40f + 0.065f * k / 400);
        f.tick(10.f, 3.465f), f.tick(-1.f, 0.f);
        const float lim0 = c.Iout_max();
        f.iout = io < -10.f ? -io : io, f.sweep = io < -10.f;
        f.tick(-1.f, 0.f), f.tick(50.f, 0.f);
        const float want = std::isfinite(io) && io > 0 ? std::fmin(lim0, io) - 10.f * std::fmin(io / 50.f, 1.f) : lim0;
        const float lim1 = c.Iout_max();
        for (int k = 0; k < 8; ++k) f.tick(k % 4 == 3 ? 50.f : -1.f, 0.f); // the same step on two more ibat frames
        printf("  bulk +40 A, iout %.0f A: limit %.1f -> %.1f A (expected %.1f), %.1f A after 3 ibat frames\n", io, lim0,
               lim1, want, c.Iout_max());
        CHECK(!c.termCond.cvHold() && std::fabs(lim1 - want) < 1.f, "bulk step, iout %.0f A: limit %.1f A (%.1f A)", io,
              lim1, want);
        CHECK(std::fabs(c.Iout_max() - lim1) < 0.1f, "bulk step, iout %.0f A: cut again on repeated ibat frames: %.1f A",
              io, c.Iout_max());
        f.iout = 5.f, f.sweep = false, f.tick(-1.f, 0.f), f.iout = INFINITY, f.tick(-1.f, 0.f); // PV-limited: the cap ends
        CHECK(c.Iout_max() > lim0 - 1.f, "bulk step, iout %.0f A: cap kept below a PV-limited output: %.1f A", io,
              c.Iout_max());
    }
}

// before the second cell frame there is no previous pairing to bound the step by: no cut
static void test_bulk_step_first_cell_frame() {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    Frames f{c, 27.8f, 25.f};
    for (int k = 0; k < 40; ++k) f.tick(k % 4 ? -1.f : 10.f, k == 38 ? 3.465f : 0.f);
    const float lim0 = c.Iout_max();
    f.tick(50.f, 0.f);
    printf("  bulk +40 A after the first cell frame: limit %.1f -> %.1f A\n", lim0, c.Iout_max());
    CHECK(c.Iout_max() == lim0, "step before the second cell frame cut: %.1f -> %.1f A", lim0, c.Iout_max());
}

// two units, field-like r0 (x0.7), 60 A load off in bulk at 3.45 V: the cap must not take the approach cut's place
// (a cut that set a loose 31 A approach limit disarmed the band cut: cell 3.557 V, 3.531 V without the prediction)
static void test_bulk_step_keeps_band_cut() {
    BatteryCharger a, b; a.params = holdParams(); b.params = holdParams(); setWallClockUs(1'000'000ULL);
    a.termCond.reset(); b.termCond.reset();
    Plant pl; topOfCharge(pl.pack); pl.pack.r0 *= 0.7f; pl.pack.place(3.30f, 0.f, 17.4f);
    pl.ipv[0] = pl.ipv[1] = 40.f; pl.iload = 60.f;
    BatteryCharger *u[2] = {&a, &b};
    for (int k = 0; k < 30000 && pl.vcell() < 3.45f; ++k) pl.run(u, 2, 1);
    pl.run(u, 2, 3);
    pl.iload = 0;
    float vmax = 0;
    for (int s = 0; s < 60; ++s) pl.run(u, 2, 1), vmax = std::max(vmax, pl.vcell());
    printf("  bulk load off 60 A, r0 x0.7: cell peak %.4f\n", vmax);
    CHECK(vmax < 3.535f, "bulk load off: cell peak %.4f V (< 3.535)", vmax);
}

// cell r0 4 mOhm (above R_OHM), 100 Ah, 34 A load off in bulk at 3.475 V: the cell frame shows the step, the cut uses
// the measured rise per ampere and the hold starts as without it (fixed R_OHM, cut kept as the approach limit: cell
// 3.45-3.47 V, hold after 927 s)
static void test_bulk_step_high_r() {
    BatteryCharger c; c.params = holdParams(); c.params.Cbat = 100; setWallClockUs(1'000'000ULL); c.termCond.reset();
    Plant pl; pl.ipv[0] = 40.f; pl.iload = 34.f;
    for (int k = 0; k < 20000 && pl.vcell() < 3.475f && !c.termCond.cvHold(); ++k) pl.run(c, 1);
    pl.iload = 0;
    int holdAt = -1;
    for (int s = 0; s < 1200 && holdAt < 0; ++s) if (pl.run(c, 1), c.termCond.cvHold()) holdAt = s;
    printf("  bulk load off 34 A, r0 4 mOhm: hold after %d s\n", holdAt);
    CHECK(holdAt >= 0 && holdAt < 60, "bulk load off, r0 4 mOhm: hold after %d s (< 60)", holdAt);
}

// bulk, iout 30 A, cell frames 12 s apart below the approach band: ibat i0 -> i1 between two cell frames rising by
// dv (to 3.465 V), then ibat i2 on the second ibat frame after the second one. The output-current limit after it.
static float riseStepLimit(float i0, float i1, float dv, float i2) {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    const float v1 = 3.465f, v0 = v1 - dv;
    Frames f{c, 27.8f, 30.f};
    for (int k = 0; k < 120; ++k) f.tick(k % 4 ? -1.f : i0, k % 12 ? 0.f : v0);
    f.tick(-1.f, v0), f.tick(i0, 0.f), f.tick(-1.f, 0.f), f.tick(-1.f, 0.f), f.tick(-1.f, 0.f);
    f.tick(i1, 0.f), f.tick(-1.f, 0.f), f.tick(-1.f, 0.f), f.tick(-1.f, 0.f);
    f.tick(-1.f, v1), f.tick(i1, 0.f), f.tick(-1.f, 0.f), f.tick(-1.f, 0.f), f.tick(-1.f, 0.f);
    const float lim0 = c.Iout_max();
    f.tick(i2, 0.f);
    printf("  ibat %.0f -> %.0f A, cell +%.1f mV (%.2f mOhm/A), then %.0f A: limit %.1f -> %.1f A\n", i0, i1, dv * 1e3f,
           dv / (i1 - i0) * 1e3f, i2, lim0, c.Iout_max());
    CHECK(!c.termCond.cvHold(), "rise %.0f -> %.0f A: no hold", i0, i1);
    return c.Iout_max();
}

// the cell's rise per ampere between two cell frames replaces R_OHM when the current step is at least STEP_A (4 A),
// clamped to R_OHM..3 R_OHM. Cut = (i2 - i1 - (cv_eoc + 10 mV - 3.465) / r) x min(30 / i2, 1) below 30 A
static void test_bulk_step_rise_estimate() {
    auto want = [](float i1, float i2, float r) {
        return 30.f - std::fmax(i2 - i1 - (3.51f - 3.465f) / r, 0.f) * std::fmin(30.f / i2, 1.f);
    };
    float l = riseStepLimit(10.f, 15.f, 0.015f, 35.f); // 3 mOhm: in range
    CHECK(std::fabs(l - want(15.f, 35.f, 0.003f)) < 0.3f, "rise 3 mOhm/A: limit %.2f A (%.2f)", l, want(15.f, 35.f, 0.003f));
    l = riseStepLimit(10.f, 15.f, 0.045f, 30.f); // 9 mOhm: clamped to 4.5
    CHECK(std::fabs(l - want(15.f, 30.f, 0.0045f)) < 0.3f, "rise 9 mOhm/A: clamped to 4.5 mOhm, limit %.2f A (%.2f; "
          "9 mOhm: %.2f)", l, want(15.f, 30.f, 0.0045f), want(15.f, 30.f, 0.009f));
    l = riseStepLimit(10.f, 14.f, 0.018f, 29.f); // 4 A step: measured
    CHECK(std::fabs(l - want(14.f, 29.f, 0.0045f)) < 0.3f, "4 A step: rise measured, limit %.2f A (%.2f)", l,
          want(14.f, 29.f, 0.0045f));
    l = riseStepLimit(10.f, 13.f, 0.0135f, 48.f); // 3 A step: R_OHM
    CHECK(std::fabs(l - want(13.f, 48.f, 0.0015f)) < 0.3f, "3 A step: R_OHM, limit %.2f A (%.2f; measured: %.2f)", l,
          want(13.f, 48.f, 0.0015f), want(13.f, 48.f, 0.0045f));
}

static void test_hold_entry_40a_two_units() {
    BatteryCharger a, b; a.params = balParams(7200); b.params = balParams(7200); setWallClockUs(1'000'000ULL);
    a.termCond.reset(); b.termCond.reset();
    a.balanceNow(); b.balanceNow();
    Plant pl;
    topOfCharge(pl.pack);
    pl.ipv[0] = pl.ipv[1] = 20.f;
    BatteryCharger *u[2] = {&a, &b};
    float vmax = 0, vlo = 9, vhi = 0;
    int hold = -1;
    for (int t = 0; t < 1200; ++t) {
        pl.run(u, 2, 1);
        vmax = std::max(vmax, pl.vcell());
        if (hold < 0 && a.termCond.cvHold() && b.termCond.cvHold()) hold = t;
        if (hold >= 0 && t > hold + 300) vlo = std::min(vlo, pl.vcell()), vhi = std::max(vhi, pl.vcell());
    }
    printf("  40 A entry: cell peak %.3f, hold after %d s, then %.3f..%.3f at %.1f A\n", vmax, hold, vlo, vhi, pl.ibat);
    CHECK(vmax <= 3.5f + 0.015f, "40 A into the top: cell peak %.3f <= cv_eoc + 15 mV", vmax);
    CHECK(hold >= 0 && !(bool) a.termCond && !(bool) b.termCond, "40 A: both in the hold, no latch");
    CHECK(vlo >= 3.5f - 0.015f && vhi <= 3.5f + 0.015f, "40 A: held at cv_eoc +- 15 mV: %.3f..%.3f", vlo, vhi);
}

// The approach cut drops the cell less than the ohmic term assumes: that pair reads as a steep rise. It must not
// carry into the recovery frames (a 400 mV look-ahead parked both units at the floor for ~40 min).
static void test_bal_approach_recovery() {
    BatteryCharger a, b; a.params = balParams(7200); b.params = balParams(7200); setWallClockUs(1'000'000ULL);
    a.termCond.reset(); b.termCond.reset();
    a.balanceNow(); b.balanceNow();
    Plant pl;
    topOfCharge(pl.pack, -30.f);
    pl.pack.r0 = 0.0011f; // 11-25 spikes: 1.1 mOhm at once
    pl.bms.periodC = 4.f, pl.bms.qV = 0.001f;
    pl.ipv[0] = pl.ipv[1] = 25.f, pl.iload = 1.f;
    BatteryCharger *u[2] = {&a, &b};
    int s = 0;
    for (; s < 3600 && !(a.termCond.cvHold() && b.termCond.cvHold()); ++s) pl.run(u, 2, 1);
    printf("  approach recovery: both in the hold after %d s\n", s);
    CHECK(s < 600, "approach recovery: hold after %d s", s);
}

// 11-23 14:14: fry holds (16 A) as flat reboots and runs unlimited at 20 A before its ibat smoothing is warm.
static void test_hold_sibling_boots_unlimited() {
    BatteryCharger a, b; a.params = balParams(7200); b.params = balParams(7200); setWallClockUs(1'000'000ULL);
    a.termCond.reset(); b.termCond.reset();
    a.balanceNow(); b.balanceNow();
    Plant pl;
    topOfCharge(pl.pack);
    pl.ipv[0] = 16.f; pl.ipv[1] = 0.f;
    BatteryCharger *u[2] = {&a, &b};
    for (int k = 0; k < 3600 && pl.vcell() < 3.5f; ++k) pl.run(u, 1, 1);
    pl.run(u, 2, 1); // b's first update before it may convert
    pl.ipv[1] = 20.f;
    float vmax = 0, idle = 0;
    for (int t = 0; t < 900 && !(bool) a.termCond && !(bool) b.termCond; ++t) {
        pl.run(u, 2, 1);
        vmax = std::max(vmax, pl.vcell());
        if (t < 30) idle = std::max(idle, pl.iout[1]);
    }
    printf("  sibling boots: cell peak %.3f, booted unit <= %.2f A in its first 30 s\n", vmax, idle);
    CHECK(!(bool) a.termCond && !(bool) b.termCond, "sibling boot: no ceiling latch (peak %.3f)", vmax);
    CHECK(vmax <= 3.5f + 0.015f && idle < 0.5f, "sibling boot: peak %.3f, booted unit idle (%.2f A)", vmax, idle);
}

// cell frames near the top but no ibat source: idle for BOOT_IDLE_US after boot only
static void test_boot_idle_without_ibat() {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    for (int k = 0; k < 10; ++k) {
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        c.batSt.setVcellHigh(3.49f);
        c.update(27.6f, 0.f, false);
    }
    CHECK(c.Iout_max() < 0.3f, "boot near the top, no ibat yet: idle (%.2f A)", c.Iout_max());
    for (int k = 0; k < 30; ++k) {
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        c.batSt.setVcellHigh(3.49f);
        c.update(27.6f, 0.f, false);
    }
    CHECK(c.Iout_max() >= 40.f - 1e-3f, "no ibat source: released after the boot window (%.1f A)", c.Iout_max());
    BatteryCharger d; d.params = holdParams(); setWallClockUs(1'000'000ULL);
    d.termCond.reset();
    frames(d, 3.40f, 20.f, 12, true);
    CHECK(d.Iout_max() >= 40.f - 1e-3f, "boot below the top: no idle (%.1f A)", d.Iout_max());
}

static void tick(BatteryCharger &c, float vout = 27.5f) {
    setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
    c.update(vout, 0.f, true);
}

// frames() helper reaching the hold: warm-up below the line, then 2 frames above it
static void enterHold(BatteryCharger &c) {
    frames(c, 3.45f, 30.f, 10, true);
    frames(c, 3.52f, 30.f, 2, true);
}

// floor diagnostic: warns on entry and every 600 s while the limit sits at the floor with the cell > cv_eoc + 10 mV
static int floorWarnings(BatteryCharger &c, float vcell, int n) {
    fflush(stdout);
    int fd = dup(1);
    FILE *f = tmpfile();
    dup2(fileno(f), 1);
    frames(c, vcell, 30.f, n, true);
    fflush(stdout);
    dup2(fd, 1);
    close(fd);
    rewind(f);
    char line[256];
    int k = 0;
    while (fgets(line, sizeof line, f)) k += strstr(line, "cv hold at floor") != nullptr;
    fclose(f);
    return k;
}

static void test_hold_floor_warning() {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    enterHold(c);
    CHECK(c.termCond.cvHold(), "in hold");
    floorWarnings(c, 3.49f, 1); // the rate-limit stamp is a static local: clear what earlier tests left
    int k = floorWarnings(c, 3.52f, 30);
    CHECK(c.Iout_max() <= 0.25f + 1e-4f && k == 1, "floor + above cv_eoc: %d warning(s), limit %.2f A", k, c.Iout_max());
    k = floorWarnings(c, 3.52f, 150);
    CHECK(k == 1, "rate limited to 600 s: %d warning(s) in 600 s", k);
    k = floorWarnings(c, 3.505f, 10);
    CHECK(k == 0, "within 10 mV of cv_eoc: %d warning(s)", k);
    floorWarnings(c, 3.49f, 1);
    k = floorWarnings(c, 3.52f, 1);
    CHECK(k == 1, "re-entry after the cell fell to cv_eoc warns at once: %d", k);
}

static void test_bal_not_due_normal() {
    for (uint32_t maxS: {0u, 5400u}) {
        BatteryCharger c; c.params = balParams(1800, maxS); setWallClockUs(1'000'000ULL);
        c.termCond.reset();
        CHECK(!c.balanceDue() && c.balanceAgeS() < 5, "boot: unknown age counts from boot, not due (age %u)",
              c.balanceAgeS());
        Plant pl;
        pl.untilHold(c);
        if (!maxS) CHECK((bool) c.termCond && !c.termCond.cvHold(), "not due, hold off: latched on the line");
        else {
            CHECK(c.termCond.cvHold() && !c.balanceRunning(), "not due: regular hold");
            for (int s = 0; s < 7200 && !(bool) c.termCond; s += 12) pl.run(c, 12);
            CHECK((bool) c.termCond && c.termCond.cvHoldS() == 0, "not due: tail latches as before");
        }
        CHECK(c.balanceInBandS() == 0, "not due: no in-band time counted");
    }
    BatteryCharger c; c.params = balParams(); c.params.balance_interval_s = 86400; setWallClockUs(1'000'000ULL);
    tick(c);
    CHECK(!c.balanceDue(), "1 d interval: not due at boot");
    setWallClockUs(loopWallClockUs_ + 86400ULL * 1000000ULL);
    tick(c);
    CHECK(c.balanceDue(), "1 d interval: due a day after boot");
}

static void test_bal_completes() {
    BatteryCharger c; c.params = balParams(7200); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    c.balanceNow();
    tick(c);
    CHECK(c.balanceDue(), "balance now: due");
    Plant pl;
    int k = pl.untilHold(c);
    CHECK(k >= 0 && c.termCond.cvHold() && c.balanceRunning(), "hold entered with cv_hold_max_s = 0");
    int inBand = 0, tail = 0, tailMax = 0, held = 0;
    float vmax = 0, vmin = 9;
    while (!(bool) c.termCond && held < 20000) {
        pl.run(c, 1);
        ++held;
        if (pl.vcell() >= 3.48f) ++inBand;
        if (held > 600) { vmax = std::max(vmax, pl.vcell()); vmin = std::min(vmin, pl.vcell()); }
        tail = pl.ibat < 14.f ? tail + 1 : 0;
        tailMax = std::max(tailMax, tail);
    }
    printf("  balance: latched after %d s (cell in band ~%d s, tail streak %d s, cell %.3f..%.3f)\n", held, inBand,
           tailMax, vmin, vmax);
    CHECK((bool) c.termCond && !c.termCond.cvHold(), "run latched");
    CHECK(tailMax > 1000, "tail exit ignored during the run (tail streak %d s)", tailMax);
    CHECK(held >= 7200 && inBand >= 7200 - 30 && held <= 7200 + 600, "completes at balance_hold_s: %d s, %d in band",
          held, inBand);
    CHECK(vmax <= 3.5f + 0.02f && vmin >= 3.5f - 0.02f, "cell held at cv_eoc +- band: %.3f..%.3f", vmin, vmax);
    CHECK(!c.balanceDue() && c.balanceAgeS() < 15 && c.balanceInBandS() == 0, "done: age 0, progress 0 (age %u)", c.balanceAgeS());
    CHECK(c.batSt.coulombCounter.updateDepth() < 1.f, "completion marks full");
    pl.run(c, 60);
    CHECK(c.Vout_max() <= 26.8f + 0.02f, "float after the run: %.3f", c.Vout_max());
}

static void test_bal_progress_survives_sun_gone_and_cap() {
    BatteryCharger c; c.params = balParams(1800); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    c.balanceNow();
    Plant pl;
    pl.untilHold(c);
    pl.run(c, 600);
    pl.ipv[0] = 0.f; pl.iload = 5.f; pl.pack.setMean(3.33f); // sun gone
    pl.run(c, 12 * 6);
    CHECK(!(bool) c.termCond && !c.termCond.cvHold(), "sun gone: hold left, not terminated");
    uint32_t p1 = c.balanceInBandS();
    CHECK(p1 > 450 && p1 <= 600 + 12, "first session in band %u s", p1);
    pl.run(c, 3600);
    CHECK(c.balanceInBandS() == p1 && c.balanceDue(), "progress kept overnight: %u s", c.balanceInBandS());
    pl.ipv[0] = 35.f; pl.iload = 0.f; pl.pack.setMean(3.40f); // next day
    pl.untilHold(c, 7200);
    CHECK(c.balanceRunning(), "next day: run resumes");
    int held = 0;
    while (!(bool) c.termCond && held < 5000) { pl.run(c, 1); ++held; }
    CHECK((bool) c.termCond && !c.balanceDue(), "completes in the second session");
    CHECK(held >= (int) (1800 - p1) - 5 && held < (int) (1800 - p1) + 300, "second session %d s, needed %u s", held,
          1800 - p1);

    // session cap: PV-limited under a load, the cell sits below the band
    BatteryCharger d; d.params = balParams(1800); setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
    d.termCond.reset();
    d.balanceNow();
    Plant q;
    q.untilHold(d);
    q.iload = 30.f;
    held = 0;
    while (!(bool) d.termCond && held < 8000) { q.run(d, 1); ++held; }
    uint32_t p2 = d.balanceInBandS();
    printf("  session cap after %d s, %u s in band\n", held, p2);
    CHECK((bool) d.termCond && held > 3400 && held < 3700, "session capped at 2 balance_hold_s (%d s)", held);
    CHECK(d.balanceDue() && p2 < 1800, "cap keeps the run pending (%u s in band)", p2);
    CHECK(d.batSt.coulombCounter.updateDepth() < 1.f, "cap terminates as a normal full");
}

static void test_bal_delta() {
    for (int variant = 0; variant < 4; ++variant) {
        BatteryCharger c; c.params = balParams(7200); setWallClockUs(1'000'000ULL);
        c.termCond.reset();
        c.balanceNow();
        enterHold(c);
        CHECK(c.balanceRunning(), "delta %d: run", variant);
        int n = 0;
        for (; n < 60 && !(bool) c.termCond; ++n) {
            float vc = variant == 3 ? 3.45f : 3.50f; // 3: out of band
            if (variant == 0 || variant == 3 || (variant == 1 && n == 0)) c.batSt.setCellDelta(0.005f);
            if (variant == 2) c.batSt.setCellDelta(n % 2 ? 0.005f : 0.02f); // never 3 in a row
            frames(c, vc, 10.f, 1, true);
        }
        if (variant == 0) CHECK((bool) c.termCond && n <= 5 && !c.balanceDue(), "delta: early finish after %d frames", n);
        else CHECK(!(bool) c.termCond && c.balanceDue(), "delta %d: no early finish (%d frames)", variant, n);
    }
    BatteryCharger c; c.params = balParams(7200); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    c.balanceNow();
    enterHold(c);
    for (int n = 0; n < 5; ++n) { c.batSt.setCellDelta(NAN); frames(c, 3.50f, 10.f, 1, true); }
    CHECK(!(bool) c.termCond && c.balanceDue(), "NAN delta is not balanced");
}

static void test_bal_defer() {
    for (int why = 0; why < 2; ++why) {
        BatteryCharger c; c.params = balParams(1800);
        if (!why) { c.params.holiday_charge = 0.6f; c.params.holiday_ibat = 1.f; }
        setWallClockUs(1'000'000ULL);
        c.termCond.reset();
        c.balanceNow();
        enterHold(c);
        CHECK(c.balanceRunning(), "defer %d: running", why);
        frames(c, 3.50f, 10.f, 30, true);
        uint32_t p = c.balanceInBandS();
        if (!why) c.setHolidayOverride(1);
        else c.batSt.setTemp(0, 36.f);
        frames(c, 3.50f, 10.f, 2, true);
        CHECK(!c.balanceRunning() && !c.termCond.cvHold() && c.balanceDue(), "defer %d: hold ended", why);
        CHECK((bool) c.termCond && c.batSt.coulombCounter.updateDepth() < 1.f, "defer %d: normal full", why);
        CHECK(c.balanceDeferWhy() != nullptr, "defer %d: reason given", why);
        frames(c, 3.50f, 10.f, 10, true);
        CHECK(c.balanceInBandS() <= p + 4, "defer %d: progress kept, not counting (%u -> %u)", why, p, c.balanceInBandS());
        if (why) {
            c.batSt.setTemp(0, 34.f);
            frames(c, 3.40f, 10.f, 1, true);
            CHECK(c.balanceDeferWhy() != nullptr, "34 °C: still warm (hysteresis)");
            c.batSt.setTemp(0, 32.f);
            frames(c, 3.40f, 10.f, 1, true);
            CHECK(c.balanceDeferWhy() == nullptr, "32 °C: may run again");
        }
    }
    BatteryCharger c; c.params = balParams(1800); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    c.balanceNow();
    c.batSt.setTemp(0, 40.f);
    enterHold(c);
    CHECK((bool) c.termCond && !c.termCond.cvHold(), "warm pack: no run, normal termination");
    c.batSt.setTemp(0, NAN);
    tick(c);
    CHECK(c.balanceDeferWhy() == nullptr, "no fresh temperature: not deferred on temperature");
}

static void test_bal_ceiling_and_stale() {
    BatteryCharger c; c.params = balParams(1800); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    c.balanceNow();
    enterHold(c);
    frames(c, 3.50f, 10.f, 20, true);
    uint32_t p = c.balanceInBandS();
    frames(c, 3.56f, 10.f, 2, true);
    CHECK((bool) c.termCond && c.balanceDue() && c.balanceInBandS() >= p, "ceiling latches, run stays pending");
    CHECK(c.balanceDeferWhy() && !strcmp(c.balanceDeferWhy(), "ceiling"), "ceiling: deferred");
    c.termCond.reset(); // next charge
    enterHold(c);
    CHECK(!c.balanceRunning() && !c.termCond.cvHold() && (bool) c.termCond, "next charge: no run, normal termination");
    setWallClockUs(loopWallClockUs_ + (30ULL * 86400ULL / 4) * 1000000ULL);
    frames(c, 3.40f, 10.f, 2, true);
    CHECK(c.balanceDeferWhy() == nullptr && c.balanceDue(), "interval / 4 later: may run again");
    c.termCond.reset();
    enterHold(c);
    CHECK(c.balanceRunning(), "interval / 4 later: runs");
    frames(c, 3.56f, 10.f, 2, true);
    CHECK(c.balanceDeferWhy() != nullptr, "ceiling again: deferred");
    c.balanceNow();
    tick(c);
    CHECK(c.balanceDeferWhy() == nullptr, "balance now: deferral cleared");

    BatteryCharger d; d.params = balParams(1800); setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
    d.termCond.reset();
    d.balanceNow();
    enterHold(d);
    frames(d, 3.50f, 10.f, 20, true);
    p = d.balanceInBandS();
    for (int s = 0; s < 400; ++s) tick(d); // cell + ibat frames stop
    CHECK(!(bool) d.termCond && d.termCond.stalePaused() && d.balanceDue(), "stale 400 s: paused, not latched");
    for (int s = 0; s < 600; ++s) tick(d);
    CHECK((bool) d.termCond && d.balanceDue() && d.balanceInBandS() <= p + 64, "stale: latched, run pending (%u -> %u)",
          p, d.balanceInBandS());
    CHECK(d.balanceDeferWhy() != nullptr, "stale: deferred");
}

// BMS frames (cells and ibat) stop for gapS mid run (fry/flat 11-23: ~3 min, both units latched)
static void test_bal_stale_gap(int gapS, bool bal = true) {
    BatteryCharger c; c.params = bal ? balParams(7200) : holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    if (bal) c.balanceNow();
    Plant pl;
    pl.untilHold(c);
    CHECK(c.termCond.cvHold() && c.balanceRunning() == bal, "gap %d: in the hold", gapS);
    pl.run(c, 1800);
    uint32_t p0 = c.balanceInBandS();
    float limBefore = c.Iout_max(), ibatBefore = pl.ibat;
    pl.bms.cells = pl.bms.ibatOn = false;
    int s = 0, latchedAt = -1, pausedS = 0;
    float limMin = 99.f, vmaxGap = 0.f, ibatGapEnd = 0.f;
    for (; s < gapS; ++s) {
        pl.run(c, 1);
        vmaxGap = std::max(vmaxGap, pl.vcell());
        if (c.termCond.stalePaused()) {
            ++pausedS;
            CHECK(!c.termCond.cvHold() && c.Vout_max() <= pl.vbus + 0.05f, "gap %d: paused at %d s, pin %.3f above the bus",
                  gapS, s, c.Vout_max());
            limMin = std::min(limMin, c.Iout_max());
        }
        if (latchedAt < 0 && (bool) c.termCond) latchedAt = s;
    }
    ibatGapEnd = pl.ibat;
    uint32_t pGap = c.balanceInBandS();
    printf("  gap %d s%s: paused %d s, latched at %d s, in band %u -> %u s, ibat %.1f -> %.1f A, lim %.1f -> %.1f A, cell max %.3f\n",
           gapS, bal ? "" : " (normal hold)", pausedS, latchedAt, p0, pGap, ibatBefore, ibatGapEnd, limBefore, limMin,
           vmaxGap);
    CHECK(pGap <= p0 + 60, "gap %d: in-band time not counted past the 60 s cell-age limit (%u -> %u)", gapS, p0, pGap);
    if (!bal) {
        CHECK(latchedAt < 0 && pausedS > 0 && c.termCond.stalePaused(), "normal hold: paused as a balance run (%d s)",
              latchedAt);
        return;
    }
    if (gapS > 800) {
        CHECK(latchedAt >= 775 && latchedAt <= 800, "long gap: latched after expiry + pause (%d s)", latchedAt);
        CHECK(!c.termCond.stalePaused() && c.balanceDue() && pGap >= p0, "long gap: run pending, progress kept");
        pl.bms.cells = pl.bms.ibatOn = true;
        pl.run(c, 120);
        CHECK((bool) c.termCond && !c.termCond.cvHold(), "long gap: still terminated with fresh data");
        return;
    }
    CHECK(latchedAt < 0 && pausedS > 0 && c.termCond.stalePaused(), "short gap: paused, not latched (latched at %d s)",
          latchedAt);
    CHECK(ibatGapEnd < 2.f, "short gap: pack current off at float (%.1f A)", ibatGapEnd);
    pl.bms.cells = pl.bms.ibatOn = true;
    int back = -1;
    float ibatMax = -99.f, vmax = 0.f;
    for (s = 0; s < 120; ++s) {
        pl.run(c, 1);
        if (back < 0 && c.balanceRunning()) back = s;
        if (back >= 0) ibatMax = std::max(ibatMax, pl.ibat), vmax = std::max(vmax, pl.vcell());
    }
    CHECK(back >= 0 && back <= 13 && !(bool) c.termCond, "short gap: hold resumed after %d s", back);
    CHECK(ibatMax <= ibatBefore + 8.f + 0.1f, "resume: no current surge (ibat %.1f A, %.1f A before)", ibatMax, ibatBefore);
    int held = 0;
    while (!(bool) c.termCond && held < 20000) {
        pl.run(c, 1);
        ++held;
        vmax = std::max(vmax, pl.vcell());
    }
    printf("  gap %d s: resumed after %d s, completed %d s later, cell max %.3f\n", gapS, back, held + 120, vmax);
    CHECK((bool) c.termCond && !c.balanceDue(), "short gap: run completes");
    CHECK(held + 120 >= (int) (7200 - pGap) - 30 && held + 120 <= (int) (7200 - pGap) + 300,
          "short gap: completes on the kept time (%d s after the gap, %u s left)", held + 120, 7200 - pGap);
    CHECK(vmax <= 3.5f + 0.02f, "short gap: cell held at cv_eoc after the resume (max %.3f)", vmax);
}

// stdout of f(), where the host ESP_LOG* lines go
template<class F> static std::string captured(F f) {
    fflush(stdout);
    int fd = dup(1);
    FILE *tf = tmpfile();
    dup2(fileno(tf), 1);
    f();
    fflush(stdout);
    dup2(fd, 1);
    close(fd);
    rewind(tf);
    std::string out;
    char line[256];
    while (fgets(line, sizeof line, tf)) out += line;
    fclose(tf);
    return out;
}

// fry/flat 11-25 11:26: the resume after a stale pause logged "cv hold: vcHigh 3.391 > line 3.491", a false entry
static void test_bal_stale_resume_log() {
    BatteryCharger c; c.params = balParams(7200); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    c.balanceNow();
    Plant pl;
    pl.untilHold(c);
    pl.run(c, 600);
    pl.bms.cells = pl.bms.ibatOn = false;
    pl.run(c, 240);
    CHECK(c.termCond.stalePaused(), "resume log: paused");
    pl.bms.cells = pl.bms.ibatOn = true;
    const std::string out = captured([&] { pl.run(c, 30); });
    CHECK(c.balanceRunning(), "resume log: resumed");
    const char *r = strstr(out.c_str(), "cv hold resumed after ");
    unsigned heldS = 0;
    CHECK(r && sscanf(r, "cv hold resumed after %u s", &heldS) == 1 && heldS >= 770 && heldS < 800,
          "resume logged as a resume, held time without the ~60 s pause (%u s)",
          heldS);
    for (const char *e = strstr(out.c_str(), "cv hold: vcHigh "); e; e = strstr(e + 1, "cv hold: vcHigh ")) {
        float v = 0, line = 0;
        CHECK(sscanf(e, "cv hold: vcHigh %f > line %f", &v, &line) == 2 && v > line, "entry log: %.3f > line %.3f", v,
              line);
    }
}

static void test_bal_partial_hold_suspended() {
    BatteryCharger c; c.params = balParams(); c.params.partial_charge = 0.8f; setWallClockUs(1'000'000ULL);
    latch(c, true);
    c.termCond.reset();
    frames(c, 3.34f, 0.f, 5, true);
    CHECK(c.partialHold(), "partial hold after a full");
    CHECK(c.chargeHold() && !c.sweepHold(), "partial hold: a charge hold, no full hold (sweeps and scans allowed)");
    c.balanceNow();
    frames(c, 3.34f, 0.f, 2, true);
    CHECK(!c.partialHold(), "balance due: partial ceiling suspended");
    c.balanceSkip();
    frames(c, 3.34f, 0.f, 2, true);
    CHECK(c.partialHold() && !c.balanceDue(), "skipped: partial hold again");
}

// a cold pack in a partial hold: the cold block is a full hold (no sweeps or scans), the partial hold alone is not
static void test_partial_cold_full_hold() {
    BatteryCharger c; c.params = balParams(); c.params.partial_charge = 0.8f; setWallClockUs(1'000'000ULL);
    latch(c, true);
    CHECK(c.sweepHold(), "terminated: full hold");
    c.termCond.reset();
    frames(c, 3.34f, 0.f, 5, true);
    CHECK(c.partialHold() && !c.sweepHold(), "partial hold: no full hold");
    for (int i = 0; i < 3; ++i) c.batSt.setTemp(0, -5.f), frames(c, 3.34f, 0.f, 1, true);
    CHECK(c.chargeBlocked() && c.sweepHold(), "cold in the partial hold: full hold (blocked %d)", (int) c.chargeBlocked());
}

static void test_bal_rtc() {
    ChargerRtc r{};
    BatteryCharger a; a.params = balParams(1800);
    a.params.holiday_charge = 0.6f; a.params.holiday_ibat = 1.f;
    setWallClockUs(1'000'000ULL);
    a.attachRtc(&r);
    a.termCond.reset();
    a.setHolidayOverride(2);
    a.balanceNow();
    enterHold(a);
    frames(a, 3.50f, 10.f, 25, true);
    uint32_t p = a.balanceInBandS();
    CHECK(r.valid() && r.balValid() && r.magic == 0x48444c32, "saved, v2 prefix intact");
    CHECK(r.balAgeS == UINT32_MAX && r.balInBandS == p, "forced + progress saved");

    BatteryCharger b; b.params = balParams(1800); b.params.holiday_charge = 0.6f; b.params.holiday_ibat = 1.f;
    b.attachRtc(&r);
    CHECK(b.holidayOverride() == 2 && b.balanceInBandS() == p, "restored: holiday override, progress %u", b.balanceInBandS());
    tick(b);
    CHECK(b.balanceDue(), "restored: still forced due");

    BatteryCharger e; e.params = balParams(1800);
    setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
    e.attachRtc(&r);
    tick(e);
    e.balanceSkip();
    tick(e);
    setWallClockUs(loopWallClockUs_ + 10ULL * 86400ULL * 1000000ULL);
    tick(e);
    BatteryCharger f; f.params = balParams(1800);
    f.attachRtc(&r);
    CHECK(f.balanceAgeS() >= 10 * 86400 && !f.balanceDue(), "age restored: %u s", f.balanceAgeS());

    // v2 layout (older build): holiday restored, balance unknown (from boot)
    ChargerRtc o{};
    o.magic = ChargerRtc::MAGIC; o.fullAgeS = 3600; o.bmsRef = NAN; o.holiday = 1; o.override_ = 1;
    o.sum = o.checksum();
    o.balMagic = 0xdeadbeef; o.balAgeS = 5; o.balInBandS = 1234; o.balSum = 7;
    BatteryCharger g; g.params = balParams(1800); g.params.holiday_charge = 0.6f; g.params.holiday_ibat = 1.f;
    g.attachRtc(&o);
    CHECK(g.holidayOverride() == 1 && g.balanceInBandS() == 0, "v2: holiday kept, no balance progress");
}

static void test_bal_two_units() {
    BatteryCharger a, b; a.params = balParams(3600); b.params = balParams(3600); setWallClockUs(1'000'000ULL);
    a.termCond.reset(); b.termCond.reset();
    a.balanceNow(); b.balanceNow();
    Plant pl;
    pl.ipv[0] = 25.f; pl.ipv[1] = 25.f;
    BatteryCharger *u[2] = {&a, &b};
    for (int k = 0; k < 3600 && !(a.balanceRunning() && b.balanceRunning()); ++k) pl.run(u, 2, 1);
    CHECK(a.balanceRunning() && b.balanceRunning(), "both run");
    pl.run(u, 2, 600);
    float vmax = 0, vmin = 9;
    int s = 0;
    for (; s < 6000 && !((bool) a.termCond && (bool) b.termCond); s += 12) {
        pl.run(u, 2, 12);
        if (!(bool) a.termCond) { vmax = std::max(vmax, pl.vcell()); vmin = std::min(vmin, pl.vcell()); }
    }
    printf("  two units balance: cell %.3f..%.3f, both latched %d s later\n", vmin, vmax, s);
    CHECK(vmax <= 3.5f + 0.02f && vmin >= 3.5f - 0.02f, "two units hold cv_eoc +- band: %.3f..%.3f", vmin, vmax);
    CHECK((bool) a.termCond && (bool) b.termCond && !a.balanceDue() && !b.balanceDue(), "both complete");
}

// 11-23: flat's Vout reads -0.1 V while fry converts and -0.9 V alone. fry backs off, flat then holds in its own
// low-reading frame and the runaway cell walks to the ceiling.
static void test_hold_vout_offset_two_units() {
    BatteryCharger a, b; a.params = balParams(7200); b.params = balParams(7200); setWallClockUs(1'000'000ULL);
    a.termCond.reset(); b.termCond.reset();
    a.balanceNow(); b.balanceNow();
    Plant pl;
    pl.ipv[0] = pl.ipv[1] = 30.f;
    pl.pack.set(3.38f, 0.06f); pl.pack.kImb = 0.01f; pl.flatOff = true;
    BatteryCharger *u[2] = {&a, &b};
    for (int k = 0; k < 3600 && !(a.balanceRunning() && b.balanceRunning()); ++k) pl.run(u, 2, 1);
    CHECK(a.balanceRunning() && b.balanceRunning(), "both run");
    pl.run(u, 2, 600);
    float vmax = 0, vmin = 9, vend = 0;
    int s = 0;
    for (; s < 5400 && !(bool) a.termCond && !(bool) b.termCond; s += 12) {
        pl.run(u, 2, 12);
        vmax = std::max(vmax, pl.vcell()); vmin = std::min(vmin, pl.vcell());
    }
    vend = pl.vcell();
    printf("  offset: cell %.3f..%.3f (end %.3f) over %d s, iout %.1f/%.1f A, lim %.1f/%.1f A\n", vmin, vmax, vend, s,
           pl.iout[0], pl.iout[1], a.Iout_max(), b.Iout_max());
    CHECK(!(bool) a.termCond && !(bool) b.termCond, "no ceiling stop after %d s (cell %.3f)", s, vend);
    CHECK(vmax <= 3.5f + 0.015f && vmin >= 3.5f - 0.015f, "offset: cell held at cv_eoc +- 15 mV: %.3f..%.3f", vmin, vmax);
}

// a reboot mid-hold must not restart the session cap (cell just below the band: no progress)
static void test_bal_cap_survives_reboot() {
    ChargerRtc r{};
    setWallClockUs(1'000'000ULL);
    uint32_t total = 0;
    bool capped = false;
    for (int boot = 0; boot < 3 && !capped; ++boot) {
        BatteryCharger c; c.params = balParams(1800);
        c.attachRtc(&r);
        c.termCond.reset();
        if (!boot) c.balanceNow();
        enterHold(c);
        for (int n = 0; n < 500 && c.termCond.cvHold(); ++n) { frames(c, 3.47f, 10.f, 1, true); total += 4; }
        capped = (bool) c.termCond;
        CHECK(c.balanceInBandS() < 30, "below band: little progress (%u s)", c.balanceInBandS());
    }
    CHECK(capped && total <= 3600 + 60, "session cap across reboots after %u s in the hold", total);
}

// a low-delta streak must not span a gap without ticks
static void test_bal_delta_gap() {
    BatteryCharger c; c.params = balParams(7200); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    c.balanceNow();
    enterHold(c);
    for (int n = 0; n < 2; ++n) { c.batSt.setCellDelta(0.005f); frames(c, 3.50f, 10.f, 1, true); }
    setWallClockUs(loopWallClockUs_ + 120'000'000ULL);
    c.batSt.setCellDelta(0.005f);
    frames(c, 3.50f, 10.f, 1, true);
    CHECK(c.balanceDue(), "2 frames, 120 s gap, 1 frame: not done");
}

// a configured temperature sensor that went stale defers (no sensor configured: no deferral)
static void test_bal_temp_stale() {
    BatteryCharger c; c.params = balParams(1800); setWallClockUs(1'000'000ULL);
    ConfFile m;
    m.set("bat_temp_topic", "bms/t1");
    c.beginMqtt(m);
    c.termCond.reset();
    c.balanceNow();
    c.batSt.setTemp(0, 40.f);
    frames(c, 3.40f, 10.f, 2, true);
    CHECK(c.balanceDeferWhy() != nullptr, "40 C: deferred");
    frames(c, 3.40f, 10.f, 1000, true); // > 1 h without a temperature frame
    CHECK(!c.haveTemp() && c.balanceDeferWhy() != nullptr, "configured sensor stale: still deferred");
    enterHold(c);
    CHECK(!c.balanceRunning(), "no run with a stale temperature");
}

// a 64-bit wall clock read torn on core 0 must not make the run due (balance timestamps use the tick clock)
static void test_bal_torn_clock() {
    BatteryCharger c; c.params = balParams(1800); setWallClockUs(1'000'000ULL);
    tick(c);
    c.balanceSkip();
    time_us t = loopWallClockUs_ + 1'000'000ULL;
    setWallClockUs(t);
    loopWallClockUs_ = t + (1ULL << 32); // torn: high word one ahead, ticks right
    c.update(27.5f, 0.f, true);
    loopWallClockUs_ = t;
    tick(c);
    CHECK(!c.balanceDue(), "torn us read during skip: not due (age %u)", c.balanceAgeS());
}

// Re-entry after the cell left the hold (gap: no BMS frames for 280 s, the run pauses and resumes; else the PV drops
// to 0.3 A for 300 s): ibat stays at or below the hold's current at cv_eoc and the cell gets back without overshoot.
// Back within 20 min, no stall at a low current. This plant's polarization is fast; the field's slower rebuild and
// its overshoot are in mppt-sim cv-hold-regap/-recloud.
static void test_hold_reentry(bool gap) {
    BatteryCharger c; c.params = balParams(7200); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    c.balanceNow();
    Plant pl;
    pl.untilHold(c);
    float ih = 0;
    for (int s = 0; s < 600; ++s) pl.run(c, 1), ih += s >= 540 ? pl.ibat / 60 : 0;
    bool paused = false;
    if (gap) {
        pl.bms.cells = pl.bms.ibatOn = false;
        for (int s = 0; s < 280; ++s) pl.run(c, 1), paused |= c.termCond.stalePaused();
        pl.bms.cells = pl.bms.ibatOn = true;
    } else {
        pl.ipv[0] = 0.3f;
        pl.run(c, 300);
        pl.ipv[0] = 35.f;
    }
    const float low = pl.vcell();
    float imax = 0, vmax = 0;
    int back = -1;
    for (int s = 0; s < 1500; ++s) {
        pl.run(c, 1);
        vmax = std::max(vmax, pl.vcell());
        if (back < 0 && pl.vcell() >= 3.5f - 0.002f) back = s;
        if (back < 0 && s > 20) imax = std::max(imax, pl.ibat);
    }
    printf("  re-entry after %s: hold %.1f A, cell %.3f, back at cv_eoc after %d s, ibat <= %.1f A on the way, max %.3f\n",
           gap ? "a 280 s BMS gap" : "a 300 s cloud", ih, low, back, imax, vmax);
    CHECK(!gap || paused, "re-entry: the stale gap pauses the run");
    CHECK(low < 3.47f && c.termCond.cvHold() && !(bool) c.termCond, "re-entry: below the band (%.3f), in the hold", low);
    CHECK(imax <= ih + 1.f, "re-entry: ibat %.1f A above the hold's %.1f A", imax, ih);
    CHECK(back >= 0 && back < 1200 && vmax <= 3.5f + 0.005f, "re-entry: back after %d s, max %.3f", back, vmax);
}

// BMS frames stop mid-hold for gapS (11-23: 150-211 s gaps): the limit decays instead of freezing open loop,
// the expiry latch is unchanged, a short gap resumes from the decayed limit without overshoot. units: 1 or 2 on a bus.
static void test_hold_blind_decay(int units, int gapS) {
    BatteryCharger a, b; a.params = holdParams(); b.params = holdParams(); setWallClockUs(1'000'000ULL);
    a.termCond.reset(); b.termCond.reset();
    Plant pl;
    if (units == 2) pl.ipv[0] = pl.ipv[1] = 25.f;
    BatteryCharger *u[2] = {&a, &b};
    for (int k = 0; k < 3600 && !(a.termCond.cvHold() && (units == 1 || b.termCond.cvHold())); ++k) pl.run(u, units, 1);
    pl.run(u, units, 120);
    CHECK(a.termCond.cvHold() && !(bool) a.termCond, "blind %d/%d: in the hold", units, gapS);
    float lim0 = a.Iout_max(), ibat0 = pl.ibat;
    pl.bms.cells = pl.bms.ibatOn = false;
    pl.run(u, units, 18);
    CHECK(a.Iout_max() >= lim0 - 0.01f, "blind %d/%d: 18 s, limit kept %.2f -> %.2f A", units, gapS, lim0, a.Iout_max());
    float limMin = 99.f, ibatEnd = 0.f;
    int latchedAt = -1;
    for (int s = 18; s < gapS; ++s) {
        pl.run(u, units, 1);
        if (s == 100) ibatEnd = pl.ibat, limMin = a.Iout_max();
        if (latchedAt < 0 && (bool) a.termCond) latchedAt = s;
    }
    printf("  blind %d unit(s), %d s: ibat %.1f -> %.1f A, lim %.1f -> %.2f A at 100 s, latched at %d s\n", units, gapS,
           ibat0, ibatEnd, lim0, limMin, latchedAt);
    CHECK(limMin < 1.f && ibatEnd < 1.f * units, "blind %d/%d: decayed below 1 A by 100 s (%.2f A, ibat %.1f A)",
          units, gapS, limMin, ibatEnd);
    if (gapS > 180)
        CHECK(latchedAt < 0 && a.termCond.stalePaused(), "blind %d/%d: expiry pauses (latched at %d s)", units, gapS,
              latchedAt);
    else CHECK(latchedAt < 0 && a.termCond.cvHold(), "blind %d/%d: short gap, still in the hold", units, gapS);
    pl.bms.cells = pl.bms.ibatOn = true;
    float vmax = 0;
    int back = -1;
    for (int s = 0; s < 900; ++s) {
        pl.run(u, units, 1);
        vmax = std::max(vmax, pl.vcell());
        if (back < 0 && pl.vcell() >= 3.5f - 0.005f) back = s;
    }
    printf("  blind %d unit(s) resume: cell at cv_eoc after %d s, max %.3f, ilim %.1f A\n", units, back, vmax, a.Iout_max());
    CHECK(vmax <= 3.5f + 0.015f && back >= 0 && back < 600 && !(bool) a.termCond,
          "blind %d/%d: resumed from the decayed limit, max %.3f, back after %d s", units, gapS, vmax, back);
}

// outside the hold a BMS gap does not touch the output limit
static void test_bulk_blind_untouched() {
    BatteryCharger c; c.params = holdParams(); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    frames(c, 3.40f, 30.f, 10, true);
    for (int s = 0; s < 120; ++s) tick(c);
    CHECK(!c.termCond.cvHold() && c.Iout_max() >= 40.f - 1e-3f, "bulk, BMS gap 120 s: no limit (%.1f A)", c.Iout_max());
}

// a ceiling latch in the approach (before the hold) defers the run; the wait survives a restart (RTC)
static void test_bal_ceiling_approach_rtc() {
    ChargerRtc r{};
    BatteryCharger c; c.params = balParams(1800); setWallClockUs(1'000'000ULL);
    c.attachRtc(&r);
    c.termCond.reset();
    c.balanceNow();
    frames(c, 3.40f, 30.f, 10, true);
    frames(c, 3.48f, 30.f, 2, true);
    CHECK(!c.termCond.cvHold() && c.Iout_max() < 30.f, "approach: no hold, limit cut (%.1f A)", c.Iout_max());
    frames(c, 3.56f, 30.f, 2, true);
    CHECK((bool) c.termCond && c.balanceDeferWhy() && !strcmp(c.balanceDeferWhy(), "ceiling"),
          "ceiling in the approach: deferred");
    CHECK(r.ceilValid() && r.balCeilS < 30, "ceiling wait saved (%u s)", r.balCeilS);
    frames(c, 3.40f, 10.f, 900, true); // 1 h
    BatteryCharger d; d.params = balParams(1800);
    setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
    d.attachRtc(&r);
    d.termCond.reset();
    tick(d);
    CHECK(d.balanceDue() && d.balanceDeferWhy() && !strcmp(d.balanceDeferWhy(), "ceiling"), "restart: still deferred");
    setWallClockUs(loopWallClockUs_ + (30ULL * 86400ULL / 4 - 3600) * 1000000ULL);
    frames(d, 3.40f, 10.f, 10, true);
    CHECK(d.balanceDeferWhy() == nullptr, "restored wait ends at interval / 4 after the stop (%s)", d.balanceDeferWhy());
    frames(d, 3.56f, 10.f, 2, true);
    CHECK(d.balanceDeferWhy() != nullptr, "ceiling again: deferred");
    d.balanceNow();
    tick(d);
    CHECK(d.balanceDeferWhy() == nullptr && r.ceilValid() && r.balCeilS == UINT32_MAX, "balance now: cleared and saved");

    // a 40 B build (older) rewrote the balance part and left a stale ceiling tail: ignored
    ChargerRtc o = r;
    o.balCeilS = 10;
    o.balCeilSum = o.ceilChecksum();
    o.balInBandS += 1;
    o.balSum = o.balChecksum();
    BatteryCharger e; e.params = balParams(1800);
    e.attachRtc(&o);
    e.termCond.reset();
    frames(e, 3.40f, 10.f, 10, true);
    CHECK(e.balanceDeferWhy() == nullptr && e.balanceDue(), "stale ceiling tail ignored, balance part kept");
}

// 11-23 12:58: the BMS re-seeded its remaining charge to 0.9 x 245 Ah after a 69 s data gap; the
// deficit jumped 19.8 -> 56.3 Ah and released termination by DoD (threshold 42 Ah).
static void test_bms_charge_reseed_no_release() {
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    float q = 276.8f, scale = 0.f;
    auto bframe = [&](float vcell, float ibat) {
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        q += ibat * 4.f / 3600.f;
        c.batSt.coulombCounter.setBmsCharge(q + scale, wallClockTicks());
        c.batSt.setVcellHigh(vcell);
        c.batSt.updateBatCurrent(ibat);
        c.update(26.7f, 0.f, true);
    };
    c.termCond.reset();
    for (int i = 0; i < 20; ++i) bframe(c.params.cv_min + 0.10f, 0.f);
    CHECK((bool) c.termCond && c.batSt.coulombCounter.bmsSource(), "latched on the BMS charge");
    while (q > 257.02f) bframe(c.params.cv_min + 0.02f, -3.f);
    setWallClockUs(loopWallClockUs_ + 69'000'000ULL);
    q -= 3.f * 69.f / 3600.f;
    scale = 220.5f - q;
    for (int i = 0; i < 75; ++i) bframe(c.params.cv_min + 0.02f, -3.f);
    float d = c.batSt.coulombCounter.deficit();
    printf("  re-seed: deficit %.2f Ah, true %.2f Ah, terminated %d\n", d, 276.8f - q, (int) (bool) c.termCond);
    CHECK((bool) c.termCond, "no release due to DoD after the BMS re-seed");
    CHECK(std::fabs(d - (276.8f - q)) < 0.3f, "deficit follows the true charge (%.2f vs %.2f)", d, 276.8f - q);
}

// flat 11-24 11:19: after a reboot a load takes the PV current, ibat ~1 A puts the line at 3.36 V and the balance hold
// starts 140 mV below cv_eoc. The load goes: the hold must cut on reaching the approach band, not run in at 35 A.
// A low-ibat line below the tail band enters no hold; once the load goes, the approach cuts at the band.
static void test_bal_low_line_no_hold_cuts_at_band() {
    BatteryCharger c; c.params = balParams(7200); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    c.balanceNow();
    Plant pl;
    topOfCharge(pl.pack, -30.f); // ~12 % below the hold region: 25 A at 3.500 V
    pl.pack.y = 30.f; // charged at 30 A until the load came on: the polarization relaxes over minutes
    pl.iload = 34.f;
    int above = 0; // cell frames above the line, below the band
    uint32_t fr = c.batSt.vcell_high_t;
    for (int s = 0; s < 600 && !c.termCond.cvHold(); ++s) {
        pl.run(c, 1);
        if (fr == c.batSt.vcell_high_t) continue;
        fr = c.batSt.vcell_high_t;
        above += c.batSt.vcell_high > c.termCond.v_term()
                 && c.batSt.vcell_high < c.params.cv_eoc - c.params.cv_hold_band && pl.ibat < 3.f;
    }
    CHECK(above >= 4, "precondition: the low-ibat line crossed below the band (%d frames)", above);
    CHECK(!c.termCond.cvHold() && pl.vcell() < 3.40f, "low-ibat line: no hold at %.3f V, ibat %.1f A", pl.vcell(),
          pl.ibat);
    pl.iload = 0.f;
    float limAtBand = NAN, ibatAtBand = NAN, vmax = 0;
    for (int s = 0; s < 1800 && !(bool) c.termCond; ++s) {
        pl.run(c, 1);
        vmax = std::max(vmax, pl.vcell());
        if (std::isnan(limAtBand) && c.batSt.vcell_high >= 3.5f - 0.03f) limAtBand = c.Iout_max(), ibatAtBand = pl.ibat;
    }
    printf("  low line: %d cell frames above the line below the band, limit %.1f A at the approach band (ibat %.1f A), "
           "cell peak %.3f\n", above, limAtBand, ibatAtBand, vmax);
    CHECK(limAtBand < 20.f, "low line: cut at the band (limit %.1f A, ibat %.1f A)", limAtBand, ibatAtBand);
    CHECK(!(bool) c.termCond && c.balanceRunning() && vmax <= 3.5f + 0.015f,
          "low line: hold in the band, no ceiling, peak %.3f <= cv_eoc + 15 mV", vmax);
}

// look-ahead on the cell rise, 10 A, cell 3.460 -> 3.490 V in 10 mV steps: 12 s apart it brakes (0.83 mV/s); 60 s
// apart (lost frames, 0.17 mV/s) or republished every 12 s between the steps it keeps the plain law (10.47 A at 3.490 V:
// the limit rises 0.25 x 0.47 A = 0.117 A per ibat frame)
static void test_hold_rise_frame_spacing() {
    for (int mode = 0; mode < 3; ++mode) { // 0: 12 s, 1: 60 s, 2: republished every 12 s, a step every 60 s
        BatteryCharger c; c.params = balParams(7200); setWallClockUs(1'000'000ULL);
        c.termCond.reset();
        c.balanceNow();
        enterHold(c);
        const int per = mode == 1 ? 60 : 12, every = mode == 2 ? 5 : 1, frames = 3 * every + 1;
        float before = NAN;
        for (int s = 0, n = 0; n < frames || s % 4 != 1; ++s) { // ends one ibat frame after the last cell frame
            setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
            if (s % 4 == 0) c.batSt.updateBatCurrent(10.f);
            if (n < frames && s % per == 0) {
                if (n == frames - 1) before = c.Iout_max();
                c.batSt.setVcellHigh(3.46f + 0.01f * (float) (n++ / every));
            }
            c.update(28.f, 30.f, true); // iout 30 A: the headroom does not cap the limit
        }
        const float after = c.Iout_max();
        const float S = c.params.tail_c_rate * c.params.Cbat / (c.params.cv_eoc - c.params.cv_min);
        // mode 0 sees the 12 s rise: forecast error -0.020 V with K_DOWN -> -G*K_DOWN*0.020*S
        // modes 1/2 miss it: error +0.010 V with K_UP -> +G*K_UP*0.010*S
        const float expect = mode ? 0.25f * 0.5f * 0.010f * S : -0.25f * 1.5f * 0.020f * S;
        printf("  rise look-ahead, cell frames %d s apart%s: limit %.2f -> %.2f A at 3.490 V\n", per,
               mode == 2 ? " (republished)" : "", before, after);
        CHECK(c.termCond.cvHold(), "in hold (mode %d)", mode);
        CHECK(std::fabs((after - before) - expect) < 1e-3f, "mode %d: step %+.4f A != %+.4f A", mode, after - before,
              expect);
    }
}

// flat 11-24 11:19: 50 s after a restart (ibat peak reset), ibat ~1 A, the line at 3.360 V and a cell at 3.363 V
// entered a hold at ~80 % SoC. Hold mode and a due balance run enter no hold below the tail band; in the band a
// low-current line crossing still enters one, and with the hold off the line latches as before.
static void test_hold_no_entry_after_restart_low_line() {
    for (bool bal: {false, true}) {
        BatteryCharger c; c.params = bal ? balParams(7200) : holdParams(); setWallClockUs(1'000'000ULL);
        c.termCond.reset();
        if (bal) c.balanceNow();
        frames(c, 3.363f, 0.95f, 40, true);
        CHECK(!c.termCond.cvHold() && !(bool) c.termCond, "restart, 3.363 V @ 0.95 A (line %.3f): no hold (bal %d)",
              c.termCond.v_term(), bal);
        frames(c, 3.485f, 0.95f, 2, true);
        CHECK(c.termCond.cvHold() && !(bool) c.termCond, "in the tail band at 0.95 A: hold entered (bal %d)", bal);
    }
    BatteryCharger c; c.params = holdParams(0); setWallClockUs(1'000'000ULL);
    c.termCond.reset();
    frames(c, 3.363f, 0.95f, 40, true);
    CHECK((bool) c.termCond, "hold off: the line latches as before");
}

// 11-23: both units latched (13:29/13:33), the pack charged on and only fry latched again (14:14, cell ceiling); flat
// kept its 13:33 full point. With reseed, the BMS re-seeded its charge 227.26 -> 220.5 Ah in a 31 s gap in between
// (14:09). While terminated the full point follows the BMS charge up, so both converge on the same peak.
static void test_two_units_one_relatch(bool reseed) {
    ChargerRtc r{};
    BatteryCharger a, b; a.params = params(); b.params = params(); setWallClockUs(1'000'000ULL);
    a.params.Cbat = b.params.Cbat = 245.f;
    b.attachRtc(&r);
    float q = 225.8f, scale = 0.f;
    BatteryCharger *u[2] = {&a, &b};
    auto bframe = [&](float vcell, float ibat, uint32_t dtS = 4) {
        setWallClockUs(loopWallClockUs_ + dtS * 1'000'000ULL);
        q += ibat * (float) dtS / 3600.f;
        for (auto *c: u) {
            c->batSt.coulombCounter.setBmsCharge(q + scale, wallClockTicks());
            c->batSt.setVcellHigh(vcell);
            c->batSt.updateBatCurrent(ibat);
            c->update(26.7f, 0.f, true);
        }
    };
    const char *tag = reseed ? "relatch+reseed" : "relatch";
    a.termCond.reset(); b.termCond.reset();
    for (int i = 0; i < 20; ++i) bframe(a.params.cv_min + 0.10f, 0.1f);
    CHECK((bool) a.termCond && (bool) b.termCond && b.batSt.coulombCounter.bmsSource(), "%s: both latched", tag);
    float q0 = q;
    a.termCond.reset(); // fry charges on, flat stays latched
    while (q < q0 + 1.3f) bframe(a.params.cv_min - 0.01f, 20.f);
    if (reseed) {
        scale = 220.5f - (q + 20.f * 31.f / 3600.f);
        bframe(a.params.cv_min - 0.01f, 20.f, 31);
    }
    while (q < q0 + 2.4f) bframe(a.params.cv_min - 0.01f, 20.f);
    for (int i = 0; i < 20; ++i) bframe(a.params.cv_eoc + 0.02f, 0.1f);
    float peak = q + scale, da = a.batSt.coulombCounter.deficit(), db = b.batSt.coulombCounter.deficit();
    CHECK((bool) a.termCond && (bool) b.termCond, "%s: fry latched again", tag);
    CHECK(std::fabs(da - db) < 0.05f && std::fabs(db) < 0.05f, "%s: same deficit at the peak (%.2f / %.2f Ah)", tag, da, db);
    CHECK(std::isfinite(r.bmsRef) && std::fabs(r.bmsRef - peak) < 0.05f,
          "%s: raised ref saved in BMS scale (%.2f vs %.2f Ah)", tag, r.bmsRef, peak);
    BatteryCharger g; g.params = b.params;
    g.attachRtc(&r);
    CHECK(std::fabs(g.batSt.coulombCounter.bmsRef() - peak) < 0.05f, "%s: reboot keeps the raised ref (%.2f)", tag,
          g.batSt.coulombCounter.bmsRef());

    int relA = -1, relB = -1;
    float maxDiff = 0;
    for (int k = 0; k < 5000 && (relA < 0 || relB < 0); ++k) {
        bframe(a.params.cv_min - 0.02f, -10.f);
        maxDiff = fmaxf(maxDiff, std::fabs(a.batSt.coulombCounter.deficit() - b.batSt.coulombCounter.deficit()));
        if (relA < 0 && !(bool) a.termCond) relA = k;
        if (relB < 0 && !(bool) b.termCond) relB = k;
    }
    printf("  %s: release frames fry %d flat %d, max deficit diff %.2f Ah\n", tag, relA, relB, maxDiff);
    CHECK(relA >= 0 && relA == relB, "%s: release on the same cell frame (%d / %d)", tag, relA, relB);
    CHECK(maxDiff < 0.05f, "%s: same deficit while discharging (max diff %.2f Ah)", tag, maxDiff);

    float refA = a.batSt.coulombCounter.bmsRef(), refB = b.batSt.coulombCounter.bmsRef();
    float dA = a.batSt.coulombCounter.depth(), q1 = q;
    while (q < q1 + 5.f) bframe(a.params.cv_min - 0.01f, 20.f);
    CHECK(!(bool) a.termCond && !(bool) b.termCond && a.batSt.coulombCounter.bmsRef() == refA &&
          b.batSt.coulombCounter.bmsRef() == refB && a.batSt.coulombCounter.depth() >= dA,
          "%s: charging after the release keeps the ref and the depth", tag);
}

// BMS re-seed across reboots through BatteryCharger's RTC save: a re-seed 227.3 -> 220.5 absorbed on the first
// sample after a reboot, a reset before the next update() saved the ref, and a ChargerRtc from an older build.
static void test_reseed_rtc_pairing() {
    ChargerRtc r{};
    r.magic = ChargerRtc::MAGIC; r.fullAgeS = 1000; r.bmsRef = 230.f; r.sum = r.checksum();
    r.bmsOff = 0.f; r.offSum = r.offChecksum();
    CoulombCounter::Rtc q{227.3f, 0.f, 1'000'000'000ULL, 0};
    q.sum = q.checksum();
    auto boot = [&](BatteryCharger &c, ChargerRtc &cr, CoulombCounter::Rtc &cq) {
        c.params = params(); c.params.Cbat = 245.f; c.attachRtc(&cr, &cq);
    };
    auto charge = [&](BatteryCharger &c, float ah, uint64_t upUs, uint64_t rtcUs) {
        setWallClockUs(upUs);
        c.batSt.coulombCounter.setBmsCharge(ah, wallClockTicks(), rtcUs, 1.f);
        c.batSt.coulombCounter.sampleOnCellFrame(wallClockTicks());
        c.batSt.coulombCounter.updateDepth();
    };
    const float want = 230.f - 227.3f;
    BatteryCharger b; boot(b, r, q);
    charge(b, 220.5f, 20'000'000ULL, 1'020'000'000ULL);
    ChargerRtc stale = r; // reset before update() saves the ref
    CoulombCounter::Rtc q2 = q;
    b.update(26.4f, 0.f, false);
    BatteryCharger c; boot(c, stale, q2);
    charge(c, 220.5f, 10'000'000ULL, 1'032'000'000ULL);
    BatteryCharger e; boot(e, r, q);
    charge(e, 220.5f, 10'000'000ULL, 1'032'000'000ULL);
    printf("  re-seed during a reboot: %.2f, reset before the ref save %.2f, after it %.2f Ah (want %.2f)\n",
           b.batSt.coulombCounter.deficit(), c.batSt.coulombCounter.deficit(), e.batSt.coulombCounter.deficit(), want);
    CHECK(std::fabs(b.batSt.coulombCounter.deficit() - want) < 0.05f
          && std::fabs(c.batSt.coulombCounter.deficit() - want) < 0.05f
          && std::fabs(e.batSt.coulombCounter.deficit() - want) < 0.05f, "re-seed across reboots: deficit continuous");

    ChargerRtc o = stale; // an older build absorbed the re-seed itself and saved its raw ref, no offset
    o.bmsRef = 220.5f + want;
    o.sum = o.checksum();
    BatteryCharger d; boot(d, o, q2);
    charge(d, 220.5f, 10'000'000ULL, 1'040'000'000ULL);
    printf("  ChargerRtc from an older build: %.2f Ah (want %.2f)\n", d.batSt.coulombCounter.deficit(), want);
    CHECK(std::fabs(d.batSt.coulombCounter.deficit() - want) < 0.05f, "older build's ref: block dropped, raw scale");
}

// ---- vout_max=auto (battery.h PackDetect, BatChargerParams::load) ----
static ConfFile autoConf(float cvEoc = 3.65f, float cvFloat = 3.35f) {
    ConfFile m;
    m.set("vout_max", "auto");
    m.set("cv_eoc", std::to_string(cvEoc));
    m.set("cv_float", std::to_string(cvFloat));
    m.set("iout_max", "30");
    m.set("bat_c", "100");
    return m;
}

// n readings at a fixed voltage, idle, Vin 0 (night), no BMS
static uint8_t readings(PackDetect &d, float v, int n, float cvEoc = 3.65f, float vin = 0.f, bool idle = true,
                        float bmsHigh = NAN, float bmsV = NAN, float spread = NAN) {
    uint8_t r = 0;
    for (int i = 0; i < n && !r; ++i) r = d.step(v, vin, idle, cvEoc, 60.f, bmsHigh, bmsV, spread);
    return r;
}

static void test_auto_windows() {
    // windows at cv_eoc 3.65: [10, 15.04] [20, 30.08] [40, 60.15]
    const float in[][2] = {{10.f, 4}, {13.2f, 4}, {15.03f, 4}, {20.f, 8}, {26.4f, 8}, {30.07f, 8}, {40.f, 16}, {52.8f, 16},
                           {58.4f, 16}};
    for (auto &c: in) {
        PackDetect d;
        CHECK(readings(d, c[0], 2) == 0, "%.2f V: needs 3 readings", c[0]);
        CHECK(d.step(c[0], 0.f, true, 3.65f, 60.f, NAN, NAN, NAN) == (uint8_t) c[1], "%.2f V -> %d cells", c[0], (int) c[1]);
    }
    // gaps, 0 V, NaN, too high, below 4 cells
    for (float v: {0.f, 2.f, 9.9f, 15.1f, 17.f, 19.9f, 30.2f, 35.f, 39.9f, 60.3f, 75.f, NAN, INFINITY}) {
        PackDetect d;
        CHECK(readings(d, v, 20) == 0, "%.2f V must not detect", v);
        CHECK(d.why && strcmp(d.why, "settling") != 0, "%.2f V: a refusal reason (%s)", v, d.why);
    }
    // windows can't overlap or be empty across the accepted cv_eoc range, and load() enforces that range
    for (float e = 2.43f; e <= 4.85f; e += 0.01f) {
        CHECK(packWindowsOk(e), "cv_eoc %.2f accepted", e);
        CHECK(4 * e * (1 + kCellVMargin) < 8 * kCellVLow && 8 * e * (1 + kCellVMargin) < 16 * kCellVLow, "disjoint at %.2f", e);
    }
    CHECK(!packWindowsOk(4.86f) && !packWindowsOk(2.42f), "range ends");
    // monotonic: from deep in a gap toward 0 or toward +inf, never detected
    for (float v = 15.05f; v < 20.f; v += 0.05f) CHECK(packCells(v, 3.65f) == 0, "gap %.2f", v);
    for (float v = 60.16f; v < 200.f; v += 0.5f) CHECK(packCells(v, 3.65f) == 0, "high %.2f", v);
}

static void test_auto_settle_and_guards() {
    PackDetect d;
    CHECK(readings(d, 26.4f, 5, 3.65f, 0.f, false) == 0 && !strcmp(d.why, "converter switching"), "switching: no reading");
    CHECK(readings(d, 26.4f, 5, 3.65f, 26.f) == 0 && !strcmp(d.why, "Vin near Vout"), "Vin ~ Vout (HS conducting)");
    CHECK(readings(d, 26.4f, 5, 3.65f, NAN) == 0, "Vin NaN: no reading");
    CHECK(readings(d, 26.4f, 3, 3.65f, 70.f) == 8, "Vin well above Vout: ok");
    // a decaying output capacitor (no pack): 26.4 V falling 2 % per reading never settles
    PackDetect e;
    float v = 29.f;
    uint8_t r = 0;
    for (int i = 0; i < 30 && !r; ++i, v *= 0.98f) r = e.step(v, 0.f, true, 3.65f, 60.f, NAN, NAN, NAN);
    CHECK(r == 0, "decaying cap detected as %u cells", (unsigned) r);
    // a switching reading between restarts the streak
    PackDetect f;
    readings(f, 26.4f, 2);
    readings(f, 26.4f, 1, 3.65f, 0.f, false);
    CHECK(readings(f, 26.4f, 2) == 0 && readings(f, 26.4f, 1) == 8, "streak restarts after a switching reading");
    // board limit: a 16-cell pack on a 48 V output board
    PackDetect g;
    for (int i = 0; i < 5; ++i) r = g.step(52.f, 0.f, true, 3.65f, 48.f, NAN, NAN, NAN);
    CHECK(r == 0 && !strcmp(g.why, "pack above the board's output limit"), "16 cells above lv_max");
}

static void test_auto_bms() {
    PackDetect d;
    CHECK(readings(d, 26.4f, 3, 3.65f, 0.f, true, 3.31f, NAN, 0.02f) == 8, "8 cells, BMS 3.31 V high");
    PackDetect e; // a 15-cell pack reads inside the 16 window; the BMS pack voltage / highest cell says 15
    CHECK(readings(e, 49.5f, 10, 3.65f, 0.f, true, 3.31f, 49.6f, 0.02f) == 0 && !strcmp(e.why, "BMS cells disagree"),
          "15 cells vs 16 window: refused");
    PackDetect f; // Vout says 8 cells, BMS pack voltage says 16
    CHECK(readings(f, 26.4f, 10, 3.65f, 0.f, true, 3.30f, 52.8f, 0.01f) == 0, "BMS pack voltage mismatch");
    PackDetect g; // NaN highest cell = no BMS data: Vout alone
    CHECK(readings(g, 52.8f, 3, 3.65f, 0.f, true, NAN, 52.f, 0.01f) == 16, "stale BMS ignored");
    CHECK(bmsCellsAgree(16, 52.8f, 3.45f, 0.15f) && !bmsCellsAgree(16, 52.8f, 3.45f, NAN), "spread widens the bound");
}

static void test_auto_load() {
    BatChargerParams p;
    p.load(autoConf());
    CHECK(p.vbatAuto && p.awaitingDetect() && !p.haveVbatMax() && p.n_cells == 0, "auto: pending after load");
    p.setCells(8);
    CHECK(!p.awaitingDetect() && fabsf(p.Vbat_max - 29.2f) < 1e-4f && fabsf(p.Vbat_fallback - 26.8f) < 1e-4f &&
          p.n_cells == 8, "setCells(8): %.3f %.3f", p.Vbat_max, p.Vbat_fallback);
    p.Vbat_max = NAN; // the persistent-OV reset
    CHECK(p.awaitingDetect(), "OV reset re-arms detection");
    auto throws = [](const ConfFile &c) { try { BatChargerParams q; q.load(c); } catch (const std::exception &) { return true; } return false; };
    ConfFile m = autoConf();
    m.set("vout_max_fallback", "27");
    CHECK(throws(m), "auto + vout_max_fallback");
    CHECK(throws(autoConf(4.9f, 3.9f)), "cv_eoc 4.9: windows overlap");
    CHECK(throws(autoConf(2.4f, 2.3f)), "cv_eoc 2.4: empty window");
    ConfFile n = autoConf();
    n.set("vout_max", "Auto");
    CHECK(throws(n), "only 'auto'");
    ConfFile o;
    o.set("iout_max", "30");
    CHECK(throws(o), "missing vout_max still fails");
    BatChargerParams q;
    ConfFile x = autoConf();
    x.set("vout_max", "29");
    q.load(x);
    CHECK(!q.vbatAuto && q.n_cells == 7 && q.Vbat_max == 29.f && !q.awaitingDetect(), "explicit vout_max unchanged");
}

// the charger never runs before detection: a pending params set has no Vbat_max, so the start gate
// (MpptController::startBlockReason "bat-detect") and protectLf hold the converter off
static void test_auto_no_convert_before_detect() {
    BatChargerParams p;
    p.load(autoConf());
    PackDetect d;
    for (float v: {0.f, 17.f, 35.f, 70.f}) {
        for (int i = 0; i < 10; ++i)
            if (uint8_t n = d.step(v, 0.f, true, p.cv_eoc, 60.f, NAN, NAN, NAN)) p.setCells(n);
        CHECK(p.awaitingDetect() && !p.haveVbatMax(), "%.0f V: still pending", v);
    }
}

// re-detection: idle readings that leave the detected pack's band clear it (BatChargerParams::clearCells)
static bool leaves(PackDetect &d, float v, int n, uint8_t cells, bool idle = true, float cvEoc = 3.65f) {
    bool r = false;
    for (int i = 0; i < n && !r; ++i) r = d.left(v, idle, cells, cvEoc);
    return r;
}

static void test_auto_redetect() {
    BatChargerParams p;
    p.load(autoConf());
    PackDetect d;
    p.setCells(readings(d, 26.4f, 3));
    CHECK(p.n_cells == 8 && p.haveVbatMax(), "8 cells");
    // 8s -> 4s swap: 13.2 V for 3 idle readings, then detected as 4 cells
    CHECK(!leaves(d, 13.2f, 2, p.n_cells), "2 readings: still 8");
    CHECK(d.left(13.2f, true, p.n_cells, p.cv_eoc) && !strcmp(d.why, "below its band"), "3rd reading leaves");
    p.clearCells();
    CHECK(p.awaitingDetect() && p.n_cells == 0 && std::isnan(p.Vbat_fallback), "cleared");
    p.setCells(readings(d, 13.2f, 3));
    CHECK(p.n_cells == 4 && fabsf(p.Vbat_max - 14.6f) < 1e-4f, "re-detected as 4 cells: %u", (unsigned) p.n_cells);
    // 4s -> 16s while idle (above 2n * 2.5 V)
    CHECK(leaves(d, 52.f, 3, p.n_cells) && !strcmp(d.why, "above its band"), "4 -> 16 leaves");
    p.clearCells();
    p.setCells(readings(d, 52.f, 3));
    CHECK(p.n_cells == 16, "re-detected as 16");
    // pack removed: the output decays to 0, cleared, then nothing is detected
    CHECK(leaves(d, 3.f, 3, p.n_cells) && !strcmp(d.why, "pack removed"), "removed");
    p.clearCells();
    CHECK(readings(d, 0.f, 50) == 0 && p.awaitingDetect(), "no pack: stays pending (start gate closed)");
    CHECK(leaves(d, NAN, 3, 8), "NaN counts as outside");
}

static void test_auto_redetect_no_flap() {
    PackDetect d;
    // switching readings never count and restart the streak
    CHECK(!leaves(d, 10.f, 20, 8, false), "sag while switching ignored");
    CHECK(!leaves(d, 10.f, 2, 8) && !d.left(10.f, false, 8, 3.65f) && !leaves(d, 10.f, 2, 8), "switching restarts");
    // a brief idle sag (2 readings, < 6 s) and a deep-discharged pack (2.0..2.5 V/cell) stay detected
    PackDetect e;
    CHECK(!leaves(e, 15.f, 2, 8) && !e.left(25.f, true, 8, 3.65f) && !leaves(e, 15.f, 2, 8), "brief sag");
    for (float v: {16.1f, 17.f, 19.9f, 30.1f, 39.9f}) {
        PackDetect f;
        CHECK(!leaves(f, v, 30, 8), "%.1f V keeps 8 cells", v);
    }
    // the band holds the whole detection window: no detect/leave loop at the cv_eoc range ends
    for (float e2: {2.43f, 3.65f, 4.2f, 4.85f})
        for (uint8_t n: {4, 8, 16}) {
            PackDetect g;
            CHECK(!leaves(g, n * kCellVLow, 5, n, true, e2) && !leaves(g, n * e2 * (1 + kCellVMargin), 5, n, true, e2),
                  "window edges of %u cells stay (cv_eoc %.2f)", (unsigned) n, e2);
        }
    // the band edges: no 4/8/16 pack of another count sits inside, at cv_eoc 3.65 and 4.2 (NMC)
    for (float e2: {3.65f, 4.2f, 4.85f}) {
        for (uint8_t n: {8, 16}) {
            PackDetect g;
            CHECK(leaves(g, n / 2 * e2 * (1 + kCellVMargin), 3, n, true, e2), "full %u-cell pack leaves %u (%.2f)",
                  (unsigned) (n / 2), (unsigned) n, e2);
        }
        for (uint8_t n: {4, 8}) {
            PackDetect g;
            CHECK(leaves(g, 2 * n * kCellVLow, 3, n, true, e2), "empty %u-cell pack leaves %u", (unsigned) (2 * n), (unsigned) n);
        }
    }
}

// explicit vout_max: never re-detected (MpptController::batDetectLf returns on !vbatAuto); clearCells is auto-only
static void test_explicit_no_redetect() {
    BatChargerParams p;
    ConfFile x = autoConf();
    x.set("vout_max", "29");
    p.load(x);
    CHECK(!p.vbatAuto && !p.awaitingDetect(), "explicit: no detection state");
}


// ---- reboot after a full charge (fry/flat 11-27 12:15) ----
// One unit with its ChargerRtc and BMS-charge Rtc, the BMS charge, cell and ibat every 4 s. A soft reset keeps both
// blocks and the RTC clock; the uptime clock restarts.
struct RebootUnit {
    ChargerRtc r{};
    CoulombCounter::Rtc q{};
    float ah = 240.f; // BMS remaining charge [Ah]
    uint64_t rtcUs = 1'000'000'000ULL;
    bool bmsCharge = true, ibatOn = true;
    uint32_t holdS = 0; // cv_hold_max_s from the next boot
    std::optional<BatteryCharger> c;

    void boot(bool soft = true, uint64_t gapUs = 6'000'000ULL) {
        if (!soft) r = {}, q = {};
        rtcUs += gapUs + 1'000'000ULL;
        g_hostRtcUs = rtcUs;
        setWallClockUs(1'000'000ULL);
        c.emplace();
        c->params = params();
        c->params.Cbat = 245.f;
        c->params.cv_hold_max_s = holdS;
        c->attachRtc(&r, &q);
        ConfFile m;
        m.set("cell_voltages_max_topic", "bms");
        c->beginMqtt(m);
    }
    void idle(int sec, bool auth) {
        for (int i = 0; i < sec; ++i) {
            setWallClockUs(loopWallClockUs_ + 1'000'000ULL), rtcUs += 1'000'000ULL, g_hostRtcUs = rtcUs;
            c->update(26.9f, 0.f, auth);
        }
    }
    void frame(float vcell, float ibat, bool auth) {
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL), rtcUs += 4'000'000ULL, g_hostRtcUs = rtcUs;
        ah += ibat * 4.f / 3600.f;
        if (bmsCharge) c->batSt.coulombCounter.setBmsCharge(ah, wallClockTicks(), rtcUs, 1.f);
        c->batSt.setVcellHigh(vcell);
        if (ibatOn) c->batSt.updateBatCurrent(ibat);
        c->update(26.9f, 0.f, auth);
    }
    // bulk at 22 A to the line, latch, 2 min terminated float
    void chargeFull() {
        boot(false);
        for (int i = 0; i < 15; ++i) frame(3.45f, 22.f, true);
        for (int i = 0; i < 6 && !(bool) c->termCond; ++i) frame(3.505f, 10.f, true);
        for (int i = 0; i < 30; ++i) frame(3.48f - 0.0005f * i, 0.3f, false);
    }
    // soft reset, 2 s without BMS data, one relaxed cell frame: terminated?
    bool rebootRestores(uint64_t gapUs = 6'000'000ULL) {
        boot(true, gapUs);
        idle(2, false);
        frame(3.461f, 0.4f, false);
        return (bool) c->termCond;
    }
};

// after the reboot, the cell relaxed to 3.461 V: a cap above 27 V charges at 22 A (the cell rises 3 mV per frame, as
// in the field: 3.461 -> 3.524 V in a minute). Returns the highest Vout_max().
static float afterReboot(RebootUnit &u, bool auth, int n = 40) {
    float hi = 0, v = 3.461f;
    u.idle(2, auth);
    hi = std::max(hi, u.c->Vout_max());
    bool hold = false;
    for (int i = 0; i < n; ++i) {
        const bool chg = u.c->Vout_max() > 27.f;
        v = chg ? std::min(v + 0.003f, 3.53f) : 3.461f;
        u.frame(v, chg ? 22.f : 0.4f, auth);
        hi = std::max(hi, u.c->Vout_max());
        hold |= u.c->termCond.cvHold();
        if (i == 0) CHECK((bool) u.c->termCond, "restored on the first cell frame");
    }
    CHECK(!hold, "no cv hold after the reboot (cell peak %.3f)", v);
    return hi;
}

static void test_reboot_after_full_resumes_float(bool auth) {
    RebootUnit u;
    u.chargeFull();
    CHECK((bool) u.c->termCond && u.r.terminated(), "precondition: terminated and saved");
    u.holdS = 5400; // fry/flat: hold mode
    u.boot();
    const float hi = afterReboot(u, auth);
    printf("  reboot 2 min after full (%s): terminated %d, Vout_max max %.3f\n", auth ? "authority" : "sibling",
           (int) (bool) u.c->termCond, hi);
    CHECK((bool) u.c->termCond && u.c->terminationDecided(), "still terminated after 40 frames, decided");
    CHECK(hi <= 26.8f + 0.01f, "Vout cap stays at float, max %.3f", hi);
}

// a discharge after the full counts across the reboot: 25 Ah before, the rest after; release at recharge_dod
static void test_reboot_dod_counts_from_full() {
    RebootUnit u;
    u.chargeFull();
    const float full = u.ah, dod = u.c->params.recharge_dod * 245.f;
    while (u.ah > full - 25.f) u.frame(3.33f, -60.f, false);
    CHECK((bool) u.c->termCond, "precondition: 25 Ah < %.1f Ah, still terminated", dod);
    u.boot();
    u.frame(3.33f, -60.f, false);
    CHECK((bool) u.c->termCond, "restored");
    float relAt = NAN;
    for (int i = 0; i < 400 && std::isnan(relAt); ++i) {
        u.frame(3.33f, -60.f, false);
        if (!(bool) u.c->termCond) relAt = full - u.ah;
    }
    printf("  DoD across the reboot: released at %.1f Ah (recharge_dod %.1f Ah)\n", relAt, dod);
    CHECK(relAt > dod - 0.5f && relAt < dod + 1.f, "released at the DoD since the full, at %.1f Ah", relAt);
}

static void test_reboot_without_latch_rebulks() {
    // released (cell below the floor) and charging again: not restored
    RebootUnit a;
    a.chargeFull();
    for (int i = 0; i < 6; ++i) a.frame(3.28f, -5.f, false);
    CHECK(!(bool) a.c->termCond, "precondition: released on the voltage floor");
    for (int i = 0; i < 10; ++i) a.frame(3.40f, 20.f, true);
    CHECK(!a.rebootRestores(), "released before the reset: not restored");

    // terminated, but a full charge is due (full_charge_interval)
    RebootUnit b;
    b.chargeFull();
    setWallClockUs(loopWallClockUs_ + (uint64_t) b.c->params.full_charge_interval_s * 1000000ULL);
    b.c->update(26.9f, 0.f, false);
    CHECK((bool) b.c->termCond, "precondition: terminated, full %u s ago", b.c->fullAgeS());
    CHECK(!b.rebootRestores(), "full older than full_charge_interval: not restored");

    // power-on: as before
    RebootUnit p;
    p.chargeFull();
    p.boot(false);
    p.idle(2, false);
    for (int i = 0; i < 3; ++i) p.frame(3.461f, 0.4f, false);
    CHECK(!(bool) p.c->termCond, "power-on: not restored");
    CHECK(std::fabs(p.c->Vout_max() - 29.f) < 0.02f, "power-on, no authority: Vbat_max as before, %.3f", p.c->Vout_max());

    // no BMS charge: the DoD since the full is unknown after the reset
    RebootUnit n;
    n.bmsCharge = false;
    n.chargeFull();
    CHECK((bool) n.c->termCond, "precondition: terminated without a BMS charge");
    CHECK(!n.rebootRestores(), "no BMS ref: not restored");
}

static void test_reboot_rtc_guards() {
    RebootUnit u;
    u.chargeFull();
    const ChargerRtc saved = u.r;
    const CoulombCounter::Rtc savedQ = u.q;
    const uint64_t rtc0 = u.rtcUs;
    auto again = [&]() { u.r = saved, u.q = savedQ, u.rtcUs = rtc0; };
    CHECK(u.rebootRestores(), "control: restored");
    again();
    // a 56 B build saved last: its sum moved on, the tag is stale
    u.r.fullAgeS += 5;
    u.r.sum = u.r.checksum();
    u.r.offSum = u.r.offChecksum();
    CHECK(!u.rebootRestores(), "stale tag (older build): not restored");
    again();
    u.r.termSum ^= 1;
    CHECK(!u.rebootRestores(), "corrupt tag: not restored");
    again();
    u.r.holiday = 7;
    CHECK(!u.rebootRestores(), "invalid block: not restored");
    again();
    u.q.sum ^= 1;
    CHECK(!u.rebootRestores(), "counter block lost (not a soft reset): not restored");

    // downtime: the RTC gap counts into the age
    again();
    CHECK(!u.rebootRestores(8ULL * 86400ULL * 1000000ULL), "8 d RTC gap: not restored");
    again();
    u.rtcUs = 1'000'000ULL;
    CHECK(!u.rebootRestores(), "RTC clock restarted: not restored");
    {
        RebootUnit w;
        w.chargeFull();
        setWallClockUs(loopWallClockUs_ + (uint64_t) (w.c->params.full_charge_interval_s - 180) * 1000000ULL);
        w.frame(3.461f, 0.4f, false);
        const ChargerRtc r1 = w.r;
        const CoulombCounter::Rtc q1 = w.q;
        const uint64_t t1 = w.rtcUs;
        CHECK(w.rebootRestores(), "control: full due in ~3 min, short reset: restored");
        w.r = r1, w.q = q1, w.rtcUs = t1;
        CHECK(!w.rebootRestores(300ULL * 1000000ULL), "full due in ~3 min, 5 min downtime: not restored");
    }

    // the downtime stays in the age: full due in 180 s, 120 s down, 41 s up, 60 s down: overdue at the first frame
    {
        RebootUnit w;
        w.chargeFull();
        setWallClockUs(loopWallClockUs_ + (uint64_t) (w.c->params.full_charge_interval_s - 300) * 1000000ULL);
        w.frame(3.461f, 0.4f, false);
        CHECK(w.rebootRestores(120ULL * 1000000ULL), "full due in ~3 min, 2 min downtime: restored");
        for (int i = 0; i < 9; ++i) w.frame(3.461f, 0.4f, false);
        const bool again2 = w.rebootRestores(60ULL * 1000000ULL);
        printf("  two resets near the interval: age %u s (interval %u), restored %d\n", w.c->fullAgeS(),
               w.c->params.full_charge_interval_s, (int) again2);
        CHECK(!again2, "second reset: downtime of both resets counted, not restored");
    }
    // a BMS charge 100 s old at the reset is not counted twice: full due in 50 s at the save, 6 s down
    {
        RebootUnit w;
        w.chargeFull();
        setWallClockUs(loopWallClockUs_ + (uint64_t) (w.c->params.full_charge_interval_s - 270) * 1000000ULL);
        w.bmsCharge = false;
        for (int i = 0; i < 25; ++i) w.frame(3.461f, 0.4f, false);
        w.bmsCharge = true;
        const uint32_t left = w.c->params.full_charge_interval_s - w.c->fullAgeS();
        const bool ok = w.rebootRestores();
        printf("  stale BMS charge at the reset: %u s left at the save, restored %d\n", left, (int) ok);
        CHECK(ok && left > 20, "BMS charge 100 s old, full not yet due: restored");
    }

    // a second reset before the first cell frame keeps the tag
    again();
    u.boot();
    u.idle(3, false);
    CHECK(u.r.terminated() && !(bool) u.c->termCond, "pending: tag kept before the first cell frame");
    CHECK(u.rebootRestores(), "second reset before the first cell frame: restored");

    // the BMS silent after the reset: no latch (no full without data), the kept tag holds the converter off
    again();
    u.boot();
    float hi = 0;
    for (int i = 0; i < 300; ++i) {
        u.idle(1, i % 2);
        hi = std::max(hi, u.c->Vout_max());
    }
    CHECK(!(bool) u.c->termCond, "no BMS frames: not terminated");
    CHECK(u.c->staleFull() && u.c->chargeHold() && u.c->fullHoldsOff(), "no BMS frames: stale-full hold-off");
    CHECK(hi <= 26.8f + 0.01f, "no BMS frames: float cap, max %.3f", hi);
}

// a restored latch is released when its release rules cannot run: no live BMS charge, no ibat from boot, stale ibat
// a hot pack (above bat_temp_derate) holds float once terminated; before termination the derated current hold runs
static void test_hot_terminated_stays_float() {
    for (bool auth: {true, false}) {
        RebootUnit u;
        u.chargeFull();
        float hi = 0;
        for (int i = 0; i < 150; ++i) {
            u.c->batSt.setTemp(0, 50.f);
            u.frame(3.40f, 0.3f, auth);
            hi = std::max(hi, u.c->Vout_max());
        }
        printf("  50 C, terminated (%s): Vout_max max %.3f\n", auth ? "authority" : "sibling", hi);
        CHECK((bool) u.c->termCond, "50 C: still terminated");
        CHECK(hi <= 26.8f + 0.01f, "50 C terminated (%s): float cap, max %.3f", auth ? "authority" : "sibling", hi);
    }
    // not terminated: the follower holds ibat at the derated 20 A (40 A at 50 C of 45..55): 30 A pulls the pin down
    RebootUnit h;
    h.boot(false);
    float lo = 99;
    for (int i = 0; i < 60; ++i) {
        h.c->batSt.setTemp(0, 50.f);
        h.frame(3.35f, 30.f, true);
        if (i > 20) lo = std::min(lo, h.c->Vout_max());
    }
    float lo2 = lo;
    for (int i = 0; i < 60; ++i) {
        h.c->batSt.setTemp(0, 50.f);
        h.frame(3.35f, 10.f, true);
    }
    printf("  50 C, charging: Vout_max %.3f at 30 A, %.3f after 10 A\n", lo2, h.c->Vout_max());
    CHECK(!(bool) h.c->termCond, "precondition: not terminated");
    CHECK(lo2 < 26.9f - 0.1f, "50 C charging, 30 A > 20 A: hold pulls the pin down, %.3f", lo2);
    CHECK(h.c->Vout_max() > lo2 + 0.1f, "50 C charging, 10 A < 20 A: hold raises the pin, %.3f", h.c->Vout_max());
    // latching from the hot hold: float from then on
    for (int i = 0; i < 6 && !(bool) h.c->termCond; ++i) h.c->batSt.setTemp(0, 50.f), h.frame(3.505f, 10.f, true);
    CHECK((bool) h.c->termCond, "precondition: latched while hot");
    float hi = 0;
    for (int i = 0; i < 100; ++i) {
        h.c->batSt.setTemp(0, 50.f);
        h.frame(3.40f, 0.3f, true);
        hi = std::max(hi, h.c->Vout_max());
    }
    CHECK((bool) h.c->termCond && hi <= 26.8f + 0.01f, "latched from the hot hold: float cap, max %.3f", hi);
}

// a restored latch with fresh cell data keeps the converter off (mppt.update() stops it): level, not an event; a fresh
// latch and stale cell data do not
static void test_reboot_restored_full_level() {
    RebootUnit u;
    u.chargeFull();
    CHECK(!u.c->restoredFull(), "fresh latch: not a restored one");
    u.boot();
    u.idle(2, false);
    CHECK(u.c->restorePending() && !u.c->restoredFull(), "pending: not yet");
    u.frame(3.461f, 0.4f, false);
    CHECK((bool) u.c->termCond && u.c->restoredFull(), "restored");
    for (int i = 0; i < 5; ++i) u.frame(3.461f, 0.4f, true);
    CHECK(u.c->restoredFull(), "still restored on later frames");
    u.idle(200, false); // cell data stale: the start gate no longer holds, nor does this
    CHECK(!u.c->restoredFull(), "stale cell data: not held");
}

// the slow-clock period is calibrated each boot: a ±100 ppm change must neither drop nor age a kept latch, and near
// the interval the restore must follow the true age (30 d of RTC history before the full)
static void test_reboot_rtc_calibration() {
    constexpr uint64_t HIST = 30ULL * 86400ULL * 1000000ULL;
    for (float ppm: {-100.f, 0.f, 100.f}) {
        RebootUnit u;
        u.rtcUs = HIST;
        u.chargeFull();
        const uint32_t age0 = u.c->fullAgeS();
        g_hostRtcTickUs = 1.f + ppm * 1e-6f;
        const bool ok = u.rebootRestores();
        const uint32_t age1 = u.c->fullAgeS();
        g_hostRtcTickUs = 1.f;
        printf("  period %+.0f ppm, 7 s reset: restored %d, age %u -> %u s\n", ppm, (int) ok, age0, age1);
        CHECK(ok, "%+.0f ppm: restored", ppm);
        CHECK(age1 <= age0 + 7 + 4 + 12, "%+.0f ppm: age %u -> %u s, not inflated", ppm, age0, age1);
    }
    for (float ppm: {-100.f, 0.f, 100.f}) {
        bool refused = false;
        for (uint32_t downS: {30u, 60u, 90u, 300u, 360u, 400u, 1000u}) {
            RebootUnit w;
            w.rtcUs = HIST;
            w.chargeFull();
            setWallClockUs(loopWallClockUs_ + (uint64_t) (w.c->params.full_charge_interval_s - 220) * 1000000ULL);
            w.frame(3.461f, 0.4f, false); // saved ~100 s before the interval
            const uint32_t left = w.c->params.full_charge_interval_s - w.c->fullAgeS();
            g_hostRtcTickUs = 1.f + ppm * 1e-6f;
            const bool ok = w.rebootRestores((uint64_t) downS * 1000000ULL);
            g_hostRtcTickUs = 1.f;
            const bool young = downS + 1 + 2 + 4 < left; // true age at the first frame below the interval
            printf("  %+.0f ppm, %u s left, %u s down: restored %d\n", ppm, left, downS, (int) ok);
            CHECK(!ok || young, "%+.0f ppm, %u s down: true age past the interval, not restored", ppm, downS);
            CHECK(!(ok && refused), "%+.0f ppm, %u s down: monotonic in the downtime", ppm, downS);
            CHECK(ok || downS > 30, "%+.0f ppm, %u s down: restored well inside the interval", ppm, downS);
            refused |= !ok;
        }
    }
}

static void test_reboot_unevaluable_releases() {
    // cells and ibat fresh, the BMS charge silent: the DoD since the full is unknown, released after the warm-up
    RebootUnit v;
    v.chargeFull();
    v.holdS = 5400;
    v.bmsCharge = false;
    CHECK(v.rebootRestores(), "restored on the first cell frame");
    for (int i = 0; i < 45; ++i) v.frame(3.461f, 0.4f, false);
    CHECK(!(bool) v.c->termCond, "BMS charge n/a: restored latch released");

    // no ibat from boot, cells below the floor and 40 Ah out: released within ~120 s of the restore
    RebootUnit n;
    n.chargeFull();
    n.holdS = 5400;
    n.ibatOn = false;
    CHECK(n.rebootRestores(), "no ibat: restored on the first cell frame");
    int f = 0;
    for (; f < 400 && (bool) n.c->termCond; ++f) n.frame(3.28f, -36.f, false);
    printf("  no ibat after the reset: released after %d frames (%d s)\n", f, 4 * f);
    CHECK(!(bool) n.c->termCond && f <= 32, "no ibat: restored latch released (%d frames)", f);

    // ibat warm, then stale: released once ibat expires
    RebootUnit s;
    s.chargeFull();
    s.holdS = 5400;
    CHECK(s.rebootRestores(), "restored");
    for (int i = 0; i < 20; ++i) s.frame(3.461f, 0.4f, false);
    CHECK((bool) s.c->termCond, "warm ibat: still terminated");
    s.ibatOn = false;
    f = 0;
    for (; f < 400 && (bool) s.c->termCond; ++f) s.frame(3.30f, -36.f, false);
    printf("  stale ibat after the restore: released after %d frames (%d s)\n", f, 4 * f);
    CHECK(!(bool) s.c->termCond && f <= 50, "stale ibat: restored latch released (%d frames)", f);
}

struct CoulombCounterTest {
    static void setBreaks(CoulombCounter &c, uint16_t v) { c._breaks.store(v); }
};

// the restored latch released for stale data while a break is being published (odd count) still holds off
static void test_stale_full_restore_mid_publish() {
    BatteryCharger c;
    c.params = params(), c.params.Cbat = 245, c.params.recharge_dod = .15f;
    c.beginBms(true, false);
    c.batSt.vcell_high = 3.34f; // below cv_eoc - 50 mV: only the dropped latch can hold off
    setWallClockUs(2000000000ULL);
    CoulombCounterTest::setBreaks(c.batSt.coulombCounter, 3);
    c._updateStaleFull(26.8f, 2.f, false, true);
    CoulombCounterTest::setBreaks(c.batSt.coulombCounter, 4);
    setWallClockUs(loopWallClockUs_ + 1000000ULL);
    c._updateStaleFull(26.8f, 2.f, false, false);
    CHECK(c.staleFull(), "a dropped latch during a break publish holds off");
}

// a DoD release re-holds once the last pack-current frame is 25 s old, not at the 180 s ibat expiry
static void test_stale_full_live_gap() {
    BatteryCharger c;
    c.params = params(), c.params.Cbat = 245, c.params.recharge_dod = .001f;
    c.beginBms(true, false);
    c.batSt.vcell_high = 3.49f;
    setWallClockUs(1000000000ULL);
    for (int k = 0; k < 40; k++) setWallClockUs(loopWallClockUs_ + 4000000ULL), c.bmsIbat(-20), c._updateStaleFull(28, 0, false);
    CHECK(!c.staleFull(), "DoD release after 0.25 Ah discharged");
    setWallClockUs(loopWallClockUs_ + 26000000ULL);
    c._updateStaleFull(28, 40, false);
    CHECK(c.staleFull(), "held off again 26 s after the last ibat frame");
}

// a late cell frame halves the output current once; a pin release inside the late window keeps that cap
static void test_late_cap_release_keeps_ilim() {
    BatteryCharger c; c.params = params(); setWallClockUs(1'000'000ULL);
    c.beginBms(true, false);
    c.termCond.reset();
    for (int i = 0; i < 40; ++i) {
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        c.batSt.setVcellHigh(3.38f);
        c.batSt.updateBatCurrent(20.f);
        c.update(27.3f, 20.f, true);
    }
    float cap = NAN;
    for (int t = 1; t <= 100; ++t) {
        setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
        if (t == 60 || t == 80) c.releaseVoutPinning("test");
        c.update(27.3f, std::min(20.f, c.Iout_max()), true);
        if (t == 50) cap = c.Iout_max();
    }
    CHECK(std::fabs(cap - 10.f) < 0.01f, "late frame: half the current, got %.2f A", cap);
    CHECK(std::fabs(c.Iout_max() - cap) < 0.01f, "after two releases: cap %.2f A kept, got %.2f A", cap, c.Iout_max());
}

// above the partial/holiday ceiling the hold targets 0 A (no -1 A daytime drain); below it, up to +1 A refills
static void test_partial_hold_no_above_ceiling_drain() {
    ChargerRtc r{};
    BatteryCharger c;
    c.params = params();
    c.params.Cbat = 245.f;
    c.params.holiday_charge = 0.6f;
    c.params.holiday_ibat = 7.f;
    c.params.holiday_band = 0.1f;
    setWallClockUs(1'000'000ULL);
    r.magic = ChargerRtc::MAGIC, r.fullAgeS = 3600, r.bmsRef = 245.f, r.override_ = 1, r.sum = r.checksum();
    r.bmsOff = 0.f, r.offSum = r.offChecksum();
    c.attachRtc(&r);
    c.beginBms(true, false);
    c.termCond.reset();
    auto tick = [&](float vcell, float ibat, float vout, float iout, float bmsAh = 243.7f) {
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        if (std::isfinite(bmsAh)) c.bmsCharge(bmsAh);
        c.bmsVcellHigh(vcell);
        c.bmsIbat(ibat);
        c.update(vout, iout, true);
    };
    for (int i = 0; i < 10; ++i) tick(3.338f, -0.83f, 26.81f, 6.7f, 243.7f); // 1.3 Ah since full, 96.7 Ah above 98 Ah
    CHECK(c.partialHold(), "partial hold engaged above the holiday ceiling");
    const float pin0 = c.Vout_max();
    // old -1 A target held [-1.2, -0.8] A; 0 A target steps up to cover the load
    for (int i = 0; i < 10; ++i) tick(3.338f, -0.83f, 26.81f, 6.7f);
    CHECK(c.Vout_max() > pin0 + 0.02f, "-0.83 A raises vpack_pin (%.3f -> %.3f V)", pin0, c.Vout_max());
    for (int i = 0; i < 12; ++i) tick(3.338f, -0.15f, 26.84f, 7.4f);
    const float pinZero = c.Vout_max();
    for (int i = 0; i < 12; ++i) tick(3.338f, 0.15f, 26.84f, 7.7f);
    CHECK(std::fabs(c.Vout_max() - pinZero) < 1e-4f, "0 A deadband holds [-0.2, +0.2] A above ceiling");
    for (int i = 0; i < 12; ++i) tick(3.338f, 0.5f, 26.85f, 8.0f);
    CHECK(c.Vout_max() < pinZero - 0.005f, "+0.5 A lowers vpack_pin above ceiling");

    // Discharge smoothly to 10 Ah below the 98 Ah ceiling (bmsCharge 137 Ah -> deficit 108 Ah): target caps at +1.0 A
    float ah = 243.7f;
    while (ah > 137.f) {
        ah = std::max(137.f, ah - 0.2f); // 45 A equivalent over 16 s: real discharge, not a BMS re-seed
        for (int j = 0; j < 4; ++j) tick(3.31f, -45.f, 26.5f, 0.f, j == 0 ? ah : NAN);
    }
    CHECK(c.partialHold(), "partial hold stays engaged 10 Ah below ceiling");
    // Drop vpack_pin below Vbat_max, settle EWMA, then test exact +1.0 A +/- 0.2 A boundaries ([+0.80, +1.20] A)
    for (int i = 0; i < 20; ++i) tick(3.31f, 5.f, 26.6f, 12.f, 137.f);
    for (int i = 0; i < 60; ++i) tick(3.31f, 0.78f, 26.6f, 8.28f, 137.f);
    const float pinLoOut = c.Vout_max();
    for (int i = 0; i < 5; ++i) tick(3.31f, 0.78f, 26.6f, 8.28f, 137.f);
    CHECK(c.Vout_max() > pinLoOut + 0.003f, "+0.78 A (< +0.80 A) steps vpack_pin up");
    for (int i = 0; i < 60; ++i) tick(3.31f, 0.80f, 26.65f, 8.3f, 137.f);
    const float pinLoIn = c.Vout_max();
    for (int i = 0; i < 10; ++i) tick(3.31f, 0.80f, 26.65f, 8.3f, 137.f);
    CHECK(std::fabs(c.Vout_max() - pinLoIn) < 1e-4f, "+0.80 A sits inside [+0.80, +1.20] A deadband");
    for (int i = 0; i < 60; ++i) tick(3.31f, 1.20f, 26.65f, 8.7f, 137.f);
    const float pinHiIn = c.Vout_max();
    for (int i = 0; i < 10; ++i) tick(3.31f, 1.20f, 26.65f, 8.7f, 137.f);
    CHECK(std::fabs(c.Vout_max() - pinHiIn) < 1e-4f, "+1.20 A sits inside [+0.80, +1.20] A deadband");
    for (int i = 0; i < 60; ++i) tick(3.31f, 1.22f, 26.65f, 8.72f, 137.f);
    const float pinHiOut = c.Vout_max();
    for (int i = 0; i < 5; ++i) tick(3.31f, 1.22f, 26.65f, 8.72f, 137.f);
    CHECK(c.Vout_max() < pinHiOut - 0.003f, "+1.22 A (> +1.20 A) steps vpack_pin down");

    // Constant raw -0.20 A settled from -0.50 A must neither move vpack_pin nor accumulate holiday discharge
    {
        ChargerRtc r2{};
        BatteryCharger h;
        h.params = c.params;
        setWallClockUs(1'000'000ULL);
        r2.magic = ChargerRtc::MAGIC, r2.fullAgeS = 3600, r2.bmsRef = 245.f, r2.override_ = 1, r2.sum = r2.checksum();
        r2.bmsOff = 0.f, r2.offSum = r2.offChecksum();
        h.attachRtc(&r2);
        h.beginBms(true, false);
        h.termCond.reset();
        auto htick = [&](float ib) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            h.bmsCharge(243.f);
            h.bmsVcellHigh(3.33f);
            h.bmsIbat(ib);
            h.update(26.7f, 7.f, true);
        };
        for (int i = 0; i < 20; ++i) htick(-0.5f);
        for (int i = 0; i < 120; ++i) htick(-0.2f);
        const float dis0 = h.holidayDischargeH(), p0 = h.Vout_max();
        for (int i = 0; i < 900; ++i) htick(-0.2f);
        CHECK(std::fabs(h.holidayDischargeH() - dis0) < 1e-5f && std::fabs(h.Vout_max() - p0) < 1e-4f,
              "constant -0.2 A from -0.5 A: 0 h discharge (got %.4f) and 0 V pin drift (%.4f -> %.4f)",
              h.holidayDischargeH() - dis0, p0, h.Vout_max());
        for (int i = 0; i < 120; ++i) htick(-0.21f);
        CHECK(h.holidayDischargeH() > dis0 + 0.05f && h.Vout_max() > p0 + 0.01f,
              "-0.21 A counts as discharge and raises vpack_pin");
    }

    // Enabling partial hold between 12 s cell frames in CV HOLD cuts ilim on the next 4 s ibat frame (no stale _cvIbat)
    {
        ChargerRtc r3{};
        BatteryCharger cv;
        cv.params = c.params;
        cv.params.cv_hold_max_s = 5400;
        setWallClockUs(1'000'000ULL);
        r3.magic = ChargerRtc::MAGIC, r3.fullAgeS = 3600, r3.bmsRef = 245.f, r3.override_ = 2, r3.sum = r3.checksum();
        r3.bmsOff = 0.f, r3.offSum = r3.offChecksum();
        cv.attachRtc(&r3);
        cv.beginBms(true, false);
        cv.termCond.reset();
        for (int k = 0; k < 14; ++k) {
            setWallClockUs(loopWallClockUs_ + 12'000'000ULL);
            cv.bmsCharge(244.f);
            cv.bmsIbat(4.f);
            cv.bmsVcellHigh(k < 10 ? 3.45f : 3.49f);
            cv.update(27.8f, 4.f, true);
        }
        CHECK(cv.termCond.cvHold(), "CV hold active before holiday override");
        const float limBefore = cv.Iout_max();
        cv.setHolidayOverride(1);
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL); // 4 s later: new ibat frame, no new cell frame yet
        cv.bmsIbat(4.f);
        cv.update(27.8f, 4.f, true);
        CHECK(cv.partialHold() && cv.Iout_max() < limBefore - 0.5f,
              "partial hold in CV HOLD cuts ilim on the first ibat frame (%.3f -> %.3f A)", limBefore, cv.Iout_max());
    }

        // Malformed iout_max (< 0 or non-finite) fails BatChargerParams::load()
    for (const char *badVal : {"-2", "nan", "inf"}) {
        ConfFile cf{{{"vout_max", "29"}, {"cv_eoc", "3.5"}, {"cv_float", "3.35"}, {"bat_c", "245"}, {"iout_max", badVal}}};
        BatChargerParams bp;
        bool threw = false;
        try { bp.load(cf); } catch (...) { threw = true; }
        CHECK(threw, "iout_max='%s' rejected by load()", badVal);
    }
}

// Shared-bus partial/cold hold wake-up (flat/fry 2026-12-15): a sibling charger holding the bus higher floors this
// converter's duty (authority=false, iout=0). It must stay quiet while the sibling covers the load (no downward ratchet,
// no hunting), ramp onto the bus once ibat falls below target - deadband, stay strictly capped at Vout + 0.25 V when
// shaded, stay frozen when disabled at night (wakeV=NAN) or cold-blocked, cap cold authoritative wind-up at Vout + 0.05 V,
// and re-seed cleanly after PSU mode or missing Vout.
static void test_partial_hold_shared_bus_wake() {
    auto makePartialUnit = [](ChargerRtc &r, float ahSinceFull = 10.f, float bootVout = 26.27f) {
        auto u = std::make_unique<BatteryCharger>();
        u->params = holdParams(1800); // 8s, Vbat_max 29.0, cv_min 3.35, Cbat 280, vout_offset_max 0.6 -> floor 25.80
        u->params.recharge_dod = 0.15f;
        u->params.holiday_charge = 0.6f; // ceiling 112 Ah
        u->params.holiday_ibat = 7.f;
        r = {};
        r.magic = ChargerRtc::MAGIC;
        r.fullAgeS = 27 * 3600;
        r.bmsRef = 280.f;
        r.override_ = 1; // holiday on
        r.sum = r.checksum();
        r.bmsOff = 0.f;
        r.offSum = r.offChecksum();
        u->attachRtc(&r);
        u->beginBms(true, false);
        u->termCond.reset();
        // Seed vout_avg low (boot idle before sibling raised bus) as on flat at 41.4 s uptime
        for (int k = 0; k < 20; ++k) u->batSt.update(bootVout, 0.f);
        for (int k = 0; k < 10; ++k) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            u->bmsCharge(280.f - ahSinceFull);
            u->bmsVcellHigh(3.32f);
            u->bmsIbat(0.f);
            u->update(bootVout, 0.f, false, false, false, bootVout);
        }
        return u;
    };

    // 1. Two converters on a shared bus with real buck authority (iout > 0.02 A => duty > minAuthorityPwm) and Vout offset
    setWallClockUs(10'000'000ULL);
    ChargerRtc r1{}, r2{};
    auto fry = makePartialUnit(r1, 10.f, 26.60f);
    auto flat = makePartialUnit(r2, 10.f, 26.27f);
    CHECK(fry->partialHold() && flat->partialHold(), "both units entered partial hold");

    Plant pl;
    pl.pack.set(3.32f, 0.005f);
    pl.off[0] = -0.25f;
    pl.off[1] = 0.0f;
    pl.ipv[0] = 15.f;
    pl.ipv[1] = 15.f;
    BatteryCharger *units[2] = {fry.get(), flat.get()};
    bool en[2] = {true, true};

    auto runBus = [&](int sec) {
        for (int k = 0; k < sec; ++k) {
            ++pl.t;
            setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
            if (pl.flatOff) pl.off[1] = pl.iout[0] > 1.f ? -0.1f : -0.9f;
            const float saveIpv0 = pl.ipv[0], saveIpv1 = pl.ipv[1];
            if (!en[0]) pl.ipv[0] = 0.f;
            if (!en[1]) pl.ipv[1] = 0.f;
            pl.solve(units, 2);
            pl.ipv[0] = saveIpv0, pl.ipv[1] = saveIpv1;
            pl.pack.step(pl.ibat, 1.f);
            pl.bms.poll(pl.t, pl.ibat, pl.vcell());
            for (int i = 0; i < 2; ++i) {
                if (pl.bms.dueI) units[i]->bmsCharge(270.f);
                pl.bms.deliver(*units[i]);
                const float vout = pl.vbus + pl.off[i];
                const bool auth = en[i] && pl.iout[i] > 0.02f;
                const float wakeV = en[i] ? vout : NAN;
                units[i]->update(vout, pl.iout[i], auth, false, false, wakeV);
            }
        }
    };

    // Phase A: 6 A load (< fry's 15 A PV). fry covers all 6 A; flat sits floored at 0 A without hunting.
    pl.iload = 6.f;
    runBus(240);
    CHECK(pl.iout[0] > 5.5f && pl.iout[1] < 0.05f && std::fabs(pl.ibat) <= 0.25f,
          "phase A (6 A load): fry=%.2f A covers load, flat=%.2f A yielded, ibat=%.2f A",
          pl.iout[0], pl.iout[1], pl.ibat);

    const float flatPinBeforePulse = flat->Vout_max();
    for (int k = 0; k < 6; ++k) {
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        flat->bmsVcellHigh(3.32f);
        flat->bmsCharge(270.f);
        flat->bmsIbat(3.0f);
        flat->update(pl.vbus + pl.off[1], 0.f, false, false, false, pl.vbus + pl.off[1]);
    }
    CHECK(std::fabs(flat->Vout_max() - flatPinBeforePulse) < 1e-4f,
          "!authority never ratchets pin down on +3 A ibat (%.3f -> %.3f V)", flatPinBeforePulse, flat->Vout_max());

    // Push flat down to the 25.80 V floor (2 s spacing = 100 s < 180 s BMS expiry on fry)
    for (int k = 0; k < 50; ++k) {
        setWallClockUs(loopWallClockUs_ + 2'000'000ULL);
        flat->bmsVcellHigh(3.32f);
        flat->bmsCharge(270.f);
        flat->bmsIbat(6.0f);
        flat->update(25.80f, 2.f, true, false, false, 25.80f);
    }
    CHECK(std::fabs(flat->Vout_max() - 25.80f) < 0.01f, "flat parked at 25.80 V floor (got %.3f V)", flat->Vout_max());
    runBus(60); // still 6 A load: fry covers it, flat stays at 25.80 V / 0 A
    CHECK(pl.iout[1] < 0.02f && std::fabs(flat->Vout_max() - 25.80f) < 0.01f,
          "while fry covers load, flat stays yielded at 25.80 V (iout=%.2f A, pin=%.3f V)",
          pl.iout[1], flat->Vout_max());

    // Phase B: Load rises to 21 A (> fry's 15 A PV). Controlled ramp skips to Vout - 0.25 V and ramps onto the bus
    // within ~60 s (without snapping across a load-dependent Vout offset) to hold ibat ~ 0 A.
    pl.iload = 21.f;
    runBus(75);
    CHECK(pl.iout[1] > 0.4f, "controlled wake from 25.80 V floor: flat delivering %.2f A within 75 s", pl.iout[1]);
    runBus(150);
    CHECK(pl.iout[0] > 14.5f && pl.iout[1] > 5.5f && std::fabs(pl.ibat) <= 0.25f,
          "phase B (21 A load): fry=%.2f A + flat=%.2f A hold ibat=%.2f A", pl.iout[0], pl.iout[1], pl.ibat);

    // Phase C: Load drops back to 6 A -> flat yields cleanly back to ~0 A, ibat settles in [-0.25, +0.25] A without hunting
    pl.iload = 6.f;
    runBus(240);
    float ibMin = 99.f, ibMax = -99.f;
    for (int k = 0; k < 60; ++k) {
        runBus(1);
        ibMin = std::min(ibMin, pl.ibat);
        ibMax = std::max(ibMax, pl.ibat);
    }
    CHECK(ibMin >= -0.25f && ibMax <= 0.25f, "phase C (back to 6 A): settled without hunting (ibat %.2f..%.2f A)", ibMin, ibMax);

    // Phase D: fry shuts off with flatOff (-0.90 V idle offset executed in runBus): flat wakes and covers the 6 A load
    pl.flatOff = true;
    en[0] = false;
    runBus(240);
    CHECK(std::fabs(pl.off[1] - (-0.9f)) < 1e-4f && pl.iout[1] > 5.5f && std::fabs(pl.ibat) <= 0.25f,
          "phase D (fry off, flat %.2f V idle offset): flat=%.2f A covers 6 A load, ibat=%.2f A",
          pl.off[1], pl.iout[1], pl.ibat);

    // 2. Vout-capped no-MPP sweep backoff: wakeV is strictly live Vout (never bootstrapped by prior _capV), so even
    // 1 h of repeated Vout-capped backoffs stays strictly <= Vout + 0.25 V while clearing any cap <= Vout + 0.04 V.
    {
        ChargerRtc rb{};
        auto c = makePartialUnit(rb, 10.f, 25.80f);
        const float vout = 26.35f;
        for (int k = 0; k < 900; ++k) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            if ((k & 7) == 0) { c->bmsCharge(270.f); c->bmsVcellHigh(3.32f); }
            c->bmsIbat(-5.0f);
            c->update(vout, 0.f, false, false, false, vout);
        }
        CHECK(c->Vout_max() > 26.55f && std::fabs(c->Vout_max() - (vout + 0.25f)) < 1e-3f,
              "no-MPP cap backoff wake lifts to Vout + 0.25 V = %.3f V without bootstrapping (got %.3f V)",
              vout + 0.25f, c->Vout_max());
    }

    // 3. 14 h night (wakeV=NAN) vs 14 h enabled zero-PV (wakeV=26.10 V) on partial hold
    {
        ChargerRtc rn{};
        auto c = makePartialUnit(rn, 10.f, 26.10f);
        const float p0 = c->Vout_max();
        for (int k = 0; k < 10; ++k) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            c->bmsCharge(270.f);
            c->bmsVcellHigh(3.32f);
            c->bmsIbat(-6.0f);
            c->update(12.0f, 3.f, true, /*psu=*/true, false, NAN);
        }
        CHECK(std::fabs(c->Vout_max() - p0) < 1e-4f, "PSU mode freezes partial-hold pin (%.3f -> %.3f V)", p0, c->Vout_max());

        for (int k = 0; k < 14 * 900; ++k) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            if ((k & 7) == 0) { c->bmsCharge(270.f); c->bmsVcellHigh(3.30f); }
            c->bmsIbat(-2.5f);
            c->update(26.10f, 0.f, false, false, false, NAN);
        }
        CHECK(std::fabs(c->Vout_max() - p0) < 1e-4f, "14 h night (wakeV=NAN) freezes pin (%.3f -> %.3f V)", p0, c->Vout_max());

        for (int k = 0; k < 14 * 900; ++k) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            if ((k & 7) == 0) { c->bmsCharge(270.f); c->bmsVcellHigh(3.30f); }
            c->bmsIbat(-2.5f);
            c->update(26.10f, 0.f, false, false, false, 26.10f);
        }
        CHECK(std::fabs(c->Vout_max() - 26.35f) < 1e-3f,
              "14 h zero-PV enabled caps at Vout + 0.25 V = 26.350 V (got %.3f V)", c->Vout_max());
    }

    // 4. Cold-blocked (-5 C) 14 h advancing-pack discharge + 15 A PV recovery across:
    //    disabled night (wakeV=NAN), enabled without authority (wakeV=vout), weak-PV (0.35 A) with authority at 2.5 A
    //    AND 0.6 A load, plus partial-hold -> cold-block transitions (from 0.35 A PV and 0 A PV).
    for (int mode = 0; mode < 6; ++mode) {
        Plant cp;
        cp.pack.set(3.265f, 0.005f); // ~26.12 V OCV, advances via pack.step() over 14 h
        cp.iload = mode == 3 ? 0.6f : 2.5f;
        cp.ipv[0] = (mode == 2 || mode == 3 || mode == 4) ? 0.35f : 0.f;
        ChargerRtc rc{};
        auto holder = mode >= 4 ? makePartialUnit(rc, 10.f, 26.10f) : std::make_unique<BatteryCharger>();
        BatteryCharger &cold = *holder;
        if (mode < 4) {
            cold.params = holdParams(1800);
            cold.beginBms(true, false);
            cold.termCond.reset();
            cold.batSt.setTemp(0, -5.f);
        }
        BatteryCharger *cu[1] = {&cold};
        cp.solve(cu, 1);
        for (int k = 0; k < 12; ++k) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            cp.solve(cu, 1);
            cp.pack.step(cp.ibat, 4.f);
            if (mode < 4) cold.batSt.setTemp(0, -5.f);
            else cold.bmsCharge(270.f);
            cold.bmsVcellHigh(cp.vcell());
            cold.bmsIbat(cp.ibat);
            const bool auth0 = mode == 2 || mode == 3 || mode == 4;
            cold.update(cp.vbus, cp.iout[0], auth0, false, false, mode == 0 ? NAN : cp.vbus);
        }
        // Modes 4 & 5: run in partial hold for 1 h first (elevating vpack_pin to ~29 V in mode 4, ~26.35 V in mode 5),
        // then transition into -5 C cold block!
        const int hrs = mode >= 4 ? 2 : 14;
        for (int k = 0; k < hrs * 300; ++k) {
            setWallClockUs(loopWallClockUs_ + 12'000'000ULL);
            cp.solve(cu, 1);
            cp.pack.step(cp.ibat, 12.f);
            if (mode >= 4 && k == 300) cold.batSt.setTemp(0, -5.f);
            if (mode < 4 || k >= 300) cold.batSt.setTemp(0, -5.f);
            if (mode >= 4) cold.bmsCharge(270.f);
            cold.bmsVcellHigh(cp.vcell());
            cold.bmsIbat(cp.ibat);
            const bool auth0 = mode == 2 || mode == 3 || mode == 4;
            cold.update(cp.vbus, cp.iout[0], auth0, false, false, mode == 0 ? NAN : cp.vbus);
        }
        CHECK(cold.chargeBlocked(), "cold mode %d blocked before PV recovery", mode);
        const float pinBeforeSun = cold.Vout_max();
        CHECK(pinBeforeSun <= cp.vbus + 0.02f,
              "cold mode %d pin before PV recovery tracks advancing bus (pin %.3f V vs bus %.3f V)",
              mode, pinBeforeSun, cp.vbus);
        // Restore 15 A PV: verify 0 s above +0.20 A!
        cp.ipv[0] = 15.f;
        int secAboveDeadband = 0;
        float peakIbat = -99.f;
        for (int s = 0; s < 600; ++s) {
            ++cp.t;
            setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
            cp.solve(cu, 1);
            cp.pack.step(cp.ibat, 1.f);
            peakIbat = std::max(peakIbat, cp.ibat);
            if (cp.ibat > 0.20f) ++secAboveDeadband;
            cp.bms.poll(cp.t, cp.ibat, cp.vcell());
            if (mode >= 4 && cp.bms.dueI) cold.bmsCharge(270.f);
            cp.bms.deliver(cold);
            if ((s & 15) == 0) cold.batSt.setTemp(0, -5.f);
            const bool auth = cp.iout[0] > 0.02f;
            cold.update(cp.vbus, cp.iout[0], auth, false, false, cp.vbus);
        }
        CHECK(secAboveDeadband == 0 && peakIbat <= 0.20f,
              "cold mode %d PV recovery: 0 s above +0.20 A (got %d s, peak ibat %+.2f A)",
              mode, secAboveDeadband, peakIbat);
    }

    // 5. Hold seeding across prior Vout history (27.4 V / 25.9 V / empty) + 12 V / 48 V PSU + releaseVoutPinning,
    //    zero-Vout entry followed by valid 26.20 V without authority, and CV HOLD -> PARTIAL HOLD exit at 26.40 V.
    for (float priorV : {NAN, 27.40f, 25.90f}) {
        for (float psuV : {12.0f, 48.0f, (float) NAN}) {
            BatteryCharger c;
            c.params = holdParams(1800);
            if (std::isfinite(priorV))
                for (int k = 0; k < 30; ++k) c.batSt.update(priorV, 2.f);
            c.batSt.setTemp(0, -5.f);
            const bool isPsu = std::isfinite(psuV);
            for (int k = 0; k < 10; ++k) {
                setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
                c.bmsVcellHigh(3.28f);
                c.bmsIbat(-1.0f);
                c.update(psuV, isPsu ? 2.f : 0.f, isPsu, isPsu, false, NAN);
            }
            if (isPsu) c.releaseVoutPinning("psu off");
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            c.bmsVcellHigh(3.28f);
            c.bmsIbat(-1.0f);
            c.update(26.20f, 0.f, false, false, false, NAN);
            CHECK(std::fabs(c.Vout_max() - 26.20f) < 0.01f,
                  "priorV=%g psuV=%g re-seeds at live 26.20 V (got %.3f V)",
                  (double) priorV, (double) psuV, c.Vout_max());
        }
    }

    // Zero-voltage cold entry pins at 0.10 V while Vout=0, then re-seeds at 26.20 V as soon as valid Vout arrives
    {
        BatteryCharger cold;
        cold.params = holdParams(1800);
        cold.batSt.setTemp(0, -5.f);
        for (int k = 0; k < 10; ++k) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            cold.bmsVcellHigh(3.25f);
            cold.bmsIbat(0.f);
            cold.update(0.f, 0.f, false, false, false, NAN);
        }
        CHECK(cold.chargeBlocked() && std::fabs(cold.Vout_max() - 0.1f) < 1e-3f,
              "cold hold at vout=0 V pins at 0.10 V floor, never Vbat_max (got %.3f V)", cold.Vout_max());
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        cold.bmsVcellHigh(3.25f);
        cold.bmsIbat(0.f);
        cold.update(26.20f, 0.f, false, false, false, NAN);
        CHECK(std::fabs(cold.Vout_max() - 26.20f) < 0.01f,
              "cold hold after vout=0 V seeds to live 26.20 V on first valid sample (got %.3f V)", cold.Vout_max());
    }

    // CV HOLD (27.80 V history) -> PARTIAL HOLD exit at live 26.40 V seeds at 26.40 V, not stale 27.6+ V vout_avg
    {
        ChargerRtc rcv{};
        BatteryCharger cv;
        cv.params = holdParams(1800);
        cv.params.recharge_dod = 0.15f;
        cv.params.holiday_charge = 0.6f;
        cv.params.holiday_ibat = 7.f;
        rcv.magic = ChargerRtc::MAGIC;
        rcv.fullAgeS = 27 * 3600;
        rcv.bmsRef = 280.f;
        rcv.override_ = 2; // holiday off during CV HOLD
        rcv.sum = rcv.checksum();
        rcv.bmsOff = 0.f;
        rcv.offSum = rcv.offChecksum();
        cv.attachRtc(&rcv);
        cv.beginBms(true, false);
        cv.termCond.reset();
        for (int k = 0; k < 20; ++k) {
            setWallClockUs(loopWallClockUs_ + 12'000'000ULL);
            cv.bmsCharge(275.f);
            cv.bmsIbat(4.f);
            cv.bmsVcellHigh(k < 10 ? 3.45f : 3.49f);
            cv.update(27.80f, 4.f, true);
        }
        CHECK(cv.termCond.cvHold(), "CV hold active at 27.80 V");
        // Drop cell below cv_min - recharge_vfloor_band or reset cvHold + holiday on at live 26.40 V
        cv.termCond.reset();
        cv.setHolidayOverride(1);
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        cv.bmsCharge(275.f);
        cv.bmsVcellHigh(3.30f);
        cv.bmsIbat(0.f);
        cv.update(26.40f, 0.f, true);
        CHECK(cv.partialHold() && cv.Vout_max() >= 26.375f && cv.Vout_max() <= 26.401f,
              "CV HOLD -> PARTIAL HOLD seeds at live 26.40 V, not stale 27.8 V vout_avg (got %.3f V)", cv.Vout_max());
    }
}

static void test_partial_hold_authoritative_antiwindup() {
    auto makeUnit = [](ChargerRtc &r, int nCells = 8, float ahSinceFull = 80.f) {
        auto u = std::make_unique<BatteryCharger>();
        u->params = holdParams(1800);
        u->params.n_cells = nCells;
        u->params.Vbat_max = 3.625f * nCells;
        u->params.Vbat_fallback = 3.35f * nCells;
        u->params.recharge_dod = 0.15f;
        u->params.holiday_charge = 0.6f; // ceiling 112 Ah on 280 Ah
        u->params.holiday_ibat = 7.f;
        r = {};
        r.magic = ChargerRtc::MAGIC;
        r.fullAgeS = 24 * 3600;
        r.bmsRef = 280.f;
        r.override_ = 1;
        r.sum = r.checksum();
        r.bmsOff = 0.f;
        r.offSum = r.offChecksum();
        u->attachRtc(&r);
        u->beginBms(true, false);
        u->termCond.reset();
        const float v0 = 3.30f * nCells;
        const float entryAh = std::min(ahSinceFull, 112.f);
        for (int k = 0; k < 10; ++k) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            u->bmsCharge(280.f - entryAh);
            u->bmsVcellHigh(3.30f);
            u->bmsIbat(0.f);
            u->update(v0, 1.f, true);
        }
        return u;
    };

    // 1. 1 h of weak-PV discharge (-2.5 A) with authority on 4s / 8s / 16s, both above ceiling (80 Ah -> target 0 A) and
    //    discharging >2 Ah below the 112 Ah ceiling (111.9 -> 114.4 Ah -> target +1.0 A): bounds wind-up to bus + max(0.20, 0.01*bus) + 0.05*shortfall
    setWallClockUs(10'000'000ULL);
    for (float startAh : {80.f, 111.9f}) {
        const float tgt = startAh > 100.f ? 1.0f : 0.0f;
        for (int nCells : {4, 8, 16}) {
            ChargerRtc r{};
            auto u = makeUnit(r, nCells, startAh);
            const float vout = 3.30f * nCells;
            float curAh = startAh;
            for (int k = 0; k < 900; ++k) {
                setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
                curAh += 2.5f * 4.f / 3600.f;
                if ((k & 7) == 0) { u->bmsCharge(280.f - curAh); u->bmsVcellHigh(3.30f); }
                u->bmsIbat(-2.5f);
                u->update(vout, 1.0f, true);
            }
            const float want = vout + std::max(0.20f, 0.01f * vout) + 0.05f * (tgt - (-2.5f));
            CHECK(std::fabs(u->Vout_max() - want) < 0.005f && u->Vout_max() < u->params.Vbat_max - 0.4f,
                  "%ds startAh=%.0f (tgt %.1f A) -2.5 A authoritative partial hold caps at %.3f V (got %.3f V)",
                  nCells, startAh, tgt, want, u->Vout_max());
        }
    }

    // 2. Heavy -20 A load gets ohmic headroom, holds across both sweep=true and probing=true Vout dips, trims PV-limited
    //    excess (-20 A -> -2 A) at <= min(20 mV, 0.1 %*bus) without kicking VoutController{1500, 12000, true} into CV,
    //    and drops excess at once when active overcharge arrives (ibat_raw > target + 0.2 A).
    for (int nCells : {4, 8}) {
        ChargerRtc r{};
        auto u = makeUnit(r, nCells, 80.f);
        const float vout = 3.30f * nCells;
        const float baseHead = std::max(0.20f, 0.01f * vout);
        for (int k = 0; k < 120; ++k) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            if ((k & 7) == 0) { u->bmsCharge(200.f); u->bmsVcellHigh(3.30f); }
            u->bmsIbat(-20.f);
            u->update(vout, 2.f, true);
        }
        const float hiCap = std::min(vout + baseHead + 0.05f * 20.f, u->params.Vbat_max);
        CHECK(std::fabs(u->Vout_max() - hiCap) < 0.005f, "%ds -20 A load scales cap to %.3f V (got %.3f V)", nCells, hiCap, u->Vout_max());

        // Both sweep=true and probing=true (scan / return pass / fade) preserve vpack_pin across Vout dips
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        u->bmsIbat(-2.f);
        u->update(vout - 0.30f, 0.f, true, false, /*sweep=*/true, NAN, false);
        CHECK(std::fabs(u->Vout_max() - hiCap) < 0.005f, "%ds sweep=true preserves %.3f V pin", nCells, hiCap);
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        u->bmsIbat(-2.f);
        u->update(vout - 0.30f, 0.f, true, false, false, NAN, /*probing=*/true);
        CHECK(std::fabs(u->Vout_max() - hiCap) < 0.005f, "%ds probing=true preserves %.3f V pin", nCells, hiCap);

        // PV-limited load easing (-20 A -> -2 A, still discharging): VoutController{1500, 12000, true} stays strictly > 0 every tick
        PD_Control vctrl{1500.f, 12000.f, true};
        (void) vctrl.update(vout, u->Vout_max(), 0.002f);
        float minCv = 999.f;
        for (int k = 0; k < 25; ++k) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            if ((k & 7) == 0) { u->bmsCharge(200.f); u->bmsVcellHigh(3.30f); }
            u->bmsIbat(-2.f);
            u->update(vout, 2.f, true);
            minCv = std::min(minCv, vctrl.update(vout, u->Vout_max(), 0.002f));
        }
        CHECK(minCv > 0.f, "%ds PV-limited headroom trim never kicks VoutController into CV (min cv=%.2f)", nCells, minCv);

        // Active overcharge (ibat_raw=+8 A while EWMA<8> may still lag negative): drops remaining excess to zero-shortfall cap at once
        for (int k = 0; k < 40; ++k) {
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            if ((k & 7) == 0) { u->bmsCharge(200.f); u->bmsVcellHigh(3.30f); }
            u->bmsIbat(-15.f);
            u->update(vout, 2.f, true);
        }
        setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
        u->bmsIbat(8.f);
        u->update(vout, 10.f, true, false, false);
        const float zeroShortfallCap = vout + baseHead;
        CHECK(std::fabs(u->Vout_max() - zeroShortfallCap) < 0.005f,
              "%ds load-off ibat_raw=+8 A drops excess wind-up to %.3f V despite negative EWMA lag (got %.3f V)",
              nCells, zeroShortfallCap, u->Vout_max());

        if (nCells == 8) {
            // Unevaluable Vout (NAN / 0): upward step refused, downward step still allowed
            const float beforeBad = u->Vout_max();
            for (int k = 0; k < 15; ++k) {
                setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
                u->bmsCharge(200.f);
                u->bmsVcellHigh(3.30f);
                u->bmsIbat(-10.f);
                u->update(k & 1 ? 0.f : NAN, 1.f, true);
            }
            CHECK(std::fabs(u->Vout_max() - beforeBad) < 1e-4f, "invalid Vout refuses upward wind-up (%.3f -> %.3f V)", beforeBad, u->Vout_max());
            for (int k = 0; k < 15; ++k) {
                setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
                u->bmsCharge(200.f);
                u->bmsVcellHigh(3.30f);
                u->bmsIbat(10.f);
                u->update(NAN, 10.f, true);
            }
            CHECK(u->Vout_max() < beforeBad - 0.10f, "invalid Vout still allows downward overcharge step (%.3f -> %.3f V)", beforeBad, u->Vout_max());
        }
    }

    // 3. Closed-loop dusk (600 s at 1 A PV vs 4 A load, authority=true) -> night (600 s at 0 A PV, !authority) -> dawn 20 A PV:
    //    morning recovery over 240 s charges < 0.12 Ah and holds ibat inside [-0.25, +0.25] A across the final 60 s.
    {
        ChargerRtc r{};
        auto u = makeUnit(r, 8, 80.f);
        Plant pl;
        pl.pack.set(3.31f, 0.005f);
        pl.iload = 4.f;
        BatteryCharger *units[1] = {u.get()};
        auto stepPlant = [&](float ipv, bool en, int sec, double &ahCharged, float *ibLo = nullptr, float *ibHi = nullptr) {
            pl.ipv[0] = en ? ipv : 0.f;
            for (int s = 0; s < sec; ++s) {
                ++pl.t;
                setWallClockUs(loopWallClockUs_ + 1'000'000ULL);
                pl.solve(units, 1);
                pl.pack.step(pl.ibat, 1.f);
                if (pl.ibat > 0.f) ahCharged += pl.ibat / 3600.0;
                if (ibLo && s >= sec - 60) *ibLo = std::min(*ibLo, pl.ibat), *ibHi = std::max(*ibHi, pl.ibat);
                pl.bms.poll(pl.t, pl.ibat, pl.vcell());
                if (pl.bms.dueI) u->bmsCharge(200.f);
                pl.bms.deliver(*u);
                const bool auth = en && pl.iout[0] > 0.02f;
                u->update(pl.vbus, pl.iout[0], auth, false, false, en ? pl.vbus : NAN);
            }
        };
        double dummyAh = 0, dawnAh = 0;
        float ibLo = 99.f, ibHi = -99.f;
        stepPlant(1.0f, true, 600, dummyAh);  // dusk: authority=true, PV < load
        CHECK(u->Vout_max() < 27.0f, "dusk authoritative wind-up bounded < 27.0 V (got %.3f V)", u->Vout_max());
        stepPlant(0.0f, false, 600, dummyAh); // night: disabled
        stepPlant(20.0f, true, 240, dawnAh, &ibLo, &ibHi); // dawn sun
        CHECK(dawnAh < 0.12 && ibLo >= -0.25f && ibHi <= 0.25f,
              "dawn 20 A PV after dusk settles within 240 s with %.4f Ah charged, final 60 s ibat %.2f..%.2f A",
              dawnAh, ibLo, ibHi);
    }
}

int main() {
    test_late_cap_release_keeps_ilim();
    test_stale_full_live_gap();
    test_stale_full_restore_mid_publish();
    test_auto_windows();
    test_auto_settle_and_guards();
    test_auto_bms();
    test_auto_load();
    test_auto_no_convert_before_detect();
    test_auto_redetect();
    test_auto_redetect_no_flap();
    test_explicit_no_redetect();
    test_hold_rise_frame_spacing();
    test_bal_low_line_no_hold_cuts_at_band();
    test_hold_no_entry_after_restart_low_line();
    test_hold_blind_decay(1, 120);
    test_hold_blind_decay(2, 120);
    test_hold_blind_decay(1, 240);
    test_bulk_blind_untouched();
    test_bal_ceiling_approach_rtc();
    test_hold_vout_offset_two_units();
    test_bal_cap_survives_reboot();
    test_bal_delta_gap();
    test_bal_temp_stale();
    test_bal_torn_clock();
    test_bal_two_units();
    test_bal_not_due_normal();
    test_bal_completes();
    test_bal_progress_survives_sun_gone_and_cap();
    test_bal_delta();
    test_bal_defer();
    test_bal_ceiling_and_stale();
    test_bal_stale_gap(240);
    test_bal_stale_gap(1200);
    test_bal_stale_gap(240, false);
    test_bal_stale_resume_log();
    test_bal_approach_recovery();
    test_bal_partial_hold_suspended();
    test_partial_cold_full_hold();
    test_bal_rtc();
    test_cloud_dip_does_not_latch();
    test_low_current_above_line_still_latches();
    test_stale_cells_hold_bus();
    test_idle_full_pack_yields();
    test_discharging_pack_joins_with_hysteresis();
    test_join_never_exceeds_float();
    test_full_holds_off_unless_discharging();
    test_join_current_limit();
    test_stale_ibat_yields();
    test_regain_authority_after_unglided_latch();
    test_not_terminated_releases_high();
    test_hold_off_latches_on_second_frame();
    test_hold_converges_and_tail_latches();
    test_hold_load_step_no_latch();
    test_hold_load_drop_capped();
    test_hold_step_in_cell_frame();
    test_bulk_ibat_step_share();
    test_bulk_step_first_cell_frame();
    test_bulk_step_keeps_band_cut();
    test_bulk_step_high_r();
    test_bulk_step_rise_estimate();
    test_hold_timeout();
    test_hold_stale_latches();
    test_hold_stale_pause(60, 200);
    test_hold_stale_pause(60, 900);
    test_hold_pause_not_held(600);
    test_hold_pause_not_held(300);
    test_hold_ceiling_latches();
    test_hold_cloudy_exit();
    test_hold_two_units_converge(false);
    test_hold_two_units_converge(true);
    test_hold_psu_freezes_pin();
    test_pack_cap_two_units(false);
    test_pack_cap_two_units(true);
    for (int n = 1; n <= 3; ++n) test_pack_cap_load_drop(n, false), test_pack_cap_load_drop(n, true);
    test_pack_cap_load_drop(3, true, 1.5f);
    test_pack_cap_below_and_unset();
    test_pack_cap_cv_hold(5.f);
    test_pack_cap_cv_hold(60.f);
    test_hold_sweep_keeps_limit(true);
    test_hold_sweep_keeps_limit(false);
    test_hold_pv_limited_recovers();
    test_hold_reentry(true);
    test_hold_reentry(false);
    test_hold_stale_releases_limit();
    test_hold_floor_warning();
    test_hold_entry_40a_two_units();
    test_hold_sibling_boots_unlimited();
    test_boot_idle_without_ibat();
    test_bms_charge_reseed_no_release();
    test_two_units_one_relatch(false);
    test_two_units_one_relatch(true);
    test_reseed_rtc_pairing();
    test_reboot_after_full_resumes_float(false);
    test_reboot_after_full_resumes_float(true);
    test_reboot_dod_counts_from_full();
    test_reboot_without_latch_rebulks();
    test_reboot_rtc_guards();
    test_reboot_rtc_calibration();
    test_reboot_restored_full_level();
    test_hot_terminated_stays_float();
    test_reboot_unevaluable_releases();
    test_partial_hold_no_above_ceiling_drain();
    test_partial_hold_shared_bus_wake();
    test_partial_hold_authoritative_antiwindup();
    printf(g_fail ? "%d FAILED\n" : "all passed\n", g_fail);
    return g_fail ? 1 : 0;
}
