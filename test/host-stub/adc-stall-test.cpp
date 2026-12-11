// Host test for src/adc/adc_stall.h (the RT loop's ADC stall / no-sample watchdog), driven by a sampler
// model: 1 ms per loop iteration, one sample each, calibration withholds samples until it has seen
// `calNeeded` of them. Bit 0x80 in the guard's result means "the loop blocked 5 s"; the guard must never set it.
// Built with -DADC_STALL_HEADER='<adc-stall-parent.h>' it runs against the old logic and must fail.
//
//   clang++ -std=gnu++20 -I src -o /tmp/adc-stall-test test/host-stub/adc-stall-test.cpp && /tmp/adc-stall-test
#include <cassert>
#include <climits>
#include <cstdio>
#include <cstring>

#ifndef ADC_STALL_HEADER
#define ADC_STALL_HEADER "adc/adc_stall.h"
#endif
#include ADC_STALL_HEADER

namespace {

constexpr uint8_t kBlock = 0x80;
constexpr uint64_t kCalGapMs = 1000, kCalMaxMs = 10000; // the sampler's calibrationStuckRt() limits in the model
int g_fail = 0;

long long rel(uint64_t t, uint64_t from) { return t ? (long long) (t - from) : -1; } // -1: never

#define CHECK(c, ...) do { if (!(c)) { std::printf("  FAIL %s: ", #c); std::printf(__VA_ARGS__); std::printf("\n"); ++g_fail; } } while (0)

struct Run {
    // setup
    uint64_t startMs = 8000;  // sampler begin(), ms since boot
    long calNeeded = 1500;    // calibration samples, LONG_MAX = never completes, 0 = no calibration
    bool dead = false;        // the ADC delivers nothing
    bool converterOn = false; // switching at the start
    uint64_t gapFrom = 0, gapTo = 0; // samples stop in [gapFrom, gapTo)
    // results
    uint64_t firstSampleMs = 0, restartMs = 0, firstNoSampleMs = 0, firstRecalMs = 0, shutdownMs = 0;
    int blocks = 0, logs = 0, resets = 0, recals = 0, shutdowns = 0, restarts = 0;
    uint64_t openMs = 0; // ms in the gap after the first shutdown without a start hold
    uint64_t minLogGapMs = UINT64_MAX;

    void go(uint64_t untilMs) {
        AdcStallGuard g;
        g.begin(startMs);
        uint64_t backoffUntil = 0, holdUntil = 0;
        uint64_t t = startMs, calStart = startMs, calProgress = startMs, lastSample = 0, lastLog = 0;
        long calDone = 0;
        bool calibrating = calNeeded > 0;
        while (t < untilMs && !restartMs) {
            const bool gap = t >= gapFrom && t < gapTo;
            bool newData = false;
            if (!dead && !gap) {
                if (calibrating) {
                    calProgress = t;
                    if (++calDone >= calNeeded) calibrating = false;
                } else {
                    newData = true;
                    lastSample = t;
                    if (!firstSampleMs) firstSampleMs = t;
                }
            }
            const bool stuck = calibrating && (t - calProgress > kCalGapMs || t - calStart > kCalMaxMs);
            // the caller (loopRT): no start hold = no mppt backoff and no stopAndBackoff start delay
#ifdef ADC_FEED_INBACKOFF_ONLY // 1691f77d: only the mppt backoff, which a disabled converter never arms
            const bool noBackoff = t >= backoffUntil;
#else
            const bool noBackoff = t >= backoffUntil && t >= holdUntil;
#endif
            const uint8_t a = g.step({t, stuck, false, newData, calibrating, lastSample != 0,
                                      lastSample && t - lastSample > 200, noBackoff});
            if (a & (AdcStallGuard::Reset | AdcStallGuard::NoSample)) converterOn = false;
            if (a & AdcStallGuard::Shutdown) { // stopAndBackoff(16)
                if (converterOn) converterOn = false, backoffUntil = t + 5000;
                holdUntil = t + 16000;
            }
            if (a & AdcStallGuard::Reset) ++resets;
            if (a & AdcStallGuard::Recalibrate) {
                ++recals, calDone = 0, calStart = calProgress = t, calibrating = true;
                if (!firstRecalMs) firstRecalMs = t;
            }
            if (a & AdcStallGuard::Shutdown) {
                ++shutdowns;
                if (!shutdownMs) shutdownMs = t;
            }
            if (gap && shutdownMs && t >= backoffUntil && t >= holdUntil) ++openMs;
            if ((a & AdcStallGuard::NoSample) && !firstNoSampleMs) firstNoSampleMs = t;
            if (a & AdcStallGuard::Log) {
                if (lastLog && t - lastLog < minLogGapMs) minLogGapMs = t - lastLog;
                ++logs, lastLog = t;
            }
            if (a & AdcStallGuard::Restart) ++restarts, restartMs = t;
            t += 1;
            if (a & kBlock) ++blocks, t += 5000;
        }
    }
};

// flat 2026-11-29: setup() took 19.75 s, the boot calibration (1.5 s at the full rate) then ran past 20 s uptime
void test_late_start() {
    Run r;
    r.startMs = 19750;
    r.go(r.startMs + 120000);
    std::printf("late start: first sample +%lld ms, blocks %d, no-sample logs %d, restart %llu\n",
                rel(r.firstSampleMs, r.startMs), r.blocks, r.logs, (unsigned long long) r.restartMs);
    CHECK(r.blocks == 0, "the RT loop blocked %d times", r.blocks);
    CHECK(r.firstSampleMs && r.firstSampleMs - r.startMs <= 2000, "first sample at %llu", (unsigned long long) r.firstSampleMs);
    CHECK(r.logs == 0 && !r.firstNoSampleMs, "no-sample flagged during a normal calibration");
    CHECK(r.resets == 0 && r.restarts == 0, "resets %d restarts %d", r.resets, r.restarts);
}

// a calibration that never completes (one sensor never settles): reset + recalibrate, then restart within the bound
void test_calibration_stuck() {
    Run r;
    r.calNeeded = LONG_MAX;
    r.go(r.startMs + 20 * 60000);
    std::printf("stuck calibration: first recal +%lld ms (%d), restart +%lld ms, blocks %d\n",
                rel(r.firstRecalMs, r.startMs), r.recals,
                rel(r.restartMs, r.startMs), r.blocks);
    CHECK(r.blocks == 0, "the RT loop blocked %d times", r.blocks);
    CHECK(r.firstRecalMs && r.firstRecalMs - r.startMs <= kCalMaxMs + 100, "no recalibration");
    CHECK(r.restartMs && r.restartMs - r.startMs <= 90000, "restart at %llu", (unsigned long long) r.restartMs);
}

// the ADC stops during the boot calibration: no calibration progress, recalibrate, restart within the bound
void test_calibration_no_progress() {
    Run r;
    r.dead = true;
    r.go(r.startMs + 20 * 60000);
    std::printf("calibration without samples: first recal +%lld ms (%d), restart +%lld ms\n",
                rel(r.firstRecalMs, r.startMs), r.recals, rel(r.restartMs, r.startMs));
    CHECK(r.blocks == 0, "the RT loop blocked %d times", r.blocks);
    CHECK(r.firstRecalMs && r.firstRecalMs - r.startMs <= kCalGapMs + 100, "no recalibration");
    CHECK(r.restartMs && r.restartMs - r.startMs <= 90000, "restart at %llu", (unsigned long long) r.restartMs);
}

// no data at all and no calibration running: flagged 20 s after begin, logged at most every 5 s, restart within the bound
void test_dead_adc() {
    Run r;
    r.calNeeded = 0;
    r.dead = true;
    r.startMs = 19750;
    r.go(r.startMs + 20 * 60000);
    std::printf("dead ADC: no-sample at +%lld ms, logs %d (min gap %llu ms), resets %d, restart +%lld ms\n",
                rel(r.firstNoSampleMs, r.startMs), r.logs,
                (unsigned long long) (r.minLogGapMs == UINT64_MAX ? 0 : r.minLogGapMs), r.resets,
                rel(r.restartMs, r.startMs));
    CHECK(r.blocks == 0, "the RT loop blocked %d times", r.blocks);
    CHECK(r.firstNoSampleMs && r.firstNoSampleMs - r.startMs >= AdcStallGuard::kFirstSampleMs &&
          r.firstNoSampleMs - r.startMs <= AdcStallGuard::kFirstSampleMs + 10, "no-sample at %llu",
          (unsigned long long) r.firstNoSampleMs);
    CHECK(r.logs >= 1 && (r.logs == 1 || r.minLogGapMs >= AdcStallGuard::kLogMs), "log rate");
    CHECK(r.resets >= 1 && r.resets <= 60000 / AdcStallGuard::kLogMs + 2, "resets %d", r.resets);
    CHECK(r.shutdowns <= 60000 / 16000 + 2, "shutdowns %d (one start hold per 16 s)", r.shutdowns);
    CHECK(r.restartMs && r.restartMs - r.startMs <= 90000, "restart at %llu", (unsigned long long) r.restartMs);
}

// a running converter: a 500 ms gap resets but keeps converting, a 2 s gap shuts down; resumed samples clear the stall
void test_transient_and_sustained_stall() {
    Run a;
    a.converterOn = true;
    a.gapFrom = 20000, a.gapTo = 20500;
    a.go(90000);
    std::printf("500 ms gap: resets %d, shutdowns %d, restarts %d\n", a.resets, a.shutdowns, a.restarts);
    CHECK(a.resets >= 1 && a.shutdowns == 0 && a.restarts == 0, "transient gap");

    Run b;
    b.converterOn = true;
    b.gapFrom = 20000, b.gapTo = 22000;
    b.go(150000);
    std::printf("2 s gap: shutdown at +%lld ms of the gap, restarts %d\n",
                rel(b.shutdownMs, b.gapFrom), b.restarts);
    CHECK(b.shutdowns == 1 && b.shutdownMs - b.gapFrom <= 200 + AdcStallGuard::kSustainedMs + 10, "sustained gap");
    CHECK(b.restarts == 0, "restart after samples resumed");

    // a 10 s stall: one start hold, not one per iteration (the converter is already off after the first reset)
    Run c;
    c.converterOn = true;
    c.gapFrom = 20000, c.gapTo = 30000;
    c.go(150000);
    std::printf("10 s gap: shutdowns %d (first at +%lld ms)\n", c.shutdowns, rel(c.shutdownMs, c.gapFrom));
    CHECK(c.shutdowns == 1, "shutdowns %d", c.shutdowns);
    CHECK(b.blocks == 0 && a.blocks == 0, "blocked");

    // a 40 s stall outlasts the 16 s hold: the hold is renewed, the start never unblocks before samples resume
    Run d;
    d.converterOn = true;
    d.gapFrom = 20000, d.gapTo = 60000;
    d.go(150000);
    std::printf("40 s gap: shutdowns %d, unheld %llu ms, restarts %d\n", d.shutdowns,
                (unsigned long long) d.openMs, d.restarts);
    CHECK(d.shutdowns == 3, "shutdowns %d", d.shutdowns);
    CHECK(d.openMs == 0, "start unblocked for %llu ms during the stall", (unsigned long long) d.openMs);
    CHECK(d.restarts == 0, "restart before 60 s of stall");
}

// a slow but legitimate calibration (3 s) after a late start is not a stall
void test_slow_calibration_ok() {
    Run r;
    r.startMs = 19750;
    r.calNeeded = 3000;
    r.go(r.startMs + 60000);
    CHECK(r.resets == 0 && r.logs == 0 && r.restarts == 0 && r.blocks == 0, "slow calibration flagged");
}

} // namespace

int main(int argc, char **argv) {
    const struct { const char *name; void (*fn)(); } tests[] = {
            {"late_start", test_late_start},
            {"calibration_stuck", test_calibration_stuck},
            {"calibration_no_progress", test_calibration_no_progress},
            {"dead_adc", test_dead_adc},
            {"transient_and_sustained_stall", test_transient_and_sustained_stall},
            {"slow_calibration_ok", test_slow_calibration_ok},
    };
    for (auto &t: tests)
        if (argc < 2 || std::strstr(t.name, argv[1])) {
            std::printf("--- %s\n", t.name);
            t.fn();
        }
    if (g_fail) {
        std::printf("adc-stall-test: %d check(s) failed\n", g_fail);
        return 1;
    }
    std::printf("adc-stall-test: all passed\n");
    return 0;
}
