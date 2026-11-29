// Host test: the real ADC_Sampler calibration and its progress-based stall check (calibrationStuckRt) with
// AdcStallGuard acting on it, as loopRT does. One sampler.update() per mux conversion.
//   test/host-stub/host-tests.sh calib-stall-test
#include "adc/sampling.h"
#include "adc/adc_stall.h"
#include "sim_alloc.h"

#include <cstdio>
#include <cstring>

// the guard's calibration input; -DCALIB_STALL_IN(s,t)='(s).calibrationRunUs(t)/1000' ran this against 23b1b437
#ifndef CALIB_STALL_IN
#define CALIB_STALL_IN(s, t) (s).calibrationStuckRt(t)
#endif

time_us loopWallClockUs_ = 0;
volatile uint32_t loopWallTicks_ = 0;
SimRtAlloc g_simRtAlloc{};

namespace {
int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("  FAIL %s: ", #c); std::printf(__VA_ARGS__); std::printf("\n"); ++g_fail; } } while (0)

// ADS1115-like muxed ADC: 128 SPS shared by 4 channels; `deadFromUs` stops conversions
struct MuxADC : AsyncADC<float> {
    uint8_t ch = 0;
    time_us deadFromUs = UINT64_MAX;
    AdcReadMode readMode() const override { return AdcReadMode::MuxedRoundRobin; }
    bool init(const ConfFile &) override { return true; }
    void deinit() override {}
    void startReading(uint8_t c) override { ch = c; }
    bool hasData() override { return wallClockUs() < deadFromUs; }
    float getSample() override { return ch == 1 ? 0.f : ch == 3 ? 27.f : 60.f; }
    void setMaxExpectedVoltage(uint8_t, float) override {}
    float getInputImpedance(uint8_t) override { return 1e6f; }
    float getSamplingRate(uint8_t) override { return 128.f / 4; }
};

struct Result {
    long long doneMs = -1, restartMs = -1, firstRecalMs = -1;
    int recals = 0;
};

// intervalUs: time per conversion (7813 = nominal 128 SPS); restartEveryUs: someone restarts the calibration
Result run(uint64_t intervalUs, time_us deadFromUs = UINT64_MAX, uint64_t restartEveryUs = 0,
           time_us haltFromUs = 0, time_us haltToUs = 0, int nSensors = 4) {
    MuxADC adc;
    adc.deadFromUs = deadFromUs;
    ADC_Sampler sampler;
    sampler.notchAdaptive = false;
    for (int i = 0; i < nSensors; ++i) {
        CalibrationConstraints c{.maxAbsValue = i == 1 ? 1.6f : 100.f, .maxStddev = 2.f, .calibrateOffset = i == 1};
        sampler.addSensor(&adc, SensorParams{(uint8_t) i, {1.f, 0.f}, c, "probe", ' ', false}, 100.f, 10);
    }
    const time_us t0 = 1000000;
    setWallClockUs(t0);
    sampler.begin();
    sampler.startCalibration();
    AdcStallGuard guard;
    guard.begin(t0 / 1000);
    time_us sample = 0, lastRestart = t0;
    Result r;
    for (time_us t = t0 + intervalUs; t < t0 + 200000000; t += intervalUs) {
        setWallClockUs(t);
        sampler.halted = haltToUs && t >= haltFromUs && t < haltToUs;
        if (restartEveryUs && t - lastRestart >= restartEveryUs) lastRestart = t, sampler.startCalibration();
        const auto ret = sampler.update();
        if (sampler.halted) continue;
        if (ret == ADC_Sampler::UpdateRet::NewData) sample = t;
        const uint8_t a = guard.step({t / 1000, CALIB_STALL_IN(sampler, t), ret == ADC_Sampler::UpdateRet::AdcError,
                                      ret == ADC_Sampler::UpdateRet::NewData, sampler.isCalibrating(), sample != 0,
                                      sample && t - sample > 200000, false});
        if (!restartEveryUs && !sampler.isCalibrating() && r.doneMs < 0) {
            r.doneMs = (long long) ((t - t0) / 1000);
            if (deadFromUs == UINT64_MAX) break;
        }
        if (a & AdcStallGuard::Recalibrate) {
            if (r.firstRecalMs < 0) r.firstRecalMs = (long long) ((t - t0) / 1000);
            ++r.recals, sampler.resetPeripherals(), sampler.startCalibration();
        }
        if (a & AdcStallGuard::Restart) {
            r.restartMs = (long long) ((t - t0) / 1000);
            break;
        }
    }
    return r;
}

// a healthy slow mux takes ~9.4-14 s to calibrate: it must complete without a stall
void test_slow_mux() {
    for (uint64_t us: {7813ull, 8623ull, 9000ull, 12000ull}) {
        const Result r = run(us);
        std::printf("mux %llu us/conversion: done %lld ms, recals %d, restart %lld\n", (unsigned long long) us,
                    r.doneMs, r.recals, r.restartMs);
        CHECK(r.doneMs > 0 && r.recals == 0 && r.restartMs < 0, "slow mux at %llu us", (unsigned long long) us);
    }
}

// the ADC stops in the middle of the calibration: stall within a few seconds, restart within the bound
void test_dead_mid_calibration() {
    const Result r = run(7813, 3000000);
    std::printf("dead at 2 s: first recal %lld ms, recals %d, restart %lld ms\n", r.firstRecalMs, r.recals, r.restartMs);
    CHECK(r.doneMs < 0, "completed");
    CHECK(r.firstRecalMs >= 2000 && r.firstRecalMs <= 2000 + 2000, "first recal %lld", r.firstRecalMs);
    CHECK(r.restartMs > 0 && r.restartMs <= 2000 + 80000, "restart %lld", r.restartMs);
}

// no samples while something restarts the calibration every 9 s: still a stall, still a restart
void test_repeated_starts_without_samples() {
    const Result r = run(7813, 0, 9000000);
    std::printf("dead, calibration restarted every 9 s: first recal %lld ms, restart %lld ms\n", r.firstRecalMs,
                r.restartMs);
    CHECK(r.restartMs > 0 && r.restartMs <= 90000, "restart %lld", r.restartMs);
}

// a 15 s halt (OTA) in the middle of the calibration is not a stall
void test_halt_mid_calibration() {
    const Result r = run(7813, UINT64_MAX, 0, 3000000, 18000000);
    std::printf("15 s halt: done %lld ms, recals %d\n", r.doneMs, r.recals);
    CHECK(r.doneMs > 0 && r.recals == 0 && r.restartMs < 0, "halt");
}

// one sensor delivering 1 SPS (nominal 32): progress every second, but past the total limit (~15.8 s)
void test_slow_progress_past_max() {
    const Result r = run(1000000, UINT64_MAX, 0, 0, 0, 1);
    std::printf("1 SPS: done %lld ms, first recal %lld ms, recals %d, restart %lld ms\n", r.doneMs, r.firstRecalMs,
                r.recals, r.restartMs);
    CHECK(r.firstRecalMs >= 10000 && r.firstRecalMs <= 18000, "first recal %lld", r.firstRecalMs);
    CHECK(r.restartMs > 0 && r.restartMs <= 18000 + 60000 + 18000, "restart %lld", r.restartMs);
}

} // namespace

int main(int argc, char **argv) {
    const struct { const char *name; void (*fn)(); } tests[] = {
            {"slow_mux", test_slow_mux},
            {"dead_mid_calibration", test_dead_mid_calibration},
            {"repeated_starts_without_samples", test_repeated_starts_without_samples},
            {"halt_mid_calibration", test_halt_mid_calibration},
            {"slow_progress_past_max", test_slow_progress_past_max},
    };
    for (auto &t: tests)
        if (argc < 2 || std::strstr(t.name, argv[1])) {
            std::printf("--- %s\n", t.name);
            t.fn();
        }
    if (g_fail) {
        std::printf("calib-stall-test: %d check(s) failed\n", g_fail);
        return 1;
    }
    std::printf("calib-stall-test: all passed\n");
    return 0;
}
