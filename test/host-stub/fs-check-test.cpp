// Host test: ADC_Sampler corrects a sensor's notch/comb/detector rate from its counted samples when the ADC
// reported a wrong rate at begin() (flat 2026-12-04: INA226 boot measurement 1689 SPS, real ~1473).
//   test/host-stub/host-tests.sh fs-check-test
#include "adc/sampling.h"
#include "sim_alloc.h"

#include <cmath>
#include <cstdio>

time_us loopWallClockUs_ = 0;
volatile uint32_t loopWallTicks_ = 0;
SimRtAlloc g_simRtAlloc{};

namespace {
int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("  FAIL %s: ", #c); std::printf(__VA_ARGS__); std::printf("\n"); ++g_fail; } } while (0)

// one channel, a sample every 1/fsTrue s, reports fsReported; a 100 Hz tone on a DC level, or with hopUs a tone that
// jumps to a pseudo-random 80-140 Hz every hopUs (a noise peak that moves between detector blocks)
struct ToneADC : AsyncADC<float> {
    float fsTrue, fsReported, dc, amp;
    double next = 0; // us
    uint64_t hopUs = 0;
    uint32_t rng = 1;
    double ph = 0, hz = 100, lastT = 0;
    ToneADC(float fsTrue, float fsReported, float dc, float amp) : fsTrue(fsTrue), fsReported(fsReported), dc(dc), amp(amp) {}
    AdcReadMode readMode() const override { return AdcReadMode::MuxedRoundRobin; }
    bool init(const ConfFile &) override { return true; }
    void deinit() override {}
    void startReading(uint8_t) override {}
    bool hasData() override { return (double) wallClockUs() >= next; }
    float getSample() override {
        const time_us t = wallClockUs();
        while (next <= (double) t) next += 1e6 / fsTrue; // conversions keep their own clock
        if (hopUs && (uint64_t) lastT / hopUs != t / hopUs) rng = rng * 1664525u + 1013904223u, hz = 80 + 60 * (rng >> 8) / 16777216.0;
        ph += 2 * M_PI * hz * ((double) t - lastT) * 1e-6;
        lastT = (double) t;
        return dc + amp * (float) sin(ph);
    }
    void setMaxExpectedVoltage(uint8_t, float) override {}
    float getInputImpedance(uint8_t) override { return 1e6f; }
    float getSamplingRate(uint8_t) override { return fsReported; }
};

struct Res { float voutFs, vinFs, notchHz, vinL; };

Res run(float voutReported, uint64_t haltFromUs = 0, uint64_t haltToUs = 0, uint64_t hopUs = 0) {
    ToneADC ina(1473.f, voutReported, 25.f, 0.2f), esp(458.3f, 458.3f, 60.f, 0.4f);
    ina.hopUs = esp.hopUs = hopUs;
    ADC_Sampler sampler;
    CalibrationConstraints c{.maxAbsValue = 100.f, .maxStddev = 2.f, .calibrateOffset = false};
    auto vin = (const PhysicalSensor *) sampler.addSensor(&esp, SensorParams{0, {1.f, 0.f}, c, "vin", ' ', false}, 100.f, 10);
    auto vout = (const PhysicalSensor *) sampler.addSensor(&ina, SensorParams{0, {1.f, 0.f}, c, "vout", ' ', false}, 100.f, 10);
    sampler.configureNotch(true, 100.f, 20.f, -15.f, 3);
    sampler.setRippleSource(vout);
    const time_us t0 = 1000000;
    setWallClockUs(t0);
    sampler.begin();
    ina.next = esp.next = ina.lastT = esp.lastT = (double) t0;
    for (time_us t = t0; t < t0 + 60000000; t = (time_us) std::ceil(std::min(ina.next, esp.next))) {
        if (sampler.halted) t = std::max(t, (time_us) (t0 + haltToUs));
        setWallClockUs(t);
        sampler.halted = haltToUs && t >= t0 + haltFromUs && t < t0 + haltToUs;
        sampler.update();
    }
    return {vout->notchFs, vin->notchFs, sampler.getNotchFreq(), vin->comb ? vin->comb->length() : 0.f};
}

void report(const char *what, const Res &r) {
    std::printf("%s: vout fs %.1f, vin fs %.1f, notch %.1f Hz, vin comb L %.2f\n", what, r.voutFs, r.vinFs, r.notchHz, r.vinL);
}

// the flat case: vout reported 1689, delivers 1473
void test_wrong_reported_rate() {
    const Res r = run(1689.f);
    report("vout reported 1689, real 1473", r);
    CHECK(fabsf(r.voutFs / 1473.f - 1.f) < 0.005f, "vout fs %.1f", r.voutFs);
    CHECK(r.vinFs == 458.3f, "vin fs %.1f", r.vinFs);
    CHECK(fabsf(r.notchHz - 100.f) < 1.5f, "notch %.1f", r.notchHz);
    CHECK(fabsf(r.vinL / (458.3f / 100.f) - 1.f) < 0.015f, "vin L %.2f", r.vinL);
}

// a correct rate is left alone
void test_right_rate() {
    const Res r = run(1473.f);
    report("vout reported 1473", r);
    CHECK(r.voutFs == 1473.f && r.vinFs == 458.3f, "fs changed");
    CHECK(fabsf(r.notchHz - 100.f) < 1.5f, "notch %.1f", r.notchHz);
}

// a rate within the 2 % band is left alone (fry: 511.8 reported vs ~511.5 counted)
void test_small_error() {
    const Res r = run(1473.f * 1.015f);
    report("vout reported +1.5 %", r);
    CHECK(r.voutFs == 1473.f * 1.015f, "vout fs %.1f", r.voutFs);
}

// a 7 s halt (no samples) inside a window must not be read as a low rate
void test_halt() {
    const Res r = run(1473.f, 15000000, 22000000);
    report("7 s halt, right rate", r);
    CHECK(r.voutFs == 1473.f && r.vinFs == 458.3f, "fs changed by a halt");
}

// a peak that jumps every 0.5 s passes the SNR gate but never holds for two blocks: the notch stays put
void test_hopping_peak() {
    const Res r = run(1473.f, 0, 0, 500000);
    report("peak hopping every 0.5 s", r);
    CHECK(r.notchHz == 100.f, "notch moved to %.1f", r.notchHz);
}

} // namespace

int main() {
    test_wrong_reported_rate();
    test_right_rate();
    test_small_error();
    test_halt();
    test_hopping_peak();
    std::printf(g_fail ? "FAILED (%d)\n" : "OK\n", g_fail);
    return g_fail ? 1 : 0;
}
