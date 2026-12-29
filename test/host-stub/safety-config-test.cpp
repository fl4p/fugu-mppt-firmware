// Setup-time safety checks: limits.conf values must be positive and finite (Limits), and a sensor's ADC channel
// must fit the sampler's channel table.
#include "control/mppt.h"

#include <cstdio>
#include <functional>

time_us loopWallClockUs_ = 0;
volatile uint32_t loopWallTicks_ = 0;

static int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("  FAIL %s: ", #c); std::printf(__VA_ARGS__); std::printf("\n"); ++g_fail; } } while (0)

static bool throws(const std::function<void()> &f) {
    try { f(); } catch (const std::exception &) { return true; }
    return false;
}

static ConfFile limits() {
    ConfFile l;
    for (auto [k, v] : {std::pair{"vin_min", "10.5"}, {"hv_max", "85"}, {"lv_max", "60"}, {"hv_i_max", "30"},
                        {"lv_i_max", "32"}, {"iout_short", "6"}, {"p_max", "1000"}, {"temp_max", "90"},
                        {"temp_derate", "70"}})
        l.set(k, v);
    return l;
}

struct OneChADC : AsyncADC<float> {
    AdcReadMode readMode() const override { return AdcReadMode::MuxedRoundRobin; }
    bool init(const ConfFile &) override { return true; }
    void deinit() override {}
    void startReading(uint8_t) override {}
    bool hasData() override { return false; }
    float getSample() override { return 0.f; }
    void setMaxExpectedVoltage(uint8_t, float) override {}
    float getInputImpedance(uint8_t) override { return 1e6f; }
    float getSamplingRate(uint8_t) override { return 32.f; }
};

int main() {
    CHECK(!throws([] { Limits l(limits(), false); }), "the fmetal limits pass");
    for (const char *k : {"hv_max", "lv_max", "hv_i_max", "lv_i_max", "iout_short", "p_max", "temp_max", "temp_derate",
                          "vin_min"})
        for (const char *v : {"nan", "inf", "-inf"}) {
            ConfFile l = limits();
            l.set(k, v);
            CHECK(throws([&] { Limits x(l, false); }), "%s=%s accepted", k, v);
        }
    for (const char *k : {"lv_max", "lv_i_max", "iout_short", "p_max"})
        for (const char *v : {"0", "-1"}) {
            ConfFile l = limits();
            l.set(k, v);
            CHECK(throws([&] { Limits x(l, false); }), "%s=%s accepted", k, v);
        }

    OneChADC adc;
    for (int ch : {0, 9, 10, 255}) {
        ADC_Sampler s;
        const bool t = throws([&] {
            s.addSensor(&adc, SensorParams{(uint8_t) ch, {1.f, 0.f}, CalibrationConstraints{}, "probe", ' ', false},
                        100.f, 10);
        });
        CHECK(t == (ch >= 10), "adc channel %d %s", ch, t ? "rejected" : "accepted");
    }

    std::printf(g_fail ? "%d FAILED\n" : "all passed\n", g_fail);
    return g_fail != 0;
}
