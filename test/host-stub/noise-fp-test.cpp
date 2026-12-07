// Host test: noise fingerprint (NoiseFp, DecisionNoise, ripple detector h2/h1) on synthetic signals: known tone and
// harmonic, known white noise, spike injection, windows across a filter change or calibration, tracker crossings.
//   test/host-stub/host-tests.sh noise-fp-test
#include "adc/noise_fp.h"
#include "sim_alloc.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <random>

time_us loopWallClockUs_ = 0;
volatile uint32_t loopWallTicks_ = 0;
SimRtAlloc g_simRtAlloc{};

namespace {
int g_fail = 0;
#define CHECK(c, ...) do { if (!(c)) { std::printf("  FAIL %s: ", #c); std::printf(__VA_ARGS__); std::printf("\n"); ++g_fail; } } while (0)

// one channel at fs: dc + a1 sin(f) + a2 sin(2f) + N(0, sd), sample k in spikes gets +spike
struct SigADC : AsyncADC<float> {
    float fs, dc, f, a1, a2, sd;
    double next = 0, t = 0;
    uint64_t k = 0;
    std::mt19937 rng{7};
    std::normal_distribution<float> nd{0.f, 1.f};
    std::vector<uint64_t> spikes;
    float spike = 0;
    SigADC(float fs, float dc, float f, float a1, float a2, float sd) : fs(fs), dc(dc), f(f), a1(a1), a2(a2), sd(sd) {}
    AdcReadMode readMode() const override { return AdcReadMode::MuxedRoundRobin; }
    bool init(const ConfFile &) override { return true; }
    void deinit() override {}
    void startReading(uint8_t) override {}
    bool hasData() override { return (double) wallClockUs() >= next; }
    float getSample() override {
        const double ts = k / (double) fs;
        next += 1e6 / fs;
        float v = dc + a1 * (float) sin(2 * M_PI * f * ts) + a2 * (float) sin(2 * M_PI * 2 * f * ts + 0.7) + sd * nd(rng);
        if (std::binary_search(spikes.begin(), spikes.end(), k)) v += spike;
        ++k;
        return v;
    }
    void setMaxExpectedVoltage(uint8_t, float) override {}
    float getInputImpedance(uint8_t) override { return 1e6f; }
    float getSamplingRate(uint8_t) override { return fs; }
};

struct Rig {
    ADC_Sampler sampler;
    SigADC adc;
    const PhysicalSensor *s;
    NoiseFp fp{};
    DecisionNoise dn{};
    time_us t = 1000000;
    uint32_t lastTick = 0;

    Rig(float fs, float f, float a1, float a2, float sd, uint8_t rippleMode = 1, float despike = 8)
        : adc(fs, 25.f, f, a1, a2, sd) {
        CalibrationConstraints c{.maxAbsValue = 100.f, .maxStddev = 2.f, .calibrateOffset = false};
        s = (const PhysicalSensor *) sampler.addSensor(&adc, SensorParams{0, {1.f, 0.f}, c, "vout", 'V', false}, 100.f, 10);
        sampler.configureNotch(true, 100.f, 20.f, -15.f, rippleMode);
        sampler.configureDespike(despike);
        sampler.setRippleSource(s);
        setWallClockUs(t);
        sampler.begin();
        adc.next = (double) t;
    }

    // runs for us, a fingerprint tick every 3 s as loopLF does; at() once atUs into the run
    template<class F>
    void run(uint64_t us, uint64_t atUs, F at) {
        const time_us end = t + us, tAt = t + atUs;
        bool fired = !atUs;
        while (t < end) {
            t = (time_us) std::ceil(adc.next);
            setWallClockUs(t);
            sampler.update();
            if (!fired && t >= tAt) at(), fired = true;
            const uint32_t ms = (uint32_t) (t / 1000);
            if (ms - lastTick >= 3000) fp.tick(sampler, dn, ms), lastTick = ms;
        }
    }
    void run(uint64_t us) { run(us, 0, [] {}); }
};

// E|x - median5| of iid N(0,1), the window the sample sits in at its newest position (as med3.next())
float residUnit() {
    std::mt19937 r{11};
    std::normal_distribution<float> nd{0.f, 1.f};
    float w[5]{}, sum = 0;
    const int n = 400000;
    for (int i = 0; i < n + 5; ++i) {
        for (int j = 0; j < 4; ++j) w[j] = w[j + 1];
        w[4] = nd(r);
        if (i < 5) continue;
        float c[5];
        std::copy(w, w + 5, c);
        std::nth_element(c, c + 2, c + 5);
        sum += fabsf(w[4] - c[2]);
    }
    return sum / n;
}

void test_tone_and_harmonic() {
    Rig r(1473.f, 100.f, 0.2f, 0.06f, 0.002f); // h2/h1 = 0.3
    r.run(20000000);
    const float h = r.sampler.rippleDet.h21();
    std::printf("tone 100 Hz, h2/h1 0.30 at 1473 sps: hz %.2f snr %.0f steady %u h21 %.3f\n", r.sampler.rippleLastHz_[0],
                r.sampler.rippleSnr, r.sampler.rippleHeld_, h);
    CHECK(fabsf(r.sampler.rippleLastHz_[0] - 100.f) < 0.3f, "hz %.2f", r.sampler.rippleLastHz_[0]);
    CHECK(r.sampler.rippleSnr > 100.f, "snr %.0f", r.sampler.rippleSnr);
    CHECK(r.sampler.rippleHeld_ >= 20, "steady %u", r.sampler.rippleHeld_);
    CHECK(fabsf(h / 0.3f - 1.f) < 0.1f, "h21 %.3f", h);

    // 4f > fs: the harmonic is above Nyquist, n/a
    Rig q(458.3f, 120.f, 0.2f, 0.06f, 0.002f);
    q.run(10000000);
    std::printf("tone 120 Hz at 458 sps: hz %.2f h21 %.3f (n/a)\n", q.sampler.rippleLastHz_[0], q.sampler.rippleDet.h21());
    CHECK(fabsf(q.sampler.rippleLastHz_[0] - 120.f) < 0.3f, "hz %.2f", q.sampler.rippleLastHz_[0]);
    CHECK(std::isnan(q.sampler.rippleDet.h21()), "h21 %.3f", q.sampler.rippleDet.h21());

    // a peak in the band-edge bin (140 Hz) has no interpolated f: h2/h1 n/a
    Rig e(1473.f, 139.6f, 0.2f, 0.06f, 0.002f);
    e.run(10000000);
    std::printf("tone 139.6 Hz (edge bin): hz %.2f h21 %.3f (n/a)\n", e.sampler.rippleLastHz_[0], e.sampler.rippleDet.h21());
    CHECK(std::isnan(e.sampler.rippleDet.h21()), "h21 %.3f at the band edge", e.sampler.rippleDet.h21());

    // no tone: steadiness stays 0
    Rig z(1473.f, 100.f, 0.f, 0.f, 0.01f);
    z.run(10000000);
    std::printf("noise only: snr %.1f steady %u\n", z.sampler.rippleSnr, z.sampler.rippleHeld_);
    CHECK(z.sampler.rippleHeld_ == 0, "steady %u", z.sampler.rippleHeld_);
}

void test_noise_level() {
    const float u = residUnit();
    for (float sd: {0.005f, 0.02f}) {
        Rig r(512.f, 100.f, 0.f, 0.f, sd);
        r.run(130000000);
        const auto &c = r.fp.ch[0];
        std::printf("white noise sd %.3f: resid %.5f (expect %.5f) n %u kept %u dropped %u\n", sd, c.resid, u * sd,
                    (unsigned) c.n, r.fp.kept, r.fp.dropped);
        CHECK(r.fp.kept >= 1, "kept %u", r.fp.kept);
        CHECK(fabsf(c.resid / (u * sd) - 1.f) < 0.06f, "resid %.5f vs %.5f", c.resid, u * sd);
        CHECK(fabsf((float) c.n / (512.f * 60.f) - 1.f) < 0.06f, "n %u", (unsigned) c.n);
        CHECK(c.spikes * 1000 < c.n, "spikes %u", (unsigned) c.spikes); // k = 8 clips a few Gaussian tails
    }
    // despike off: the residual is still measured
    Rig r(512.f, 100.f, 0.f, 0.f, 0.01f, 1, 0);
    r.run(130000000);
    std::printf("despike off: resid %.5f (expect %.5f)\n", r.fp.ch[0].resid, u * 0.01f);
    CHECK(fabsf(r.fp.ch[0].resid / (u * 0.01f) - 1.f) < 0.06f, "resid %.5f", r.fp.ch[0].resid);
    CHECK(!NoiseFp::spikesValid(*r.s), "spikes reported with despike off");
    r.sampler.configureDespike(8);
    CHECK(NoiseFp::spikesValid(*r.s), "spikes n/a with despike on");
}

void test_spikes() {
    Rig ctl(512.f, 100.f, 0.f, 0.f, 0.005f); // same noise, no spikes
    ctl.run(130000000);
    Rig r(512.f, 100.f, 0.f, 0.f, 0.005f);
    // 25 single-sample spikes of 1 V spread over 60..115 s (sample index), inside the second window
    for (int i = 0; i < 25; ++i) r.adc.spikes.push_back((uint64_t) (512 * (62 + 2 * i)));
    r.adc.spike = 1.f;
    r.run(130000000);
    const uint32_t sp = r.fp.ch[0].spikes, base = ctl.fp.ch[0].spikes;
    std::printf("25 spikes: kept %u, clips in the last window %u (without spikes %u)\n", r.fp.kept, (unsigned) sp,
                (unsigned) base);
    CHECK(r.fp.kept == 2, "kept %u", r.fp.kept);
    CHECK(sp >= 25 && sp <= 25 + base, "spikes %u", (unsigned) sp);
}

void test_filter_change_invalidates() {
    Rig r(512.f, 100.f, 0.f, 0.f, 0.005f);
    r.run(62000000); // first window kept
    const uint16_t k0 = r.fp.kept, d0 = r.fp.dropped;
    const uint32_t v0 = r.sampler.filtVer();
    r.run(60000000, 20000000, [&] { r.sampler.bumpFiltVer(); }); // a retune 20 s into the next window
    std::printf("filter change: kept %u -> %u, dropped %u -> %u, filt_ver %u -> %u\n", k0, r.fp.kept, d0, r.fp.dropped,
                (unsigned) v0, (unsigned) r.sampler.filtVer());
    CHECK(r.fp.kept == k0 && r.fp.dropped == d0 + 1, "kept %u dropped %u", r.fp.kept, r.fp.dropped);
    r.run(61000000);
    CHECK(r.fp.kept == k0 + 1 && r.fp.ver == r.sampler.filtVer(), "next window not kept (%u)", r.fp.kept);

    // a calibration (sensor reset) inside a window drops it and bumps filt_ver
    const uint16_t k1 = r.fp.kept, d1 = r.fp.dropped;
    const uint32_t v1 = r.sampler.filtVer();
    r.run(60000000, 10000000, [&] { r.sampler.startCalibration(); });
    std::printf("calibration: kept %u -> %u, dropped %u -> %u, filt_ver +%u\n", k1, r.fp.kept, d1, r.fp.dropped,
                (unsigned) (r.sampler.filtVer() - v1));
    CHECK(r.fp.kept == k1 && r.fp.dropped == d1 + 1, "kept %u dropped %u", r.fp.kept, r.fp.dropped);
    CHECK(r.sampler.filtVer() - v1 >= 2, "filt_ver +%u", (unsigned) (r.sampler.filtVer() - v1));
}

// a channel that stops delivering samples keeps a frozen despikeScale: its residual must read NaN, the others stay
void test_stalled_channel() {
    SigADC a(512.f, 25.f, 100.f, 0.f, 0.f, 0.005f), b(458.f, 2.f, 100.f, 0.f, 0.f, 0.01f);
    ADC_Sampler sampler;
    CalibrationConstraints c{.maxAbsValue = 100.f, .maxStddev = 2.f, .calibrateOffset = false};
    sampler.addSensor(&b, SensorParams{0, {1.f, 0.f}, c, "iout", 'A', false}, 100.f, 10);
    auto v = (const PhysicalSensor *) sampler.addSensor(&a, SensorParams{0, {1.f, 0.f}, c, "vout", 'V', false}, 100.f, 10);
    sampler.configureNotch(true, 100.f, 20.f, -15.f, 1);
    sampler.configureDespike(8);
    sampler.setRippleSource(v);
    time_us t = 1000000;
    setWallClockUs(t);
    sampler.begin();
    a.next = b.next = (double) t;
    NoiseFp fp{};
    DecisionNoise dn{};
    uint32_t last = 0;
    for (; t < 200000000; ) {
        if (t >= 65000000) b.next = 1e18; // iout stalls in the second window
        t = (time_us) std::ceil(std::min(a.next, b.next));
        setWallClockUs(t);
        sampler.update();
        const uint32_t ms = (uint32_t) (t / 1000);
        if (ms - last >= 3000) fp.tick(sampler, dn, ms), last = ms;
    }
    std::printf("stalled iout: kept %u, iout resid %.5f n %u, vout resid %.5f n %u\n", fp.kept, fp.ch[0].resid,
                (unsigned) fp.ch[0].n, fp.ch[1].resid, (unsigned) fp.ch[1].n);
    CHECK(fp.kept >= 2, "kept %u", fp.kept);
    CHECK(std::isnan(fp.ch[0].resid) && fp.ch[0].n < NoiseFp::MinN, "stalled resid %.5f n %u", fp.ch[0].resid,
          (unsigned) fp.ch[0].n);
    CHECK(std::isfinite(fp.ch[1].resid) && fp.ch[1].n > 30000, "vout resid %.5f", fp.ch[1].resid);
}

// a window end read on another core can be a little ahead of now
void test_age() {
    CHECK(NoiseFp::ageS(5000, 5001) == 0, "age ahead %ld", NoiseFp::ageS(5000, 5001));
    CHECK(NoiseFp::ageS(5000, 0) == -1, "age none");
    CHECK(NoiseFp::ageS(65000, 5000) == 60, "age %ld", NoiseFp::ageS(65000, 5000));
}

// the tracker's power at 1 kHz: P0 + N(0, sdTick); period means over 500 ms, dP sd = sqrt(2/n) sdTick
void test_tracker_crossings() {
    ADC_Sampler empty;
    NoiseFp fp{};
    DecisionNoise dn{};
    std::mt19937 rng{3};
    std::normal_distribution<float> nd{0.f, 1.f};
    const float P0 = 500.f, sdDp = 0.39f, sdTick = sdDp * sqrtf(501.f / 2.f);
    double xr = 0, sd = 0;
    int w = 0;
    uint16_t duty = 1000;
    for (uint32_t ms = 1000; ms < 1000 + 1800000; ++ms) {
        dn.tick(1, P0 + sdTick * nd(rng), duty, 1, ms);
        if (ms % 3000 == 0) {
            const uint16_t k = fp.kept;
            fp.tick(empty, dn, ms);
            if (fp.kept != k && fp.dec[0].tMs == fp.tMs) xr += fp.dec[0].xr, sd += fp.dec[0].sd, ++w;
        }
    }
    // slow-mode threshold at 500 W: |dP| >= 0.5 W
    const float expect = erfcf(0.5f / sdDp / sqrtf(2.f));
    std::printf("tracker: %d windows, n %u, sd(dP0) %.3f (expect %.3f), cross %.3f (expect %.3f), lost %u\n", w,
                fp.dec[0].n, sd / w, sdDp, xr / w, expect, (unsigned) fp.lost);
    CHECK(w >= 28, "windows %d", w);
    CHECK(fabs(sd / w / sdDp - 1) < 0.05, "sd %.3f", sd / w);
    CHECK(fabs(xr / w - expect) < 0.03, "cross %.3f vs %.3f", xr / w, expect);
    CHECK(fp.dec[0].n >= 110 && fp.dec[0].n <= 121, "pairs %u", fp.dec[0].n);
    CHECK(fp.dec[1].tMs == 0, "hold mode reported");
    CHECK(fp.lost == 0, "lost %u", (unsigned) fp.lost);

    // a duty moving 2 counts per period (> DutyTol over the pair): no pairs; a mode or version change drops the pair
    DecisionNoise d2{};
    uint32_t ms = 1000;
    for (int i = 0; i < 20000; ++i, ++ms) d2.tick(1, P0, (uint16_t) (1000 + ms / 250), 1, ms);
    std::printf("moving duty: pairs %u\n", (unsigned) d2.head());
    CHECK(d2.head() == 0, "pairs %u at a moving duty", (unsigned) d2.head());
    // filt_ver and power step together at 5 s: no pair spans it
    DecisionNoise d3{};
    ms = 1000;
    for (int i = 0; i < 10000; ++i, ++ms) d3.tick(1, i < 5000 ? P0 : P0 + 10, 1000, i < 5000 ? 1 : 2, ms);
    const uint32_t h = d3.head();
    std::printf("version change at 5 s: pairs %u (expect 2 x 8)\n", (unsigned) h);
    CHECK(h == 16, "pairs %u", (unsigned) h);
    for (uint32_t i = 0; i < h; ++i) CHECK(fabsf(d3.ring[i % DecisionNoise::N].dP) < 1e-3f, "dP across a version change");
    // a mode change drops the pair the same way
    DecisionNoise d5{};
    ms = 1000;
    for (int i = 0; i < 10000; ++i, ++ms) d5.tick(i < 5000 ? 1 : 2, i < 5000 ? P0 : P0 + 10, 1000, 1, ms);
    std::printf("mode change at 5 s: pairs %u\n", (unsigned) d5.head());
    CHECK(d5.head() == 16, "pairs %u", (unsigned) d5.head());
    for (uint32_t i = 0; i < d5.head(); ++i) CHECK(fabsf(d5.ring[i % DecisionNoise::N].dP) < 1e-3f, "dP across a mode change");
    CHECK(d5.mode[15] == 2 && d5.mode[0] == 1, "modes %u %u", d5.mode[0], d5.mode[15]);
    // a tick gap (> 100 ms) restarts the period
    DecisionNoise d4{};
    for (ms = 1000; ms < 3000; ++ms) d4.tick(1, P0, 1000, 1, ms);
    const uint32_t h4 = d4.head();
    d4.tick(1, P0 + 50, 1000, 1, ms + 400);
    for (ms += 401; ms < 5000; ++ms) d4.tick(1, P0, 1000, 1, ms);
    std::printf("gap: pairs %u -> %u\n", (unsigned) h4, (unsigned) d4.head());
    CHECK(d4.head() > h4, "no pairs after the gap");
    for (uint32_t i = h4; i < d4.head(); ++i) CHECK(fabsf(d4.ring[i % DecisionNoise::N].dP) < 1e-3f, "dP across a gap");
}

} // namespace

int main() {
    test_tone_and_harmonic();
    test_noise_level();
    test_spikes();
    test_filter_change_invalidates();
    test_stalled_channel();
    test_age();
    test_tracker_crossings();
    std::printf(g_fail ? "FAILED (%d)\n" : "OK\n", g_fail);
    return g_fail ? 1 : 0;
}
