#include "noise_fp.h"

NoiseFp noiseFp{};

void NoiseFp::restart(const ADC_Sampler &s, uint32_t nowMs) {
    t0_ = nowMs, ver0_ = s.filtVer(), snaps_ = 0, bad_ = false;
    uint8_t i = 0;
    for (auto *x: s.realSensors) {
        if (i >= MaxS) break;
        rSum_[i] = 0, trips0_[i] = x->despikeTrips, n0_[i] = x->numSamples;
        ++i;
    }
    for (uint8_t m = 0; m < 2; ++m) s1_[m] = s2_[m] = 0, dn_[m] = dx_[m] = 0;
}

void NoiseFp::tick(const ADC_Sampler &s, const DecisionNoise &d, uint32_t nowMs) {
    constexpr uint32_t N = DecisionNoise::N;
    const uint32_t h = d.head();
    if (h - tail_ >= N) lost += h - tail_ - (N - 1), tail_ = h - (N - 1);
    for (; tail_ != h; ++tail_) {
        const DecisionNoise::Pair e = d.ring[tail_ % N];
        const uint8_t m = d.mode[tail_ % N] - 1;
        std::atomic_thread_fence(std::memory_order_acquire);
        if (d.head() - tail_ >= N) { // the RT task may have rewritten the slot while it was read
            ++lost;
            continue;
        }
        if (m > 1) continue;
        s1_[m] += e.dP, s2_[m] += e.dP * e.dP, ++dn_[m], dx_[m] += Tracker::slowCross(e.dP, e.p);
    }

    if (!t0_) return restart(s, nowMs);
    if (s.isCalibrating() || s.halted || s.filtVer() != ver0_) bad_ = true;
    uint8_t i = 0;
    for (auto *x: s.realSensors) {
        if (i >= MaxS) break;
        if (x->numSamples < n0_[i]) bad_ = true; // a sensor reset
        rSum_[i++] += x->despikeScale;
    }
    ++snaps_;
    if (nowMs - t0_ < WinMs) return;

    if (bad_ || snaps_ < MinSnaps) {
        ++dropped;
    } else {
        i = 0;
        for (auto *x: s.realSensors) {
            if (i >= MaxS) break;
            const uint32_t n = x->numSamples - n0_[i];
            ch[i] = {n >= MinN ? rSum_[i] / snaps_ : NAN, x->despikeTrips - trips0_[i], n};
            ++i;
        }
        for (uint8_t m = 0; m < 2; ++m) {
            const float n = dn_[m];
            if (dn_[m] < 2) continue;
            const float mean = s1_[m] / n, var = (s2_[m] - n * mean * mean) / (n - 1);
            dec[m] = {sqrtf(var > 0 ? var : 0), dx_[m] / n, dn_[m], nowMs ? nowMs : 1};
        }
        tMs = nowMs ? nowMs : 1, ver = ver0_, ++kept;
    }
    restart(s, nowMs);
}
