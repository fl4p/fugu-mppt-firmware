#pragma once

#include "adc/sampling.h"
#include "control/tracker.h"

/**
 * Noise fingerprint (diagnostics, not used by any filter or controller). tick() runs on a non-RT core from
 * snapshots of the RT state; a window of WinMs is kept only when the filter version, the sensors' sample counters
 * and the calibration state held throughout it. Per physical sensor: mean of |v - median| after notch/comb
 * (Sensor::despikeScale), despike clips and samples. Per decision mode (slow P&O, charge hold): stddev of dP
 * between periods at a held duty (DecisionNoise) and the fraction past the slow-mode threshold.
 */
struct NoiseFp {
    static constexpr uint8_t MaxS = 6;
    static constexpr uint32_t WinMs = 60000;
    static constexpr uint16_t MinSnaps = 10;
    static constexpr uint32_t MinN = 60; // samples per window below which a channel counts as stalled

    struct Chan { float resid; uint32_t spikes, n; };   // last kept window; resid NaN: under MinN samples (stalled)
    struct Dec { float sd, xr; uint16_t n; uint32_t tMs; }; // sd [W], crossing fraction, pairs, window end (0 = none)

    Chan ch[MaxS]{};
    Dec dec[2]{};
    uint32_t tMs = 0;     // end of the last kept window, 0 = none
    uint32_t ver = 0;     // its filter version
    uint16_t kept = 0, dropped = 0;
    uint32_t lost = 0;    // ring entries overwritten before they were read

    // window accumulators
    float rSum_[MaxS]{};
    uint32_t trips0_[MaxS]{}, n0_[MaxS]{};
    float s1_[2]{}, s2_[2]{};
    uint16_t dn_[2]{}, dx_[2]{};
    uint32_t t0_ = 0, ver0_ = 0, tail_ = 0;
    uint16_t snaps_ = 0;
    bool bad_ = false; // all-zero init keeps the instance in .bss; t0_ = 0 starts the first window

    void tick(const ADC_Sampler &s, const DecisionNoise &d, uint32_t nowMs);

    // the sensor's despike clips mean something: despike on, not the NTC (plain median)
    static bool spikesValid(const Sensor &s) { return Sensor::despikeK > 0.f && s.params.unit != 'C'; }
    // s since t (0 = none: -1); a t a little ahead of now (read on another core) reads 0
    static long ageS(uint32_t now, uint32_t t) { return t ? (int32_t) (now - t) > 0 ? (long) ((now - t) / 1000) : 0L : -1L; }

private:
    void restart(const ADC_Sampler &s, uint32_t nowMs);
};

extern NoiseFp noiseFp;
