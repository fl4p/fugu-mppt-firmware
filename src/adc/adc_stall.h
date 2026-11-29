#pragma once

#include <cstdint>

// ADC watchdog decisions, one step() per RT-loop iteration; the caller acts on the returned bits.
// Stalled: the ADC errored, the samples went stale, no sample arrived kFirstSampleMs after begin(), or the
// sampler reports a calibration without progress. A stall persisting past kRestartMs asks for a restart.
struct AdcStallGuard {
    static constexpr uint64_t kResetThrottleMs = 300, kSustainedMs = 800, kRestartMs = 60000,
            kFirstSampleMs = 20000, kLogMs = 5000;
    enum : uint8_t { Stalled = 1, Reset = 2, Shutdown = 4, Restart = 8, NoSample = 16, Log = 32, Recalibrate = 64 };

    struct In {
        uint64_t nowMs;
        bool calibStuck; // ADC_Sampler::calibrationStuckRt()
        bool adcError, newData, calibrating, haveSample, stale, noBackoff; // noBackoff: no start hold (backoff, start delay)
    };

    uint64_t startMs = 0, stalledSinceMs = 0, lastResetMs = 0, lastLogMs = 0;

    void begin(uint64_t nowMs) { startMs = nowMs; }

    __attribute__((always_inline)) inline uint8_t step(const In &in) {
        const uint64_t now = in.nowMs;
        const bool noSample = !in.haveSample && now - startMs > kFirstSampleMs;
        const bool calibStuck = in.calibStuck;
        uint8_t a = 0;
        if (in.adcError || calibStuck || (noSample && !in.calibrating) ||
            (!in.newData && !in.calibrating && in.haveSample && in.stale)) {
            a = Stalled;
            if (!stalledSinceMs) stalledSinceMs = now;
            // a never-sampled ADC is reset (and logged) at the log rate
            if (!lastResetMs || now - lastResetMs > (in.haveSample || in.adcError ? kResetThrottleMs : kLogMs)) {
                lastResetMs = now;
                a |= calibStuck ? Reset | Recalibrate : Reset;
            }
            if (now - stalledSinceMs > kSustainedMs && in.noBackoff) a |= Shutdown;
            if (now - stalledSinceMs > kRestartMs) a |= Restart;
        } else if (!in.calibrating) {
            stalledSinceMs = 0; // a restarted calibration keeps the stall time
        }
        if (noSample) {
            a |= NoSample;
            if (!lastLogMs || now - lastLogMs >= kLogMs) lastLogMs = now, a |= Log;
        }
        return a;
    }
};
