#pragma once
#include <cstdint>
// Known-bad reference for adc-stall-test (host-tests.sh: adc-stall-parent, must fail). Port of 4414cff4 src/main.cpp:858-921 (stall watchdog + "Never got a sample" branch) onto the
// AdcStallGuard interface. delay(5000) -> bit 0x80; "nowMs > 20000" counts from boot; 15-min restart.
struct AdcStallGuard {
    static constexpr uint64_t kResetThrottleMs = 300, kSustainedMs = 800, kRestartMs = 60000,
            kFirstSampleMs = 20000, kCalibMaxMs = 10000, kLogMs = 5000;
    enum : uint8_t { Stalled = 1, Reset = 2, Shutdown = 4, Restart = 8, NoSample = 16, Log = 32, Recalibrate = 64 };
    struct In { uint64_t nowMs, calibMs; bool adcError, newData, calibrating, haveSample, stale, converterOn; };
    uint64_t startMs = 0, stalledSinceMs = 0, lastResetMs = 0, lastLogMs = 0;
    void begin(uint64_t) {}
    uint8_t step(const In &in) {
        const uint64_t now = in.nowMs;
        uint8_t a = 0;
        if (in.adcError || (!in.newData && !in.calibrating && in.haveSample && in.stale)) {
            a = Stalled;
            if (!stalledSinceMs) stalledSinceMs = now;
            if (now - lastResetMs > kResetThrottleMs) lastResetMs = now, a |= Reset;
            if (now - stalledSinceMs > kSustainedMs && in.converterOn) a |= Shutdown;
            if (now - stalledSinceMs > kRestartMs) a |= Restart;
        } else stalledSinceMs = 0;
        if (!in.newData && !in.haveSample && now > 20000) {
            a |= NoSample | Log;
            if (now > 1000 * 60 * 15) a |= Restart;
            a |= 0x80; // delay(5000)
        }
        return a;
    }
};
