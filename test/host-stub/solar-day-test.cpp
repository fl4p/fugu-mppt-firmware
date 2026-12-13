#include <cassert>
#include <cstdlib>
#include <ctime>
#include <optional>
#include <limits>
#include "control/solar_day.h"

// POSIX seconds at local midnight in Europe/Madrid. The two days span
// 23 and 25 hours respectively. The expected boundaries are independent
// of the implementation's conversion from epoch seconds to local date.
constexpr std::time_t spring = 1774738800; // 2026-03-29 00:00 CET
constexpr std::time_t autumn = 1792879200; // 2026-10-25 00:00 CEST
constexpr uint32_t hour = 3600000;

static void dstMidnights() {
    SolarDayClock clock;
    assert(!clock.update(spring - 1, 0, true));
    assert(clock.update(spring, 1000, std::nullopt));
    assert(!clock.update(spring + 7199, 7199 * 1000, true));   // 01:59:59 CET
    assert(!clock.update(spring + 7200, 7200 * 1000, true));   // 03:00:00 CEST
    assert(!clock.update(spring + 23 * 3600 - 1, 23 * hour - 1, false));
    assert(clock.update(spring + 23 * 3600, 23 * hour, false));

    SolarDayClock fall;
    assert(!fall.update(autumn, 0, false));
    assert(!fall.update(autumn + 10200, 10200 * 1000, false)); // 02:50 CEST
    assert(!fall.update(autumn + 10860, 10860 * 1000, false)); // 02:01 CET
    assert(!fall.update(autumn + 25 * 3600 - 1, 25 * hour - 1, false));
    assert(fall.update(autumn + 25 * 3600, 25 * hour, false));
}

static void restoredDay() {
    SolarDayClock clock;
    clock.stamp = autumn + 3600;
    assert(!clock.update(autumn + 20 * 3600, 0, false));
    assert(!clock.update(autumn + 20 * 3600 + 1801, 1801000, false)); // dusk
    assert(clock.update(autumn + 25 * 3600, 5 * hour, false));
    assert(!clock.update(autumn, 5 * hour + 1000, true));            // clock steps back a day
    assert(!clock.update(autumn + 25 * 3600, 5 * hour + 2000, true));

    // A bad time far in the future must not suppress the next actual midnight.
    // Exercise both a restored stamp and an already cached next boundary.
    for (bool cached : {false, true}) {
        SolarDayClock future;
        future.stamp = autumn;
        if (cached) assert(!future.update(autumn + 3600, 0, true));
        assert(!future.update(spring - 1, 1000, true));
        assert(future.update(spring, 2000, true));
        assert(!future.update(spring + 1, 3000, true));
    }

    SolarDayClock nextBoot;
    nextBoot.stamp = autumn;
    assert(nextBoot.update(autumn + 25 * 3600, 0, false));
    assert(!nextBoot.update(autumn + 25 * 3600 + 1, 1000, false));
}

static void invalidTime() {
    SolarDayClock clock;
    const uint32_t start = UINT32_MAX - 2 * hour; // wrap in the middle of darkness
    SolarDayClock wrapping;
    wrapping.stamp = spring; // persisted date survives boot until the fallback rolls it
    assert(!wrapping.update(0, start, false));
    assert(!wrapping.update(0, start + 6 * hour - 1, false));
    assert(wrapping.update(0, start + 6 * hour, false));
    assert(wrapping.stamp == 0);
    assert(!clock.update(0, start, true));
    assert(!clock.update(0, start, false));
    assert(!clock.update(0, start + 3 * hour, std::nullopt)); // long observation gap
    assert(!clock.update(0, start + 4 * hour, false));
    assert(!clock.update(0, start + 7 * hour, false));
    assert(!clock.update(0, start + 9 * hour, true));         // daylight restarts the dark timer
    assert(!clock.update(0, start + 10 * hour, false));
    assert(!clock.update(0, start + 16 * hour - 1, false));
    assert(clock.update(0, start + 16 * hour, false));
    assert(clock.stamp == 0);
    assert(!clock.update(0, start + 18 * hour, std::nullopt)); // missing data cannot establish dawn
    assert(!clock.update(0, start + 20 * hour, false));
    assert(!clock.update(0, start + 40 * hour, false));       // still the same night
    assert(!clock.update(0, start + 41 * hour, true));
    assert(!clock.update(0, start + 42 * hour, false));
    assert(clock.update(0, start + 48 * hour, false));

    assert(!clock.update(spring, start + 49 * hour, false));  // first valid sync anchors the day
    assert(clock.stamp != 0);
    assert(!clock.update(spring + 7 * 3600, start + 56 * hour, false));
}

static void calibrationPauses() {
    const uint32_t start = UINT32_MAX - 1000;
    SolarDayClock clock;
    auto sample = [&](uint32_t t, std::optional<bool> pv) { return clock.update(0, start + t, pv); };
    assert(!sample(0, false));
    assert(!sample(3 * hour, false));
    assert(!sample(3 * hour + 1, std::nullopt));
    assert(!sample(3 * hour + 30000, std::nullopt));
    assert(!sample(3 * hour + 60000, false)); // exactly 60 s unobserved, no credit
    assert(!sample(6 * hour + 59999, false));
    assert(!sample(6 * hour + 60000, std::nullopt)); // only a dark observation can roll
    assert(!sample(6 * hour + 60009, false));
    assert(sample(6 * hour + 60010, false));

    for (bool daylight : {false, true}) {
        SolarDayClock restarted;
        assert(!restarted.update(0, 0, false));
        assert(!restarted.update(0, 5 * hour, false));
        assert(!restarted.update(0, 5 * hour + 1, std::nullopt));
        const uint32_t resume = 5 * hour + (daylight ? 2000 : 60001);
        if (daylight) assert(!restarted.update(0, resume - 1, true));
        assert(!restarted.update(0, resume, false));
        assert(!restarted.update(0, resume + 6 * hour - 1, false));
        assert(restarted.update(0, resume + 6 * hour, false));
    }
}

// A retained raw RTC counter crosses the reboot while millis() starts again.
static void retainedNight() {
    constexpr uint64_t ticksAtSave = (uint64_t{1} << 34) + 100;
    constexpr float tickUs = 32;
    constexpr uint32_t bootMs = 1000;
    const SolarNightSample before{ticksAtSave, tickUs, false};
    const SolarNightSample warm{ticksAtSave + hour * 1000ULL / 32, tickUs, true};
    SolarDayClock running;
    assert(!running.update(0, 0, false));
    assert(!running.update(0, 3 * hour, false));
    SolarNightRtc saved{};
    running.saveNight(saved, before, 3 * hour);

    SolarDayClock resumed;
    resumed.restoreNight(saved, warm, bootMs); // three hours before the checkpoint, one since
    assert(!resumed.update(0, bootMs, false));
    assert(!resumed.update(0, bootMs + 2 * hour - 1, false));
    assert(resumed.update(0, bootMs + 2 * hour, false));

    SolarDayClock unknown;
    unknown.restoreNight(saved, warm, bootMs);
    assert(!unknown.update(0, bootMs, std::nullopt));
    assert(!unknown.update(0, bootMs + 1000, false));
    assert(!unknown.update(0, bootMs + 2 * hour, false));
    assert(unknown.update(0, bootMs + 1000 + 6 * hour, false));

    // An untrusted checkpoint starts a fresh six-hour observation interval.
    auto rejected = [&](const SolarNightRtc &record, SolarNightSample rtc, uint32_t uptime) {
        SolarDayClock fresh;
        fresh.restoreNight(record, rtc, uptime);
        assert(!fresh.update(0, uptime, false));
        assert(!fresh.update(0, uptime + 6 * hour - 1, false));
        assert(fresh.update(0, uptime + 6 * hour, false));
    };
    SolarNightRtc corrupt = saved;
    corrupt.sum ^= 1;
    rejected(corrupt, warm, bootMs);
    rejected(saved, {warm.ticks, tickUs, false}, bootMs); // cold boot, valid-looking retained bytes
    rejected(saved, {ticksAtSave - 1, tickUs, true}, bootMs);
    rejected(saved, {0, tickUs, true}, bootMs);
    rejected(saved, {warm.ticks, std::numeric_limits<float>::quiet_NaN(), true}, bootMs);
    rejected(saved, {ticksAtSave + 1, tickUs, true}, 60000); // counter gap too short for this boot

    SolarNightRtc closed{};
    const SolarNightSample later{warm.ticks + 2 * hour * 1000ULL / 32, tickUs, true};
    resumed.saveNight(closed, later, bootMs + 2 * hour);
    SolarDayClock finalBoot;
    finalBoot.restoreNight(closed, {later.ticks + hour * 1000ULL / 32, tickUs, true}, bootMs);
    assert(!finalBoot.update(0, bootMs, false));
    assert(!finalBoot.update(0, bootMs + 9 * hour, false));
    assert(!finalBoot.update(0, bootMs + 10 * hour, true));
    assert(!finalBoot.update(0, bootMs + 11 * hour, false));
    assert(finalBoot.update(0, bootMs + 17 * hour, false));
}

int main() {
    if (setenv("TZ", "Europe/Madrid", 1) != 0) return 1;
    tzset();
    dstMidnights();
    restoredDay();
    invalidTime();
    calibrationPauses();
    retainedNight();
}
