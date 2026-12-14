#pragma once

#include <cstdint>
#include <ctime>
#include <optional>
#include <algorithm>
#include <cmath>

struct SolarNightSample {
    uint64_t ticks; // raw RTC slow-clock counter, independent of boot uptime and NTP
    float tickUs;
    bool warmBoot;
};

// RTC_NOINIT: only 32-bit words. Write the checksum last so a torn checkpoint is rejected.
struct SolarNightRtc {
    uint32_t ticksLo, ticksHi, darkMs, flags, sum;
    uint32_t checksum() const {
        uint32_t h = 0x534e5431u;
        for (auto v : {ticksLo, ticksHi, darkMs, flags}) h = (h ^ v) * 16777619u;
        return h;
    }
};

// A wall-clock sample from the current solar day doubles as the persisted day
// identifier. Older stats files already contain a suitable last-power timestamp.
class SolarDayClock {
    static constexpr uint32_t sixHoursMs = 6u * 60 * 60 * 1000;
    static constexpr uint32_t maxPauseMs = 60000;
    std::optional<uint32_t> darkSince;
    std::optional<uint32_t> lastDark;
    bool paused = false;
    bool closedDuringDark = false;
    std::time_t nextMidnight = 0;

public:
    static std::time_t midnightAfter(std::time_t t) {
        std::tm local{};
        if (!localtime_r(&t, &local)) return -1;
        ++local.tm_mday;
        local.tm_hour = local.tm_min = local.tm_sec = 0;
        local.tm_isdst = -1; // mktime applies the offset on the following local date
        return std::mktime(&local);
    }

    static bool hasWallTime(std::time_t now) { return now > 1000000000; }
    std::time_t stamp = 0;

    void restoreNight(const SolarNightRtc &r, SolarNightSample rtc, uint32_t uptimeMs) {
        if (!rtc.warmBoot || !std::isfinite(rtc.tickUs) || rtc.tickUs <= 0 ||
            r.sum != r.checksum() || r.flags > 3 || r.darkMs > sixHoursMs) return;
        const uint64_t saved = uint64_t(r.ticksHi) << 32 | r.ticksLo;
        if (!saved || rtc.ticks <= saved) return; // lost, reset or wrapped RTC counter
        const double gapMs = double(rtc.ticks - saved) * rtc.tickUs / 1000;
        // A pre-reset checkpoint must predate this boot. Allow the same 1% calibration
        // drift and 3 s startup tolerance used for the retained charger state.
        if (gapMs * 1.01 + 3000 < uptimeMs) return;
        closedDuringDark = (r.flags & 2) != 0;
        if (r.flags & 1) {
            const auto elapsed = static_cast<uint32_t>(std::min<double>(sixHoursMs, r.darkMs + gapMs));
            darkSince = uptimeMs - elapsed; // unsigned subtraction also works early in a new boot
        }
    }

    void saveNight(SolarNightRtc &r, SolarNightSample rtc, uint32_t uptimeMs) const {
        r.ticksLo = static_cast<uint32_t>(rtc.ticks);
        r.ticksHi = static_cast<uint32_t>(rtc.ticks >> 32);
        // A reboot may bridge two dark observations, never a missing voltage sample.
        const bool observedDark = darkSince.has_value() && !paused;
        r.darkMs = observedDark ? std::min(uptimeMs - *darkSince, sixHoursMs) : 0;
        r.flags = unsigned(observedDark) | (unsigned(closedDuringDark) << 1);
        r.sum = r.checksum();
    }

    bool update(std::time_t now, uint32_t uptimeMs, std::optional<bool> hasPv) {
        if (hasPv.value_or(false)) {
            darkSince.reset();
            lastDark.reset();
            paused = closedDuringDark = false;
        } else if (!hasPv.has_value()) {
            // Freeze evidence at the last confirmed sample during brief ADC recalibration.
            if (!lastDark || uptimeMs - *lastDark > maxPauseMs) darkSince.reset();
            paused = true;
        } else {
            if (paused && darkSince && lastDark && uptimeMs - *lastDark <= maxPauseMs)
                *darkSince += uptimeMs - *lastDark;
            else if (!darkSince || paused)
                darkSince = uptimeMs;
            lastDark = uptimeMs;
            paused = false;
        }

        if (hasWallTime(now)) {
            // Tolerate a small backward correction without archiving a date twice.
            // Re-anchor a grossly wrong former date so the next real midnight still rolls.
            if (!hasWallTime(stamp) || std::difftime(stamp, now) > 2 * 86400) {
                stamp = now;
                nextMidnight = 0;
            }
            if (nextMidnight <= 0) nextMidnight = midnightAfter(stamp);
            if (nextMidnight > 0) {
                if (now < nextMidnight) return false;
                stamp = now; // one archive even if several dates elapsed while powered off
                nextMidnight = midnightAfter(now);
                closedDuringDark = darkSince.has_value();
                return true;
            }
        }

        if (!paused && darkSince && !closedDuringDark && uptimeMs - *darkSince >= sixHoursMs) {
            closedDuringDark = true;
            stamp = nextMidnight = 0;
            return true;
        }
        return false;
    }
};
