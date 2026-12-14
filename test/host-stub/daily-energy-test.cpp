#include "control/metering.h"
#include "sim_alloc.h"

#include <cassert>
#include <cstdlib>
#include <limits>

SimRtAlloc g_simRtAlloc{};

static void removeHistory(const std::string &history) {
    assert(unlink(history.c_str()) == 0);
    const std::string resume = history + ".resume";
    assert(unlink(resume.c_str()) == 0 || errno == ENOENT);
}

static void failedArchive(std::time_t midnight) {
    char dir[] = "/tmp/fugu-daily-retry-XXXXXX";
    assert(mkdtemp(dir));
    const std::string missingDir = std::string(dir) + "/mount";
    const std::string history = missingDir + "/daily";
    DailyEnergyMeter meter(history.c_str());
    meter.restore(9.5f, midnight - 60, 25, 1000);
    const auto tag = meter.historyTag();
    assert(meter.update(0, 1000, 0, 24, false, midnight, 0));
    assert(meter.today.energyYield == 0 && meter.today.pinMax == 0);
    assert(meter.historyTag() != tag && meter.days().getNumTotalDays() == 1);
    assert(!meter.flushHistory());
    // Sunrise advances the new day while yesterday's write still needs a retry.
    assert(!meter.update(20, 1001, 33, 25, true, midnight + 3600, 3600000));
    assert(!meter.flushHistory());
    assert(meter.today.energyYield == 1 && meter.today.pinMax == 20);
    assert(meter.days().getNumTotalDays() == 1);
    assert(float(meter.days().last()->energyYield) == 9.5f);

    // If writing remains unavailable across a second midnight, both days
    // must reach history before stats can acknowledge their generation.
    assert(meter.update(0, 1001, 0, 24, false, midnight + 86400, 86400000));
    assert(!meter.flushHistory());
    assert(meter.days().getNumTotalDays() == 2);
    assert(mkdir(missingDir.c_str(), 0700) == 0);
    assert(meter.flushHistory());
    DailyEnergyMeter reboot(history.c_str());
    reboot.restore(9.5f, midnight - 60, 25, 1000, tag);
    assert(reboot.days().getNumTotalDays() == 2);
    assert(float(reboot.days().last()->energyYield) == 1);
    assert(reboot.today.energyYield == 0 && reboot.today.pinMax == 0);
    assert(!reboot.update(20, 1001, 33, 25, true, midnight + 86401, 1000));
    assert(reboot.days().getNumTotalDays() == 2);
    removeHistory(history);
    assert(rmdir(missingDir.c_str()) == 0);
    assert(rmdir(dir) == 0);
}

static void writeStats(const char *file, const PersistentState &stats, size_t bytes) {
    FILE *f = fopen(file, "wb");
    assert(f && fwrite(&stats, 1, bytes, f) == bytes && fclose(f) == 0);
}

// A failed history flush must leave the preceding stats checkpoint on disk.
static void orderedCheckpoint(std::time_t midnight) {
    char dir[] = "/tmp/fugu-checkpoint-XXXXXX";
    assert(mkdtemp(dir));
    const std::string statsFile = std::string(dir) + "/stats";
    const std::string mount = std::string(dir) + "/mount";
    const std::string history = mount + "/daily";
    PersistentState stats{};
    stats.totalEnergy = 1000;
    stats.todayEnergy = 12;
    stats.todayPinMax = 44;
    stats.timeLastPower = midnight - 60;
    writeStats(statsFile.c_str(), stats, sizeof(stats));
    SolarEnergyMeter meter(statsFile.c_str(), history.c_str());
    meter.load();
    const auto previousTag = meter.dailyEnergyMeter.historyTag();

    meter.update(midnight, 0, false);
    assert(meter.dailyEnergyMeter.today.energyYield == 0);
    meter.commit(false, true);
    FlashValueFile<PersistentState> diskStats(statsFile.c_str());
    assert(diskStats.load(stats, false)); // legacy-compatible checkpoint prefix
    assert(stats.todayEnergy == 12 && stats.historyTag == previousTag);

    for (time_us t = 1000000; t <= 61000000; t += 1000000)
        meter.add(60, 60, 33, 25, t); // one minute at 60 W yields 1 Wh
    meter.update(midnight + 3600, 3600000, true);
    assert(mkdir(mount.c_str(), 0700) == 0);
    meter.update(midnight + 3601, 3601000, true, false);
    meter.commit(false, true); // routine checkpoint while flash writes remain deferred
    assert(access(history.c_str(), F_OK) != 0 && errno == ENOENT);
    meter.commit(false, true, true);
    SolarEnergyMeter reboot(statsFile.c_str(), history.c_str());
    reboot.load();
    assert(reboot.dailyEnergyMeter.days().getNumTotalDays() == 1);
    assert(float(reboot.dailyEnergyMeter.days().last()->energyYield) == 12);
    assert(std::abs(reboot.totalEnergy.get() - 1001) < 1e-5);
    assert(std::abs(reboot.dailyEnergyMeter.today.energyYield - 1) < 1e-5);
    assert(reboot.dailyEnergyMeter.today.pinMax == 60);
    removeHistory(history);
    assert(rmdir(mount.c_str()) == 0);
    assert(unlink(statsFile.c_str()) == 0);
    assert(rmdir(dir) == 0);
}

static void rejectedStats(std::time_t midnight) {
    char dir[] = "/tmp/fugu-torn-stats-XXXXXX";
    assert(mkdtemp(dir));
    const std::string statsFile = std::string(dir) + "/stats";
    const std::string history = std::string(dir) + "/daily";
    PersistentState stats{};
    stats.bootCount = 40;
    stats.todayEnergy = 12;
    stats.todayPinMax = 87;
    stats.timeLastPower = midnight;
    for (double total : {1200., -1., std::numeric_limits<double>::quiet_NaN()}) {
        stats.totalEnergy = total;
        // A torn checkpoint contains valid-looking fields right up to the last byte.
        writeStats(statsFile.c_str(), stats, sizeof(stats) - (total == 1200. ? 1 : 0));
        SolarEnergyMeter meter(statsFile.c_str(), history.c_str());
        meter.load();
        assert(meter.energyWh() == 0);
        assert(meter.dailyEnergyMeter.today.energyYield == 0);
        assert(meter.dailyEnergyMeter.today.pinMax == 0);
        PersistentState repaired{};
        FlashValueFile<PersistentState> diskStats(statsFile.c_str());
        assert(diskStats.load(repaired, false) && repaired.bootCount == 1);
    }
    // A torn extension also rejects its otherwise valid legacy prefix.
    stats.totalEnergy = 1200;
    writeStats(statsFile.c_str(), stats, sizeof(stats));
    FILE *f = fopen(statsFile.c_str(), "ab");
    assert(f && fputc(1, f) != EOF && fclose(f) == 0);
    SolarEnergyMeter tornExtension(statsFile.c_str(), history.c_str());
    tornExtension.load();
    assert(tornExtension.energyWh() == 0 && tornExtension.dailyEnergyMeter.today.energyYield == 0);
    assert(unlink(statsFile.c_str()) == 0);
    assert(rmdir(dir) == 0);
}

static void clocklessMeterRestart() {
    char dir[] = "/tmp/fugu-clockless-retry-XXXXXX";
    assert(mkdtemp(dir));
    const std::string mount = std::string(dir) + "/mount";
    const std::string history = mount + "/daily";
    constexpr uint32_t hour = 3600000;
    constexpr uint64_t ticks = 1000000000ULL;
    DailyEnergyMeter before(history.c_str());
    before.restore(12, 0, 40, 1000);
    assert(!before.update(0, 1000, 0, 24, false, 0, 0));
    assert(!before.update(0, 1000, 0, 24, false, 0, 3 * hour));
    SolarNightRtc saved{};
    before.saveNight(saved, {ticks, 32, false}, 3 * hour);
    DailyEnergyMeter after(history.c_str());
    after.restore(12, 0, 40, 1000, before.historyTag());
    after.restoreNight(saved, {ticks + hour * 1000ULL / 32, 32, true}, 1000);
    assert(!after.update(0, 1000, 0, 24, false, 0, 1000));
    assert(!after.update(0, 1000, 0, 24, false, 0, 1000 + 2 * hour - 1));
    assert(after.update(0, 1000, 0, 24, false, 0, 1000 + 2 * hour));
    assert(float(after.days().last()->energyYield) == 12);
    assert(after.today.energyYield == 0 && after.today.pinMax == 0);
    assert(!after.flushHistory());
    assert(!after.update(40, 1002, 33, 25, true, 0, 1000 + 3 * hour)); // confirmed sunrise
    assert(after.today.energyYield == 2 && after.today.pinMax == 40);
    assert(mkdir(mount.c_str(), 0700) == 0);
    assert(after.flushHistory());
    DailyEnergyMeter reboot(history.c_str());
    reboot.restore(2, 0, 40, 1002, after.historyTag());
    assert(reboot.days().getNumTotalDays() == 1 && float(reboot.days().last()->energyYield) == 12);
    assert(reboot.today.energyYield == 2 && reboot.today.pinMax == 40);
    removeHistory(history);
    assert(rmdir(mount.c_str()) == 0 && rmdir(dir) == 0);
}

static void lateClockSync(std::time_t midnight) {
    char history[] = "/tmp/fugu-late-clock-XXXXXX";
    const int fd = mkstemp(history);
    assert(fd >= 0 && close(fd) == 0);
    for (bool newDay : {false, true}) {
        DailyEnergyMeter meter(history);
        meter.restore(100, midnight - 9 * 3600, 40, 1000);
        // Ten Wh generated before SNTP answers on this boot.
        assert(!meter.update(30, 1010, 33, 25, true, 0, 1000));
        const auto synchronized = newDay ? midnight + 3600 : midnight - 3600;
        assert(meter.update(30, 1010, 33, 25, true, synchronized, 2000) == newDay);
        if (newDay) {
            assert(meter.days().getNumTotalDays() == 1);
            assert(float(meter.days().last()->energyYield) == 100);
            assert(meter.today.energyYield == 10);
            assert(meter.today.pinMax == 30);
        } else {
            assert(meter.days().getNumTotalDays() == 0);
            assert(meter.today.energyYield == 110);
            assert(meter.today.pinMax == 40);
        }
    }
    assert(unlink(history) == 0);
}

static void clocklessCheckpoints(std::time_t midnight, bool midnightConfirmed) {
    char dir[] = "/tmp/fugu-late-reboots-XXXXXX";
    assert(mkdtemp(dir));
    const std::string statsFile = std::string(dir) + "/stats";
    const std::string history = std::string(dir) + "/daily";
    PersistentState stats{};
    stats.totalEnergy = 1000;
    stats.todayEnergy = 100;
    stats.todayPinMax = 80;
    stats.timeLastPower = midnight - 9 * 3600;
    writeStats(statsFile.c_str(), stats, sizeof(stats)); // existing firmware's checkpoint
    {
        SolarEnergyMeter first(statsFile.c_str(), history.c_str());
        first.load();
        first.publishOperatingPoint(1004, 20, 33, 25);
        first.update(0, 1000, true);
        first.commit(false, true, true);
    }
    {
        SolarEnergyMeter second(statsFile.c_str(), history.c_str());
        second.load();
        assert(second.energyWh() == 1004);
        second.publishOperatingPoint(1010, 45, 33, 25);
        second.update(0, 1000, true);
        second.commit(false, true, true);
    }
    SolarEnergyMeter third(statsFile.c_str(), history.c_str());
    third.load();
    if (midnightConfirmed) {
        third.update(midnight + 3600, 1000, true, false);
    } else {
        third.update(0, 1000, false, false);
        third.update(0, 1000 + 6 * 3600000, false, false);
    }
    const float archivedWh = midnightConfirmed ? 100 : 110;
    const float currentWh = midnightConfirmed ? 10 : 0;
    const float currentPeak = midnightConfirmed ? 45 : 0;
    assert(third.energyWh() == 1010);
    assert(third.dailyEnergyMeter.days().getNumTotalDays() == 1);
    const auto *done = third.dailyEnergyMeter.days().last();
    assert(float(done->energyYield) == archivedWh && float(done->pinMax) == 80);
    assert(third.dailyEnergyMeter.today.energyYield == currentWh && third.dailyEnergyMeter.today.pinMax == currentPeak);
    assert(third.dailyEnergyMeter.flushHistory());
    // Power fails after history was flushed. A dated rollover archives only
    // yesterday's portion, but six hours of confirmed darkness archives both.
    SolarEnergyMeter interrupted(statsFile.c_str(), history.c_str());
    interrupted.load();
    interrupted.update(midnight + 3660, 1000, true);
    assert(interrupted.dailyEnergyMeter.days().getNumTotalDays() == 1);
    assert(interrupted.dailyEnergyMeter.today.energyYield == currentWh);
    assert(interrupted.dailyEnergyMeter.today.pinMax == currentPeak);
    removeHistory(history);
    assert(unlink(statsFile.c_str()) == 0);
    assert(rmdir(dir) == 0);
}

static void staleOperatingPoint(std::time_t midnight) {
    char dir[] = "/tmp/fugu-peak-sample-XXXXXX";
    assert(mkdtemp(dir));
    const std::string statsFile = std::string(dir) + "/stats";
    const std::string history = std::string(dir) + "/daily";
    SolarEnergyMeter meter(statsFile.c_str(), history.c_str());
    meter.load();
    meter.publishOperatingPoint(12, 180, 39, 27);
    meter.update(midnight - 500, 1000, true);
    assert(meter.dailyEnergyMeter.today.pinMax == 180);
    meter.update(midnight, 501000, false);
    assert(meter.dailyEnergyMeter.days().getNumTotalDays() == 1);
    assert(float(meter.dailyEnergyMeter.days().last()->pinMax) == 180);
    assert(meter.dailyEnergyMeter.today.pinMax == 0);
    meter.update(midnight + 3600, 4101000, false);
    assert(meter.dailyEnergyMeter.today.pinMax == 0);
    meter.publishOperatingPoint(13, 30, 32, 25);
    meter.update(midnight + 3601, 4102000, true);
    assert(meter.dailyEnergyMeter.today.pinMax == 30);
    assert(meter.dailyEnergyMeter.today.energyYield == 1);
    removeHistory(history);
    assert(unlink(statsFile.c_str()) == 0 && rmdir(dir) == 0);
}

// The latest unread RT sample and its energy increment have one acquisition
// time. A bookkeeping tick after midnight must attribute both to that instant.
static void unreadMidnightSample(std::time_t midnight, int sampleOffsetMs, uint32_t consumeOffsetMs) {
    char dir[] = "/tmp/fugu-midnight-sample-XXXXXX";
    assert(mkdtemp(dir));
    const std::string statsFile = std::string(dir) + "/stats";
    const std::string history = std::string(dir) + "/daily";
    SolarEnergyMeter meter(statsFile.c_str(), history.c_str());
    meter.load();
    constexpr uint32_t midnightUptime = 20000;
    meter.publishOperatingPoint(1, 180, 39, 27, midnightUptime - 2000);
    meter.update(midnight - 2, midnightUptime - 2000, true, true, 0);
    assert(meter.dailyEnergyMeter.today.pinMax == 180);

    meter.publishOperatingPoint(1.01, 200, 39, 27, midnightUptime + sampleOffsetMs);
    if (sampleOffsetMs == 0) {
        // LF read 23:59:59.999, then RT published midnight's point before LF read the mailbox.
        meter.update(midnight - 1, midnightUptime - 1, std::nullopt, true, 999);
        assert(meter.dailyEnergyMeter.days().getNumTotalDays() == 0);
        assert(meter.dailyEnergyMeter.today.pinMax == 180);
        assert(meter.dailyEnergyMeter.today.energyYield == 1);
        assert(meter.dailyEnergyMeter.accountedWh() == 1);
    }
    meter.update(midnight + consumeOffsetMs / 1000, midnightUptime + consumeOffsetMs,
                 true, true, consumeOffsetMs % 1000);
    const bool oldDay = sampleOffsetMs < 0;
    assert(meter.dailyEnergyMeter.days().getNumTotalDays() == 1);
    const auto *done = meter.dailyEnergyMeter.days().last();
    assert(float(done->pinMax) == (oldDay ? 200 : 180));
    // History stores binary16: at 1 Wh, the spacing between values is ~0.001 Wh.
    assert(std::abs(float(done->energyYield) - (oldDay ? 1.01 : 1.0)) < 0.0005);
    assert(meter.dailyEnergyMeter.today.pinMax == (oldDay ? 0 : 200));
    assert(std::abs(meter.dailyEnergyMeter.today.energyYield - (oldDay ? 0.0 : 0.01)) < 1e-5);
    removeHistory(history);
    assert(unlink(statsFile.c_str()) == 0 && rmdir(dir) == 0);
}

int main() {
    if (setenv("TZ", "Europe/Madrid", 1) != 0) return 1;
    tzset();
    char history[] = "/tmp/fugu-daily-energy-XXXXXX";
    const int fd = mkstemp(history);
    if (fd < 0 || close(fd) != 0) return 1;
    const std::time_t midnight = 1774821600; // 2026-03-30 00:00 CEST
    failedArchive(midnight);
    rejectedStats(midnight);
    orderedCheckpoint(midnight);
    clocklessMeterRestart();
    lateClockSync(midnight);
    staleOperatingPoint(midnight);
    unreadMidnightSample(midnight, -1000, 1000);
    unreadMidnightSample(midnight, -10, 10); // 23:59:59.990 consumed at 00:00:00.010
    unreadMidnightSample(midnight, 0, 10);   // midnight itself belongs to the new day
    unreadMidnightSample(midnight, 5, 10);
    clocklessCheckpoints(midnight, false);
    clocklessCheckpoints(midnight, true);
    DailyEnergyMeter meter(history);
    meter.restore(12, midnight - 9 * 3600, 40, 1000);
    meter.update(50, 1002, 35, 25, true, midnight - 2 * 3600, 0);
    assert(meter.today.energyYield == 14);
    assert(meter.today.pinMax == 50);
    meter.update(0, 1002, 0, 24, false, midnight - 3600, 3600000);
    meter.update(0, 1002, 0, 24, false, midnight - 1, 7199000);
    assert(meter.today.energyYield == 14);
    assert(meter.days().getNumTotalDays() == 0);

    const uint32_t previousTag = meter.historyTag();
    assert(meter.update(0, 1002, 0, 24, false, midnight, 7200000));
    assert(meter.today.energyYield == 0);
    assert(meter.today.pinMax == 0);
    const auto *archived = meter.days().last();
    assert(archived && float(archived->energyYield) == 14 && float(archived->pinMax) == 50);
    struct stat disk{};
    assert(stat(history, &disk) == 0 && disk.st_size == 0);
    assert(meter.flushHistory());
    assert(stat(history, &disk) == 0 && disk.st_size > 0);
    // Interrupt power after the history write but before the matching stats
    // checkpoint. The reboot still has yesterday's stale stats and tag.
    DailyEnergyMeter interrupted(history);
    interrupted.restore(14, midnight - 9 * 3600, 50, 1002, previousTag);
    assert(interrupted.today.energyYield == 0);
    assert(interrupted.today.pinMax == 0);
    interrupted.update(35, 1003, 35, 26, true, midnight + 60, 0);
    assert(interrupted.days().getNumTotalDays() == 1);
    assert(interrupted.today.energyYield == 1);
    assert(interrupted.today.pinMax == 35);

    meter.update(30, 1005, 33, 25, true, midnight + 3600, 10800000);
    assert(meter.today.energyYield == 3);
    assert(meter.today.pinMax == 30);
    assert(meter.days().getNumTotalDays() == 1);

    // Check the bytes written to history through a fresh meter instance.
    DailyEnergyMeter reboot(history);
    reboot.restore(3, midnight + 3600, 30, 1005, meter.historyTag());
    assert(reboot.days().getNumTotalDays() == 1);
    assert(float(reboot.days().last()->energyYield) == 14);
    reboot.update(20, 1006, 32, 25, true, midnight + 3700, 0);
    assert(reboot.today.energyYield == 4);
    assert(reboot.today.pinMax == 30);
    removeHistory(history);
    return 0;
}
