#pragma once

#include <atomic>
#include <ctime>
#include <vector>
#include "conf/store.h"
#include "solar_day.h"
#include "lib/mailbox.h"
#include "math/float16.h"
#include "math/statmath.h"
#include "util.h"

template<typename F=float16>
struct DailyEnergyMeterState {
    F energyYield;
    F vinMax;
    F pinMax;
    F voutMax;
    F voutMin;
    uint8_t tempMax;
    uint8_t usr;
    uint8_t numErrors;

    DailyEnergyMeterState() {
        reset();
    }


    template<typename F2>
    DailyEnergyMeterState(const DailyEnergyMeterState<F2> &o) :
            energyYield{o.energyYield}, vinMax{o.vinMax}, pinMax{o.pinMax}, voutMax{o.voutMax}, voutMin{o.voutMin},
            tempMax{o.tempMax}, usr{o.usr}, numErrors{o.numErrors} {}


    inline bool hasEnergy() const { return !energyYield.isZero(); }

    void reset() {
        //memset(this, 0 , sizeof(*this));
        energyYield = 0;
        vinMax = 0;
        pinMax = 0;
        voutMax = 0;
        voutMin = std::numeric_limits<F>::max();
        tempMax = usr = numErrors = 0;
    }
};


template<int N = 1000>
struct DailyRingStorageState {
    static constexpr int NumDays = N;
    uint16_t totalDays = 0;
    uint16_t ringPtr = 0;
    DailyEnergyMeterState<float16> ringBuf[NumDays];

    void clear() {
        memset((void *) this, 0, sizeof(*this));
    }

    void add(const DailyEnergyMeterState<float16> &day) {
        assert(day.hasEnergy());
        ringBuf[ringPtr] = day;
        ringPtr = (ringPtr + 1) % NumDays;
        ++totalDays;
    }
};

class DailyRingStorage {
public:
    DailyRingStorageState<60> state;
    FlashValueFile<decltype(state)> flash;

    explicit DailyRingStorage(const char *fn = "/littlefs/daily") : flash{fn} {}

    int getNumTotalDays() const { return state.totalDays; }

    // most recently stored day, nullptr if none
    const DailyEnergyMeterState<float16> *last() const {
        constexpr auto n = decltype(state)::NumDays;
        return state.totalDays ? &state.ringBuf[(state.ringPtr + n - 1) % n] : nullptr;
    }

    std::vector<DailyEnergyMeterState<float>> getAllDays() {
        constexpr auto n = decltype(state)::NumDays;
        std::vector<DailyEnergyMeterState<float>> vec{};
        for (int i = 0; i < n; ++i) {
            auto &d{state.ringBuf[(state.ringPtr + i) % n]};
            if (d.hasEnergy())
                vec.emplace_back(DailyEnergyMeterState<float>(d));
        }
        return vec;
    }

    bool load() {
        if (flash.load(state, true)) {
            if (state.ringPtr >= decltype(state)::NumDays || state.ringPtr > state.totalDays) {
                ESP_LOGW("met", "Unexpected ringPtr");
                state.clear();
                return false;
            }
            return true;
        } else {
            state.clear();
            return false;
        }
    }

    void append(const DailyEnergyMeterState<float> &day) {
        state.add(day);
    }

    bool flush() { return flash.update(state); }

    bool add(const DailyEnergyMeterState<float> &day) {
        append(day);
        return flush();
    }
};

// A reboot can restore yesterday's counters before it learns today's date.
// Keep the dated part distinguishable from production observed before time sync.
struct UnsyncedEnergy {
    float datedWh = -1;
    float datedPeak = 0;
    float newPeak = 0;
};

// Keep the stats snapshot paired with a history append until /stats catches up.
// During a retry either generation can be on disk. The ring format stays unchanged.
struct ArchiveResume {
    uint32_t generation = 0;
    std::time_t stamp = 0;
    double totalWh = 0;
    float dayWh = 0, peak = 0;
    UnsyncedEnergy unsynced;
};

class DailyEnergyMeter {
    DailyRingStorage store;
    SolarDayClock clock;
    double prevTotalEnergy = 0;
    bool historyDirty = false;
    ArchiveResume durable;
    struct ResumePair { ArchiveResume previous, next; };
    FlashValueFile<ResumePair> resumeFile() const {
        return FlashValueFile<ResumePair>(resumePath.c_str());
    }
    const std::string resumePath;

public:
    DailyEnergyMeterState<float> today;
    UnsyncedEnergy unsynced;
    explicit DailyEnergyMeter(const char *historyFile = "/littlefs/daily") : store(historyFile), resumePath(std::string(historyFile) + ".resume") {}

    [[nodiscard]] const DailyRingStorage &days() const { return store; }
    [[nodiscard]] double accountedWh() const { return prevTotalEnergy; }
    [[nodiscard]] std::time_t dayStamp() const { return clock.stamp; }
    void restoreNight(const SolarNightRtc &r, SolarNightSample rtc, uint32_t uptimeMs) {
        clock.restoreNight(r, rtc, uptimeMs);
    }
    void saveNight(SolarNightRtc &r, SolarNightSample rtc, uint32_t uptimeMs) const {
        clock.saveNight(r, rtc, uptimeMs);
    }
    // A stats checkpoint names its history generation. If power fails between
    // appending the completed day and checkpointing the reset, don't append it twice.
    [[nodiscard]] uint32_t historyTag() const { return 0xDA710000u | store.state.totalDays; }

    bool flushHistory() {
        if (!historyDirty) return true;
        const ArchiveResume next{historyTag(), dayStamp(), prevTotalEnergy, today.energyYield, today.pinMax, unsynced};
        if (!resumeFile().update({durable, next}) || !store.flush()) return false;
        durable = next;
        historyDirty = false;
        return true;
    }

    static float sanePinMax(float p) { return (p >= 0 && p < 1e5f) ? p : 0; }

    double restore(float energy, std::time_t stamp, float pinMax, double totalEnergy, uint32_t savedTag = 0, UnsyncedEnergy split = {}) {
        const bool loaded = store.load();
        const bool alreadyArchived = loaded && (savedTag >> 16) == 0xDA71 && savedTag != historyTag();
        today.reset();
        clock = {};
        durable = {historyTag(), stamp, totalEnergy, energy, sanePinMax(pinMax), split};
        if (alreadyArchived) {
            durable = {historyTag(), 0, totalEnergy, 0, 0, {}};
            ResumePair pair{};
            if (resumeFile().load(pair, true)) {
                if (pair.next.generation == historyTag()) durable = pair.next;
                else if (pair.previous.generation == historyTag()) durable = pair.previous;
            }
        }
        clock.stamp = durable.stamp;
        today.energyYield = std::isfinite(durable.dayWh) && durable.dayWh > 0 ? durable.dayWh : 0;
        today.pinMax = sanePinMax(durable.peak);
        unsynced = durable.unsynced;
        if (!(unsynced.datedWh >= 0 && unsynced.datedWh <= today.energyYield)) unsynced = {};
        prevTotalEnergy = std::isfinite(durable.totalWh) && durable.totalWh >= 0 ? durable.totalWh : totalEnergy;
        return prevTotalEnergy;
    }

private:
    void record(DailyEnergyMeterState<float> &day, float smoothPower, double totalEnergy, float vin, float vout) {
        if (smoothPower > 1.5f) {
            if (smoothPower > day.pinMax) day.pinMax = smoothPower;
            if (vin > day.vinMax) day.vinMax = vin;
            if (vout > day.voutMax) day.voutMax = vout;
            if (vout < day.voutMin) day.voutMin = vout;
        }
        if (totalEnergy > prevTotalEnergy + 1e-3) {
            if (day.energyYield > 0 || smoothPower >= 2.5f)
                day.energyYield += static_cast<float>(totalEnergy - prevTotalEnergy);
            prevTotalEnergy = totalEnergy;
        }
    }

public:
    bool update(float smoothPower, double totalEnergy, float vin, float vout,
                std::optional<bool> hasPv, std::time_t now, uint32_t uptimeMs, std::time_t measuredAt = 0) {
        const bool dated = SolarDayClock::hasWallTime(now);
        if (!dated && SolarDayClock::hasWallTime(clock.stamp) && unsynced.datedWh < 0)
            unsynced = {today.energyYield, today.pinMax, 0};

        const bool rollover = clock.update(now, uptimeMs, hasPv);
        // A stopped converter can leave one unread RT point on the old side of midnight.
        const bool beforeMidnight = rollover && dated && SolarDayClock::hasWallTime(measuredAt)
                                    && measuredAt < now && SolarDayClock::midnightAfter(measuredAt) <= now;
        if (rollover) {
            auto finished = today;
            if (dated && unsynced.datedWh >= 0) {
                finished.reset(); // the dated checkpoint only persisted energy and peak
                finished.energyYield = unsynced.datedWh;
                finished.pinMax = unsynced.datedPeak;
                today.energyYield -= finished.energyYield;
                today.pinMax = unsynced.newPeak;
            } else {
                today.reset();
            }
            if (beforeMidnight) record(finished, smoothPower, totalEnergy, vin, vout);
            if (finished.energyYield > 0) {
                store.append(finished);
                historyDirty = true;
            }
        }
        if (dated || rollover) unsynced = {};
        else if (smoothPower > 1.5f && smoothPower > unsynced.newPeak) unsynced.newPeak = smoothPower;

        if (!beforeMidnight) record(today, smoothPower, totalEnergy, vin, vout);
        return rollover;
    }
};

struct PersistentState {
    uint32_t bootCount = 0;
    uint32_t historyTag = 0; // formerly padding; remaining field offsets stay unchanged
    double totalEnergy = 0;
    std::time_t timeLastPower = 0;
    float todayEnergy = 0;
    float todayPinMax = 0;
};
static_assert(sizeof(PersistentState) == 32, "stats file layout changed");


// The prefix remains readable by firmware with the original 32-byte stats record.
struct SolarStatsCheckpoint {
    PersistentState stats;
    UnsyncedEnergy unsynced;
};

struct SolarEnergyMeter {
    // double accumulator: at 10^4 Wh a float's ulp (~0.002 Wh) swallows every per-sample increment
    TrapezoidalIntegrator<float, time_us, double> totalEnergy{
            1e-6f / 3600.f,  // /us => /h
            /*maxDt*/static_cast<time_us>(4e6f) // 4sec
    };

    const char *statsPath;
    FlashValueStore<SolarStatsCheckpoint> flash;
    DailyEnergyMeter dailyEnergyMeter;
    struct OperatingPoint { double wh; float watts, vin, vout; std::optional<uint32_t> sampleMs; };
    SeqLock<OperatingPoint> operatingPoint;
    uint32_t lastOperatingSample = 0; // LF reader only
    time_us publishedAt = 0; // RT writer only
    bool checkpointDue = false;
    uint32_t bootCount = 0;

    SolarEnergyMeter(const char *statsFile = "/littlefs/stats", const char *historyFile = "/littlefs/daily") :
        statsPath(statsFile), flash(statsFile, [](const SolarStatsCheckpoint &left, const SolarStatsCheckpoint &right) {
            const auto &a = left.stats, &b = right.stats;
            return std::abs(a.totalEnergy - b.totalEnergy) < 5
                   && a.bootCount == b.bootCount
                   && std::abs(a.todayEnergy - b.todayEnergy) < 5
                   && std::abs(a.todayPinMax - b.todayPinMax) < 5
                   && a.timeLastPower == b.timeLastPower && a.historyTag == b.historyTag
                   && left.unsynced.datedWh == right.unsynced.datedWh;
        }, 1000 * 60 * 2), dailyEnergyMeter(historyFile) {}

    double energyWh() const {
        OperatingPoint point;
        while (!operatingPoint.tryRead(point)) {}
        return point.wh;
    }

    std::atomic<float> rtPower{0}; // instantaneous flash/protection checks

    void load() {
        SolarStatsCheckpoint saved{};
        if (flash.load(true)) saved = flash.getFlashValue();
        else {
            PersistentState legacy{};
            if (FlashValueFile<PersistentState>(statsPath).load(legacy, true)) saved.stats = legacy;
        }
        if (!std::isfinite(saved.stats.totalEnergy) || saved.stats.totalEnergy < 0) saved = {};
        const auto &stat = saved.stats;
        bootCount = stat.bootCount;
        totalEnergy.restore(dailyEnergyMeter.restore(stat.todayEnergy, stat.timeLastPower, stat.todayPinMax,
                                                    stat.totalEnergy, stat.historyTag, saved.unsynced));
        publishOperatingPoint(totalEnergy.get(), 0, NAN, NAN);
        lastOperatingSample = operatingPoint.enter();
        commit(true);
    }

    void publishOperatingPoint(double wh, float watts, float vin, float vout, std::optional<uint32_t> sampleMs = {}) {
        operatingPoint.write({wh, watts, vin, vout, sampleMs});
    }

    // RT owns the integrator. Core 0 reads its published operating point.
    void add(float power, float smoothPower, float vin, float vout, time_us timeUs) {
        if (power > 0.1f)
            totalEnergy.add(power, timeUs);
        // The LF reader needs a coherent double on 32-bit MCUs. Publish at 10 Hz.
        if (timeUs - publishedAt >= 100000) {
            publishOperatingPoint(totalEnergy.get(), smoothPower, vin, vout, static_cast<uint32_t>(timeUs / 1000));
            publishedAt = timeUs;
        }
        rtPower.store(smoothPower, std::memory_order_relaxed); // instantaneous flash/protection checks
    }

    // Rotate in RAM at the boundary, including under load. Flush history before
    // its stats checkpoint when a flash write is safe, retrying failures.
    void update(std::time_t now, uint32_t uptimeMs, std::optional<bool> hasPv, bool safeToWrite = true, uint32_t wallMs = 0) {
        OperatingPoint point;
        uint32_t seq;
        do {
            seq = operatingPoint.enter();
            point = operatingPoint.get();
        } while ((seq & 1u) || !operatingPoint.still(seq));
        // A publication can race the LF wall-clock read. Leave a newer point for
        // the next tick rather than attributing it to a date that just ended.
        const auto ageMs = point.sampleMs ? static_cast<int32_t>(uptimeMs - *point.sampleMs) : 0;
        const bool fresh = lastOperatingSample != seq && ageMs >= 0;
        std::time_t measuredAt = now;
        if (fresh && SolarDayClock::hasWallTime(now) && ageMs > static_cast<int32_t>(wallMs))
            measuredAt -= (int64_t(ageMs) - wallMs + 999) / 1000;
        if (fresh) lastOperatingSample = seq;
        const double wh = fresh ? point.wh : dailyEnergyMeter.accountedWh();
        if (dailyEnergyMeter.update(fresh ? point.watts : 0, wh, point.vin, point.vout, hasPv, now, uptimeMs, measuredAt))
            checkpointDue = true;
        if (checkpointDue && safeToWrite) commit(false, true, true);
    }

    void commit(bool increaseBootCounter = false, bool force = false, bool allowDayFlush = false) {
        if (increaseBootCounter) ++bootCount;
        if (checkpointDue && (!allowDayFlush || !dailyEnergyMeter.flushHistory())) return;
        PersistentState stats{};
        stats.bootCount = bootCount;
        stats.totalEnergy = dailyEnergyMeter.accountedWh();
        stats.timeLastPower = dailyEnergyMeter.dayStamp();
        stats.historyTag = dailyEnergyMeter.historyTag();
        stats.todayEnergy = dailyEnergyMeter.today.energyYield;
        stats.todayPinMax = dailyEnergyMeter.today.pinMax;
        if (flash.update({stats, dailyEnergyMeter.unsynced}, force)) checkpointDue = false;
    }
};
