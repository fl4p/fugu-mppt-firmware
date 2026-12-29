#pragma once

#include <algorithm>
#include <atomic>
#include <cstddef>
#include <cstring>

#include "console/console.h"
#include "battery.h"
#include "coulomb_counter.h"
#include "lib/linear_glide.h"
#include "control/out_impedance.h"
#include "mqtt/mqtt.h"
#include "util.h"
#include "sdkconfig.h"
#if CONFIG_FUGU_WITH_WIRE_GUARD
#include "converter/wire_guard.h"
#endif

struct BatChargerParams {
    float Vbat_max = NAN; // [V] max bat pack voltage = output voltage
    float Vbat_fallback = NAN; // [V] max bat pack voltage if bms data is n/a
    float Iout_lim = NAN; // [A] this converter's output-current limit (charger.conf iout_max, iset, iout_lim_topic)
    float Ibat_pack_max = NAN; // [A] pack charge current of all chargers on the BMS, by fresh BMS ibat (NAN = off)
    float Cbat = NAN; // [Ah] Effective pack capacity. For parallel packs use the summed Ah (e.g. 2P 280Ah → 560).

    float cv_min = NAN; // "float" where the termination line starts @Ibat=0 (LFP: 3.37V, LFP_longevity: 3.325V)
    float cv_eoc = NAN; // termination line ending (LFP_longevity: 3.5V @ Ibat = tail_c_rate * Cbat)
    float cv_ceiling = NAN; // [V] hard per-cell ceiling: latch termination if the highest cell reaches this,
    // regardless of charge current. Backstops cv_eoc on imbalanced packs (one cell runs away while current
    // is still high). Stay well below the BMS over-voltage cut-off. Default cv_eoc + 0.05.
    uint8_t n_cells = 0; // number of series cells, inferred from Vbat_max / cv_eoc
    float tail_c_rate = 0.05f; // [1/h] ratio of EOC tail current to capacity.
    // ^ LFP: 0.05. NCR (Sanyo NCR18650GA, 67mA on 3500mAh): ~0.02. EVE INR18650: 0.033. Higher = safer (terminates earlier).
    float recharge_dod = 0.20f; // DoD-since-EoC to release termination. LFP  ~0.20. See website/docs/guide/charging/lfp-charging.md.
    float recharge_vfloor_band = 0.05f; // [V] cell-voltage drop below cv_min to release termination (fallback to DoD). See website/docs/guide/charging/lfp-charging.md.
    uint32_t cv_hold_max_s = 0; // [s] CV hold at cv_eoc before termination, max duration (0 = off: latch on the line)
    uint32_t tail_hold_s = 180; // [s] the hold latches once ibat stays below the tail this long
    float cv_hold_band = 0.02f; // [V] cell band below cv_eoc for the hold's tail test
    float vout_offset_max = 0.6f; // [V] worst-case Vout-sensor error to tolerate during terminated float.
    float partial_charge = 0.f; // SoC fraction to stop at between periodic full charges (0 = always charge to full)
    uint32_t full_charge_interval_s = 7 * 86400; // [s] charge to full (BMS balancing) at least this often
    uint32_t balance_interval_s = 0; // [s] top-balancing run at least this often (0 = off)
    uint32_t balance_hold_s = 7200; // [s] in-band time at cv_eoc that completes a balance run
    float balance_delta = 0.01f; // [V] cell delta that completes a run early
    float holiday_charge = 0.f; // SoC ceiling once the pack barely cycles (0 = auto mode off)
    float holiday_ibat = NAN; // [A] quiet day: mean discharge current below this
    float holiday_band = 0.1f; // SoC band below holiday_charge before the hold releases
    uint8_t holiday_days = 3; // consecutive quiet days to enter holiday mode
    float bat_temp_min = 0.f; // [°C] no charging below (Li plating)
    float bat_temp_derate = 45.f; // [°C] charge current derates linearly from here ...
    float bat_temp_max = 55.f; // [°C] ... to zero here
    enum : uint8_t { BmsMqtt, BmsHa, BmsBle };
    uint8_t bmsSource = BmsMqtt; // bms_source: which link feeds the BMS values

    // True when Vbat_max was set explicitly via `vset` (not from config or auto-detect). The
    // persistent-OV auto-detect reset must not discard an explicitly commanded setpoint (issue #59).
    bool vbatMaxExplicit = false;
    bool vbatAuto = false; // vout_max=auto: Vbat_max stays NAN until setCells()
    enum : uint8_t { CbatConf, CbatNone, CbatStored, CbatBms };
    uint8_t cbatFrom = CbatConf; // bat_c=auto: Cbat stays NAN until a BMS value (or its stored copy) arrives
    [[nodiscard]] bool cbatAuto() const { return cbatFrom != CbatConf; }
    // The EOC feedback loop drives the highest cell (BMS, accurate) down to its target by lowering vpack_pin;
    // this is how far below the nominal float floor (Vbat_fallback, expressed in this converter's possibly-
    // offset Vout frame) it may pull. Without it a converter that reads Vout high pins a full pack above EOC
    // and trickles current into it indefinitely. See website/docs/guide/charging/lfp-charging.md.

    // Vbat_max doubles as the "battery not identified yet" flag (boot before auto-detect, a failed
    // detect, a bad `vset`). Test it here rather than for NAN at each use: a 0 or negative is just
    // as unusable, and treating it as a real ceiling clamps the OV threshold to ~0, which reads
    // every output voltage as an over-voltage and locks the converter out of ever starting.
    [[nodiscard]] bool haveVbatMax() const { return std::isfinite(Vbat_max) && Vbat_max > 0; }
    [[nodiscard]] bool awaitingDetect() const { return vbatAuto && !haveVbatMax(); }

    // vout_max=auto: Vbat_max goes last, it releases the other core's start gate
    void setCells(uint8_t n) {
        n_cells = n;
        Vbat_fallback = n * cv_min;
        std::atomic_thread_fence(std::memory_order_release);
        Vbat_max = n * cv_eoc;
    }

    // vout_max=auto: a different pack, detect again. Vbat_max goes first: it closes the start gate
    void clearCells() {
        Vbat_max = NAN;
        vbatMaxExplicit = false; // a `vset` belonged to the old pack
        std::atomic_thread_fence(std::memory_order_release);
        n_cells = 0;
        Vbat_fallback = NAN;
    }

    __attribute__((cold)) void load(const ConfFile &chargerConf) {
        vbatAuto = chargerConf.getString("vout_max", "") == "auto";
        Vbat_max = vbatAuto ? NAN : chargerConf.getFloat("vout_max", NAN, true);
        cv_eoc = chargerConf.getFloat("cv_eoc", 3.5f);
        cv_min = chargerConf.getFloat("cv_float", 3.325);
        assert_throw(cv_eoc >= cv_min, "cv_eoc must be >= cv_min");
        cv_ceiling = chargerConf.getFloat("cv_ceiling", cv_eoc + 0.05f);
        assert_throw(cv_ceiling >= cv_eoc, "cv_ceiling must be >= cv_eoc");
        if (vbatAuto) {
            assert_throw(packWindowsOk(cv_eoc), "vout_max=auto needs cv_eoc in [2.43, 4.85] V");
            assert_throw(!chargerConf.has("vout_max_fallback"), "vout_max_fallback needs an explicit vout_max");
            n_cells = 0;
            Vbat_fallback = NAN;
            ESP_LOGI("charger", "vout_max=auto: 4, 8 or 16 cells, detected while idle; cv_ceiling=%.3fV", cv_ceiling);
        } else {
            assert_throw(std::isfinite(Vbat_max) && Vbat_max > 0, "vout_max must be a positive finite voltage");
            n_cells = (uint8_t) floorf(Vbat_max / cv_eoc);
            assert_throw(n_cells > 0, "vout_max must be >= cv_eoc (could not determine cell count)");
            float vout_fallback = n_cells * cv_min;
            Vbat_fallback = chargerConf.getFloat("vout_max_fallback", vout_fallback);
            assert_throw(std::isfinite(Vbat_fallback) && Vbat_fallback > 0, "vout_max_fallback must be > 0");
            ESP_LOGI("charger", "N_cells=%u (Vbat_max=%.2f / cv_eoc=%.3f), Vbat_fallback=%.3fV cv_ceiling=%.3fV",
                     (unsigned) n_cells, Vbat_max, cv_eoc, Vbat_fallback, cv_ceiling);
        }

        Iout_lim = chargerConf.getFloat(chargerConf.aliasKey("iout_max", "ibat_max"), 20.f, true); // iout = ibat + iload
        assert_throw(std::isfinite(Iout_lim) && Iout_lim >= 0.f, "iout_max must be >= 0");
        Ibat_pack_max = chargerConf.getFloat("ibat_pack_max", NAN);
        // each unit's limit floors at IOUT_LIM_FLOOR (0.25 A): 3 units can't go below 0.75 A
        assert_throw(!chargerConf.has("ibat_pack_max") || (std::isfinite(Ibat_pack_max) && Ibat_pack_max >= 1.f),
                     "ibat_pack_max must be >= 1 A");
        cbatFrom = chargerConf.getString("bat_c", "") == "auto" ? CbatNone : CbatConf;
        Cbat = cbatAuto() ? NAN : chargerConf.getFloat("bat_c", NAN, true); // larger->"safer" value, doesn't overcharge small bats
        // Optional: a PSU/non-battery topology omits it. NAN disables termination + DoD recharge
        // (downstream guards isfinite(Cbat)); warn instead of refusing to start.
        if (cbatAuto())
            ESP_LOGW("charger", "bat_c=auto: termination + EOC feedback disabled until the BMS reports the capacity");
        else if (!(std::isfinite(Cbat) && Cbat > 0.f)) {
            ESP_LOGW("charger", "bat_c missing/invalid -> termination + EOC feedback disabled (Cbat=NAN)");
            Cbat = NAN;
        }
        tail_c_rate = chargerConf.getFloat("tail_c_rate", 0.05f);
        assert_throw(tail_c_rate > 0.f, "tail_c_rate must be > 0");
        recharge_dod = chargerConf.getFloat("recharge_dod", 0.20f);
        recharge_vfloor_band = chargerConf.getFloat("recharge_vfloor_band", 0.05f);
        assert_throw(recharge_vfloor_band >= 0.f, "recharge_vfloor_band must be >= 0");
        long hs = chargerConf.getLong("cv_hold_max_s", 0);
        assert_throw(hs >= 0 && hs <= 86400, "cv_hold_max_s must be in [0, 86400]");
        cv_hold_max_s = (uint32_t) hs;
        hs = chargerConf.getLong("tail_hold_s", 180);
        assert_throw(hs > 0 && hs <= 7200, "tail_hold_s must be in (0, 7200]");
        tail_hold_s = (uint32_t) hs;
        cv_hold_band = chargerConf.getFloat("cv_hold_band", 0.02f);
        float bd = chargerConf.getFloat("balance_interval", 0.f);
        hs = chargerConf.getLong("balance_hold_s", 7200);
        balance_delta = chargerConf.getFloat("balance_delta", 0.01f);
        assert_throw(bd >= 0.f && bd < 365.f && hs > 0 && hs <= 86400 && balance_delta >= 0.f, "balance_* out of range");
        balance_interval_s = (uint32_t) (bd * 86400.f);
        balance_hold_s = (uint32_t) hs;
        assert_throw(cv_hold_band > 0.f && (!(cv_hold_max_s || balance_interval_s) || cv_hold_band < cv_eoc - cv_min),
                     "need 0 < cv_hold_band < cv_eoc - cv_float");
        vout_offset_max = chargerConf.getFloat("vout_offset_max", 0.6f);
        assert_throw(vout_offset_max >= 0.f, "vout_offset_max must be >= 0");
        if (vbatAuto) assert_throw(4 * cv_min > vout_offset_max, "vout_max=auto needs 4 * cv_float > vout_offset_max");
        else assert_throw(Vbat_fallback > vout_offset_max, "vout_max_fallback must be > vout_offset_max");
        assert_throw(recharge_dod >= 0.f && recharge_dod < 1.f, "recharge_dod must be in [0, 1)");
        partial_charge = chargerConf.getFloat("partial_charge", 0.f);
        assert_throw(partial_charge >= 0.f && partial_charge < 1.f, "partial_charge must be in [0, 1)");
        if (partial_charge > 0.f) {
            // the hold releases recharge_dod below the ceiling; that band must stay above 0 % SoC
            assert_throw(recharge_dod > 0.f && recharge_dod < partial_charge, "need 0 < recharge_dod < partial_charge");
            if (!cbatAuto() && !(std::isfinite(Cbat) && Cbat > 0.f)) {
                ESP_LOGW("charger", "partial_charge needs bat_c, disabled");
                partial_charge = 0.f;
            }
        }
        holiday_charge = chargerConf.getFloat("holiday_charge", 0.f);
        assert_throw(holiday_charge >= 0.f && holiday_charge < 1.f, "holiday_charge must be in [0, 1)");
        long hd = chargerConf.getLong("holiday_days", 3);
        assert_throw(hd >= 1 && hd <= 60, "holiday_days must be in [1, 60]");
        holiday_days = (uint8_t) hd;
        if (holiday_charge > 0.f) {
            holiday_ibat = chargerConf.getFloat("holiday_ibat", NAN);
            assert_throw(std::isfinite(holiday_ibat) && holiday_ibat > 0.f, "holiday_charge needs holiday_ibat > 0 [A]");
            holiday_band = chargerConf.getFloat("holiday_band", 0.1f);
            assert_throw(holiday_band > 0.f && holiday_band < holiday_charge, "need 0 < holiday_band < holiday_charge");
            if (!cbatAuto() && !(std::isfinite(Cbat) && Cbat > 0.f)) {
                ESP_LOGW("charger", "holiday_charge needs bat_c, disabled");
                holiday_charge = 0.f;
            }
        }
        float days = chargerConf.getFloat("full_charge_interval", 7.f);
        assert_throw(days > 0.f && days < 365.f, "full_charge_interval must be in (0, 365) days");
        full_charge_interval_s = (uint32_t) (days * 86400.f);
        bat_temp_min = chargerConf.getFloat("bat_temp_min", 0.f);
        bat_temp_derate = chargerConf.getFloat("bat_temp_derate", 45.f);
        bat_temp_max = chargerConf.getFloat("bat_temp_max", 55.f);
        assert_throw(bat_temp_min < bat_temp_derate && bat_temp_derate < bat_temp_max,
                     "need bat_temp_min < bat_temp_derate < bat_temp_max");
        const auto src = chargerConf.getString("bms_source", "mqtt");
        assert_throw(src == "mqtt" || src == "ha" || src == "ble", "bms_source must be mqtt, ha or ble");
#if !CONFIG_FUGU_WITH_HA_BMS
        assert_throw(src != "ha", "bms_source=ha needs a build with CONFIG_FUGU_WITH_HA_BMS");
#endif
#if !CONFIG_FUGU_WITH_BLE_BMS
        assert_throw(src != "ble", "bms_source=ble needs a build with CONFIG_FUGU_WITH_BLE_BMS");
#endif
        bmsSource = src == "ha" ? BmsHa : src == "ble" ? BmsBle : BmsMqtt;
    }
};

#ifdef ESP_PLATFORM
#include "esp_private/esp_clk.h"
#include "soc/rtc.h"

// RTC slow-clock counter (reset only with the RTC domain, unlike esp_rtc_get_time_us's retained sum) and its period
inline uint64_t rtcSlowTicks(float &tickUs) {
    tickUs = (float) esp_clk_slowclk_cal_get() * (1.f / (1 << RTC_CLK_CAL_FRACT));
    return rtc_time_get();
}
#else
inline uint64_t g_hostRtcUs = 0; // host: ticks, 0 = no RTC clock
inline float g_hostRtcTickUs = 1.f; // host: the period this boot's calibration reports
inline uint64_t rtcSlowTicks(float &tickUs) { tickUs = g_hostRtcTickUs; return g_hostRtcUs; }
#endif

// Charger state kept across esp_restart/panic/OTA in pinned RTC slow RAM (not across power loss).
// The first 20 B are the v2 layout (older builds read it unchanged); the balance part validates alone, the
// appended ceiling wait with balSum (a 40 B build leaves it stale, balSum moves on), the appended BMS offset with
// sum (a 48 B build leaves it stale: its bmsRef is in its own raw scale), the appended termination tag with sum and
// the save's RTC ticks (a 56 B build leaves it stale: not terminated).
struct ChargerRtc {
    uint32_t magic;
    uint32_t fullAgeS; // age of the last full charge, UINT32_MAX = unknown
    float bmsRef; // BMS remaining charge at that full, NAN = none
    uint8_t holiday, streak, gaps, override_;
    uint32_t sum;
    uint32_t balMagic;
    uint32_t balAgeS; // age of the last balance run, UINT32_MAX = forced due
    uint32_t balInBandS; // in-band time of the unfinished run
    uint32_t balSessS; // time in the current balance hold session
    uint32_t balSum;
    uint32_t balCeilS; // age of a run stopped on the cell ceiling, UINT32_MAX = none
    uint32_t balCeilSum;
    float bmsOff; // CoulombCounter offset bmsRef was saved with
    uint32_t offSum;
    uint32_t termSum; // termChecksum() while terminated, else ~, ^ STALE_KEY while BMS cells stale near full
    uint32_t rtcLo, rtcHi; // rtcSlowTicks() at the save

    static constexpr uint32_t MAGIC = 0x48444c32, BAL_MAGIC = 0x42414c32, STALE_KEY = 0x53544c46;
    [[nodiscard]] __attribute__((noinline)) static uint32_t fnv(const void *p, size_t words) {
        uint32_t h = 0x811c9dc5, w;
        for (size_t i = 0; i < words; ++i) {
            memcpy(&w, (const char *) p + 4 * i, 4);
            h = (h ^ w) * 16777619u;
        }
        return h;
    }
    [[nodiscard]] uint32_t checksum() const { return fnv(this, 4); }
    [[nodiscard]] uint32_t balChecksum() const { return fnv(&balMagic, 4); }
    [[nodiscard]] bool valid() const {
        return magic == MAGIC && sum == checksum() && holiday <= 1 && override_ <= 2;
    }
    [[nodiscard]] bool balValid() const { return balMagic == BAL_MAGIC && balSum == balChecksum(); }
    [[nodiscard]] uint32_t ceilChecksum() const { return fnv(&balSum, 2); }
    [[nodiscard]] bool ceilValid() const { return balValid() && balCeilSum == ceilChecksum(); }
    [[nodiscard]] uint32_t offChecksum() const { return (fnv(&bmsOff, 1) ^ sum) * 16777619u; }
    [[nodiscard]] bool offValid() const { return valid() && offSum == offChecksum() && std::isfinite(bmsOff); }
    [[nodiscard]] uint32_t termChecksum() const { return (fnv(&rtcLo, 2) ^ sum ^ 0x5445524d) * 16777619u; }
    [[nodiscard]] bool terminated() const { return valid() && termSum == termChecksum(); }
    [[nodiscard]] bool staleHeld() const { return valid() && termSum == (~termChecksum() ^ STALE_KEY); }
};
static_assert(offsetof(ChargerRtc, sum) == 16 && offsetof(ChargerRtc, balMagic) == 20
              && offsetof(ChargerRtc, balCeilS) == 40 && offsetof(ChargerRtc, bmsOff) == 48
              && offsetof(ChargerRtc, termSum) == 56 && sizeof(ChargerRtc) == 68, "ChargerRtc layout");

// BMS setters: one writer at a time (MQTT task vs the network task's BLE advert fallback, bms_adv.cpp). Nothing may
// log while holding it: logs publish over MQTT, whose task holds its API lock while it runs the setters.
#if CONFIG_FUGU_WITH_BMS_ADV
#ifdef ESP_PLATFORM
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#endif
struct BmsFeed {
#ifdef ESP_PLATFORM
    StaticSemaphore_t buf;
    SemaphoreHandle_t mux = xSemaphoreCreateRecursiveMutexStatic(&buf);
#endif
    std::atomic<uint32_t> gen{0}; // values accepted from the feed (not the advert path)
    bool adv = false; // the advert path holds the lock
};
inline BmsFeed &bmsFeed() {
    static BmsFeed f;
    return f;
}
struct BmsFeedLock {
#ifdef ESP_PLATFORM
    BmsFeedLock() { xSemaphoreTakeRecursive(bmsFeed().mux, portMAX_DELAY); }
    ~BmsFeedLock() { xSemaphoreGiveRecursive(bmsFeed().mux); }
#endif
    void wrote() { // an accepted value
        auto &f = bmsFeed();
        if (!f.adv) f.gen.fetch_add(1, std::memory_order_relaxed);
    }
};
#else
struct BmsFeedLock {
    BmsFeedLock() {}
    void wrote() {}
};
#endif

struct BatteryState {
    static constexpr auto VCELL_EXPIRATION_TIME_SEC = 180;
    static constexpr uint16_t IBAT_MIN_SAMPLES = 8; // smoothing warm-up before ibat is published
    static constexpr uint8_t TEMP_SENSORS = 4; // max bat_temp_topic entries

    volatile float vcell_high = 0; // voltage of highest cell reported by BMS
    volatile uint32_t vcell_high_t = 0; // frame id, low 32 bits of wallClockUs()
    volatile uint32_t vcell_high_ticks = 0; // freshness stamp, wallClockTicks(); the us frame id wraps every ~71.6 min
    volatile uint16_t cell_gap8 = 0; // [coarse ticks / 8] decaying max of the cell frame intervals, 0 none yet
    volatile uint32_t ibat_t = 0; // last ibat frame, same clock as vcell_high_t
    volatile float ibat_raw = NAN; // last ibat frame, unsmoothed
    volatile float vpack = NAN; // [V] BMS pack voltage
    volatile uint32_t vpack_t = 0; // last vpack frame, same clock as vcell_high_t
    volatile float temp[TEMP_SENSORS]{NAN, NAN, NAN, NAN}; // [°C] pack sensors from BMS
    volatile uint32_t temp_t[TEMP_SENSORS]{0, 0, 0, 0};
    volatile float cell_delta = NAN; // [V] BMS max - min cell voltage
    volatile uint32_t cell_delta_t = 0; // last delta frame, same clock as vcell_high_t

    EWMA<volatile float, float> vout_avg{60}; // time-averaged pack voltage
    CoulombCounter coulombCounter{}; // Ah-since-last-full tracker, used for recharge hysteresis

    void setVcellHigh(const float &vcell_high_) {
        const uint32_t now = wallClockTicks();
        if (vcell_high_ticks) { // learn the frame interval; outages (> 60 s) are not intervals
            const uint32_t gap8 = (now - vcell_high_ticks) << 3;
            const uint16_t g = cell_gap8 - (cell_gap8 >> 4);
            if (gap8 <= secToCoarseTicks(60) << 3) cell_gap8 = (uint16_t) std::max<uint32_t>(g, gap8);
        }
        vcell_high = vcell_high_;
        vcell_high_t = static_cast<uint32_t>(wallClockUs());
        vcell_high_ticks = now;
        coulombCounter.sampleOnCellFrame(vcell_high_ticks);
    }

    void setTemp(uint8_t i, float t) {
        if (i >= TEMP_SENSORS) return;
        temp[i] = (t > -40.f && t < 100.f) ? t : NAN; // NAN and sensor-fault values drop the sensor
        temp_t[i] = static_cast<uint32_t>(wallClockUs());
    }

    void setCellDelta(float d) {
        cell_delta = d;
        cell_delta_t = static_cast<uint32_t>(wallClockUs());
    }

    [[nodiscard]] bool haveValidCellVoltage() const {
        return vcell_high > 0 and cellAgeTicks() < secToCoarseTicks(VCELL_EXPIRATION_TIME_SEC);
    }

    [[nodiscard]] uint32_t cellAgeTicks() const { return wallClockTicks() - vcell_high_ticks; }

    // the cell frame is 3 learned intervals overdue (20..180 s), still within VCELL_EXPIRATION_TIME_SEC
    [[nodiscard]] bool cellLate() const {
        const uint32_t g = cell_gap8;
        return g && cellAgeTicks() > std::clamp<uint32_t>((3 * g) >> 3, secToCoarseTicks(20),
                                                          secToCoarseTicks(VCELL_EXPIRATION_TIME_SEC));
    }

    // producer (MQTT task): smooth ibat here and publish a single lock-free
    // snapshot the loop-task consumer only loads. NAN until IBAT_MIN_SAMPLES seen.
    void updateBatCurrent(const float &ibat) {
        _ibatEwma.add(ibat);
        ibat_raw = ibat;
        ibat_t = static_cast<uint32_t>(wallClockUs());
        if (_ibatSamples < IBAT_MIN_SAMPLES) ++_ibatSamples;
        if (_ibatSamples >= IBAT_MIN_SAMPLES)
            _ibatSmoothed.store(_ibatEwma.get(), std::memory_order_relaxed);
        coulombCounter.updateBatCurrent(ibat);
    }

    // consumer (loop task): NAN until smoothing is warm
    [[nodiscard]] float ibatSmoothed() const { return _ibatSmoothed.load(std::memory_order_relaxed); }
    [[nodiscard]] uint16_t ibatSamples() const { return _ibatSamples; } // warm at IBAT_MIN_SAMPLES

    void update(float vout, float /*iout*/) {
        vout_avg.add(vout);
        // note: iout = ibat + iload, but only BMS-reported ibat is used for termination
    }

private:
    EWMA<float> _ibatEwma{IBAT_MIN_SAMPLES}; // producer-private smoothing
    uint16_t _ibatSamples = 0; // producer-private warm-up counter
    std::atomic<float> _ibatSmoothed{NAN}; // single writer: producer
};

class Li_ChgTerminationCondition {
    /**
     * Charge termination condition for LFP (LiFePo4, Lithium Iron Phosphate) and other (?) Lithium Batteries
     * as described in https://nordkyndesign.com/charging-marine-lithium-battery-banks/
     * also see discussion https://github.com/fl4p/fugu-mppt-firmware/issues/31
     *
     * when full charged, the battery voltage is pinned. todo regulate battery current towards 0?
     */

    static constexpr uint8_t VFLOOR_STREAK_REQ = 4; // consecutive sub-threshold BMS frames to release on voltage
    static constexpr uint8_t VCEIL_STREAK_REQ = 2; // consecutive over-ceiling frames to latch (ignore 1-frame I·R spikes)
    static constexpr uint8_t VTERM_STREAK_REQ = 2; // consecutive over-line frames to latch
    // The cell voltage relaxes over minutes after a drop in charge current (cloud), the line would drop
    // at once: place the line with the decaying peak of the current instead.
    static constexpr float ILINE_TAU_S = 120.f;
    static constexpr uint32_t STALE_PAUSE_S = 600; // longest stale pause of a CV hold before the latch

    const BatChargerParams &p;
    bool terminated = false;
    float _v_term;
    uint8_t _vfloorStreak = 0; // sustained sub-threshold counter (transient I·R sag → 1-frame dips, ignore)
    uint8_t _ceilStreak = 0; // sustained over-ceiling counter (transient charge I·R spike → 1-frame, ignore)
    uint8_t _lineStreak = 0;
    float _iHold = 0; // recent peak of ibat, decaying with ILINE_TAU_S
    time_us _iHoldUs = 0;
    bool _cvHold = false, _tailOn = false;
    uint32_t _cvHoldTicks = 0, _tailTicks = 0; // wallClockTicks() at hold entry / tail start
    uint32_t _staleT = 0; // wallClockTicks() | 1 at a stale pause of the CV hold, 0 = none

    void _latch() {
        terminated = true;
        _cvHold = false;
        _staleT = 0;
        _vfloorStreak = 0;
        _ceilStreak = 0;
        _lineStreak = 0;
    }

public:
    bool balance = false; // balance run: a line crossing enters the hold even with cv_hold_max_s = 0; no tail/timeout exit

    [[nodiscard]] float v_term() const { return _v_term; }
    [[nodiscard]] bool cvHold() const { return _cvHold; }
    [[nodiscard]] uint32_t cvHoldS() const {
        return _cvHold || _staleT ? coarseTicksToSec((_staleT ? _staleT : wallClockTicks()) - _cvHoldTicks) : 0;
    }
    [[nodiscard]] bool stalePaused() const { return _staleT; }

    // BMS cell or ibat data went stale during the CV hold: pause it (left, the charger holds float as if latched),
    // resume on the next fresh cell frame, latch once stale STALE_PAUSE_S longer.
    void latchStale() {
        if (_staleT) {
            if (wallClockTicks() - _staleT < secToCoarseTicks(STALE_PAUSE_S)) return;
            ESP_LOGW("charger", "cv hold ended: BMS data stale after %u s (paused)", (unsigned) cvHoldS());
            _latch();
        } else if (_cvHold) {
            ESP_LOGW("charger", "cv hold paused: BMS data stale");
            _staleT = wallClockTicks() | 1;
            _cvHold = false;
        }
    }

    explicit operator bool() const { return terminated; }

    // a latch retained across a soft reset; the release rules apply from the first frame
    void restoreLatch() { _latch(); }


    explicit Li_ChgTerminationCondition(const BatChargerParams &params)
        : p(params),
          _v_term(params.cv_min) {
    }

    void reset() {
        terminated = false;
        _v_term = p.cv_min;
        _iHoldUs = 0;
        _vfloorStreak = 0;
        _ceilStreak = 0;
        _lineStreak = 0;
        _cvHold = false;
        _staleT = 0;
    }

    // One call per BMS cell frame (the streaks count frames).
    bool update(float vcell_high, float ibat, float ahSinceFull) {
        // Termination line: at ibat = tail_c_rate * Cbat the cell sits at cv_eoc; at ibat = 0 it sits at cv_min.
        // r models the apparent cell resistance implied by that line (defaults 3.5/3.325 V, 280Ah / 0.05 → 12.5mΩ).
        // See website/docs/internals/charger.md.
        float r = (p.cv_eoc - p.cv_min) / (p.tail_c_rate * p.Cbat);
        auto now = wallClockUs();
        _iHold = fmaxf(ibat, _iHoldUs ? _iHold * expf((float) (now - _iHoldUs) * (-1e-6f / ILINE_TAU_S)) : ibat);
        _iHoldUs = now;
        float vo = _iHold * r;
        _v_term = fminf(p.cv_min + fmaxf(0.f, vo), p.cv_eoc); // don't go beyond cv_eoc to avoid BMS cut-off
        float iBatFloor = -p.tail_c_rate * p.Cbat * 0.02f;

        // Hard per-cell ceiling backstop. The normal trigger compares against _v_term, which is capped at
        // cv_eoc so the cell is never intentionally pushed above the EOC voltage regardless of charge current.
        // The ceiling latches termination if the highest cell still reaches cv_ceiling (e.g. a transient I·R
        // spike or a misconfigured cv_eoc), current-independent; a short streak rejects a one-frame spike.
        bool ceilingLatch = false;
        if (!terminated and std::isfinite(p.cv_ceiling) and vcell_high >= p.cv_ceiling) {
            if (++_ceilStreak >= VCEIL_STREAK_REQ) ceilingLatch = true;
        } else {
            _ceilStreak = 0;
        }

        // a hold enters only in the tail band: a reset or decayed ibat peak puts the line near cv_min
        const bool holdMode = p.cv_hold_max_s or balance;
        bool lineLatch = false;
        if (!terminated and !_cvHold and ibat > iBatFloor and vcell_high > _v_term
            and !(holdMode and vcell_high < p.cv_eoc - p.cv_hold_band)) {
            if (++_lineStreak >= VTERM_STREAK_REQ) lineLatch = true;
        } else {
            _lineStreak = 0;
        }

        const uint32_t paused = _staleT; // fresh after a stale pause: back in the hold, its clock without the pause
        const bool resume = paused;
        _staleT = 0;
        if (!ceilingLatch and (resume or (lineLatch and holdMode))) {
            // CV hold: the charger holds the cell at cv_eoc and the current tapers; latch on the tail
            lineLatch = false;
            _lineStreak = 0;
            _cvHold = true;
            _tailOn = false;
            _vfloorStreak = 0;
            _cvHoldTicks = resume ? _cvHoldTicks + (wallClockTicks() - paused) : wallClockTicks();
        } else if (_cvHold and !ceilingLatch) {
            uint32_t now = wallClockTicks(), heldS = coarseTicksToSec(now - _cvHoldTicks);
            if (ibat < p.tail_c_rate * p.Cbat and vcell_high >= p.cv_eoc - p.cv_hold_band) {
                if (!_tailOn) { _tailOn = true; _tailTicks = now; }
            } else {
                _tailOn = false;
            }
            uint32_t tailS = _tailOn ? coarseTicksToSec(now - _tailTicks) : 0;
            if (!balance and tailS >= p.tail_hold_s) {
                ESP_LOGW("charger", "cv hold ended: tail %u s @ iBat %.2f", (unsigned) tailS, ibat);
                lineLatch = true;
            } else if (!balance and heldS > p.cv_hold_max_s) {
                ESP_LOGW("charger", "cv hold timeout after %u s", (unsigned) heldS);
                lineLatch = true;
            } else if (vcell_high < p.cv_min) {
                // sun gone: back to charging, not "full"
                if (++_vfloorStreak >= VFLOOR_STREAK_REQ) {
                    ESP_LOGW("charger", "cv hold left: vcHigh %.3f < cv_min after %u s", vcell_high, (unsigned) heldS);
                    _cvHold = false;
                    _vfloorStreak = 0;
                }
            } else {
                _vfloorStreak = 0;
            }
        }

        if (!terminated and (ceilingLatch or lineLatch)) {
            _latch();
            if (ceilingLatch)
                ESP_LOGW("charger", "Termination latched on cell ceiling: vcHigh(%.3f) >= cv_ceiling(%.3f) @ iBat=%.2f",
                         vcell_high, p.cv_ceiling, ibat);
        } else if (terminated and shouldRelease(vcell_high, ahSinceFull)) {
            terminated = false;
        }
        ESP_LOGD("charger", "term %u (iBat=%.2f vcHigh=%.3f vcTerm=%.3f vcD=%.3f ahSF=%.2f)",
                 terminated, ibat, vcell_high, _v_term, _v_term - vcell_high, ahSinceFull);
        return terminated;
    }

private:
    bool shouldRelease(float vcell_high, float ahSinceFull) {
        // Voltage-floor backstop in case the coulomb counter is misbehaving.
        // Require a sustained streak so a single I·R sag (50 A load spike →
        // vcell drops a few hundred mV for one BMS frame) doesn't release a
        // still-near-full pack.
        if (vcell_high < p.cv_min - p.recharge_vfloor_band) {
            if (++_vfloorStreak >= VFLOOR_STREAK_REQ) {
                ESP_LOGW("charger", "Termination release due to vcell_high(%.3f)<%.3f - %.3f (sustained %u frames)",
                         vcell_high, p.cv_min, p.recharge_vfloor_band, (unsigned) _vfloorStreak);
                _vfloorStreak = 0;
                return true;
            }
        } else {
            _vfloorStreak = 0;
        }
        if (std::isfinite(p.Cbat) && p.recharge_dod > 0.f && ahSinceFull > p.recharge_dod * p.Cbat) {
            ESP_LOGW("charger", "Termination release due to DoD: ahSinceFull(%.2f)>%.2f Ah (recharge_dod=%.2f)",
                     ahSinceFull, p.recharge_dod * p.Cbat, p.recharge_dod);
            return true;
        }
        return false;
    }
};

class BatteryCharger {
    static constexpr auto RLX = std::memory_order_relaxed;
    float vpack_pin = NAN;
    // Output-current limits [A] (NAN = none, _pLim: INFINITY) written by the LF task, read by Iout_max() on the RT core
    std::atomic<float> ioutLim{NAN}; // the battery-temperature policy

    // Smooths the OV-feedback pin against per-BMS-message noise. LFP's flat
    // discharge curve means mV-level cell-voltage noise gets multiplied by
    // OV_FEEDBACK_GAIN and would otherwise twitch the setpoint. Span chosen
    // to filter a single outlier without adding more than a few BMS-cycles
    // of latency.
    EWMA_N<4> _vPinFilt{};

    // 5 s linear glide of vpack_pin into Vbat_fallback when BMS data goes stale
    // (avoids a ~1 V step on the converter setpoint).
    LinearGlide _fallbackGlide{5'000'000};

    // 5 s linear glide of vpack_pin on termination transitions. Rising edge:
    // current pin → Vbat_fallback (LFP "float" voltage ≈ N_cells × cv_min) so
    // the converter holds the pack at a fixed reference and supplies the load
    // (i_bat ≈ 0). Falling edge: Vbat_fallback → Vbat_max so the recharge ramp
    // doesn't step the converter setpoint.
    LinearGlide _floatGlide{5'000'000};
    bool _wasTerminated = false;
    float _staleCap = NAN; // [V] bus cap latched for the cell-data gap that began at _staleCapTicks
    uint32_t _staleCapTicks = 0;
    // BMS cells stale near full: 1 converter held off, released 2 by the idle Vout, 3 by a measured discharge
    std::atomic<uint8_t> _staleFull{0};
    float _staleFullAh = NAN; // 1, 3: ahSinceFull at the hold-off (rebased on an ibat gap), 2: output Ah since the release
    uint16_t _staleBreaks = 0; // coulomb counter breaks seen
    uint32_t _staleLowT = 0, _staleRelT = 0; // wallClockTicks(): 1: idle Vout low since (0 none), 2: last sample; release
    // terminated without authority, joined at float because the pack discharges; also read on the RT core
    std::atomic<bool> _termJoin{false};
    uint8_t _termRestore = 0; // terminated at the soft reset: 1 latch on the first fresh cell frame, 2 latched
    uint32_t _termRestoreT = 0; // wallClockTicks() of the restore
    bool _wasCvHold = false, _apArm = false; // hold entered without an approach limit: cut pending
    std::atomic<float> _cvIlim{NAN}; // [A] CV hold: output-current limit (NAN = none)
    float _cvIbat = NAN; // [A] CV hold: pack-current target
    std::atomic<float> _joinIlim{NAN}; // [A] terminated and joined: output-current limit holding ibat ~0 (NAN = none)
    std::atomic<float> _capIlim{NAN}; // [A] ibat_pack_max: output-current limit (NAN = none)
    std::atomic<float> _lateIlim{NAN}; // [A] bulk with a late cell frame: output-current limit (NAN = none)
    uint32_t _capIbT = 0; // its last ibat frame
    bool _capCut = false; // that frame cut the limit proportionally
    uint32_t _joinIbT = 0; // its last ibat frame
    float _cvVprev = NAN, _cvIprev = NAN, _cvRise = NAN; // CV hold, previous cell frame: cell [V], ibat [A], rise [V/s]
    // ibat-frame prediction: ibat paired with the previous and the last cell frame [A], the last cell frame and its
    // rise over the previous one [V], the last ibat frame [A], output-current cap [A], excess cut since that cell
    // frame [A]
    float _pI0 = NAN, _pI = NAN, _pV = NAN, _pdV = NAN, _pIl = NAN, _pX = 0;
    std::atomic<float> _pLim{INFINITY};
    uint32_t _pT = 0, _pIbT = 0; // the last cell frame, the last ibat frame

    // Integrator step gate: advance vpack_pin only on a fresh BMS frame so the
    // step rate matches the cell-voltage update rate (otherwise loopLF at 1 Hz
    // runs the integrator 15× per BMS cycle and overshoots).
    uint32_t _lastBmsFrameUs = 0;

    uint32_t _lastTermFrameUs = 0; // termCond runs once per cell frame
    uint32_t _lastIbatFrameUs = 0; // load-following steps once per ibat frame

    bool _bmsCellSource = false; // a BMS cell-voltage topic was configured (termination can be evaluated)
    bool _termDecided = false; // termCond has seen enough cell frames to have latched (needs warm, fresh ibat)
    uint8_t _termEvals = 0;
    volatile bool _coldBlocked = false; // pack below bat_temp_min: hold ibat at 0 (loads are still served)
    volatile bool _partialHold = false; // Ah ceiling reached: hold SoC by following the load (ibat -> 0)
    float _hotScale = NAN; // derate factor for Iout_lim above bat_temp_derate (NAN = none)
    bool _wasHold = false, _wasCold = false;
    bool _holdSeeded = false; // hold seeded from a non-PSU positive bus voltage
    std::atomic<float> _wakeIlim{NAN}; // [A] load-follow wake current follower (NAN = inactive)
    time_us _lastFullUs = 0; // last termination latch (0 = none since boot)
    time_us _hStartUs = 0, _hLastUs = 0; // holiday: current 24 h bucket start, last tick
    float _hCovS = 0.f, _hDisS = 0.f, _hDisAh = 0.f; // bucket coverage [s], discharge time [s] and charge [Ah]
    uint32_t _hLastT = 0, _hFrames = 0, _hChg = 0; // ibat frames in the bucket, and how many changed value
    float _hLastI = NAN;
    uint8_t _hStreak = 0, _hGaps = 0; // consecutive quiet / unevaluable buckets
    volatile uint8_t _hOverride = 0; // 0 auto, 1 on, 2 off
    bool _holiday = false, _hEff = false; // detected, effective last tick
    uint32_t _fullAgeBootS = UINT32_MAX; // restored full-charge age at boot (no full since boot)
    bool _refFull = false; // the counter's BMS reference was taken at a real full (since boot or restored)
    ChargerRtc *_rtc = nullptr;
    // wallClockTicks(): tear-free on core 0
    uint32_t _balDoneT = 0, _balLastT = 0; // last completed run (0 = none since boot), last balance tick
    uint32_t _balAgeBootS = 0; // restored balance age at boot; unknown counts from boot
    float _balInBandS = 0.f, _balSessS = 0.f; // in-band time of the pending run, time in the current hold session
    uint32_t _balDeltaLastT = 0, _balDeltaSeenT = 0, _balCeilT = 0; // _balCeilT: run stopped on the cell ceiling
    uint8_t _balDeltaStreak = 0;
    bool _balForce = false, _balRun = false, _balHot = false, _balWasHold = false, _tempSource = false;
    volatile uint8_t _balReq = 0; // console request: 1 now, 2 skip

    // Consumer-side freshness of the producer's 32-bit frame stamps: the stamp only tells us a
    // frame arrived; when it changed is noted here on the 64-bit loop clock (wrap-free, no torn read).
    uint32_t _ibatLastT = 0, _tempLastT[BatteryState::TEMP_SENSORS]{};
    time_us _ibatSeenUs = 0, _tempSeenUs[BatteryState::TEMP_SENSORS]{};
    float _tempMin = NAN, _tempMax = NAN; // over fresh sensors, NAN when none
    uint32_t _wireLastT = 0;
    float _wirePrevI = NAN;
    // bat_c=auto
    std::atomic<float> _cbatIn{NAN}; // [Ah] bat_capacity_topic frame for the next update(), -1 unparsable
    float _cbatSaved = NAN; // [Ah] the NVS copy
    float _cbatCand = NAN; // [Ah] a rejected value; taken once it persists (a different pack)
    uint32_t _cbatCandT = 0; // wallClockTicks() of its first frame
    uint8_t _cbatCandN = 0;

    static constexpr float BAT_TEMP_HYST = 2.f; // [°C] cold-block release band
    static constexpr float CBAT_MIN = 1.f, CBAT_MAX = 10000.f; // [Ah] bat_c=auto: valid capacity
    static constexpr float CBAT_JUMP = 0.5f; // larger relative change: a glitch until it persists CBAT_CAND_S
    static constexpr uint32_t CBAT_CAND_S = 900;
    static constexpr time_us TEMP_EXPIRE_US = 3600ULL * 1000000ULL; // policy off without a frame (as without a sensor)
    static constexpr time_us IBAT_EXPIRE_US = 180ULL * 1000000ULL; // like VCELL_EXPIRATION_TIME_SEC
    static constexpr float IOUT_LIM_FLOOR = 0.25f; // the CC limiter normalizes by its setpoint; never 0
    static constexpr float APPROACH_V = 0.03f; // [V] CV hold approach band below cv_eoc (> one cell frame's rise)
    static constexpr float R_OHM = 0.0015f; // [Ohm] cell step 1-5 s after a pack-current step (field 0.8-2.3)
    static constexpr float PRED_V = 0.010f; // [V] ibat-frame prediction: room above cv_eoc
    static constexpr float HEADROOM_A = 2.f; // [A] a current limit stays at most this above the own iout
    static constexpr float STEP_A = 4.f; // [A] ibat-frame prediction: smallest step to measure the cell's rise per A
    static constexpr time_us BOOT_IDLE_US = 120ULL * 1000000ULL;
    static constexpr time_us HOLIDAY_DAY_US = 86400ULL * 1000000ULL;
    static constexpr time_us HOLIDAY_GAP_US = 60ULL * 1000000ULL; // longer tick or ibat-frame gap: not covered
    static constexpr float HOLIDAY_DIS_A = 0.2f, DEADBAND_EPS_A = 1e-4f; // [A] discharge below this counts; EWMA ULP margin
    static constexpr float HOLIDAY_MIN_DIS_S = 2 * 3600; // discharge time for an evaluable bucket
    static constexpr float HOLIDAY_EXIT_MIN_S = 3 * 3600, HOLIDAY_EXIT_K = 1.2f; // in-bucket exit: mean > K * holiday_ibat
    static constexpr float BAL_TEMP_MAX = 35.f; // [°C] balance runs deferred above (LFP storage range 0..35 °C)
    static constexpr uint32_t BAL_GAP_T = secToCoarseTicks(60); // older cell frames, longer tick/delta gaps: not counted
    static constexpr float BAL_TICK_S = 1048576e-6f; // [s] per coarse tick
    static constexpr uint8_t BAL_DELTA_FRAMES = 3; // consecutive delta frames <= balance_delta to finish early

    // Notes when a frame stamp changes; true while the last change is younger than maxAge.
    static bool _fresh(uint32_t stamp, uint32_t &last, time_us &seen, time_us now, time_us maxAge) {
        if (stamp != last) { last = stamp; seen = now; }
        return seen != 0 && (now - seen) < maxAge;
    }

public:
    BatChargerParams params{};
    Li_ChgTerminationCondition termCond{params};
    BatteryState batSt{};
    WireResistance wire{};
#if CONFIG_FUGU_WITH_WIRE_GUARD
    WireGuard wireGuard{};
    [[nodiscard]] bool wireTripped() const { return wireGuard.tripped(); }
#else
    static constexpr bool wireTripped() { return false; }
#endif


    explicit BatteryCharger() = default;

    __attribute__((cold)) void begin(const ConfFile &chargerConf) {
        params.load(chargerConf);
        termCond.reset(); // propagate just-loaded cv_min into termCond's v_term (was NAN at ctor time)
    }


    void _updateTermination() {
        if (_termRestore == 1 && batSt.haveValidCellVoltage()) {
            _termRestore = fullAgeS() < params.full_charge_interval_s ? 2 : 0;
            _termRestoreT = wallClockTicks();
            if (_termRestore) {
                termCond.restoreLatch();
                ESP_LOGI("charger", "termination restored (full %lus ago)", (unsigned long) fullAgeS());
            }
        }
        // Gate on the battery-current snapshot from the BMS/MQTT producer. It is
        // already smoothed over IBAT_MIN_SAMPLES there; no need to pace on the
        // converter's own iout (which is ibat + iload and cannot be used alone).
        float ibat = batSt.ibatSmoothed();
        bool ibatOk = std::isfinite(ibat) && ibatFresh();
        if (!batSt.haveValidCellVoltage() || !ibatOk) {
            // a restored latch is only kept while its release rules can run: no ibat warm-up or stale data, release
            if (_termRestore >= 2 && wallClockTicks() - _termRestoreT > secToCoarseTicks(BOOT_IDLE_US / 1000000)) {
                ESP_LOGW("charger", "restored termination released: BMS data n/a");
                termCond.reset();
                _termRestore = 0;
            }
            termCond.latchStale(); // not a verified full: the Ah reference stays
            return;
        }
        // a restored latch needs the live BMS charge: the DoD since the full is unknown without it
        if (_termRestore >= 2 && !batSt.coulombCounter.bmsSource()) {
            ESP_LOGW("charger", "restored termination released: BMS charge n/a");
            termCond.reset();
        }

        uint32_t frame = batSt.vcell_high_t;
        if (frame == _lastTermFrameUs) return; // streaks inside termCond count cell frames, not loop ticks
        _lastTermFrameUs = frame;

        bool wasTerm = bool(termCond);
        termCond.update(batSt.vcell_high, ibat, batSt.coulombCounter.updateDepth(wasTerm));
        if (!termCond) _termRestore = 0;
        // the line needs VTERM_STREAK_REQ frames to latch, so the boot sweep must not trust
        // "not terminated" before that many have been seen
        if (_termEvals < UINT8_MAX) ++_termEvals;
        _termDecided = _termEvals >= 2;
        if (!wasTerm && bool(termCond)) {
            // Rising edge — pack is full, re-zero the coulomb counter so the
            // recharge_dod hysteresis measures against this full point.
            batSt.coulombCounter.markFull();
            _refFull = std::isfinite(batSt.coulombCounter.bmsRef());
            _lastFullUs = wallClockUs();
            ESP_LOGI("charger", "Termination latched: ahSinceFull reset to 0");
            // in the hold or its approach
            if (termCond.balance && batSt.vcell_high >= params.cv_ceiling) {
                _balCeilT = wallClockTicks() | 1;
                ESP_LOGW("charger", "balance stopped on the cell ceiling, deferred");
            }
        }
    }

    // Age of the last completed balance run [s]; unknown counts from boot.
    [[nodiscard]] uint32_t balanceAgeS() const {
        return (_balDoneT ? 0 : _balAgeBootS) + coarseTicksToSec(wallClockTicks() - _balDoneT);
    }

    [[nodiscard]] bool balanceDue() const {
        return params.balance_interval_s && (_balForce || balanceAgeS() >= params.balance_interval_s);
    }

    // why a due run waits, nullptr when it may run
    [[nodiscard]] const char *balanceDeferWhy() {
        if (holiday()) return "holiday";
        if (_balHot) return "warm";
        if (_tempSource && !haveTemp()) return "temp n/a";
        // a run stopped on the cell ceiling waits interval/4, at least 20 h (not the next charge)
        if (_balCeilT && wallClockTicks() + 1 - _balCeilT
                         < secToCoarseTicks(std::max<uint32_t>(params.balance_interval_s / 4, 72000)))
            return "ceiling";
        if (!batSt.haveValidCellVoltage() || !ibatFresh()) return "BMS stale";
        return nullptr;
    }

    [[nodiscard]] bool balanceRunning() const { return termCond.balance && termCond.cvHold(); }
    [[nodiscard]] uint32_t balanceInBandS() const { return (uint32_t) _balInBandS; }
    // a latch kept across the reset waits for its first cell frame: no boot sweep before it
    [[nodiscard]] bool restorePending() const { return _termRestore == 1; }
    // full with fresh cells: the converter stays off (a start sweeps into the full pack), unless the pack discharges
    // with its highest cell below float and the join current limit is in place
    [[nodiscard]] bool fullHoldsOff() const {
        return staleFull() || (bool(termCond) && batSt.haveValidCellVoltage()
               && !(_termJoin.load(std::memory_order_relaxed) && std::isfinite(_joinIlim.load(std::memory_order_relaxed))
                    && batSt.vcell_high < params.cv_min));
    }
    // BMS cells went stale with the pack full, in the CV hold or near cv_eoc: the converter stays off
    [[nodiscard]] bool staleFull() const { return _staleFull.load(RLX) == 1; }
    // a kept latch is back and its cell data fresh: stops a converter that did not start on a discharging pack
    [[nodiscard]] bool restoredFull() const {
        return _termRestore >= 2 && bool(termCond) && batSt.haveValidCellVoltage()
               && !_termJoin.load(std::memory_order_relaxed);
    }

    // console requests, applied on the next update()
    void balanceNow() { _balReq = 1; }
    void balanceSkip() { _balReq = 2; }

    // A Vout reading low by more than vout_offset_max lets the stale-cell float pin overcharge a full pack
    // (2026-12-06), so a pack that was full, held or near cv_eoc gets no charge until the cells are fresh. Without
    // the BMS feed the discharge is counted when ibat stays fresh, else read from the idle pack voltage.
    // Releases need no BMS data and repeat: the idle Vout below cv_float - 0.1 V/cell for REL_S lets the unit run for
    // recharge_dod x bat_c of its own output or RUN_S, then it holds off and checks again.
    void _updateStaleFull(float vout, float iout, bool psu, bool wasTerm = false) {
        constexpr float NEAR_EOC = 0.05f, REL_CELL_DROP = 0.1f; // [V/cell] below cv_eoc, cv_min
        constexpr uint32_t REL_S = 1800, RUN_S = 600;
        const uint8_t st = _staleFull.load(RLX);
        if (psu || !_bmsCellSource || batSt.haveValidCellVoltage()) {
            if (st == 1) ESP_LOGW("charger", "stale-full hold-off ended: %s", psu ? "PSU" : "cells fresh");
            _staleFull.store(0, RLX);
            return;
        }
        const float dod = std::isfinite(params.Cbat) && params.recharge_dod > 0.f ? params.recharge_dod * params.Cbat
                                                                                   : NAN;
        const uint16_t br = batSt.coulombCounter.breaks();
        float ah = batSt.coulombCounter.ahSinceFull();
        const bool snap = !(br & 1) && batSt.coulombCounter.breaks() == br; // else a break is being published
        if (!snap) ah = NAN; // a NAN baseline rebases on the next update
        // the pack current of all units, integrated without a break since the baseline, the last frame < 25 s old
        const bool covered = snap && ibatFresh() && ibatAgeS() < CoulombCounter::BREAK_US / 1000000ULL &&
                             br == _staleBreaks;
        if (snap) _staleBreaks = br;
        const uint32_t now = wallClockTicks();
        const char *again = nullptr;
        if (st == 2) { // idle-Vout release: this unit's output Ah and run time
            const uint32_t dt = now - _staleLowT;
            if (!dt) return;
            _staleLowT = now;
            if (std::isfinite(iout) && iout > 0.f) _staleFullAh += iout * (float) dt * (1.048576f / 3600.f); // 2^20 us
            if (!(_staleFullAh >= dod) && now - _staleRelT < secToCoarseTicks(RUN_S)) return;
            again = _staleFullAh >= dod ? "output Ah" : "run time";
        } else if (st == 3) { // DoD release: half of the measured discharge back
            if (covered && ah - _staleFullAh > 0.5f * dod) return;
            again = covered ? "half the DoD back" : "ibat break";
        } else if (st == 0) {
            if (!(wasTerm || bool(termCond) || termCond.cvHold() || termCond.stalePaused() || _termRestore == 1 ||
                  batSt.vcell_high >= params.cv_eoc - NEAR_EOC))
                return;
            ESP_LOGW("charger", "BMS cells stale near full (vcell %.3f%s): converter held off", batSt.vcell_high,
                     wasTerm || bool(termCond) ? ", terminated" : _termRestore == 1 ? ", kept latch" : "");
        }
        if (st != 1) {
            if (again) ESP_LOGW("charger", "stale-full: converter held off again (%s)", again);
            _staleFull.store(1, RLX);
            _staleFullAh = ah;
            _staleLowT = 0;
            return;
        }
        uint8_t rel = 0;
        if (!covered || std::isnan(_staleFullAh)) _staleFullAh = ah; // a break rebases the count
        else if (ah - _staleFullAh > dod) rel = 3;
        if (params.n_cells && std::isfinite(iout) && iout < 0.05f && std::isfinite(vout) && vout > 0.f &&
            vout < params.n_cells * (params.cv_min - REL_CELL_DROP)) {
            if (!_staleLowT) _staleLowT = now | 1;
            else if ((int32_t) (now - _staleLowT) > (int32_t) secToCoarseTicks(REL_S) && !rel) rel = 2;
        } else _staleLowT = 0;
        if (!rel) return;
        ESP_LOGW("charger", "stale-full hold-off released (%s, Vout %.2f, %.1f Ah)", rel == 3 ? "DoD" : "idle Vout", vout,
                 rel == 3 ? ah - _staleFullAh : dod);
        _staleFull.store(rel, RLX);
        if (rel == 2) _staleFullAh = 0.f, _staleLowT = _staleRelT = now;
    }

    // Top-balancing run: while due and not deferred, a line crossing enters the CV hold (termCond.balance) and
    // it holds the highest cell at cv_eoc. Done after balance_hold_s in band or balance_delta on
    // BAL_DELTA_FRAMES delta frames; the hold then ends through its normal exits (tail, cv_hold_max_s), as it
    // does when the run is deferred or a session exceeds 2 balance_hold_s. The in-band time is kept until done.
    void _updateBalance() {
        uint32_t now = wallClockTicks(), dt = now - _balLastT;
        _balLastT = now;
        uint8_t q = _balReq;
        _balReq = 0;
        _balForce |= q == 1;
        if (q == 1) _balCeilT = 0;
        _balHot = haveTemp() && _tempMax > (_balHot ? BAL_TEMP_MAX - BAT_TEMP_HYST : BAL_TEMP_MAX);
        _balRun = balanceDue() && !balanceDeferWhy();
        bool hold = termCond.cvHold() || termCond.stalePaused(); // a stale pause keeps the session
        if (_balWasHold && !hold) _balSessS = 0.f; // session over (a reboot keeps it)
        _balWasHold = hold;
        if (hold && _balRun && dt <= BAL_GAP_T) _balSessS += dt * BAL_TICK_S;
        termCond.balance = _balRun && _balSessS <= 2 * params.balance_hold_s;
        bool newDelta = batSt.cell_delta_t != _balDeltaLastT;
        if (newDelta) {
            _balDeltaLastT = batSt.cell_delta_t;
            if (now - _balDeltaSeenT > BAL_GAP_T) _balDeltaStreak = 0;
            _balDeltaSeenT = now;
        }
        if (!(termCond.balance && hold && dt <= BAL_GAP_T && batSt.cellAgeTicks() < BAL_GAP_T
              && batSt.vcell_high >= params.cv_eoc - params.cv_hold_band)) {
            _balDeltaStreak = 0;
        } else {
            _balInBandS += dt * BAL_TICK_S;
            if (newDelta) _balDeltaStreak = batSt.cell_delta <= params.balance_delta ? _balDeltaStreak + 1 : 0;
        }
        if (q == 2 || _balInBandS >= params.balance_hold_s || _balDeltaStreak >= BAL_DELTA_FRAMES) {
            ESP_LOGI("charger", "balance %s: %u s in band", q == 2 ? "skipped" : "done", (unsigned) _balInBandS);
            _balDoneT = now | 1;
            _balInBandS = 0.f;
            _balForce = false;
            _balDeltaStreak = 0;
            termCond.balance = false;
        }
    }

    // Battery-temperature policy. Sensors expire individually after an hour without a frame; with none
    // fresh the policy is off, as without the feature. Cold: the pack current is held at 0 by the
    // load-follower (loads are still served; discharging a cold pack is fine). Hot: the follower
    // holds the pack current at the derated iout_max instead; that regulates the *pack* current even
    // when a sibling converter feeds it too. Without a fresh ibat both fall back to an output limit.
    void _updateTempLimit() {
        ioutLim.store(_tempLimit(), RLX);
    }

    float _tempLimit() {
        _hotScale = NAN;
        time_us now = wallClockUs();
        _tempMin = INFINITY; _tempMax = -INFINITY;
        for (uint8_t i = 0; i < BatteryState::TEMP_SENSORS; ++i) {
            float t = batSt.temp[i];
            if (!_fresh(batSt.temp_t[i], _tempLastT[i], _tempSeenUs[i], now, TEMP_EXPIRE_US) || !std::isfinite(t)) continue;
            if (t < _tempMin) _tempMin = t;
            if (t > _tempMax) _tempMax = t;
        }
        if (!std::isfinite(_tempMin)) {
            _tempMin = _tempMax = NAN;
            if (_coldBlocked) ESP_LOGW("charger", "pack temperature stale, cold block dropped");
            _coldBlocked = false;
            return NAN;
        }
        float release = params.bat_temp_min + BAT_TEMP_HYST;
        if (_tempMin < (_coldBlocked ? release : params.bat_temp_min)) {
            if (!_coldBlocked)
                ESP_LOGW("charger", "pack %.1f°C < %.1f°C: charging blocked until %.1f°C", _tempMin, params.bat_temp_min, release);
            _coldBlocked = true;
            return ibatFresh() ? NAN : IOUT_LIM_FLOOR; // no ibat to follow: idle
        }
        if (_coldBlocked) ESP_LOGI("charger", "pack %.1f°C: charging released", _tempMin);
        _coldBlocked = false;
        if (_tempMax > params.bat_temp_derate) {
            _hotScale = fmaxf(0.f, (params.bat_temp_max - _tempMax) / (params.bat_temp_max - params.bat_temp_derate));
            if (!ibatFresh()) return fmaxf(params.Iout_lim * _hotScale, IOUT_LIM_FLOOR); // assumes iload ~ 0
        }
        return NAN;
    }

    [[nodiscard]] bool ibatFresh() {
        return std::isfinite(batSt.ibatSmoothed())
               && _fresh(batSt.ibat_t, _ibatLastT, _ibatSeenUs, wallClockUs(), IBAT_EXPIRE_US);
    }
    [[nodiscard]] bool haveTemp() const { return std::isfinite(_tempMin); }
    [[nodiscard]] float tempMin() const { return _tempMin; }
    [[nodiscard]] float tempMax() const { return _tempMax; }
    [[nodiscard]] uint32_t ibatAgeS() const { return _ibatSeenUs ? (uint32_t) ((wallClockUs() - _ibatSeenUs) / 1000000ULL) : 0; }
    // read-only twin of ibatFresh(): a new frame seen by the last ibatFresh() call, within IBAT_EXPIRE_US
    [[nodiscard]] bool ibatRecent() const { return _ibatSeenUs && wallClockUs() - _ibatSeenUs < IBAT_EXPIRE_US; }
    [[nodiscard]] uint32_t tempAgeS() const {
        time_us newest = 0;
        for (auto t: _tempSeenUs) if (t > newest) newest = t;
        return newest ? (uint32_t) ((wallClockUs() - newest) / 1000000ULL) : 0;
    }

    // Holiday detection, per 24 h bucket: mean discharge current (ibat < -0.2 A) over the time it
    // discharged (at least 2 h). Charging is ignored. A bucket is evaluable
    // with >= 80 % ibat coverage and, after >= 2 h of discharge, a changing ibat (a stuck reading is not quiet);
    // an unevaluable one pauses the streak, two in a row reset it unless on holiday. holiday_days quiet buckets enter; a
    // mean above holiday_ibat ends it (in the running bucket after 3 h above 1.2 holiday_ibat).
    void _updateHoliday() {
        if (!(params.holiday_charge > 0.f)) {
            _holiday = false;
            _hStreak = _hGaps = 0;
            _hStartUs = 0;
            _hEff = false;
            return;
        }
        time_us now = wallClockUs();
        if (!_hStartUs) _hNewBucket(now);
        time_us dt = now - _hLastUs;
        _hLastUs = now;
        float ibat = batSt.ibatSmoothed();
        bool fresh = ibatFresh();
        if (batSt.ibat_t != _hLastT) {
            _hLastT = batSt.ibat_t;
            ++_hFrames;
            if (batSt.ibat_raw != _hLastI) ++_hChg;
            _hLastI = batSt.ibat_raw;
        }
        if (dt <= HOLIDAY_GAP_US && fresh && now - _ibatSeenUs <= HOLIDAY_GAP_US && std::isfinite(ibat)) {
            float s = dt * 1e-6f;
            _hCovS += s;
            if (ibat < -(HOLIDAY_DIS_A + DEADBAND_EPS_A)) { _hDisS += s; _hDisAh -= ibat * s * (1.f / 3600.f); }
        }
        float mean = holidayMeanA();
        if (_holiday && _hDisS >= HOLIDAY_EXIT_MIN_S && mean > HOLIDAY_EXIT_K * params.holiday_ibat) {
            _hStreak = 0;
            _hSet(false, mean);
        }
        if (now - _hStartUs >= HOLIDAY_DAY_US) {
            bool evaluable = _hCovS >= 0.8f * (HOLIDAY_DAY_US * 1e-6f)
                             && (_hDisS < HOLIDAY_MIN_DIS_S || _hChg * 20 >= _hFrames);
            mean = _hDisAh * 3600.f / fmaxf(_hDisS, HOLIDAY_MIN_DIS_S);
            if (!evaluable) {
                if (_hGaps < UINT8_MAX) ++_hGaps;
                if (_hGaps >= 2 && !_holiday) _hStreak = 0; // gaps never end an active holiday
            } else {
                _hGaps = 0;
                _hStreak = mean < params.holiday_ibat ? (uint8_t) (_hStreak < UINT8_MAX ? _hStreak + 1 : _hStreak) : 0;
                _hSet(_hStreak >= params.holiday_days, mean);
            }
            _hNewBucket(now);
        }
        bool eff = holiday();
        if (_hEff && !eff) _partialHold = false; // re-evaluate against the raised ceiling
        _hEff = eff;
    }

    void _hNewBucket(time_us now) {
        _hStartUs = _hLastUs = now;
        _hCovS = _hDisS = _hDisAh = 0.f;
        _hFrames = _hChg = 0;
    }

    void _hSet(bool h, float mean) {
        if (h != _holiday)
            ESP_LOGI("charger", "holiday %s: %u quiet days (mean discharge %.2f A, %.1f h)", h ? "on" : "off",
                     (unsigned) _hStreak, mean, _hDisS * (1.f / 3600.f));
        _holiday = h;
    }

    [[nodiscard]] float holidayMeanA() const { return _hDisS > 0.f ? _hDisAh * 3600.f / _hDisS : 0.f; }

    // effective: detection, or the console override
    [[nodiscard]] bool holiday() const {
        return params.holiday_charge > 0.f && (_hOverride == 1 || (_hOverride == 0 && _holiday));
    }

    // SoC ceiling in effect (0 = charge to full)
    [[nodiscard]] float ceiling() const {
        float c = params.partial_charge;
        if (holiday()) c = c > 0.f ? fminf(c, params.holiday_charge) : params.holiday_charge;
        return c;
    }

    // Age of the last full charge [s], from a reboot-surviving age when there was none since boot;
    // UINT32_MAX when unknown (a full charge is due).
    [[nodiscard]] uint32_t fullAgeS() const {
        if (_lastFullUs) return (uint32_t) ((wallClockUs() - _lastFullUs) / 1000000ULL);
        if (_fullAgeBootS == UINT32_MAX) return UINT32_MAX;
        return _fullAgeBootS + (uint32_t) (wallClockUs() / 1000000ULL);
    }

    // The deficit counts from a real full: one since boot, or the restored BMS reference while it is live.
    [[nodiscard]] bool deficitKnown() const {
        return _lastFullUs != 0 || (_refFull && batSt.coulombCounter.bmsSource());
    }

    // Partial-charge ceiling: after a full charge, stop at ceiling() (Ah-counted from that full) and
    // hold there by load-following until the pack has discharged recharge_dod (holiday_band on
    // holiday) below it, or until full_charge_interval expires (then charge to full for balancing).
    void _updatePartialHold() {
        if (_refFull && !_lastFullUs && batSt.coulombCounter.bmsSource() && std::isfinite(params.Cbat)) {
            float d = batSt.coulombCounter.deficit();
            if (!(d >= -0.05f * params.Cbat && d <= params.Cbat)) {
                ESP_LOGW("charger", "restored BMS ref dropped: deficit %.1f Ah", d);
                _refFull = false;
                batSt.coulombCounter.restoreRef(NAN);
            }
        }
        bool dataOk = batSt.haveValidCellVoltage() && ibatFresh(); // the deficit counter is only trusted live
        float lim = ceiling();
        bool enabled = lim > 0.f && std::isfinite(params.Cbat) && deficitKnown() && dataOk &&
                       fullAgeS() < params.full_charge_interval_s && !_balRun;
        if (!enabled || bool(termCond)) {
            if (_partialHold)
                ESP_LOGI("charger", "partial hold off (%s)", bool(termCond) ? "terminated" : !dataOk ? "BMS stale" : "full charge due");
            _partialHold = false;
            return;
        }
        float ah = batSt.coulombCounter.deficit();
        float ceilAh = (1.f - lim) * params.Cbat;
        float band = holiday() ? params.holiday_band : params.recharge_dod;
        if (!_partialHold && ah <= ceilAh) {
            _partialHold = true;
            ESP_LOGI("charger", "partial hold: %.0f%% reached (%.1f Ah since full)", lim * 100.f, ah);
        } else if (_partialHold && ah > ceilAh + band * params.Cbat) {
            _partialHold = false;
            ESP_LOGI("charger", "partial hold released: %.1f Ah since full", ah);
        }
    }

    // Restores from r if valid (else starts unknown), then keeps r up to date on every update(). q: the counter's
    // last BMS charge, used only with an offset r was saved with by this build.
    void attachRtc(ChargerRtc *r, CoulombCounter::Rtc *q = nullptr) {
        _rtc = r;
        float off = r->offValid() ? r->bmsOff : NAN;
        batSt.coulombCounter.attachRtc(q, off);
        if (!r->valid()) {
            ESP_LOGI("charger", "no retained state (power-on)");
            return;
        }
        if (r->fullAgeS < 365U * 86400U) {
            _fullAgeBootS = r->fullAgeS;
            if (std::isfinite(r->bmsRef)) {
                batSt.coulombCounter.restoreRef(r->bmsRef + (std::isfinite(off) ? off : 0.f));
                _refFull = true;
            }
        }
        // terminated at a soft reset (q kept): resume float. Needs the BMS ref (DoD since the full) and a full not
        // yet due. The RTC tick gap since the save, at this boot's period + 1 % (the period moves between
        // calibrations), spans this uptime (else the RTC clock restarted); the downtime goes into the age, and with
        // it into the next saves.
        if (r->terminated() && _refFull && q && q->valid()) {
            float tickUs;
            const uint64_t rtc = rtcSlowTicks(tickUs), saved = (uint64_t) r->rtcHi << 32 | r->rtcLo;
            const float gapS = (float) (rtc - saved) * tickUs * 1.01e-6f + 1.f, upS = wallClockUs() * 1e-6f;
            if (rtc > saved && gapS + CoulombCounter::RTC_TOL_S >= upS) {
                if (gapS > upS) _fullAgeBootS += (uint32_t) (gapS - upS);
                _termRestore = fullAgeS() < params.full_charge_interval_s;
            }
        }
        // held off until fresh cells (a release also returns held); ahSinceFull baseline NAN: set on the first update
        if (r->staleHeld() || r->terminated()) _staleFull.store(1, RLX);
        _holiday = r->holiday;
        _hStreak = r->streak;
        _hGaps = r->gaps;
        _hOverride = r->override_;
        ESP_LOGI("charger", "retained: full %lus ago%s%s%s, holiday %u (streak %u, override %u)",
                 (unsigned long) _fullAgeBootS, _refFull ? " (BMS ref)" : "", _termRestore ? ", terminated" : "",
                 staleFull() ? ", stale-full hold-off" : "",
                 (unsigned) _holiday,
                 (unsigned) _hStreak, (unsigned) _hOverride);
        if (r->balValid()) {
            _balForce = r->balAgeS == UINT32_MAX;
            _balAgeBootS = _balForce ? 0 : r->balAgeS;
            _balInBandS = (float) (r->balInBandS < 86400U ? r->balInBandS : 86400U);
            _balSessS = (float) (r->balSessS < 2 * 86400U ? r->balSessS : 2 * 86400U);
            if (r->ceilValid() && r->balCeilS != UINT32_MAX)
                _balCeilT = (wallClockTicks() - secToCoarseTicks(r->balCeilS)) | 1;
        }
    }

    void _saveRtc() {
        if (!_rtc) return;
        ChargerRtc r{};
        r.magic = ChargerRtc::MAGIC;
        r.fullAgeS = fullAgeS();
        r.bmsOff = batSt.coulombCounter.offset();
        r.bmsRef = r.fullAgeS != UINT32_MAX && _refFull ? batSt.coulombCounter.ref() - r.bmsOff : NAN;
        r.holiday = _holiday;
        r.streak = _hStreak;
        r.gaps = _hGaps;
        r.override_ = _hOverride;
        r.sum = r.checksum();
        r.balMagic = ChargerRtc::BAL_MAGIC;
        r.balAgeS = _balForce ? UINT32_MAX : balanceAgeS();
        r.balInBandS = (uint32_t) _balInBandS;
        r.balSessS = (uint32_t) _balSessS;
        r.balSum = r.balChecksum();
        r.balCeilS = _balCeilT ? coarseTicksToSec(wallClockTicks() + 1 - _balCeilT) : UINT32_MAX;
        r.balCeilSum = r.ceilChecksum();
        r.offSum = r.offChecksum();
        float tickUs;
        const uint64_t rtc = rtcSlowTicks(tickUs);
        r.rtcLo = (uint32_t) rtc, r.rtcHi = (uint32_t) (rtc >> 32);
        // pending: kept; a terminated word restores the hold-off too (an older build reads it unchanged)
        r.termSum = bool(termCond) || _termRestore == 1 ? r.termChecksum()
                    : ~r.termChecksum() ^ (_staleFull.load(RLX) ? ChargerRtc::STALE_KEY : 0u);
        *_rtc = r;
    }

    // 0 auto, 1 on, 2 off
    void setHolidayOverride(uint8_t o) { _hOverride = o; }
    [[nodiscard]] uint8_t holidayOverride() const { return _hOverride; }

    [[nodiscard]] float _holdFloor() const {
        // keep > 0: Vout_max() ignores a non-positive pin and would release to Vbat_max
        const float f = _partialHold && !_coldBlocked
                            ? params.n_cells * (params.cv_min - params.recharge_vfloor_band) - params.vout_offset_max
                            : 0.1f;
        return fmaxf(f, 0.1f);
    }

    // Load-following: nudge vpack_pin so the BMS pack current goes to ibatTarget (0: the converter
    // covers the load, nothing goes into the pack). One capped step per ibat frame; ibat is already
    // smoothed over IBAT_MIN_SAMPLES frames, so the step must stay small against the stiff pack
    // (tens of mΩ including cables) or the loop hunts. Without authority: never step down (0 A output
    // cannot lower ibat and only buries the pin), stay frozen while disabled at night (wakeV = NAN),
    // track a discharging cold pack's Vout downward without ever waking upward, and when enabled or
    // held in a Vout-capped no-MPP backoff (wakeV = Vout > 0) while ibat is below target - deadband,
    // arm a current follower (_wakeIlim) and ramp vpack_pin from max(vpack_pin, wakeV - WAKE_CAP_V)
    // up to wakeV + WAKE_CAP_V so a floored sibling wakes smoothly even across a negative-slope
    // load-dependent Vout offset. With authority: cold-blocked discharging steps stay within
    // Vout + COLD_CAP_V (following Vout down); partial-hold wind-up is bounded to bus plus
    // controller/sweep headroom (max(PARTIAL_HEADROOM_V, PARTIAL_HEADROOM_REL * bus)) and ohmic
    // rise to the target (PARTIAL_R_OHM * shortfall). Outside sweeps/scans/fades (probe), excess
    // above the cap drops at once when ibat_raw is over target + deadband (active overcharge) and
    // trims at <= min(STEP_MAX_V, 0.1 % of bus) per frame otherwise so VoutController's D term is
    // never kicked into CV while PV-limited.
    void _loadFollowStep(float ibat, float ibatTarget, bool authority, float wakeV = NAN, float voutNow = NAN,
                         float ioutNow = NAN, bool psu = false, bool sweep = false, bool probing = false) {
        constexpr float DEADBAND_A = 0.2f, GAIN_V_PER_A = 0.004f, STEP_MAX_V = 0.02f;
        constexpr float WAKE_CAP_V = 0.25f, COLD_CAP_V = 0.01f;
        constexpr float PARTIAL_HEADROOM_V = 0.20f, PARTIAL_HEADROOM_REL = 0.01f, PARTIAL_R_OHM = 0.05f;
        const bool probe = sweep || probing;
        if (psu || _coldBlocked) _wakeIlim.store(NAN, RLX);
        if (psu) return;
        const float floor = _holdFloor();
        vpack_pin = fminf(fmaxf(vpack_pin, floor), params.Vbat_max);
        uint32_t frame = batSt.ibat_t;
        if (frame == _lastIbatFrameUs) return;
        float err = ibat - ibatTarget;
        float step = fabsf(err) > DEADBAND_A + DEADBAND_EPS_A
                         ? fminf(fmaxf(-err * GAIN_V_PER_A, -STEP_MAX_V), STEP_MAX_V)
                         : 0.f;
        const float io = std::isfinite(ioutNow) ? fmaxf(ioutNow, 0.f) : 0.f;
        if (!authority) {
            if (_coldBlocked) {
                if (step > 0.f && std::isfinite(voutNow) && voutNow > 0.f) {
                    _lastIbatFrameUs = frame;
                    vpack_pin = fminf(vpack_pin, fmaxf(voutNow, floor));
                }
                return;
            }
            if (!(step > 0.f) || !(wakeV > 0.f) || !std::isfinite(wakeV)) {
                if (!(step > 0.f)) _wakeIlim.store(NAN, RLX);
                return;
            }
            if (std::isnan(_wakeIlim.load(RLX)))
                _wakeIlim.store(fminf(fmaxf(io + 0.5f, IOUT_LIM_FLOOR), params.Iout_lim), RLX);
            const float cap = fminf(fmaxf(wakeV + WAKE_CAP_V, floor), params.Vbat_max);
            if (!(vpack_pin < cap)) return;
            _lastIbatFrameUs = frame;
            const float prev = vpack_pin, base = fmaxf(vpack_pin, wakeV - WAKE_CAP_V);
            vpack_pin = fminf(fmaxf(base + step, floor), cap);
            if (vpack_pin - prev > STEP_MAX_V + 1e-4f)
                ESP_LOGI("charger", "hold wake: vpPin %.3f -> %.3fV (wake %.3fV, ibat %.1fA)",
                         prev, vpack_pin, wakeV, ibat);
            return;
        }
        _lastIbatFrameUs = frame;
        if (const float wl = _wakeIlim.load(RLX); std::isfinite(wl) && !probe) {
            constexpr float G = 0.25f, STEP_LIM_A = 2.f;
            if (step > 0.f && wl >= io + 0.75f * HEADROOM_A) {
                _wakeIlim.store(NAN, RLX); // PV-limited, not current-limited: free for sweeps
            } else if (step != 0.f) {
                const float d = fminf(fmaxf(-G * err, -STEP_LIM_A), STEP_LIM_A);
                const float next = fminf(fmaxf(wl + d, IOUT_LIM_FLOOR), fminf(io + HEADROOM_A, params.Iout_lim));
                _wakeIlim.store(next, RLX);
            }
        }
        if (_coldBlocked && step > 0.f) {
            if (!(voutNow > 0.f) || !std::isfinite(voutNow)) return;
            const float coldCap = fminf(fmaxf(voutNow + COLD_CAP_V, floor), params.Vbat_max);
            vpack_pin = fminf(fmaxf(fminf(vpack_pin, coldCap) + step, floor), coldCap);
            return;
        }
        if (_partialHold) {
            if (!(voutNow > 0.f) || !std::isfinite(voutNow)) {
                if (step < 0.f) vpack_pin = fminf(fmaxf(vpack_pin + step, floor), params.Vbat_max);
                return;
            }
            const float avg = batSt.vout_avg.get();
            const float bus = std::isfinite(avg) && avg > voutNow ? fminf(avg, voutNow + 0.15f) : voutNow;
            const float ibatRaw = std::isfinite(batSt.ibat_raw) ? batSt.ibat_raw : ibat;
            const float shortfall = fmaxf(ibatTarget - ibatRaw, 0.f);
            const float headroom = fmaxf(PARTIAL_HEADROOM_V, PARTIAL_HEADROOM_REL * bus) + PARTIAL_R_OHM * shortfall;
            const float cap = fminf(fmaxf(bus + headroom, floor), params.Vbat_max);
            const bool overRaw = ibatRaw > ibatTarget + DEADBAND_A;
            const float effStep = step > 0.f && overRaw ? 0.f : step;
            float next = vpack_pin;
            if (effStep < 0.f) {
                const float base = !probe && overRaw && vpack_pin > cap ? cap : vpack_pin;
                next = base + effStep;
                if (!probe && vpack_pin > cap)
                    next = fminf(next, fmaxf(vpack_pin - fminf(STEP_MAX_V, 0.001f * bus), cap));
            } else if (vpack_pin < cap) {
                next = fminf(vpack_pin + effStep, cap);
            } else if (!probe && vpack_pin > cap) {
                next = overRaw ? cap : fmaxf(vpack_pin - fminf(STEP_MAX_V, 0.001f * bus), cap);
            }
            vpack_pin = fminf(fmaxf(next, floor), params.Vbat_max);
            return;
        }
        vpack_pin = fminf(fmaxf(vpack_pin + step, floor), params.Vbat_max);
    }

    // Terminated converter joined on a discharging pack (also while off, so its start sweep is capped): on each ibat
    // frame the output-current limit moves by -G ibat (N units on one BMS: N G < 1), at most HEADROOM_A above the own
    // iout, so the pack current holds ~0 also when this unit's Vout reads low and the float pin does not cap it.
    // Once set it stays while terminated, also after leaving the join (a converter started meanwhile keeps it).
    // Fresh cells without fresh ibat: the floor. Stale cells end it (BMS-stale float path).
    void _joinStep(bool joined, bool fb, float iout) {
        constexpr float G = 0.25f;
        float lim = _joinIlim.load(std::memory_order_relaxed);
        const float io = std::isfinite(iout) ? fmaxf(iout, 0.f) : 0.f;
        if (!joined) lim = NAN;
        else if (!fb) lim = IOUT_LIM_FLOOR;
        else if (std::isnan(lim)) lim = io + HEADROOM_A, _joinIbT = batSt.ibat_t;
        else if (batSt.ibat_t != _joinIbT && std::isfinite(batSt.ibat_raw)) {
            _joinIbT = batSt.ibat_t;
            lim = fmaxf(fminf(lim - G * batSt.ibat_raw, io + HEADROOM_A), IOUT_LIM_FLOOR);
        }
        _joinIlim.store(lim, std::memory_order_relaxed);
    }

    // CV hold, BMS frames only (no Vout reading). Cell frame: pack-current target = measured ibat + K (cv_eoc -
    // vcell_high) / r, r the line's cell resistance; the cell loop gain per frame is K R / r with R the cell's
    // short-term dI->dV, < 1 also with a frame of lag. K_DOWN: R < r / 1.5 (8.3 mOhm at 280 Ah with the defaults; field 2-3 mOhm), fast
    // down so a cell above cv_eoc sheds the current before the steep top runs away. K_UP: R < 2 r, slow up, the
    // polarization relaxing after a cut is not room. Units on one BMS compute the same target, so it does not add
    // up. Ibat frame: the output-current limit moves G (target - ibat); N units sum to N G (dIbat/dIlim = 1), 2 G < 1
    // also with one frame of BMS lag. Up steps <= STEP_UP_A; the limit stays <= HEADROOM_A above the own iout
    // (PV-limited: no wind-up). BMS frames older than BLIND_S: the limit decays from iout_max towards the floor
    // (tau BLIND_TAU_S), as the expiry latch would end it; the floor holds for any number of units on the bus.
    void _cvHoldStep(bool step, float iout, float ibatCap) {
        // The per-frame correction damps the two-unit hold with a one-frame-late BMS current sample.
        constexpr float K_UP = 0.5f, K_DOWN = 1.5f, G = 0.25f, STEP_UP_A = 2.f, BLIND_TAU_S = 20.f;
        constexpr float RISE_VS = 0.00025f, AHEAD_S = 36.f; // [V/s] (3 mV per 12 s frame), [s]
        constexpr uint32_t RISE_DT_MIN_US = 3000000, RISE_DT_MAX_US = 30000000; // frame spacing for a rise (4 s BMS: jitter)
        constexpr uint32_t BLIND_S = 20; // 5 ibat frames
        const uint32_t age = std::max(ibatAgeS(), coarseTicksToSec(batSt.cellAgeTicks()));
        if (step && age > BLIND_S)
            _cvIlim.store(fmaxf(fminf(_cvIlim.load(RLX), params.Iout_lim * expf(((float) BLIND_S - (float) age) / BLIND_TAU_S)),
                                IOUT_LIM_FLOOR), std::memory_order_relaxed);
        const float ibat = batSt.ibat_raw;
        uint32_t frame = batSt.vcell_high_t;
        if (frame != _lastBmsFrameUs || std::isnan(_cvIbat)) {
            // near cv_eoc a cell rising beyond its ohmic step on two frame pairs (polarization building, tau
            // minutes) rises on: aim AHEAD_S ahead. A pair spaced outside RISE_DT_* (lost frames, burst) restarts it.
            const uint32_t dt = frame - _lastBmsFrameUs;
            _lastBmsFrameUs = frame;
            const bool dtOk = dt >= RISE_DT_MIN_US && dt <= RISE_DT_MAX_US;
            const float v = batSt.vcell_high;
            float r = dtOk ? (v - _cvVprev - R_OHM * (ibat - _cvIprev)) * 1e6f / (float) dt : NAN; // [V/s]
            // the ohmic term over-corrects an ibat step: a falling cell under a cut is no rise, a rising one under
            // an up-step skips the pair (keeps the last one for the next)
            if (r > 0 && v < _cvVprev) r = NAN;
            const bool upStep = r < 0 && v >= _cvVprev && ibat > _cvIprev;
            const float rise = upStep || std::isnan(r) ? NAN : r < _cvRise ? r : _cvRise; // NAN until two pairs
            _cvVprev = v, _cvIprev = ibat;
            if (!upStep) _cvRise = r;
            float err = params.cv_eoc - v;
            if (err < 2 * APPROACH_V && dtOk && rise > RISE_VS) err -= AHEAD_S * rise;
            _cvIbat = fminf(ibat + (err > 0 ? K_UP : K_DOWN) * err * params.tail_c_rate * params.Cbat
                                   / (params.cv_eoc - params.cv_min), ibatCap);
        }
        frame = batSt.ibat_t;
        if (frame == _lastIbatFrameUs) return;
        _lastIbatFrameUs = frame;
        if (!step) return;
        const float prev = _cvIlim.load(RLX), tgt = fminf(_cvIbat, ibatCap);
        float lim = fminf(fminf(prev + fminf(G * (tgt - ibat), STEP_UP_A), iout + HEADROOM_A), params.Iout_lim);
        lim = fmaxf(lim, IOUT_LIM_FLOOR);
        ESP_LOGD("charger", "cv hold: ibat %.2f -> %.2f A, ilim %.2f -> %.2f A", ibat, tgt, prev, lim);
        _cvIlim.store(lim, RLX);
        static uint32_t floorT = 0; // wallClockTicks() | 1 of the last floor warning, 0 = condition off
        if (lim > IOUT_LIM_FLOOR || batSt.vcell_high <= params.cv_eoc) floorT = 0;
        else if (batSt.vcell_high > params.cv_eoc + 0.010f
                 && (!floorT || wallClockTicks() - floorT >= secToCoarseTicks(600))) {
            floorT = wallClockTicks() | 1;
            ESP_LOGW("charger", "cv hold at floor: vcHigh %.3f, ibat %.2f A, iout %.2f A, ilim %.2f A, hold %u s",
                     batSt.vcell_high, ibat, iout, lim, (unsigned) termCond.cvHoldS());
        }
    }

    // ibat_pack_max. An ibat frame above the cap cuts the output-current limit to iout cap / ibat (all units scale
    // alike, the sum lands at or below the cap), also when engaged and the frame is over CUT_A above the cap; the
    // frame after a cut is skipped (with a frame of BMS lag it still shows the current before the cut). On other
    // frames the limit moves G (cap - ibat) as in the CV hold: every unit on the BMS backs off from the same reading,
    // N units sum to N G (N <= 3 with a frame of BMS lag). Up steps <= STEP_UP_A, at most HEADROOM_A above the own
    // iout (PV-limited: no wind-up). It ends when iout stays well below it with ibat RELEASE below the cap, and at
    // once without fresh ibat (back to iout_max, no step to the floor); it holds between frames. A sweep or PSU mode
    // skips frames.
    void _packCapStep(float iout, bool freeze) {
        constexpr float G = 0.25f, STEP_UP_A = 2.f, RELEASE = 0.1f;
        const float cap = params.Ibat_pack_max;
        const float cl = _capIlim.load(RLX);
        if (!(cap > 0.f) || !ibatFresh()) {
            if (std::isfinite(cl)) ESP_LOGW("charger", "pack cap off: no fresh ibat, iout_max %.1f A", params.Iout_lim);
            _capIlim.store(NAN, RLX);
            _capCut = false;
            return;
        }
        if (batSt.ibat_t == _capIbT) return;
        _capIbT = batSt.ibat_t;
        const float ibat = batSt.ibat_raw, io = std::isfinite(iout) ? fmaxf(iout, 0.f) : 0.f;
        if (freeze || !std::isfinite(ibat)) return;
        if (_capCut) {
            _capCut = false;
            return;
        }
        const float CUT_A = fmaxf(0.1f * cap, 1.f);
        if (std::isnan(cl) ? ibat > cap : ibat > cap + CUT_A) {
            const float lim = fmaxf(fminf(io * cap / ibat, std::isnan(cl) ? params.Iout_lim : cl), IOUT_LIM_FLOOR);
            _capIlim.store(lim, RLX);
            _capCut = true;
            ESP_LOGW("charger", "pack cap: ibat %.1f A > %.1f A, ilim %.1f A", ibat, cap, lim);
            return;
        }
        if (std::isnan(cl)) return;
        if (cl >= io + 0.75f * HEADROOM_A && ibat < (1.f - RELEASE) * cap) { // iout stays below it: not binding
            _capIlim.store(NAN, RLX);
            ESP_LOGI("charger", "pack cap released: ibat %.1f A, iout %.1f A", ibat, io);
            return;
        }
        const float lim = cl + fminf(G * (cap - ibat), STEP_UP_A);
        _capIlim.store(fmaxf(fminf(fminf(lim, io + HEADROOM_A), params.Iout_lim), IOUT_LIM_FLOOR), RLX);
    }

    // Pack-current target of the hold, the strictest of: cold 0 A; hot the derated iout_max; ibat_pack_max; partial
    // 0 A at or above the Ah ceiling (0.2 A deadband), and up to +1 A at 2 Ah below it so, while PV covers the load
    // with authority and no tighter limit, a small discharge or negative ibat drift in the measured deficit refills
    // instead of walking down to the release band.
    [[nodiscard]] float _holdIbatTarget() const {
        float t = INFINITY;
        if (_coldBlocked) t = 0.f;
        if (std::isfinite(_hotScale))
            t = fminf(t, std::isfinite(params.Iout_lim) ? fmaxf(params.Iout_lim, 0.f) * _hotScale : 0.f);
        if (params.Ibat_pack_max > 0.f) t = fminf(t, params.Ibat_pack_max);
        if (_partialHold) {
            float ceilAh = (1.f - ceiling()) * params.Cbat;
            t = fminf(t, fminf(fmaxf((batSt.coulombCounter.deficit() - ceilAh) * 0.5f, 0.f), 1.f));
        }
        return t;
    }

    void _updatePackVoltagePinning(bool voutAuthority = true, float vbat = INFINITY, float voutNow = NAN,
                                   bool psu = false, float ioutNow = NAN, bool sweep = false, float holdWakeV = NAN,
                                   bool probing = false) {
        // Pack-voltage-pinning regimes (first match wins):
        //   1) EOC feedback — cells above v_eoc: closed loop on vcell_high → v_eoc.
        //      Doubles as the over-target corrector during terminated float; pulls
        //      vpack_pin down until vcell_high reaches v_eoc (≈ cv_min at ibat≈0),
        //      self-correcting a Vout-ADC offset up to params.vout_offset_max (the
        //      depth it may pull below the nominal float floor). Suppressed when balancingMode
        //      is on, to let a passive balancer act at a fixed float voltage
        //      (unhealthy for an extended period of time, so only when explicitly
        //      requested).
        //   2) Terminated float — open-loop hold at Vbat_fallback.
        //   3) BMS-stale — glide to Vbat_fallback, less vout_offset_max for stale BMS cells (after a plateau reading: from the bus voltage, over 10 min).
        //   4) Bulk — push to Vbat_max (or ride the falling-edge glide).
        // Termination transitions are glided to avoid stepping the setpoint.

        bool balancingMode = false;

        bool batDataOk = batSt.haveValidCellVoltage() and std::isfinite(params.Cbat);
        const bool lateI = std::isfinite(_lateIlim.load(RLX)); // the late current cap held the bus down
        if (!batDataOk || !cellLateCap()) _lateIlim.store(NAN, RLX);
        bool nowTerm = bool(termCond) || termCond.stalePaused(); // a stale pause holds float as a latch does
        if (!nowTerm) _termJoin = false;
        auto nowUs = wallClockUs();

        // Absorption target: hold the highest cell at cv_eoc and let the current taper; the
        // termination line decides when it's done. Once terminated, hold it at cv_min (no trickle).
        // The target must not follow v_term(ibat): lowering the pin drops ibat, which lowers v_term,
        // which lowers the pin again, until ibat=0 and termination latches at cv_min (premature
        // termination seen on fry/flat 2026-07).
        float v_eoc = nowTerm ? params.cv_min : params.cv_eoc;

        // CV hold before termination: the cell loop sets an output-current limit from BMS frames. The pin stays at
        // Vbat_max (a protection ceiling only), so a Vout-sensor error cannot keep power flowing. PSU mode freezes it.
        float ibat = batSt.ibatSmoothed();
        bool cvHold = termCond.cvHold();
        _joinStep(nowTerm && !cvHold && !psu && batDataOk
                  && (_termJoin.load(std::memory_order_relaxed) || std::isfinite(_joinIlim.load(std::memory_order_relaxed))),
                  ibatFresh(), ioutNow);
        // Approach (hold mode): a cell within APPROACH_V of cv_eoc above the tail current overshoots (cell frames
        // seconds apart, steep top of charge). Cut the pack current to the tail current, the line's current at cv_eoc,
        // and let the hold loop take it from there; kept until the hold, a latch, stale data or a discharging pack.
        // A hold entered at low ibat (no cut) keeps it armed: it cuts once on reaching the band.
        const float iTail = params.tail_c_rate * params.Cbat, ibatNow = batSt.ibat_raw;
        const float band = params.cv_eoc - APPROACH_V;
        const bool apOk = !psu && !nowTerm && (params.cv_hold_max_s || termCond.balance) && batDataOk && ibatFresh()
                          && !_partialHold && !_coldBlocked && !(ibat < 0.f);
        const bool ap = !cvHold && apOk;
        // A pack-current step between cell frames (a load switching off) moves the cell by about R_OHM per ampere at
        // once. On each ibat frame the cell is predicted from the change since the last cell frame, and the own output
        // current capped by its share of the current above cv_eoc + PRED_V (_pLim, apart from the approach and hold
        // limits), at most the change since the previous cell frame and once per cell frame (_pX). A cell frame pairs
        // with the ibat frame before it, or with the first one after it if the cell rose by over half of what R_OHM
        // gives for that one (counted once). A step of STEP_A or more between two frames gives the cell's rise per
        // ampere (R_OHM..3 R_OHM). A later cell frame relaxes the cap by its room below cv_eoc + PRED_V; a cap above
        // iout + HEADROOM_A ends.
        float pLim = _pLim.load(RLX);
        const bool newI = batSt.ibat_t != _pIbT, iAfter = (int32_t) (batSt.ibat_t - batSt.vcell_high_t) >= 0;
        const bool pair = newI && iAfter && (batSt.vcell_high_t != _pT || (int32_t) (_pIbT - _pT) < 0);
        if (batSt.vcell_high_t != _pT) {
            pLim += fmaxf(params.cv_eoc + PRED_V - batSt.vcell_high, 0.f) / R_OHM;
            _pLim.store(pLim, RLX); // the cut below starts from it
            _pT = batSt.vcell_high_t, _pI0 = _pI, _pI = newI && iAfter ? _pIl : ibatNow;
            _pdV = batSt.vcell_high - _pV, _pV = batSt.vcell_high, _pX = 0;
        }
        if (newI) {
            if (pair && ibatNow > _pI && _pdV >= R_OHM * (0.5f * (_pI + ibatNow) - _pI0)) _pI = ibatNow;
            const float r = _pI - _pI0 >= STEP_A ? fminf(fmaxf(_pdV / (_pI - _pI0), R_OHM), 3.f * R_OHM) : R_OHM;
            const float a = ibatNow - _pI - (params.cv_eoc + PRED_V - batSt.vcell_high) / r, b = ibatNow - _pI0;
            const float x = (a <= b ? a : b < a ? b : NAN) - _pX; // NaN: unevaluable
            if (x > 0.f && ioutNow > 0.f && !sweep && !psu && (cvHold || apOk)) {
                const float lim = fmaxf(fminf(Iout_max(), ioutNow) - x * fminf(ioutNow / ibatNow, 1.f), IOUT_LIM_FLOOR);
                if (!(pLim < INFINITY))
                    ESP_LOGW("charger", "ibat step: vcHigh %.3f @ iBat %.2f (prev %.2f), now %.2f A, ilim %.2f A",
                             batSt.vcell_high, _pI, _pI0, ibatNow, lim);
                pLim = lim, _pX += x; // lim <= pLim: Iout_max() includes it
            }
            _pIbT = batSt.ibat_t, _pIl = ibatNow;
        }
        if (psu || !(cvHold || apOk) || pLim > ioutNow + HEADROOM_A) pLim = INFINITY;
        _pLim.store(pLim, RLX);
        float cvI = _cvIlim.load(RLX);
        if (cvHold && !_wasCvHold) _apArm = !std::isfinite(cvI);
        const bool cut = apOk && (cvHold ? _apArm : !std::isfinite(cvI)) && batSt.vcell_high >= band
                         && ibatNow > iTail;
        if (cut) {
            const float lim = std::isfinite(ioutNow) && !sweep ? fmaxf(ioutNow * iTail / ibatNow, IOUT_LIM_FLOOR) : iTail;
            cvI = std::isfinite(cvI) ? fminf(cvI, lim) : lim; // a cut never raises a hold's limit
            _cvIbat = fminf(iTail, _holdIbatTarget());
            _lastBmsFrameUs = batSt.vcell_high_t;
            _lastIbatFrameUs = batSt.ibat_t;
            _cvVprev = batSt.vcell_high, _cvIprev = ibatNow, _cvRise = NAN;
            _apArm = false;
            ESP_LOGW("charger", "cv approach%s: vcHigh %.3f @ iBat %.2f, ilim %.2f A", cvHold ? " (hold)" : "",
                     batSt.vcell_high, ibatNow, cvI);
        }
        // Boot: cell frames near the top before termination could be evaluated (ibat warm-up): idle. Without an ibat
        // source it ends BOOT_IDLE_US after boot.
        bool boot = !_termDecided && batSt.haveValidCellVoltage()
                    && (std::isfinite(cvI) || batSt.vcell_high >= band)
                    && (batSt.ibat_t || nowUs < BOOT_IDLE_US);
        if (boot) {
            if (!std::isfinite(cvI)) ESP_LOGW("charger", "boot: vcHigh %.3f, idle until the BMS frames", batSt.vcell_high);
            cvI = IOUT_LIM_FLOOR;
            _cvIbat = NAN;
        } else if (!cvHold && !ap) {
            cvI = NAN;
        }
        if (cvHold != _wasCvHold) {
            _wasCvHold = cvHold;
            if (cvHold) {
                if (!std::isfinite(cvI))
                    cvI = sweep ? params.tail_c_rate * params.Cbat
                              : std::isfinite(ioutNow) ? fmaxf(ioutNow, IOUT_LIM_FLOOR) : params.Iout_lim;
                if (!cut) _lastBmsFrameUs = ~batSt.vcell_high_t, _cvVprev = _cvRise = NAN; // target from this frame
                if (const uint32_t heldS = termCond.cvHoldS()) // a stale pause's resume keeps the clock
                    ESP_LOGW("charger", "cv hold resumed after %u s: vcHigh %.3f @ iBat %.2f, ilim %.2f A",
                             (unsigned) heldS, batSt.vcell_high, ibat, cvI);
                else
                    ESP_LOGW("charger", "cv hold: vcHigh %.3f > line %.3f @ iBat %.2f, ilim %.2f A",
                             batSt.vcell_high, termCond.v_term(), ibat, cvI);
            } else {
                // a latch glides to float from the bus as read now: no output step
                if (nowTerm && std::isfinite(voutNow)) vpack_pin = fminf(voutNow, params.Vbat_max);
                cvI = NAN;
                ESP_LOGI("charger", "cv hold left (%s), vpPin %.3fV",
                         termCond.stalePaused() ? "paused" : nowTerm ? "terminated" : "charging", vpack_pin);
            }
        }
        _cvIlim.store(cvI, RLX);
        if (cvHold || (ap && !boot && std::isfinite(cvI))) {
            vpack_pin = params.Vbat_max;
            _vPinFilt.reset();
            _fallbackGlide.reset();
            _floatGlide.reset();
            _wasTerminated = false;
            _wasHold = false; // a load-follow hold after this one starts at the bus
            _wasCold = false;
            _holdSeeded = false;
            _wakeIlim.store(NAN, RLX);
            _cvHoldStep(!psu && !sweep, ioutNow, _holdIbatTarget()); // a sweep's own current dip must not pull it down
            return;
        }

        // hot: derates the charge only, a terminated pack holds float
        bool hold = ibatFresh() && (_partialHold || _coldBlocked || (std::isfinite(_hotScale) && !nowTerm));
        const bool coldEdge = hold && _coldBlocked && !_wasCold;
        _wasCold = hold && _coldBlocked;
        if (!hold || psu || coldEdge) {
            _holdSeeded = false;
            _wakeIlim.store(NAN, RLX);
        }
        auto seedHoldPin = [&]() {
            if (psu || _holdSeeded) return;
            if (std::isfinite(voutNow) && voutNow > 0.f) {
                const float bus = fminf(fmaxf(voutNow, _holdFloor()), params.Vbat_max);
                vpack_pin = coldEdge && std::isfinite(vpack_pin) ? fminf(vpack_pin, bus) : bus;
                _holdSeeded = true;
                return;
            }
            const float avg = batSt.vout_avg.get();
            const float fallback = std::isfinite(avg) && avg > 0.f ? avg : _holdFloor();
            vpack_pin = fminf(fmaxf(fallback, _holdFloor()), params.Vbat_max);
        };
        if (hold != _wasHold) {
            if (hold) {
                seedHoldPin();
                ESP_LOGI("charger", "hold (%s): load-following from vpPin %.3fV, ibat -> %.1fA",
                         _coldBlocked ? "cold" : _partialHold ? "partial" : "hot",
                         std::isfinite(vpack_pin) ? vpack_pin : _holdFloor(), _holdIbatTarget());
            } else {
                float from = std::isfinite(vpack_pin) ? vpack_pin : params.Vbat_max;
                _floatGlide.start(from, params.Vbat_max, nowUs);
                ESP_LOGI("charger", "hold end, gliding vpPin %.3fV -> %.3fV", from, params.Vbat_max);
            }
            _wasHold = hold;
        }
        if (hold) {
            _vPinFilt.reset();
            _fallbackGlide.reset();
            _floatGlide.reset();
            _wasTerminated = false;
            seedHoldPin();
            if (std::isnan(vpack_pin)) vpack_pin = _holdSeeded ? params.Vbat_max : _holdFloor();
            _loadFollowStep(ibat, _holdIbatTarget(), voutAuthority, holdWakeV, voutNow, ioutNow, psu, sweep, probing);
            return;
        }

        // No authority over the (shared) bus — floored / ~0 output, no plant response.
        if (!voutAuthority && batDataOk) {
            if (nowTerm) {
                // Terminated/full pack: yield LOW. Climbing to Vbat_max here would push current into a
                // full pack and limit-cycle against the EOC re-clamp (sibling converter already holds the
                // bus and regulates termination). Pin at the EOC float floor so this converter targets the
                // resting full-pack voltage and sits at ~0 current; it re-takes the bus once termination
                // releases (recharge) via the branch below.
                // While the pack discharges, nothing covers the load: join at the float target the
                // sibling holds, or start a stopped converter (fullHoldsOff). A fixed target, so a disabled
                // converter cannot wind it up.
                constexpr float JOIN_A = 1.0f, LEAVE_A = 0.5f;
                bool fresh = ibatFresh();
                if (!fresh || ibat > LEAVE_A) _termJoin = false;
                else if (ibat < -JOIN_A) _termJoin = true;
                float target = _termJoin ? params.Vbat_fallback : params.Vbat_fallback - params.vout_offset_max;
                if (std::isnan(vpack_pin) || fabsf(vpack_pin - target) > 0.01f)
                    ESP_LOGW("charger", "no Vout authority (terminated): %s %.3f -> %.3f (ibat %.1fA)",
                             _termJoin ? "join" : "yield", vpack_pin, target, ibat);
                vpack_pin = target;
                _vPinFilt.reset();
                _fallbackGlide.reset();
                _floatGlide.reset();
                _wasTerminated = nowTerm;
            } else {
                // Not full: release the pin upward so this converter keeps a real target and can climb
                // back to re-take the bus; the controlling converter still regulates it meanwhile.
                // A late cell frame keeps the bulk cap until the next frame or expiry.
                if (!(cellLateCap() && std::isfinite(vpack_pin)))
                    releaseVoutPinning("no Vout authority");
            }
            return;
        }

        if (nowTerm != _wasTerminated) {
            float from = std::isfinite(vpack_pin) ? vpack_pin : params.Vbat_fallback;
            float to = nowTerm ? params.Vbat_fallback : params.Vbat_max;
            _floatGlide.start(from, to, nowUs);
            ESP_LOGI("charger", "Term %s, gliding vpPin %.3fV -> %.3fV over %ums",
                     nowTerm ? "latched" : "released", from, to,
                     (unsigned) (_floatGlide.durationUs() / 1000));
            _wasTerminated = nowTerm;
        }

        bool eocFeedback = voutAuthority && batDataOk && batSt.vcell_high >= v_eoc && !(balancingMode && nowTerm);

        if (eocFeedback) {
            // Integrate the cell-overvoltage error into vpack_pin itself; drives
            // vcell_high → v_eoc with no steady-state floor. Step only when a new
            // BMS frame arrives so the per-frame drop = gain·err regardless of
            // loopLF cadence; the EWMA on vPin_raw still damps single-frame outliers.
            _fallbackGlide.reset();
            _floatGlide.reset();
            constexpr float OV_FEEDBACK_GAIN = 1.f;
            uint32_t bmsFrameUs = batSt.vcell_high_t;
            bool newBmsFrame = bmsFrameUs != _lastBmsFrameUs;
            if (newBmsFrame || std::isnan(vpack_pin)) {
                _lastBmsFrameUs = bmsFrameUs;
                float base = std::isfinite(vpack_pin) ? vpack_pin : fminf(batSt.vout_avg.get(), vbat);
                // Floor below the nominal float voltage by the tolerated Vout offset so this BMS-driven loop
                // can still pull the highest cell down to v_eoc when our Vout reads low (otherwise the float
                // floor, in our offset Vout frame, pins a full pack above EOC and trickles current into it).
                // The per-cell voltage error must be scaled by the number of cells to become a pack-voltage correction.
                float vPin_raw = fmaxf(base - (batSt.vcell_high - v_eoc) * params.n_cells * OV_FEEDBACK_GAIN,
                                       params.Vbat_fallback - params.vout_offset_max);
                _vPinFilt.add(vPin_raw);
                float vPin = _vPinFilt.get();
                if (std::isnan(vpack_pin) or vPin < vpack_pin - 0.01f)
                    ESP_LOGI("charger", "update vpPin:=%.3fV (raw=%.3f cvHigh=%.3f v_eoc=%.3f vbat_avg=%.3f)",
                             vPin, vPin_raw, batSt.vcell_high, v_eoc, batSt.vout_avg.get());
                vpack_pin = vPin;
            }
        } else if (nowTerm && batDataOk) {
            // balancing mode / float
            // terminated float: hold an absolute target, ignore feedback/EWMA
            // this keep LFP float, with a small charge current, considered unhealthy for an extended period of time
            // No glide when termination latched without authority: hold the float target directly.
            _vPinFilt.reset();
            _fallbackGlide.reset();
            vpack_pin = _floatGlide.active() ? _floatGlide.value(nowUs) : params.Vbat_fallback;
        } else if (!batDataOk) {
            // missing bat data -> glide to the fallback; stale BMS cells to the fallback less the tolerated Vout error:
            // without the cell feedback a Vout reading low by up to vout_offset_max must not hold a full pack above float
            _vPinFilt.reset();
            _floatGlide.reset();
            const bool stale = _bmsCellSource && !batSt.haveValidCellVoltage();
            const float floorV = params.Vbat_fallback - (stale ? params.vout_offset_max : 0.f);
            // A cell-data gap after a plateau reading: cap at the bus voltage it left, ramping down to the
            // floor over STALE_HOLD_SEC, instead of dropping below a charging pack at once.
            // The cap is latched once per gap so a pin release cannot raise it.
            constexpr float STALE_HOLD_CELL_MARGIN = 0.05f, STALE_HOLD_HEADROOM = 0.1f; // [V]
            constexpr uint32_t STALE_HOLD_SEC = 600;
            const uint32_t age = batSt.cellAgeTicks(),
                    t0 = secToCoarseTicks(BatteryState::VCELL_EXPIRATION_TIME_SEC),
                    span = secToCoarseTicks(STALE_HOLD_SEC);
            float from = std::isfinite(vpack_pin) ? vpack_pin : params.Vbat_fallback;
            if (_staleCapTicks != batSt.vcell_high_ticks) {
                _staleCapTicks = batSt.vcell_high_ticks;
                const float bus = fminf(batSt.vout_avg.get(), voutNow); // voutNow NAN: the average alone
                _staleCap = (!nowTerm && std::isfinite(params.Cbat) && batSt.vcell_high > 0 &&
                             batSt.vcell_high < params.cv_min + STALE_HOLD_CELL_MARGIN &&
                             std::isfinite(batSt.vout_avg.get()) && bus > 0 && age < t0 + span)
                                ? fmaxf(floorV, lateI && from < params.Vbat_max ? from : fminf(from, bus + STALE_HOLD_HEADROOM))
                                : NAN;
            }
            float to = floorV;
            if (std::isfinite(_staleCap) && !nowTerm)
                to -= (floorV - _staleCap) *
                        (1.f - fminf(1.f, (float) (age > t0 ? age - t0 : 0) / (float) span));
            if (!_fallbackGlide.active()) {
                // entering fallback — capture current pin as the glide origin
                _fallbackGlide.start(from, to, nowUs);
                auto what = !batSt.haveValidCellVoltage() ? "Cell Voltage" : "Pack Capacity";
                ESP_LOGW("charger", "%s n/a, gliding vpPin %.3fV -> %.3fV over %ums%s",
                         what, from, to, (unsigned) (_fallbackGlide.durationUs() / 1000),
                         std::isfinite(_staleCap) ? ", then to the fallback" : "");
            }
            const float g0 = _fallbackGlide.from();
            vpack_pin = g0 + (to - g0) * _fallbackGlide.progress(nowUs);
        } else {
            // bulk charging
            _vPinFilt.reset();
            _fallbackGlide.reset();
            // ride the falling-edge glide if it's still ramping, otherwise jump
            const float prev = vpack_pin;
            vpack_pin = _floatGlide.active() ? _floatGlide.value(nowUs) : params.Vbat_max;
            // a late cell frame: cap at the averaged bus voltage instead of charging blind until the cells expire,
            // and halve the output current (a Vout reading that drops under the cap defeats the voltage cap). The
            // voltage cap then holds: the bus the halved current lowers is no reference
            if (cellLateCap()) {
                float bus = fminf(batSt.vout_avg.get(), voutNow) + 0.1f; // the bus itself overcharges at the knee
                if (lateI && prev < vpack_pin) bus = prev; // a released pin (PSU off, pack change) recaps from the bus, keeping the current cap
                else if (!lateI && ioutNow > 0.f) _lateIlim.store(fmaxf(0.5f * fminf(ioutNow, Iout_max()), IOUT_LIM_FLOOR), RLX);
                if (bus > 0.1f) {
                    if (!(prev < vpack_pin))
                        ESP_LOGW("charger", "cell frame late (%u s): holding %.2fV, %.1fA",
                                 (unsigned) coarseTicksToSec(batSt.cellAgeTicks()), bus, _lateIlim.load(RLX));
                    vpack_pin = fminf(fminf(vpack_pin, bus), std::isfinite(prev) ? prev : vpack_pin);
                }
            }
        }
    }


    // BMS values from MQTT, Home Assistant or the BLE client. False: value ignored.
    bool bmsVcellHigh(float v) {
        if (!std::isfinite(v) || v <= 0) return false;
        BmsFeedLock l;
        batSt.setVcellHigh(v);
        l.wrote();
        return true;
    }

    bool bmsIbat(float i) {
        if (!std::isfinite(i)) return false;
        BmsFeedLock l;
        batSt.updateBatCurrent(i);
        l.wrote();
        return true;
    }

    bool bmsTemp(uint8_t i, float t) {
        if (!std::isfinite(t)) return false;
        BmsFeedLock l;
        batSt.setTemp(i, t);
        l.wrote();
        return true;
    }

    // remaining charge [Ah]: a deficit shared by all chargers on this BMS
    // out: the re-seed for the caller to log (the caller holds BmsFeedLock), else logged here
    bool bmsCharge(float ah, CoulombCounter::Reseed *out = nullptr) {
        if (!std::isfinite(ah) || ah < 0) return false;
        CoulombCounter::Reseed r{};
        {
            BmsFeedLock l;
            float tickUs;
            uint64_t rtc = rtcSlowTicks(tickUs);
            batSt.coulombCounter.setBmsCharge(ah, wallClockTicks(), rtc, tickUs, &r);
            l.wrote();
        }
        if (out) *out = r;
        else r.log();
        return true;
    }

    bool bmsCellDelta(float d) {
        if (!std::isfinite(d) || d < 0) return false;
        BmsFeedLock l;
        batSt.setCellDelta(d);
        l.wrote();
        return true;
    }

    bool bmsVpack(float v) {
        if (!std::isfinite(v) || v <= 0) return false;
        BmsFeedLock l;
        batSt.vpack = v;
        batSt.vpack_t = static_cast<uint32_t>(wallClockUs());
        l.wrote();
        return true;
    }

    // bat_c=auto: taken by the next update()
    void bmsCapacity(float ah) {
        if (params.cbatAuto()) _cbatIn.store(std::isfinite(ah) ? ah : -1.f);
    }

    // a BMS source with a cell voltage (termination can be evaluated) and with temperatures
    __attribute__((cold)) void beginBms(bool cell, bool temp) {
        _bmsCellSource = cell;
        if (cell && std::isnan(vpack_pin)) vpack_pin = params.Vbat_fallback; // a restart keeps the live pin
        _tempSource = temp;
    }

    // mqtt.conf names the BMS topics: known before the MQTT service starts (no network at boot)
    __attribute__((cold)) void bindMqttBms(const ConfFile &mqttConf) {
        if (params.bmsSource == BatChargerParams::BmsMqtt)
            beginBms(!mqttConf.getString("cell_voltages_max_topic", "").empty(),
                     !mqttConf.getString("bat_temp_topic", "").empty());
    }

    __attribute__((cold)) void beginMqtt(const ConfFile &mqttConf) {
        if (params.bmsSource == BatChargerParams::BmsMqtt) subscribeBms(mqttConf);

        auto topic = mqttConf.getString(mqttConf.aliasKey("iout_lim_topic", "ibat_lim_topic", true), ""); // MQTT keeps running
        if (!topic.empty())
            MQTT.subscribeTopic(topic, [&](const char *dat, int len) {
                float v = strntof(dat, len);
                if (!std::isfinite(v) || v < 0) {
                    LOG_VALUE_IGNORED("charger", "Iout_lim", len, dat);
                    return;
                }
                auto prev = params.Iout_lim;
                params.Iout_lim = v;
                ESP_LOGI("charger", "Iout_lim= %.3f A (was %.3f)", params.Iout_lim, prev);
            });
    }

    __attribute__((cold)) void subscribeBms(const ConfFile &mqttConf) {
        auto topic = mqttConf.getString("cell_voltages_max_topic", "");
        const bool cell = !topic.empty();
        if (cell)
            MQTT.subscribeTopic(topic, [&](const char *dat, int len) {
                if (!bmsVcellHigh(strntof(dat, len))) LOG_VALUE_IGNORED("charger", "Vcell_high", len, dat);
            });

        topic = mqttConf.getString("ibat_topic", "");
        if (params.Ibat_pack_max > 0.f && topic.empty()) ESP_LOGW("charger", "ibat_pack_max is off without ibat_topic");
        if (!topic.empty())
            MQTT.subscribeTopic(topic, [&](const char *dat, int len) {
                if (!bmsIbat(strntof(dat, len))) LOG_VALUE_IGNORED("charger", "Ibat", len, dat);
            });

        // up to TEMP_SENSORS comma-separated topics (batmon-ha: <dev>/temperatures/1,<dev>/temperatures/2)
        topic = mqttConf.getString("bat_temp_topic", "");
        beginBms(cell, !topic.empty());
        for (uint8_t i = 0; i < BatteryState::TEMP_SENSORS && !topic.empty(); ++i) {
            auto comma = topic.find(',');
            std::string one = topic.substr(0, comma);
            topic = comma == std::string::npos ? "" : topic.substr(comma + 1);
            auto b = one.find_first_not_of(' '), e = one.find_last_not_of(' ');
            if (b == std::string::npos) continue;
            one = one.substr(b, e - b + 1);
            MQTT.subscribeTopic(one, [this, i](const char *dat, int len) {
                if (!bmsTemp(i, strntof(dat, len))) LOG_VALUE_IGNORED("charger", "bat_temp", len, dat);
            });
        }

        topic = mqttConf.getString("bat_charge_topic", "");
        if (!topic.empty())
            MQTT.subscribeTopic(topic, [&](const char *dat, int len) {
                if (!bmsCharge(strntof(dat, len))) LOG_VALUE_IGNORED("charger", "bat_charge", len, dat);
            });

        // batmon-ha: <dev>/cell_voltages/delta [V]
        topic = mqttConf.getString("cell_voltages_delta_topic", "");
        if (!topic.empty())
            MQTT.subscribeTopic(topic, [&](const char *dat, int len) {
                if (!bmsCellDelta(strntof(dat, len))) LOG_VALUE_IGNORED("charger", "cell_delta", len, dat);
            });

        topic = mqttConf.getString("bat_voltage_topic", "");
        if (!topic.empty())
            MQTT.subscribeTopic(topic, [&](const char *dat, int len) {
                if (!bmsVpack(strntof(dat, len))) LOG_VALUE_IGNORED("charger", "Vpack", len, dat);
            });

        // batmon-ha: <dev>/soc/aged_capacity [Ah]
        topic = mqttConf.getString("bat_capacity_topic", "");
        if (!params.cbatAuto()) {
            if (!topic.empty()) ESP_LOGI("charger", "bat_capacity_topic unused: bat_c is not auto");
        } else if (topic.empty()) {
            ESP_LOGW("charger", "bat_c=auto needs mqtt.conf bat_capacity_topic");
        } else {
            MQTT.subscribeTopic(topic, [&](const char *dat, int len) { bmsCapacity(strntof(dat, len)); });
        }
    }

    // bat_c=auto: a pack capacity [Ah] from the BMS (stored: its NVS copy at boot). Takes 1..10000 Ah; a value over
    // 50 % off the current one only once 3+ frames within 5 % of it span CBAT_CAND_S. False when not taken.
    bool setCapacity(float ah, bool stored = false) {
        if (!params.cbatAuto()) return false;
        if (!(ah >= CBAT_MIN && ah <= CBAT_MAX)) {
            if (!(ah == _cbatCand))
                ESP_LOGW("charger", "bat capacity %.1f Ah ignored: outside %.0f..%.0f Ah", ah, CBAT_MIN, CBAT_MAX);
            _cbatCand = ah, _cbatCandN = 0;
            return false;
        }
        const float c = params.Cbat;
        if (std::isfinite(c) && fabsf(ah - c) > CBAT_JUMP * c) {
            const uint32_t now = wallClockTicks();
            if (!(fabsf(ah - _cbatCand) <= 0.05f * ah)) {
                _cbatCand = ah, _cbatCandT = now, _cbatCandN = 0;
                ESP_LOGW("charger", "bat capacity %.1f Ah ignored: over 50%% off Cbat %.1f Ah", ah, c);
            }
            if (++_cbatCandN < 3 || now - _cbatCandT < secToCoarseTicks(CBAT_CAND_S)) return false;
            ESP_LOGW("charger", "bat capacity %.1f Ah held %u s, taken", ah, (unsigned) coarseTicksToSec(now - _cbatCandT));
        }
        if (!(fabsf(ah - c) <= 0.01f * c))
            ESP_LOGI("charger", "Cbat=%.1fAh from the %s (was %.1f)", ah, stored ? "stored BMS value" : "BMS", c);
        _cbatCand = NAN;
        params.Cbat = ah;
        params.cbatFrom = stored ? BatChargerParams::CbatStored : BatChargerParams::CbatBms;
        if (stored) _cbatSaved = ah;
        return true;
    }

    // bat_c=auto: the BMS capacity to store (moved over 1 % from the stored copy), else NAN
    [[nodiscard]] float capacityToSave() const {
        const float c = params.Cbat;
        return params.cbatFrom == BatChargerParams::CbatBms && !(fabsf(c - _cbatSaved) <= 0.01f * c) ? c : NAN;
    }

    void capacitySaved(float ah) { _cbatSaved = ah; }

    void update(float vout, float iout, bool voutAuthority = true, bool psu = false, bool sweep = false,
                float holdWakeV = NAN, bool probing = false) {
        if (params.cbatAuto())
            if (const float ah = _cbatIn.exchange(NAN); !std::isnan(ah)) setCapacity(ah);
        if (psu) batSt.vout_avg.y = NAN;
        else if (std::isfinite(vout) && vout > 0.f) batSt.update(vout, iout);
        const bool wasTerm = bool(termCond); // a restored latch released for stale data still holds off
        _updateTermination();
        _updateStaleFull(vout, iout, psu, wasTerm);
        _updateTempLimit();
        _updateHoliday();
        _updateBalance();
        _updatePartialHold();
        _packCapStep(iout, psu || sweep);
        _updatePackVoltagePinning(voutAuthority, INFINITY, vout, psu, iout, sweep, holdWakeV, probing);
        _saveRtc();
    }

    // One wire fit sample per pack-voltage frame, while switching at a current that held steady
    // since the previous frame (BMS and converter samples are seconds apart).
    void updateWire(float vout, float iout, bool switching) {
        const uint32_t t = batSt.vpack_t;
        if (t == _wireLastT) return;
        _wireLastT = t;
        const bool use = switching && iout > 0.3f && std::abs((int32_t) (t - batSt.ibat_t)) < 2000000;
        if (use && std::fabs(iout - _wirePrevI) < 0.5f) {
            wire.add(vout - batSt.vpack, iout, batSt.ibat_raw, (uint32_t) (wallClockUs() / 1000000));
#if CONFIG_FUGU_WITH_WIRE_GUARD
            wireGuard.frame(vout - batSt.vpack, iout, batSt.ibat_raw);
#endif
        }
        _wirePrevI = use ? iout : NAN;
    }

    [[nodiscard]] bool partialHold() const { return _partialHold; }
    [[nodiscard]] float packCapIlim() const { return _capIlim.load(RLX); } // NAN: ibat_pack_max not engaged
    [[nodiscard]] uint8_t holidayStreak() const { return _hStreak; }
    [[nodiscard]] uint8_t holidayGaps() const { return _hGaps; }
    [[nodiscard]] float holidayDischargeH() const { return _hDisS * (1.f / 3600.f); }
    [[nodiscard]] bool chargeBlocked() const { return _coldBlocked; }
    // 0 charging, 1 CV hold (or its stale pause), 2 balance hold, 3 partial hold, 4 blocked (cold), 5 terminated (float)
    [[nodiscard]] uint8_t state() const {
        return bool(termCond) ? 5 : _coldBlocked ? 4 : _partialHold ? 3
               : termCond.cvHold() || termCond.stalePaused() ? 1 + balanceRunning() : 0;
    }
    // bulk capped on a late BMS cell frame
    [[nodiscard]] bool cellLateCap() const { return _bmsCellSource && batSt.cellLate(); }

    // the pack wants no charge (terminated, too cold, stale near full) or is held at cv_eoc: no sweep into it
    [[nodiscard]] bool sweepHold() const {
        return bool(termCond) || staleFull() || _coldBlocked || termCond.cvHold() || termCond.stalePaused();
    }
    // sweepHold() or at the partial ceiling
    [[nodiscard]] bool chargeHold() const { return sweepHold() || _partialHold; }
    [[nodiscard]] time_us lastFullUs() const { return _lastFullUs; }

    // Release the EOC vpack_pin latch upward to Vbat_max and clear the filter/glide state. Used when
    // this converter has no authority over a (shared) bus so it stops targeting a ratcheted-down Vout
    // and can climb back to re-take the bus, and as the in-place recovery for a CV-floor lockup. Cells
    // are still monitored on these paths, so the EOC feedback / termination re-clamp once it climbs;
    // releasing to Vbat_fallback (≈ the resting pack voltage on a shared bus) would instead pin it at
    // the bus voltage and throttle a battery that isn't full. Returns true if moved.
    bool releaseVoutPinning(const char *why = nullptr) {
        float target = std::isfinite(params.Vbat_max) ? params.Vbat_max : params.Vbat_fallback;
        bool changed = !std::isfinite(vpack_pin) || fabsf(vpack_pin - target) > 0.01f
                       || _fallbackGlide.active() || _floatGlide.active();
        float prev = vpack_pin;
        vpack_pin = target;
        _vPinFilt.reset();
        _fallbackGlide.reset();
        _floatGlide.reset();
        _wasTerminated = false; // force a fresh float glide on re-entry instead of jumping to the stale target
        _wasHold = false;
        _wasCold = false;
        _holdSeeded = false;
        _wakeIlim.store(NAN, RLX);
        if (changed)
            ESP_LOGW("charger", "release Vout pinning%s%s%s: %.3f -> %.3f",
                     why ? " [" : "", why ? why : "", why ? "]" : "", prev, target);
        return changed;
    }

    [[nodiscard]] float Vout_max() const {
        float v_max = params.Vbat_max;
        if (vpack_pin > 0 and vpack_pin < v_max) v_max = vpack_pin;
        return v_max;
    }

    // A BMS cell-voltage topic is configured, so termCond reflects the real pack state once a frame
    // has arrived. Lets the sweep trigger defer a boot sweep until that first frame instead of pulsing
    // a possibly-full pack. False when no BMS is wired (then termination can't be known from cells).
    [[nodiscard]] bool hasBmsCellSource() const { return _bmsCellSource; }

    // termCond has run at least once, so it reflects the real pack state. Distinct from
    // hasBmsCellSource(): a BMS topic may be subscribed but its cell-voltage/ibat frames not yet in.
    [[nodiscard]] bool terminationDecided() const { return _termDecided; }

    [[nodiscard]] float Iout_max() const {
        // TODO this should take the acquired ibat - iout delta into account
        // TODO2: is this really necessary?
        // ibat != iout (generally)

        auto lim = params.Iout_lim;

        if (const float v = ioutLim.load(RLX); std::isfinite(v)) lim = min(lim, v);
        if (const float v = _cvIlim.load(RLX); std::isfinite(v)) lim = min(lim, v);
        if (const float v = _capIlim.load(RLX); std::isfinite(v)) lim = min(lim, v);
        if (const float v = _joinIlim.load(RLX); std::isfinite(v)) lim = min(lim, v);
        if (const float v = _wakeIlim.load(RLX); std::isfinite(v)) lim = min(lim, v);
        if (const float v = _lateIlim.load(RLX); std::isfinite(v)) lim = min(lim, v);
        lim = fminf(lim, _pLim.load(RLX));
#if CONFIG_FUGU_WITH_WIRE_GUARD
        const float wireCap = wireGuard.ioutCap();
        if (std::isfinite(wireCap)) lim = min(lim, wireCap);
#endif
        return fmaxf(lim, IOUT_LIM_FLOOR); // the CC limiter normalizes by its setpoint; 0 (e.g. iout_lim_topic) would divide by 0
    }
};
