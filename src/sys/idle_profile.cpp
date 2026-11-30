// Idle (night) power profile state machine, idle current re-zero
#include "sdkconfig.h"
#include "console/logging.h"

#include <Arduino.h>
#include <esp_pm.h>
#include <esp_timer.h>
#include <soc/rtc.h>
#include <fugu_flash_chip.h>

#include "sys/idle_profile.h"
#include "app_main.h"
#include "util.h"
#include "ble/console_ble.h"
#ifdef CONFIG_FUGU_WITH_USB_MSC
#include "usb/usb_dev.h"
#endif
#ifdef CONFIG_FUGU_WITH_MEASURE_COIL
#include "selftest/measure_coil.h"
#endif
#include "selftest/bflow_test.h"
#include <ota_ble.h>


// CPU part of the profile (core 0). InhibitIdle is set from before the clock drops until the RT loop
// has settled at the boot clock again, so the converter never starts at the idle clock.
enum : uint8_t { CpuBoot, CpuPre, CpuTest, CpuLow, CpuSettle };

static struct {
    uint16_t cpuMhz, advMs, bootMhz; // 0 = that part off
    uint32_t teleMs;
    bool on, suspended, hold;
    bool cpuOff;         // guard: the RT loop lost samples at cpuMhz, CPU part off until reboot (RAM only)
    uint8_t cpu, force;  // force: 0 auto, 1 off, 2 on (`pwr idle`)
    uint8_t tries;       // CpuPre: windows without a rate; CpuTest: disturbed windows
    bool stray;          // a stray InhibitIdle was cleared (logged once)
    float pre;           // samples/s before the switch
    int64_t swUs;        // CpuTest: clock switch time
    struct { int64_t t; uint32_t n, seq; time_us cal; } w; // rate window start
} s_idle{};

#if CONFIG_FUGU_WITH_PWR_KNOBS
static uint32_t s_idleAfterMs = 5u * 60 * 1000;
void idleProfileAfter(uint32_t s) { s_idleAfterMs = s * 1000; }
uint32_t idleProfileAfter() { return s_idleAfterMs / 1000; }
#else
static constexpr uint32_t s_idleAfterMs = 5u * 60 * 1000;
#endif

bool idleProfileOn() { return s_idle.on; }
bool idleProfileSuspended() { return s_idle.suspended; }

void idleProfileSetup(long mhz, long advMs, long teleMs) {
    if (mhz && mhz != 80 && mhz != 160 && mhz != 240) {
        ESP_LOGE("main", "board.conf idle_cpu_mhz=%ld: expected 0, 80, 160 or 240", mhz);
        g_app.setupFail("board.conf idle_cpu_mhz=%ld", mhz);
        return;
    }
    rtc_cpu_freq_config_t cur, idle;
    rtc_clk_cpu_freq_get_config(&cur);
    s_idle.bootMhz = cur.freq_mhz;
    s_idle.cpuMhz = mhz == cur.freq_mhz ? 0 : mhz;
    // a different PLL (classic ESP32: 240 MHz) is not a divider switch, it stops the PLL clocks
    if (s_idle.cpuMhz && (!rtc_clk_cpu_freq_mhz_to_config(mhz, &idle) || idle.source_freq_mhz != cur.source_freq_mhz)) {
        ESP_LOGW("main", "idle_cpu_mhz=%ld needs a PLL change from %lu MHz, CPU stays", mhz, (unsigned long) cur.freq_mhz);
        s_idle.cpuMhz = 0;
    }
    s_idle.advMs = std::clamp(advMs, 0L, 10240L);
    if (s_idle.advMs && s_idle.advMs < 20) s_idle.advMs = 20;
    s_idle.teleMs = std::clamp(teleMs, 0L, 3600000L);
}

static bool cpuSetMhz(uint32_t mhz) {
#ifdef CONFIG_PM_ENABLE
    esp_pm_config_t c = {};
    c.max_freq_mhz = mhz;
    c.min_freq_mhz = mhz;
    return esp_pm_configure(&c) == ESP_OK;
#else
    return setCpuFrequencyMhz(mhz);
#endif
}

static uint32_t voutSamples() { return sensors.Vout ? sensors.Vout->numSamples : 0; }

static void idleWinStart(int64_t t) {
    s_idle.w = {t, voutSamples(), fugu_flash_seq, adcSampler.getTimeLastCalibrationUs()};
}

// a flash write stalls both cores, a calibration resets the sample counter: no verdict from such a window
static float idleRateNow(int64_t t) {
    const auto &w = s_idle.w;
    const uint32_t sq = fugu_flash_seq;
    const bool dist = sq != w.seq || (sq & 1) || adcSampler.isCalibrating()
                      || adcSampler.getTimeLastCalibrationUs() != w.cal;
    return idleWinRate(w.n, voutSamples(), t - w.t, dist);
}

static void idleCpuRestore(int64_t now) {
    cpuSetMhz(s_idle.bootMhz);
    s_idle.cpu = CpuSettle;
    s_idle.w.t = now;
    s_idle.w.n = voutSamples();
}

// inhibit first, then make sure no start slipped through before the clock drops
static bool idleCpuLower() {
    const uint16_t en = converter.enableCount();
    converter.inhibitStart(true, SynchronousConverter::InhibitIdle);
    vTaskDelay(pdMS_TO_TICKS(10)); // a start that passed the inhibit check has finished
    if (!converter.disabled() || converter.enableCount() != en || converter.startWantedPending()) {
        converter.inhibitStart(false, SynchronousConverter::InhibitIdle);
        return false;
    }
    cpuSetMhz(s_idle.cpuMhz);
    return true;
}

// leaving the profile: back to the boot clock (settle) or drop a pending check
static void idleCpuLeave(int64_t now) {
    if (s_idle.cpu == CpuPre) s_idle.cpu = CpuBoot;
    else if (s_idle.cpu == CpuTest || s_idle.cpu == CpuLow) idleCpuRestore(now);
}

static void idleCpuTick() {
    auto &s = s_idle;
    const int64_t now = esp_timer_get_time();
    if (!s.on) idleCpuLeave(now); // also catches a leave from another task during idleCpuLower()
    // only CpuTest, CpuLow and CpuSettle own InhibitIdle
    if (s.cpu <= CpuPre && converter.startInhibited(SynchronousConverter::InhibitIdle)) {
        converter.inhibitStart(false, SynchronousConverter::InhibitIdle);
        if (!s.stray) UART_LOG("idle profile: stray start inhibit cleared");
        s.stray = true;
    }
    switch (s.cpu) {
        case CpuBoot:
            if (s.on && s.cpuMhz && !s.cpuOff) {
                s.cpu = CpuPre;
                s.tries = 0;
                idleWinStart(now);
            }
            break;
        case CpuPre: {
            if (now - s.w.t < kIdleRateWinUs) break;
            s.pre = idleRateNow(now);
            if (idleCpuVerdict(s.pre, s.pre) == IdleCpuVerdict::NoBase) {
                if (!s.tries++)
                    UART_LOG("idle profile: cpu stays %u MHz, no sample rate (%.0f/s), retrying", s.bootMhz, s.pre);
                idleWinStart(now);
                break;
            }
            if (!idleCpuLower()) {
                idleWinStart(now);
                break;
            }
            s.cpu = CpuTest;
            s.tries = 0;
            s.swUs = now;
            s.w.t = 0;
            break;
        }
        case CpuTest: {
            if (getCpuFrequencyMhz() != s.cpuMhz) {
                if (now - s.swUs < 2000000) break;
                s.cpuOff = true;
                UART_LOG("idle profile: cpu stays %u MHz, switch to %u MHz failed", s.bootMhz, s.cpuMhz);
                idleCpuRestore(now);
                break;
            }
            if (!s.w.t) {
                if (now - s.swUs >= kIdleSkipUs) idleWinStart(now);
                break;
            }
            if (now - s.w.t < kIdleRateWinUs) break;
            const float r = idleRateNow(now);
            if (std::isnan(r) && ++s.tries < 4) {
                idleWinStart(now);
                break;
            }
            if (idleCpuVerdict(s.pre, r) == IdleCpuVerdict::Keep) {
                s.cpu = CpuLow;
                UART_LOG("idle profile: cpu %u MHz, sample rate %.0f/%.0f", s.cpuMhz, r, s.pre);
                break;
            }
            s.cpuOff = true;
            UART_LOG("idle profile: cpu stays %u MHz, sample rate %.0f/%.0f at %u MHz", s.bootMhz, r, s.pre, s.cpuMhz);
            idleCpuRestore(now);
            break;
        }
        case CpuSettle: {
            // a `pwr cpu|pm` knob owns the clock now
            if (!s.suspended && getCpuFrequencyMhz() != s.bootMhz) {
                idleCpuRestore(now);
                break;
            }
            const auto n = (int32_t) (voutSamples() - s.w.n);
            if (n < 0) s.w.n = voutSamples();
            if (!s.suspended && (n < (int32_t) kIdleSettleN || now - s.w.t < kIdleSettleUs)) break;
            converter.inhibitStart(false, SynchronousConverter::InhibitIdle);
            s.cpu = CpuBoot;
            UART_LOG("idle profile: start released, %ld samples in %lu ms at %lu MHz", (long) n,
                     (unsigned long) ((now - s.w.t) / 1000), (unsigned long) getCpuFrequencyMhz());
            break;
        }
        default:
            break;
    }
}

// CPU first: a refused start waits for it, telemetry and advertising do not matter for it
static void idleProfileSet(bool on, const char *why) {
    s_idle.on = on;
    if (!on) idleCpuLeave(esp_timer_get_time());
    if (s_idle.teleMs) g_teleMinPointUs = on ? s_idle.teleMs * 1000u : kTeleMinPointUs;
#ifdef CONFIG_FUGU_WITH_BLE
    if (s_idle.advMs) bleConsoleSetAdvMs(on ? s_idle.advMs : 0); // with a client: retried by the tick
#endif
    const char *wifi = wifiPsName();
    char adv[24] = "-";
#ifdef CONFIG_FUGU_WITH_BLE
    if (*bleConsoleName()) {
        const uint16_t a = on ? s_idle.advMs : 0;
        snprintf(adv, sizeof adv, "%u ms%s", (unsigned) bleConsoleAdvMs(), bleConsoleAdvMs() == a ? "" : " (pending)");
    }
#endif
    UART_LOG("idle profile %s%s%s: cpu %lu MHz, adv %s, tele %lu ms, WiFi %s", on ? "on" : "off", why ? " " : "",
             why ? why : "", (unsigned long) getCpuFrequencyMhz(), adv, (unsigned long) (g_teleMinPointUs / 1000), wifi);
}

void idleProfileSuspend() {
    if (s_idle.on) idleProfileSet(false, "(pwr knob)");
    s_idle.suspended = true;
}

void idleProfileHold(bool hold) {
    s_idle.hold = hold;
    if (hold && s_idle.on) idleProfileSet(false, "(ota)");
}

#if CONFIG_FUGU_WITH_PWR_KNOBS
const char *idleProfileForce(const char *arg) {
    if (s_idle.suspended) return "suspended by a pwr knob until reboot";
    if (!strcmp(arg, "auto")) s_idle.force = 0;
    else if (!strcmp(arg, "0")) s_idle.force = 1;
    else if (!strcmp(arg, "1")) s_idle.force = 2;
    else return "expected 0, 1 or auto";
    return nullptr;
}

const char *idleProfileMode() {
    static const char *const m[] = {"auto", "off", "on"};
    return s_idle.suspended ? "susp" : m[s_idle.force];
}

const char *idleCpuState() {
    static const char *const st[] = {"boot", "pre", "test", "low", "settle"};
    if (!s_idle.cpuMhz) return "-";
    return s_idle.cpuOff && s_idle.cpu == CpuBoot ? "latched" : st[s_idle.cpu];
}
#endif

// what keeps the profile off; nullptr = idle
static const char *idleBlocker() {
    // a sweep armed for the next start keeps mppt.active() true all night
    if (!converter.disabled() || (adcSampler.isCalibrating() && !g_idleZero.load())) return "(converter)";
    if (g_app.psuMode()) return "(psu)";
    if (g_app.manualPwm() && mppt.getManualTarget()) return "(manual duty)";
    if (mppt.rectCal.cal.running()) return "(rect-cal)";
    if (bfTestBusy()) return "(selftest)";
    if (const uint8_t hs = mppt.hsFaultState(); hs && hs != MpptController::HsOff) return "(hs clamp)"; // monitored each sample
    if (converter.bsyncOwnsPeriod) return "(bsync)";
    if (s_idle.hold) return "(ota)";
#ifdef CONFIG_FUGU_WITH_BLE
    if (otaBleActive()) return "(ota)";
#endif
#ifdef CONFIG_FUGU_WITH_MEASURE_COIL
    if (isMeasuring()) return "(measure-coil)";
#endif
#ifdef CONFIG_FUGU_WITH_USB_MSC
    if (usbDriveMounted()) return "(usb drive)";
#endif
    return nullptr;
}

bool selftestMaintenance() {
    if (mppt.rectCal.cal.running() || converter.bsyncOwnsPeriod || s_idle.hold) return true;
#ifdef CONFIG_FUGU_WITH_BLE
    if (otaBleActive()) return true;
#endif
#ifdef CONFIG_FUGU_WITH_MEASURE_COIL
    if (isMeasuring()) return true;
#endif
#ifdef CONFIG_FUGU_WITH_USB_MSC
    if (usbDriveMounted()) return true;
#endif
    return false;
}

// The current zeros come from the last sweep start, taken in daylight. Re-take them once the converter has sat
// at Vin < Vout for 10 min with the backflow switch open, then every 3 h while that holds.
void idleZeroTick(time_ms nowMs) {
    static time_ms since = 0;
    const char *r = g_app.manualPwm() || idleBlocker() || mppt.bflow.state() ? nullptr : mppt.startBlockReason();
    if (!r || strcmp(r, "Vin-Vout") != 0) {
        since = 0;
        return;
    }
    if (!since) since = nowMs;
    const time_us calUs = adcSampler.getCalibrationStartUs();
    if (nowMs - since < 10 * 60000 || (calUs > since * 1000 && wallClockUs() - calUs < 3 * 3600 * 1000000ULL))
        return;
    ESP_LOGI("main", "idle re-zero (Vin=%.1f Vout=%.1f)", sensors.Vin->ewm.avg.get(), sensors.Vout->ewm.avg.get());
    adcSampler.startCalibration();
    g_idleZero.store(true);
}

void idleProfileTick(time_ms nowMs) {
    static time_ms busyMs = 0;
    static uint32_t idleOnlyMs = 0;
    const bool rtWake = converter.takeStartWanted(); // the RT loop refused a start (InhibitIdle)
    const bool bsWake = idleBackstopWake(converter.startInhibited(SynchronousConverter::InhibitIdle) &&
                                         !g_app.manualPwm() && mppt.startBlockReason() == MpptController::kIdleBlock,
                                         (uint32_t) nowMs, idleOnlyMs);
    const bool wake = rtWake || bsWake;
    if (!s_idle.suspended) {
        const char *why = rtWake ? "(start)" : bsWake ? "(start, backstop)" : idleBlocker();
        if (why) busyMs = nowMs;
        if (wake && s_idle.force == 2) s_idle.force = 0; // a start ends a forced profile
        const bool want = s_idle.force ? s_idle.force == 2 && !why : nowMs - busyMs > s_idleAfterMs;
        if (want != s_idle.on) idleProfileSet(want, why ? why : s_idle.force ? "(pwr idle)" : nullptr);
#ifdef CONFIG_FUGU_WITH_BLE
        else if (s_idle.advMs && bleConsoleAdvMs() != (want ? s_idle.advMs : 0))
            bleConsoleSetAdvMs(want ? s_idle.advMs : 0);
#endif
    }
    idleCpuTick();
}
