// Low-frequency work on core 0 (loopLF, every lfPeriod): watchdogs, charger and wire guard, status line, LED
#include "sdkconfig.h"
#include "console/logging.h"

#include <Arduino.h>
#include "esp_system.h"

#include "app_main.h"
#include <sys/time.h>
#include "console/cli.h"
#include "service.h"
#include "util.h"
#include "sys/network_shim.h"
#include "sys/heap_diag.h"
#include "mqtt/alert.h"
#include "tele/scope.h"
#include "adc/noise_fp.h"
#ifdef CONFIG_FUGU_WITH_USB_MSC
#include "usb/usb_dev.h"
#endif
#ifdef CONFIG_FUGU_WITH_MEASURE_COIL
#include "selftest/measure_coil.h"
#endif
#include "selftest/bflow_test.h"
#if CONFIG_SOC_USB_SERIAL_JTAG_SUPPORTED
#include <hal/usb_serial_jtag_ll.h>
#endif


#if CONFIG_FUGU_WITH_WIRE_GUARD
// fixed address at the top of RTC slow memory (main/rtc_pin.ld)
static WireGuard::Rtc s_wireRtc __attribute__((section(".rtc_wire")));

__attribute__((cold)) void wireGuardLoad() {
    auto &g = mppt.charger.wireGuard;
    if (!g.conf.mode) return;
    if (s_wireRtc.magic == WireGuard::RTC_MAGIC) {
        if (g.restoreDay(s_wireRtc.day))
            ESP_LOGI("wire", "open day retained: %u Rc samples, %u sweeps", g.daySamples(), g.daySweeps());
        if (g.restoreFit(s_wireRtc.fit)) ESP_LOGI("wire", "offset regression retained");
    }
    WireGuard::Blob b;
    nvs.open();
    const bool have = nvs.readBlob("wire", &b, sizeof b);
    nvs.close();
    if (have && !g.load(&b, sizeof b)) ESP_LOGW("wire", "stored baseline rejected, learning again");
    else if (have) ESP_LOGI("wire", "baseline: %u days, Rc %.2f mOhm, Ro %.2f mOhm", g.dayCount(),
                            g.baseRc() * 1e3f, g.baseRo() * 1e3f);
}
#endif

static std::string mpptStateStr() {
    auto st = mppt.getState();
    std::string arrow;
    if (st == MpptControlMode::MPPT) {
        if (mppt.tracker.slowMode) {
            arrow = mppt.tracker._direction ? "⇡" : "⇣";
        } else {
            arrow = mppt.tracker._direction ? "↑" : "↓";
        }
    }

    mppt.limIdxSampled.reset();

    return arrow + MpptState2String[(uint8_t) st];
}

// Shut down WiFi when chip temperature gets dangerous. BLE on ESP32-S3 ran the chip hot enough
// to need this even before the modem-sleep fix; the temperature ceiling here is a last resort.
static void wifiShutdownIfHot(float chipTempC) {
#ifdef CONFIG_FUGU_WITH_NETW
    if (chipTempC > 95 && wifiIsConnected()) {
        ESP_LOGW("main", "High chip temperature, shut-down WiFi");
        flush_async_uart_log();
        vTaskDelay(pdMS_TO_TICKS(200));
        wifiHardOff();
    }
#endif
}

// Latency watchdog. Fires when the RT loop is producing fewer samples per second than required
// (slow ADC, blocked path, etc.). Requires the starvation to persist across TRIP_WINDOWS consecutive
// lfPeriod (~3s) windows before backing off, so a one-off core-0 stall — e.g. console-command
// log-alloc contention (a discovery/health poller sending ip/uptime tripped this on every poll, see
// website/docs/development/debugging/real-time-latency.md) — can't trigger stopAndBackoff; only sustained starvation does.
// Per-sample OV/OC cutouts (mppt.protect) are independent and still fire every arriving sample.
static void lfWatchdog(time_us nowUs, uint32_t dt, uint32_t sps, uint32_t nSamples) {
    static uint8_t starvedWindows = 0;
    constexpr uint8_t TRIP_WINDOWS = 3;

    bool starved = (dt > (lfPeriod * 0.9f)) && sps < g_app.loopRateMin && !converter.disabled() &&
                   nSamples > max(g_app.loopRateMin * 5, 200) &&
                   !g_app.manualPwm() && lastTimeOutUs && (nowUs - adcSampler.getTimeLastCalibrationUs()) > 2000000;
    if (!starved) {
        starvedWindows = 0;
        return;
    }
    if (++starvedWindows < TRIP_WINDOWS) {
        ESP_LOGW("main", "Loop latency high (%lu<%hu Hz), window %d/%d", sps, g_app.loopRateMin,
                 (int) starvedWindows, (int) TRIP_WINDOWS);
        return;
    }
    starvedWindows = 0;
    auto loopRunTime = (nowUs - adcSampler.getTimeLastCalibrationUs());
    ESP_LOGE("main", "Loop latency high (%lu<%hu Hz), shutdown! (nSamples=%lu D=%u rt=%.1fs)",
             sps, g_app.loopRateMin, nSamples, converter.getCtrlOnPwmCnt(), loopRunTime * 1e-6f);
    stopAndBackoff(4);
}

// Stuck-at-floor watchdog. flat intermittently backs off to the PWM floor in CV and never climbs
// out despite full input headroom (Vin>>Vout) and ~0 output power — a pre-existing fault (seen on
// the known-good image; fry on the same pack never hits it; root cause still open). A clean reboot
// reliably recovers it (a re-sweep does not — the limiting controller re-pins the floor). So reboot
// if the floor+headroom+no-power condition persists. Gated against night/sweep/calibration/manual
// and brief start transients via the sustained timeout.
// TODO(remove): this whole watchdog is a stopgap for an unresolved CV-floor/limit lockup. Once the
// root cause is fixed it should go — it has no place rebooting a healthy converter. The 2h timeout
// keeps it from firing on the normal low-power dawn ramp (Vin>>Vout, Iout<0.3A is legit then).
// Uses esp_timer_get_time() (monotonic 64-bit µs) directly — avoids the instrumented
// wallClockUs() overhead and keeps the watchdog independent of the RT loop.
static void lfStuckWatchdog() {
    static int64_t stuckSinceUs = 0;
    static bool triedRelease = false;
    constexpr int64_t RELEASE_US = 30ll * 1000000ll;          // try in-place latch release first
    constexpr int64_t TIMEOUT_US = 2ll * 3600ll * 1000000ll;  // then reboot (e.g. limit corruption)
    const int64_t nowUs = esp_timer_get_time();

    // "Dead in clear sun": near-zero output despite ample input headroom. Covers all observed
    // lockups — the CV-floor latch (shared-pack EOC feedback), the Vin-OV/limit-corruption backoff
    // loop (converter cycling, not steadily at the floor), and stalled sweeps. The authority gate
    // should now prevent the CV-floor latch; this stays a backstop. Gated against night (no
    // headroom), calibration, manual PWM, a no-MPP sweep backoff (dim light) and brief transients.
    bool headroom = sensors.Vin && sensors.Vout
                    && (converter.boost()
                            ? sensors.Vin->ewm.avg.get() > mppt.limits.Vin_min + 2.0f
                            : sensors.Vin->ewm.avg.get() > sensors.Vout->ewm.avg.get() + 8.0f);
    bool noPower = sensors.Iout && fabsf(sensors.Iout->ewm.avg.get()) < 0.3f;
    // NOTE: do not gate on !adcSampler.isCalibrating() — a corruption/Vin-OV loop repeatedly
    // re-runs ADC calibration (resetPeripherals), which would keep resetting the stuck-timer and
    // defeat this watchdog. A legitimate calibration is far shorter than TIMEOUT_US, so the
    // sustained timer already excludes it.
    const float psuSetpoint = mppt.getPsuSetpoint();
    bool stuck = headroom && noPower && !g_app.manualPwm() && !mppt.noMppBackoff()
                 && !mppt.charger.params.awaitingDetect()
                 && (g_app.psuMode()
                         ? (std::isfinite(psuSetpoint) && !mppt.isPsuLatched()
                            && sensors.Vout->ewm.avg.get() < psuSetpoint - 2.0f)
                         : !mppt.charger.chargeHold() && !mppt.charger.cellLateCap());

    if (!stuck) { stuckSinceUs = 0; triedRelease = false; return; }
    if (!stuckSinceUs) { stuckSinceUs = nowUs; return; }

    // Stage 1: in-place CV-floor latch release (no reboot). If it cleared a latch, let MPPT climb.
    if (!triedRelease && (nowUs - stuckSinceUs) >= RELEASE_US) {
        triedRelease = true;
        if (!g_app.psuMode() && mppt.releaseCvFloorLatch("stuck watchdog")) {
            ESP_LOGW("main", "stuck watchdog: released CV-floor latch in place, retrying");
            return;
        }
    }

    // Stage 2: release didn't help (or nothing to release) → reboot (clears limit corruption etc).
    if ((nowUs - stuckSinceUs) < TIMEOUT_US) return;

    ESP_LOGE("main", "No output %us despite headroom (D=%u Vin=%.1f Vout=%.1f Iout=%.2f), restarting",
             (unsigned) ((nowUs - stuckSinceUs) / 1000000ul), converter.getCtrlOnPwmCnt(),
             sensors.Vin->ewm.avg.get(), sensors.Vout->ewm.avg.get(), sensors.Iout->ewm.avg.get());
    vTaskDelay(pdMS_TO_TICKS(200)); // let the log reach MQTT/telnet before the reboot
    esp_restart();
}

#if CONFIG_FUGU_WITH_WIRE_GUARD
static void wireAlert(const WireGuard &g) {
    const int8_t a = g.wf();
    if (a == WireGuard::WF_UNVERIFIED) {
        if (g.unverifiedLong())
            alert("wire", AlertLevel::Unverified, "no wire data on the last %u charging days", WireGuard::UNV_DAYS + 1);
        else alert("wire", AlertLevel::Unverified, "no fresh wire data");
        return;
    }
    const auto f = g.fastPath();
    alert("wire", (AlertLevel) a, "Pw %.1fW dR %.1fmOhm (%s)%s%s%s", g.pw(), (f.fresh ? f.dr : g.rcPath().dr) * 1e3f,
          f.fresh ? "fast" : "slow", g.armed() ? "" : " warn-only", g.rbWarn() ? ", shared path up" : "",
          g.dayWarn() ? ", day dR up" : "");
}

std::atomic<bool> g_wireResetReq{false};

// Baseline save: only with the converter off, a flash write stalls the RT loop for tens of ms.
static void lfWireGuard(float iout) {
    auto &g = mppt.charger.wireGuard;
    if (!g.conf.mode) return;
    if (g_wireResetReq.exchange(false)) g.reset();
    const uint32_t nowS = (uint32_t) (wallClockUs() / 1000000);
    const auto &w = mppt.charger.wire;
    const bool running = !mppt.converter.disabled();
    static bool first = true;
    static uint8_t lastLvl = 0;
    static bool lastRb = false;
    if (g.tick(nowS, iout, running, w.own(nowS), w.offset(nowS), w.shared(nowS), mppt.outZ.get(nowS),
               mppt.outZ.stamp()) || first) {
        first = false;
        wireAlert(g);
    }
    if (g.level() != lastLvl || g.rbWarn() != lastRb) {
        ESP_LOGW("wire", "level %u -> %u%s, shared %d, Pw %.1f W, cap %.1f A", lastLvl, g.level(),
                 g.armed() ? "" : " (warn only)", (int) g.rbWarn(), g.pw(), g.ioutCap());
        lastLvl = g.level();
        lastRb = g.rbWarn();
    }
    static uint32_t rtcS = 0;
    if (nowS - rtcS >= 10) {
        rtcS = nowS;
        s_wireRtc.magic = WireGuard::RTC_MAGIC;
        g.saveDay(s_wireRtc.day);
        g.saveFit(s_wireRtc.fit);
    }
    static uint32_t lastTryS = 0;
    if (g.saveDue(running) && (!lastTryS || nowS - lastTryS >= 600)) {
        lastTryS = nowS;
        nvs.open();
        const bool ok = nvs.writeBlob("wire", &g.blob(), sizeof(WireGuard::Blob)) && nvs.tryCommit();
        nvs.close();
        if (ok) g.saved();
        else ESP_LOGE("wire", "baseline save failed");
    }
}
#endif

// Low-frequency control reads (RT-adjacent, not in the ADC fast path): NTC + chip temp,
// charger termination state, and the thermal-cap WiFi cutoff.
static void lfControl() {
#ifdef CONFIG_FUGU_WITH_USB_MSC
    g_app.usbConnected = usbCdcConnected();
#elif CONFIG_SOC_USB_SERIAL_JTAG_SUPPORTED
    g_app.usbConnected = usb_serial_jtag_is_connected();
#endif
    mppt.ntc.read();
    mppt.ucTemp.read();
    mppt.updateFan();
    if (sensors.Vout && sensors.Iout) {
        const float vout = sensors.Vout->ewm.avg.get();
        const float iout = sensors.Iout->ewm.avg.get();
        // EOC vpack_pin feedback must only run when this converter actually drives Vout. On a shared
        // bus held up by another charger, a floored converter has no authority and would otherwise
        // latch vpack_pin down (the stuck-at-floor lockup). Require real duty + output current.
        uint16_t pwmMargin = mppt.converter.pwmCtrlMax / 256;
        if (pwmMargin < 8) pwmMargin = 8;
        const uint16_t minAuthorityPwm = mppt.converter.getCtrlOnPwmMin() + pwmMargin;
        const bool currentShowsAuthority = std::isfinite(iout) && (iout > 0.5f || mppt.charger.chargeHold());
        const bool voutAuthority = !mppt.converter.disabled()
                                   && !g_app.manualPwm()
                                   && mppt.converter.getCtrlOnPwmCnt() > minAuthorityPwm
                                   && currentShowsAuthority;
        const bool holdCanWake = !g_app.manualPwm() && !g_app.psuMode()
                                 && (!mppt.converter.disabled() || mppt.noMppVoutCap() > 0.f);
        const float holdWakeV = holdCanWake && std::isfinite(vout) && vout > 0.f ? vout : NAN;
        mppt.batDetectLf();
        if (!mppt.charger.params.awaitingDetect())
            mppt.charger.update(vout, iout, voutAuthority, g_app.psuMode(), mppt.isSweeping(), holdWakeV,
                                mppt.isProbing());
        static time_ms cbatTryMs = 0;
        if (const float c = mppt.charger.capacityToSave();
            !std::isnan(c) && flashWriteSafe() && (!cbatTryMs || wallClockMs() - cbatTryMs >= 600000)) {
            cbatTryMs = wallClockMs() | 1;
            nvs.open();
            const bool ok = nvs.writeBlob("bat_c", &c, sizeof c) && nvs.tryCommit();
            nvs.close();
            if (ok) mppt.charger.capacitySaved(c);
            else ESP_LOGE("charger", "bat_c save failed");
        }
        mppt.charger.updateWire(vout, iout, !mppt.converter.disabled() && !g_app.psuMode()); // PSU: Vout is no pack
#if CONFIG_FUGU_WITH_WIRE_GUARD
        lfWireGuard(iout);
#endif
    }
    alertTick();
    wifiShutdownIfHot(mppt.ucTemp.lastFresh());

    // A stale fitted sensor trips protectLf (`temp-stale`) and blocks starts, also in manual PWM. The
    // NaN fallbacks downstream (25 % P_max derate; the fan holds only when both sensors are invalid)
    // are only defence in depth.
    static bool warnedStale = false;
    bool stale = mppt.tempStale();
    if (stale != warnedStale) {
        warnedStale = stale;
        if (stale) ESP_LOGW("main", "temperature stale (ntc=%d mcu=%d), converter held off",
                            (int) mppt.ntc.fresh(), (int) mppt.ucTemp.fresh());
        else ESP_LOGI("main", "temperature refresh recovered");
    }
}

// One-line UART/MQTT/telnet status line. CONFIG_FUGU_WITH_MEASURE_COIL skips it during the coil sweep so the
// measurement output isn't intermixed with the status print.
__attribute__((cold)) static void lfStatusLine(uint32_t nSamples, uint32_t sps, uint32_t dt, uint32_t windowBytes) {
    // a sensor setup that failed part way leaves the later sensors null
    if (!sensors.Vin || !sensors.Vout || !sensors.Iin || !sensors.Iout) return;
#ifdef CONFIG_FUGU_WITH_MEASURE_COIL
    if (isMeasuring()) return;
#endif
    // A frozen temperature must not read like a measured one: print "--" once the refresh path has
    // stopped stepping the filter (issue #65).
    char ntcStr[8], ucStr[8];
    auto tempStr = [](char *buf, const SingleValueSensor &s) -> const char * {
        if (!s.fresh()) snprintf(buf, 8, "--");
        else snprintf(buf, 8, "%.0f", s.last());
        return buf;
    };
    UART_LOG(
        "V=%4.*f/%5.*f I=%4.*f/%5.*fA %5.1fW %s℃%s℃ %2lusps %2lu㎅/s %s(H|L|Lm)=%4hu|%4hu|%4hu"
        " st=%5s,%i lag=%lu㎲ N=%lu rssi=%hi%s",
        sensors.Vin->last >= 9.55f ? 1 : 2, sensors.Vin->last,
        sensors.Vout->last >= 9.55f ? 2 : 2, sensors.Vout->last,
        sensors.Iin->ewm.avg.get() >= 9.55f ? 1 : 2, sensors.Iin->ewm.avg.get(),
        sensors.Iout->ewm.avg.get() >= 9.55f ? 2 : 2, sensors.Iout->ewm.avg.get(),
        sensors.Vin->ewm.avg.get() * sensors.Iin->ewm.avg.get(),
        tempStr(ntcStr, mppt.ntc), tempStr(ucStr, mppt.ucTemp),
        sps,
        dt ? (uint32_t) (windowBytes * 1000llu / dt) : 0,
        converter.inDCM() ? "DCM" : "CCM",
        converter.getCtrlOnPwmCnt(), converter.getRectOnPwmCnt(), converter.getRectOnPwmMax(),
        g_app.manualPwm()
            ? "MANU"
            : (g_app.psuMode()
                   ? (mppt.isPvActive() ? "PVS" : "PSU")
                   : (mppt.converter.disabled() && !mppt.startCondition()
                          ? (mppt.boardPowerSupplyUnderVoltage() ? "UV" : "START")
                          : mpptStateStr().c_str())),
        (int) mppt.active(),
        g_app.maxLoopLag,
        nSamples,
        (int16_t) wifiRssi(),
        g_app.setupErr ? " SETUP-ERR" : ""
    );

    // While idle in START, name the startCondition() clause that's blocking the start
    // (throttled: on-change, else every 30s). Diagnoses stuck pre-dawn starts from the log.
    if (mppt.converter.disabled() && !g_app.manualPwm() && !g_app.psuMode()) {
        const char *reason = mppt.startBlockReason();
        static const char *lastReason = nullptr;
        static time_us lastLogUs = 0;
        auto nowUs = wallClockUs();
        // before the first sample every sensor is stale; not worth a line
        if (reason && !(!strcmp(reason, "temp-stale") && std::isnan(sensors.Vin->ewm.avg.get())) &&
            (reason != lastReason || nowUs - lastLogUs > 30000000)) {
            ESP_LOGI("mppt", "START blocked: %s (Vin=%.1f Vout=%.1f ntc=%.0f mcu=%.0f)", reason,
                     sensors.Vin->ewm.avg.get(), sensors.Vout->ewm.avg.get(),
                     mppt.ntc.lastFresh(), mppt.ucTemp.lastFresh());
            lastReason = reason;
            lastLogUs = nowUs;
        }
    }
}

// Wired-sync follower: is the leader's pulse still arriving on the sync pin? Edge rate between
// loopLF calls, sampled without clearing the counter (the `wsync` command clears it, which shows
// up as a negative delta and is skipped instead of read as a loss). Returns a warning color, or
// 0 while the rate matches pwm_freq — a locked wire adds no color of its own.
static uint16_t lfWsyncWarnColor(time_us nowUs) {
    if (!converter.wsyncFollower || !converter.wsyncHasCounter()) return 0;
    static int lastCount = 0;
    static time_us lastUs = 0;
    static uint16_t warn = 0;
    int c = converter.wsyncCount();
    int dc = c - lastCount;
    time_us dt = nowUs - lastUs;
    bool first = !lastUs;
    lastCount = c;
    lastUs = nowUs;
    if (first || dc < 0 || dt < 100000) return warn;
    float expect = (float) converter.getPwmFrequency() * (float) dt * 1e-6f;
    warn = ((float) dc < expect * 0.1f) ? 0x300                                   // no pulses at all
         : ((float) dc < expect * 0.8f || (float) dc > expect * 1.25f) ? 0x330    // wrong rate / noise
         : 0;
    return warn;
}

// RGB LED color from current converter state (manual / idle / sweep / MPPT / CV / topping).
static void lfUpdateLed(time_us nowUs) {
    // A follower whose wire is dead free-runs against the leader, so flag it above everything
    // else — but only every other update, so the state color below stays readable. Suppressed
    // once the idle branch turns the LED off for the night.
    uint16_t wsyncWarn = lfWsyncWarnColor(nowUs);
    static bool warnPhase = false;
    warnPhase = !warnPhase;
    if (wsyncWarn && warnPhase && (!mppt.converter.disabled() || nowUs <= 60000000ULL * 15)) {
        led.setHexShort(wsyncWarn);
        return;
    }
    if (g_app.manualPwm()) {
        uint8_t i = constrain((sensors.Vout->last * sensors.Iout->last) / mppt.limits.P_max * 255, 1, 255);
        led.setRGB(0, i, i);
        return;
    }
    if (mppt.converter.disabled()) {
        if (g_app.setupErr) { led.setHexShort(0x600); return; }
        if (!sensors.Vin) return;
        if (mppt.boardPowerSupplyUnderVoltage(true)) { led.setHexShort(0x100); return; }
        if (nowUs > 60000000ULL * 15) led.setHexShort(0x000); // turn off light at night (protect insects)
        else led.setHexShort(sensors.Vout->last > sensors.Vin->last ? 0x100 : 0x300);
        return;
    }
    switch (mppt.getState()) {
        case MpptControlMode::Sweep: led.setHexShort(0x303); break; // purple
        case MpptControlMode::MPPT:
            led.setHexShort(sensors.Iout->ewm.avg.get() > 0.2f ? 0x230 : 0x111);
            break;
        case MpptControlMode::CV: led.setHexShort(0x033); break;
        default: led.setHexShort(0x310); break; // CC/CP/topping
    }
}

// A power-on or brownout cannot prove the RTC clock ran continuously.
static bool solarWarmBoot() {
    const auto reason = esp_reset_reason();
    return reason == ESP_RST_SW || reason == ESP_RST_PANIC || reason == ESP_RST_INT_WDT ||
           reason == ESP_RST_TASK_WDT || reason == ESP_RST_WDT;
}

static RTC_NOINIT_ATTR SolarNightRtc s_energyNight, s_modeNight;

__attribute__((cold)) void loopLF(const time_us &nowUs, bool interim) {
    auto &nSamples(sensors.Vout ? sensors.Vout->numSamples : lastNSamples);
    // The sps/throughput window keeps its OWN baseline: lastTimeOutUs is shared cadence state
    // that other code legitimately stomps (console.cpp pushes it per input byte to pause logs,
    // telnet onConnect zeroes it to force output) — deriving the rate from it produced the
    // notorious bogus "0sps" (and fed lfWatchdog a corrupted rate).
    static time_us lastWindowUs = 0;
    static uint32_t lastSps = 0;
    auto dt = nowUs - lastWindowUs;

    // Console commands print an immediate status line (cli.cpp): a read-only snapshot with the
    // last full-window rate — it must not consume the window.
    if (interim) {
        lfStatusLine(nSamples, lastSps, dt, bytesSent.load(std::memory_order_relaxed));
        return;
    }

    // Snapshot and clear the completed window once, before the pacing gate below can skip the
    // status line — a skipped window must still be cleared, not left to accumulate.
    uint32_t windowBytes = bytesSent.exchange(0, std::memory_order_relaxed);

    // a sensor reset (calibration) zeroes the counter: count the samples since then
    uint32_t n = nSamples >= lastNSamples ? nSamples - lastNSamples : nSamples;
    uint32_t sps = (dt > 20000) ? (uint64_t) n * 1000000llu / dt : lastSps;
    lastSps = sps;

    lfWatchdog(nowUs, dt, sps, nSamples);
    lfStuckWatchdog();
    lfControl();
    lfMarkOtaValid();
    static bool lagReported = false;
    if (!lagReported && esp_timer_get_time() > 7200ll * 1000000) {
        lagReported = true;
        handleCommand("reset-lag");
    }
    mppt.rectCalLf();
    noiseFp.tick(adcSampler, mppt.decNoise, (uint32_t) wallClockMs());
    if (mppt.sensorPhysicalI) selftestLf(wallClockMs(), selftestMaintenance());
    mppt.scanLf(flashWriteSafe());
    heapDiagLf((uint32_t) wallClockMs());
#if CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH
    coredumpStampIfNew();
#endif

    // converter.init() logs L0/rect_offset_ns during setup(), before the MQTT/telnet log sinks exist,
    // so it only reaches the boot serial console. Re-emit it once the MQTT sink is up so the config
    // (e.g. rect_offset_ns) is visible in the remote log after a boot.
    static bool loggedConvCfg = false;
    if (!loggedConvCfg) {
        auto *mq = g_services.findByName("mqtt");
        if (mq && mq->state() == ServiceState::Running) {
            loggedConvCfg = true;
            converter.logConfig();
            if (g_app.setupErr) ESP_LOGE("main", "setup: FAILED: %s", g_app.setupErrMsg);
        }
    }

    // Print pacing stays coupled to console activity (don't scribble over what the user is typing,
    // and stay quiet while idle) — but it no longer gates any of the work above.
    if (!lastTimeOutUs
        or (nowUs - lastTimeOutUs) >= (mppt.converter.disabled() ? (lfPeriod * 8) : lfPeriod)) {
        lfStatusLine(nSamples, sps, dt, windowBytes);
        // Unconditional: lfStatusLine also returns without printing (no sensors / coil sweep), and
        // leaving lastTimeOutUs at 0 there would make the outer !lastTimeOutUs gate spin loopLF —
        // and with it the die-sensor read — every millisecond.
        lastTimeOutUs = wallClockUs();
    }

    lastNSamples = nSamples;
    lastWindowUs = nowUs;

    timeval wall{};
    gettimeofday(&wall, nullptr);
    const auto now = wall.tv_sec;
    const auto uptimeMs = static_cast<uint32_t>(millis());
    const auto pv = n ? mppt.solarInput() : std::nullopt;
    static const bool warmBoot = solarWarmBoot();
    float tickUs;
    const auto ticks = rtcSlowTicks(tickUs);
    const SolarNightSample rtc{ticks, tickUs, warmBoot};
    static bool firstSolarSample = true;
    if (firstSolarSample) {
        mppt.meter.dailyEnergyMeter.restoreNight(s_energyNight, rtc, uptimeMs);
        firstSolarSample = false;
    }
    mppt.meter.update(now, uptimeMs, pv, flashWriteSafe(), static_cast<uint32_t>(wall.tv_usec / 1000));
    if (!mppt.meter.checkpointDue) mppt.meter.dailyEnergyMeter.saveNight(s_energyNight, rtc, uptimeMs);
    mppt.modeTimeLf(uptimeMs, now, pv, rtc, &s_modeNight);

    lfUpdateLed(nowUs);
}
