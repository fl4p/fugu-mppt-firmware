#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif


#include "console/logging.h"

#include <Arduino.h>

#include "app_main.h"
#include "adc/adc_stall.h"
#include "adc/sensor_setup.h"
#include "console/console.h"
#include "ble/console_ble.h"
#include "console/cli.h"
#include "service.h"
#include "util.h"
#include "viz/lcd_service.h"
#include "sys/network_shim.h"
#include "tele/tele_mqtt.h" // also supplies the no-network tick stub
#ifdef CONFIG_FUGU_WITH_NETW
#include "tele/telemetry.h"
#if CONFIG_FUGU_WITH_TELNET
#include "net/telnet_service.h"
#endif
#endif
#if CONFIG_FUGU_WITH_SCOPE
#include "tele/scope_service.h"
#endif
#ifdef CONFIG_FUGU_WITH_USB_MSC
#include "usb/usb_dev.h"
#endif
#include "selftest/bflow_test.h"

#include "rt/perf.h"

#include <esp_task_wdt.h>
#include <esp_pm.h>
#include <esp_timer.h>

#include "rt/rt_core_check.h"
#include "rt/rt_task.h"
#include "sys/flash_probe.h"
#include "sys/restart_req.h"
#include "esp_private/system_internal.h"
#include "esp_rom_sys.h"
#include <ota_ble.h>
#if CONFIG_FUGU_WITH_RTPROF
#include "rt/rtprof.h"
#endif
#if CONFIG_FUGU_WITH_PWR_KNOBS
#include "sys/pwr_knobs.h"
#endif
#include <fugu_flash_chip.h>


ADC_Sampler adcSampler{}; // schedules async ADC reading
VIinVout<const Sensor *> sensors{nullptr, nullptr, nullptr, nullptr};
SynchronousConverter converter; // buck or boost
LedIndicator led;
MpptController mppt{adcSampler, sensors, converter, lcdService.lcd}; // lcd owned by lcdService
#ifdef CONFIG_FUGU_WITH_TELE_MQTT
void teleProducePoint() { mppt.telemetry(); }
#endif

time_us loopWallClockUs_ = 0;
volatile uint32_t loopWallTicks_ = 0;

time_us lastLoopTime = 0;

time_us timeLastSampler = 0;

time_us delayStartUntil = 0;

time_us lastTimeOutUs = 0;
// Deadline for the low-frequency CONTROL work. Deliberately separate from lastTimeOutUs, which is
// console print-pacing state that every input byte pushes forward (console.cpp:43): sharing them
// let a host polling faster than lfPeriod postpone lfControl()/the watchdogs/lfMarkOtaValid()
// indefinitely, and publish the frozen NTC/die temperature as a current reading (issue #65).
time_us lastLfWorkUs = 0;
uint32_t lastNSamples = 0;

unsigned long lastMpptUpdateNumSamples = 0;


AppState g_app{}; // mode flags / per-iteration max-lag bookkeeping (see app_state.h)

KeyValueStorage nvs{};


// RT core: reset now, without the IDF shutdown handlers, which can wait on whatever holds up core 0. IRAM only.
static IRAM_ATTR __attribute__((noinline, noreturn)) void rtEmergencyReset() {
    esp_rom_printf(DRAM_STR("restart teardown overdue, reset\n"));
    esp_restart_noos();
}

static void loopNetwork_task(void *arg);


static void loopRTNewData(time_ms nowMs);
std::atomic<bool> g_idleZero{false};
#if CONFIG_FUGU_WITH_RTPROF
volatile uint8_t g_rtLogTest = 0;
#endif

#if defined(CONFIG_FUGU_WITH_NETW) && !CONFIG_ESP_WIFI_SOFTAP_SUPPORT
// arduino-esp32's WiFiGeneric.cpp:298 calls esp_netif_create_default_wifi_ap() unconditionally,
// but esp_wifi defines it only when CONFIG_ESP_WIFI_SOFTAP_SUPPORT=y. We turn SOFTAP off in
// sdkconfig.defaults (saves a few KB; CONFIG_FUGU_WITH_PORTAL turns it on), so stub it inline here so the
// link succeeds. Inline because a separate TU was getting --gc-sections'd out of libmain.a
// before the linker had a chance to satisfy arduino's undefined ref. Signature must match
// esp_netif.h (included via bsync.h -> esp_wifi.h in MCPWM builds).
#include <esp_netif.h>
extern "C" esp_netif_t *esp_netif_create_default_wifi_ap(void) { return nullptr; }
#endif


void loop() {
    // use arduino loop for networking (non-critical stuff)
    loopNetwork_task(nullptr);
}

#ifdef CONFIG_PM_ENABLE
esp_pm_lock_handle_t s_cli_pm_lock = nullptr; // held after RT start; `pwr pm` releases it
#endif

static esp_err_t disable_cpu_power_saving(void) {
    esp_err_t ret = ESP_OK;

#ifdef CONFIG_PM_ENABLE

    ret = esp_pm_lock_create(ESP_PM_CPU_FREQ_MAX, 0, "noPwrSave", &s_cli_pm_lock);
    if (ret == ESP_OK) {
        ESP_ERROR_CHECK(esp_pm_lock_acquire(s_cli_pm_lock));
        ESP_LOGI("main", "Successfully created CLI pm lock");
    } else {
        if (s_cli_pm_lock != NULL) {
            esp_pm_lock_delete(s_cli_pm_lock);
            s_cli_pm_lock = NULL;
        }
        ESP_LOGW("main", "Failed to create CLI pm lock: %s", esp_err_to_name(ret));
    }
#endif
    return ret;
}

void stopAndBackoff(uint32_t secondsDelay, const char *who) {
    // Two independent gates hold the converter down: delayStartUntil here, and mppt's
    // _backoffUntilUs (via startCondition()). The restart needs BOTH, so the longer one wins and
    // arming shutdownDcdc's 5 s default below would mask the 100 ms fast retry entirely -- which it
    // did, since shutdownDcdc's own psuFastRetry excludes who=="stopAndBackoff" by name. That
    // exclusion is about not counting maintenance toward the trip/latch counter and is kept; it
    // must not also decide the duration. Pass 0 so the fast path is governed by delayStartUntil
    // alone. 100 ms still rate-limits the retry ~45x below the sample rate, which is what the
    // default backoff exists to prevent. A sweep's converter is off while it calibrates, and the
    // sweep would restart it, so a sweep is shut down too.
    const bool psuFast = g_app.psuMode() && secondsDelay <= 5;
    if (!converter.disabled() || mppt.isSweeping())
        mppt.shutdownDcdc(who, psuFast ? 0 : std::min<uint32_t>(secondsDelay, 5));
    delayStartUntil = wallClockUs() + (psuFast ? 100000ULL
                                              : static_cast<time_us>(secondsDelay) * 1000000ULL);
}

void loopRT(void *arg) { // this is the critical one
    // low-latency control loop task
    rtAllocBegin();

    static AdcStallGuard adcGuard;
    try {
        adcSampler.begin();
        adcGuard.begin(esp_timer_get_time() / 1000);
        setLoopRateMin();
    } catch (const std::runtime_error &er) {
        ESP_LOGE("main", "error starting ADC sampler: %s", er.what());
        g_app.setupFail("ADC sampler: %s", er.what()); // the network loop advances the wall clock instead
        vTaskDelete(nullptr);
    }

    disable_cpu_power_saving();

    assert(xPortGetCoreID() == RT_CORE);
    vTaskPrioritySet(nullptr, 20); // highest priority (24)
    // ^ see https://docs.espressif.com/projects/esp-idf/en/stable/esp32h2/api-guides/performance/speed.html#choosing-task-priorities-of-the-application

    ESP_LOGD("main", "Loop running on core %i", (int) xPortGetCoreID());

#ifdef CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS
    ESP_LOGW("main", "CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS enabled!");
    delay(1000);
#endif

    // enable log defer just before starting the RT loop
    // this way we instantly know about things going wrong during start-up
    loggingEnableDefer();

    while (true) {
        rtcount("start");
        setWallClockUs(esp_timer_get_time());
        rtcount("micros");
        auto &nowUs(loopWallClockUs_);

        time_ms nowMs = nowUs / 1000ULL;

        if (unlikely(g_restart.overdue((uint32_t) nowMs))) rtEmergencyReset(); // core 0 did not finish the restart

        if (unlikely(adcSampler.adcResetPending())) {
            RT_COLD(
            if (adcSampler.halted) {
                adcSampler.dropAdcReset();
                ESP_LOGW("main", "ADC reset dropped, sampler halted");
            } else {
                stopAndBackoff(6); // >5 s: no PSU fast retry
                bool ok = adcSampler.applyAdcResetRt();
                setWallClockUs(esp_timer_get_time());
                if (!ok) ESP_LOGE("main", "ADC reset failed");
                stopAndBackoff(ok ? 6 : 30); // re-arm from the end of the reset
                if (timeLastSampler) timeLastSampler = nowUs; // grace for the stall watchdog
            }
            );
        }

#if CONFIG_FUGU_WITH_RTPROF
        if (unlikely(g_rtLogTest)) {
            RT_COLD(
            const uint8_t k = --g_rtLogTest;
            g_rawLogForce = k & 1;
            static const char lit[] = "lit";
            char tmp[8] = "stack";
            ESP_LOGI("rtlog", "%s i=%d f=%.2f s=%s u=%lu g=%.3f t=%s x=%x a=%.1f b=%.1f c=%.1f h=%hu e=%d",
                     g_rawLogForce ? "raw" : "fmt", -42 - k, 3.14159f, lit, 4000000000UL, 1e-3, tmp, 0xbeef,
                     1.5f, -2.5f, 1234.5f, (uint16_t) 65000, 7);
            UART_LOG("%s uartlog i=%d f=%.2f s=%s", g_rawLogForce ? "raw" : "fmt", k, 2.5f, lit);
            g_rawLogForce = false;
            );
        }
#endif
        rtcount("adc.update.pre");
        auto samplerRet = adcSampler.update();
        rtcount("adc.update");

        // outside the NewData branch: a dead-time or frequency change must also land while the
        // converter idles
        converter.applyPendingDeadTimeRt();
        mppt.applyPendingPwmFreqRt();

        static bool wasHalted = false;
        if (adcSampler.halted) {
            wasHalted = true;
            continue;
        }
        if (wasHalted && timeLastSampler) timeLastSampler = nowUs; // grace for the stall watchdog
        wasHalted = false;

        if (samplerRet == ADC_Sampler::UpdateRet::CalibFailure) {
            // a failed idle re-zero keeps the old zeros; the next sweep still calibrates
            if (g_idleZero.load(std::memory_order_relaxed)) adcSampler.takeCalibFailure();
            else stopAndBackoff(4, "calib-fail");
        }

        // ADC stall watchdog (AdcStallGuard). Switching stops before the reset and the logs, which can block
        // (INA226 reset, log mutex). A transient wedge (e.g. a console uxTaskGetSystemState() briefly starving
        // the DMA) recovers on one reset without a backoff; a persisting stall holds the start for 16 s.
        // Calibration withholds fresh samples.
        bool calibrating = adcSampler.isCalibrating();
        static bool wasCalibrating = false;
        // calibration withholds NewData; give the first post-calibration sample the usual window
        if (wasCalibrating && !calibrating && timeLastSampler) timeLastSampler = nowUs;
        if (wasCalibrating && !calibrating) g_idleZero.store(false, std::memory_order_relaxed);
        wasCalibrating = calibrating;

        const uint8_t adcAct = adcGuard.step({nowMs, adcSampler.calibrationStuckRt(nowUs),
                                              samplerRet == ADC_Sampler::UpdateRet::AdcError,
                                              samplerRet == ADC_Sampler::UpdateRet::NewData, calibrating,
                                              timeLastSampler != 0,
                                              timeLastSampler && nowUs - timeLastSampler > 200000,
                                              !mppt.inBackoff() && nowUs >= delayStartUntil});
        if (unlikely(adcAct)) {
            RT_COLD(
            if (adcAct & (AdcStallGuard::Reset | AdcStallGuard::NoSample)) converter.disable();
            if (adcAct & AdcStallGuard::Shutdown) stopAndBackoff(16);
            if (adcAct & AdcStallGuard::Stalled) mppt.lvPgood.release();
            if (adcAct & AdcStallGuard::Shutdown)
                ESP_LOGE("main", "ADC stall %llu ms, shutdown (nSamples=%lu)", nowMs - adcGuard.stalledSinceMs,
                         lastMpptUpdateNumSamples);
            if (adcAct & AdcStallGuard::Reset) {
                ESP_LOGW("main", "ADC stall (%s, last sample %lu ms ago), resetting",
                         samplerRet == ADC_Sampler::UpdateRet::AdcError ? "AdcError"
                         : adcAct & AdcStallGuard::Recalibrate ? "calibration"
                         : timeLastSampler ? "stale" : "no sample",
                         (unsigned long) (timeLastSampler ? (nowUs - timeLastSampler) / 1000 : 0));
                adcSampler.resetPeripherals();
                if (adcAct & AdcStallGuard::Recalibrate) adcSampler.startCalibration();
            }
            if (adcAct & AdcStallGuard::Log) ESP_LOGE("main", "Never got a sample! Please check ADC");
            if (adcAct & AdcStallGuard::Restart) systemRestart();
            );
        }

        if (samplerRet != ADC_Sampler::UpdateRet::NewData) {
            // Do not make console PSU shutdown/override depend on a fresh ADC sample. A wedged
            // sampler is exactly when `psu off` must still be able to transfer ownership to the
            // RT core and disable/ramp the converter.
            mppt.applyPendingPsuCommandRt(false);
            if (adcSampler.isCalibrating() && mppt.boardPowerSupplyUnderVoltage()) {
                RT_COLD(
                ESP_LOGW("main", "Board power supply UV %.2f!", mppt.boardPowerSupplyVoltage());
                adcSampler.cancelCalibration();
                );
            }
        } else {
            loopRTNewData(nowMs);
            rtcount("loopRTNewData");
        }


        auto lag = nowUs - lastLoopTime;
        if (lastLoopTime && lag > g_app.maxLoopLag && !converter.disabled()) g_app.maxLoopLag = lag;
        if (lastLoopTime && lag > g_app.cmdLoopLag) g_app.cmdLoopLag = lag;
        {
            static uint32_t fseq = 0;
            const uint32_t sq = fugu_flash_seq;
            const bool fl = sq != fseq || (sq & 1);
            auto &m = g_flashLagUs[fl ? 0 : 1];
            if (lastLoopTime && lag > m) {
                m = lag;
                if (fl) {
                    g_flashLagPeak.atS = nowMs / 1000, g_flashLagPeak.running = sq & 1;
                    memcpy(g_flashLagPeak.task, fugu_flash_task, sizeof(g_flashLagPeak.task));
                }
            }
            fseq = sq;
        }
        lastLoopTime = nowUs;

#if CAPTURE_LOOP_DT
        auto now2 = micros();
        auto loopDT = now2 - nowUs;
        if (loopDT > g_app.maxLoopDT && !pwm.disabled())
            g_app.maxLoopDT = loopDT;
#endif

        // Not need to yield or call vTaskDelay here
        // waiting for adc values does the necessary blocking

        //vTaskDelay(0); // this resets the Watchdog Timer (WDT) for some reason
        //vTaskDelay(1);
        //yield();
    }
}

static void loopRTNewData(time_ms nowMs) {
    // cap control update rate to sensor sampling rate (see below). rate for all 3 sensors are equal.
    // we choose Vout here because this is the most critical control value (react fast to prevent OV)
    auto nSamples = sensors.Vout->numSamples;

    bool haveNewSample = (nSamples - lastMpptUpdateNumSamples) > 0;

    // Enabling PSU mode needs this fresh Vin sample. Non-enabling commands may also arrive here
    // and share the same RT-owned transition path.
    mppt.applyPendingPsuCommandRt(haveNewSample);

    if (haveNewSample) {
        timeLastSampler = wallClockUs();
        mppt.rectCalRt();
        mppt.hsShortRt((uint32_t) nowMs);
    }

    // auto range current sense ADC channel TODO add hysteresis
    /* float adcRangeBound = 2.0f;
    adcSampler.adc->setMaxExpectedVoltage(
            sensors.Iin->adcCh,
            (std::max(sensors.Iin->last, sensors.Iin->ewm.avg.get()) < sensors.Iin->transform.apply(adcRangeBound))
            ? adcRangeBound
            : sensors.Iin->transform.apply_inverse(30.f)
    ); */


    // an alert while not switching must not trip the next start; one while the LS clamp is pending, ramping or held
    // is left to the next hsShortRt(), which releases the clamp
    if (mppt.converter.disabled() && (!mppt.hsFaultState() || mppt.hsFaultState() == MpptController::HsOff))
        g_hwOvTrip = false;

    if (unlikely(adcSampler.isCalibrating())) {
        mppt.shutdownDcdc("calib", 0); // calibration must resume MPPT immediately on completion
    } else {
        if (mppt.active() or g_app.manualPwm()) {
            rtcount("protect.pre");
            bool mppt_ok = true;
            if (!mppt.converter.disabled()) {
                mppt_ok &= mppt.protect(g_app.manualPwm());
                rtcount("protect");
                mppt_ok &= mppt.protectLf(g_app.manualPwm());
                rtcount("protectLf");
            }
            if (mppt_ok) {
                if (haveNewSample) {
                    if (!g_app.manualPwm()) {
                        rtcount("mppt.update.pre");
                        mppt.update();
                        rtcount("mppt.update");
                    } else {
                        mppt.updateManual();
                    }
                    lastMpptUpdateNumSamples = nSamples;
                }
            } else {
                stopAndBackoff(4);
            }
        } else if (!flashOpActive() && wallClockUs() > delayStartUntil) { // start runs from flash
            if (!mppt.startBlockReasonRt()) RT_COLD(
            if (g_app.psuMode()) {
                mppt.psuArm();
                delayStartUntil = wallClockUs() + 4 * 1000000ULL;
                ESP_LOGI("mppt", "PSU: arming converter from cold start");
            } else if (!g_app.manualPwm()) {
                // Don't open-loop sweep into a possibly-full pack: a sweep ramps duty 0->max and dumps a
                // charge pulse (the recharge-after-reboot we saw on repeated OTAs). Skip while terminated.
                // Right after boot termCond isn't known until the first BMS cell frame arrives, so if a BMS
                // source is configured but silent, wait briefly for it; if it never comes, sweep anyway
                // (the charger then holds Vbat_fallback float, so there's no real overcharge).
                static int64_t bmsBootDeadline = 0;
                static int64_t bmsRearmAllowedUs = 0;
                static bool bmsWasFresh = false;
                constexpr int64_t BMS_BOOT_WAIT_US = 12'000'000;
                constexpr int64_t BMS_REARM_MIN_US = 10ll * 60 * 1000000;
                bool bmsFresh = mppt.charger.batSt.haveValidCellVoltage();
                // A stale BMS cell frame can leave termCond stuck true. Don't trust it: only treat
                // the pack as full when termCond is true AND the BMS data is fresh. The partial and
                // cold holds don't block the start: their pin regulates the pack current, and the
                // converter has to run to serve the loads.
                bool full = mppt.charger.fullHoldsOff();
                // Wait for termCond to actually be evaluated (cell voltage AND warm ibat), not just
                // for the first cell frame — otherwise the sweep could fire in the gap before ibat
                // smoothing warms up and termination latches. A fresh->stale edge re-arms the wait
                // (a brief outage must not sweep into a possibly-full pack), but at most once per
                // 10 min: re-arming on every edge let a flapping BMS block the sweep for hours
                // (flat, 2026-07-06).
                bool waitingForBms = mppt.charger.hasBmsCellSource()
                                     && (!mppt.charger.terminationDecided() || !bmsFresh);
                if (bmsWasFresh && !bmsFresh && esp_timer_get_time() > bmsRearmAllowedUs) {
                    bmsBootDeadline = 0;
                    bmsRearmAllowedUs = esp_timer_get_time() + BMS_REARM_MIN_US;
                }
                bmsWasFresh = bmsFresh;
                if (waitingForBms && bmsBootDeadline == 0)
                    bmsBootDeadline = esp_timer_get_time() + BMS_BOOT_WAIT_US;
                bool bmsWaitElapsed = bmsBootDeadline != 0 && esp_timer_get_time() > bmsBootDeadline;
                if (!full && (!waitingForBms || bmsWaitElapsed)) {
                    rtcount("mppt.startSweep.pre");
                    mppt.startSweep();
                    rtcount("mppt.startSweep");
                    delayStartUntil = wallClockUs() + 4 * 1000000ULL;
                }
            }
            );
        }

        if (scope && sensors.Vout && haveNewSample)
            scope->addSample12(&mppt, 0,
                               (uint16_t) max(0.f, sensors.Vout->last / 60.0f *
                                                   2000.0f));

        if (haveNewSample) {
            auto lv = converter.boost() ? sensors.Vin : sensors.Vout;
            mppt.lvPgood.update(lv->med3.get(), lv->ewm.avg.get(), lv->numSamples, !mppt.inBackoff(),
                                (uint32_t) nowMs);
        }
    }

    if (g_app.manualPwm()) {
        if (!converter.disabled())
            converter.pwmPerturb(0); // this will increase LS duty cycle if possible
    }
}


// True while a TCP scope client is attached and its blocking netLoop() will provide the cooperative
// yield this iteration; otherwise loopNetwork_task must yield explicitly.
static bool scopeKeepsAwake() {
#if CONFIG_FUGU_WITH_SCOPE
    return scopeService.state() == ServiceState::Running && scopeService.hasClient();
#else
    return false;
#endif
}

static void loopNetwork_task(void *arg) {
    //ESP_LOGI("main", "Net loop running on core %i", xPortGetCoreID());
    assert(xPortGetCoreID() == 0);

    // loopRT is the ONLY writer of loopWallClockUs_, and it is never created when setup() failed
    // (the g_app.setupErr gate on xTaskCreatePinnedToCore in setup()). wallClockMs() then stays frozen
    // forever and every consumer pacing off it stops silently -- no error, no log. The one that
    // bites is bleTxDrain(): its TX_SETTLE_MS window can never expire, so the BLE console accepts
    // commands, dispatches them and produces the reply, then emits ZERO notifications. The console
    // dies exactly when it is most needed, on a board too broken to bring up its converter.
    // otaBleTick/teleBleTick/teleAdvTick pace off the same value and stop with it.
    // MEASURED 2026-09-10, S3 with no charger.conf: loopWallClockUs_ pinned at 224388 us across
    // 17 s of uptime; adding this line it tracks uptime again and notifications resume.
    // Guarded by setupErr so it can never race loopRT -- the guard is true only when loopRT does
    // not exist. Cheap: one esp_timer_get_time() per network-loop iteration, and only when broken.
    if (g_app.setupErr) setWallClockUs(esp_timer_get_time());

    auto nowMs(wallClockMs());
    idleProfileTick(nowMs); // first: a converter start leaves the profile before any long job below

    loopUart(nowMs);
    if (mppt.sensorPhysicalI) selftestUrgent(nowMs), bfTestTick((uint32_t) nowMs), idleZeroTick(nowMs);
#ifdef CONFIG_FUGU_WITH_USB_MSC
    switch (usbDevPoll()) {
        case UsbEvent::ConfCommitted:
            mppt.rectCal.discard();
            if (mppt.active()) UART_LOG("conf changed, restart to apply");
            else systemRestart();
            break;
        case UsbEvent::EnterDownload:
            converter.disable();
            usbEnterDownload();
        default:
            break;
    }
#endif
    flush_async_uart_log();
    process_queued_tasks();

    networkLoopTick();

    // ftp / telnet / telemetry / lcd / scope ticks (only the Running ones do work)
    g_services.tickAll();
    teleMqttTick(nowMs);
#ifdef CONFIG_FUGU_WITH_BLE
    if (bleOtaRebootDue()) {
        bleConsoleAwaitTxDrain(0, 1000);
        systemRestart();
#ifdef CONFIG_FUGU_WITH_NETW
        g_app.disableWifi = false; // restart refused: Wi-Fi was on before the push released it
        connect_wifi_async();
#endif
    }
#endif


    mppt.tempPollStale(wallClockUs());

    // Control cadence is fixed and console-independent; the status line keeps its own (slower when
    // idle) pacing inside loopLF.
    // !lastTimeOutUs: telnet onConnect zeroes it to force an immediate status line.
    if ((wallClockUs() - lastLfWorkUs) >= lfPeriod or !lastLfWorkUs or !lastTimeOutUs) {
        loopLF(wallClockUs(), false);
        // HA power publish moved to MqttService::onTick (MQTT.tickHook, wired in setup()).
        lastLfWorkUs = wallClockUs();
    }

#if CONFIG_FUGU_WITH_PWR_KNOBS
    pwrTick();
#endif

    // Preserve the cooperative yield: scope's netLoop() blocks ~1 tick when a client is attached
    // and serves as the yield; otherwise we must yield explicitly.
    if (!scopeKeepsAwake())
#if CONFIG_FUGU_WITH_PWR_KNOBS
        vTaskDelay(pdMS_TO_TICKS(g_pwrNetLoopMs));
#else
        vTaskDelay(pdMS_TO_TICKS(1));
#endif
}

// Give the telnet client a chance to drain a FIN before we wipe the stack. stopAll() would slam
// the socket shut, so do this ahead of it.
static void restartCloseTelnet() {
#if CONFIG_FUGU_WITH_TELNET
    telnetService.beginClose();
    for (int i = 0; i < 200 && telnetService.closePending(); ++i) delay(10);
#endif
}

// On the RT core only stops the converter and hands the teardown to loopNetwork_task, which uses the
// services it frees; loopRT resets on its own if that does not finish in time (RestartReq).
void systemRestart() {
    converter.inhibitStart(true, SynchronousConverter::InhibitBoot);
    converter.disable();
    const auto ms = (uint32_t) (esp_timer_get_time() / 1000);
    const bool rt = xPortGetCoreID() == RT_CORE;
    if (g_restartBlocked || (!rt && !g_restart.teardown(ms))) {
        g_restart.cancel();
        converter.inhibitStart(false, SynchronousConverter::InhibitBoot);
        ESP_LOGE("main", "restart refused: bootloader region not verified");
        return;
    }
    if (rt) {
        if (g_restart.request(ms)) rt_defer([](void *, float, float) { systemRestart(); }, nullptr);
        return;
    }
    mppt.scanSave(), mppt.rectCal.saveFinal(converter, (uint32_t) (wallClockUs() / 1000000));
    mppt.meter.commit(false, true); // energy counters are otherwise only committed at sweep start / UV
    UART_LOG("Rebooting");
    restartCloseTelnet();
    g_services.stopAll(); // tear down enabled services while WiFi is still up (see mqtt_task overflow)
    delay(300);
    ESP.restart();
}


[[maybe_unused]] void esp_task_wdt_isr_user_handler() {
    //throw std::runtime_error("reboot");
    if (esp_cpu_dbgr_is_attached()) return;

    rt_defer([](void *, float, float) {
        ESP_LOGE("main", "Restart after WDT trigger");
        systemRestart();
    }, nullptr);
}
