// setup(): conf loading, I2C/LED/LCD, network at boot, sensors/converter/MPPT, GPIO ISR, services
#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif


#include "console/logging.h"

#include <Arduino.h>
#include <Wire.h>


#include "adc/sampling.h"

#include "console/console.h"
#include "ble/console_ble.h"
#include "console/cli.h"
#include "converter/buck.h"
#include "control/mppt.h"
#include "service.h"
#include "adc/sensor_setup.h"
#include "util.h"
#include "viz/lcd_service.h"
#if CONFIG_FUGU_WITH_EXTPORT
#include "tele/extport_service.h"
#endif
#include "viz/led.h"
#include "ble/console_ble_service.h"
#include "ble/bms_ble_service.h"
#include "sys/network_shim.h"
#ifdef CONFIG_FUGU_WITH_NETW
#include "tele/telemetry.h"
#if CONFIG_FUGU_WITH_FTP
#include "net/ftp_service.h"
#endif
#if CONFIG_FUGU_WITH_HTTP_CONF
#include "net/http_conf_service.h"
#endif
#if CONFIG_FUGU_WITH_PORTAL
#include "net/portal.h"
#endif
#if CONFIG_FUGU_WITH_TELNET
#include "net/telnet_service.h"
#endif
#if CONFIG_FUGU_WITH_TLS_CONSOLE
#include "net/tls_console.h"
#endif
#if CONFIG_FUGU_WITH_HA_BMS
#include "net/ha_bms.h"
#endif
#include "tele/telemetry_service.h"
#if CONFIG_FUGU_WITH_HA
#include "mqtt/home_assistant.h"
#endif
#include "sys/ota.h"
#endif
#if CONFIG_FUGU_WITH_SCOPE
#include "tele/scope_service.h"
#endif
#include "sync/bsync.h"
#ifdef CONFIG_FUGU_WITH_USB_MSC
#include "usb/usb_dev.h"
#endif
#ifdef CONFIG_FUGU_WITH_MEASURE_COIL
#include "selftest/measure_coil.h"
#endif
#include "selftest/bflow_test.h"

#include "sys/version.h"

#ifdef CONFIG_FUGU_WITH_SPROFILER
#include <sprofiler.h>
#endif


#include "conf/key-value.h"
#include "conf/conf_hash.h"
#include "sys/no_tls.h"
#include "app_state.h"

#include <driver/gpio.h>
#include <dirent.h>

#include "rt/rt_task.h"
#include "sys/flash_probe.h"
#include "sys/boot_diag.h"
#include "sys/heap_diag.h"
#if CONFIG_FUGU_WITH_RTPROF
#include "rt/rtprof.h"
#endif

#include "app_main.h"

static void IRAM_ATTR hwOvIsr() { converter.isrForceOff(); }
static void hwOvArm(bool armed) { converter.inhibitStart(!armed, SynchronousConverter::InhibitOv); }


// Single reused log literal for the repeated "failed to read <conf>.conf" catch blocks in setup().
static void logConfErr(const char *name, const std::exception &e) {
    ESP_LOGE("main", "conf %s: %s", name, e.what());
}

// Try-load a conf file. On parse error, log and (if fatal) set g_app.setupErr; return an empty ConfFile
// so the caller can keep going with defaults instead of throwing out of setup() → reboot loop.
// noWarnIfMissing forwards to ConfFile's flag (some confs are optional even when present).
ConfFile loadConfSafe(const char *path, bool fatal, bool noWarnIfMissing) {
    try {
        return ConfFile{path, noWarnIfMissing};
    } catch (const std::exception &e) {
        logConfErr(path, e);
        if (fatal) g_app.setupFail("%s: %s", strrchr(path, '/') + 1, e.what());
        return ConfFile{};
    }
}

// I2C + LED + LCD bring-up from board.conf. SDA=255 means "no I2C wired" (LED only). The
// skip_assert escape exists for bench boards where the pre-init bus assertion is too strict.
static void setupI2C(const ConfFile &boardConf, bool &noI2C) {
    if (!boardConf) return;
    try {
        auto i2c_freq = boardConf.getLong("i2c_freq", 100000);
        auto i2c_sda = boardConf.getByte("i2c_sda", 255);
        noI2C = (i2c_sda == 255);
        if (!noI2C) {
            if (!boardConf.getByte("skip_assert", 0))
                try {
                    auto i2c_scl = boardConf.getLong("i2c_scl");
                    assertPinState(i2c_sda, true, "i2c_sda");
                    assertPinState(i2c_scl, true, "i2c_scl");
                    pinMode(i2c_scl, OUTPUT);
                    digitalWrite(i2c_scl, LOW);
                    usleep(1);
                    assertPinState(i2c_sda, true, "i2c_sda(scl_short)");
                } catch (const std::exception &e) {
                    ESP_LOGE("main", "error %s", e.what());
                    g_app.setupFail("%s", e.what());
                }
            ESP_LOGI("main", "i2c pins SDA=%hi SCL=%hi freq=%lu", i2c_sda, boardConf.getByte("i2c_scl"), i2c_freq);
            bool wireOk = false; // I2C interrupt on the RT core, see setupSensors()
            runOnCore(RT_CORE, [&] { wireOk = Wire.begin(i2c_sda, (uint8_t) boardConf.getLong("i2c_scl"), i2c_freq); });
            if (!wireOk) {
                ESP_LOGE("main", "Failed to initialize Wire");
                g_app.setupFail("I2C init failed");
            }
        } else {
            ESP_LOGI("main", "no i2c_sda pin set");
        }

        led.begin(boardConf);
        led.setHexShort(0x111);

        if (!noI2C) {
            if (!lcdService.initLcd()) {
                ESP_LOGE("main", "Failed to init LCD");
            } else {
                lcdService.displayMessage("Fugu FW v" FIRMWARE_VERSION "\n" __DATE__ " " __TIME__, 2000);
            }
        }
    } catch (const std::exception &ex) {
        ESP_LOGE("main", "error %s", ex.what());
        g_app.setupFail("%s", ex.what());
    }
}

// Bring up WiFi at boot (when enabled) and load tele.conf. Returns a default-constructed TeleConf
// when CONFIG_FUGU_WITH_NETW=0 or NO_WIFI is set; mppt.begin tolerates that.
static TeleConf setupNetworkAtBoot() {
    TeleConf teleConf{};
#ifdef CONFIG_FUGU_WITH_NETW
#ifdef NO_WIFI
    g_app.disableWifi = true;
#endif
    // bare `wifi off` persists across reboots (nvs), `wifi off <minutes>` does not
    nvs.open();
    if (!nvs.readString("wifi_off", "").empty()) {
        g_app.disableWifi = true;
        ESP_LOGI("main", "WiFi disabled (wifi off), `wifi on` to re-enable");
    }
    nvs.close();
    if (!g_app.disableWifi) {
        connect_wifi_async();
        bool res = wait_for_wifi();
        led.setHexShort(res ? 0x565 : 0x200);
        lcdService.displayMessage(
            res ? ("WiFi connected.\n" + wifiLocalIp()) : "WiFi timeout.", 2000);

        try {
            teleConf = ConfFile{"/littlefs/conf/tele.conf"};
        } catch (const std::exception &e) {
            // telemetry host is optional — a malformed tele.conf must not brick the device
            logConfErr("tele.conf", e);
        }
    }
#endif
    return teleConf;
}

// fixed address below .rtc_wire (main/rtc_pin.ld)
static ChargerRtc s_chargerRtc __attribute__((section(".rtc_charger")));

static CoulombCounter::Rtc s_bmsChargeRtc __attribute__((section(".rtc_bmsq")));
static_assert(sizeof(CoulombCounter::Rtc) == 24 && offsetof(CoulombCounter::Rtc, sum) == 16, "Rtc layout");

// TODO drop once no device runs build 864 or older: builds 804..864 kept the copy at 0x500000f4 (S3)
__attribute__((cold)) static void chargerRtcMigrate() {
#if CONFIG_IDF_TARGET_ESP32S3
    if (s_chargerRtc.valid()) return;
    ChargerRtc o;
    for (size_t i = 0; i < sizeof o / 4; ++i) ((uint32_t *) &o)[i] = ((const volatile uint32_t *) 0x500000f4)[i];
    if (o.valid()) s_chargerRtc = o;
#endif
}

// Sensors → converter → MPPT/tracker bring-up. Sets g_app.setupErr on any failure. Kept as one unit
// because these initializations fail-together: without sensors the converter can't run safely,
// without coil/converter conf the PWM driver can't init.
static void setupConverterAndMppt(const ConfFile &boardConf, const Limits &lim, const TeleConf &teleConf, bool noI2C) {
    try {
        setupSensors(boardConf, lim);
        mppt.initSensors(boardConf);
#ifdef CONFIG_FUGU_WITH_NETW
        scope->addChannel(&mppt, 0, 'u', 12, "vout_filt"); // scope owned by scopeService (scope -> &scopeObj)
#endif

        // converterConf outlives the block below: mppt.begin() reads the ctrl_* gains from it, so
        // its warnUnknownKeys() has to wait until after that (else those keys read as unknown).
        ConfFile converterConf{};

        if (!g_app.setupErr) {
            ConfFile coilConf{"/littlefs/conf/coil.conf"};
            ConfFile chargerConf{"/littlefs/conf/charger.conf"};
            converterConf = ConfFile{"/littlefs/conf/converter.conf"};

            mppt.charger.begin(chargerConf);
            if (mppt.charger.params.cbatAuto()) {
                float c = NAN;
                nvs.open();
                const bool have = nvs.readBlob("bat_c", &c, sizeof c);
                nvs.close();
                if (!have || !mppt.charger.setCapacity(c, true))
                    ESP_LOGW("main", "bat_c=auto: no stored capacity, waiting for the BMS");
            }
            chargerRtcMigrate();
            // resets that keep the RTC domain (and its slow-clock counter)
            auto rr = esp_reset_reason();
            if (rr != ESP_RST_SW && rr != ESP_RST_PANIC && rr != ESP_RST_INT_WDT && rr != ESP_RST_TASK_WDT)
                s_bmsChargeRtc = {};
            mppt.charger.attachRtc(&s_chargerRtc, &s_bmsChargeRtc);
            converter.init(converterConf, boardConf, coilConf);
            g_hwOvIsrHook = hwOvIsr;
            g_hwOvArmHook = hwOvArm;
            mppt.rectCal.autoRun = coilConf.getByte("rect_cal_auto", 1);
            mppt.rectCal.persist = rectCalPersist;
            mppt.rectCal.init(converter.getRectOnOffset(), !converter.rectOffsetNeedsCal());
            chargerConf.warnUnknownKeys();
            coilConf.warnUnknownKeys();
        }

        if (!g_app.setupErr && !adcSampler.adcStates.empty()) {
            ConfFile trackerConf{"/littlefs/conf/tracker.conf", true};
            try {
                mppt.begin(trackerConf, boardConf, converterConf, lim, teleConf);
            } catch (...) {
                // begin() throws on a malformed ctrl_* value. The unknown-key warning is what names
                // a *typo'd* key, so it has to survive that throw — otherwise the one diagnostic
                // that explains the failed boot is swallowed by the failure itself.
                converterConf.warnUnknownKeys();
                throw;
            }
            trackerConf.warnUnknownKeys();
            converterConf.warnUnknownKeys();
        }
    } catch (const std::runtime_error &er) {
        ESP_LOGE("main", "error during sensor/converter/tracker setup: %s", er.what());
        adcSampler.adcStates.clear();
        g_app.setupFail("%s", er.what());
        if (!noI2C) scan_i2c();
    }
}

// Default: install the GPIO ISR service on RT_CORE *before* any attachInterrupt() runs, so that
// arduino-esp32's lazy gpio_install_isr_service() call inside attachInterrupt is a no-op (already
// installed) and the INA226/ADS1115 alert handlers fire on RT_CORE. Otherwise the first
// attachInterrupt — invoked from setupSensors() on CPU0 — pins the GPIO ISR to CPU0, adding IPC
// latency variance to the RT sampler wake path (see [[project_ina226_timeout_loop_latency_shutdown]]).
// Set to 0 in CMake / a build flag to revert to the previous CPU0 behavior for A/B comparison.
#ifndef PIN_GPIO_ISR_TO_RT_CORE
#define PIN_GPIO_ISR_TO_RT_CORE 1
#endif

#if PIN_GPIO_ISR_TO_RT_CORE
struct GpioIsrInstallCtx {
    esp_err_t r;
    TaskHandle_t caller;
};

// gpio_install_isr_service() internally does its own esp_ipc_call_blocking() to the calling core
// (to esp_intr_alloc the dispatcher on that core). Running it from *inside* esp_ipc_call_blocking()
// makes RT_CORE's single ipc task wait on itself → permanent deadlock in setup() (observed: boot
// hang). So run it on a plain task pinned to RT_CORE instead — the ipc worker stays free, the nested
// IPC completes, and the GPIO ISR lands on RT_CORE.
static void installGpioIsrTask(void *arg) {
    auto *ctx = (GpioIsrInstallCtx *) arg;
    // ESP_INTR_FLAG_IRAM keeps the ADC alerts (and the INA226 OV trip) live while the flash cache is
    // off. Only where rt_iram_extra.lf puts arduino-esp32's __onPinInterrupt dispatcher in IRAM;
    // elsewhere it is in flash and an IRAM service would panic ("Cache disabled but cached memory
    // region accessed"), so the alert is masked during flash writes there. RT_CORE affinity comes
    // from this task, not the flag.
#if FUGU_GPIO_ISR_IRAM
    ctx->r = gpio_install_isr_service(ESP_INTR_FLAG_IRAM);
#else
    ctx->r = gpio_install_isr_service(0);
#endif
    xTaskNotifyGive(ctx->caller);
    vTaskDelete(nullptr);
}

static void pinGpioIsrToRtCore() {
    GpioIsrInstallCtx ctx{ESP_FAIL, xTaskGetCurrentTaskHandle()};
    TaskHandle_t t = nullptr;
    xTaskCreatePinnedToCore(installGpioIsrTask, "gpioIsrInit", 3072, &ctx, RT_PRIO, &t, RT_CORE);
    if (!t) {
        ESP_LOGE("main", "failed to spawn gpioIsrInit; RT alert pinning skipped");
        return;
    }
    if (!ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(2000))) {
        ESP_LOGE("main", "gpioIsrInit timed out; RT alert pinning skipped");
        return;
    }
    if (ctx.r == ESP_OK)
        ESP_LOGI("main", "gpio_install_isr_service pinned to RT_CORE=%d", RT_CORE);
    else if (ctx.r == ESP_ERR_INVALID_STATE)
        ESP_LOGW("main", "gpio_install_isr_service already installed (likely on CPU0); RT alert pinning skipped");
    else
        ESP_LOGE("main", "gpio_install_isr_service(RT_CORE) failed: %s", esp_err_to_name(ctx.r));
}
#endif

// Register the optional non-RT subsystems as services and start the enabled ones. MQTT keeps its
// mppt/home-assistant wiring here (out of mqtt.cpp) via preStart, re-run on every start. Network
// services that aren't Running at boot self-heal on the WiFi-up edge in loopNetwork_task.
static void registerServices() {
#ifdef CONFIG_FUGU_WITH_NETW
    mppt.charger.bindMqttBms(loadConfSafe(MQTT.confPath(), false, true));
    MQTT.preStart = [](const ConfFile &mqttConf) {
        mppt.charger.beginMqtt(mqttConf);
#if CONFIG_FUGU_WITH_HA
        MQTT.onConnected = haMqttSendDiscovery;
#endif
    };
#if CONFIG_FUGU_WITH_HA
    // Periodic HA power publish, throttled inside MqttService::onTick (only ticks while Running).
    MQTT.tickHook = [] {
        if (!mppt.sensorPhysicalI || !mppt.sensorPhysicalU) return; // sensor setup failed, mppt.begin() skipped
        float pow = mppt.sensorPhysicalI->ewm.avg.get() * mppt.sensorPhysicalU->ewm.avg.get();
        haMqttUpdate({.power = mppt.isSweeping() ? NAN : pow});
    };
#endif
    g_services.registerService(&MQTT);
    g_services.registerService(&telemetryService);
#if CONFIG_FUGU_WITH_FTP
    g_services.registerService(&ftpService);
#endif
#if CONFIG_FUGU_WITH_HTTP_CONF
    g_services.registerService(&httpConfService);
#endif
#if CONFIG_FUGU_WITH_PORTAL
    g_services.registerService(&portalService);
#endif
#if CONFIG_FUGU_WITH_TELNET
    g_services.registerService(&telnetService);
#endif
#if CONFIG_FUGU_WITH_TLS_CONSOLE
    g_services.registerService(&tlsConsoleService);
#endif
#if CONFIG_FUGU_WITH_HA_BMS
    g_services.registerService(&haBmsService);
    if (mppt.charger.params.bmsSource == BatChargerParams::BmsHa) haBmsService.bindCharger();
#endif
#endif
    g_services.registerService(&lcdService);
#if CONFIG_FUGU_WITH_EXTPORT
    g_services.registerService(&extPortService);
#endif
#if CONFIG_FUGU_WITH_SCOPE
    g_services.registerService(&scopeService);
#endif
#ifdef CONFIG_FUGU_WITH_BLE
    g_services.registerService(&bleConsoleService);
#endif
#ifdef CONFIG_FUGU_WITH_BLE_BMS
    g_services.registerService(&bmsBleService); // after ble: runs on its stack
    if (mppt.charger.params.bmsSource == BatChargerParams::BmsBle) mppt.charger.beginBms(true, false);
#endif
#ifdef HAVE_BSYNC
    g_services.registerService(&bsyncService); // no requiresNetwork: sniffs beacons w/o association
#endif
    g_services.startEnabledAtBoot(wifiIsConnected());
}

#if CONFIG_FUGU_WITH_WIRE_GUARD
__attribute__((cold)) void wireGuardConf(const ConfFile &c, WireGuardConf &w) {
    w.mode = c.getByte("wire_protect", 1);
    w.pWarn = c.getFloat("wire_p_warn", 2.f);
    w.pDerate = c.getFloat("wire_p_derate", 4.f);
    w.pTrip = c.getFloat("wire_p_trip", 8.f);
    w.drMin = c.getFloat("wire_dr_min", 4.f) * 1e-3f;
    w.rMax = c.getFloat("wire_r_max", 0.f) * 1e-3f;
    assert_throw(w.mode <= 2, "wire_protect must be 0, 1 or 2");
    assert_throw(w.pWarn > 0 && w.pWarn <= w.pDerate && w.pDerate <= w.pTrip,
                 "need 0 < wire_p_warn <= wire_p_derate <= wire_p_trip");
    assert_throw(w.drMin > 0 && w.rMax >= 0, "need wire_dr_min > 0, wire_r_max >= 0");
}

#else
__attribute__((cold)) void wireGuardConf(const ConfFile &c) {
    const uint8_t m = c.getByte("wire_protect", 0);
    assert_throw(m != 2, "wire_protect=2 needs CONFIG_FUGU_WITH_WIRE_GUARD");
    if (m) ESP_LOGW("wire", "wire_protect=%u ignored, built without CONFIG_FUGU_WITH_WIRE_GUARD", m);
}
#endif

__attribute__((cold)) void setup() {
    // A retained RTC can supply valid time before networking or BLE starts.
    setenv("TZ", "CET-1CEST,M3.5.0,M10.5.0/3", 1);
    tzset();
    bootDiagBegin();
#ifdef CONFIG_FUGU_WITH_NETW
    bootLogBegin();
#endif
    consoleInit();
    setupCli();
    ESP_LOGI("main", "*** %s", format_version());
    bootWatchdogArm();
    heapDiagBegin();
    bootMark("init");
    flashSuspendProbe();
    bootMark("flash");

    rtcount_test_cycle_counter();

    nvs.init();

    if (!mountLFS()) {
        ESP_LOGE("main", "Error mounting LittleFS partition!");
        g_app.setupFail("LittleFS mount failed");
    } else if (!confDropStaging("/littlefs/conf")) {
        ESP_LOGE("main", "stale conf stage left in /littlefs/conf");
    }
    // Fingerprint the config as loaded at boot (conf-hash compares it with the current files to
    // reveal set-config writes not yet applied by a restart). Read-only, before any conf is parsed.
    confHashCaptureBoot();
    bootMark("fs");

#ifdef CONFIG_FUGU_WITH_USB_MSC
    usbDevBegin();
#endif

#ifdef CONFIG_FUGU_WITH_SPROFILER
    try {
        ConfFile pprofConf{"/littlefs/conf/pprof.conf", true};

        auto sprofHz = (uint32_t) pprofConf.getLong("sprofiler_hz", 0); // 100~300
        if (sprofHz && esp_cpu_dbgr_is_attached()) {
            // only start the profiler with OpenOCD attached?
            ESP_LOGI("main", "starting sprofiler with freq %lu (samples/bank=%i)", sprofHz, PROFILING_ITEMS_PER_BANK);
            sprofiler_initialize(sprofHz);
        } else if (sprofHz) {
            ESP_LOGW("main", "sprofiler configured but not debugger attached");
        }
    } catch (const std::exception &e) {
        // a malformed pprof.conf must not brick the device — the profiler is purely diagnostic
        ESP_LOGE("main", "error reading pprof.conf, skipping profiler: %s", e.what());
    }
#endif // CONFIG_FUGU_WITH_SPROFILER

    // A malformed board.conf must not abort setup() (which would reboot and re-read the same bad
    // file → boot loop). Fall back to an empty config and run the safe-idle path via g_app.setupErr.
    ConfFile boardConf = loadConfSafe("/littlefs/conf/board.conf");

    if (!boardConf) {
        if (DIR *d = opendir("/littlefs/conf")) {
            for (dirent *e; (e = readdir(d));)
                ESP_LOGI("main", "file: %s", e->d_name);
            closedir(d);
        }
    }

    auto mcuStr = boardConf.getString("mcu", "");
    if (mcuStr != CONFIG_IDF_TARGET) {
        ESP_LOGE("main", "board.conf expects MCU '%s', but target is '%s'", mcuStr.c_str(), CONFIG_IDF_TARGET);
        g_app.setupFail("board.conf mcu '%s' != " CONFIG_IDF_TARGET, mcuStr.c_str());
    }

    bootMark("board");
    bool noI2C = true;
    bool enablePinsValid = false;
    try {
        checkEnablePinRoles(boardConf);
#if CONFIG_FUGU_WITH_EXTPORT
        if (boardConf) extPortService.setEnableGpios(EnableGpios::fromBoard(boardConf));
#endif
        enablePinsValid = true;
        setupI2C(boardConf, noI2C);
    } catch (const std::exception &e) {
        g_app.setupFail("board.conf: %s", e.what());
    }
    bootMark("i2c");
    try {
        idleProfileSetup(boardConf.getLong("idle_cpu_mhz", 80),
                         loadConfSafe("/littlefs/conf/ble.conf", false, true).getLong("idle_adv_ms", 1000),
                         loadConfSafe("/littlefs/conf/tele.conf", false, true).getLong("idle_interval_ms", 900000));
    } catch (const std::exception &e) {
        g_app.setupFail("idle profile: %s", e.what());
    }

#if CONFIG_ESP_TLS_CUSTOM_STACK
    noTlsRegister();
#endif
    TeleConf teleConf = setupNetworkAtBoot();
    bootMark("net");

    Limits lim{};
    try {
        ConfFile limitsConf{"/littlefs/conf/limits.conf"};
        lim = Limits{limitsConf};
#if CONFIG_FUGU_WITH_WIRE_GUARD
        wireGuardConf(limitsConf, mppt.charger.wireGuard.conf);
#else
        wireGuardConf(limitsConf);
#endif
        limitsConf.warnUnknownKeys();
    } catch (const std::runtime_error &er) {
        logConfErr("limits.conf", er);
        g_app.setupFail("limits.conf: %s", er.what());
    }

#if CONFIG_FUGU_WITH_WIRE_GUARD
    wireGuardLoad();
#endif

#if PIN_GPIO_ISR_TO_RT_CORE
    // Must run before setupConverterAndMppt → setupSensors → ADC_INA226/ADS::init → attachInterrupt.
    pinGpioIsrToRtCore();
#endif

#if CONFIG_FUGU_WITH_WSYNC
    // Consume the `wsync arm` one-shot BEFORE the converter can touch the USB pad: clearing it
    // afterwards would repeat the forced probe forever if the probe itself crashed, and clearing
    // it at all is what keeps a power cycle a way back to automatic mode.
    nvs.open();
    if (!nvs.readString("wsync_arm", "").empty()) {
        nvs.writeString("wsync_arm", "");
        nvs.commit();
        converter.wsyncArmRequest = true;
    }
    nvs.close();
#endif

    bootMark("limits");
    if (enablePinsValid) setupConverterAndMppt(boardConf, lim, teleConf, noI2C);
    if (mppt.sensorPhysicalI) selftestLoad();
    bootMark("conv");

    if (!g_app.setupErr) {
        // ~2 KB used (log formatting runs on core 0). Heap is the scarcer resource on the S3.
        xTaskCreatePinnedToCore(loopRT, kRtTaskName, 6144, NULL, RT_PRIO, NULL, RT_CORE);
#if CONFIG_FUGU_WITH_RTPROF
        rtprofStart(2000);
#endif
    } else {
        led.setHexShort(0x200);
    }

    registerServices();
    bootMark("svc");

    // esp_log -> vprintf_mux (telnet/MQTT/boot-log sinks). Kept LATE on purpose: hooking it before
    // WiFi connects routes the wifi task's connect-time logging burst through vprintf_mux's 300B
    // stack buffer, overflowing the 3072B wifi task stack (this bricked flat). So esp_log lines
    // reach the boot-log backlog from here on; UART_LOG lines since bootLogBegin().
#if defined(CONFIG_FUGU_WITH_NETW) || defined(CONFIG_FUGU_WITH_USB_MSC)
    enable_esp_log_to_telnet();
#endif

#if !CONFIG_HEAP_POISONING_DISABLED
    ESP_LOGW("main", "heap poisoning on: per-alloc RAM + CPU cost, debug builds only");
#endif

    bootWatchdogDisarm();
    bootMark("log");
    ESP_LOGI("main", "setup() done.");
    bootDiagPrint();

    /*g_app.manualPwm = true;
    adcSampler.cancelCalibration();
    pwm.pwmPerturb(1327); // this can destroy the BF switch
    pwm.enableLowSide(true);
    mppt.bflow.enable(true); */
}
