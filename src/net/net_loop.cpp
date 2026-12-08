// Network-loop Wi-Fi work: MQTT/net-service guard, Wi-Fi teardown and re-enable, modem sleep level
#include "sdkconfig.h"
#include "console/logging.h"

#include <Arduino.h>
#include <esp_timer.h>

#include "app_main.h"
#include "service.h"
#include "util.h"
#include "sys/network_shim.h"
#include "sys/net_guard.h"
#include "sys/restart_req.h"
#include "ble/console_ble.h"
#ifdef CONFIG_FUGU_WITH_NETW
#include "mqtt/mqtt.h"
#include "net/ha_find.h"
#if CONFIG_FUGU_WITH_HA_BMS
#include "net/ha_bms.h"
#endif
#if CONFIG_FUGU_WITH_PORTAL
#include "net/portal.h"
#endif
#endif
#include <ota_ble.h>

#ifdef CONFIG_FUGU_WITH_NETW
static int8_t s_wifiPs = -1; // -1 unset, 0 MIN_MODEM, 1 MAX_MODEM
#endif

const char *wifiPsName() {
#ifdef CONFIG_FUGU_WITH_NETW
    if (s_wifiPs >= 0) return s_wifiPs ? "MAX_MODEM" : "MIN_MODEM";
#endif
    return "-";
}


#ifdef CONFIG_FUGU_WITH_NETW
static NetGuard s_guard;
// Survives esp_restart(): magic | kNgHold (guard reboot, no MQTT connect since) | guard reboots since power-on.
static RTC_NOINIT_ATTR uint32_t s_ngRtc;
static constexpr uint32_t kNgMagic = 0x4e470000, kNgHold = 0x8000;

static uint32_t ngRtc() {
    if ((s_ngRtc & 0xffff0000) != kNgMagic) s_ngRtc = kNgMagic;
    return s_ngRtc;
}

void netGuardPrint() {
    const uint32_t r = ngRtc();
    const uint32_t ref = MQTT.refusedAgeMs();
    UART_LOG("netguard: mqtt down %lu s, re-inits %u, guard reboots %lu since power-on%s, broker refused %ld s ago",
             (unsigned long) (s_guard.downMs((uint32_t) wallClockMs()) / 1000), s_guard.reinits,
             (unsigned long) (r & 0x7fff), (r & kNgHold) ? ", reboot held" : "",
             ref == UINT32_MAX ? -1L : (long) (ref / 1000));
}

// Once a second: retry Failed/Stopped network services, re-init a disconnected MQTT client with
// growing gaps, and reboot when MQTT stays down (at most once per kRebootHoldMs without a connect).
static void netGuardTick(bool wifiUp) {
    auto &guard = s_guard;
    static uint32_t lastMs = 0;
    const auto nowMs = (uint32_t) wallClockMs();
    if (nowMs - lastMs < 1000) return;
    lastMs = nowMs;

    const auto st = MQTT.state();
    NetGuardIn in{};
    in.nowMs = nowMs;
    in.freeHeap = esp_get_free_heap_size();
    // walks every block with the heap locked: only while it can matter
    in.largest = MQTT.isConnected() ? NetGuard::kHeapUnknown
                                    : (uint32_t) heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL);
    in.wifiUp = wifiUp;
    in.mqttActive = MQTT.enabled() && MQTT.configured() && st != ServiceState::Stopped;
    in.mqttRunning = st == ServiceState::Running;
    in.mqttConnected = MQTT.isConnected();
    in.brokerRefusing = !in.mqttConnected && MQTT.refusedAgeMs() < NetGuard::kRefusedFreshMs;
    in.rebootOk = esp_timer_get_time() > 300LL * 1000000 && !flashOpActive() && !g_restartBlocked
#ifdef CONFIG_FUGU_WITH_BLE
                  && !otaBleActive()
#endif
            ;
    MQTT.reapRetired(in.rebootOk);
    const uint32_t r = ngRtc();
    in.rebootHeld = r & kNgHold;
    if (in.rebootHeld && in.mqttConnected) s_ngRtc = r & ~kNgHold;
    const uint8_t a = guard.step(in);
    if (a & NG_REBOOT) {
        s_ngRtc = kNgMagic | kNgHold | ((r + 1) & 0x7fff);
        ESP_LOGE("main", "mqtt down %lu s with heap %lu B (largest %lu, min %lu): guard reboot #%lu",
                 (unsigned long) (guard.downMs(nowMs) / 1000), (unsigned long) in.freeHeap,
                 (unsigned long) in.largest, (unsigned long) esp_get_minimum_free_heap_size(),
                 (unsigned long) (s_ngRtc & 0x7fff));
        systemRestart();
        return;
    }
    if (a & NG_RESTART_MQTT) {
        ESP_LOGW("main", "mqtt disconnected %lu s, re-init #%u (heap %lu B, largest %lu)",
                 (unsigned long) (guard.downMs(nowMs) / 1000), guard.reinits, (unsigned long) in.freeHeap,
                 (unsigned long) in.largest);
        MQTT.restart();
    }
    if (a & NG_RETRY_FAILED) g_services.startEnabledNetworkServices();
}
#endif


#ifdef CONFIG_FUGU_WITH_NETW
static bool s_wifiTorndown = false;

// Stop network services while the netif is still valid, then drop WiFi. Never from inside a telnet
// input callback: deiniting lwip there freed pbufs under the log mirror (a use-after-free).
void wifiRelease() {
    g_app.disableWifi = true;
    if (s_wifiTorndown) return;
    g_services.stopNetworkServices();
    disconnect_wifi(true);
    s_wifiTorndown = true;
}
#endif

// Per-tick WiFi + network-service work for loopNetwork_task. Handles auto-reenable timer, the
// temp-gated wifiLoop, and self-healing network services on the WiFi-up edge.
void networkLoopTick() {
#ifdef CONFIG_FUGU_WITH_NETW
    wifiScanTick(g_app.disableWifi);
    haFindTick(g_app.disableWifi);
#if CONFIG_FUGU_WITH_HA_BMS
    haScanTick();
#endif
    if (g_app.disableWifi && g_app.wifiReenableMs && !otaBleActive()
        && (int32_t) (wallClockMs() - g_app.wifiReenableMs) >= 0) {
        g_app.wifiReenableMs = 0;
        g_app.disableWifi = false;
        UART_LOG("WiFi re-enabled after timeout");
        connect_wifi_async();
    }

    // WiFi-down edge: `wifi off` only sets disableWifi (from a console/telnet/MQTT input callback);
    // the teardown runs here, once per down edge.
    if (g_app.disableWifi) {
        netGuardTick(false);
        wifiRelease();
    } else if (s_wifiTorndown) {
        s_wifiTorndown = false;
    }

    if (!g_app.disableWifi) {
        /* RF/PLL bring-up adds only ~3ms RT-loop lag (measured bench + fry/flat), well under the
         * watchdog, so connect regardless of conversion; still gate on uC temp.
         */
        bool converting = !converter.disabled() && mppt.tracker._curPower >= 10;
#if CONFIG_FUGU_WITH_PORTAL
        wifiLoop(mppt.ucTemp.lastFresh() < 80 && portalAllowsConnect());
#else
        wifiLoop(mppt.ucTemp.lastFresh() < 80);
#endif

        // self-heal: bring up enabled network services on the WiFi-up edge (they fail to start
        // at boot when WiFi isn't connected yet). _wifiConnected() has set up MDNS by now.
        static bool wifiWasUp = false;
        bool wifiUp = wifiIsConnected();
        if (wifiUp && !wifiWasUp) { g_services.startEnabledNetworkServices(); s_wifiPs = -1; } // connect reset PS to MIN
        wifiWasUp = wifiUp;
        netGuardTick(wifiUp);

        // Night = not converting for a while: drop to MAX_MODEM to cut standby battery draw. Back to
        // MIN_MODEM the instant PV power returns so daytime console/MQTT/OTA stay responsive.
        static time_ms lastActiveMs = 0;
        time_ms nowMs = wallClockMs();
        if (converting) lastActiveMs = nowMs;
        int8_t want = (nowMs - lastActiveMs > 5u * 60 * 1000) ? 1 : 0;
        if (idleProfileSuspended()) s_wifiPs = want;
        if (converter.bsyncOwnsPeriod) s_wifiPs = -1; // bsync holds WIFI_PS_NONE, re-assert after it stops
        else if (wifiUp && want != s_wifiPs) {
            s_wifiPs = want;
            wifiSetPowerSave(want);
            UART_LOG("WiFi power save: %s", want ? "MAX_MODEM (night/idle)" : "MIN_MODEM (active)");
        }
    }
#endif
}
