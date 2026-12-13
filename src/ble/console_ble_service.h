#pragma once

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif


// BleConsoleService: BLE (NimBLE NUS) serial console, the fallback transport when Wi-Fi is down.
// Compiled only with -DCONFIG_FUGU_WITH_BLE; otherwise this header is empty. Disabled by default so the BLE
// radio only comes up on boards that opt in via ble.conf. No Wi-Fi precondition.

#ifdef CONFIG_FUGU_WITH_BLE

#include <algorithm>

#include "service.h"
#include "console_ble.h"
#include "bms_ble.h"
#include "tele/tele_ble.h"
#include "util.h"
#include "sys/qemu.h"
#ifdef CONFIG_FUGU_WITH_NETW
#include "tele/telemetry.h"
#else
#include "conf/key-value.h"
extern KeyValueStorage nvs;
#endif

class BleConsoleService : public Service {
public:
    BleConsoleService() : Service("ble", "/littlefs/conf/ble.conf", /*requiresNetwork*/ false,
                                  /*enabledDefault*/ false) { // it exposes the console, default off
    }

    std::string statusDetail() const override {
        if (bleConsoleReleased()) return "released until restart";
        if (!bleConsoleConnected()) return "";
        return teleBleStreaming() ? "connected, tele stream" : "connected";
    }

protected:
    ServiceState liveState() const override {
        return bleConsoleReleased() ? ServiceState::Stopped : Service::liveState();
    }

    bool onStart() override {
        if (runningInQemu() || bleConsoleReleased()) return false; // no controller model / freed until reboot
        ConfFile c{"/littlefs/conf/ble.conf", /*no_warn_if_not_open*/ true};
#ifdef CONFIG_FUGU_WITH_NETW
        std::string hn = getHostname();
#else
        nvs.open();
        std::string hn = nvs.readString("hostname", "fugu");
        nvs.close();
#endif
        const long pk = c.has("ble_passkey") ? c.getLong("ble_passkey", 0) : -1;
        bleConsoleBegin(        hn.starts_with("fugu-") ? hn : ("fugu-" + hn),
                        c.getString("ble_security", "justworks"),
                        pk < 0 || pk > 999999 ? UINT32_MAX : (uint32_t) pk,
                        (uint32_t) std::max(c.getLong("pair_window_s", 300), 0L));
        return true;
    }

    // Free the tele stream synchronously: bleConsoleEnd()'s disconnect only *requests* the stop,
    // and a stopped service never ticks again to consume it (runs on the net loop, so it's safe).
    void onStop() override { teleBleSetStreaming(false); bleConsoleEnd(); }
    void onTick() override {
        const time_ms now = wallClockMs();
        bleConsoleLoop(now);
        bmsBleScanReport(now);
    }
};

inline BleConsoleService bleConsoleService;

#endif // CONFIG_FUGU_WITH_BLE
