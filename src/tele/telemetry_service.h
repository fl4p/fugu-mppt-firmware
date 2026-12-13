#pragma once

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif


// TelemetryService: governs the core-0 InfluxDB point flush over UDP (connectionless, so onStart
// only needs Wi-Fi up). Touches the `mppt` global (defined in main.cpp).

#include <WiFi.h>

#include "../service.h"
#include "control/mppt.h"
#include "telemetry.h"
#include "tele_core.h"
#include "sys/heap_diag.h"
#include <atomic>

void teleUdpResetPackets();
std::string teleUdpStats();     // telemetry.cpp: pmini encode stats since start, "" without pmini
void teleUdpLoadCompressor();  // telemetry.cpp: cache the UDP wire's compressor

extern MpptController mppt;

class TelemetryService : public Service {
public:
    TelemetryService() : Service("tele", "/littlefs/conf/tele.conf", /*requiresNetwork*/ true, false) {}

    // The UDP target it flushes points to, once a host is configured/resolved.
    std::string statusDetail() const override {
        const auto &host = mppt.tele.influxdbHost;
        return (host ? std::string("→ ") + host.toString().c_str() : std::string()) + teleUdpStats();
    }

protected:
    bool onStart() override {
        if (!WiFi.isConnected()) return false;          // UDP is connectionless, nothing to open
        onStop();                                        // a failed tick leaves flushTask alive
        if (_flushTask) return false;                    // old task still busy, parks later
        mppt.tele = TeleConf{ConfFile{"/littlefs/conf/tele.conf"}};
        teleLoadWireConf();                              // pick text|binary from tele.conf (binary wire = tamp)
        teleUdpLoadCompressor();
        // A restarted service sends from a new UDP source port -> the proxy starts a fresh
        // symbol table; burst the full table so it isn't blind until the 120 s heartbeat.
        // (g_symtab is shared: the burst also lands on a concurrent BLE stream — harmless,
        // the decoder tolerates repeated tables; costs it a few hundred bytes.)
#ifdef CONFIG_FUGU_WITH_TELE_BINARY
        g_symtab.forceResend();
#endif
        if (xTaskCreatePinnedToCore(flushTask, "teleflush", 4096, this, 1, &_flushTask, 0) != pdPASS) {
            _flushTask = nullptr;
            return false;
        }
        g_teleUdpActive = true;
        return true;
    }
    void onStop() override {                            // delete the task -> frees CPU + its stack
        g_teleUdpActive = false;
        if (_flushTask) {
            // Delete it only parked between flushes: mid-send lwIP may still use its stack, and
            // mid-encode its heap leaks. A task stuck past ~1 s is kept; the next start deletes it.
            _stop = true;
            for (int i = 0; i < 50 && !_parked; ++i) vTaskDelay(pdMS_TO_TICKS(20));
            if (!_parked) {
                ESP_LOGW("tele", "flush task busy, kept until it parks");
                return;
            }
            vTaskDelete(_flushTask);
            _flushTask = nullptr;
            _stop = _parked = false;
        }
        teleUdpResetPackets();
    }
    void onTick() override {
        mppt.telemetry();   // produce only; flushTask does the compress+send
    }

private:
    // Transport: the core-0 task loop and the per-tick batch+send. Defined in telemetry.cpp,
    // where the point queue / UDP socket / compressor statics live (the header stays lean).
    [[noreturn]] static void flushTask(void *arg);
    void flushQueue(const IPAddress &addr);

    TaskHandle_t _flushTask = nullptr;
    std::atomic<bool> _stop{false}, _parked{false};
};

inline TelemetryService telemetryService;
