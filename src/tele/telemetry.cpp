#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

#include "telemetry.h"
#include "telemetry_service.h"   // transport methods (flushTask/flushQueue) are defined here

#include "scope.h"   // shared network-byte counter
#include "../adc/sampling.h"
#include "line_protocol.h"
#include "conf/store.h"

#include <WiFi.h>
#include <esp_heap_caps.h>
//#include <WiFiUdp.h>
#include <ESPmDNS.h>
#include <mdns.h>

#include <lwip/sockets.h>
#include <esp_sntp.h>
#include <optional>

//#include <Preferences.h>

#include <Arduino.h>

#include "lib/readerwriterqueue.h"

#include "conf/key-value.h"

#include "compress.h"
#include "conf/conf.h"
#include "tele_core.h"
#include "sys/idle_profile.h"
#include "net/wifi_auth.h"
#include "net/wifi_scan_list.h"
#include "net/ha_find.h"
#include "ble/improv_ble.h"
#include "console/console.h"
#include "console/logging.h"
#include "sys/heap_diag.h"
#include <esp_wifi.h>
#include <esp_timer.h>
#ifdef CONFIG_FUGU_WITH_TELE_PMINI
#include "tele_packet.h"
#include <memory>
static std::unique_ptr<TelePacketEncoder> s_packetEncoder;
static TelePacketBatch s_packetBatch;
static std::vector<std::string> s_packetPending;
static size_t s_packetHead = 0;
static uint32_t s_encodeMaxUs = 0, s_encodeCalls = 0, s_encodeMaxHeap = 0, s_encodeMaxDma = 0;
#endif

std::string teleUdpStats() {
#ifdef CONFIG_FUGU_WITH_TELE_PMINI
    if (s_encodeCalls) {
        char b[80];
        snprintf(b, sizeof b, ", pmini %u batches, max %u us, min-ever -%u B (DMA -%u)", unsigned(s_encodeCalls),
                 unsigned(s_encodeMaxUs), unsigned(s_encodeMaxHeap), unsigned(s_encodeMaxDma));
        return b;
    }
#endif
    return {};
}

void teleUdpResetPackets() {
#ifdef CONFIG_FUGU_WITH_TELE_PMINI
    if (s_encodeCalls) ESP_LOGI("tele", "pmini encode: %u batches, max %u us, lowered min-ever %u B (DMA %u)",
                               unsigned(s_encodeCalls), unsigned(s_encodeMaxUs), unsigned(s_encodeMaxHeap),
                               unsigned(s_encodeMaxDma));
    s_encodeCalls = s_encodeMaxUs = s_encodeMaxHeap = s_encodeMaxDma = 0;
    s_packetEncoder.reset();
    s_packetBatch = TelePacketBatch{};
    s_packetPending.clear(); s_packetHead = 0;
#endif
    QueuedTelePoint stale;
    while (pointsQ.try_dequeue(stale)) {}
}

static Compressor *s_teleCompressor = nullptr;   // cached compressor for the binary wire


// ssid, psk. Replaces WiFiMulti, whose fixed 100-300 ms/channel scan dwell starves a connected BLE
// link: the S3 controller then asserts in the connection-update procedure (INT_WDT reset).
static std::vector<std::pair<std::string, std::string>> s_aps;

static void addAp(const std::string &ssid, const std::string &psk) {
    for (auto &ap: s_aps)
        if (ap.first == ssid) {
            ap.second = psk;
            return;
        }
    s_aps.emplace_back(ssid, psk);
}

// Scan at the driver's default dwell (coexistence-safe), join the strongest configured AP.
static wl_status_t wifiRun() {
    if (WiFi.status() == WL_CONNECTED || improvProvisioning()) return WiFi.status();
    // The core counts NO_AP_FOUND as reconnectable and would retry the lost AP forever; a
    // connecting station refuses scans, so we would never roam. Reconnects are ours (stick).
    WiFi.setAutoReconnect(false);
    WiFi.disconnect();
    WiFi.setScanActiveMinTime(0);
    const int n = WiFi.scanNetworks(false, false, false, 0);
    int best = -1, bestAp = -1;
    for (int i = 0; i < n; ++i)
        for (size_t k = 0; k < s_aps.size(); ++k)
            if (s_aps[k].first == WiFi.SSID(i).c_str() && (best < 0 || WiFi.RSSI(i) > WiFi.RSSI(best))) {
                best = i;
                bestAp = (int) k;
            }
    if (best < 0) {
        WiFi.scanDelete();
        return WL_NO_SSID_AVAIL;
    }
    const auto &ap = s_aps[bestAp];
    WiFi.begin(ap.first.c_str(), ap.second.empty() ? nullptr : ap.second.c_str(), WiFi.channel(best),
               WiFi.BSSID(best));
    WiFi.scanDelete();
    return (wl_status_t) WiFi.waitForConnectResult(5000);
}
extern bool noSsid;

void wifiPrintStatus() {
    char ssid[33];
    if (WiFi.isConnected()) {
        wifiSsidPrintable(ssid, WiFi.SSID().c_str());
        UART_LOG("wifi: connected rssi=%d ip=%s ssid=%s", (int) WiFi.RSSI(), WiFi.localIP().toString().c_str(), ssid);
    } else if (noSsid) UART_LOG("wifi: not connected, no network stored");
    else {
        String s = WiFi.SSID();
        wifiSsidPrintable(ssid, s.isEmpty() && !s_aps.empty() ? s_aps.front().first.c_str() : s.c_str());
        UART_LOG("wifi: not connected, trying ssid=%s", ssid);
    }
}

// `wifi scan`: async on loopNetwork_task, which also runs wait_for_wifi(); wifiLoop skips connecting meanwhile
namespace {
struct WifiAp {
    int8_t rssi;
    uint8_t auth;
    char ssid[33];
};
struct WifiScan {
    std::string line;
    int64_t t0Us;
    bool held, autoRe; // a station not connected: reconnects paused, auto-reconnect state to restore
    uint8_t n = 0, out = 0; // result lines, printed
    int64_t waitUs = 0; // consolePace()
    WifiAp *ap = nullptr; // the result, printed a few lines per tick
};
}
static WifiScan *s_wscan = nullptr;
static constexpr int64_t kWifiScanTimeoutUs = 10000000;
static constexpr uint8_t kWifiScanMax = 20;

bool wifiScanBusy() { return s_wscan; }

static void wifiScanRelease() {
    if (WiFi.scanComplete() == WIFI_SCAN_RUNNING) esp_wifi_scan_stop();
    WiFi.scanDelete();
    if (s_wscan->held) {
        s_wscan->held = false;
        WiFi.setAutoReconnect(s_wscan->autoRe);
        wifi_retry_now();
    }
}

static void wifiScanEnd() {
    wifiScanRelease();
    delete[] s_wscan->ap;
    delete s_wscan;
    s_wscan = nullptr;
}

const char *wifiScanStart(const char *line) {
    if (s_wscan) return "busy";
    auto *sc = new(std::nothrow) WifiScan{line, esp_timer_get_time(), !WiFi.isConnected(), false};
    if (!sc) return "out of memory";
    s_wscan = sc;
    if (sc->held) { // a connecting station refuses scans
        sc->autoRe = WiFi.getAutoReconnect();
        WiFi.setAutoReconnect(false);
        if (WiFi.getMode() & WIFI_MODE_STA) disconnect_wifi(false);
    }
    WiFi.setScanActiveMinTime(0);
    if (WiFi.scanNetworks(true, false, false, 0) != WIFI_SCAN_RUNNING) {
        wifiScanEnd();
        return "scan failed";
    }
    return nullptr;
}

void wifiScanCancel() {
    if (s_wscan) wifiScanEnd();
}

void wifiScanTick(bool wifiOff) {
    if (!s_wscan) return;
    auto *sc = s_wscan;
    if (!sc->ap) {
        const int n = WiFi.scanComplete();
        const bool late = esp_timer_get_time() - sc->t0Us > kWifiScanTimeoutUs;
        if (n == WIFI_SCAN_RUNNING && !late && !wifiOff) return;
        const char *why = wifiOff ? "wifi off" : n == WIFI_SCAN_RUNNING ? "timeout" : n < 0 ? "scan failed" : nullptr;
        uint8_t idx[kWifiScanMax], k = 0;
        auto rec = [](int i) { return (const wifi_ap_record_t *) WiFi.getScanInfoByIndex(i); };
        if (!why) k = wifiScanPick(n, [&](int i) { return (const char *) rec(i)->ssid; },
                                   [&](int i) { return (int) rec(i)->rssi; }, idx, kWifiScanMax);
        if (!why && !(sc->ap = new(std::nothrow) WifiAp[k ? k : 1])) why = "out of memory";
        if (why) {
            UART_LOG("wifi scan: %s", why);
            consoleFlush();
            logCmdResult(false, sc->line.c_str(), sc->t0Us);
            wifiScanEnd();
            return;
        }
        for (uint8_t i = 0; i < k; ++i) {
            const auto *r = rec(idx[i]);
            sc->ap[i].rssi = r->rssi;
            sc->ap[i].auth = (uint8_t) r->authmode;
            wifiSsidPrintable(sc->ap[i].ssid, (const char *) r->ssid);
        }
        sc->n = k;
        wifiScanRelease(); // the copy is printed over the next ticks
    }
    const bool done = consolePrintPaced(sc->out, sc->n, 72, sc->waitUs, [sc](uint8_t i) {
        UART_LOG("wifi scan: %d %s %s", (int) sc->ap[i].rssi, wifiAuthName((wifi_auth_mode_t) sc->ap[i].auth),
                 sc->ap[i].ssid);
    });
    if (done) UART_LOG("wifi scan: %u networks", (unsigned) sc->n);
    consoleFlush();
    if (!done) return;
    logCmdResult(true, sc->line.c_str(), sc->t0Us);
    wifiScanEnd();
}

// BSD socket, not AsyncUDP: its writeTo() calls udp_new() off the tcpip thread
static int s_udpSock = -1;

static size_t udpSend(const void *d, size_t n, const IPAddress &host, uint16_t port) {
    if (s_udpSock < 0 && (s_udpSock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP)) < 0) return 0;
    sockaddr_in a{};
    a.sin_family = AF_INET;
    a.sin_port = htons(port);
    a.sin_addr.s_addr = (uint32_t) host;
    int r = sendto(s_udpSock, d, n, 0, (sockaddr *) &a, sizeof a);
    return r > 0 ? r : 0;
}

bool noSsid = true;
static bool sntpSynced = false;   // SNTP ran to completion; separate from timeSynced, which a
                                  // BLE `set-time` can also set (must not suppress NTP)

// Grace period to keep retrying the AP we lost before roaming to another configured network
// (the router might just be rebooting). 0 disables. Set via wifi.conf::switch_delay (seconds).
static uint32_t wifiSwitchDelayMs = 30 * 1000;

IPAddress ha_host{};

extern KeyValueStorage nvs;

void wifi_load_conf() {
    ConfFile wifiConf{"/littlefs/conf/wifi.conf"};

    auto starts_with = [](const std::string &s, const std::string &t) { return s.substr(0, t.length()) == t; };
    auto ends_with = [](const std::string &s, const std::string &t) { return s.substr(s.length() - t.length()) == t; };

    noSsid = true;

    wifiSwitchDelayMs = (uint32_t) wifiConf.getLong("switch_delay", 30) * 1000;

    nvs.open();
    auto ssid_def = nvs.readString("wifi_ssid", "");
    auto psk_def = nvs.readString("wifi_psk", "");
    nvs.close();
    if (!ssid_def.empty()) {
        addAp(ssid_def, psk_def);
        noSsid = false;
    }

    for (const auto &k: wifiConf.keys()) {
        if (starts_with(k, "ssid") && !ends_with(k, "_psk")) {
            auto ssid = wifiConf.getString(k); // keep the string alive; .c_str() on the temp dangled
            auto psk = wifiConf.c(k + "_psk", "");
            if (ssid == ssid_def and psk == psk_def) continue;
            addAp(ssid, psk ? psk : "");
            ESP_LOGI("tele", "Add WiFi SSID %s (psk %s)", ssid.c_str(), psk && *psk ? "***" : "<none>");
            noSsid = false;
        }
    }
}

// The key is a sanitized label — the loader above reads the SSID from the VALUE, so '='/spaces
// in an SSID can't corrupt the key=value format. '#' starts a comment in the conf parser and is
// unstorable (no escaping): reject instead of persisting a truncated credential. Overwrites an
// existing entry (psk update). Two single-pair add() calls: a 2-pair KVList literal with runtime
// values miscompiles on xtensa 14.2 (throws length_error).
bool add_ap(const std::string &ssid, const std::string &psk) {
    auto confPath = "/littlefs/conf/wifi.conf";
    if (ssid.empty() || ssid.find('#') != std::string::npos || psk.find('#') != std::string::npos ||
        trim(ssid) != ssid || trim(psk) != psk) {
        ESP_LOGE("tele", "ssid/psk with '#' or leading/trailing whitespace cannot be stored");
        return false;
    }
    std::string label = "ssid_";
    for (char c: ssid) label += (char) (isalnum((unsigned char) c) ? c : '_');
    ConfFile wifiConf{confPath, true};
    // different SSIDs can sanitize to the same label; suffix instead of silently clobbering
    auto base = label;
    for (int i = 2; !wifiConf.getString(label, ssid).empty() &&
                    wifiConf.getString(label, ssid) != ssid && i < 10; ++i)
        label = base + std::to_string(i);
    const bool known = wifiConf.getString(label, "") == ssid;
    // psk first: if the second write fails, an orphan _psk key is ignored by the loader,
    // while an orphan ssid key would be joined as an open network
    if (!wifiConf.add({{label + "_psk", psk}}, true) ||
        !wifiConf.add({{label, ssid}}, true)) {
        ESP_LOGE("tele", "failed to write %s", confPath);
        return false;
    }
    addAp(ssid, psk);
    ESP_LOGI("tele", "%s Wifi AP %s in %s", known ? "Updated" : "Added", ssid.c_str(), confPath);
    noSsid = false;
    return true;
}

void connect_wifi_async() {
    sntpSynced = false;   // force a fresh NTP sync after (re)connect; clock stays valid
    if (noSsid) wifi_load_conf();
    if (!noSsid) {
        NetworkManager::setHostname(getHostname().c_str());
        WiFi.mode(WiFi.getMode() & WIFI_MODE_AP ? WIFI_AP_STA : WIFI_STA); // keep a setup AP
        WiFi.setSleep(WIFI_PS_MIN_MODEM); // modem-sleep between DTIM beacons; cuts RF idle power/heat, keeps console+MQTT latency low
    }
}

void disconnect_wifi(bool off) {
    haFindMdnsEnd();
    MDNS.end(); // unregister netif hooks + leave the mcast group while the netif is still valid
    WiFi.disconnect(off);
}


static bool timeSyncAsync(const char *ntpServer1, const char *ntpServer2 = nullptr,
                   const char *ntpServer3 = nullptr) {
    static std::optional<unsigned long> tSyncStarted;

    // A warm reboot can retain a plausible but incorrect epoch. Read the one-shot
    // SNTP completion before checking Wi-Fi so a reply just before a link drop counts.
    if (tSyncStarted && esp_sntp_get_sync_status() == SNTP_SYNC_STATUS_COMPLETED) {
        struct tm timeinfo;
        time_t nowSecs = time(nullptr);
        if (nowSecs <= 1000000000L) {
            tSyncStarted.reset();
            return false;
        }
        gmtime_r(&nowSecs, &timeinfo);
        ESP_LOGI("tele", "Time synced! %s UTC", asctime(&timeinfo));
        tSyncStarted.reset();
        return true;
    }
    if (!WiFi.isConnected()) {
        tSyncStarted.reset(); // don't let a link drop age into a bogus timeout
        return false;
    }

    if (!tSyncStarted) {
        ESP_LOGI("tele", "Starting time sync");
        tSyncStarted = millis();
        // not configTzTime(): without CONFIG_LWIP_TCPIP_CORE_LOCKING it runs lwIP's sntp (udp pcb,
        // sys_timeout list) on this task, racing the tcpip thread; esp_sntp_* post to that thread
        esp_sntp_stop();
        esp_sntp_setoperatingmode(ESP_SNTP_OPMODE_POLL);
        esp_sntp_setservername(0, ntpServer1);
        esp_sntp_setservername(1, ntpServer2);
        esp_sntp_setservername(2, ntpServer3);
        esp_sntp_set_sync_status(SNTP_SYNC_STATUS_RESET);
        esp_sntp_init();
    } else if ((millis() - *tSyncStarted) > (20 * 1000)) {
        ESP_LOGW("tele", "Timeout syncing time! (%s)", ntpServer1);
        tSyncStarted.reset();
    }
    return false;
}


static uint8_t s_mdnsGen; // MDNS.begin count, skips 0

bool mdnsOn() {
    char hn[MDNS_NAME_BUF_LEN];
    return mdns_hostname_get(hn) != ESP_ERR_INVALID_STATE;
}

void mdnsKeepService(uint8_t &gen, const char *svc, uint16_t port) {
    if (gen == s_mdnsGen || !mdnsOn()) return;
    gen = s_mdnsGen;
    if (mdns_service_add(nullptr, svc, "_tcp", port, nullptr, 0) != ESP_OK)
        ESP_LOGW("tele", "mDNS %s add failed", svc);
}

void mdnsDropService(uint8_t &gen, const char *svc) {
    if (gen && gen == s_mdnsGen) mdns_service_remove(svc, "_tcp");
    gen = 0;
}

static void _wifiConnected() {
    if (!WiFi.isConnected()) return;

    String hostname = String(getHostname().c_str());

    haFindMdnsEnd();
    MDNS.end();
    if (!ConfFile{"/littlefs/conf/wifi.conf", true}.getByte("mdns", 1)) {
        ESP_LOGI("tele", "mDNS off (wifi.conf mdns=0)");
        return;
    }
    if (!MDNS.begin(hostname.c_str())) {
        // abc.local
        ESP_LOGE("tele", "Error setting up MDNS responder!");
    } else {
        ESP_LOGI("tele", "Set hostname %s", hostname.c_str());
        if (++s_mdnsGen == 0) s_mdnsGen = 1;
    }

    MDNS.setInstanceName(hostname);

    ha_host = MDNS.queryHost("homeassistant.local");
    ESP_LOGI("tele", "%s resolved to %s", "homeassistant.local", ha_host.toString().c_str());

    // telnet / ftp / scope are now started by the ServiceManager (self-heals on the WiFi-up edge,
    // see loopNetwork_task). Their onStart() relies on the MDNS setup above being done first.
}

void wifiLoop(bool connect) {
    //static bool initialized = false;
    if (noSsid) return;

    if (connect && !s_wscan && !WiFi.isConnected()) {
        wait_for_wifi();
    }

    if (unlikely(!sntpSynced)) {
        if (timeSyncAsync("pool.ntp.org", "time.nis.gov")) {
            sntpSynced = true;
            timeSynced = true;
        }
    }

    //if (unlikely(!initialized) && WiFi.isConnected()) {
    //    initialized = true;
    //    _wifiConnected();
    // }
}

static unsigned long lastTimeout = 0;

void wifi_retry_now() { lastTimeout = 0; }

bool wait_for_wifi() {
    static unsigned long disconnectedSince = 0;
    static std::string prevSsid;

    if (noSsid) return false;

    if (!disconnectedSince) disconnectedSince = millis();

    // While the AP we last held may just be rebooting, keep retrying that same network (via the
    // station's stored config) instead of roaming to another configured AP. wifiRun() rescans
    // and picks the strongest visible AP, so only fall back to it once switch_delay has elapsed.
    bool stick = wifiSwitchDelayMs and !prevSsid.empty()
                 and (millis() - disconnectedSince < wifiSwitchDelayMs);

    // 30 s backoff after a failed attempt before rescanning/roaming - but while sticking, skip it so
    // we keep retrying the lost AP and re-acquire it the moment it finishes rebooting.
    if (lastTimeout and !stick and (micros() - lastTimeout < 30 * 1000 * 1000)) return false;

    ESP_LOGI("tele", "Connecting WiFi...");
    auto t_start = millis();
    if (stick) WiFi.reconnect();
    while ((stick ? WiFi.status() : wifiRun()) != WL_CONNECTED) {
        delay(50);
        if (millis() - t_start > 6000) {
            ESP_LOGW("tele", "WiFi connection timeout");
            if (!stick) lastTimeout = micros();
            return false;
        }
    }

    disconnectedSince = 0;
    prevSsid = WiFi.SSID().c_str();
    ESP_LOGI("tele", "Connected to WiFi %s, RSSI %d IP %s", prevSsid.c_str(), (int) WiFi.RSSI(),
             WiFi.localIP().toString().c_str());

    _wifiConnected();

    return true;
}

static void udpFlushString(const IPAddress &host, uint16_t port, String &msg) {
    if (msg.length() > CONFIG_TCP_MSS) {
        ESP_LOGW("tele", "Payload len %d > TCP_MSS: %s", msg.length(), msg.substring(0, 200).c_str());
        msg.clear();
        return;
    }

    bytesSent.fetch_add((uint32_t) udpSend(msg.c_str(), msg.length(), host, port), std::memory_order_relaxed);

    msg.clear();
}

// Cache the UDP wire's compressor at service start (after teleLoadWireConf). The binary
// wire is always tamp-compressed; on text the compressor stays null.
void teleUdpLoadCompressor() {
#ifdef CONFIG_FUGU_WITH_TELE_BINARY
    s_teleCompressor = g_teleBinary ? &compressorByName("tamp") : nullptr;
#ifdef CONFIG_FUGU_WITH_TELE_PMINI
    if (g_teleBinary && telePminiConfigured()) {
        s_packetEncoder.reset(new (std::nothrow) TelePacketEncoder());
        if (!s_packetEncoder) ESP_LOGW("tele", "pmini unavailable: allocation failed, using tamp");
    }
#endif
#endif
}

// Compress one batch of concatenated (already length-prefixed) wire frames, tag
// it with the compressor id, and send as one self-contained UDP datagram.
static void sendBinaryBatch(const IPAddress &dst, uint16_t port, Compressor &comp, std::string &raw) {
    if (raw.empty()) return;
    std::string out(1, (char) comp.id());    // 1-byte tag so the receiver picks the decompressor
    bool ok;
    {
        HeapRtcScope rtc;
        ok = comp.packet((const uint8_t *) raw.data(), raw.size(), out);
    }
    if (ok) {
        if (out.size() > CONFIG_TCP_MSS)
            ESP_LOGW("tele", "binary datagram %u B > MSS (raw %u)", (unsigned) out.size(), (unsigned) raw.size());
        bytesSent.fetch_add((uint32_t) udpSend(out.data(), out.size(), dst, port), std::memory_order_relaxed);
    }
    raw.clear();
}

// TelemetryService transport lives here (where the queue/UDP/compressor statics are file-local);
// the header stays free of socket/compress includes. Producers stay decoupled: they only call
// the free telemetryAddPoint() above.

// Drains/compresses/sends the point queue on its own core-0 task, so compression (tens of ms with
// tamp) never stalls production. SPSC: producer = onTick thread, consumer = this task.
void TelemetryService::flushTask(void *arg) {
    auto *self = static_cast<TelemetryService *>(arg);
    while (!self->_stop) {
        self->flushQueue(mppt.tele.influxdbHost);
        vTaskDelay(pdMS_TO_TICKS(20));
    }
    self->_parked = true;   // holds nothing here; onStop deletes the task
    for (;;) vTaskSuspend(nullptr);
}

// Sends AT MOST ONE datagram per call, and ONLY when the batch is full (~MSS). flushTask calls
// this at a fixed cadence, so full datagrams leave one-at-a-time rather than bursting — back-to-
// back UDP sends drop more, especially across NAT. A partially-filled batch waits for more points,
// unless points are sparse (teleSparse): then it leaves at once.
void TelemetryService::flushQueue(const IPAddress &addr) {
    if (noSsid) return;
    constexpr auto port = 8086;
#ifdef CONFIG_FUGU_WITH_TELE_PMINI
    if (g_teleBinary && s_packetEncoder) {
        const auto sendOne = [&]() {
            if (s_packetHead < s_packetPending.size()) {
                const auto &p = s_packetPending[s_packetHead++];
                const auto sent = udpSend(p.data(), p.size(), addr, port);
                bytesSent.fetch_add((uint32_t) sent, std::memory_order_relaxed);
                if (sent != p.size()) ESP_LOGW("tele", "UDP telemetry send failed: dropped %u bytes", unsigned(p.size() - sent));
                if (s_packetHead == s_packetPending.size()) { s_packetPending.clear(); s_packetHead = 0; }
            }
        };
        if (!s_packetPending.empty()) { sendOne(); return; }
        const uint64_t now = uint64_t(esp_timer_get_time()) / 1000;
        const auto pack = [&]() {
            if (!s_packetBatch.raw.empty()) {
                // how far this pack lowered min-ever free (internal, DMA); 0 = no new low.
                // Not heap_caps_monitor_*: it allocates per call and asserts when that fails.
                const size_t lowBefore = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
                const size_t dmaBefore = heap_caps_get_minimum_free_size(MALLOC_CAP_DMA);
                const auto started = esp_timer_get_time();
                bool ok;
                {
                    HeapRtcScope rtc;
                    ok = s_packetEncoder->pack(s_packetBatch.raw, CONFIG_TCP_MSS, s_packetPending);
                }
                const auto elapsed = uint32_t(esp_timer_get_time() - started);
                const size_t low = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
                const size_t dmaLow = heap_caps_get_minimum_free_size(MALLOC_CAP_DMA);
                s_encodeMaxHeap += uint32_t(lowBefore - low);
                s_encodeMaxDma += uint32_t(dmaBefore - dmaLow);
                ++s_encodeCalls;
                if (elapsed > s_encodeMaxUs) s_encodeMaxUs = elapsed;
                if (!ok) ESP_LOGW("tele", "pmini batch encode failed, dropped %u bytes", unsigned(s_packetBatch.raw.size()));
            }
            s_packetBatch.clear();
        };
        try {
            // Deadline checked even when no new point arrives. Do not renew it per sample.
            if (s_packetBatch.due(now)) { pack(); sendOne(); return; }
            QueuedTelePoint queued;
            while (pointsQ.try_dequeue(queued)) {
                const auto &point = queued.wire;
                if (!s_packetBatch.fits(point.size())) {
                    pack();
                    if (!s_packetBatch.append(point, queued.producedMs)) ESP_LOGW("tele", "oversize telemetry point dropped");
                    sendOne(); return;
                }
                s_packetBatch.append(point, queued.producedMs);
                if (s_packetBatch.due(now)) { pack(); sendOne(); return; }
            }
            if (teleSparse() || s_packetBatch.due(now)) { pack(); sendOne(); }
        } catch (const std::bad_alloc &) {
            s_packetBatch.clear(); s_packetPending.clear(); s_packetHead = 0;
            ESP_LOGW("tele", "pmini batch OOM, dropped pending telemetry");
        }
        return;
    }
#endif
    if (g_teleBinary && s_teleCompressor) {
        Compressor &comp = *s_teleCompressor;
        const size_t cap = comp.maxBatchRaw(CONFIG_TCP_MSS);
        static std::string batch;
        QueuedTelePoint queued;
        try {
            if (batch.capacity() < cap) batch.reserve(cap); // once: growing by doubling held up to 2x cap
            while (pointsQ.try_dequeue(queued)) {
                const auto &frame = queued.wire;
                if (!batch.empty() && batch.size() + frame.size() > cap) {  // batch full -> send, carry frame over
                    sendBinaryBatch(addr, port, comp, batch);                // one full datagram per call
                    batch += frame;                                         // keeps the reserved buffer
                    return;
                }
                batch += frame;
            }
            if (teleSparse()) sendBinaryBatch(addr, port, comp, batch);
        } catch (const std::bad_alloc &) {
            // Heap exhausted (fragmentation during a WiFi flap). Telemetry is non-critical: drop the
            // batch and free its buffer rather than let the throw escape the task and panic the device.
            std::string().swap(batch);
            ESP_LOGW("tele", "flushQueue OOM, dropped batch");
        }
    } else {
        constexpr size_t MTU = CONFIG_TCP_MSS;
        static String msg;
        QueuedTelePoint queued;
        while (pointsQ.try_dequeue(queued)) {
            const auto &lp = queued.wire;
            if (msg.length() && msg.length() + lp.length() + 1 > MTU) {  // full -> send, carry line over
                udpFlushString(addr, port, msg);
                msg = String(lp.c_str()); msg += '\n';
                return;
            }
            msg += lp.c_str(); msg += '\n';
        }
        if (msg.length() && teleSparse()) udpFlushString(addr, port, msg);
    }
}


extern VIinVout<const Sensor *> sensors;

void dcdcDataChanged(const ADC_Sampler &dcdc, const Sensor &sensor) {
    if (timeSynced && sensor.params.rawTelemetry && *sensor.params.teleName && WiFi.isConnected()) {
        auto point = makeTelePoint("mppt");
        point.addTag("device", getHostname().c_str());
        point.addField(sensor.params.teleName, sensor.last, 3);
        point.setTimeMs();
        telemetryAddPoint(point, 600);
    }
}
