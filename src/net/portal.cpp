#include "portal.h"

#include <WiFi.h>
#include <lwip/sockets.h>
#include <fcntl.h>
#include <unistd.h>
#include <freertos/FreeRTOS.h>
#include <esp_heap_caps.h>
#include <algorithm>
#include <cstring>

#include "dns_captive.h"
#include "http_conf.h"
#include "app_state.h"
#include "ble/console_ble.h"
#include "ble/bms_ble.h"
#include "conf/setup_code.h"
#include "console/console.h"
#include "console/logging.h"
#include "tele/telemetry.h"

#if !CONFIG_ESP_WIFI_SOFTAP_SUPPORT
#error "CONFIG_FUGU_WITH_PORTAL needs SoftAP: delete the build's sdkconfig so sdkconfig.d/portal applies"
#endif

extern const uint8_t portal_page_start[] asm("_binary_setup_html_gz_start");
extern const uint8_t portal_page_end[] asm("_binary_setup_html_gz_end");
extern bool noSsid;

static const char *TAG = "portal";
static constexpr uint32_t RING = 4096; // log kept for /log resumes, power of two
static constexpr uint32_t IDLE_MS = 120000, BUSY_MS = 30000;
static constexpr unsigned HEAP_AP = 24 * 1024; // AP start takes ~16 KB at its peak, ~10 KB after

static char *s_ring;
static uint32_t s_head;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;
static HttpConfServer s_srv;
static HttpPortal s_hooks;
static char s_home[24];
static int s_dns = -1;
static uint32_t s_ip, s_mask, s_downSince, s_lastUse, s_lastTry, s_retry = 10000;
static uint32_t s_bleTry;
static bool s_ap, s_forced, s_off, s_session, s_join;

static unsigned heapFree() { return heap_caps_get_free_size(MALLOC_CAP_INTERNAL); }

// BLE stays off until the next restart; never with a BLE client connected (it would be cut off)
static bool releaseBle(const char *why) {
    const unsigned h = heapFree();
    if (bleConsoleReleased() || bleConsoleConnected() || bmsBleFeeding() || !bleConsoleRelease()) return false;
    ESP_LOGI(TAG, "BLE released (%s), free heap %u -> %u", why, h, heapFree());
    return true;
}

// log callback: any core-0 task, on its stack
static void logSink(const char *s, uint16_t n) {
    taskENTER_CRITICAL(&s_mux);
    if (s_ring) {
        if (n > RING) s += n - RING, s_head += n - RING, n = RING;
        const uint32_t i = s_head & (RING - 1), a = n < RING - i ? n : RING - i;
        memcpy(s_ring + i, s, a);
        memcpy(s_ring, s + a, n - a);
        s_head += n;
    }
    taskEXIT_CRITICAL(&s_mux);
}

static size_t logRead(uint32_t &off, char *dst, size_t max) {
    taskENTER_CRITICAL(&s_mux);
    const uint32_t h = s_head;
    if (off == UINT32_MAX || (int32_t) (off - h) > 0) off = h;
    if (h - off > RING) off = h - RING;
    size_t n = 0;
    if (dst && s_ring) {
        n = h - off < max ? h - off : max;
        const uint32_t i = off & (RING - 1), a = n < RING - i ? n : RING - i;
        memcpy(dst, s_ring + i, a);
        memcpy(dst + a, s_ring, n - a);
        off += n;
    }
    taskEXIT_CRITICAL(&s_mux);
    return n;
}

static void session(bool on) {
    if (s_session == on) return;
    s_session = on;
    nvsSetU32("portal_ses", on);
}

static void onCmd(const char *line, size_t n) {
    session(true); // reopen the AP after the wizard's restart
    s_lastUse = millis();
    consoleDispatchAsync(line, n, nullptr);
}

// captive DNS: every A query is answered with the AP address, other types with no answer
static void dnsTick() {
    uint8_t b[512];
    for (int k = 0; k < 4; ++k) {
        sockaddr_in from;
        socklen_t fl = sizeof from;
        const int n = recvfrom(s_dns, b, sizeof b, 0, (sockaddr *) &from, &fl);
        if (n < 12) return;
        if ((from.sin_addr.s_addr ^ s_ip) & s_mask) continue; // not from the AP's subnet
        if (const int r = dnsCaptiveReply(b, n, sizeof b, s_ip)) sendto(s_dns, b, r, 0, (sockaddr *) &from, fl);
    }
}

// clear: end the wizard session too (else the AP reopens after a restart)
static void apStop(bool clear) {
    removeLogCallback(logSink);
    s_srv.end();
    if (s_dns >= 0) close(s_dns);
    s_dns = -1;
    taskENTER_CRITICAL(&s_mux);
    char *r = s_ring;
    s_ring = nullptr;
    taskEXIT_CRITICAL(&s_mux);
    free(r);
    if (WiFi.getMode() & WIFI_MODE_AP) WiFi.softAPdisconnect(true);
    if (s_ap) ESP_LOGI(TAG, "AP off");
    s_ap = s_join = false;
    if (clear) session(false);
}

static bool apStart() {
    uint32_t code;
    WiFi.enableAP(true); // RF on: a new setup code needs the true RNG
    if (!setupCode(code, true)) return apStop(false), false;
    char pass[11];
    snprintf(pass, sizeof pass, "fugu%06lu", (unsigned long) code);
    std::string ssid = getHostname();
    if (ssid.rfind("fugu", 0)) ssid = "fugu-" + ssid;
    ssid.resize(std::min<size_t>(ssid.size(), 32));
    const bool ok = WiFi.softAP(ssid.c_str(), pass, 1, 0, 3);
    const IPAddress ip = WiFi.softAPIP();
    s_ip = (uint32_t) ip;
    s_mask = (uint32_t) WiFi.softAPSubnetMask();
    if (!ok || !s_ip) {
        ESP_LOGE(TAG, "softAP failed");
        return apStop(false), false;
    }
    snprintf(s_home, sizeof s_home, "http://%s/", ip.toString().c_str());
    char *r = (char *) malloc(RING);
    taskENTER_CRITICAL(&s_mux);
    s_ring = r;
    s_head = 0; // offsets restart with each AP: older ones read as "now"
    taskEXIT_CRITICAL(&s_mux);
    s_hooks = {portal_page_start, (uint32_t) (portal_page_end - portal_page_start), s_home, onCmd, logRead};
    s_srv.maxConn = 3;
    s_srv.peerMask = s_mask;
    s_srv.portal(&s_hooks);
    sockaddr_in a = {};
    a.sin_family = AF_INET;
    a.sin_port = htons(53);
    a.sin_addr.s_addr = s_ip;
    s_dns = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (!r || !s_srv.begin(80, nullptr, nullptr, s_ip) || s_dns < 0 || bind(s_dns, (sockaddr *) &a, sizeof a) ||
        fcntl(s_dns, F_SETFL, O_NONBLOCK) < 0) {
        ESP_LOGE(TAG, "AP servers failed");
        return apStop(false), false;
    }
    if (!addLogCallback(logSink, false)) return apStop(false), false;
    s_ap = true;
    s_lastUse = millis();
    ESP_LOGI(TAG, "AP %s on, setup at %s", ssid.c_str(), s_home);
    return true;
}

bool PortalService::onStart() {
    ConfFile c{_confPath, true};
    _apAfterMs = (uint32_t) std::clamp(c.getLong("ap_after", 600), 0L, 4000000L) * 1000;
    uint32_t v = 0;
    s_session = nvsGetU32("portal_ses", v) > 0 && v;
    s_downSince = 0;
    return true;
}

void PortalService::onStop() { apStop(false); }

// Open on demand; once open, close only on `wifi ap off`, Wi-Fi off, or once the station is connected and
// nobody used the page for IDLE_MS.
void PortalService::onTick() {
    const uint32_t now = millis();
    const bool sta = WiFi.isConnected();
    if (sta || g_app.disableWifi) s_downSince = 0;
    else if (!s_downSince) s_downSince = now | 1;
    if (s_ap && (s_off || g_app.disableWifi || !(WiFi.getMode() & WIFI_MODE_AP))) return apStop(s_off);
    if (!s_ap) {
        const bool want = !g_app.disableWifi && !s_off && (s_forced || s_session || noSsid ||
                                                           (_apAfterMs && s_downSince && now - s_downSince > _apAfterMs));
        if (want && now - s_lastTry > s_retry) {
            s_lastTry = now;
            // only an explicit request takes BLE: it is the setup path of a fresh board and the backup
            // link of one that lost its network
            const bool asked = s_forced || s_session;
            bool ok = heapFree() >= HEAP_AP || (asked && releaseBle("AP start") && heapFree() >= HEAP_AP);
            if (!ok)
                ESP_LOGW(TAG, "AP not opened: free heap %u < %u%s", heapFree(), HEAP_AP,
                         bleConsoleConnected() ? ", BLE client connected" : bmsBleFeeding() ? ", BLE BMS in use" : "");
            s_retry = ok && apStart() ? 10000 : std::min<uint32_t>(s_retry * 2, 320000);
        }
        return;
    }
    if (WiFi.softAPgetStationNum() && now - s_bleTry > 10000) {
        s_bleTry = now;
        releaseBle("AP client");
    }
    if (s_srv.clients()) s_lastUse = now;
    if (sta && !s_forced && now - s_lastUse > IDLE_MS) return apStop(true);
    s_srv.tick();
    dnsTick();
}

std::string PortalService::statusDetail() const {
    return s_ap ? std::to_string(WiFi.softAPgetStationNum()) + " on AP" : "";
}

bool portalAllowsConnect() {
    if (!s_ap || (!s_srv.clients() && millis() - s_lastUse > BUSY_MS)) return true;
    const bool j = s_join;
    s_join = false;
    return j;
}

void portalJoinRequested() {
    if (!s_ap || g_app.disableWifi) return;
    s_join = true;
    wifi_retry_now();
    if (!WiFi.isConnected()) connect_wifi_async();
}

const char *portalApCmd(const char *verb) {
    if (!*verb) {
        if (s_ap)
            UART_LOG("wifi ap: on ssid=%s clients=%u url=%s", WiFi.softAPSSID().c_str(),
                     (unsigned) WiFi.softAPgetStationNum(), s_home);
        else UART_LOG("wifi ap: off%s", s_off ? " (wifi ap off)" : "");
        return nullptr;
    }
    if (portalService.state() != ServiceState::Running) return "portal service not running";
    if (!strcmp(verb, "on")) {
        s_forced = true;
        s_off = false;
        s_lastTry = 0;
        s_retry = 10000;
    } else if (!strcmp(verb, "off")) {
        s_forced = false;
        s_off = true;
        session(false);
        s_retry = 10000;
    } else return "expected on|off";
    return nullptr;
}
