#include "ha_bms.h"

#include <algorithm>
#include <new>

#include "conf/conf.h"
#include "console/console.h"
#include "console/logging.h"
#include "util.h"

#include <esp_heap_caps.h>
#include <esp_http_client.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

static constexpr const char *TAG = "ha";
static constexpr size_t kOutMax = 4096; // printed lines kept until the tick prints them
static constexpr size_t kLine = 9 + 96 + 3 + 24 + 1 + 8 + 1; // "ha scan: <entity> = <state> <unit>"

namespace {
// the task reads the reply into out and ends, then haScanTick() prints it: no stack or connection while printing
struct HaScan {
    std::string line, host, path, token, body, out; // out: "<entity> = <state> <unit>\n" per entity
    size_t pos = 0; // printed up to
    uint16_t port = 0, n = 0;
    int64_t t0Us = 0, waitUs = 0;
    volatile bool done = false, quiet = false; // quiet: cancelled, print nothing more
    bool full = false;
    char why[56] = "";
};
}
static HaScan *s_has = nullptr;

static size_t heapFree() { return heap_caps_get_free_size(MALLOC_CAP_INTERNAL); }

static void hasRun(HaScan *s) {
    size_t fMin = heapFree();
    esp_http_client_config_t cfg = {};
    cfg.host = s->host.c_str();
    cfg.port = s->port;
    cfg.path = s->path.c_str();
    cfg.method = HTTP_METHOD_POST;
    cfg.timeout_ms = 5000;
    cfg.buffer_size = 512;
    cfg.buffer_size_tx = 384 + (int) s->token.size(); // request line and headers
    cfg.disable_auto_redirect = true;
    cfg.transport_type = HTTP_TRANSPORT_OVER_TCP;
    esp_http_client_handle_t h = esp_http_client_init(&cfg);
    if (!h) return (void) strcpy(s->why, "no memory");
    s->token.insert(0, "Bearer ");
    esp_http_client_set_header(h, "Authorization", s->token.c_str());
    s->token.assign(s->token.size(), 0), s->token.clear(), s->token.shrink_to_fit();
    esp_http_client_set_header(h, "Content-Type", "application/json");
    const int bl = (int) s->body.size();
    int st = 0;
    if (esp_http_client_open(h, bl) != ESP_OK) snprintf(s->why, sizeof s->why, "connect %s:%u failed", s->host.c_str(), s->port);
    else if (esp_http_client_write(h, s->body.data(), bl) != bl) strcpy(s->why, "send failed");
    else if (esp_http_client_fetch_headers(h) < 0) strcpy(s->why, "no reply");
    else if ((st = esp_http_client_get_status_code(h)) != 200) {
        char b[160];
        const int r = esp_http_client_read(h, b, sizeof b - 1);
        b[r > 0 ? r : 0] = 0;
        if (st == 401) strcpy(s->why, "auth refused: bad token or not an admin user"); // /api/template is admin only
        else if (!haJsonStr(b, strlen(b), "message", s->why, sizeof s->why)) snprintf(s->why, sizeof s->why, "HTTP %d", st);
    } else {
        s->body.clear(), s->body.shrink_to_fit();
        char rb[256], ln[160], out[kLine];
        size_t ll = 0;
        bool over = false;
        auto take = [&]() {
            const size_t ol = over ? 0 : haScanLine(out, sizeof out, ln, ll);
            ll = 0, over = false;
            if (!ol) return;
            const size_t need = s->out.size() + ol + 1;
            if (need > kOutMax) s->full = true;
            else {
                if (need > s->out.capacity()) s->out.reserve(std::min(kOutMax, s->out.capacity() + 512));
                s->out.append(out, ol).push_back('\n');
                ++s->n;
            }
        };
        int r = 0;
        while (!s->quiet && !s->full && (r = esp_http_client_read(h, rb, sizeof rb)) != 0) {
            if (r < 0) break;
            fMin = std::min(fMin, heapFree());
            for (int i = 0; i < r && !s->full; ++i) {
                if (rb[i] == '\n') take();
                else if (ll < sizeof ln) ln[ll++] = rb[i];
                else over = true;
            }
        }
        if (r < 0) strcpy(s->why, "read failed");
        else if (!s->quiet && !s->full) {
            if (!esp_http_client_is_complete_data_received(h)) strcpy(s->why, "reply cut short");
            else if (ll) take(); // Home Assistant strips the last newline
        }
    }
    esp_http_client_cleanup(h);
    ESP_LOGI(TAG, "scan: heap %u lowest, stack free %u B", (unsigned) fMin, (unsigned) uxTaskGetStackHighWaterMark(nullptr));
}

static void hasTask(void *a) {
    auto *s = (HaScan *) a;
    hasRun(s);
    s->done = true;
    vTaskDelete(nullptr);
}

const char *haScanStart(const char *const *f, uint8_t nf, const char *line) {
    if (s_has) return "busy";
    for (uint8_t i = 0; i < nf; ++i)
        if (!haFilterOk(f[i])) return "a filter takes a-z, 0-9, '_' and '.'";
    auto *s = new(std::nothrow) HaScan{};
    if (!s) return "no memory";
    std::string url;
    try {
        ConfFile c{haBmsService.confPath(), true};
        url = c.getString("url", "");
        s->token = c.getString("token", "");
        s->line = line;
    } catch (...) {
        delete s;
        return "cannot read ha.conf";
    }
    static char why[64];
    const char *w = url.empty() ? "no url" : haUrlParse(url, s->host, s->port, s->path);
    if (w) {
        snprintf(why, sizeof why, "ha.conf %s", w);
        delete s;
        return why;
    }
    if (!haTokenOk(s->token)) {
        delete s;
        return "ha.conf token missing or bad";
    }
    static constexpr const char kWs[] = "/api/websocket";
    if (!s->path.ends_with(kWs)) {
        delete s;
        return "ha.conf url: a ws:// path must end in /api/websocket";
    }
    s->path.replace(s->path.size() - sizeof kWs + 1, std::string::npos, "/api/template");
    s->body.resize(512 + nf * 72);
    const size_t bl = haScanBody(s->body.data(), s->body.size(), f, nf);
    s->body.resize(bl);
    if (!bl) {
        delete s;
        return "filters too long";
    }
    s->t0Us = esp_timer_get_time();
    if (xTaskCreatePinnedToCore(hasTask, "hascan", 4096, s, 2, nullptr, NON_RT_CORE) != pdPASS) {
        delete s;
        return "no memory";
    }
    s_has = s;
    return nullptr;
}

void haScanTick() {
    auto *s = s_has;
    if (!s || !s->done) return;
    if (!s->quiet) {
        // up to 4 lines per tick while the console has room, then the summary and the marker
        for (uint8_t k = 0; k < 4 && s->pos < s->out.size(); ++k) {
            if (!consolePace(kLine, s->waitUs)) return;
            const size_t e = s->out.find('\n', s->pos);
            UART_LOG("ha scan: %.*s", (int) (e - s->pos), s->out.c_str() + s->pos);
            s->pos = e + 1;
        }
        if (s->pos < s->out.size() || !consolePace(2 * kLine, s->waitUs)) return;
        if (s->why[0]) UART_LOG("ha scan: %s", s->why);
        else {
            UART_LOG("ha scan: %u entities", (unsigned) s->n);
            if (s->full) UART_LOG("ha scan: truncated at %u", (unsigned) s->n);
        }
        consoleFlush();
        logCmdResult(!s->why[0], s->line.c_str(), s->t0Us);
    }
    delete s;
    s_has = nullptr;
}

void haScanCancel() {
    if (s_has) s_has->quiet = true;
}
