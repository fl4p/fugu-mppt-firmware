#include "ha_find.h"
#include "ha_find_fmt.h"

#include <cstdlib>
#include <new>
#include <string>
#include <esp_timer.h>
#include <mdns.h>

#include "console/console.h"
#include "console/logging.h"

namespace {
constexpr uint8_t kHaFindMax = 4;
struct HaFind {
    std::string line;
    int64_t t0Us, endUs; // endUs: the query's own timeout + 3 s
    mdns_search_once_t *h = nullptr; // running query, freed once it ended (a running one cannot be deleted)
    bool quiet = false; // marker printed or cancelled: drop the query when it ends
    uint8_t n = 0, out = 0; // result lines, printed
    int64_t waitUs = 0; // consolePace()
    char *l[kHaFindMax]{};
};
}
static HaFind *s_haf = nullptr;

static void hafFree() {
    for (auto *p: s_haf->l) free(p);
    delete s_haf;
    s_haf = nullptr;
}

// prints why and the marker once; a running query is freed by the tick that sees it end
static void hafEnd(bool ok, const char *why) {
    auto *f = s_haf;
    if (!f->quiet) {
        if (why) UART_LOG("ha find: %s", why);
        consoleFlush();
        logCmdResult(ok, f->line.c_str(), f->t0Us);
        f->quiet = true;
    }
    if (!f->h) hafFree();
}

static HaStr hafTxt(const mdns_result_t *r, const char *k) {
    for (size_t i = 0; i < r->txt_count; ++i)
        if (r->txt[i].key && !strcmp(r->txt[i].key, k) && r->txt[i].value)
            return {r->txt[i].value, r->txt_value_len ? r->txt_value_len[i] : strlen(r->txt[i].value)};
    return {};
}

// one line per instance; answers per interface and IP version merge by instance name. False: out of memory
static bool hafCollect(HaFind *f, const mdns_result_t *res) {
    HaInst in[kHaFindMax];
    uint8_t k = 0;
    for (auto *r = res; r; r = r->next) {
        if (!r->instance_name) continue;
        const size_t nl = strlen(r->instance_name);
        uint8_t j = 0;
        while (j < k && !(in[j].inst.n == nl && !memcmp(in[j].inst.p, r->instance_name, nl))) ++j;
        if (j == k) {
            if (k == kHaFindMax) continue;
            in[k++].inst = {r->instance_name, nl};
        }
        auto &x = in[j];
        if (!x.host.p && r->hostname) x.host = {r->hostname, strlen(r->hostname)};
        if (!x.port) x.port = r->port;
        HaStr *v[] = {&x.version, &x.internalUrl, &x.baseUrl};
        static const char *const key[] = {"version", "internal_url", "base_url"};
        for (uint8_t t = 0; t < 3; ++t)
            if (!v[t]->p) *v[t] = hafTxt(r, key[t]);
        for (auto *a = r->addr; a && !x.ip4; a = a->next)
            if (a->addr.type == ESP_IPADDR_TYPE_V4) x.ip4 = a->addr.u_addr.ip4.addr;
    }
    for (uint8_t i = 0; i < k; ++i) {
        char *b = (char *) malloc(kHaFindLine);
        if (!b) return false;
        const size_t len = haFindLine(b, in[i]);
        f->l[f->n++] = (char *) realloc(b, len + 1) ?: b;
    }
    return true;
}

const char *haFindStart(uint32_t ms, const char *line) {
    if (s_haf) return "busy";
    char hn[MDNS_NAME_BUF_LEN];
    if (mdns_hostname_get(hn) == ESP_ERR_INVALID_STATE) return "mdns not running";
    const int64_t t0 = esp_timer_get_time();
    auto *f = new(std::nothrow) HaFind{line, t0, t0 + (ms + 3000) * 1000LL};
    if (!f) return "out of memory";
    if (!(f->h = mdns_query_async_new(nullptr, "_home-assistant", "_tcp", MDNS_TYPE_PTR, ms, kHaFindMax, nullptr))) {
        delete f;
        return "query failed";
    }
    s_haf = f;
    return nullptr;
}

void haFindCancel() {
    if (s_haf) {
        s_haf->quiet = true;
        if (!s_haf->h) hafFree();
    }
}

void haFindMdnsEnd() {
    if (!s_haf || !s_haf->h) return;
    // mdns_free() must not see a pending search: its queued actions free it without unlinking. Wait for its timeout.
    const int64_t w = s_haf->endUs - 2000000 - esp_timer_get_time();
    mdns_result_t *res = nullptr;
    if (mdns_query_async_get_results(s_haf->h, w > 0 ? (uint32_t) (w / 1000) : 0, &res, nullptr)) {
        mdns_query_results_free(res);
        mdns_query_async_delete(s_haf->h);
    }
    s_haf->h = nullptr;
    hafEnd(false, "mdns stopped");
}

void haFindTick(bool wifiOff) {
    auto *f = s_haf;
    if (!f) return;
    if (f->h) {
        mdns_result_t *res = nullptr;
        if (!mdns_query_async_get_results(f->h, 0, &res, nullptr)) {
            if (!f->quiet && (wifiOff || esp_timer_get_time() > f->endUs)) hafEnd(false, wifiOff ? "wifi off" : "timeout");
            return;
        }
        const bool ok = f->quiet || hafCollect(f, res);
        mdns_query_results_free(res);
        mdns_query_async_delete(f->h);
        f->h = nullptr;
        if (!ok) return hafEnd(false, "out of memory");
        if (f->quiet) return hafFree();
    }
    const bool done = consolePrintPaced(f->out, f->n, kHaFindLine + 2, f->waitUs, [f](uint8_t i) {
        UART_LOG("%s", f->l[i]);
    });
    if (done) UART_LOG("ha find: %u found", (unsigned) f->n);
    consoleFlush();
    if (done) hafEnd(true, nullptr);
}
