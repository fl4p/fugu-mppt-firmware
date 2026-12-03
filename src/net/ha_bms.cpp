#include "ha_bms.h"

#include <algorithm>
#include <cctype>

#include "control/mppt.h"
#include "console/logging.h"
#include "sys/network_shim.h"
#include "util.h"

#include <esp_timer.h>
#include <esp_transport.h>
#include <esp_transport_tcp.h>
#include <esp_transport_ws.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

extern MpptController mppt;

HaBmsService haBmsService;

static constexpr const char *TAG = "ha";
static constexpr size_t RX_CAP = 2048, TPL_CAP = 1800; // an event lists every entity id once more
static constexpr int CONNECT_MS = 3000, IO_MS = 500, MSG_MS = 5000;
static constexpr uint32_t PING_MS = 30000, PONG_MS = 10000, RENDER_MS = 150000, REPEAT_MS = 10000;
static constexpr uint32_t STACK = 4608;

// ha.conf keys per role, for messages; bat_temp_entity takes up to 4, comma-separated
static constexpr const char *kKey[HrTemp0] = {"cell_voltages_max_entity", "ibat_entity", "bat_charge_entity",
                                              "bat_voltage_entity", "bat_capacity_entity",
                                              "cell_voltages_delta_entity"};
static constexpr const char *kName[HrTemp0] = {"cell", "ibat", "charge", "vpack", "capacity", "spread"};

static uint32_t nowMs() { return (uint32_t) (esp_timer_get_time() / 1000); }

// entity ids of ha.conf by role; false (why set) on a bad id
static bool readEntities(const ConfFile &c, std::string ent[HrN], const char *&why) {
    ent[HrCell] = c.getString("cell_voltages_max_entity", "");
    ent[HrIbat] = c.getString("ibat_entity", "");
    ent[HrCharge] = c.getString("bat_charge_entity", "");
    ent[HrVpack] = c.getString("bat_voltage_entity", "");
    ent[HrCap] = c.getString("bat_capacity_entity", "");
    ent[HrDelta] = c.getString("cell_voltages_delta_entity", "");
    for (uint8_t r = 0; r < HrTemp0; ++r)
        if (!ent[r].empty() && !haEntityOk(ent[r].c_str())) return why = kKey[r], false;
    std::string t = c.getString("bat_temp_entity", "");
    for (uint8_t i = 0; !t.empty(); ++i) {
        const auto comma = t.find(',');
        std::string one = t.substr(0, comma);
        t = comma == std::string::npos ? "" : t.substr(comma + 1);
        const auto b = one.find_first_not_of(' '), e = one.find_last_not_of(' ');
        if (b == std::string::npos) continue;
        if (i >= HrN - HrTemp0) return why = "bat_temp_entity (max 4)", false;
        ent[HrTemp0 + i] = one.substr(b, e - b + 1);
        if (!haEntityOk(ent[HrTemp0 + i].c_str())) return why = "bat_temp_entity", false;
    }
    return true;
}

void HaBmsService::bindCharger() {
    ConfFile c{_confPath, true};
    std::string ent[HrN];
    const char *why = nullptr;
    bool temp = false;
    if (!readEntities(c, ent, why)) ESP_LOGE(TAG, "ha.conf %s: bad entity id", why);
    for (uint8_t r = HrTemp0; r < HrN; ++r) temp |= !ent[r].empty();
    auto &ch = mppt.charger;
    ch.beginBms(!ent[HrCell].empty(), temp);
    if (!enabled()) ESP_LOGW(TAG, "charger.conf bms_source=ha, but the ha service is off");
    if (ch.params.Ibat_pack_max > 0.f && ent[HrIbat].empty()) ESP_LOGW(TAG, "ibat_pack_max is off without ibat_entity");
    if (ch.params.cbatAuto() && ent[HrCap].empty()) ESP_LOGW(TAG, "bat_c=auto needs ha.conf bat_capacity_entity");
}

bool HaBmsService::onStart() {
    assert_throw(!_task, "ha: the previous task is still running");
    ConfFile c{_confPath, true};
    std::string url = c.getString("url", "");
    _token = c.getString("token", "");
    const long age = c.getLong("max_age", 60);
    assert_throw(age >= 5 && age <= 300, "ha.conf max_age must be 5..300 s");
    _maxAge = (uint16_t) age;

    // ws://host[:port][/path] or http://host[:port][/base]; no TLS
    std::string rest;
    bool http = false;
    if (url.rfind("ws://", 0) == 0) rest = url.substr(5);
    else if (url.rfind("http://", 0) == 0) rest = url.substr(7), http = true;
    else if (url.rfind("wss://", 0) == 0 || url.rfind("https://", 0) == 0)
        throw std::runtime_error("ha.conf url: no TLS in this build, use ws:// or http://");
    else throw std::runtime_error("ha.conf url must start with ws:// or http://");
    const auto slash = rest.find('/');
    std::string hp = rest.substr(0, slash), path = slash == std::string::npos ? "" : rest.substr(slash);
    const auto colon = hp.rfind(':');
    long port = 80;
    if (colon != std::string::npos) {
        char *e;
        port = strtol(hp.c_str() + colon + 1, &e, 10);
        assert_throw(*e == 0 && port > 0 && port < 65536, "ha.conf url: bad port");
        hp.resize(colon);
    }
    assert_throw(!hp.empty(), "ha.conf url: no host");
    while (!path.empty() && path.back() == '/') path.pop_back();
    if (http || path.empty()) path += "/api/websocket";
    _host = hp, _port = (uint16_t) port, _path = path;

    assert_throw(_token.size() >= 20 && _token.size() <= 512, "ha.conf token missing");
    for (char ch: _token)
        assert_throw(isalnum((unsigned char) ch) || ch == '.' || ch == '_' || ch == '-', "ha.conf token: bad character");

    std::string ent[HrN];
    const char *why = nullptr;
    if (!readEntities(c, ent, why)) throw std::runtime_error(std::string("ha.conf ") + why + ": bad entity id");
    const char *ep[HrN];
    _roles = 0;
    for (uint8_t r = 0; r < HrN; ++r) {
        ep[r] = ent[r].c_str();
        if (!ent[r].empty()) _roles |= 1u << r;
    }
    assert_throw(_roles, "ha.conf names no entity");
    char *tpl = (char *) malloc(TPL_CAP);
    assert_throw(tpl, "ha: no memory");
    const size_t n = haBuildTemplate(tpl, TPL_CAP, ep);
    if (n) {
        _sub.reserve(n + 72);
        _sub = R"({"id":1,"type":"render_template","report_errors":true,"template":")";
        _sub.append(tpl, n).append("\"}");
    }
    free(tpl);
    assert_throw(n, "ha.conf: entity ids too long");

    _gate = {};
    for (float &v: _val) v = NAN;
    _badUnit = 0, _err[0] = 0, _haVer[0] = 0, _renders = 0, _sessions = 0, _lastRenderMs = 0;
    if (mppt.charger.params.bmsSource != BatChargerParams::BmsHa)
        ESP_LOGW(TAG, "charger.conf bms_source is not ha: values are shown, not used");
    else mppt.charger.beginBms(_roles & 1u << HrCell, _roles >> HrTemp0);
    _stop = false;
    _phase = PhIdle;
    if (xTaskCreatePinnedToCore(taskMain, "ha", STACK, this, 3, (TaskHandle_t *) &_task, NON_RT_CORE) != pdPASS) {
        _task = nullptr;
        _sub.clear(), _sub.shrink_to_fit();
        throw std::runtime_error("ha: no task");
    }
    return true;
}

void HaBmsService::onStop() {
    _stop = true;
    for (int i = 0; _task && i < 400; ++i) vTaskDelay(pdMS_TO_TICKS(20)); // a connect takes up to 3 s
    if (_task) {
        ESP_LOGE(TAG, "task did not stop");
        return;
    }
    _sub.clear(), _sub.shrink_to_fit();
    _token.clear(), _token.shrink_to_fit();
    _phase = PhIdle;
}

ServiceState HaBmsService::liveState() const {
    return _state == ServiceState::Running && _phase == PhAuthFail ? ServiceState::Failed : _state;
}

void HaBmsService::setErr(const char *e) {
    strncpy(_err, e, sizeof _err - 1);
    _err[sizeof _err - 1] = 0;
}

void HaBmsService::taskMain(void *arg) {
    auto *s = (HaBmsService *) arg;
    s->run();
    s->_task = nullptr;
    vTaskDelete(nullptr);
}

void HaBmsService::run() {
    uint32_t backoff = 5000;
    auto wait = [&](uint32_t ms) {
        for (uint32_t t0 = nowMs(); !_stop && nowMs() - t0 < ms;) vTaskDelay(pdMS_TO_TICKS(100));
    };
    char *buf;
    while (!(buf = (char *) malloc(RX_CAP))) {
        setErr("no memory");
        _phase = PhBackoff;
        wait(backoff);
        if (_stop) return;
    }
    while (!_stop) {
        if (!wifiIsConnected()) {
            _phase = PhWifi;
            wait(1000);
            continue;
        }
        const int r = session(buf, RX_CAP);
        _stackFree = uxTaskGetStackHighWaterMark(nullptr);
        if (_stop) break;
        if (r == 2) { // auth_invalid: a new token needs a restart of the service
            _phase = PhAuthFail;
            ESP_LOGE(TAG, "auth refused: %s", _err);
            while (!_stop) wait(1000);
            break;
        }
        if (r == 0) backoff = 5000; // it was live
        ESP_LOGW(TAG, "%s, retry in %u s", _err, (unsigned) (backoff / 1000));
        _phase = PhBackoff;
        wait(backoff);
        backoff = std::min<uint32_t>(backoff * 2, 60000);
    }
    free(buf);
}

namespace {
// one WS text message into buf (NUL-terminated): its length, 0 nothing within ms, -1 link error, -2 too long
struct WsRx {
    esp_transport_handle_t t;
    const volatile bool &stop;
    int left = 0; // payload bytes of the current frame not read yet

    int msg(char *buf, size_t cap, int ms) {
        size_t n = 0;
        bool skip = false, started = false;
        const uint32_t t0 = nowMs();
        for (;;) {
            if (stop) return -1;
            const int r = esp_transport_read(t, skip ? buf : buf + n, (int) (skip ? cap - 5 : cap - 5 - n), IO_MS); // 4 B: a mask key
            if (r < 0) return -1;
            if (r == 0) { // timeout or a control frame answered by the transport
                if (left == 0 && !started && (int) (nowMs() - t0) >= ms) return 0;
                if (started && nowMs() - t0 > (uint32_t) MSG_MS) return -1;
                continue;
            }
            if (left == 0) { // a new frame
                left = esp_transport_ws_get_read_payload_len(t);
                const auto op = esp_transport_ws_get_read_opcode(t) & 0x0F;
                if (op != WS_TRANSPORT_OPCODES_CONT && op != WS_TRANSPORT_OPCODES_TEXT) skip = true;
                started = true;
            }
            left -= r;
            if (!skip) n += r;
            if (!skip && n >= cap - 5 && left > 0) skip = true;
            if (left <= 0) {
                left = 0;
                if (esp_transport_ws_get_fin_flag(t)) {
                    if (skip) return -2;
                    buf[n] = 0;
                    return (int) n;
                }
            }
        }
    }

    bool send(const char *s, size_t len) {
        return esp_transport_ws_send_raw(t, (ws_transport_opcodes_t) (WS_TRANSPORT_OPCODES_TEXT | WS_TRANSPORT_OPCODES_FIN),
                                         s, (int) len, CONNECT_MS) == (int) len;
    }
};
}

// 0 link lost, 1 error before streaming, 2 auth refused
int HaBmsService::session(char *buf, size_t cap) {
    _phase = PhConnect;
    ++_sessions;
    esp_transport_handle_t tcp = esp_transport_tcp_init();
    esp_transport_handle_t ws = tcp ? esp_transport_ws_init(tcp) : nullptr;
    int ret = 1;
    WsRx rx{ws, _stop};
    char type[16] = "";
    auto typeIs = [&](int len, const char *want) {
        return haJsonStr(buf, len, "type", type, sizeof type) && !strcmp(type, want);
    };
    int len;
    if (!ws) {
        setErr("no memory");
        goto out;
    }
    esp_transport_ws_set_path(ws, _path.c_str());
    if (esp_transport_connect(ws, _host.c_str(), _port, CONNECT_MS) < 0) {
        snprintf(_err, sizeof _err, "connect %s:%u failed", _host.c_str(), _port);
        goto out;
    }
    _phase = PhAuth;
    if ((len = rx.msg(buf, cap, MSG_MS)) <= 0 || !typeIs(len, "auth_required")) {
        setErr("no auth_required");
        goto out;
    }
    len = snprintf(buf, cap, R"({"type":"auth","access_token":"%s"})", _token.c_str());
    if (len >= (int) cap || !rx.send(buf, len)) {
        setErr("auth send failed");
        goto out;
    }
    if ((len = rx.msg(buf, cap, MSG_MS)) <= 0) {
        setErr("no auth reply");
        goto out;
    }
    if (!typeIs(len, "auth_ok")) {
        if (!strcmp(type, "auth_invalid")) ret = 2;
        if (!haJsonStr(buf, len, "message", _err, sizeof _err)) setErr("auth failed");
        goto out;
    }
    if (!haJsonStr(buf, len, "ha_version", _haVer, sizeof _haVer)) _haVer[0] = 0;
    if (!rx.send(_sub.data(), _sub.size())) {
        setErr("subscribe send failed");
        goto out;
    }
    if ((len = rx.msg(buf, cap, MSG_MS)) <= 0 || !typeIs(len, "result")) {
        setErr("no subscribe result");
        goto out;
    }
    if (!haJsonTrue(buf, len, "success")) {
        if (!haJsonStr(buf, len, "message", _err, sizeof _err)) setErr("subscribe refused");
        goto out;
    }
    ESP_LOGI(TAG, "subscribed, HA %s", _haVer);
    _phase = PhLive;
    _err[0] = 0;
    ret = 0;
    {
        uint32_t lastRx = nowMs(), pingAt = 0, lastRender = nowMs();
        int id = 2;
        while (!_stop) {
            len = rx.msg(buf, cap, 1000);
            const uint32_t now = nowMs();
            if (len == -1) {
                setErr("link lost");
                break;
            }
            if (len > 0) {
                lastRx = now, pingAt = 0;
                if (typeIs(len, "event")) {
                    char *res = buf; // unescaped in place: the output never overtakes the input
                    if (!strstr(buf, "\"result\":")) {
                        if (!haJsonStr(buf, len, "error", _err, sizeof _err)) setErr("template error");
                        ESP_LOGW(TAG, "%s", _err);
                    } else if (haJsonStr(buf, len, "result", res, cap)) {
                        onRender(res, strlen(res));
                        lastRender = now;
                    } else setErr("bad result");
                }
            } else if (len == -2) {
                lastRx = now;
                ESP_LOGW(TAG, "message over %u B skipped", (unsigned) cap);
            }
            if (now - lastRender > RENDER_MS) {
                setErr("no render for 150 s");
                break;
            }
            if (!pingAt && now - lastRx > PING_MS) {
                len = snprintf(buf, cap, R"({"id":%d,"type":"ping"})", id++);
                if (!rx.send(buf, len)) {
                    setErr("ping send failed");
                    break;
                }
                pingAt = now;
            } else if (pingAt && now - pingAt > PONG_MS) {
                setErr("no pong");
                break;
            }
        }
    }
out:
    if (ws) {
        esp_transport_close(ws);
        esp_transport_destroy(ws);
    }
    if (tcp) esp_transport_destroy(tcp);
    return ret;
}

void HaBmsService::onRender(const char *res, size_t len) {
    HaSample o;
    if (!haParseResult(res, len, o)) {
        setErr("bad render");
        return;
    }
    ++_renders;
    _lastRenderMs = nowMs();
    auto &ch = mppt.charger;
    const bool use = ch.params.bmsSource == BatChargerParams::BmsHa;
    if (o.badUnit & ~_badUnit)
        for (uint8_t r = 0; r < HrN; ++r)
            if (o.badUnit & ~_badUnit & 1u << r) ESP_LOGW(TAG, "role %c: unit not usable", kHaRoleKey[r]);
    _badUnit = o.badUnit;
    const uint16_t send = haDeliver(o, _roles, _gate, _lastRenderMs, _maxAge, REPEAT_MS);
    for (uint8_t r = 0; r < HrN; ++r) {
        if (!(send & 1u << r)) continue;
        const float v = o.v[r];
        _val[r] = v;
        if (!use) continue;
        switch (r) {
            case HrCell: ch.bmsVcellHigh(v); break;
            case HrIbat: ch.bmsIbat(v); break;
            case HrCharge: ch.bmsCharge(v); break;
            case HrVpack: ch.bmsVpack(v); break;
            case HrCap: ch.bmsCapacity(v); break;
            case HrDelta: ch.bmsCellDelta(v); break;
            default: ch.bmsTemp(r - HrTemp0, v);
        }
    }
}

static const char *phaseStr(uint8_t p) {
    static constexpr const char *s[] = {"idle", "wifi down", "connecting", "auth", "live", "auth refused", "backoff"};
    return p < sizeof s / sizeof *s ? s[p] : "?";
}

std::string HaBmsService::statusDetail() const {
    std::string s = phaseStr(_phase);
    if (_phase == PhLive) s.append(" ").append(_haVer);
    else if (_err[0]) s.append(": ").append(_err);
    return s;
}

void HaBmsService::printStatus() const {
    const uint32_t now = nowMs();
    auto *t = (TaskHandle_t) _task;
    const unsigned sf = t ? (unsigned) uxTaskGetStackHighWaterMark(t) : (unsigned) _stackFree;
    UART_LOG("ha: %s, %s:%u, HA %s, sessions %u, renders %u, last render %d s ago, stack free %u B%s%s",
             phaseStr(_phase), _host.c_str(), _port, _haVer[0] ? _haVer : "?", (unsigned) _sessions,
             (unsigned) _renders, _lastRenderMs ? (int) ((now - _lastRenderMs) / 1000) : -1, sf,
             _err[0] ? ", last error: " : "", _err);
    UART_LOG("charger bms_source=%s", mppt.charger.params.bmsSource == BatChargerParams::BmsHa ? "ha" : "mqtt (values not used)");
    for (uint8_t r = 0; r < HrN; ++r) {
        if (!(_roles & 1u << r)) continue;
        char name[10];
        if (r < HrTemp0) snprintf(name, sizeof name, "%s", kName[r]);
        else snprintf(name, sizeof name, "temp%u", (unsigned) (r - HrTemp0 + 1));
        static constexpr const char *unit[] = {"V", "A", "Ah", "C"};
        if (_gate.atMs[r])
            UART_LOG("  %-8s %9.3f %-2s %5u s%s", name, _val[r], unit[haUnitKind(r)], (unsigned) ((now - _gate.atMs[r]) / 1000),
                     _badUnit & 1u << r ? "  unit not usable" : "");
        else UART_LOG("  %-8s %9s       never%s", name, "-", _badUnit & 1u << r ? "  unit not usable" : "");
    }
}
