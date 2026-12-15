#include <Arduino.h> // String
#if CONFIG_FUGU_WITH_HTTPS
#include <esp_crt_bundle.h>
#endif
#include <esp_tls_errors.h>
#include "mqtt.h"
#include "conf/conf.h"
#include "../util.h"
#include "console/console.h"

#include <cerrno>
#include <cmath>
#include <memory>
#include <mutex>
#include <new>

#include "HAMqttDevice.h"
#include "console/logging.h"
#include "tele/telemetry.h"
#include "conf/small_buf.h"

#define TAG "mqtt"


static void mqttLogCallback(const char *str, uint16_t len);
void systemRestart();

// Publishes and event handlers in flight on any task; close() waits for them before it frees the client.
static std::atomic<int> s_inPub{0};
struct PubRef {
    PubRef() { s_inPub.fetch_add(1); }
    ~PubRef() { s_inPub.fetch_sub(1); }
};

// The client whose events and publishes are live (generation token). A caller counts itself in (PubRef)
// before it reads this, so once close() cleared it and s_inPub drained, nothing touches the old client.
static std::atomic<esp_mqtt_client_handle_t> s_open{nullptr};
// A client close() could not drain: kept, never used, freed by reap() once idle. No new client meanwhile.
static esp_mqtt_client_handle_t s_retired{nullptr};
static uint32_t s_retiredMs;
#if CONFIG_FUGU_WITH_HTTPS
static std::string s_retiredCa; // its CA PEM, referenced until it is destroyed
#endif
static constexpr uint32_t kRetiredMaxMs = 60000;
static std::atomic<uint32_t> s_refusedMs{0}; // esp_timer ms of the last broker refusal, 0 = never

static uint32_t timerMs() { return (uint32_t) (esp_timer_get_time() / 1000); }

uint32_t MqttService::refusedAgeMs() const {
    const uint32_t at = s_refusedMs;
    return at ? timerMs() - at : UINT32_MAX;
}

// Closes the gate, then waits up to tries * 10 ms for those in flight. Must run before any client call:
// a running publish holds the client's API lock, a running handler the event loop's mutex.
static bool quiescePublish(std::atomic<bool> &connected, int tries) {
    s_open = nullptr;
    connected = false;
    removeLogCallback(mqttLogCallback);
    for (int i = 0; s_inPub.load() > 0; ++i) {
        if (i == tries) return false;
        delay(10);
    }
    return true;
}

static std::string presenceTopic() { return "pv/dev/" + getHostname(true); }

// mqtt scan: collected on the client task, started and finished on loopNetwork_task (the only writer of s_scan),
// then printed from there a few lines per tick (s_scanOut)
namespace {
constexpr uint8_t kScanMax = 48, kScanTopic = 96, kScanPay = 24;
constexpr size_t kScanLine = 11 + kScanTopic + 3 + kScanPay + 2; // "mqtt scan: <topic> = <payload>\r\n"

constexpr uint8_t kScanFilters = 4;

struct MqttScan {
    std::string filter, line; // filter: up to kScanFilters, each followed by a NUL
    int64_t t0Us = 0, endUs = 0;
    uint8_t own = 0; // bit i: filter i is one of our subscriptions, never unsubscribed
    bool full = false;
    uint8_t out = 0; // lines printed
    int64_t waitUs = 0; // consolePace()
    std::atomic<bool> lost{false}; // disconnected: ended by the next tick, the reconnect's replay reaches the handlers
    uint8_t n = 0;
    char *e[kScanMax]{}; // payload[kScanPay + 1], then the topic

    void add(const char *t, int tl, const char *d, int dl);
};
}
static std::mutex s_scanMux;
static MqttScan *s_scan = nullptr;
static MqttScan *s_scanOut = nullptr;
static uint32_t s_dupHash = 0; // last DATA on a scanned topic with a handler, 0 = other
static int64_t s_dupUs = 0;

static uint32_t scanHash(const char *t, int tl, const char *d, int dl) {
    uint32_t h = 0x811c9dc5;
    for (int i = 0; i < tl; ++i) h = (h ^ (uint8_t) t[i]) * 16777619u;
    for (int i = 0; i < dl; ++i) h = (h ^ (uint8_t) d[i]) * 16777619u;
    return h | 1;
}

// printable ASCII only, at most max chars
static void scanCopy(char *d, const char *s, int n, int max) {
    if (n > max) n = max;
    for (int i = 0; i < n; ++i) d[i] = (unsigned char) s[i] >= 0x20 && (unsigned char) s[i] < 0x7f ? s[i] : '?';
    d[n] = 0;
}

void MqttScan::add(const char *t, int tl, const char *d, int dl) {
    char tb[kScanTopic + 1];
    scanCopy(tb, t, tl, kScanTopic);
    char *x = nullptr;
    for (uint8_t i = 0; i < n && !x; ++i)
        if (!strcmp(e[i] + kScanPay + 1, tb)) x = e[i];
    if (!x) {
        if (n == kScanMax || !(x = (char *) malloc(kScanPay + 2 + strlen(tb)))) {
            full = true;
            return;
        }
        strcpy(x + kScanPay + 1, tb);
        e[n++] = x;
    }
    scanCopy(x, d, dl, kScanPay);
}

// MQTT topic filter match ('+' one level, '#' the rest and its parent; wildcards skip '$' topics)
static bool topicMatch(const char *f, const char *t, const char *te) {
    if (t < te && *t == '$' && (*f == '#' || *f == '+')) return false;
    for (;;) {
        if (*f == '#') return true;
        if (*f == '+') {
            ++f;
            while (t < te && *t != '/') ++t;
        } else {
            while (*f && *f != '/' && t < te && *f == *t) ++f, ++t;
            if ((*f && *f != '/') || (t < te && *t != '/')) return false;
        }
        if (!*f) return t == te;
        if (t == te) return f[1] == '#' && !f[2];
        ++f, ++t;
    }
}

// the scan lists value topics: a payload the firmware reads as a number (strntof), not Home Assistant discovery
static bool scanWanted(const char *t, int tl, const char *d, int dl) {
    for (const char *p: {"homeassistant/", "$SYS/"})
        if (tl >= (int) strlen(p) && !memcmp(t, p, strlen(p))) return false;
    return std::isfinite(strntof(d, dl));
}

static bool scanHit(const std::string &fs, const char *t, const char *te) {
    for (const char *f = fs.c_str(); *f; f += strlen(f) + 1)
        if (topicMatch(f, t, te)) return true;
    return false;
}

static bool validFilter(const char *f) {
    const size_t n = strlen(f);
    if (!n || n > kScanTopic) return false;
    for (size_t i = 0; i < n; ++i) {
        const bool start = !i || f[i - 1] == '/', end = i + 1 == n || f[i + 1] == '/';
        if ((f[i] == '#' && !(start && i + 1 == n)) || (f[i] == '+' && !(start && end))) return false;
    }
    return true;
}

static MqttScan *scanDetach() {
    std::lock_guard<std::mutex> lk(s_scanMux);
    auto *sc = s_scan;
    s_scan = nullptr;
    return sc;
}

static void scanFree(MqttScan *sc) {
    for (uint8_t i = 0; i < sc->n; ++i) free(sc->e[i]);
    delete sc;
}

static void scanUnsubscribe(const MqttScan *sc, const std::atomic<bool> &connected, uint8_t upTo = kScanFilters) {
    PubRef ref;
    auto c = s_open.load();
    uint8_t i = 0;
    for (const char *f = sc->filter.c_str(); *f && i < upTo; f += strlen(f) + 1, ++i)
        if (!(sc->own >> i & 1) && c && connected) esp_mqtt_client_unsubscribe(c, f);
}

// prints why and the ERR marker
static void scanFinish(MqttScan *sc, const char *why) {
    UART_LOG("mqtt scan: %s", why);
    consoleFlush();
    logCmdResult(false, sc->line.c_str(), sc->t0Us);
    scanFree(sc);
}

// prints the next lines of the result while the console outputs have room; true once the OK marker is out
static bool scanPrint(MqttScan *sc) {
    const bool done = consolePrintPaced(sc->out, sc->n, kScanLine, sc->waitUs, [sc](uint8_t i) {
        UART_LOG("mqtt scan: %s = %s", sc->e[i] + kScanPay + 1, sc->e[i]);
    });
    if (done) {
        UART_LOG("mqtt scan: %u topics", (unsigned) sc->n);
        if (sc->full) UART_LOG("mqtt scan: truncated at %u", (unsigned) sc->n);
    }
    consoleFlush();
    if (!done) return false;
    logCmdResult(true, sc->line.c_str(), sc->t0Us);
    scanFree(sc);
    return true;
}

// Like publish() and the log mirror, the scan's subscribe/unsubscribe take the client's API lock on this task: the
// client task holds it at most network_timeout (10 s) per operation before it drops the connection.
const char *MqttService::scanStart(uint8_t seconds, const char *filter, const char *line) {
    if (!isConnected()) return "mqtt not connected";
    if (s_scan || s_scanOut) return "busy";
    std::unique_ptr<MqttScan> sc{new(std::nothrow) MqttScan{}};
    if (!sc) return "out of memory";
    uint8_t nf = 0;
    for (const char *p = filter; *p;) {
        const char *e = strchr(p, ' ');
        const size_t l = e ? e - p : strlen(p);
        if (l) {
            const std::string f{p, l};
            if (nf == kScanFilters || !validFilter(f.c_str())) return "invalid topic filter";
            sc->own |= mqttMsgHandlers.count(f) << nf++;
            sc->filter += f;
            sc->filter += '\0';
        }
        p += l + (e ? 1 : 0);
    }
    if (!nf) return "invalid topic filter";
    sc->line = line;
    sc->t0Us = esp_timer_get_time();
    sc->endUs = sc->t0Us + seconds * 1000000LL;
    {
        std::lock_guard<std::mutex> lk(s_scanMux);
        s_dupHash = 0;
        s_scan = sc.release(); // before the subscribe: retained messages arrive at once
    }
    PubRef ref;
    auto c = s_open.load();
    uint8_t i = 0;
    for (const char *f = s_scan->filter.c_str(); *f; f += strlen(f) + 1, ++i)
        if (!c || esp_mqtt_client_subscribe(c, f, 0) < 0) {
            auto *x = scanDetach();
            scanUnsubscribe(x, mqttConnected, i);
            scanFree(x);
            return "subscribe failed";
        }
    return nullptr;
}

void MqttService::scanCancel() {
    if (auto *sc = scanDetach()) {
        scanUnsubscribe(sc, mqttConnected);
        scanFree(sc);
    }
}

static void log_error_if_nonzero(const char *message, int error_code) {
    if (error_code != 0) {
        ESP_LOGE(TAG, "Last error %s: 0x%x", message, error_code);
    }
}

// Called from onStart() before the client exists; while connected it subscribes at once.
void MqttService::subscribeTopic(const std::string &topic, MqttMsgCallback fn) {
    mqttMsgHandlers[topic] = std::move(fn);
    if (isConnected() && esp_mqtt_client_subscribe(client, topic.c_str(), 0) < 0)
        ESP_LOGW(TAG, "subscribe '%s' failed", topic.c_str());
}

bool MqttService::publish(const char *topic, const void *data, size_t len, int qos, bool retain) {
    PubRef ref;
    auto c = s_open.load();
    return c && mqttConnected && esp_mqtt_client_publish(c, topic, (const char *) data, (int) len, qos, retain) >= 0;
}

bool MqttService::publish(const char *topic, const char *payload, int qos, bool retain) {
    return publish(topic, payload, strlen(payload), qos, retain);
}

static void mqtt_event_handler(void *handler_args, esp_event_base_t base, int32_t event_id, void *event_data) {
    auto svc = (MqttService *) handler_args;
    svc->_handleEvent(base, event_id, event_data);
}

void MqttService::_handleEvent(esp_event_base_t base, int32_t event_id, void *event_data) {
    ESP_LOGD(TAG, "Event dispatched from event loop base=%s, event_id=%" PRIi32, base, event_id);
    auto event = (esp_mqtt_event_handle_t) event_data;
    auto client = event->client;
    PubRef ref;
    if (client != s_open.load()) return; // a closed or retired generation
    int msg_id;

    switch ((esp_mqtt_event_id_t) event_id) {
        case MQTT_EVENT_CONNECTED: {
            ESP_LOGI(TAG, "MQTT_EVENT_CONNECTED");
            //msg_id = esp_mqtt_client_publish(client, "/topic/qos1", "data_3", 0, 1, 0);
            //ESP_LOGI(TAG, "sent publish successful, msg_id=%d", msg_id);

            for (auto &topic: mqttMsgHandlers) {
                msg_id = esp_mqtt_client_subscribe(client, topic.first.c_str(), 0);
                ESP_LOGI(TAG, "sent subscribe successful, msg_id=%d topic=%s", msg_id, topic.first.c_str());
            }
            if (client != s_open.load()) break; // closed during a blocking subscribe
            mqttConnected = true;
            esp_mqtt_client_publish(client, presenceTopic().c_str(), "online", 0, 1, 1);
            // its boot-log replay publishes from here, inside the event loop

            addLogCallback(mqttLogCallback);
            if (onConnected) onConnected();
            if (client != s_open.load()) { // close() ran meanwhile; it clears the token before the sink
                mqttConnected = false;
                removeLogCallback(mqttLogCallback);
            }
        }
        break;

        case MQTT_EVENT_BEFORE_CONNECT: // also clears a DISCONNECTED event dropped for lack of heap
        case MQTT_EVENT_DISCONNECTED:
            mqttConnected = false;
            {
                std::lock_guard<std::mutex> lk(s_scanMux);
                if (s_scan) s_scan->lost = true;
            }
            removeLogCallback(mqttLogCallback);
            ESP_LOGI(TAG, "MQTT_EVENT_DISCONNECTED");
            break;

        case MQTT_EVENT_SUBSCRIBED:
            ESP_LOGI(TAG, "MQTT_EVENT_SUBSCRIBED, msg_id=%d", event->msg_id);
            break;
        case MQTT_EVENT_UNSUBSCRIBED:
            ESP_LOGI(TAG, "MQTT_EVENT_UNSUBSCRIBED, msg_id=%d", event->msg_id);
            break;
        case MQTT_EVENT_PUBLISHED:
            ESP_LOGI(TAG, "MQTT_EVENT_PUBLISHED, msg_id=%d", event->msg_id);
            break;
        case MQTT_EVENT_DATA:
            ESP_LOGD(TAG, "MQTT_EVENT_DATA '%.*s' = '%.*s'", event->topic_len, event->topic, event->data_len,
                     event->data);
            //printf("TOPIC=%.*s\r\n", event->topic_len, event->topic);
            //printf("DATA=%.*s\r\n", event->data_len, event->data);
            {
                auto handler = mqttMsgHandlers.find(std::string{event->topic, event->topic + event->topic_len});
                const bool own = handler != mqttMsgHandlers.end();
                bool scanning, skip = false;
                {
                    std::lock_guard<std::mutex> lk(s_scanMux);
                    scanning = s_scan && !s_scan->lost;
                    if (scanning) {
                        const char *te = event->topic + event->topic_len;
                        const bool hit = event->topic_len && scanHit(s_scan->filter, event->topic, te);
                        if (hit && !event->current_data_offset &&
                            scanWanted(event->topic, event->topic_len, event->data, event->data_len))
                            s_scan->add(event->topic, event->topic_len, event->data, event->data_len);
                        uint32_t h = 0;
                        if (hit && own) {
                            // our handler already had these: a retained replay for the scan's subscribe, or the
                            // copy an overlapping subscription delivers right after the first
                            h = scanHash(event->topic, event->topic_len, event->data, event->data_len);
                            const int64_t now = esp_timer_get_time();
                            skip = event->retain || (h == s_dupHash && now - s_dupUs < 200000);
                            s_dupUs = now;
                        }
                        s_dupHash = h;
                    }
                }
                if (own) {
                    if (!skip) handler->second(event->data, event->data_len);
                } else if (!scanning) {
                    ESP_LOGW(TAG, "no handler for topic %s", event->topic);
                }
            }
            break;
        case MQTT_EVENT_ERROR:
            ESP_LOGI(TAG, "MQTT_EVENT_ERROR");
            // the broker host answered the connect (lwIP reports a RST as ECONNRESET): our network path works
            if (event->error_handle->error_type == MQTT_ERROR_TYPE_CONNECTION_REFUSED ||
                (event->error_handle->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT &&
                 event->error_handle->esp_tls_last_esp_err == ESP_ERR_ESP_TLS_FAILED_CONNECT_TO_HOST &&
                 (event->error_handle->esp_transport_sock_errno == ECONNRESET ||
                  event->error_handle->esp_transport_sock_errno == ECONNREFUSED)))
                s_refusedMs = timerMs() | 1;
            if (event->error_handle->error_type == MQTT_ERROR_TYPE_TCP_TRANSPORT) {
                log_error_if_nonzero("reported from esp-tls", event->error_handle->esp_tls_last_esp_err);
                log_error_if_nonzero("reported from tls stack", event->error_handle->esp_tls_stack_err);
                log_error_if_nonzero("captured as transport's socket errno",
                                     event->error_handle->esp_transport_sock_errno);
                ESP_LOGI(TAG, "Last errno string (%s)", strerror(event->error_handle->esp_transport_sock_errno));
            }
            break;
        default:
            ESP_LOGI(TAG, "Other event id:%d", event->event_id);
            break;
    }
}

static void mqttLogCallback(const char *str, uint16_t len) {
    static char *topic = nullptr;
    static volatile TaskHandle_t inPublish = nullptr;
    PubRef ref;
    auto c = s_open.load();
    if (!c || !MQTT.isConnected()) return;
    if (strnstr(str, ") mqtt:", len) != nullptr) return; // don't publish mqtt messages

    // On WiFi teardown esp-mqtt's transport floods errors from mqtt_task; mirroring them re-enters
    // publish on that same task (write to dead socket -> another error -> ...) and overflows its
    // stack. Drop any log produced while we're already publishing on this task.
    auto self = xTaskGetCurrentTaskHandle();
    if (inPublish == self) return;

    if (topic == nullptr) {
        auto t = "pv/log/" + getHostname(true);
        topic = new char[t.length() + 1];
        t.copy(topic, t.length()); // does not append null !
        topic[t.length()] = '\0'; // terminate
        ESP_LOGI(TAG, "console log topic='%s'", topic);
    }

    inPublish = self;
    if (esp_mqtt_client_publish(c, topic, str, len, 0, 0) < 0)
        ESP_LOGE(TAG, "publish error %d", len);
    inPublish = nullptr;
    //esp_mqtt_client_publish(MQTT.client, topic, str, len, 0, 0);
    //esp_mqtt_client_enqueue(MQTT.client, topic, str, len, 0, 0, false);
}


bool MqttService::init(const ConfFile &conf) {
    _configured = false;
    if (!conf) return true;

    auto brokerUri = conf.getString("broker_uri", "");
    auto username = conf.getString("username", "");
    auto password = conf.getString("password", "");

    if (brokerUri.empty()) return true;
    _configured = true;

    ESP_LOGI(TAG, "connecting to broker %s@%s (pw %u chars)", username.c_str(), brokerUri.c_str(),
             password.length());


    esp_mqtt_client_config_t mqtt_cfg{};
    mqtt_cfg.broker.address.uri = brokerUri.c_str();
    mqtt_cfg.task.stack_size = 7168; // 8 KB was for a log-recursion overflow (fixed a4cf19d); 12-14 high-water 2.6 KB used
#if CONFIG_FUGU_WITH_HTTPS
    if (auto ca = conf.getString("ca_file", ""); !ca.empty() && brokerUri.starts_with("mqtts:")) {
        if (ca[0] != '/') ca = "/littlefs/conf/" + ca;
        FILE *f = smallBuf(fopen(ca.c_str(), "r"));
        if (f) {
            char b[256];
            for (size_t n; (n = fread(b, 1, sizeof(b), f)) > 0 && _ca.size() < 8192;) _ca.append(b, n);
            fclose(f);
        }
        if (_ca.find("-----BEGIN CERTIFICATE-----") == std::string::npos) {
            ESP_LOGE(TAG, "ca_file %s: no PEM certificate", ca.c_str());
            _ca.clear();
            return false;
        }
        mqtt_cfg.broker.verification.certificate = _ca.c_str(); // kept by pointer, freed in close()
    } else
        mqtt_cfg.broker.verification.crt_bundle_attach = esp_crt_bundle_attach;
#endif
    if (!username.empty())mqtt_cfg.credentials.username = username.c_str();
    if (!password.empty())mqtt_cfg.credentials.authentication.password = password.c_str();
    auto willTopic = presenceTopic(); // copied by esp_mqtt_client_init
    mqtt_cfg.session.last_will.topic = willTopic.c_str();
    mqtt_cfg.session.last_will.msg = "offline";
    mqtt_cfg.session.last_will.qos = 1;
    mqtt_cfg.session.last_will.retain = 1;

    client = esp_mqtt_client_init(&mqtt_cfg);
    if (!client) {
        ESP_LOGE(TAG, "client init failed, heap %u", (unsigned) esp_get_free_heap_size());
        return false;
    }
    esp_mqtt_client_register_event(client, MQTT_EVENT_ANY, mqtt_event_handler, &MQTT);
    s_open = client;
    // fails without heap for the task: a client that never runs would sit "Running" forever
    if (esp_err_t e = esp_mqtt_client_start(client); e != ESP_OK) {
        ESP_LOGE(TAG, "client start failed (%s), heap %u", esp_err_to_name(e), (unsigned) esp_get_free_heap_size());
        s_open = nullptr;
        esp_mqtt_client_destroy(client); // also deletes its event loop with the handler
        client = nullptr;
        return false;
    }
    return true;
}

// After the drain: undo a re-arm by a handler that was past the gate, then free the client. Its events
// stay inert, so stop() cannot be held by our handlers; destroy() stops it and deletes its event loop.
static void destroyIdle(esp_mqtt_client_handle_t c, std::atomic<bool> &connected) {
    connected = false;
    removeLogCallback(mqttLogCallback);
    uint32_t t0 = millis();
    // stop's DISCONNECT skips the LWT; a disconnected client drops it
    esp_mqtt_client_publish(c, presenceTopic().c_str(), "offline", 0, 1, 1);
    esp_mqtt_client_destroy(c);
    uint32_t dt = millis() - t0;
    if (dt > 2000) ESP_LOGW(TAG, "client close took %lu ms", (unsigned long) dt);
    else ESP_LOGI(TAG, "client closed in %lu ms", (unsigned long) dt);
}

bool MqttService::reap() {
    if (!s_retired) return true;
    if (s_inPub.load() > 0) return false; // anyone counting in later finds the gate closed
    destroyIdle(s_retired, mqttConnected);
    s_retired = nullptr;
#if CONFIG_FUGU_WITH_HTTPS
    std::string().swap(s_retiredCa);
#endif
    mqttMsgHandlers.clear(); // its handler may have been iterating them
    ESP_LOGW(TAG, "retired client freed");
    return true;
}

void MqttService::reapRetired(bool restartOk) {
    if (reap() || !restartOk || (uint32_t) wallClockMs() - s_retiredMs < kRetiredMaxMs) return;
    s_retiredMs = (uint32_t) wallClockMs(); // retry at this pace if the restart is refused
    ESP_LOGE(TAG, "retired client busy %lu s, restarting", (unsigned long) (kRetiredMaxMs / 1000));
    systemRestart();
}

void MqttService::close() {
    auto *sc = scanDetach(), *so = s_scanOut;
    s_scanOut = nullptr;
    reap();
    if (client) {
        if (quiescePublish(mqttConnected, 100)) destroyIdle(client, mqttConnected);
        else { // a publish or handler is stuck in the SDK: any client call (even unregister) would wait on it
            s_retired = client;
            s_retiredMs = (uint32_t) wallClockMs();
#if CONFIG_FUGU_WITH_HTTPS
            s_retiredCa.swap(_ca);
#endif
            ESP_LOGE(TAG, "publish still in flight, client retired");
        }
        client = nullptr; // else a restart with empty broker_uri (init() early-returns) leaves it dangling
    }
#if CONFIG_FUGU_WITH_HTTPS
    std::string().swap(_ca);
#endif
    mqttConnected = false;
    removeLogCallback(mqttLogCallback); // drop the sink; stop may not fire MQTT_EVENT_DISCONNECTED
    if (!s_retired) mqttMsgHandlers.clear(); // onStart/preStart rebuilds subscriptions, so a restart honors conf
    if (sc) scanFinish(sc, "mqtt stopped"); // after the sink is gone: its publish could block on a stuck client
    if (so) scanFinish(so, "mqtt stopped");
}

bool MqttService::onStart() {
    close(); // a Failed service is started again without onStop()
    if (s_retired) { // a second client would contend for the same client ID
        ESP_LOGE(TAG, "previous client still busy, not starting");
        return false;
    }
    ConfFile conf{_confPath, /*no_warn_if_not_open*/ true};
    _configured = conf && !conf.getString("broker_uri", "").empty(); // set before a throw below
    if (!conf) {
        ESP_LOGI(TAG, "no mqtt.conf - mqtt idle");
        return true; // nothing configured: idle is OK, not Failed
    }
    try {
        if (preStart) preStart(conf); // charger BMS subscriptions + onConnected (wired by main.cpp)

        // Console-command input over MQTT (output is mirrored to pv/log/<hostname> by mqttLogCallback).
        if (conf.getByte("cmd_input", 0)) {
            subscribeTopic("pv/log/" + getHostname(true) + "/cmd", [](const char *data, int len) {
                consoleDispatchAsync(data, len, nullptr);
            });
        }
        if (init(conf)) return true; // connection is async; client task runs on its own
    } catch (...) {
        close();
        throw;
    }
    close();
    return false;
}

void MqttService::onStop() {
    close();
}

void MqttService::onTick() {
    if (s_scan && (s_scan->lost || esp_timer_get_time() >= s_scan->endUs)) {
        const bool lost = s_scan->lost;
        scanUnsubscribe(s_scan, mqttConnected);
        if (lost) scanFinish(scanDetach(), "disconnected");
        else s_scanOut = scanDetach();
    }
    if (s_scanOut && scanPrint(s_scanOut)) s_scanOut = nullptr;
    // Throttled periodic publish (HA power, etc.). The body is wired by main.cpp via tickHook to
    // keep mppt/home-assistant deps out of this TU; haMqttUpdate() itself no-ops until connected.
    if (!tickHook) return;
    auto now = wallClockMs();
    if (now - _lastTickMs < 3000) return;
    _lastTickMs = now;
    tickHook();
}

void MqttService::_invokeForTest(const std::string &topic, const char *data, int len) {
    auto h = mqttMsgHandlers.find(topic);
    assert(h != mqttMsgHandlers.end());
    h->second(data, len);
}

MqttService MQTT;


#undef TAG
