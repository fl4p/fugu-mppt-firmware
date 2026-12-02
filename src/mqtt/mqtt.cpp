#include <Arduino.h> // String
#if CONFIG_FUGU_WITH_HTTPS
#include <esp_crt_bundle.h>
#endif
#include "mqtt.h"
#include "conf/conf.h"
#include "../util.h"
#include "console/console.h"

#include "HAMqttDevice.h"
#include "console/logging.h"
#include "tele/telemetry.h"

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
                if (handler != mqttMsgHandlers.end()) {
                    handler->second(event->data, event->data_len);
                } else {
                    ESP_LOGW(TAG, "no handler for topic %s", event->topic);
                }
            }
            break;
        case MQTT_EVENT_ERROR:
            ESP_LOGI(TAG, "MQTT_EVENT_ERROR");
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
    mqtt_cfg.task.stack_size = 8192; // default ~6 KB overflows during the transport-error storm on WiFi teardown
#if CONFIG_FUGU_WITH_HTTPS
    if (auto ca = conf.getString("ca_file", ""); !ca.empty() && brokerUri.starts_with("mqtts:")) {
        if (ca[0] != '/') ca = "/littlefs/conf/" + ca;
        FILE *f = fopen(ca.c_str(), "r");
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
