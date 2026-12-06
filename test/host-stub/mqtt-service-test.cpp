// Host test for MqttService (src/mqtt/mqtt.cpp) against a stubbed esp-mqtt client: restart, failed
// init/start, a throwing preStart, a CONNECTED event that lands while close() stops the client, and
// close() with a publish stuck in another task or in the event handler (retire, refuse, reap, restart).
//
// Build & run:
//   clang++ -std=gnu++20 -fexceptions -I test/host-stub/mqtt-stub -I test/host-stub -I src \
//       -o /tmp/mqtt-service-test test/host-stub/mqtt-service-test.cpp && /tmp/mqtt-service-test

#include <atomic>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <mutex>
#include <thread>
#include <cstdio>
#include <stdexcept>
#include <string>
#include <vector>

class String {
    std::string s;
public:
    String(const char *c = "") : s(c) {}
    String(std::string c) : s(std::move(c)) {}
    void trim() {}
    unsigned length() const { return s.size(); }
    const char *c_str() const { return s.c_str(); }
    friend String operator+(const String &a, const char *b) { return a.s + b; }
};
bool handleCommand(const String &, const char *) { return true; }
void consoleDispatchAsync(const char *, size_t, const char *) {}
static int g_markOk = 0, g_markErr = 0;
static std::string g_markCmd;
// a buffered console output (BLE log share 4 KiB, TLS 1 KiB) that drops what does not fit, drained per tick
struct OutModel {
    size_t cap = 0, backlog = 0, drops = 0;
    bool markOut = false;
    bool put(size_t n) {
        if (!cap) return true;
        if (backlog + n > cap) return ++drops, false;
        return backlog += n, true;
    }
};
static OutModel g_out;
static void outSink(const char *, unsigned short n) { g_out.put(n + 1); }
void logCmdResult(bool ok, const char *c, int64_t) {
    ++(ok ? g_markOk : g_markErr), g_markCmd = c;
    g_out.markOut = g_out.put(std::strlen(c) + 6);
}
void consoleFlush() {}
bool consolePace(size_t need, int64_t &) { return !g_out.cap || g_out.cap - g_out.backlog >= need + 256; }
const std::string &getHostname(bool) { static std::string h{"test"}; return h; }
float strntof(const char *d, int len) { // src/util.cpp
    char b[32];
    if (len <= 0 || len >= (int) sizeof b) return NAN;
    memcpy(b, d, len), b[len] = 0;
    char *e;
    const float f = strtof(b, &e);
    if (e == b) return NAN;
    while (isspace((unsigned char) *e)) ++e;
    return *e ? NAN : f;
}
static int g_restarts = 0;
void systemRestart() { ++g_restarts; }

#include "../../src/mqtt/mqtt.cpp"

time_us loopWallClockUs_ = 0;
volatile uint32_t loopWallTicks_ = 0;

// --- esp-mqtt stub ---
struct esp_mqtt_client {
    esp_event_handler_t h = nullptr;
    void *arg = nullptr;
    bool started = false;
};

static int g_live = 0, g_initFail = 0, g_startFail = 0, g_subs = 0;
static bool g_connectInFlight = false; // stop() waits for this connect, which then succeeds

const char *esp_err_to_name(esp_err_t) { return "ERR"; }
uint32_t esp_get_free_heap_size() { return 8000; }
static int64_t g_nowUs = 0;
int64_t esp_timer_get_time() { return g_nowUs; }
TaskHandle_t xTaskGetCurrentTaskHandle() { thread_local char self; return &self; }
void delay(uint32_t ms) { std::this_thread::sleep_for(std::chrono::milliseconds(ms)); }

// destroy() records what another task could still do with the client at that moment
static std::atomic<bool> g_pubHold{false}, g_pubInFlight{false};
static thread_local bool t_holdPub = false; // only this thread's publishes are held
static std::atomic<int> g_destroys{0};
static int g_destroyWithSink = 0, g_destroyConnected = 0, g_destroyInFlight = 0;
static bool logSinkRegistered() {
    for (auto &c: g_stubLogCbs) if (c.load()) return true;
    return false;
}

// esp_event's loop mutex: held while a handler runs; unregistering a handler waits for it
static std::recursive_mutex g_loopLock;
static void deliver(esp_mqtt_client *c, esp_mqtt_event_id_t id) {
    std::lock_guard<std::recursive_mutex> lk(g_loopLock);
    esp_mqtt_event_t ev{};
    ev.event_id = id;
    ev.client = c;
    if (c->h) c->h(c->arg, "MQTT_EVENTS", id, &ev);
}

esp_mqtt_client_handle_t esp_mqtt_client_init(const esp_mqtt_client_config_t *) {
    if (g_initFail > 0) { --g_initFail; return nullptr; }
    ++g_live;
    return new esp_mqtt_client;
}
esp_err_t esp_mqtt_client_register_event(esp_mqtt_client_handle_t c, esp_mqtt_event_id_t, esp_event_handler_t h, void *a) {
    c->h = h;
    c->arg = a;
    return ESP_OK;
}
esp_err_t esp_mqtt_client_unregister_event(esp_mqtt_client_handle_t c, esp_mqtt_event_id_t, esp_event_handler_t) {
    std::lock_guard<std::recursive_mutex> lk(g_loopLock);
    c->h = nullptr;
    return ESP_OK;
}
esp_err_t esp_mqtt_client_start(esp_mqtt_client_handle_t c) {
    if (g_startFail > 0) { --g_startFail; return ESP_FAIL; }
    c->started = true;
    return ESP_OK;
}
// esp-mqtt's API lock: publish, disconnect and stop take it (stop also waits for the task without a timeout)
static std::recursive_mutex g_apiLock;
esp_err_t esp_mqtt_client_stop(esp_mqtt_client_handle_t c) {
    std::lock_guard<std::recursive_mutex> lk(g_apiLock);
    if (!c->started) return ESP_FAIL;
    if (g_connectInFlight) { // the task holds the API lock while connecting; CONNECTED is dispatched first
        g_connectInFlight = false;
        deliver(c, MQTT_EVENT_CONNECTED);
    }
    c->started = false; // the task exits without a DISCONNECTED event
    return ESP_OK;
}
esp_err_t esp_mqtt_client_disconnect(esp_mqtt_client_handle_t) {
    std::lock_guard<std::recursive_mutex> lk(g_apiLock);
    return ESP_OK;
}
esp_err_t esp_mqtt_client_destroy(esp_mqtt_client_handle_t c) {
    if (c->started) esp_mqtt_client_stop(c); // as esp-mqtt does
    ++g_destroys;
    g_destroyWithSink += logSinkRegistered();
    g_destroyConnected += MQTT.isConnected();
    g_destroyInFlight += g_pubInFlight.load();
    --g_live;
    delete c;
    return ESP_OK;
}
static std::atomic<bool> g_subHold{false}, g_subInFlight{false};
int esp_mqtt_client_subscribe(esp_mqtt_client_handle_t, const char *, int) {
    if (g_subHold && t_holdPub) { // a subscribe blocked on a full socket
        g_subInFlight = true;
        while (g_subHold) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        g_subInFlight = false;
    }
    return ++g_subs;
}
static std::vector<std::string> g_unsubs;
int esp_mqtt_client_unsubscribe(esp_mqtt_client_handle_t, const char *t) {
    g_unsubs.emplace_back(t);
    return 1;
}
static std::string g_pubData; // last published payload, as esp-mqtt sends it (len 0 = strlen)
int esp_mqtt_client_publish(esp_mqtt_client_handle_t, const char *topic, const char *d, int len, int, int) {
    std::lock_guard<std::recursive_mutex> lk(g_apiLock);
    // a log mirror publish on another task that takes a while (API lock, socket write)
    if (g_pubHold && t_holdPub && !std::strncmp(topic, "pv/log/", 7)) {
        g_pubInFlight = true;
        while (g_pubHold) std::this_thread::sleep_for(std::chrono::milliseconds(1));
        g_pubInFlight = false;
        return 0;
    }
    g_pubData.assign(d, len ? (size_t) len : std::strlen(d));
    return 0;
}

// --- test helpers ---
namespace {

struct PathPeek : MqttService {
    static void set(MqttService &m, const char *p) { m.*(&PathPeek::_confPath) = p; }
};

const char *kConf = "/tmp/_fugu_mqtt_service_test.conf";
int g_bmsSubs = 0;      // preStart runs
bool g_preThrow = false;

void setup() {
    FILE *f = std::fopen(kConf, "w");
    std::fputs("broker_uri=mqtt://127.0.0.1:1883\n", f);
    std::fclose(f);
    PathPeek::set(MQTT, kConf);
    MQTT.preStart = [](const ConfFile &) {
        ++g_bmsSubs;
        MQTT.subscribeTopic("bms/cell_max", [](const char *, int) {});
        if (g_preThrow) throw std::runtime_error("preStart");
        MQTT.subscribeTopic("bms/ibat", [](const char *, int) {});
    };
}

void connect() { deliver(MQTT.client, MQTT_EVENT_CONNECTED); }

// healthy, connected service
void fresh() {
    MQTT.stop();
    g_initFail = g_startFail = 0;
    g_connectInFlight = g_preThrow = false;
    assert(MQTT.start());
    connect();
    assert(MQTT.isConnected() && MQTT.statusDetail() == "connected");
}

// a restart that hits a successful in-flight connect (2026-11-16): the late CONNECTED must not stick
void test_restart_races_connect() {
    fresh();
    MQTT.client->started = true;
    g_connectInFlight = true;
    int subs = g_bmsSubs;
    bool ok = MQTT.restart();
    std::printf("restart racing a connect: %s, state %s, detail '%s'\n", ok ? "ok" : "FAILED",
                stateStr(MQTT.state()), MQTT.statusDetail().c_str());
    assert(ok && MQTT.state() == ServiceState::Running);
    assert(g_bmsSubs == subs + 1); // preStart re-subscribed
    assert(!MQTT.isConnected());   // the new client has not connected yet
    connect();
    assert(MQTT.isConnected());
}

// (a) client init fails once (low heap), then heap recovers: the retry brings it back
void test_init_fails_once() {
    fresh();
    g_initFail = 1;
    assert(!MQTT.restart());
    assert(MQTT.state() == ServiceState::Failed && !MQTT.client && MQTT.statusDetail().empty());
    assert(MQTT.configured()); // the network guard still counts it as down
    ServiceManager mgr;
    mgr.registerService(&MQTT);
    assert(mgr.startEnabledNetworkServices() == 1);
    assert(MQTT.state() == ServiceState::Running && MQTT.client);
    connect();
    assert(MQTT.isConnected() && g_live == 1);
}

// (b) start fails after the flag was set: CONNECTED lands during close(), then the task cannot start
void test_start_fails_after_flag_set() {
    fresh();
    g_connectInFlight = true;
    g_startFail = 1;
    assert(!MQTT.restart());
    std::printf("after failed start: state %s, detail '%s', client %p\n", stateStr(MQTT.state()),
                MQTT.statusDetail().c_str(), (void *) MQTT.client);
    assert(MQTT.statusDetail().empty() && !MQTT.isConnected() && g_live == 0);
    bool ok = MQTT.start(); // what the 30 s retry does
    std::printf("retry: %s\n", ok ? "ok" : "FAILED");
    assert(ok && MQTT.state() == ServiceState::Running);
}

// (c) preStart throws half-way: Failed, nothing allocated, still counted as configured, retryable
void test_prestart_throws() {
    fresh();
    g_preThrow = true;
    assert(!MQTT.restart());
    assert(MQTT.state() == ServiceState::Failed && !MQTT.client && g_live == 0);
    std::printf("preStart threw: configured=%d\n", MQTT.configured());
    assert(MQTT.configured());
    g_preThrow = false;
    assert(MQTT.start() && MQTT.client);
    connect();
    assert(MQTT.isConnected());
}

// (e) the incident state: flag true, client null, state Failed. restart() must succeed.
void test_incident_state_restart() {
    fresh();
    g_initFail = 1;
    assert(!MQTT.restart());                 // Failed, client null
    esp_mqtt_client stale;                   // a late CONNECTED from the destroyed client sets the flag
    esp_mqtt_event_t ev{};
    ev.event_id = MQTT_EVENT_CONNECTED;
    ev.client = &stale;
    MQTT._handleEvent("MQTT_EVENTS", MQTT_EVENT_CONNECTED, &ev);
    std::printf("incident state: state %s, detail '%s', client %p\n", stateStr(MQTT.state()),
                MQTT.statusDetail().c_str(), (void *) MQTT.client);
    const bool detailOk = MQTT.statusDetail().empty() && !MQTT.isConnected(); // no "connected" when Failed
    bool ok = MQTT.restart();
    std::printf("svc restart mqtt: %s\n", ok ? "ok" : "FAILED");
    assert(detailOk);
    assert(ok && MQTT.state() == ServiceState::Running && MQTT.client);
}

// a Failed service whose tick threw keeps its client; it must not report "connected"
void test_failed_with_live_client_not_connected() {
    fresh();
    MQTT.tickHook = [] { throw std::runtime_error("tick"); };
    setWallClockUs(wallClockUs() + 10000000); // past the 3 s tick throttle
    MQTT.tick();
    MQTT.tickHook = nullptr;
    assert(MQTT.state() == ServiceState::Failed);
    assert(MQTT.client && MQTT.statusDetail().empty() && !MQTT.isConnected());
}

// a dropped DISCONNECTED (no heap for the event copy) is corrected by the next BEFORE_CONNECT
void test_before_connect_clears_flag() {
    fresh();
    deliver(MQTT.client, MQTT_EVENT_BEFORE_CONNECT);
    assert(!MQTT.isConnected());
}

// a binary payload with an embedded NUL arrives with its full length; text still uses strlen
void test_publish_binary_len() {
    fresh();
    const char bin[] = {0, 2, 'a', 0, 'b'};
    assert(MQTT.publish("t", bin, sizeof bin, 0, false));
    assert(g_pubData == std::string(bin, sizeof bin));
    assert(MQTT.publish("t", "txt", 0, false) && g_pubData == "txt");
    deliver(MQTT.client, MQTT_EVENT_DISCONNECTED);
    assert(!MQTT.publish("t", bin, sizeof bin, 0, false));
}

// flat 2026-11-29: the client was destroyed while the log mirror could still pass its connected check.
// At destroy time the sink must be gone and the service must not report connected, also when a
// CONNECTED event lands during stop() and re-arms both.
void test_close_order() {
    fresh();
    MQTT.client->started = true;
    g_connectInFlight = true;
    g_destroyWithSink = g_destroyConnected = 0;
    const int d = g_destroys;
    MQTT.stop();
    std::printf("close: destroys %d, with log sink %d, connected %d\n", g_destroys - d, g_destroyWithSink,
                g_destroyConnected);
    assert(g_destroys == d + 1);
    assert(g_destroyWithSink == 0 && g_destroyConnected == 0);
    assert(!logSinkRegistered());
}

// a log line being mirrored on another task while the service stops: the client outlives that publish
void test_close_waits_for_publish() {
    fresh();
    assert(logSinkRegistered());
    LogCallback cb = nullptr;
    for (auto &c: g_stubLogCbs) if (c.load()) cb = c.load();
    g_destroyInFlight = 0;
    const int d = g_destroys;
    g_pubHold = true;
    std::thread logger([cb] {
        t_holdPub = true;
        cb("I (1) main: line\n", 18);
    });
    for (int i = 0; !g_pubInFlight && i < 2000; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    assert(g_pubInFlight);
    std::thread stopper([] { MQTT.stop(); });
    std::this_thread::sleep_for(std::chrono::milliseconds(100));
    const int early = g_destroys - d;
    g_pubHold = false;
    logger.join();
    stopper.join();
    std::printf("publish in flight: destroyed during it %d, after %d, live %d\n", early, g_destroys - d, g_live);
    assert(early == 0 && g_destroyInFlight == 0);
    assert(g_destroys == d + 1 && g_live == 0);
}

// a publish stuck in the SDK (holding its API lock): close() must not wait on that lock. It returns within
// its 1 s wait with the gate closed and leaves the client to the publisher
void test_close_bounded_with_stuck_publish() {
    fresh();
    LogCallback cb = nullptr;
    for (auto &c: g_stubLogCbs) if (c.load()) cb = c.load();
    auto *stuck = MQTT.client;
    const int d = g_destroys;
    g_pubHold = true;
    std::thread logger([cb] {
        t_holdPub = true;
        cb("I (1) main: line\n", 18);
    });
    for (int i = 0; !g_pubInFlight && i < 2000; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    assert(g_pubInFlight);
    std::atomic<bool> closed{false};
    const auto t0 = std::chrono::steady_clock::now();
    std::thread stopper([&closed] { MQTT.stop(); closed = true; });
    for (int i = 0; !closed && i < 3500; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    const bool sink = logSinkRegistered(), conn = MQTT.isConnected(), wasClosed = closed;
    g_pubHold = false;
    logger.join();
    stopper.join();
    std::printf("stuck publish: close returned %d after %lld ms, sink %d, connected %d, destroyed %d\n", wasClosed,
                (long long) ms, sink, conn, g_destroys - d);
    assert(wasClosed && ms < 2000);
    assert(!sink && !conn && g_destroys == d && !MQTT.client);
    assert(g_live == 1 && stuck->h); // retired, not destroyed
    MQTT.reapRetired(true);              // its publish returned: freed
    assert(g_destroys == d + 1 && g_live == 0);
}

// esp-mqtt runs handlers on its task under the event loop mutex. On CONNECTED the log sink's boot-log
// replay publishes from inside the handler; if that publish is stuck, close() must still return without
// waiting on the loop mutex (unregister) or the API lock, and the late rest of the handler stays inert.
static std::thread connectWithStuckReplay() {
    MQTT.stop();
    g_initFail = g_startFail = 0;
    g_connectInFlight = g_preThrow = false;
    assert(MQTT.start());
    g_pubHold = true;
    g_stubReplay = "I (1) boot: replay\n";
    auto *c = MQTT.client;
    std::thread task([c] {
        t_holdPub = true;
        deliver(c, MQTT_EVENT_CONNECTED);
    });
    for (int i = 0; !g_pubInFlight && i < 2000; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    assert(g_pubInFlight);
    return task;
}

void test_close_with_stuck_event_handler() {
    std::thread task = connectWithStuckReplay();
    const int d = g_destroys;
    std::atomic<bool> closed{false};
    const auto t0 = std::chrono::steady_clock::now();
    std::thread stopper([&closed] { MQTT.stop(); closed = true; });
    for (int i = 0; !closed && i < 2200; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    const bool wasClosed = closed;
    g_pubHold = false;
    task.join();
    stopper.join();
    g_stubReplay = nullptr;
    std::printf("stuck handler: close returned %d after %lld ms, live %d\n", wasClosed, (long long) ms, g_live);
    assert(wasClosed && ms < 2000);
    assert(g_destroys == d && g_live == 1);
    g_destroyWithSink = 0;
    MQTT.reapRetired(true);
    assert(g_destroys == d + 1 && g_live == 0 && g_destroyWithSink == 0 && !logSinkRegistered());
}

// after a retire: no second client with the same ID while the old one is busy; freed once it drains,
// then a start brings a single client back. A client that never drains requests a restart after 60 s.
void test_restart_after_retire() {
    fresh();
    auto *old = MQTT.client;
    LogCallback cb = nullptr;
    for (auto &c: g_stubLogCbs) if (c.load()) cb = c.load();
    g_pubHold = true;
    std::thread task([cb] {
        t_holdPub = true;
        cb("I (1) main: line\n", 18);
    });
    for (int i = 0; !g_pubInFlight && i < 2000; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    assert(g_pubInFlight);
    MQTT.stop();
    const int subs = g_subs;
    for (auto id: {MQTT_EVENT_CONNECTED, MQTT_EVENT_DATA, MQTT_EVENT_DISCONNECTED}) deliver(old, id); // late events
    const bool inert = g_subs == subs && !logSinkRegistered();
    const bool startedBusy = MQTT.start(); // the 30 s retry
    const int liveBusy = g_live;
    const auto st = MQTT.state();
    const int r = g_restarts;
    MQTT.reapRetired(true);
    const bool earlyRestart = g_restarts != r;
    setWallClockUs(wallClockUs() + 61000000);
    MQTT.reapRetired(false); // e.g. during a flash write: wait
    const bool unsafeRestart = g_restarts != r;
    MQTT.reapRetired(true);
    const int restarts = g_restarts - r;
    MQTT.reapRetired(true); // paced: not again at once
    const int again = g_restarts - r;
    g_pubHold = false;
    task.join();
    std::printf("retired busy: start %d, state %s, live %d, restarts %d/%d (early %d)\n", startedBusy, stateStr(st),
                liveBusy, restarts, again, earlyRestart);
    assert(!startedBusy && st == ServiceState::Failed && liveBusy == 1 && !MQTT.client);
    assert(inert && !earlyRestart && !unsafeRestart && restarts == 1 && again == 1);
    assert(MQTT.start() && g_live == 1 && MQTT.client); // reaped by close(), then one new client
    connect();
    assert(MQTT.isConnected());
}

// a CONNECTED handler blocked in a subscribe gets its client retired: the topic map it iterates must survive
// until the reap, and it must not mark itself connected or re-arm the log sink
void test_retire_during_subscribe() {
    fresh();
    auto *c = MQTT.client;
    g_subHold = true;
    std::thread task([c] {
        t_holdPub = true;
        deliver(c, MQTT_EVENT_CONNECTED);
    });
    for (int i = 0; !g_subInFlight && i < 2000; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    assert(g_subInFlight);
    MQTT.stop();
    g_subHold = false;
    task.join();
    std::printf("retired in subscribe: connected %d, sink %d\n", MQTT.isConnected(), logSinkRegistered());
    assert(!MQTT.isConnected() && !logSinkRegistered());
    MQTT.reapRetired(false); // the network loop's call while the service stays stopped
    assert(g_live == 0);
    assert(MQTT.start() && g_live == 1);
}

void data(const char *topic, const char *payload, bool retain = false, int offset = 0) {
    std::lock_guard<std::recursive_mutex> lk(g_loopLock);
    esp_mqtt_event_t ev{};
    ev.event_id = MQTT_EVENT_DATA;
    ev.client = MQTT.client;
    ev.topic = (char *) topic;
    ev.topic_len = (int) std::strlen(topic);
    ev.data = (char *) payload;
    ev.data_len = (int) std::strlen(payload);
    ev.retain = retain;
    ev.current_data_offset = offset;
    MQTT.client->h(MQTT.client->arg, "MQTT_EVENTS", MQTT_EVENT_DATA, &ev);
}

int g_cellCalls = 0;

bool match(const char *f, const char *t) { return topicMatch(f, t, t + std::strlen(t)); }

// mqtt scan: own handlers keep working (no retained replays, no overlapping duplicates), own filters stay
void test_scan() {
    assert(match("#", "a/b") && match("a/#", "a") && match("a/#", "a/b/c") && match("a/+/c", "a/b/c"));
    assert(match("+/+", "a/b") && match("a/+", "a/") && match("+", ""));
    assert(!match("a/+", "a/b/c") && !match("a/b", "a/bc") && !match("a/bc", "a/b") && !match("#", "$SYS/x"));
    assert(!match("+/x", "$SYS/x") && match("$SYS/#", "$SYS/x") && !match("a/+/c", "a/b"));
    for (const char *bad: {"", "a/#/b", "a#", "a+", "+a/b", "a/b+"}) assert(!validFilter(bad));
    for (const char *ok: {"#", "+", "a/+/c", "/a", "a//b", "+/#"}) assert(validFilter(ok));

    MQTT.stop();
    assert(!std::strcmp(MQTT.scanStart(5, "#", "mqtt scan"), "mqtt not connected"));
    fresh();
    MQTT.subscribeTopic("bms/cell_max", [](const char *, int) { ++g_cellCalls; });
    assert(!std::strcmp(MQTT.scanStart(5, "a/#/b", "mqtt scan 5 a/#/b"), "invalid topic filter"));
    g_unsubs.clear();
    g_markOk = g_markErr = 0;
    g_nowUs = 1000000;
    assert(!MQTT.scanStart(5, "#", "mqtt scan 5"));
    assert(!std::strcmp(MQTT.scanStart(5, "#", "mqtt scan"), "busy"));
    int calls = g_cellCalls;
    data("bms/cell_max", "3.401", true); // the scan's retained replay
    assert(g_cellCalls == calls);
    data("bms/cell_max", "3.402");
    data("bms/cell_max", "3.402"); // the overlapping subscription's copy
    assert(g_cellCalls == calls + 1);
    data("bms/cell_max", "3.403");
    assert(g_cellCalls == calls + 2);
    g_nowUs += 300000;
    data("bms/cell_max", "3.403"); // a later frame with the same value
    assert(g_cellCalls == calls + 3);
    data("$SYS/broker/uptime", "1");
    data("big/payload", "\001abcdefghijklmnopqrstuvwxyz0123456789"); // not a number: left out
    data("homeassistant/sensor/x/config", "1"); // discovery: left out
    data("sw/state", "ON");
    data("num/long", "1234567890.12345678901234");
    data("num/long", "tail", false, 1024); // a continuation chunk
    assert(s_scan && s_scan->n == 2 && !std::strcmp(s_scan->e[1], "1234567890.1234567890123"));
    for (int i = 0; i < 60; ++i) data(("t/" + std::to_string(i)).c_str(), "1");
    assert(s_scan->n == 48 && s_scan->full);
    MQTT.onTick();
    assert(s_scan && !g_markOk); // still running
    g_nowUs += 5000000;
    MQTT.onTick();
    assert(!s_scan && !g_markOk); // printing, 4 lines per tick
    for (int i = 0; i < 12 && !g_markOk; ++i) MQTT.onTick();
    assert(g_markOk == 1 && g_markCmd == "mqtt scan 5");
    assert(g_unsubs.size() == 1 && g_unsubs[0] == "#");
    data("bms/cell_max", "3.404", true); // a reconnect's replay reaches the handler again
    assert(g_cellCalls == calls + 4);

    // the filter is our own topic: stays subscribed
    assert(!MQTT.scanStart(1, "bms/cell_max", "mqtt scan 1 bms/cell_max"));
    g_nowUs += 1000000;
    MQTT.onTick();
    assert(g_markOk == 2 && g_unsubs.size() == 1);

    // the service stops first: ERR
    assert(!MQTT.scanStart(5, "bms/#", "mqtt scan 5 bms/#"));
    MQTT.stop();
    assert(!s_scan && g_markErr == 1 && g_markCmd == "mqtt scan 5 bms/#");

    // up to 4 filters: each subscribed, matched and unsubscribed, an own one kept
    fresh();
    g_unsubs.clear();
    assert(!std::strcmp(MQTT.scanStart(5, "a/# b c d e", "x"), "invalid topic filter"));
    assert(!std::strcmp(MQTT.scanStart(5, "a/# b/#/c", "x"), "invalid topic filter"));
    const int subs0 = g_subs;
    assert(!MQTT.scanStart(5, "+/soc/# bms/cell_max  +/temperatures/+", "mqtt scan 5 +/soc/# bms/cell_max +/temperatures/+"));
    assert(g_subs == subs0 + 3);
    data("p/soc/current", "5");
    data("p/temperatures/1", "20");
    data("p/cell_voltages/max", "3.3");
    data("bms/cell_max", "3.4");
    assert(s_scan->n == 3);
    g_nowUs += 5000000;
    MQTT.onTick();
    while (s_scanOut) MQTT.onTick();
    assert(g_unsubs.size() == 2 && g_unsubs[0] == "+/soc/#" && g_unsubs[1] == "+/temperatures/+");

    // cancelled (another command on the line failed): no marker, unsubscribed
    fresh();
    assert(!MQTT.scanStart(5, "x/#", "mqtt scan 5 x/#;bad"));
    MQTT.scanCancel();
    assert(!s_scan && g_markOk == 3 && g_markErr == 1 && g_unsubs.back() == "x/#");
}

// the largest result (48 x 96-char topic + 24-char payload) through a 4 KiB (BLE) and a 1 KiB (TLS) output:
// printed over several ticks, nothing dropped, the OK marker delivered
void test_scan_paced() {
    for (size_t cap: {4096u, 1024u}) {
        fresh();
        g_markOk = g_markErr = 0;
        assert(!MQTT.scanStart(5, "#", "mqtt scan 5"));
        for (int i = 0; i < 50; ++i) {
            char t[97];
            std::snprintf(t, sizeof t, "%02d/%s", i, std::string(93, 'x').c_str());
            data(t, "1234567890.1234567890123");
        }
        assert(s_scan->n == 48 && s_scan->full);
        g_out = OutModel{cap};
        addLogCallback(outSink, false);
        g_stubUartToSinks = true;
        g_nowUs += 5000000;
        int ticks = 0;
        for (; ticks < 200 && !g_markOk; ++ticks) {
            MQTT.onTick();
            g_out.backlog -= std::min<size_t>(g_out.backlog, 244); // one notify per tick
        }
        g_stubUartToSinks = false;
        removeLogCallback(outSink);
        std::printf("scan paced, %zu B output: %d ticks, %zu drops, marker %s\n", cap, ticks, g_out.drops,
                    g_out.markOut ? "out" : "dropped");
        assert(g_markOk == 1 && g_out.drops == 0 && g_out.markOut && ticks > 1);
        g_out = OutModel{};
        assert(!MQTT.scanStart(5, "#", "x")); // printed and freed: not busy
        MQTT.scanCancel();
    }
    // stopped while printing: ERR
    fresh();
    g_markOk = g_markErr = 0;
    assert(!MQTT.scanStart(5, "#", "mqtt scan 5"));
    for (int i = 0; i < 20; ++i) data(("t/" + std::to_string(i)).c_str(), "1");
    g_out = OutModel{1024};
    addLogCallback(outSink, false);
    g_stubUartToSinks = true;
    g_nowUs += 5000000;
    MQTT.onTick();
    assert(!std::strcmp(MQTT.scanStart(5, "#", "x"), "busy"));
    MQTT.stop();
    g_stubUartToSinks = false;
    removeLogCallback(outSink);
    g_out = OutModel{};
    assert(g_markOk == 0 && g_markErr == 1);
}

// a stop during a scan while a log publish is stuck in the SDK: the scan's ERR must not be mirrored through
// the client being stopped, so close() stays bounded
void test_scan_stop_with_stuck_publish() {
    fresh();
    LogCallback cb = nullptr;
    for (auto &c: g_stubLogCbs) if (c.load()) cb = c.load();
    g_markErr = 0;
    assert(!MQTT.scanStart(5, "bms/#", "mqtt scan 5 bms/#"));
    g_pubHold = true;
    std::thread logger([cb] {
        t_holdPub = true;
        cb("I (1) main: line\n", 18);
    });
    for (int i = 0; !g_pubInFlight && i < 2000; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    assert(g_pubInFlight);
    g_stubUartToSinks = true;
    std::atomic<bool> closed{false};
    const auto t0 = std::chrono::steady_clock::now();
    std::thread stopper([&closed] { MQTT.stop(); closed = true; });
    for (int i = 0; !closed && i < 2500; ++i) std::this_thread::sleep_for(std::chrono::milliseconds(1));
    const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(std::chrono::steady_clock::now() - t0).count();
    const bool wasClosed = closed;
    g_pubHold = false;
    logger.join();
    stopper.join();
    g_stubUartToSinks = false;
    std::printf("scan stop, stuck publish: close returned %d after %lld ms\n", wasClosed, (long long) ms);
    assert(wasClosed && ms < 2000);
    assert(!s_scan && g_markErr == 1);
    MQTT.reapRetired(true);
    assert(g_live == 0);
}

// a reconnect during a scan: the scan ends with ERR, the reconnect's retained replay reaches the handlers
void test_scan_disconnect() {
    fresh();
    g_cellCalls = 0;
    MQTT.subscribeTopic("bms/cell_max", [](const char *, int) { ++g_cellCalls; });
    g_markOk = g_markErr = 0;
    assert(!MQTT.scanStart(5, "bms/#", "mqtt scan 5 bms/#"));
    data("bms/cell_max", "3.401", true); // the scan's replay: already handled
    assert(g_cellCalls == 0);
    deliver(MQTT.client, MQTT_EVENT_DISCONNECTED);
    deliver(MQTT.client, MQTT_EVENT_BEFORE_CONNECT);
    connect();
    data("bms/cell_max", "3.402", true); // the reconnect's replay
    std::printf("scan disconnect: handler calls %d\n", g_cellCalls);
    assert(g_cellCalls == 1);
    data("bms/cell_max", "3.402"); // no duplicate filter left
    assert(g_cellCalls == 2);
    MQTT.onTick();
    assert(!s_scan && g_markErr == 1 && g_markOk == 0);
}

} // namespace

int main(int argc, char **argv) {
    setup();
    // optional argv[1]: run only the test whose name contains it
    const struct { const char *name; void (*fn)(); } tests[] = {
            {"restart_races_connect", test_restart_races_connect},
            {"init_fails_once", test_init_fails_once},
            {"start_fails_after_flag_set", test_start_fails_after_flag_set},
            {"prestart_throws", test_prestart_throws},
            {"incident_state_restart", test_incident_state_restart},
            {"failed_with_live_client", test_failed_with_live_client_not_connected},
            {"before_connect_clears_flag", test_before_connect_clears_flag},
            {"publish_binary_len", test_publish_binary_len},
            {"close_order", test_close_order},
            {"close_waits_for_publish", test_close_waits_for_publish},
            {"close_bounded_with_stuck_publish", test_close_bounded_with_stuck_publish},
            {"close_with_stuck_event_handler", test_close_with_stuck_event_handler},
            {"restart_after_retire", test_restart_after_retire},
            {"retire_during_subscribe", test_retire_during_subscribe},
            {"scan", test_scan},
            {"scan_paced", test_scan_paced},
            {"scan_stop_with_stuck_publish", test_scan_stop_with_stuck_publish},
            {"scan_disconnect", test_scan_disconnect},
    };
    for (auto &t: tests)
        if (argc < 2 || std::strstr(t.name, argv[1])) {
            std::printf("--- %s\n", t.name);
            t.fn();
        }
    MQTT.stop();
    assert(g_live == 0);
    std::remove(kConf);
    std::printf("mqtt-service-test: all passed\n");
    return 0;
}
