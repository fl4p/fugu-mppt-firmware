// BMS feed ownership (src/ble/bms_adv_own.h) against the charger's accepted-value count (BmsFeed::gen):
// a feed that only sends rejected values counts as silent, the advert path writes without counting.
#include <cassert>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <optional>
using std::min;
using std::max;
#include "mock.h"
#include "charge/charger.h"
#include "ble/bms_adv_own.h"

time_us loopWallClockUs_ = 0;
MqttService MQTT;
void MqttService::subscribeTopic(const std::string &, MqttMsgCallback) {}
bool MqttService::init(const ConfFile &) { return true; }
void MqttService::close() {}
bool MqttService::onStart() { return false; }
void MqttService::onStop() {}
void MqttService::onTick() {}
void MqttService::_handleEvent(esp_event_base_t, int32_t, void *) {}
void MqttService::_invokeForTest(const std::string &, const char *, int) {}
float strntof(const char *dat, int len) { return strtof(std::string(dat, len).c_str(), nullptr); }
volatile uint32_t loopWallTicks_ = 0;

static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("  FAIL: " __VA_ARGS__); printf("\n"); ++g_fail; } } while (0)

using bms_adv::Owner;
static constexpr uint32_t TAKEOVER = 30;
static uint32_t gen() { return bmsFeed().gen.load(); }

static void rejected(BatteryCharger &c) {
    const float nan = std::nanf("");
    CHECK(!c.bmsVcellHigh(nan) && !c.bmsVcellHigh(0.f) && !c.bmsVcellHigh(-3.3f), "vcell rejected");
    CHECK(!c.bmsIbat(nan) && !c.bmsIbat(INFINITY), "ibat rejected");
    CHECK(!c.bmsTemp(0, nan), "temp rejected");
    CHECK(!c.bmsCharge(-1.f) && !c.bmsCharge(nan), "charge rejected");
    CHECK(!c.bmsCellDelta(-0.01f) && !c.bmsCellDelta(nan), "delta rejected");
    CHECK(!c.bmsVpack(0.f) && !c.bmsVpack(nan), "vpack rejected");
    c.bmsCapacity(280.f);
}

static void advert(BatteryCharger &c) {
    bmsFeed().adv = true;
    c.bmsVcellHigh(3.35f);
    c.bmsIbat(5.f);
    bmsFeed().adv = false;
}

static void test_gen_counts_accepted_feed_values_only() {
    BatteryCharger c;
    const uint32_t g0 = gen();
    rejected(c);
    CHECK(gen() == g0, "rejected values counted: %u", (unsigned) (gen() - g0));
    advert(c);
    CHECK(gen() == g0, "advert writes counted: %u", (unsigned) (gen() - g0));
    CHECK(c.bmsVcellHigh(3.3f) && c.bmsIbat(-2.f) && c.bmsTemp(1, 20.f) && c.bmsCharge(100.f)
          && c.bmsCellDelta(0.01f) && c.bmsVpack(26.5f), "valid values accepted");
    CHECK(gen() == g0 + 6, "accepted: +%u, want +6", (unsigned) (gen() - g0));
}

// feed: valid until t=10, then only rejected values; advert frames every tick
static void test_rejected_feed_is_taken_over_and_handed_back() {
    BatteryCharger c;
    Owner o;
    int takenAt = -1;
    for (uint32_t t = 1; t <= 60; ++t) {
        if (t <= 10) c.bmsVcellHigh(3.3f);
        else rejected(c);
        CHECK(o.tick(gen(), t, true) == Owner::KEPT, "t=%u tick", (unsigned) t);
        const auto r = o.take(gen(), t, TAKEOVER);
        if (r == Owner::TAKEN) {
            if (takenAt < 0) takenAt = (int) t;
            advert(c);
        } else CHECK(r == Owner::NOT_TAKEN && takenAt < 0, "t=%u take=%d", (unsigned) t, r);
    }
    CHECK(takenAt == 10 + (int) TAKEOVER + 1, "taken at t=%d, want %u", takenAt, (unsigned) (10 + TAKEOVER + 1));
    CHECK(o.owning, "owning after rejected-only feed");

    c.bmsVcellHigh(3.31f); // the feed recovers
    CHECK(o.tick(gen(), 61, true) == Owner::FEED_BACK && !o.owning, "handed back on one accepted value");
    CHECK(o.take(gen(), 62, TAKEOVER) == Owner::NOT_TAKEN, "not retaken right after");
}

// an Owner that has seen the feed's count at t=0
static Owner quiet() { return Owner{gen(), 0, false}; }

static void test_first_count_is_a_write() {
    BatteryCharger c;
    c.bmsVcellHigh(3.3f);
    Owner o;
    CHECK(o.take(gen(), 100, TAKEOVER) == Owner::NOT_TAKEN, "a count seen first counts as a write now");
    CHECK(o.take(gen(), 131, TAKEOVER) == Owner::TAKEN, "taken after TAKEOVER");
}

static void test_take_hands_back_before_tick() {
    BatteryCharger c;
    Owner o = quiet();
    CHECK(o.take(gen(), 100, TAKEOVER) == Owner::TAKEN, "silent feed taken");
    c.bmsIbat(1.f);
    CHECK(o.take(gen(), 101, TAKEOVER) == Owner::HANDED_BACK && !o.owning, "frame after a feed write hands back");
}

static void test_stale_frames_stop() {
    Owner o = quiet();
    CHECK(o.take(gen(), 100, TAKEOVER) == Owner::TAKEN, "taken");
    CHECK(o.tick(gen(), 101, true) == Owner::KEPT, "kept while valid");
    CHECK(o.tick(gen(), 300, false) == Owner::STOPPED && !o.owning, "stopped when the cell voltage expires");
    CHECK(o.tick(gen(), 301, false) == Owner::KEPT, "no repeat");
}

int main() {
    test_gen_counts_accepted_feed_values_only();
    test_rejected_feed_is_taken_over_and_handed_back();
    test_first_count_is_a_write();
    test_take_hands_back_before_tick();
    test_stale_frames_stop();
    if (g_fail) {
        printf("bms-feed-test: %d FAILED\n", g_fail);
        return 1;
    }
    printf("bms-feed-test OK\n");
    return 0;
}
