// Host test for charger.conf bat_c=auto (BatteryCharger::setCapacity, mqtt.conf bat_capacity_topic) and the
// iout_max / iout_lim_topic renames (old names ibat_max / ibat_lim_topic still read).
//
//   clang++ -std=gnu++20 -fexceptions -I test/host-stub -I test/host-stub/arduino-shim -I src \
//       test/host-stub/charger-cap-test.cpp src/conf/conf.cpp -o /tmp/charger-cap-test && /tmp/charger-cap-test
//
#include <cassert>
#include <algorithm>
#include <cstdio>
#include <cstring>
#include <map>
using std::min;
using std::max;
#include "mock.h"
#include "charge/charger.h"

time_us loopWallClockUs_ = 0;
volatile uint32_t loopWallTicks_ = 0;
MqttService MQTT;
static std::map<std::string, MqttService::MqttMsgCallback> g_subs;
void MqttService::subscribeTopic(const std::string &t, MqttMsgCallback fn) { g_subs[t] = std::move(fn); }
bool MqttService::init(const ConfFile &) { return true; }
void MqttService::close() {}
bool MqttService::onStart() { return false; }
void MqttService::onStop() {}
void MqttService::onTick() {}
void MqttService::_handleEvent(esp_event_base_t, int32_t, void *) {}
void MqttService::_invokeForTest(const std::string &, const char *, int) {}
float strntof(const char *dat, int len) { return strtof(std::string(dat, len).c_str(), nullptr); }

static int g_fail = 0;
#define CHECK(cond, ...) do { if (!(cond)) { printf("  FAIL: " __VA_ARGS__); printf("\n"); ++g_fail; } } while (0)

static ConfFile chargerConf(const char *batC) {
    ConfFile c;
    c.set("vout_max", "28.4");
    c.set("cv_eoc", "3.55");
    c.set("cv_float", "3.35");
    c.set("iout_max", "40");
    c.set("recharge_dod", "0.15");
    c.set("partial_charge", "0.8");
    if (batC) c.set("bat_c", batC);
    return c;
}

static void tick(BatteryCharger &c, float vcell, float ibat) {
    setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
    c.batSt.setVcellHigh(vcell);
    c.batSt.updateBatCurrent(ibat);
    c.update(28.f, ibat, true);
}

static void bms(BatteryCharger &c, const char *payload) {
    auto &h = g_subs.at("bms/soc/aged_capacity");
    h(payload, (int) strlen(payload));
    tick(c, 3.40f, 5.f);
}

static void begin(BatteryCharger &c, const char *batC) {
    g_subs.clear();
    setWallClockUs(1'000'000ULL);
    c.begin(chargerConf(batC));
    ConfFile m;
    m.set("cell_voltages_max_topic", "bms/cell_voltages/max");
    m.set("ibat_topic", "bms/current");
    m.set("bat_capacity_topic", "bms/soc/aged_capacity");
    c.beginMqtt(m);
}

static void test_load() {
    BatChargerParams p;
    p.load(chargerConf("auto"));
    CHECK(p.cbatAuto() && p.cbatFrom == BatChargerParams::CbatNone && std::isnan(p.Cbat), "auto: no capacity after load");
    CHECK(p.partial_charge == 0.8f, "auto keeps partial_charge (inactive until known)");
    BatChargerParams q;
    q.load(chargerConf(nullptr));
    CHECK(!q.cbatAuto() && std::isnan(q.Cbat) && q.partial_charge == 0.f, "unset: partial_charge disabled");
    BatChargerParams r;
    r.load(chargerConf("280"));
    CHECK(!r.cbatAuto() && r.Cbat == 280.f, "numeric bat_c");
    for (const char *bad : {"0", "-5", "nan", "inf"}) {
        BatChargerParams b;
        b.load(chargerConf(bad));
        CHECK(!b.cbatAuto() && std::isnan(b.Cbat), "bat_c=%s: Cbat NAN (termination off)", bad);
    }
    bool threw = false;
    try { BatChargerParams s; s.load(chargerConf("Auto")); } catch (const std::exception &) { threw = true; }
    CHECK(threw, "only lowercase auto");
}

// iout_max: the old name ibat_max is read when alone, both set is a conf error; same for iout_lim_topic
static void test_iout_max_alias() {
    auto load = [](const char *k1, const char *v1, const char *k2, const char *v2) {
        ConfFile c;
        c.set("vout_max", "28.4");
        c.set("bat_c", "280");
        if (k1) c.set(k1, v1);
        if (k2) c.set(k2, v2);
        BatChargerParams p;
        p.load(c);
        return p.Iout_lim;
    };
    CHECK(load("iout_max", "33", nullptr, nullptr) == 33.f, "iout_max read");
    CHECK(load("ibat_max", "31", nullptr, nullptr) == 31.f, "old name ibat_max read when alone");
    CHECK(load(nullptr, nullptr, nullptr, nullptr) == 20.f, "neither: default 20 A");
    bool threw = false;
    try { load("iout_max", "33", "ibat_max", "31"); } catch (const std::exception &) { threw = true; }
    CHECK(threw, "iout_max and ibat_max both set: conf error");
    ConfFile m;
    CHECK(!strcmp(m.aliasKey("iout_lim_topic", "ibat_lim_topic"), "iout_lim_topic"), "alias: neither -> new key");

    BatteryCharger c;
    c.params.Iout_lim = 40.f;
    for (const char *k: {"iout_lim_topic", "ibat_lim_topic"}) {
        g_subs.clear();
        ConfFile q;
        q.set(k, "bms/lim");
        c.beginMqtt(q);
        CHECK(g_subs.count("bms/lim"), "%s subscribed", k);
        if (g_subs.count("bms/lim")) g_subs.at("bms/lim")("12.5", 4);
        CHECK(c.params.Iout_lim == 12.5f, "%s sets Iout_lim", k);
    }
    g_subs.clear();
    ConfFile both;
    both.set("iout_lim_topic", "bms/new");
    both.set("ibat_lim_topic", "bms/old");
    threw = false;
    try { both.aliasKey("iout_lim_topic", "ibat_lim_topic"); } catch (const std::exception &) { threw = true; }
    CHECK(threw, "both topics set: conf error");
    c.beginMqtt(both); // MQTT keeps running: the new key wins, logged as an error
    CHECK(g_subs.count("bms/new") && !g_subs.count("bms/old"), "both topics: iout_lim_topic subscribed");
}

// ibat_pack_max: unset = off, a set value must be finite and >= 1 A (the limit floors at 0.25 A per unit)
static void test_pack_max_load() {
    auto load = [](const char *v, bool &threw) {
        ConfFile c = chargerConf("280");
        if (v) c.set("ibat_pack_max", v);
        BatChargerParams p;
        threw = false;
        try { p.load(c); } catch (const std::exception &) { threw = true; }
        return p.Ibat_pack_max;
    };
    bool threw;
    CHECK(std::isnan(load(nullptr, threw)) && !threw, "unset: off");
    CHECK(load("60", threw) == 60.f && !threw, "60 A");
    CHECK(load("1", threw) == 1.f && !threw, "1 A");
    for (const char *bad: {"0", "-5", "nan", "inf", "0.1", "0.99"}) {
        load(bad, threw);
        CHECK(threw, "ibat_pack_max=%s: conf error", bad);
    }
}

// no value yet: same pin and termination as bat_c unset
static void test_no_value_like_unset() {
    BatteryCharger a, u;
    begin(a, "auto");
    begin(u, nullptr);
    CHECK(g_subs.count("bms/soc/aged_capacity") == 0, "unset bat_c: topic not subscribed");
    for (int i = 0; i < 30; ++i) {
        tick(a, 3.60f, 0.5f);
        tick(u, 3.60f, 0.5f);
    }
    CHECK(std::isnan(a.params.Cbat) && std::isnan(a.capacityToSave()), "no capacity, nothing to store");
    CHECK(bool(a.termCond) == bool(u.termCond), "termination as unset: %d vs %d", (int) bool(a.termCond),
          (int) bool(u.termCond));
    CHECK(fabsf(a.Vout_max() - u.Vout_max()) < 1e-4f, "pin as unset: %.3f vs %.3f", a.Vout_max(), u.Vout_max());
    CHECK(!a.partialHold(), "partial hold inactive without a capacity");
}

static void test_values() {
    BatteryCharger c;
    begin(c, "auto");
    bms(c, "abc");
    bms(c, "0.5");
    bms(c, "20000");
    bms(c, "nan");
    CHECK(std::isnan(c.params.Cbat) && c.params.cbatFrom == BatChargerParams::CbatNone, "out of range rejected");
    bms(c, "280");
    CHECK(c.params.Cbat == 280.f && c.params.cbatFrom == BatChargerParams::CbatBms, "first valid value taken: %.1f",
          c.params.Cbat);
    CHECK(c.capacityToSave() == 280.f, "store the new value");
    c.capacitySaved(280.f);
    CHECK(std::isnan(c.capacityToSave()), "stored");
    bms(c, "250");
    CHECK(c.params.Cbat == 250.f, "within 50 %% taken");
    CHECK(c.capacityToSave() == 250.f, "moved over 1 %%: store");
    c.capacitySaved(250.f);
    bms(c, "251");
    CHECK(c.params.Cbat == 251.f && std::isnan(c.capacityToSave()), "under 1 %%: no store");
    bms(c, "100");
    CHECK(c.params.Cbat == 251.f, "over 50 %% jump rejected");
    bms(c, "251");
    bms(c, "600");
    CHECK(c.params.Cbat == 251.f, "over 50 %% up rejected");
    bms(c, "20000");
    CHECK(c.params.Cbat == 251.f, "out of range rejected with a capacity");
    // a different pack: the same value for 15 min
    const time_us t0 = loopWallClockUs_;
    for (int i = 0; i < 400 && c.params.Cbat > 200.f; ++i) bms(c, i & 1 ? "100" : "101");
    const float dt = (loopWallClockUs_ - t0) * 1e-6f;
    CHECK(c.params.Cbat == 100.f || c.params.Cbat == 101.f, "persisting value taken");
    CHECK(dt >= 900.f && dt < 910.f, "taken after 15 min: %.0f s", dt);
}

// a glitch between steady frames restarts the persistence
static void test_glitch_does_not_accumulate() {
    BatteryCharger c;
    begin(c, "auto");
    bms(c, "280");
    for (int i = 0; i < 400; ++i) bms(c, i % 2 ? "280" : (i % 4 ? "100" : "600"));
    CHECK(c.params.Cbat == 280.f, "alternating glitches never taken: %.1f", c.params.Cbat);
}

static void test_stored() {
    BatteryCharger c;
    begin(c, "auto");
    CHECK(!c.setCapacity(0.f, true) && std::isnan(c.params.Cbat), "bad stored value ignored");
    CHECK(c.setCapacity(250.f, true) && c.params.cbatFrom == BatChargerParams::CbatStored, "stored value loaded");
    CHECK(std::isnan(c.capacityToSave()), "stored value not written back");
    bms(c, "251");
    CHECK(c.params.cbatFrom == BatChargerParams::CbatBms && std::isnan(c.capacityToSave()), "same BMS value: no write");
    bms(c, "100");
    CHECK(c.params.Cbat == 251.f, "jump from the stored value rejected");

    BatteryCharger n;
    begin(n, "280");
    CHECK(!n.setCapacity(250.f, true) && n.params.Cbat == 280.f, "numeric bat_c ignores the BMS");
    CHECK(g_subs.count("bms/soc/aged_capacity") == 0, "numeric bat_c: topic not subscribed");
}

// termination follows the capacity once known: tail = tail_c_rate * Cbat
static void test_termination_after_value() {
    BatteryCharger c;
    begin(c, "auto");
    for (int i = 0; i < 20; ++i) tick(c, 3.56f, 3.f);
    CHECK(!c.termCond, "no line latch without a capacity");
    bms(c, "280");
    c.termCond.reset();
    for (int i = 0; i < 20; ++i) tick(c, 3.56f, 3.f);
    CHECK(bool(c.termCond), "3 A < 14 A tail: latched");
}

// bat_c=auto: a BMS charge frame before the capacity must not drop a retained full reference (both orders)
static void test_ref_before_capacity() {
    for (bool capFirst: {false, true}) {
        BatteryCharger c;
        begin(c, "auto");
        ChargerRtc r{};
        r.magic = ChargerRtc::MAGIC, r.fullAgeS = 100, r.bmsRef = 280.f, r.sum = r.checksum();
        r.bmsOff = 0, r.offSum = r.offChecksum();
        if (capFirst) c.setCapacity(280.f);
        c.attachRtc(&r);
        for (int i = 0; i < 21; ++i) {
            if (i == 1 && !capFirst) c.setCapacity(280.f);
            setWallClockUs(loopWallClockUs_ + 4'000'000ULL);
            c.batSt.coulombCounter.setBmsCharge(230.f, wallClockTicks());
            c.batSt.setVcellHigh(3.30f);
            c.batSt.updateBatCurrent(1.f);
            c.update(26.4f, 1.f, true);
        }
        CHECK(c.deficitKnown() && c.batSt.coulombCounter.ref() == 280.f, "%s: ref kept (%.1f)",
              capFirst ? "capacity first" : "charge first", c.batSt.coulombCounter.ref());
        CHECK(c.partialHold(), "%s: partial hold at 50 Ah below full", capFirst ? "capacity first" : "charge first");
    }
}

int main() {
    test_load();
    test_iout_max_alias();
    test_pack_max_load();
    test_no_value_like_unset();
    test_values();
    test_glitch_does_not_accumulate();
    test_stored();
    test_termination_after_value();
    test_ref_before_capacity();
    if (g_fail) {
        printf("charger-cap-test: %d FAILED\n", g_fail);
        return 1;
    }
    printf("charger-cap-test: all passed\n");
    return 0;
}
