#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

#include "bms_adv.h"

#ifdef CONFIG_FUGU_WITH_BMS_ADV

#include <ctime>
#include <host/ble_gap.h>
#include <host/ble_hs.h>
#include <freertos/FreeRTOS.h>

#include "bms_adv_frame.h"
#include "conf/conf.h"
#include "console/logging.h"
#include "control/mppt.h"

#if !CONFIG_BT_NIMBLE_ROLE_OBSERVER
#error "CONFIG_FUGU_WITH_BMS_ADV needs the NimBLE observer role: delete the stale sdkconfig (sdkconfig.d/bms_adv)"
#endif

extern MpptController mppt;

static const char *TAG = "bmsadv";

static constexpr uint32_t TAKEOVER_S = 30;      // MQTT/HA silence before advert frames are used
static constexpr uint32_t AGE_MAX_S = 30;       // frame age (counter vs system time), both ways
static constexpr uint16_t SCAN_ITVL = 1600;     // 1 s (0.625 ms units)
static constexpr uint16_t SCAN_WINDOW = 80;     // 50 ms

static uint8_t key[bms_adv::KEY_MAX];
static uint8_t keyLen = 0;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t rxBuf[bms_adv::FRAME_LEN];
static volatile bool rxPending = false;
static volatile uint32_t nRx = 0;
static uint32_t nOk = 0, nBad = 0, nOld = 0, nNoClock = 0, lastCtr = 0, okTicks = 0;
static uint32_t genSeen = 0, genTicks = 0; // last feed write count seen, and when
static time_ms retryMs = 0;
static int lastRc = 0;
static bool owning = false;

static int gapEvent(ble_gap_event *ev, void *) {
    if (ev->type != BLE_GAP_EVENT_DISC) return 0;
    const uint8_t *f = bms_adv::find(ev->disc.data, ev->disc.length_data);
    if (!f) return 0;
    portENTER_CRITICAL(&mux);
    memcpy(rxBuf, f, sizeof rxBuf);
    rxPending = true;
    portEXIT_CRITICAL(&mux);
    nRx = nRx + 1;
    return 0;
}

void bmsAdvInit() {
    ConfFile c{"/littlefs/conf/ble.conf", true};
    auto k = c.getString("bms_adv_key", "");
    keyLen = (uint8_t) bms_adv::parseKey(k.c_str(), key);
    if (!k.empty() && !keyLen) ESP_LOGE(TAG, "ble.conf bms_adv_key: expected 32..64 hex digits");
    if (keyLen && !mppt.charger.hasBmsCellSource())
        ESP_LOGW(TAG, "no BMS cell source configured (mqtt.conf / ha.conf): frames are not used");
    retryMs = 0;
}

void bmsAdvStop() {
    if (ble_gap_disc_active()) ble_gap_disc_cancel();
}

// wallClockTicks() of the feed's last setter call (as seen here)
static uint32_t feedWriteTicks() {
    const uint32_t g = bmsFeed().gen.load(std::memory_order_relaxed);
    if (g != genSeen) genSeen = g, genTicks = wallClockTicks();
    return genTicks;
}

// under BmsFeedLock, no logging (see BmsFeedLock)
static void apply(const bms_adv::Frame &f, uint32_t ageS, CoulombCounter::Reseed &rs) {
    auto &ch = mppt.charger;
    bmsFeed().adv = true;
    ch.bmsVcellHigh(f.vcell);
    ch.batSt.vcell_high_ticks = ch.batSt.vcell_high_ticks - secToCoarseTicks(ageS); // age from the sample
    if (std::isfinite(f.ibat)) ch.bmsIbat(f.ibat);
    if (std::isfinite(f.vpack)) ch.bmsVpack(f.vpack);
    if (std::isfinite(f.charge)) ch.bmsCharge(f.charge, &rs);
    if (std::isfinite(f.delta)) ch.bmsCellDelta(f.delta);
    if (std::isfinite(f.capacity)) ch.bmsCapacity(f.capacity);
    for (uint8_t i = 0; i < 2; ++i) if (std::isfinite(f.temp[i])) ch.bmsTemp(i, f.temp[i]);
    bmsFeed().adv = false;
}

// 0 taken, 1 handed back, 2 not taken
static uint8_t takeFrame(const bms_adv::Frame &f, uint32_t ageS, CoulombCounter::Reseed &rs) {
    BmsFeedLock l{false};
    const uint32_t g0 = genSeen, t = feedWriteTicks();
    if (owning && genSeen != g0) {
        owning = false;
        return 1;
    }
    // any feed write within TAKEOVER_S keeps the feed: two producers into the ibat integrator race
    if (!owning && wallClockTicks() - t <= secToCoarseTicks(TAKEOVER_S)) return 2;
    owning = true;
    apply(f, ageS, rs);
    return 0;
}

static void handle(const uint8_t *raw) {
    bms_adv::Frame f{};
    if (!bms_adv::decode(raw, key, keyLen, f) || !(f.vcell >= 1.f && f.vcell <= 5.f)) {
        ++nBad;
        return;
    }
    const time_t now = time(nullptr);
    if (now < 1600000000) { // no clock, no age: a recorded frame would pass
        ++nNoClock;
        return;
    }
    const int64_t age = (int64_t) now - f.counter;
    if (f.counter <= lastCtr || age > AGE_MAX_S || age < -(int64_t) AGE_MAX_S) {
        if (f.counter != lastCtr) ++nOld;
        return;
    }
    lastCtr = f.counter;
    ++nOk;
    okTicks = wallClockTicks();
    if (!mppt.charger.hasBmsCellSource()) return;
    const bool was = owning;
    CoulombCounter::Reseed rs{};
    const uint8_t r = takeFrame(f, age > 0 ? (uint32_t) age : 0, rs);
    const uint32_t silentS = coarseTicksToSec(wallClockTicks() - genTicks);
    rs.log();
    if (r == 1) ESP_LOGI(TAG, "BMS feed delivers again, advert frames unused");
    else if (r == 0 && !was) ESP_LOGW(TAG, "BMS feed silent %lu s, using advert frames", (unsigned long) silentS);
}

void bmsAdvTick(time_ms nowMs) {
    if (!keyLen) return;
    const uint32_t g0 = genSeen;
    feedWriteTicks();
    if (owning) {
        const bool own = genSeen == g0, valid = mppt.charger.batSt.haveValidCellVoltage();
        if (!own || !valid) owning = false;
        if (!own) ESP_LOGI(TAG, "BMS feed delivers again, advert frames unused");
        else if (!valid) ESP_LOGW(TAG, "advert frames stopped");
    }
    if (!ble_gap_disc_active() && nowMs - retryMs >= 5000) {
        retryMs = nowMs;
        ble_gap_disc_params p{};
        p.itvl = SCAN_ITVL;
        p.window = SCAN_WINDOW;
        p.passive = 1;
        p.filter_duplicates = 0;
        uint8_t own;
        int rc = ble_hs_id_infer_auto(0, &own);
        if (rc == 0) rc = ble_gap_disc(own, BLE_HS_FOREVER, &p, gapEvent, nullptr);
        if (rc && rc != lastRc) ESP_LOGW(TAG, "scan start rc=%d", rc);
        lastRc = rc;
    }
    if (!rxPending) return;
    uint8_t raw[bms_adv::FRAME_LEN];
    portENTER_CRITICAL(&mux);
    memcpy(raw, rxBuf, sizeof raw);
    rxPending = false;
    portEXIT_CRITICAL(&mux);
    handle(raw);
}

void bmsAdvStatus() {
    if (!keyLen) {
        UART_LOG("bms_adv: off (ble.conf bms_adv_key)");
        return;
    }
    char age[16] = "never";
    if (okTicks) snprintf(age, sizeof age, "%lus ago", (unsigned long) coarseTicksToSec(wallClockTicks() - okTicks));
    UART_LOG("bms_adv: scan %s, frames %lu, valid %lu, bad %lu, old %lu, no clock %lu, last valid %s, %s",
             ble_gap_disc_active() ? "on" : "off", (unsigned long) nRx, (unsigned long) nOk, (unsigned long) nBad,
             (unsigned long) nOld, (unsigned long) nNoClock, age, owning ? "in use" : "standby");
}

#endif // CONFIG_FUGU_WITH_BMS_ADV
