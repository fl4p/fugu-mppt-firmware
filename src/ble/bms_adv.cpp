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
#include "bms_adv_own.h"
#include "bms_ble.h"
#include "conf/conf.h"
#include "console/logging.h"
#include "control/mppt.h"

#if !CONFIG_BT_NIMBLE_ROLE_OBSERVER
#error "CONFIG_FUGU_WITH_BMS_ADV needs the NimBLE observer role: delete the stale sdkconfig (sdkconfig.d/bms_adv)"
#endif

extern MpptController mppt;

static const char *TAG = "bmsadv";

static constexpr uint32_t TAKEOVER_S = 30;      // MQTT/HA silence before advert frames are used
static constexpr uint32_t AGE_MAX_S = 10;       // frame age (counter vs system time), both ways
static constexpr uint16_t SCAN_ITVL = 1600;     // 1 s (0.625 ms units)
static constexpr uint16_t SCAN_WINDOW = 80;     // 50 ms

static uint8_t key[bms_adv::KEY_MAX];
static uint8_t keyLen = 0;
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t rxBuf[bms_adv::FRAME_LEN];
static volatile bool rxPending = false;
static volatile uint32_t nRx = 0;
static uint32_t nOk = 0, nBad = 0, nOld = 0, nNoClock = 0, lastCtr = 0, okTicks = 0;
static time_ms retryMs = 0;
static int lastRc = 0;
static bms_adv::Owner own;

static bool scanning; // the running discovery is ours

static int gapEvent(ble_gap_event *ev, void *) {
    if (ev->type == BLE_GAP_EVENT_DISC_COMPLETE) scanning = false;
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
        ESP_LOGW(TAG, "no BMS cell source configured (mqtt.conf, ha.conf or bms.conf): frames are not used");
    retryMs = 0;
}

void bmsAdvStop() { // only our scan: a cancel sends no end event to its owner
    if (scanning && ble_gap_disc_active()) ble_gap_disc_cancel();
    scanning = false;
}

static uint32_t feedGen() { return bmsFeed().gen.load(std::memory_order_relaxed); }

// under BmsFeedLock, no logging (see BmsFeedLock)
static void apply(const bms_adv::Frame &f, CoulombCounter::Reseed &rs) {
    auto &ch = mppt.charger;
    bmsFeed().adv = true;
    ch.bmsVcellHigh(f.vcell);
    if (std::isfinite(f.ibat)) ch.bmsIbat(f.ibat);
    if (std::isfinite(f.vpack)) ch.bmsVpack(f.vpack);
    if (std::isfinite(f.charge)) ch.bmsCharge(f.charge, &rs);
    if (std::isfinite(f.delta)) ch.bmsCellDelta(f.delta);
    if (std::isfinite(f.capacity)) ch.bmsCapacity(f.capacity);
    for (uint8_t i = 0; i < 2; ++i) if (std::isfinite(f.temp[i])) ch.bmsTemp(i, f.temp[i]);
    bmsFeed().adv = false;
}

static bms_adv::Owner::Take takeFrame(const bms_adv::Frame &f, CoulombCounter::Reseed &rs) {
    BmsFeedLock l;
    const auto r = own.take(feedGen(), wallClockTicks(), secToCoarseTicks(TAKEOVER_S));
    if (r == bms_adv::Owner::TAKEN) apply(f, rs);
    return r;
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
    const bool was = own.owning;
    CoulombCounter::Reseed rs{};
    const auto r = takeFrame(f, rs);
    const uint32_t silentS = coarseTicksToSec(wallClockTicks() - own.genTicks);
    rs.log();
    if (r == bms_adv::Owner::HANDED_BACK) ESP_LOGI(TAG, "BMS feed delivers again, advert frames unused");
    else if (r == bms_adv::Owner::TAKEN && !was) ESP_LOGW(TAG, "BMS feed silent %lu s, using advert frames", (unsigned long) silentS);
}

void bmsAdvTick(time_ms nowMs) {
    if (!keyLen) return;
    const auto t = own.tick(feedGen(), wallClockTicks(), mppt.charger.batSt.haveValidCellVoltage());
    if (t == bms_adv::Owner::FEED_BACK) ESP_LOGI(TAG, "BMS feed delivers again, advert frames unused");
    else if (t == bms_adv::Owner::STOPPED) ESP_LOGW(TAG, "advert frames stopped");
    if (!ble_gap_disc_active() && !bmsBleBusy() && nowMs - retryMs >= 5000) { // the BMS client connects
        retryMs = nowMs;
        ble_gap_disc_params p{};
        p.itvl = SCAN_ITVL;
        p.window = SCAN_WINDOW;
        p.passive = 1;
        p.filter_duplicates = 0;
        uint8_t addrType;
        int rc = ble_hs_id_infer_auto(0, &addrType);
        if (rc == 0) rc = ble_gap_disc(addrType, BLE_HS_FOREVER, &p, gapEvent, nullptr);
        scanning = rc == 0;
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
             (unsigned long) nOld, (unsigned long) nNoClock, age, own.owning ? "in use" : "standby");
}

#endif // CONFIG_FUGU_WITH_BMS_ADV
