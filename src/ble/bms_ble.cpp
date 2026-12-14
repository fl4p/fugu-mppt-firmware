#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

#include "bms_ble.h"

#ifdef CONFIG_FUGU_WITH_BLE_BMS

#include <algorithm>
#include <cstring>
#include <host/ble_gap.h>
#include <host/ble_gatt.h>
#include <host/ble_hs.h>
#include <host/ble_hs_adv.h>
#include <host/ble_store.h>
#include <freertos/FreeRTOS.h>
#include <ota_ble.h> // otaBleActive

#include "bms/ant.h"
#include "bms/daly.h"
#include "bms/jbd.h"
#include "bms/jk.h"
#include "bms_adv.h"
#include "conf/conf.h"
#include "console/logging.h"
#include "console_ble.h"
#include "control/mppt.h"

#if !CONFIG_BT_NIMBLE_ROLE_CENTRAL || !CONFIG_BT_NIMBLE_GATT_CLIENT || !CONFIG_BT_NIMBLE_ROLE_OBSERVER
#error "CONFIG_FUGU_WITH_BLE_BMS needs the NimBLE central and observer roles: delete the stale sdkconfig (sdkconfig.d/ble_bms)"
#endif

extern MpptController mppt;

static const char *TAG = "bms";

static constexpr uint32_t SCAN_MS = 10000, CONNECT_MS = 10000, SETUP_MS = 15000, REQ_MS = 3000;
static constexpr uint32_t RETRY_MIN_MS = 5000, RETRY_MAX_MS = 120000;

enum St : uint8_t { OFF, IDLE, SCAN, FOUND, CONNECT, SETUP, POLL };
static const char *const ST_NAME[]{"off", "idle", "scanning", "found", "connecting", "setup", "connected"};

static bms::Jbd jbd;
static bms::Jk jk;
static bms::Daly daly;
static bms::Daly2 daly2;
static bms::Ant ant;
static bms::Proto *const PROTOS[]{&jbd, &jk, &daly, &daly2, &ant};

static bms::Proto *proto;
static ble_addr_t peer;
static uint32_t pollMs = 2000;

// written by the NimBLE host task
static volatile St st = OFF;
static volatile uint16_t conn = BLE_HS_CONN_HANDLE_NONE;
static uint16_t svcEnd, hNotify, hNotifyEnd, hWrite, hCccd;
static bool writeNoRsp;
static volatile int lastErr;
static volatile bool connPending; // ble_gap_connect() runs, its CONNECT event is due

// tick state
static St seen = OFF;
static time_ms stMs, retryMs, cycleMs, reqMs, doneMs, lastMs;
static uint8_t step, fails;
static bool waiting, tempDeclared;
static bms::Assembler as;
static bms::Sample smp, last;
static uint32_t nDone, nBad, nTimeout, nConn;

// notifications: host task -> tick
static portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
static uint8_t ring[1024];
static volatile uint16_t rHead, rTail;
static volatile uint32_t nOvf;

// `bms scan`
struct Found {
    ble_addr_t a;
    int8_t rssi;
    uint16_t uuid;
    char name[21];
};
static Found found[12];
static volatile uint8_t nFound;
static volatile bool userScan, userScanDone;
static time_ms userScanMs;
static uint32_t userScanLen;

static void ringPush(const os_mbuf *om) {
    const uint16_t len = OS_MBUF_PKTLEN(om);
    portENTER_CRITICAL(&mux);
    const uint16_t used = (uint16_t) (rHead - rTail), cap = sizeof ring;
    if (len > cap - used) {
        nOvf = nOvf + len;
    } else {
        for (uint16_t off = 0; off < len;) {
            const uint16_t at = rHead % cap, n = std::min<uint16_t>(len - off, cap - at);
            os_mbuf_copydata(om, off, n, ring + at);
            off += n;
            rHead = rHead + n;
        }
    }
    portEXIT_CRITICAL(&mux);
}

static size_t ringPop(uint8_t *d, size_t max) {
    portENTER_CRITICAL(&mux);
    size_t n = 0;
    for (; n < max && rTail != rHead; ++n) {
        d[n] = ring[rTail % sizeof ring];
        rTail = rTail + 1;
    }
    portEXIT_CRITICAL(&mux);
    return n;
}

static void enter(St s) { // host task: a stopped client stays OFF
    if (st != OFF) st = s;
}

static void fail(int rc) {
    lastErr = rc;
    if (conn != BLE_HS_CONN_HANDLE_NONE) ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
    else enter(IDLE);
}

static int onCccd(uint16_t, const ble_gatt_error *e, ble_gatt_attr *, void *) {
    if (e->status) fail(e->status);
    else enter(POLL);
    return 0;
}

static void subscribe() {
    static const uint8_t on[2]{1, 0};
    const int rc = ble_gattc_write_flat(conn, hCccd ? hCccd : hNotify + 1, on, sizeof on, onCccd, nullptr);
    if (rc) fail(rc);
}

static int onDsc(uint16_t, const ble_gatt_error *e, uint16_t, const ble_gatt_dsc *d, void *) {
    if (e->status == 0 && d && !hCccd && ble_uuid_u16(&d->uuid.u) == BLE_GATT_DSC_CLT_CFG_UUID16) hCccd = d->handle;
    else if (e->status == BLE_HS_EDONE) subscribe();
    else if (e->status) fail(e->status);
    return 0;
}

static int onChr(uint16_t, const ble_gatt_error *e, const ble_gatt_chr *c, void *) {
    if (e->status == 0 && c) {
        if (hNotify && !hNotifyEnd) hNotifyEnd = c->def_handle - 1;
        const uint16_t u = ble_uuid_u16(&c->uuid.u);
        if (u == proto->uuids.notify) hNotify = c->val_handle;
        if (u == proto->uuids.write) hWrite = c->val_handle, writeNoRsp = c->properties & BLE_GATT_CHR_PROP_WRITE_NO_RSP;
    } else if (e->status == BLE_HS_EDONE) {
        if (!hNotify || !hWrite) return fail(BLE_HS_ENOENT), 0;
        const uint16_t end = hNotifyEnd ? hNotifyEnd : svcEnd;
        if (end <= hNotify) subscribe();
        else if (int rc = ble_gattc_disc_all_dscs(conn, hNotify, end, onDsc, nullptr)) fail(rc);
    } else {
        fail(e->status);
    }
    return 0;
}

static int onSvc(uint16_t, const ble_gatt_error *e, const ble_gatt_svc *s, void *) {
    if (e->status == 0 && s) {
        svcEnd = s->end_handle;
        if (int rc = ble_gattc_disc_all_chrs(conn, s->start_handle, s->end_handle, onChr, nullptr)) fail(rc);
    } else if (e->status == BLE_HS_EDONE) {
        if (!svcEnd) fail(BLE_HS_ENOENT);
    } else {
        fail(e->status);
    }
    return 0;
}

static void scanResult(const ble_gap_disc_desc &d) {
    ble_hs_adv_fields f{};
    if (ble_hs_adv_parse_fields(&f, d.data, d.length_data)) return;
    uint8_t i = 0;
    while (i < nFound && memcmp(found[i].a.val, d.addr.val, 6)) ++i;
    if (i == sizeof found / sizeof *found) return;
    Found &o = found[i];
    if (i == nFound) {
        o = Found{d.addr, d.rssi, 0, {}};
        nFound = i + 1;
    }
    o.rssi = d.rssi;
    if (f.num_uuids16 && !o.uuid) o.uuid = ble_uuid_u16(&f.uuids16[0].u);
    if (f.name_len && !o.name[0]) memcpy(o.name, f.name, std::min<size_t>(f.name_len, sizeof o.name - 1));
}

static int onGap(ble_gap_event *e, void *) {
    switch (e->type) {
        case BLE_GAP_EVENT_DISC:
            if (userScan) scanResult(e->disc);
            else if (st == SCAN && !memcmp(e->disc.addr.val, peer.val, 6)) {
                peer.type = e->disc.addr.type;
                enter(FOUND);
            }
            break;
        case BLE_GAP_EVENT_DISC_COMPLETE:
            if (userScan) {
                userScan = false;
                userScanDone = true;
            }
            else if (st == SCAN) enter(IDLE);
            break;
        case BLE_GAP_EVENT_CONNECT:
            connPending = false;
            if (e->connect.status) {
                lastErr = e->connect.status;
                enter(IDLE);
                break;
            }
            conn = e->connect.conn_handle;
            bleSecApply();
            if (st == OFF) { // completed after bmsBleStop()
                ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
                break;
            }
            svcEnd = hNotify = hNotifyEnd = hWrite = hCccd = 0;
            enter(SETUP);
            ble_gattc_exchange_mtu(conn, nullptr, nullptr);
            static ble_uuid16_t svc;
            svc.u.type = BLE_UUID_TYPE_16, svc.value = proto->uuids.svc;
            if (int rc = ble_gattc_disc_svc_by_uuid(conn, &svc.u, onSvc, nullptr)) fail(rc);
            break;
        case BLE_GAP_EVENT_DISCONNECT:
            if (e->disconnect.conn.conn_handle == conn) {
                lastErr = e->disconnect.reason;
                conn = BLE_HS_CONN_HANDLE_NONE;
                bleSecApply();
                enter(IDLE);
            }
            break;
        case BLE_GAP_EVENT_ENC_CHANGE: { // the BMS asked for pairing: keep no bond, it would count as a console bond
            ble_gap_conn_desc d;
            if (e->enc_change.conn_handle == conn && !ble_gap_conn_find(conn, &d)) ble_store_util_delete_peer(&d.peer_id_addr);
            break;
        }
        case BLE_GAP_EVENT_NOTIFY_RX:
            if (e->notify_rx.conn_handle == conn && e->notify_rx.attr_handle == hNotify) ringPush(e->notify_rx.om);
            break;
        default:
            break;
    }
    return 0;
}

static bool parseAddr(const char *s, uint8_t *v) { // aa:bb:cc:dd:ee:ff, v[0] = ff (NimBLE order)
    unsigned b[6];
    if (strlen(s) != 17 || sscanf(s, "%2x:%2x:%2x:%2x:%2x:%2x", b, b + 1, b + 2, b + 3, b + 4, b + 5) != 6) return false;
    for (int i = 0; i < 6; ++i) v[5 - i] = (uint8_t) b[i];
    return true;
}

static char *fmtAddr(const uint8_t *v, char *s) {
    snprintf(s, 18, "%02x:%02x:%02x:%02x:%02x:%02x", v[5], v[4], v[3], v[2], v[1], v[0]);
    return s;
}

static int discStart(uint32_t ms, bool active) {
    ble_gap_disc_params p{};
    p.passive = !active;
    p.filter_duplicates = 1;
    uint8_t own;
    int rc = ble_hs_id_infer_auto(0, &own);
    return rc ? rc : ble_gap_disc(own, (int32_t) ms, &p, onGap, nullptr);
}

bool bmsBleStart() {
    ConfFile c{"/littlefs/conf/bms.conf", true};
    const auto type = c.getString("type", "");
    const auto addr = c.getString("address", "");
    proto = nullptr;
    for (auto *p: PROTOS) if (type == p->name) proto = p;
    if (!proto) {
        ESP_LOGE(TAG, "bms.conf type: expected jbd, jk, daly, daly2 or ant");
        return false;
    }
    if (!parseAddr(addr.c_str(), peer.val)) {
        ESP_LOGE(TAG, "bms.conf address: expected aa:bb:cc:dd:ee:ff");
        return false;
    }
    pollMs = (uint32_t) std::clamp(c.getLong("poll_s", 2), 1L, 60L) * 1000;
    if (!bleStackUp()) {
        ESP_LOGE(TAG, "no BLE stack: needs the ble service (ble.conf enabled=1)");
        return false;
    }
    if (mppt.charger.params.bmsSource != BatChargerParams::BmsBle)
        ESP_LOGW(TAG, "charger.conf bms_source is not ble: values are shown, not used");
    fails = 0, retryMs = 0, seen = OFF, tempDeclared = false;
    st = IDLE;
    return true;
}

void bmsBleStop() {
    const St was = st;
    st = OFF;
    if ((was == SCAN || was == FOUND) && ble_gap_disc_active()) ble_gap_disc_cancel();
    if (was == CONNECT) ble_gap_conn_cancel();
    for (int i = 0; i < 100 && connPending; ++i) vTaskDelay(pdMS_TO_TICKS(10)); // a late success closes below
    if (conn != BLE_HS_CONN_HANDLE_NONE) {
        ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
        for (int i = 0; i < 100 && conn != BLE_HS_CONN_HANDLE_NONE; ++i) vTaskDelay(pdMS_TO_TICKS(10));
    }
}

bool bmsBleOwnsConn(uint16_t h) { return h != BLE_HS_CONN_HANDLE_NONE && h == conn; }

bool bmsBleLinked() { return conn != BLE_HS_CONN_HANDLE_NONE; }

bool bmsBleIsPeer(const uint8_t *a) { return st != OFF && proto && !memcmp(a, peer.val, 6); }

bool bmsBleFeeding() { return st != OFF && mppt.charger.params.bmsSource == BatChargerParams::BmsBle; }

bool bmsBleBusy() { return st == SCAN || st == FOUND || st == CONNECT || userScan; }

const char *bmsBleState() { return ST_NAME[st]; }

static void send(time_ms now) {
    uint8_t r[bms::REQ_MAX];
    const size_t n = proto->request(step, r);
    waiting = true, reqMs = now; // 0 bytes: more frames of the last reply are due
    if (!n) return;
    const int rc = writeNoRsp ? ble_gattc_write_no_rsp_flat(conn, hWrite, r, n)
                              : ble_gattc_write_flat(conn, hWrite, r, n, nullptr, nullptr);
    if (rc) ESP_LOGW(TAG, "write rc=%d", rc);
}

static void deliver(const bms::Sample &s, time_ms now) {
    last = s, lastMs = now, ++nDone, fails = 0;
    auto &ch = mppt.charger;
    if (ch.params.bmsSource != BatChargerParams::BmsBle) return;
    const float hi = s.vcellMax();
    if (ch.bmsVcellHigh(hi)) ch.bmsCellDelta(hi - s.vcellMin());
    ch.bmsIbat(s.ibat);
    ch.bmsVpack(s.vpack);
    ch.bmsCharge(s.charge);
    if (std::isfinite(s.capacity)) ch.bmsCapacity(s.capacity);
    for (uint8_t i = 0; i < s.nTemp && i < BatteryState::TEMP_SENSORS; ++i) ch.bmsTemp(i, s.temp[i]);
    bool temp = false;
    for (uint8_t i = 0; i < s.nTemp; ++i) temp |= std::isfinite(s.temp[i]);
    if (temp && !tempDeclared) tempDeclared = true, ch.beginBms(true, true);
}

static void poll(time_ms now) {
    uint8_t b[64];
    while (size_t n = ringPop(b, sizeof b)) {
        for (size_t off = 0; off < n;) {
            off += as.push(b + off, n - off);
            const uint8_t *f;
            while (size_t l = as.next(*proto, f)) {
                switch (proto->decode(f, l, smp)) {
                    case bms::BAD: as.reject(), ++nBad; break;
                    case bms::PART: ++step, send(now); break;
                    case bms::DONE: deliver(smp, now), smp.clear(), waiting = false, doneMs = now; break;
                }
            }
        }
    }
    if (otaBleActive()) { // the push owns the airtime
        waiting = false, doneMs = now;
        return;
    }
    if (waiting && now - reqMs > REQ_MS) waiting = false, ++nTimeout; // the cycle is lost, the next one starts on time
    if (!waiting && now - cycleMs >= pollMs) {
        cycleMs = now, step = 0;
        smp.clear(), as.clear();
        send(now);
    }
    if (now - doneMs > std::max<uint32_t>(30000, 5 * pollMs)) {
        ESP_LOGW(TAG, "no complete sample for %lu s, reconnecting", (unsigned long) ((now - doneMs) / 1000));
        lastErr = BLE_HS_ETIMEOUT, doneMs = now;
        ble_gap_terminate(conn, BLE_ERR_REM_USER_CONN_TERM);
    }
}

void bmsBleScanReport(time_ms now) {
    if (userScan && now - userScanMs > userScanLen + 5000) { // its end event got lost (cancelled)
        userScan = false;
        userScanDone = true;
    }
    if (userScanDone) {
        userScanDone = false;
        char a[18];
        for (uint8_t i = 0; i < nFound; ++i) {
            char guess[32] = "";
            for (auto *p: PROTOS)
                if (found[i].uuid && found[i].uuid == p->uuids.svc)
                    snprintf(guess + strlen(guess), sizeof guess - strlen(guess), " %s", p->name);
            UART_LOG("bms scan: %s %4d dBm %-20s svc %04x%s", fmtAddr(found[i].a.val, a), found[i].rssi,
                     found[i].name, found[i].uuid, guess);
        }
        UART_LOG("bms scan: %u device(s)", nFound);
    }
}

void bmsBleTick(time_ms now) {
    if (!bleStackUp()) return; // released for an OTA
    bmsBleScanReport(now);
    const St s = st;
    if (s != seen) {
        stMs = now;
        if (s == POLL) {
            ++nConn, proto->reset(), as.clear(), smp.clear();
            portENTER_CRITICAL(&mux);
            rTail = rHead; // bytes of an earlier link
            portEXIT_CRITICAL(&mux);
            waiting = false, cycleMs = now - pollMs, doneMs = now;
            char a[18];
            ESP_LOGI(TAG, "connected to %s %s, mtu %u", proto->name, fmtAddr(peer.val, a), ble_att_mtu(conn));
        } else if (s == IDLE && seen != OFF) {
            const uint32_t d = std::min<uint32_t>(RETRY_MIN_MS << std::min<uint8_t>(fails, 5), RETRY_MAX_MS);
            ++fails, retryMs = now + d;
            if (seen == POLL || seen == SETUP || seen == CONNECT)
                ESP_LOGW(TAG, "%s link lost (%d), retry in %lu s", proto->name, lastErr, (unsigned long) (d / 1000));
        }
        seen = s;
    }
    switch (s) {
        case IDLE:
            if (now < retryMs || userScan || otaBleActive()) return;
            bmsAdvStop(); // a connection cannot start while a scan runs
            if (ble_gap_disc_active()) return;
            st = SCAN; // before the first advert can arrive
            if (int rc = discStart(SCAN_MS, false)) {
                lastErr = rc, retryMs = now + RETRY_MIN_MS;
                st = IDLE;
            }
            return;
        case SCAN: // a cancel by others sends no end event
            if (now - stMs > SCAN_MS + 5000) {
                if (ble_gap_disc_active()) ble_gap_disc_cancel();
                st = IDLE;
            }
            return;
        case CONNECT:
            if (now - stMs > CONNECT_MS + 5000) {
                ble_gap_conn_cancel();
                lastErr = BLE_HS_ETIMEOUT;
                st = IDLE;
            }
            return;
        case FOUND: {
            if (ble_gap_disc_active()) ble_gap_disc_cancel();
            uint8_t own;
            int rc = ble_hs_id_infer_auto(0, &own);
            st = CONNECT;
            connPending = true;
            if (rc || (rc = ble_gap_connect(own, &peer, CONNECT_MS, nullptr, onGap, nullptr))) {
                connPending = false;
                lastErr = rc;
                st = IDLE;
            }
            return;
        }
        case SETUP:
            if (now - stMs > SETUP_MS) fail(BLE_HS_ETIMEOUT), stMs = now;
            return;
        case POLL:
            poll(now);
            return;
        default:
            return;
    }
}

const char *bmsBleCommand(const char *sub, const char *arg) {
    if (!strcmp(sub, "scan")) {
        char *e;
        const unsigned long s = *arg ? strtoul(arg, &e, 10) : 10;
        if ((*arg && *e) || !s || s > 60) return "expected scan [1..60 s]";
        if (!bleStackUp()) return "no BLE stack (ble service)";
        if (bmsBleBusy()) return "busy, try again";
        bmsAdvStop();
        nFound = 0;
        userScan = true;
        userScanMs = wallClockMs(), userScanLen = s * 1000;
        if (int rc = discStart(s * 1000, true)) {
            userScan = false;
            static char m[24];
            snprintf(m, sizeof m, "scan failed rc=%d", rc);
            return m;
        }
        UART_LOG("bms scan: %lu s ...", s);
        return nullptr;
    }
    if (*sub && strcmp(sub, "status")) return "expected status | scan [s]";
    char a[18];
    const bool used = mppt.charger.params.bmsSource == BatChargerParams::BmsBle;
    int8_t rssi = 0;
    if (st == POLL) ble_gap_conn_rssi(conn, &rssi);
    UART_LOG("bms: %s %s %s, %s, rssi %d, samples %lu, bad frames %lu, timeouts %lu, dropped %lu B, links %lu, "
             "last error %d", proto ? proto->name : "-", fmtAddr(peer.val, a), ST_NAME[st],
             used ? "used" : "not used (charger.conf bms_source)", rssi, (unsigned long) nDone,
             (unsigned long) nBad, (unsigned long) nTimeout, (unsigned long) (as.dropped + nOvf),
             (unsigned long) nConn, lastErr);
    if (!lastMs) return nullptr;
    const auto &l = last;
    UART_LOG("bms: %lus ago: %.2fV %.2fA, cells %u %.3f..%.3fV, soc %.0f%%, %.1f/%.1fAh, temps %u: %.1f %.1f %.1f %.1f",
             (unsigned long) ((wallClockMs() - lastMs) / 1000), l.vpack, l.ibat, l.nCells, l.vcellMin(), l.vcellMax(),
             l.soc, l.charge, l.capacity, l.nTemp, l.temp[0], l.temp[1], l.temp[2], l.temp[3]);
    return nullptr;
}

#endif // CONFIG_FUGU_WITH_BLE_BMS
