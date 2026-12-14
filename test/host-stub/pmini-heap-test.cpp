// Peak heap of one full-batch pack(), counted by a global operator new.
// Guards the encoder's working-memory budget (bench139c ran out of heap with
// a 10 KB host peak); the batch mimics a full-rate mppt stream at TelePacketBatch::CAP.
#include "tele/tele_packet.h"
#include "tele/sym_line_protocol.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <algorithm>
#include <new>

static size_t live = 0, peak = 0;
void *operator new(size_t n) {
    auto *p = static_cast<size_t *>(std::malloc(n + 16));
    if (!p) throw std::bad_alloc();
    *p = n; live += n;
    if (live > peak) peak = live;
    return reinterpret_cast<char *>(p) + 16;
}
void operator delete(void *q) noexcept {
    if (!q) return;
    auto *p = reinterpret_cast<size_t *>(static_cast<char *>(q) - 16);
    live -= *p; std::free(p);
}
void operator delete(void *q, size_t) noexcept { operator delete(q); }
void *operator new[](size_t n) { return operator new(n); }
void operator delete[](void *q) noexcept { operator delete(q); }
void operator delete[](void *q, size_t) noexcept { operator delete(q); }
// Linux libc++'s nothrow forms call malloc, not the operator new above (tamp's window).
void *operator new(size_t n, const std::nothrow_t &) noexcept {
    try { return operator new(n); } catch (...) { return nullptr; }
}
void *operator new[](size_t n, const std::nothrow_t &t) noexcept { return operator new(n, t); }
void operator delete(void *q, const std::nothrow_t &) noexcept { operator delete(q); }
void operator delete[](void *q, const std::nothrow_t &) noexcept { operator delete(q); }

static std::string point(SymbolTable &t, int i) {
    BinaryLineProtocol p(t, "mppt"); p.addTag("device", "fry");
    const float s = std::sin(i * 0.3f);
    p.addField("Ui", 38.2f + s, 2); p.addField("Uo", 27.1f + 0.01f * i, 2); p.addField("I", 12.3f + s, 2);
    p.addField("P", 330.0f + 9 * s, 1); p.addField("pwm_duty", 1200 + (i % 7)); p.addField("lag", i % 3);
    p.addFieldF16("ntc_temp", 41.5f + 0.1f * (i % 5)); p.addFieldF16("mcu_temp", 48.0f);
    p.addFieldU8("mppt_state", 2); p.addFieldU8("cv_lim_idx", i % 2 ? 0 : 3);
    p.addFieldU16("heap_min", uint16_t(14000 + (i * 37) % 900)); p.addField("Iin", 8.7f + s, 3);
    p.addField("Pin", 333.0f + s, 1); p.addField("eff", 0.97f, 3); p.addFieldI16("rssi", int16_t(-60 - i % 4));
    p.addField("Ui_raw", 38.25f + 1.1f * s, 3); p.addField("Uo_raw", 27.13f - 0.2f * s, 3); p.addField("I_raw", 12.31f + 1.3f * s, 3);
    p.addField("Ui_ema", 38.2f + 0.5f * s, 3); p.addField("I_ema", 12.3f + 0.4f * s, 3); p.addFieldU16("loops", uint16_t(i * 13));
    p.addField("ripple", 0.4f + 0.05f * s, 3); p.addFieldU8("bf", 1); p.addFieldU16("dcm", uint16_t(i % 11));
    p.setTimeMs();
    return p.take();
}

// Shape of MpptController::telemetry(): a few fields per point, extras every 10/20/40 points,
// and the symbol table's periodic full-table frames.
static std::string sparsePoint(SymbolTable &t, unsigned n) {
    BinaryLineProtocol p(t, "mppt"); p.addTag("device", "bench");
    const float s = std::sin(n * 0.03f) + float(n * 7919 % 100) * 1e-3f;
    p.addField("I", 3.2f + s, 3); p.addField("Ui", 38.2f + s, 2); p.addField("Uo", 27.1f + 0.01f * s, 2);
    p.addField("P", 90.0f + 9 * s, 2); p.addField("E", 1234.5f + n * 1e-3f, 1);
    if (n % 20 == 0) { p.addField("pwm_dir_f", s, 2); p.addField("mppt_state", 2); p.addField("Ro", 12.f + s, 2); }
    if (n % 40 == 0) {
        p.addField("mcu_temp", 45.f + s, 1); p.addField("lag", int(n % 300)); p.addField("heap", int(20000 + n % 5000));
        p.addField("vcell", 3.33f, 3); p.addField("bms_age", int(n % 10)); p.addField("chg", 0);
    }
    p.addField("pwm_duty", int(800 + n % 50));
    if (n % 10 == 0) { p.addField("pwm_ls_duty", int(700 + n % 50)); p.addField("pwm_dcm", false); }
    p.setTimeMs();
    return p.take();
}

// Many batches as telemetry.cpp packs them: every allocation is returned after each batch.
static void noGrowth() {
    SymbolTable table;
    TelePacketEncoder encoder;
    TelePacketBatch batch;
    std::vector<std::string> packets;
    size_t base = 0, worst = 0;
    for (unsigned b = 0, n = 0; b < 600; ++b) {
        for (;;) {
            const std::string pt = sparsePoint(table, n);
            if (!batch.fits(pt.size())) break;
            batch.append(pt, 0); ++n;
        }
        const size_t before = live; peak = live;
        assert(encoder.pack(batch.raw, 1440, packets));
        worst = std::max(worst, peak - before);
        batch.clear(); packets.clear();
        if (b == 10) base = live;
        assert(b <= 10 || live == base);
    }
    printf("sparse stream: 600 batches, live after each %zu B, peak %zu B\n", base, worst);
    assert(worst <= 5632);
}

int main() {
    noGrowth();
    SymbolTable table;
    TelePacketEncoder encoder;
    size_t worst = 0;
    for (int batch = 0, i = 0; batch < 6; ++batch) {
        std::string raw;
        for (;;) {
            const std::string pt = point(table, i);
            if (raw.size() + pt.size() > TelePacketBatch::CAP) break;
            raw += pt; ++i;
        }
        std::vector<std::string> packets;
        packets.reserve(4);
        const size_t before = live; peak = live;
        assert(encoder.pack(raw, 1440, packets));
        const size_t used = peak - before;
        if (used > worst) worst = used;
        if (batch) assert(packets.size() == 1 && uint8_t(packets[0][0]) == 2);
        printf("batch %d: %zu B raw -> %zu B, peak %zu B\n", batch, raw.size(), packets[0].size(), used);
    }
    // 64-bit host bytes without allocator overhead: 4.8 KB here; the encoder
    // before 2026-12-08 needed 6.6 KB (10.3 KB on the saved fry/flat corpus).
    constexpr size_t BUDGET = 5632;
    printf("pmini heap peak %zu B (budget %zu)\n", worst, BUDGET);
    assert(worst <= BUDGET);
    puts("pmini-heap tests passed");
}
