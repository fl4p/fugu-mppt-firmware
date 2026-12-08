// Peak heap of one full-batch pack(), counted by a global operator new.
// Guards the encoder's working-memory budget (bench139c ran out of heap with
// a 10 KB host peak); the batch mimics a full-rate mppt stream at TelePacketBatch::CAP.
#include "tele/tele_packet.h"
#include "tele/sym_line_protocol.h"
#include <cassert>
#include <cmath>
#include <cstdio>
#include <cstdlib>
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

int main() {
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
