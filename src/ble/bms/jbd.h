#pragma once

// JBD / Xiaoxiang Smart BMS: requests DD A5 <cmd> 00 <sum> 77; replies DD <cmd> <status> <len> <data> <sum> 77, the
// sum being 0x10000 minus the byte sum from <status> to the end of <data>. 0x03 basic info, 0x04 cell voltages.

#include "bms_proto.h"

namespace bms {

struct Jbd final : Proto {
    constexpr Jbd() : Proto("jbd", {0xff00, 0xff01, 0xff02}) {}

    size_t request(uint8_t step, uint8_t *out) override {
        if (step > 1) return 0;
        const uint8_t cmd = step ? 0x04 : 0x03;
        const uint8_t r[] = {0xdd, 0xa5, cmd, 0x00, 0xff, (uint8_t) (0x100 - cmd), 0x77};
        memcpy(out, r, sizeof r);
        return sizeof r;
    }

    int frameLen(const uint8_t *b, size_t n) const override {
        if (b[0] != 0xdd) return -1;
        return n < 4 ? 0 : b[3] > 100 ? -1 : b[3] + 7; // largest reply: 32 cells, 64 bytes
    }

    Result decode(const uint8_t *f, size_t n, Sample &s) override {
        if (n < 7 || f[n - 1] != 0x77 || f[2] != 0) return BAD;
        uint16_t sum = 0;
        for (size_t i = 2; i < n - 3; ++i) sum += f[i];
        if ((uint16_t) (0x10000 - sum) != be16(f + n - 3)) return BAD;
        const uint8_t *d = f + 4, len = f[3];
        if (f[1] == 0x04) {
            if (len % 2) return BAD;
            s.nCells = 0;
            for (uint8_t i = 0; i + 1 < len && s.nCells < CELLS_MAX; i += 2) s.cell_mV[s.nCells++] = be16(d + i);
            return DONE;
        }
        if (f[1] != 0x03 || len < 23) return BAD;
        const uint8_t nt = d[22];
        if (len < 23 + 2 * nt) return BAD;
        // high-range boards count in 100 mA / 100 mAh: FET bit 7, or 0x88 after the temperatures (JBD app 2.0.6)
        const uint8_t q = 23 + 2 * nt;
        const float k = (d[20] & 0x80) || (len > q && d[q] == 0x88) ? 0.1f : 0.01f;
        s.vpack = be16(d) * 0.01f;
        s.ibat = (int16_t) be16(d + 2) * k;
        s.charge = be16(d + 4) * k;
        s.capacity = be16(d + 6) * k;
        s.soc = d[19];
        s.nTemp = 0;
        for (uint8_t i = 0; i < nt; ++i) s.addTemp((be16(d + 23 + 2 * i) - 2731) * 0.1f);
        return PART;
    }
};

} // namespace bms
