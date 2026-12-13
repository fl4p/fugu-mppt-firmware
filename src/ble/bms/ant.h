#pragma once

// ANT BMS (2021+ boards, "7E A1" protocol): frames 7E A1 <func> <addr LE> <len> <data> <crc LE> AA 55, the crc
// being CRC-16/MODBUS from A1 to the end of <data>. Status request func 0x01, reply 0x11. A frame ends at its crc:
// long replies may carry an extra section before AA 55, which the assembler skips.

#include "bms_proto.h"

namespace bms {

struct Ant final : Proto {
    constexpr Ant() : Proto("ant", {0xffe0, 0xffe1, 0xffe1}) {}

    static uint16_t crc16(const uint8_t *p, size_t n) {
        uint16_t c = 0xffff;
        while (n--) {
            c ^= *p++;
            for (uint8_t k = 0; k < 8; ++k) c = c & 1 ? (c >> 1) ^ 0xa001 : c >> 1;
        }
        return c;
    }

    size_t request(uint8_t step, uint8_t *out) override {
        if (step) return 0;
        static const uint8_t r[] = {0x7e, 0xa1, 0x01, 0x00, 0x00, 0xbe, 0x18, 0x55, 0xaa, 0x55};
        memcpy(out, r, sizeof r);
        return sizeof r;
    }

    // 0x11 only. Payload: 2 bytes per cell and probe, then 56 (up to the cycled capacity) to 130 bytes (vendor
    // table; captures send 106), slack for newer firmware
    int frameLen(const uint8_t *b, size_t n) const override {
        if (b[0] != 0x7e || (n > 1 && b[1] != 0xa1) || (n > 2 && b[2] != 0x11)) return -1;
        if (n < 6) return 0;
        const int l = b[5], v = n < 10 ? 0 : 2 * (b[8] + b[9]);
        if (l < 56 + v || (n >= 10 && (b[9] > CELLS_MAX || l > 160 + v))) return -1;
        return l + 8;
    }

    Result decode(const uint8_t *f, size_t n, Sample &s) override {
        if (n < 64 || f[0] != 0x7e || f[1] != 0xa1 || f[2] != 0x11 || n != f[5] + 8u) return BAD;
        if (crc16(f + 1, n - 3) != le16(f + n - 2)) return BAD;
        const uint8_t nt = f[8], nc = f[9];
        const size_t o = 34 + 2 * (nc + nt); // MOSFET temperature
        if (nc > CELLS_MAX || o + 28 > n - 2) return BAD;
        const uint8_t *d = f + o;
        s.nCells = nc;
        for (uint8_t i = 0; i < nc; ++i) s.cell_mV[i] = le16(f + 34 + 2 * i) & 0x1fff; // bits 13-15: balancer error
        s.nTemp = 0;
        for (uint8_t i = 0; i < nt; ++i) {
            const int16_t t = (int16_t) le16(f + 34 + 2 * (nc + i));
            s.addTemp(t == -40 ? NAN : t); // -40: no sensor
        }
        s.vpack = le16(d + 4) * 0.01f;
        s.ibat = (int16_t) le16(d + 6) * -0.1f; // raw: discharge positive
        s.soc = le16(d + 8);
        s.capacity = le32(d + 16) * 1e-6f;
        s.charge = le32(d + 20) * 1e-6f;
        return DONE;
    }
};

} // namespace bms
