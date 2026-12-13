#pragma once

// Daly BMS, both BLE protocols (port of batmon-ha bmslib/models/daly.py, daly2.py).
// Daly (A5): 13-byte frames A5 <addr> <cmd> 08 <8 data> <sum>, sum = low byte of the first 12 bytes; requests carry
// the host address (0x80 BLE app, 0x40 PC), replies the board number 1..16. One command per request; 0x95/0x96
// reply with numbered frames of 3 cells / 7 temperatures.
// Daly2 (D2): Modbus RTU, slave 0xD2, CRC16-Modbus low byte first; one read of registers 0x00-0x3D.

#include "bms_proto.h"

namespace bms {

struct Daly final : Proto {
    uint8_t host = 0x80; // request address; switches 0x80 <-> 0x40 after a cycle without any reply

    constexpr Daly() : Proto("daly", {0xfff0, 0xfff1, 0xfff2}) {}

    void reset() override { tried = got = send = false, ph = NPH; }

    // request(0) starts a cycle; later steps give the next command once the previous reply is complete, else 0
    size_t request(uint8_t step, uint8_t *out) override {
        if (!step) {
            if (tried && !got) host ^= 0xc0;
            tried = send = true, ph = fr = 0;
        }
        if (!send || ph >= NPH) return 0;
        send = false;
        const uint8_t r[13] = {0xa5, host, CMD[ph], 0x08};
        memcpy(out, r, 12);
        out[12] = sum(r);
        return 13;
    }

    int frameLen(const uint8_t *b, size_t n) const override {
        return b[0] != 0xa5 || (n > 1 && b[1] - 1u > 15) || (n > 3 && b[3] != 8) ? -1 : 13;
    }

    Result decode(const uint8_t *f, size_t n, Sample &s) override {
        if (n != 13 || sum(f) != f[12]) return BAD;
        got = true;
        if (ph >= NPH || f[2] != CMD[ph]) return BAD;
        const uint8_t *d = f + 4;
        switch (f[2]) {
            case 0x94:
                if (!d[0] || d[0] > 48 || d[1] > 21) return BAD;
                nc = d[0], nt = d[1], s.nCells = s.nTemp = 0;
                break;
            case 0x90:
                if (be16(d + 6) > 1000) return BAD;
                s.vpack = be16(d) * 0.1f;
                s.ibat = (30000 - (int) be16(d + 4)) * 0.1f;
                s.soc = be16(d + 6) * 0.1f;
                break;
            case 0x93:
                s.charge = (int32_t) ((uint32_t) be16(d + 4) << 16 | be16(d + 6)) * 1e-3f;
                break;
            default: { // numbered frames, from 1 (batmon's captures) or 0 (Daly's V1.2 document)
                if (!fr) base = d[0];
                if (base > 1 || d[0] != base + fr) return BAD;
                const bool cells = f[2] == 0x95;
                const uint8_t k = cells ? 3 : 7, cnt = cells ? nc : nt;
                for (uint8_t j = 0, i = fr * k; j < k && i < cnt; ++j, ++i)
                    if (cells) s.cell_mV[i] = be16(d + 1 + 2 * j);
                    else s.addTemp(d[1 + j] - 40.f);
                if (++fr * k < cnt) return PART; // more frames due, no request
                if (cells) s.nCells = cnt;
            }
        }
        fr = 0;
        do ++ph; while ((ph == 3 && nc > CELLS_MAX) || (ph == 4 && !nt)); // > CELLS_MAX cells: none delivered
        if (ph >= NPH) return DONE;
        send = true;
        return PART;
    }

private:
    static constexpr uint8_t NPH = 5, CMD[NPH] = {0x94, 0x90, 0x93, 0x95, 0x96};
    uint8_t ph = NPH, fr = 0, base = 0, nc = 0, nt = 0;
    bool tried = false, got = false, send = false;

    static uint8_t sum(const uint8_t *b) {
        uint8_t s = 0;
        for (uint8_t i = 0; i < 12; ++i) s += b[i];
        return s;
    }
};

struct Daly2 final : Proto {
    constexpr Daly2() : Proto("daly2", {0xfff0, 0xfff1, 0xfff2}) {}

    size_t request(uint8_t step, uint8_t *out) override {
        if (step) return 0;
        static constexpr uint8_t r[] = {0xd2, 0x03, 0x00, 0x00, 0x00, 0x3e, 0xd7, 0xb9}; // 62 registers from 0
        memcpy(out, r, sizeof r);
        return sizeof r;
    }

    int frameLen(const uint8_t *b, size_t n) const override {
        return b[0] != 0xd2 || (n > 1 && b[1] != 0x03) || (n > 2 && b[2] != 124) ? -1 : 129;
    }

    Result decode(const uint8_t *f, size_t n, Sample &s) override {
        if (n != 129 || crc16(f, 127) != le16(f + 127)) return BAD;
        const uint8_t *d = f + 3;
        if (be16(d + 84) > 1000) return BAD;
        const uint16_t nc = be16(d + 98), nt = be16(d + 100);
        s.nCells = nc <= CELLS_MAX ? nc : 0; // cells 33-48 are not in this block
        for (uint8_t i = 0; i < s.nCells; ++i) s.cell_mV[i] = be16(d + 2 * i);
        s.nTemp = 0;
        for (uint8_t i = 0; i < nt && i < 8; ++i) {
            const uint16_t t = be16(d + 64 + 2 * i);
            if (t && t != 255) s.addTemp(t - 40.f); // the app shows 0 and 255 as no reading
        }
        s.vpack = be16(d + 80) * 0.1f;
        s.ibat = (30000 - (int) be16(d + 82)) * 0.1f;
        s.soc = be16(d + 84) * 0.1f;
        s.charge = be16(d + 96) * 0.1f;
        return DONE;
    }

    static uint16_t crc16(const uint8_t *b, size_t n) {
        uint16_t c = 0xffff;
        while (n--) {
            c ^= *b++;
            for (uint8_t i = 0; i < 8; ++i) c = c & 1 ? (c >> 1) ^ 0xa001 : c >> 1;
        }
        return c;
    }
};

} // namespace bms
