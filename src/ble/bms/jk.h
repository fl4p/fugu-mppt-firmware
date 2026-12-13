#pragma once

// JK (Jikong) JK02 BLE BMS. Requests AA 55 90 EB <cmd> 00 <13 x 00> <sum8>: 0x97 device info, 0x96 settings,
// after which the BMS streams cell info. Replies are 300 B: 55 AA EB 90 <type> <counter> ... <sum8>, type 0x01
// settings, 0x02 cell info, 0x03 device info. Cell info has a 24S (fw < 11) and a 32S layout (fields +32 B).

#include "bms_proto.h"

namespace bms {

struct Jk final : Proto {
    static constexpr size_t LEN = 300;

    constexpr Jk() : Proto("jk", {0xffe0, 0xffe1, 0xffe1}) {}

    void reset() override { cells = info = sent = tries = 0, wide = 1, cap = NAN; }

    size_t request(uint8_t step, uint8_t *out) override {
        if (!step) sent = 0;
        uint8_t cmd = 0x96;
        if (!info && tries < 2 && !(sent & 1)) cmd = 0x97, ++tries;
        else if (sent & 2) return 0;
        sent |= cmd == 0x97 ? 1 : 2;
        memset(out, 0, 20);
        const uint8_t h[] = {0xaa, 0x55, 0x90, 0xeb, cmd};
        memcpy(out, h, sizeof h);
        out[19] = (uint8_t) (0x7a + cmd); // sum8, AA+55+90+EB = 0x27A
        return 20;
    }

    int frameLen(const uint8_t *b, size_t n) const override {
        for (size_t i = 0; i < 5 && i < n; ++i)
            if (i < 4 ? b[i] != H[i] : !b[4] || b[4] > 3) return -1;
        return n < 5 ? 0 : (int) LEN;
    }

    Result decode(const uint8_t *f, size_t n, Sample &s) override {
        if (n != LEN) return BAD;
        uint8_t sum = 0;
        for (size_t i = 0; i < LEN - 1; ++i) sum += f[i];
        if (sum != f[LEN - 1]) return BAD;
        // a header inside: a notification got lost and the next frame starts here
        for (size_t i = 1; i + 4 <= LEN; ++i)
            if (!memcmp(f + i, H, 4)) return BAD;
        if (f[4] == 3) {
            uint8_t v = 0; // sw version major, "19.04"
            for (const uint8_t *p = f + 30; p < f + 32 && *p >= '0' && *p <= '9'; ++p) v = v * 10 + *p - '0';
            if (v) wide = v >= 11, info = 1;
            return PART;
        }
        if (f[4] == 1) {
            if (!f[114] || f[114] > CELLS_MAX) return BAD;
            cells = f[114];
            cap = le32(f + 130) * 1e-3f;
            return PART;
        }
        if (!cells) return PART; // settings first
        uint8_t w = wide;
        if (!plausible(f, w) && !plausible(f, w ^= 1)) return BAD;
        wide = w;
        const uint8_t *d = f + (w ? 32 : 0);
        s.nCells = cells;
        for (uint8_t i = 0; i < cells; ++i) s.cell_mV[i] = le16(f + 6 + 2 * i);
        s.vpack = le32(d + 118) * 1e-3f;
        s.ibat = (int32_t) le32(d + 126) * 1e-3f;
        s.charge = le32(d + 142) * 1e-3f;
        s.capacity = cap;
        // BMS-aged capacity (32S) or the nominal one give SOC finer than the 1 % byte
        const float aged = w ? le32(d + 146) * 1e-3f : 0, c = aged > 0 ? aged : cap;
        s.soc = c > 0 && s.charge > 0 ? s.charge / c * 100 : d[141];
        s.nTemp = 0;
        addT(s, d + 130);
        addT(s, d + 132);
        for (uint8_t k = 0; w && k < 3; ++k) // T3..T5 with their presence bits
            if (d[262] >> (3 + k) & 1) addT(s, d + 222 + 2 * k);
        return DONE;
    }

private:
    static constexpr uint8_t H[4] = {0x55, 0xaa, 0xeb, 0x90};
    float cap = NAN;
    uint8_t cells = 0, wide = 1, info = 0, sent = 0, tries = 0;

    static void addT(Sample &s, const uint8_t *p) {
        const int16_t t = (int16_t) le16(p);
        if (t != -2000) s.addTemp(t * 0.1f);
    }

    // cell info read with layout w is physical: an 8-bit sum passes a spliced frame once in 256
    bool plausible(const uint8_t *f, uint8_t w) const {
        const uint8_t slots = w ? 32 : 24, *d = f + (w ? 32 : 0);
        if (cells > slots) return false;
        uint32_t mv = 0;
        uint8_t live = 0;
        for (uint8_t i = 0; i < slots; ++i) {
            const uint16_t v = le16(f + 6 + 2 * i);
            if (v && (v < 500 || v > 5000)) return false;
            mv += v, live += v > 0;
        }
        const float cs = mv * 1e-3f, cur = (int32_t) le32(d + 126) * 1e-3f;
        if (live > cells || fabsf(le32(d + 118) * 1e-3f - cs) > 0.15f * cs + 1 || fabsf(cur) > 2000 || d[141] > 100)
            return false;
        for (uint8_t i = 130; i < 134; i += 2) {
            const int16_t t = (int16_t) le16(d + i);
            if (t != -2000 && (t < -500 || t > 1500)) return false;
        }
        return true;
    }
};

} // namespace bms
