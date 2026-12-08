#pragma once

// BMS frame from a BLE advertisement (batmon-ha fugu_adv sink): manufacturer data, company id 0xFFFF, 24 bytes LE:
//   u8 magic 0xB7, u8 version 1, u32 counter (unix s), u16 Vcell_max mV (0 n/a), i16 Ibat 10 mA (INT16_MIN n/a),
//   u16 Vpack 10 mV, u16 charge 0.1 Ah, u16 capacity 0.1 Ah, u16 cell spread mV (0xFFFF n/a),
//   i8 temp1, i8 temp2 degC (-128 n/a), 4 B HMAC-SHA256(key, ff ff + bytes 0..19)

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

#ifdef ESP_PLATFORM
#include "lib/sha256.h"
#else
#include "sha256_host.h"
#endif

namespace bms_adv {

constexpr uint8_t MAGIC = 0xB7, VERSION = 1, FRAME_LEN = 24, BODY_LEN = 20, KEY_MAX = 32;

struct Frame {
    uint32_t counter;
    float vcell, ibat, vpack, charge, capacity, delta, temp[2]; // NAN: n/a
};

// False when hashing failed (out then holds no tag)
inline bool hmacSha256(const uint8_t *key, size_t kn, const uint8_t *msg, size_t mn, uint8_t out[32]) {
    uint8_t k[64]{}, pad[64], ih[32];
    if (kn > 64) {
        Sha256 h;
        h.update(key, kn);
        if (!h.finish(k)) return false;
    } else memcpy(k, key, kn);
    for (int i = 0; i < 64; ++i) pad[i] = k[i] ^ 0x36;
    Sha256 in;
    in.update(pad, 64);
    in.update(msg, mn);
    if (!in.finish(ih)) return false;
    for (int i = 0; i < 64; ++i) pad[i] = k[i] ^ 0x5c;
    Sha256 o;
    o.update(pad, 64);
    o.update(ih, 32);
    return o.finish(out);
}

// Hex key of 16..32 bytes; returns its length, 0 when invalid
inline size_t parseKey(const char *s, uint8_t key[KEY_MAX]) {
    size_t n = strlen(s);
    if (n % 2 || n < 32 || n > 2 * KEY_MAX) return 0;
    auto nib = [](char c) { return c >= '0' && c <= '9' ? c - '0' : c >= 'a' && c <= 'f' ? c - 'a' + 10
                                                         : c >= 'A' && c <= 'F' ? c - 'A' + 10 : -1; };
    for (size_t i = 0; i < n / 2; ++i) {
        int h = nib(s[2 * i]), l = nib(s[2 * i + 1]);
        if (h < 0 || l < 0) return 0;
        key[i] = (uint8_t) (h << 4 | l);
    }
    return n / 2;
}

// The frame inside an advertisement's AD structures, or nullptr
inline const uint8_t *find(const uint8_t *ad, size_t n) {
    for (size_t i = 0; i + 1 < n;) {
        const size_t l = ad[i];
        if (!l || i + 1 + l > n) break;
        if (l == 3 + FRAME_LEN && ad[i + 1] == 0xFF && ad[i + 2] == 0xFF && ad[i + 3] == 0xFF && ad[i + 4] == MAGIC)
            return ad + i + 4;
        i += 1 + l;
    }
    return nullptr;
}

// False: wrong version or tag, or the tag could not be computed
inline bool decode(const uint8_t *f, const uint8_t *key, size_t kn, Frame &o) {
    if (f[0] != MAGIC || f[1] != VERSION) return false;
    uint8_t msg[2 + BODY_LEN] = {0xFF, 0xFF}, tag[32]{};
    memcpy(msg + 2, f, BODY_LEN);
    if (!hmacSha256(key, kn, msg, sizeof msg, tag)) return false;
    uint8_t d = 0;
    for (int i = 0; i < 4; ++i) d |= tag[i] ^ f[BODY_LEN + i];
    if (d) return false;
    auto u16 = [f](int i) { return (uint16_t) (f[i] | f[i + 1] << 8); };
    auto opt = [](uint16_t v, float s) { return v == 0xFFFF ? NAN : v * s; };
    o.counter = (uint32_t) f[2] | f[3] << 8 | f[4] << 16 | (uint32_t) f[5] << 24;
    o.vcell = u16(6) ? u16(6) * 1e-3f : NAN;
    const auto i = (int16_t) u16(8);
    o.ibat = i == INT16_MIN ? NAN : i * 0.01f;
    o.vpack = opt(u16(10), 0.01f);
    o.charge = opt(u16(12), 0.1f);
    o.capacity = opt(u16(14), 0.1f);
    o.delta = opt(u16(16), 1e-3f);
    for (int k = 0; k < 2; ++k) o.temp[k] = (int8_t) f[18 + k] == -128 ? NAN : (float) (int8_t) f[18 + k];
    return true;
}

} // namespace bms_adv
