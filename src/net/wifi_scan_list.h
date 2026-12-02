#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>

// Printable ASCII copy of a NUL-terminated SSID (at most 32 bytes), other bytes read '?'. d: 33 bytes.
inline void wifiSsidPrintable(char *d, const char *s) {
    size_t i = 0;
    for (; i < 32 && s[i]; ++i) d[i] = (unsigned char) s[i] >= 0x20 && (unsigned char) s[i] < 0x7f ? s[i] : '?';
    d[i] = 0;
}

// Indices of n scan records, strongest first: one per non-empty SSID (its strongest), at most max.
// ssid(i): NUL-terminated SSID, rssi(i): dBm.
template<class Ssid, class Rssi>
uint8_t wifiScanPick(int n, Ssid ssid, Rssi rssi, uint8_t *out, uint8_t max) {
    uint8_t k = 0;
    if (n > 255) n = 255;
    for (int i = 0; i < n; ++i) {
        const char *s = ssid(i);
        if (!*s) continue;
        const int r = rssi(i);
        uint8_t j = 0;
        while (j < k && strncmp(ssid(out[j]), s, 32)) ++j;
        if (j < k) {
            if (rssi(out[j]) >= r) continue;
            memmove(out + j, out + j + 1, k - j - 1);
            --k;
        }
        uint8_t p = k;
        while (p && rssi(out[p - 1]) < r) --p;
        if (p >= max) continue;
        if (k == max) --k;
        memmove(out + p + 1, out + p, k - p);
        out[p] = (uint8_t) i;
        ++k;
    }
    return k;
}
