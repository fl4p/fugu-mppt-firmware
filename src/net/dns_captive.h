#pragma once

// Captive DNS: turns the query in b (n bytes, buffer of cap bytes) into its reply in place. An A query
// is answered with ip (network order, TTL 60), any other type with no answer. Returns the reply length,
// or 0 for a packet to ignore (a response, not one question, a bad name, no room for the answer).

#include <cstdint>
#include <cstring>

inline int dnsCaptiveReply(uint8_t *b, int n, int cap, uint32_t ip) {
    if (n < 12 || (b[2] & 0x80) || b[4] || b[5] != 1) return 0;
    int p = 12;
    while (p < n && b[p] && b[p] < 64) p += b[p] + 1;
    if (p >= n || b[p]) return 0; // name runs past the packet, or a compression pointer
    p += 5;
    if (p > n || p + 16 > cap) return 0;
    const bool a = b[p - 4] == 0 && b[p - 3] == 1 && b[p - 2] == 0 && b[p - 1] == 1;
    b[2] = 0x84 | (b[2] & 0x01);
    b[3] = 0x80;
    b[6] = 0;
    b[7] = a;
    b[8] = b[9] = b[10] = b[11] = 0;
    if (a) {
        static const uint8_t rr[] = {0xc0, 0x0c, 0, 1, 0, 1, 0, 0, 0, 60, 0, 4};
        memcpy(b + p, rr, sizeof rr);
        memcpy(b + p + sizeof rr, &ip, 4);
        p += sizeof rr + 4;
    }
    return p;
}
