#pragma once

#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>

// A byte string that may hold any byte; p == nullptr: absent.
struct HaStr {
    const char *p = nullptr;
    size_t n = 0;
};

// One `_home-assistant._tcp` announcement.
struct HaInst {
    HaStr inst, host, version, internalUrl, baseUrl; // host: SRV target without ".local"
    uint16_t port = 0; // SRV, 0 = none
    uint32_t ip4 = 0;  // A record in lwip order (first octet in the low byte), 0 = none
};

// encoded value limits of a line field
constexpr size_t kHaInstMax = 64, kHaUrlMax = 100, kHaVerMax = 24, kHaHostMax = 72;
// "ha find: <inst> url=<url> version=<ver> host=<host>.local port=<port>"
constexpr size_t kHaFindLine = 9 + kHaInstMax + 5 + kHaUrlMax + 9 + kHaVerMax + 6 + kHaHostMax + 6 + 5 + 1;

// bytes a value keeps as they are; the others read %XX
inline bool haRaw(unsigned char c) {
#ifdef HA_FIND_KNOWN_BAD // host test only: escaping off
    return c;
#else
    return c > 0x20 && c < 0x7f && c != '%' && c != '?';
#endif
}

// Appends v percent-encoded, or "?" when v is absent, empty or encodes to more than max chars. suffix follows a value.
inline void haPut(char *d, size_t &o, HaStr v, size_t max, const char *suffix = "") {
    static const char hx[] = "0123456789ABCDEF";
    const size_t sl = strlen(suffix);
    size_t w = 0;
    for (size_t i = 0; v.p && i < v.n; ++i) {
        const auto c = (unsigned char) v.p[i];
        if (w + (haRaw(c) ? 1 : 3) + sl > max) {
            w = 0;
            break;
        }
        if (haRaw(c)) d[o + w++] = (char) c;
        else d[o + w] = '%', d[o + w + 1] = hx[c >> 4], d[o + w + 2] = hx[c & 15], w += 3;
    }
    if (w) memcpy(d + o + w, suffix, sl), w += sl;
    else d[o + w++] = '?';
    o += w;
}

// http(s)://<something>, printable ASCII without spaces, fits kHaUrlMax encoded
inline bool haUrlOk(HaStr u) {
    if (!u.p) return false;
    const size_t s = u.n > 7 && !memcmp(u.p, "http://", 7) ? 7 : u.n > 8 && !memcmp(u.p, "https://", 8) ? 8 : 0;
    size_t w = 0;
    for (size_t i = 0; s && i < u.n; ++i) {
        if ((unsigned char) u.p[i] <= 0x20 || (unsigned char) u.p[i] >= 0x7f) return false;
        w += haRaw(u.p[i]) ? 1 : 3;
    }
    return s && w <= kHaUrlMax;
}

// One result line into d (kHaFindLine bytes), returns its length. URL: TXT internal_url, else base_url, else
// http://<A>[:<SRV port>] (no port for 80), else "?". Values are percent-encoded (haRaw), "?" = absent.
inline size_t haFindLine(char *d, const HaInst &r) {
    char ub[32];
    HaStr url = haUrlOk(r.internalUrl) ? r.internalUrl : haUrlOk(r.baseUrl) ? r.baseUrl : HaStr{};
    if (!url.p && r.ip4 && r.port) {
        const uint32_t a = r.ip4;
        int n = snprintf(ub, sizeof ub, "http://%u.%u.%u.%u", (unsigned) (a & 255), (unsigned) (a >> 8 & 255),
                         (unsigned) (a >> 16 & 255), (unsigned) (a >> 24));
        if (r.port != 80) n += snprintf(ub + n, sizeof ub - n, ":%u", (unsigned) r.port);
        url = {ub, (size_t) n};
    }
    size_t o = 0;
    auto lit = [&](const char *s) { memcpy(d + o, s, strlen(s)), o += strlen(s); };
    lit("ha find: ");
    haPut(d, o, r.inst, kHaInstMax);
    lit(" url=");
    haPut(d, o, url, kHaUrlMax);
    lit(" version=");
    haPut(d, o, r.version, kHaVerMax);
    lit(" host=");
    haPut(d, o, r.host, kHaHostMax, ".local");
    lit(" port=");
    o += r.port ? snprintf(d + o, 6, "%u", (unsigned) r.port) : (d[o] = '?', 1);
    d[o] = 0;
    return o;
}
