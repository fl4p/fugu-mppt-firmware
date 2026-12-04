#pragma once

// Home Assistant BMS source: render_template text and result parsing. No ESP dependencies.

#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>

// roles, in template order: cell max, battery current, remaining charge, pack voltage, capacity, cell spread,
// temperatures 1..4
enum HaRole : uint8_t { HrCell, HrIbat, HrCharge, HrVpack, HrCap, HrDelta, HrTemp0, HrN = HrTemp0 + 4 };
inline constexpr char kHaRoleKey[HrN + 1] = "ciqvkd0123";
enum HaUnitKind : uint8_t { HuVolt, HuAmp, HuAh, HuTemp };

inline constexpr HaUnitKind haUnitKind(uint8_t r) {
    return r == HrCell || r == HrVpack || r == HrDelta ? HuVolt : r == HrIbat ? HuAmp : r == HrCharge || r == HrCap ? HuAh : HuTemp;
}

// sensor.bat_caravan_cell_voltages_max: <domain>.<object_id>, lowercase, digits and '_' only
inline bool haEntityOk(const char *e) {
    const char *dot = strchr(e, '.');
    if (!dot || dot == e || !dot[1] || strlen(e) > 96) return false;
    for (const char *p = e; *p; ++p)
        if (!(*p >= 'a' && *p <= 'z') && !(*p >= '0' && *p <= '9') && *p != '_' && p != dot) return false;
    return true;
}

// ws://host[:port][/path] or http://host[:port][/base] (no TLS) into host, port and the WebSocket path (a ws:// path
// as given, else <base>/api/websocket). nullptr, or why not.
inline const char *haUrlParse(const std::string &url, std::string &host, uint16_t &port, std::string &path) {
    std::string rest;
    bool http = false;
    if (url.rfind("ws://", 0) == 0) rest = url.substr(5);
    else if (url.rfind("http://", 0) == 0) rest = url.substr(7), http = true;
    else if (url.rfind("wss://", 0) == 0 || url.rfind("https://", 0) == 0) return "url: no TLS in this build, use ws:// or http://";
    else return "url must start with ws:// or http://";
    const auto slash = rest.find('/');
    host = rest.substr(0, slash), path = slash == std::string::npos ? "" : rest.substr(slash);
    const auto colon = host.rfind(':');
    long p = 80;
    if (colon != std::string::npos) {
        char *e;
        p = strtol(host.c_str() + colon + 1, &e, 10);
        if (*e || p <= 0 || p >= 65536) return "url: bad port";
        host.resize(colon);
    }
    if (host.empty()) return "url: no host";
    while (!path.empty() && path.back() == '/') path.pop_back();
    if (http || path.empty()) path += "/api/websocket";
    port = (uint16_t) p;
    return nullptr;
}

// a long-lived access token: 20..512 characters of a JWT
inline bool haTokenOk(const std::string &t) {
    if (t.size() < 20 || t.size() > 512) return false;
    for (char c: t)
        if (!((c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z') || (c >= '0' && c <= '9') || c == '.' || c == '_' || c == '-'))
            return false;
    return true;
}

// `ha scan` filter: part of an entity id
inline bool haFilterOk(const char *f) {
    const size_t l = strlen(f);
    if (!l || l > 48) return false;
    for (const char *p = f; *p; ++p)
        if (!(*p >= 'a' && *p <= 'z') && !(*p >= '0' && *p <= '9') && *p != '_' && *p != '.') return false;
    return true;
}

// JSON body for POST /api/template: one "<entity>=<state>|<unit>\n" per sensor with a numeric state and a unit
// some role takes, without per-cell voltages; with filters, only entity ids containing one of them. Returns the
// length, 0 when it does not fit (cap includes the NUL).
inline size_t haScanBody(char *out, size_t cap, const char *const *f, uint8_t nf) {
    size_t n = 0;
    auto put = [&](const char *s) {
        const size_t l = strlen(s);
        if (n + l < cap) memcpy(out + n, s, l);
        n += l;
    };
    put("{\"template\":\"{%for s in states.sensor if s.state is is_number and s.attributes.unit_of_measurement in "
        "['V','mV','A','mA','Ah','mAh','\xC2\xB0" "C','\xC2\xB0" "F','K'] and not s.entity_id is search('cell_?volt[a-z]*_[0-9]+$')");
    for (uint8_t i = 0; i < nf; ++i) put(i ? " or '" : " and ('"), put(f[i]), put("' in s.entity_id");
    if (nf) put(")");
    put("%}{{s.entity_id}}={{s.state}}|{{s.attributes.unit_of_measurement}}\\n{%endfor%}\"}");
    if (n >= cap) return 0;
    out[n] = 0;
    return n;
}

// "sensor.x=3.31|V" into "sensor.x = 3.31 V"; 0 when the line is not of that form (cap includes the NUL)
inline size_t haScanLine(char *out, size_t cap, const char *s, size_t len) {
    const char *eq = (const char *) memchr(s, '=', len), *end = s + len;
    const char *bar = eq ? (const char *) memchr(eq, '|', end - eq) : nullptr;
    if (!bar || eq - s > 96 || bar - eq - 1 < 1 || bar - eq - 1 > 24 || end - bar - 1 < 1 || end - bar - 1 > 8) return 0;
    char e[97];
    memcpy(e, s, eq - s), e[eq - s] = 0;
    if (!haEntityOk(e)) return 0;
    for (const char *p = eq + 1; p < end; ++p)
        if ((unsigned char) *p < 0x20 || *p == ' ') return 0;
    const int n = snprintf(out, cap, "%s = %.*s %.*s", e, (int) (bar - eq - 1), eq + 1, (int) (end - bar - 1), bar + 1);
    return n > 0 && (size_t) n < cap ? (size_t) n : 0;
}

// A macro, then "<key>=<state>|<unit>|<last_reported, epoch s>;" per configured role and "z=<HA now, epoch s>".
// now() makes HA render it again each minute, so a steady pack still reports. Only single quotes: the text goes
// into a JSON string as is. Returns the length, 0 when it does not fit (cap includes the NUL) or no role is set.
inline size_t haBuildTemplate(char *out, size_t cap, const char *const ent[HrN]) {
    size_t n = 0;
    bool any = false;
    auto put = [&](const char *s) {
        const size_t l = strlen(s);
        if (n + l < cap) memcpy(out + n, s, l);
        n += l;
    };
    put("{%macro r(k,e)%}{{k}}={{states(e)}}|{{state_attr(e,'unit_of_measurement')}}|"
        "{%set s=states[e]%}{{s.last_reported.timestamp() if s else ''}};{%endmacro%}");
    for (uint8_t r = 0; r < HrN; ++r) {
        if (!ent[r] || !*ent[r]) continue;
        const char k[2] = {kHaRoleKey[r], 0};
        put("{{r('"), put(k), put("','"), put(ent[r]), put("')}}");
        any = true;
    }
    put("z={{now().timestamp()}}");
    if (!any || n >= cap) return 0;
    out[n] = 0;
    return n;
}

// The string value of "key" in a flat JSON text, unescaped into out (UTF-8 for \uXXXX in the BMP). False when
// absent, not a string or longer than cap-1.
inline bool haJsonStr(const char *js, size_t len, const char *key, char *out, size_t cap) {
    const size_t kl = strlen(key);
    const char *end = js + len;
    for (const char *p = js; p + kl + 2 < end; ++p) {
        if (*p != '"' || memcmp(p + 1, key, kl) != 0 || p[kl + 1] != '"') continue;
        const char *q = p + kl + 2;
        while (q < end && (*q == ' ' || *q == '\t' || *q == '\n' || *q == '\r')) ++q;
        if (q >= end || *q != ':') continue;
        for (++q; q < end && (*q == ' ' || *q == '\t' || *q == '\n' || *q == '\r'); ++q) {}
        if (q >= end || *q != '"') return false;
        size_t n = 0;
        for (++q; q < end; ++q) {
            unsigned c = (unsigned char) *q;
            if (c == '"') {
                out[n] = 0;
                return true;
            }
            if (c == '\\') {
                if (++q >= end) return false;
                switch (*q) {
                    case 'n': c = '\n'; break;
                    case 't': c = '\t'; break;
                    case 'r': c = '\r'; break;
                    case 'b': c = '\b'; break;
                    case 'f': c = '\f'; break;
                    case 'u': {
                        if (q + 4 >= end) return false;
                        char h[5] = {q[1], q[2], q[3], q[4], 0};
                        char *he;
                        c = (unsigned) strtoul(h, &he, 16);
                        if (he != h + 4) return false;
                        q += 4;
                        if (c >= 0x80) { // 2 or 3 UTF-8 bytes; surrogate pairs are not needed here
                            if (n + 3 >= cap) return false;
                            if (c < 0x800) out[n++] = (char) (0xC0 | c >> 6);
                            else out[n++] = (char) (0xE0 | c >> 12), out[n++] = (char) (0x80 | (c >> 6 & 0x3F));
                            c = 0x80 | (c & 0x3F);
                        }
                        break;
                    }
                    default: c = (unsigned char) *q; // \" \\ \/
                }
            }
            if (n + 1 >= cap) return false;
            out[n++] = (char) c;
        }
        return false;
    }
    return false;
}

// true when "key" in a flat JSON text holds the literal true
inline bool haJsonTrue(const char *js, size_t len, const char *key) {
    const size_t kl = strlen(key);
    const char *end = js + len;
    for (const char *p = js; p + kl + 2 < end; ++p) {
        if (*p != '"' || memcmp(p + 1, key, kl) != 0 || p[kl + 1] != '"') continue;
        const char *q = p + kl + 2;
        while (q < end && (*q == ' ' || *q == '\t' || *q == '\n' || *q == '\r')) ++q;
        if (q >= end || *q != ':') continue;
        for (++q; q < end && (*q == ' ' || *q == '\t' || *q == '\n' || *q == '\r'); ++q) {}
        return end - q >= 4 && !memcmp(q, "true", 4);
    }
    return false;
}

// value in the unit of its role (V, A, Ah, °C); NAN for a unit that does not fit the role
inline float haScale(HaUnitKind k, float v, const char *u, size_t ul) {
    auto is = [&](const char *s) { return ul == strlen(s) && memcmp(u, s, ul) == 0; };
    switch (k) {
        case HuVolt: return is("V") ? v : is("mV") ? v * 1e-3f : NAN;
        case HuAmp: return is("A") ? v : is("mA") ? v * 1e-3f : NAN;
        case HuAh: return is("Ah") ? v : is("mAh") ? v * 1e-3f : NAN;
        case HuTemp:
            if (is("\xC2\xB0" "C") || is("C")) return v;
            if (is("\xC2\xB0" "F") || is("F")) return (v - 32.f) * (5.f / 9.f);
            if (is("K")) return v - 273.15f;
            return NAN;
    }
    return NAN;
}

struct HaSample {
    float v[HrN];      // NAN: role not configured, state not numeric (unavailable, unknown) or unit refused
    double rep[HrN];   // when the entity last reported to HA [epoch s, HA clock], 0 unknown
    uint16_t badUnit;  // bit r: role r has a numeric state in a unit it cannot use
    double now;        // HA clock at the render [epoch s], 0 unknown
};

// Parses a rendered template ("c=3.45|V|1733234561.2;...;z=1733234567.4"). False when no "z=" closes it.
inline bool haParseResult(const char *s, size_t len, HaSample &o) {
    for (float &x: o.v) x = NAN;
    for (double &a: o.rep) a = 0;
    o.badUnit = 0;
    o.now = 0;
    const char *p = s, *end = s + len;
    auto num = [](const char *b, const char *e, double &v) {
        char t[24];
        const size_t l = e - b;
        if (!l || l >= sizeof t) return false;
        memcpy(t, b, l), t[l] = 0;
        char *te;
        v = strtod(t, &te);
        return te != t && !*te && std::isfinite(v);
    };
    while (p < end) {
        while (p < end && (*p == ';' || *p == ' ' || *p == '\n')) ++p;
        if (p + 2 > end || p[1] != '=') return false;
        const char key = *p;
        p += 2;
        const char *semi = (const char *) memchr(p, ';', end - p);
        const char *fe = semi ? semi : end;
        if (key == 'z') {
            if (fe - p >= 24) return false;
            if (!num(p, fe, o.now)) o.now = 0;
            return true;
        }
        const char *kp = strchr(kHaRoleKey, key);
        const char *b1 = (const char *) memchr(p, '|', fe - p);
        const char *b2 = b1 ? (const char *) memchr(b1 + 1, '|', fe - b1 - 1) : nullptr;
        if (kp && b2) {
            const uint8_t r = (uint8_t) (kp - kHaRoleKey);
            double v, a;
            if (num(b2 + 1, fe, a) && a > 0) o.rep[r] = a;
            if (num(p, b1, v) && std::isfinite((float) v)) {
                o.v[r] = haScale(haUnitKind(r), (float) v, b1 + 1, b2 - b1 - 1);
                if (std::isnan(o.v[r])) o.badUnit |= 1u << r;
            }
        }
        p = fe;
    }
    return false;
}

// Last delivery per role: the entity's report time then [epoch s, HA clock] and the device time [ms], 0 never.
struct HaGate {
    double rep[HrN];
    uint32_t atMs[HrN];
};

// Roles to hand to the charger now (bit r), recorded in g. The entities count as one source, alive while the newest
// report of any of them is at most maxAgeS old by HA's clock: Home Assistant does not record an unchanged MQTT value,
// so a steady entity's own report time says nothing. While alive, a numeric value goes out when its entity reported
// since the last delivery, and unchanged every repeatMs. Capacity goes out whether the source is alive or not.
inline uint16_t haDeliver(const HaSample &o, uint16_t roles, HaGate &g, uint32_t nowMs, double maxAgeS, uint32_t repeatMs) {
    double newest = 0;
    for (uint8_t r = 0; r < HrN; ++r)
        if (roles & 1u << r && o.rep[r] > newest) newest = o.rep[r];
    const bool alive = o.now > 0 && newest > 0 && o.now - newest <= maxAgeS;
    uint16_t out = 0;
    for (uint8_t r = 0; r < HrN; ++r) {
        if (!(roles & 1u << r) || std::isnan(o.v[r]) || (!alive && r != HrCap)) continue;
        const bool fresh = o.rep[r] > 0 && o.rep[r] != g.rep[r];
        if (!fresh && !(g.atMs[r] && nowMs - g.atMs[r] >= repeatMs)) continue;
        g.rep[r] = o.rep[r], g.atMs[r] = nowMs | 1;
        out |= 1u << r;
    }
    return out;
}
