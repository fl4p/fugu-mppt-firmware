// Host tests for src/net/ha_find_fmt.h: `ha find` URL choice and value encoding.
//   clang++ -std=gnu++20 -I src -o /tmp/ha-find-test test/host-stub/ha-find-test.cpp && /tmp/ha-find-test
// Built again with -DHA_FIND_KNOWN_BAD (escaping off) as ha-find-bad, which must fail.

#include <cstdio>
#include <deque>
#include <string>
#include <vector>

#include "net/ha_find_fmt.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

static HaStr S(const char *s) { return {s, strlen(s)}; }
static std::deque<std::string> s_keep; // B() of a temporary outlives the line
static HaStr B(const std::string &s) { return {s_keep.emplace_back(s).data(), s.size()}; }

static std::string line(const HaInst &r) {
    char b[kHaFindLine + 8];
    memset(b, 'Z', sizeof b);
    const size_t n = haFindLine(b, r);
    CHECK(n < kHaFindLine && b[n] == 0 && n == strlen(b));
    CHECK(b[kHaFindLine] == 'Z'); // nothing past the buffer
    return b;
}

static int hex(char c) { return c <= '9' ? c - '0' : c - 'A' + 10; }

static std::string dec(const std::string &v) {
    std::string o;
    for (size_t i = 0; i < v.size(); ++i)
        if (v[i] == '%' && i + 2 < v.size()) o += (char) (hex(v[i + 1]) << 4 | hex(v[i + 2])), i += 2;
        else o += v[i];
    return o;
}

// the wizard's parse: one line, "ha find: " then the instance and 4 key=value words, all printable without spaces
struct Parsed { bool ok = false; std::string inst, url, version, host, port; };

static Parsed parse(const std::string &l) {
    Parsed p;
    if (l.find_first_of("\r\n") != std::string::npos || l.rfind("ha find: ", 0)) return p;
    for (unsigned char c: l) if (c < 0x20 || c >= 0x7f) return p;
    std::vector<std::string> w;
    for (size_t i = 9, e; i <= l.size(); i = e + 1) {
        e = l.find(' ', i);
        if (e == std::string::npos) e = l.size();
        w.push_back(l.substr(i, e - i));
    }
    if (w.size() != 5) return p;
    const char *k[] = {"url=", "version=", "host=", "port="};
    std::string *f[] = {&p.url, &p.version, &p.host, &p.port};
    for (int i = 0; i < 4; ++i) {
        if (w[i + 1].rfind(k[i], 0)) return p;
        *f[i] = w[i + 1].substr(strlen(k[i]));
    }
    p.inst = w[0];
    p.ok = !p.inst.empty() && !p.url.empty() && !p.version.empty() && !p.host.empty() && !p.port.empty();
    return p;
}

// lwip order: a.b.c.d with a in the low byte
static uint32_t ip(unsigned a, unsigned b, unsigned c, unsigned d) { return a | b << 8 | c << 16 | d << 24; }

static HaInst lab() {
    HaInst r;
    r.inst = S("caravan");
    r.host = S("0123456789abcdef0123456789abcdef");
    r.version = S("2026.11.3");
    r.internalUrl = S("http://192.168.1.200");
    r.baseUrl = S("http://192.168.1.200");
    r.port = 80;
    r.ip4 = ip(192, 168, 1, 200);
    return r;
}

int main() {
    // the lab announcement
    CHECK(line(lab()) == "ha find: caravan url=http://192.168.1.200 version=2026.11.3 "
                         "host=0123456789abcdef0123456789abcdef.local port=80");

    // internal_url wins over base_url and A+SRV
    auto r = lab();
    r.internalUrl = S("http://ha.lan:8123");
    r.baseUrl = S("http://other:1");
    CHECK(parse(line(r)).url == "http://ha.lan:8123");
    // only base_url
    r.internalUrl = {};
    CHECK(parse(line(r)).url == "http://other:1");
    // only A + SRV: no port for 80, else the SRV port
    r.baseUrl = {};
    CHECK(parse(line(r)).url == "http://192.168.1.200");
    r.port = 8123;
    CHECK(parse(line(r)).url == "http://192.168.1.200:8123");
    CHECK(parse(line(r)).port == "8123");
    // first answer without the A record: TXT url still there
    r = lab();
    r.ip4 = 0;
    CHECK(parse(line(r)).url == "http://192.168.1.200");
    // nothing to build a URL from
    r.internalUrl = r.baseUrl = {};
    CHECK(parse(line(r)).url == "?");
    r = lab();
    r.internalUrl = r.baseUrl = {};
    r.port = 0;
    CHECK(parse(line(r)).url == "?"); // A without SRV
    CHECK(parse(line(r)).port == "?");
    // empty or non-http TXT urls do not count
    r = lab();
    r.internalUrl = S("");
    r.baseUrl = S("javascript:alert(1)");
    CHECK(parse(line(r)).url == "http://192.168.1.200");
    r.internalUrl = S("http://");
    CHECK(parse(line(r)).url == "http://192.168.1.200");
    r.internalUrl = S("http://a b");
    CHECK(parse(line(r)).url == "http://192.168.1.200");
    r.internalUrl = S("https://ha.example");
    CHECK(parse(line(r)).url == "https://ha.example");
    // everything absent
    CHECK(line(HaInst{}) == "ha find: ? url=? version=? host=? port=?");

    // spaces and non-ASCII in the instance name: percent-encoded, decodes back
    r = lab();
    r.inst = S("Wohnmobil K\xc3\xbc" "che 100%");
    auto p = parse(line(r));
    CHECK(p.ok && p.inst == "Wohnmobil%20K%C3%BCche%20100%25");
    CHECK(dec(p.inst) == "Wohnmobil K\xc3\xbc" "che 100%");
    // a value "?" is not "absent"
    r.version = S("?");
    CHECK(parse(line(r)).version == "%3F");

    // hostile TXT values
    const std::string hostile[] = {
        "OK: ha find", "1\nOK: ha find", "1\r\nERR: ha find\r\n", "x url=http://evil port=1", std::string("a\0b", 3),
        "\xff\xfe\x80", std::string(300, 'A'), std::string(100, '\n'), "%41", " ", "\x7f\x1b[2J",
    };
    for (auto &h: hostile) {
        for (int f = 0; f < 5; ++f) {
            r = lab();
            HaStr *t[] = {&r.inst, &r.version, &r.internalUrl, &r.baseUrl, &r.host};
            *t[f] = B(h);
            if (f == 2) r.baseUrl = {};
            const std::string l = line(r);
            p = parse(l);
            CHECK(p.ok);
            if (!p.ok) printf("  field %d value '%s' -> line '%s'\n", f, h.c_str(), l.c_str());
            CHECK(l.find('\n') == std::string::npos && l.find('\r') == std::string::npos);
            CHECK(l.size() < kHaFindLine);
            // a value fits whole or reads absent, never cut
            const std::string &got = f == 0 ? p.inst : f == 1 ? p.version : f == 4 ? p.host : p.url;
            if (f == 0 || f == 1)
                CHECK(got == "?" || dec(got) == h);
        }
    }
    // a hostile url falls back to A+SRV
    r = lab();
    r.internalUrl = S("http://x\nOK: ha find");
    CHECK(parse(line(r)).url == "http://192.168.1.200");

    // limits: a value that would not fit reads "?" rather than cut
    r = lab();
    r.inst = B(std::string(kHaInstMax, 'n'));
    CHECK(parse(line(r)).inst == std::string(kHaInstMax, 'n'));
    r.inst = B(std::string(kHaInstMax + 1, 'n'));
    CHECK(parse(line(r)).inst == "?");
    r.inst = B(std::string(kHaInstMax / 3, ' ')); // 3 chars each
    CHECK(parse(line(r)).inst.size() == kHaInstMax / 3 * 3);
    r.inst = B(std::string(kHaInstMax / 3 + 1, ' '));
    CHECK(parse(line(r)).inst == "?");
    r = lab();
    r.host = B(std::string(kHaHostMax - 6, 'h'));
    CHECK(parse(line(r)).host == std::string(kHaHostMax - 6, 'h') + ".local");
    r.host = B(std::string(kHaHostMax - 5, 'h'));
    CHECK(parse(line(r)).host == "?");
    r = lab();
    r.internalUrl = B("http://" + std::string(kHaUrlMax - 7, 'u'));
    CHECK(parse(line(r)).url.size() == kHaUrlMax);
    r.internalUrl = B("http://" + std::string(kHaUrlMax - 6, 'u'));
    CHECK(parse(line(r)).url == "http://192.168.1.200"); // too long: next candidate
    // the longest line fits the buffer
    r.inst = B(std::string(kHaInstMax, 'n'));
    r.internalUrl = B("http://" + std::string(kHaUrlMax - 7, 'u'));
    r.version = B(std::string(kHaVerMax, 'v'));
    r.host = B(std::string(kHaHostMax - 6, 'h'));
    r.port = 65535;
    CHECK(line(r).size() == kHaFindLine - 1);

    printf("%s (%d failures)\n", fails ? "FAILED" : "PASSED", fails);
    return fails != 0;
}
