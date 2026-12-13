// ble/bms/jbd.h and the Assembler against batmon-ha's JBD fixtures (bmslib/test/data/jbd_fixtures.py)
#include <cassert>
#include <cstdio>
#include <string>

#include "ble/bms/jbd.h"

using namespace bms;

static std::string unhex(const char *s) {
    std::string o;
    for (; s[0] && s[1]; s += 2) o += (char) std::stoi(std::string(s, 2), nullptr, 16);
    return o;
}

static bool near(float a, float b) { return fabsf(a - b) < 1e-3f; }

static Result feed(Proto &p, Assembler &a, const std::string &bytes, Sample &s, size_t chunk = 20) {
    Result r = BAD;
    for (size_t i = 0; i < bytes.size(); i += chunk) {
        const size_t len = std::min(chunk, bytes.size() - i);
        for (size_t off = 0; off < len;) {
            off += a.push((const uint8_t *) bytes.data() + i + off, len - off);
            const uint8_t *f;
            while (size_t n = a.next(p, f))
                if ((r = p.decode(f, n, s)) == BAD) a.reject();
        }
    }
    return r;
}

// a 0x04 reply with its checksum
static std::string frame04(const std::string &d) {
    std::string f = std::string("\xdd\x04\x00", 3) + (char) d.size() + d;
    uint16_t sum = 0;
    for (size_t i = 2; i < f.size(); ++i) sum += (uint8_t) f[i];
    sum = 0x10000 - sum;
    return f + (char) (sum >> 8) + (char) sum + '\x77';
}

static std::string cells(std::initializer_list<uint16_t> mv) {
    std::string d;
    for (auto v: mv) d += (char) (v >> 8), d += (char) v;
    return frame04(d);
}

int main() {
    Jbd p;
    uint8_t req[REQ_MAX];
    assert(p.request(0, req) == 7 && !memcmp(req, "\xdd\xa5\x03\x00\xff\xfd\x77", 7));
    assert(p.request(1, req) == 7 && !memcmp(req, "\xdd\xa5\x04\x00\xff\xfc\x77", 7));
    assert(p.request(2, req) == 0);

    // syssi 3-cell example: 15.59 V, 0 A, 4.99/5.00 Ah, SOC 100, 22.6/22.5/22.1 °C
    auto syssi = unhex("dd03001d0617000001f301f400002c7c000000000000806403040"
                       "30b8d0b8c0b88fa8577");
    Assembler a;
    Sample s;
    assert(feed(p, a, syssi, s) == PART);
    assert(near(s.vpack, 15.59f) && near(s.ibat, 0.f) && near(s.charge, 4.99f) && near(s.capacity, 5.f));
    assert(s.soc == 100.f && s.nTemp == 3 && near(s.temp[0], 22.6f) && near(s.temp[1], 22.5f) && near(s.temp[2], 22.1f));

    // batmon-ha 7-cell capture: 26.40 V, 6.04 A discharge (batmon current +6.04), 468.71/560 Ah, 21.0/20.4 °C
    auto dummy = unhex("dd03001b0a50fda4b717dac000002cf300000000000016540308020b7d0b77f8e277");
    s.clear();
    assert(feed(p, a, std::string("\x01\x02", 2) + dummy, s, 7) == PART); // noise before the header is skipped
    assert(near(s.vpack, 26.4f) && near(s.ibat, -6.04f) && near(s.charge, 468.71f) && near(s.capacity, 560.f));
    assert(s.nTemp == 2 && near(s.temp[0], 21.f) && near(s.temp[1], 20.4f) && s.soc == 84.f);
    assert(a.dropped == 2);

    // cell voltages (synthesized): DONE ends the cycle
    assert(feed(p, a, cells({3300, 3310, 3290, 3305}), s) == DONE);
    assert(s.nCells == 4 && near(s.vcellMax(), 3.31f) && near(s.vcellMin(), 3.29f));

    // high-range board: FET bit 7 scales current and capacities by 0.1
    auto hr = dummy;
    hr[4 + 20] |= 0x80;
    uint16_t sum = 0;
    for (size_t i = 2; i < hr.size() - 3; ++i) sum += (uint8_t) hr[i];
    sum = 0x10000 - sum;
    hr[hr.size() - 3] = (char) (sum >> 8), hr[hr.size() - 2] = (char) sum;
    s.clear();
    assert(feed(p, a, hr, s) == PART && near(s.ibat, -60.4f) && near(s.capacity, 5600.f));

    // known-bad: checksum, terminator, status byte, NTC count beyond the payload, odd cell payload
    auto bad = dummy;
    bad[6] ^= 1;
    s.clear();
    assert(feed(p, a, bad, s) == BAD && std::isnan(s.vpack));
    bad = dummy, bad.back() = 0x76;
    assert(feed(p, a, bad, s) == BAD);
    bad = dummy, bad[2] = 0x80;
    assert(feed(p, a, bad, s) == BAD);
    bad = syssi, bad[4 + 22] = 9, bad[bad.size() - 2] -= 6; // 9 NTCs declared, checksum kept valid
    assert(feed(p, a, bad, s) == BAD);
    assert(feed(p, a, frame04(std::string("\x0c\xe4\x0c", 3)), s) == BAD);

    // an oversized length byte, or a bad frame with a good one inside it, does not cost the good one
    Assembler b;
    s.clear();
    assert(feed(p, b, std::string("\xdd\x03\x00\xff", 4) + dummy, s, 64) == PART && near(s.vpack, 26.4f));

    s.clear();
    std::string nested = std::string("\xdd\x03\x00\x22", 4) + dummy; // claims the next 34 bytes, checksum fails
    assert(feed(p, b, nested + std::string(5, '\0'), s, 64) == PART && near(s.vpack, 26.4f));

    puts("bms-jbd-test: ok");
}
