// ble/bms/ant.h and the Assembler against batmon-ha's ANT fixtures (bmslib/test/data/ant_fixtures.py)
#include <cassert>
#include <cstdio>
#include <string>

#include "ble/bms/ant.h"

using namespace bms;

static std::string unhex(const char *s) {
    std::string o;
    for (; s[0] && s[1]; s += 2) o += (char) std::stoi(std::string(s, 2), nullptr, 16);
    return o;
}

static bool near(float a, float b, float tol = 1e-3f) { return fabsf(a - b) < tol; }

static Result feed(Proto &p, Assembler &a, const std::string &bytes, Sample &s, size_t chunk = 20) {
    Result r = BAD;
    for (size_t i = 0; i < bytes.size(); i += chunk) {
        a.push((const uint8_t *) bytes.data() + i, std::min(chunk, bytes.size() - i));
        const uint8_t *f;
        while (size_t n = a.next(p, f))
            if ((r = p.decode(f, n, s)) == BAD) a.reject();
    }
    return r;
}

// reference CRC-16/MODBUS, independent of Ant::crc16
static uint16_t crcRef(const std::string &d) {
    uint16_t c = 0xffff;
    for (unsigned char b: d) {
        c ^= b;
        for (int k = 0; k < 8; ++k) c = (c & 1) ? (c >> 1) ^ 0xa001 : c >> 1;
    }
    return c;
}

// batmon's _ant_command: 7E A1 <func> <addr LE> <value> <crc LE> AA 55
static std::string command(uint8_t func, uint16_t addr, uint8_t val) {
    std::string f = {'\x7e', '\xa1', (char) func, (char) addr, (char) (addr >> 8), (char) val};
    const uint16_t c = crcRef(f.substr(1));
    return f + (char) c + (char) (c >> 8) + "\xaa\x55";
}

// payload length set to len (truncated or kept), crc and trailer redone
static std::string reframe(const std::string &f, size_t len = 0) {
    if (!len) len = (uint8_t) f[5];
    std::string r = f.substr(0, 6 + len);
    r[5] = (char) len;
    const uint16_t c = crcRef(r.substr(1));
    return r + (char) c + (char) (c >> 8) + "\xaa\x55";
}

static void setLe16(std::string &f, size_t i, uint16_t v) { f[i] = (char) v, f[i + 1] = (char) (v >> 8); }

static const uint16_t inlineCells[] = {3540, 3541, 3541, 3541, 3541, 3540, 3541, 3541};
static const uint16_t ant24Cells[] = {3464, 3394, 3418, 3391, 3397, 3414, 3493, 3404};

static bool cellsEq(const Sample &s, const uint16_t *mv) {
    if (s.nCells != 8) return false;
    for (int i = 0; i < 8; ++i)
        if (s.cell_mV[i] != mv[i]) return false;
    return true;
}

int main() {
    Ant p;
    uint8_t req[REQ_MAX];

    // the crc reference against batmon's auth frame (test_ant_ble_switch.py AUTH)
    auto auth = unhex("7ea1236a010c3132333435363738396162632062aa55");
    assert(crcRef(auth.substr(1, 17)) == 0x6220);

    // one request per cycle: _ant_command(Status, 0x0000, 0xbe)
    auto st = command(0x01, 0x0000, 0xbe);
    assert(p.request(0, req) == st.size() && !memcmp(req, st.data(), st.size()));
    assert(p.request(1, req) == 0);

    // INLINE_8S: 28.33 V, 0 A, 100/100 Ah, SoC 100, both probes -40 (absent)
    auto inl = unhex("7ea11100007e05010208020000000000000001004201000000000000000000000000d40dd50dd50dd50dd50dd40dd50d"
                     "d50dd8ffd8ff1c001d00110b0000640064000102000000e1f50500e1f505a532000000000000ff97010000000000d50d"
                     "0200d40d01000100d40df8ff82000000ab02f2fa100000003a6500001f000000fa62000011c3aa55");
    // ANT24_8S charging: 27.36 V, batmon current -6.2 A (discharge positive) = ibat +6.2 A, 227.787/245 Ah.
    // batmon expects SoC 92.97 (BmsSample's charge / capacity); the BMS's own field reads 94.
    auto a24 = unhex("7ea11100007e0502020800000000000000000000c411000000000000000000000000880d420d5a0d3f0d450d560da50d"
                     "4c0dd8ffd8ff14001700b00ac2ff5e0064000101020040679a0ee5c0930dd80c8c0157ffffff4efd8b0341000000a50d"
                     "07003f0d040066005d0dffff81007c00aa02f2faf170a101bfa8760122b97c010fb69d0014daaa55");
    assert(inl.size() == 136 && a24.size() == 136);
    assert(p.frameLen((const uint8_t *) inl.data(), 6) == 134); // up to the crc, AA 55 is skipped

    Sample s;
    assert(p.decode((const uint8_t *) inl.data(), inl.size() - 2, s) == DONE);
    assert(near(s.vpack, 28.33f) && near(s.ibat, 0.f) && near(s.charge, 100.f) && near(s.capacity, 100.f));
    assert(s.soc == 100.f && cellsEq(s, inlineCells));
    assert(s.nTemp == 2 && std::isnan(s.temp[0]) && std::isnan(s.temp[1]));

    s.clear();
    assert(p.decode((const uint8_t *) a24.data(), a24.size() - 2, s) == DONE);
    assert(near(s.vpack, 27.36f) && near(s.ibat, 6.2f) && near(s.charge, 227.787f) && near(s.capacity, 245.f));
    assert(s.soc == 94.f && near(100 * s.charge / s.capacity, 92.97f, 0.01f) && cellsEq(s, ant24Cells));
    assert(s.nTemp == 2 && std::isnan(s.temp[0]) && std::isnan(s.temp[1]));

    // the same frames over the wired port (batmon ant_uart_fixtures.py, syssi's annotations): 16S, 0.3 A raw
    auto s16 = unhex("7ea11100008e05010210000000000000000080008001000000000000000000000000e40ce40ce50ce50ce80ce70ce70c"
                     "e60ce80ce70ce70ce70ce70ce70ce60ce90c0100020002000700a41403005b006400010100000076b010d5670e0fba32"
                     "4a000f00000010582e0200000000e90c1000e40c01000500e60c000080007a000f02f2fab98c3b00bbd85800da2d4300"
                     "e8b649000543aa55");
    s.clear();
    assert(s16.size() == 152 && p.decode((const uint8_t *) s16.data(), s16.size() - 2, s) == DONE);
    assert(near(s.vpack, 52.84f) && near(s.ibat, -0.3f) && near(s.capacity, 280.f) && near(s.charge, 252.602f));
    assert(s.soc == 91.f && s.nCells == 16 && s.cell_mV[0] == 3300 && s.cell_mV[15] == 3305);
    assert(s.nTemp == 2 && s.temp[0] == 1.f && s.temp[1] == 2.f);
    // 14S, four probes, the third absent
    auto s14 = unhex("7ea11100008e0501040e0200000000000000000000010000000000000000000000001110111011101110111011101110"
                     "11101110111011101110111011101c001c00d8ff1c001c001c007e160000600064000102000080c3c9014f55b3010853"
                     "000000000000cb26120000000000111001001110010000001110010070000300ac02f1fa7d2e000094770000de070000"
                     "777600008f5faa55");
    s.clear();
    assert(s14.size() == 152 && p.decode((const uint8_t *) s14.data(), s14.size() - 2, s) == DONE);
    assert(near(s.vpack, 57.58f) && near(s.ibat, 0.f) && near(s.capacity, 30.f) && near(s.charge, 28.53f));
    assert(s.soc == 96.f && s.nCells == 14 && s.cell_mV[13] == 4113);
    assert(s.nTemp == 4 && s.temp[0] == 28.f && s.temp[1] == 28.f && std::isnan(s.temp[2]) && s.temp[3] == 28.f);

    // through the Assembler in BLE-notification-sized chunks, back to back
    for (size_t chunk: {20, 23, 37, 64, 100, 136, 180}) {
        Assembler a;
        s.clear();
        assert(feed(p, a, inl + a24, s, chunk) == DONE && near(s.ibat, 6.2f) && a.dropped == 4 && a.n == 0);
    }

    // a fragment ending in 0x55 mid-frame (batmon #431): cell 1 = 0x0D55
    auto f55 = inl;
    setLe16(f55, 34, 3413);
    f55 = reframe(f55);
    {
        Assembler a;
        s.clear();
        assert(feed(p, a, f55, s, 35) == DONE && s.cell_mV[0] == 3413);
    }

    // balancer error bits 13-15 are masked off
    auto fb = a24;
    fb[35] |= (char) 0xa0;
    fb = reframe(fb);
    s.clear();
    assert(p.decode((const uint8_t *) fb.data(), fb.size() - 2, s) == DONE && s.cell_mV[0] == 3464);

    // temperatures are int16
    auto ft = inl;
    setLe16(ft, 34 + 16, (uint16_t) -5);
    setLe16(ft, 34 + 20, (uint16_t) -3); // MOSFET, not reported
    ft = reframe(ft);
    s.clear();
    assert(p.decode((const uint8_t *) ft.data(), ft.size() - 2, s) == DONE);
    assert(s.nTemp == 2 && near(s.temp[0], -5.f) && std::isnan(s.temp[1]));

    // older firmware: a frame ending right after the cycled capacity still decodes
    auto shortOk = reframe(a24, 28 + 2 * 10 + 28);
    s.clear();
    {
        Assembler a;
        assert(feed(p, a, shortOk, s) == DONE && near(s.vpack, 27.36f));
    }

    // known-bad: ends inside the capacity fields (valid crc), bad crc, header, func, trailer, length byte
    auto tooShort = reframe(a24, 28 + 2 * 10 + 20);
    s.clear();
    assert(p.frameLen((const uint8_t *) tooShort.data(), tooShort.size()) == -1);
    assert(p.decode((const uint8_t *) tooShort.data(), tooShort.size() - 2, s) == BAD && std::isnan(s.vpack));
    auto bad = inl;
    bad[40] ^= 1;
    assert(p.decode((const uint8_t *) bad.data(), bad.size() - 2, s) == BAD && std::isnan(s.vpack));
    bad = inl, bad[1] = (char) 0xa0;
    assert(p.frameLen((const uint8_t *) bad.data(), 2) == -1 && p.decode((const uint8_t *) bad.data(), 134, s) == BAD);
    bad = inl, bad[2] = 0x12;
    assert(p.frameLen((const uint8_t *) bad.data(), 3) == -1 && p.decode((const uint8_t *) bad.data(), 134, s) == BAD);
    bad = inl, bad[5] = 125;
    assert(p.decode((const uint8_t *) bad.data(), bad.size() - 2, s) == BAD);
    bad = reframe(inl), bad[9] = 33; // more cells than CELLS_MAX
    assert(p.frameLen((const uint8_t *) bad.data(), 10) == -1);

    // through the Assembler: bad frames give BAD and no sample
    for (const std::string &b: {std::string(inl).replace(40, 1, 1, inl[40] ^ 1), tooShort}) {
        Assembler a;
        s.clear();
        assert(feed(p, a, b, s) == BAD && std::isnan(s.vpack) && s.nCells == 0);
    }

    // a truncated frame waits for its rest and makes no frame
    {
        Assembler a;
        s.clear();
        assert(feed(p, a, inl.substr(0, 100), s) == BAD && a.n == 100);
        // the next reply completes it, the crc fails, and the reply inside is found
        assert(feed(p, a, a24, s, 64) == DONE && near(s.ibat, 6.2f) && a.n == 0);
    }

    // garbage before a frame, and the trailer of a lost one, are skipped
    {
        Assembler a;
        s.clear();
        const std::string junk("\x7e\x00\xaa\x55\x7e\xa1\x02\x00", 8);
        assert(feed(p, a, junk + inl, s, 20) == DONE && near(s.vpack, 28.33f) && a.dropped == 10);
    }

    // an extra section between the crc and AA 55 (batmon ant.py), and a wrong trailer, are skipped
    {
        Assembler a;
        s.clear();
        const std::string ext = inl.substr(0, 134) + std::string("\x01\x02\x03\x04\xaa\x56", 6);
        assert(feed(p, a, ext + a24, s, 23) == DONE && near(s.ibat, 6.2f) && a.n == 0);
    }

    // an oversized length byte (impossible start) does not cost the following frame
    {
        Assembler a;
        s.clear();
        assert(feed(p, a, std::string("\x7e\xa1\x11\x00\x00\xff", 6) + a24, s, 180) == DONE && near(s.ibat, 6.2f));
    }

    puts("bms-ant-test: ok");
}
