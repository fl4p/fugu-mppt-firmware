// ble/bms/jk.h and the Assembler against batmon-ha's JK fixtures (bmslib/test/data/jk_fixtures.py, jk_issue377.py,
// jk_issue365_*.bin, jk_432_bd6a32s_*.bin); expected values from test_jk_decode.py, ibat sign flipped
#include <cassert>
#include <cstdio>
#include <string>

#include "ble/bms/jk.h"

using namespace bms;

// 300 B frames from batmon-ha bmslib/test/data
// JKDummy.DEVICE_INFO: JK-B2A24S20P sw 10.02 (24S)
static const char *DUMMY_INFO =
    "55aaeb9003154a4b2d4232413234533230500000000031302e582d57000031302e3032000000dcc62f00060000004a4b2070773132333435"
    "36000000000031323334000000000000000000000000323230363036000031313230333033323138003030303000496e7075742055736572"
    "6461746100003132333435360000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "00000000000000000000000000000000000000c5";
// JKDummy.MSGS[0]: 8 cells, 275 Ah
static const char *DUMMY_SET =
    "55aaeb9001d358020000280a00005a0a0000ac0d0000160d00000a00000000000000000000000000000000000000c4090000a08601001e00"
    "00003c000000c0d401002c0100003c0000003c000000d0070000a401000090010000a401000090010000000000003200000084030000bc02"
    "00000800000001000000010000000100000038320400dc050000b80b00000000000000000000000000000000000000000000000000000000"
    "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "0000000000000000000000000000000000000083";
// jk_fixtures.LEGACY_8S status
static const char *DUMMY_24S =
    "55aaeb9002b9220d240d250d2a0d240d220d250d220d0000000000000000000000000000000000000000000000000000000000000000ff00"
    "0000240d08000301360035003400350034003400350034000000000000000000000000000000000000000000000000000000000000000000"
    "0000000000001f69000076040500bb2f00000c01f8001b010000000000412cc3020038320400000000009d5600006400a80200fd2f000101"
    "d206000000000000000000000000070001000000430438000000f4aa414000000000e204d430000000010005000023290200000000000000"
    "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000003d";
// jk_fixtures.NEW11_16S status
static const char *DUMMY_32S =
    "55aaeb900266130d120d120d0f0d120d140d130d120d120d120d150d130d150d140d130d130d000000000000000000000000000000000000"
    "0000000000000000000000000000ffff0000120d0500050f3e00350035003500350036003300330033003300330033003300340034003300"
    "0000000000000000000000000000000000000000000000000000000000000000b0000000000025d100000b9403001c110000aa00aa000000"
    "000000000044a828030080a304003a00000014950f016400000025e8e10001010000000000000000000000000000ff000100000013041500"
    "00008dfd404000000000ea140000000100010005000075cb300000000000b000000000000000000000000000000000000000000000000000"
    "00000000000000feff7fdc2f010101000000008f";
// jk_fixtures.SYSSI_BLE_16S status
static const char *SYSSI_24S =
    "55aaeb90028cff0c010d010dff0c010d010dff0c010d010d010d010dff0c010d010d010d010d00000000000000000000000000000000ffff"
    "0000000d000000009d0196018c01870184018401830184018501810183018601820182018301850100000000000000000000000000000000"
    "00000000000003d000000000000000000000be00bf00d2000000000000548e0b0100683c0100000000003d04000064007904ca0310000101"
    "aa06000000000000000000000000070001000000d50200000000aed63b400000000058aafdff0000000100020000ece64f00000000000000"
    "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "00000000000000000000000000000000000000cd";
// jk_issue365_settings.bin
static const char *I365_SET =
    "55aaeb9001f3ac0d0000860b00001c0c00007a0d0000480d00000a000000700d0000b80b00000000000000000000c4090000f04902001e00"
    "00003c000000f04902002c0100003c0000003c000000d0070000bc02000058020000bc0200005802000038ffffff9cffffffe80300002003"
    "00000400000001000000010000000100000000e20400dc050000160d00000000000000000000000000000000000000000000000000000000"
    "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000100000000000000b071"
    "0b0000003c3218fef9ffff9f290002000000008e";
// jk_issue365_status.bin
static const char *I365_32S =
    "55aaeb9002f31d0d0d0d1a0d180d000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "00000000000000000000000000000f000000170d100000013600370036003700000000000000000000000000000000000000000000000000"
    "00000000000000000000000000000000000000000000000000000000000000007601000000005d34000038cf06000c8200002c0130010000"
    "0800c60701427c86020063d50300ab01000086ff67064f000000ed54780301010000000000000000000000000000ff0001000000f603a400"
    "000018fb3e400000c0003c0500000001000100060000abb3b22200000000760100000000f7033af7060c0601000080510100000000000000"
    "00000000000001feff7fdc2f0101810300000024";
// jk_432_bd6a32s_settings.bin
static const char *D432_SET =
    "55aaeb9001a3de0d0000c4090000540b0000420e0000ac0d00000a000000ca0d00008c0a0000de0d0000160d0000fc080000f04902003c00"
    "00003c000000f04902002c0100003c0000000500000058020000bc02000058020000bc020000580200009cffffff0000000020030000bc02"
    "00002000000001000000010000000100000030570500050000007a0d00000000000000000000000000000000000000000000000000000000"
    "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "00000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000010000000500000020a1"
    "07009030f60018fefbffff3fa97c0e00dde20026";
// jk_432_bd6a32s_status.bin
static const char *D432_32S =
    "55aaeb9002a3ef0cef0cef0cef0cec0cec0cec0cec0cef0cef0cef0cef0cef0cef0cef0cef0cea0cef0cef0cef0cef0cef0cef0cef0cea0c"
    "ec0cea0cef0cef0cef0cef0cef0cffffffffee0c07001d04ce00cb00cd00d500d500db00df00d600ce00d200d900df00fb00f700d900d900"
    "da00d800d700dd00e000dd00dd00e100e500f900f500da00df00e200de00da004a0100000000bb9d010002960f00abd9ffff370135010000"
    "08000000005e8eff040030570500300000006e920501640000006375a20001010000000000000000000000000000ff00010000004f290000"
    "3a00f3e31d40000000005f2900000000010100010100df955806000000004a0130f830f800005b6eef0c7005000080510100000000010000"
    "00000000000000feff7fdd0f0100800b010000d5";
// jk_issue377.FRAME_03_DEVINFO: JK_B2A8S30P sw 19.04
static const char *I377_INFO =
    "55aaeb9003004a4b5f42324138533330500000000000313948000000000031392e3034000000c538ef010600000035303431383537344132"
    "303235333400313233340000000000000000000000003235303632390000353034313835373441323032353334004a4b2d424d5300000000"
    "000000000000363137343737000000000000000000004a4b2d424d5300000000000000000000ffffffff1fa90f0200000000901f00000000"
    "c0d8e7333c00000000000000000000000100ff670000000000000000000000000000ff0f000000000000000000000000000001ff67000000"
    "0000000000000000000009080001640000005f0000003c000000320000000000000000000000100e00000532011e0a000000000000000000"
    "00000000000000fe9f29860b000000000000001b";
// jk_issue377.FRAME_01_SETTINGS
static const char *I377_SET =
    "55aaeb900100ac0d0000c4090000540b0000420e0000480d00000a000000750d00008c0a00007a0d0000160d0000ba090000007102003c00"
    "00003c000000e09304002c0100003c0000001e000000d0070000bc02000058020000bc020000580200009cffffff0000000020030000bc02"
    "000008000000010000000100000001000000c045040005000000b80b00000000000000000000000000000000000000000000000000000000"
    "0000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000"
    "00000000000000000000000000000000000000000000000000000000000000000000000000000000000000000000010000000000000020a1"
    "070080003c3218feffffff1fa96f0200000000dd";
// jk_issue377.FRAME_02_STATUS
static const char *I377_32S =
    "55aaeb900295270d260d260d260d2d0d2a0d2c0d270d00000000000000000000000000000000000000000000000000000000000000000000"
    "0000000000000000000000000000ff000000280d07000401480044003a0041003e0039003e003d0000000000000000000000000000000000"
    "00000000000000000000000000000000000000000000000000000000000000002801000000003f69000000000000bd010000150113010000"
    "000000000063592d0400273804000b0000008e68310063000000307fef0101010000000000000000000000000000ff00010000003b240400"
    "0000f99e3e4000000000860a0000000001010a0100003fc0020000000000280130f830f84b246c460000b303000080510100000000010000"
    "00000000000000feff7fdc0f0100800b01000061";
// jk_issue377.CORRUPT_FRAME_02 (bad sum)
static const char *I377_BAD =
    "55aaeb900287240d290d250d240d250d250d240d240d00000000000000000000000000000000000000000000000000000000000000000000"
    "0000000000000000000000000000ff000000250d050001003800360036003600360035003500350000000000000000000000000000000000"
    "00000000000000000000000000000000000000000000000000000000000000001f01000000002869000000000000000000001a010f010000"
    "00000000006400e2040000e2040000000000f998040064000000d473470101010000000000000000000000000000ff000100000028030000"
    "000051b0404000000000840a000000010001b5060000002a0000000000001f0100000000040333040000a502000080510100000000000000"
    "00000000000000feff7fdc0f0100800300000000";

static std::string unhex(const char *s) {
    std::string o;
    for (; s[0] && s[1]; s += 2) o += (char) std::stoi(std::string(s, 2), nullptr, 16);
    return o;
}

static bool near(float a, float b, float tol = 1e-3f) { return fabsf(a - b) < tol; }

static void fixSum(std::string &f) {
    uint8_t sum = 0;
    for (size_t i = 0; i < 299; ++i) sum += (uint8_t) f[i];
    f[299] = (char) sum;
}

// a settings frame holding only cell count and capacity, as jk_fixtures._synth_jk_settings_for_syssi
static std::string settings(uint8_t cells, uint32_t mAh) {
    std::string f(300, '\0');
    memcpy(&f[0], "\x55\xaa\xeb\x90\x01", 5);
    f[114] = (char) cells;
    for (int i = 0; i < 4; ++i) f[130 + i] = (char) (mAh >> 8 * i);
    fixSum(f);
    return f;
}

struct Fed {
    Result last = BAD;
    int part = 0, done = 0, bad = 0;
};

// notifications of `chunk` bytes; each is pushed in slices that fit the buffer and drained after each slice
static Fed feed(Proto &p, Assembler &a, const std::string &bytes, Sample &s, size_t chunk = 20) {
    Fed r;
    const auto *d = (const uint8_t *) bytes.data();
    for (size_t i = 0; i < bytes.size(); i += chunk) {
        const size_t end = std::min(i + chunk, bytes.size());
        for (size_t j = i; j < end;) {
            const size_t k = std::min(end - j, sizeof a.buf - a.n);
            assert(k && a.push(d + j, k));
            j += k;
            const uint8_t *f;
            while (size_t n = a.next(p, f)) {
                r.last = p.decode(f, n, s);
                if (r.last == BAD) a.reject(), ++r.bad;
                else ++(r.last == DONE ? r.done : r.part);
            }
        }
    }
    return r;
}

static bool cellsAre(const Sample &s, std::initializer_list<uint16_t> mv) {
    if (s.nCells != mv.size()) return false;
    uint8_t i = 0;
    for (auto v: mv)
        if (s.cell_mV[i++] != v) return false;
    return true;
}

int main() {
    const auto dummyInfo = unhex(DUMMY_INFO), dummySet = unhex(DUMMY_SET), dummy24 = unhex(DUMMY_24S),
               dummy32 = unhex(DUMMY_32S), syssi = unhex(SYSSI_24S), i365Set = unhex(I365_SET),
               i365 = unhex(I365_32S), d432Set = unhex(D432_SET), d432 = unhex(D432_32S),
               i377Info = unhex(I377_INFO), i377Set = unhex(I377_SET), i377 = unhex(I377_32S),
               i377Bad = unhex(I377_BAD);
    const std::string ack = unhex("aa5590ebc8010100000000000000000000000044"); // follows the dummy's 0x01 and 0x03

    // requests: batmon _jk_command(0x97) / (0x96); device info only until it was answered (2 tries)
    const uint8_t q97[] = {0xaa, 0x55, 0x90, 0xeb, 0x97, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x11};
    const uint8_t q96[] = {0xaa, 0x55, 0x90, 0xeb, 0x96, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0x10};
    uint8_t req[REQ_MAX];
    {
        Jk p;
        assert(p.request(0, req) == 20 && !memcmp(req, q97, 20));
        assert(p.request(1, req) == 20 && !memcmp(req, q96, 20));
        assert(p.request(2, req) == 0);
        assert(p.request(0, req) == 20 && !memcmp(req, q97, 20)); // unanswered: once more
        assert(p.request(1, req) == 20 && !memcmp(req, q96, 20));
        assert(p.request(0, req) == 20 && !memcmp(req, q96, 20)); // then without it
        assert(p.request(1, req) == 0);
        p.reset();
        assert(p.request(0, req) == 20 && !memcmp(req, q97, 20));
        Assembler a;
        Sample s;
        assert(feed(p, a, i377Info, s).last == PART);
        assert(p.request(1, req) == 20 && !memcmp(req, q96, 20));
        assert(p.request(0, req) == 20 && !memcmp(req, q96, 20) && p.request(1, req) == 0);
    }

    // frameLen: header byte by byte, type 1..3 only
    {
        Jk p;
        const uint8_t *h = (const uint8_t *) i377.data();
        for (size_t n = 1; n < 5; ++n) assert(p.frameLen(h, n) == 0);
        assert(p.frameLen(h, 5) == 300 && 300 <= FRAME_MAX);
        const uint8_t bad[][5] = {{0x54}, {0x55, 0xab}, {0x55, 0xaa, 0xeb, 0x91}, {0x55, 0xaa, 0xeb, 0x90, 0x04},
                                  {0x55, 0xaa, 0xeb, 0x90, 0x00}, {0xaa, 0x55, 0x90, 0xeb, 0xc8}};
        for (auto &b: bad) assert(p.frameLen(b, 5) < 0);
    }

    // LEGACY_8S, sw 10.02: 24S layout
    {
        Jk p;
        Assembler a;
        Sample s;
        assert(feed(p, a, dummyInfo + ack, s).last == PART && a.dropped == 20);
        assert(feed(p, a, dummy24, s).last == PART && std::isnan(s.vpack)); // before the settings: nothing
        assert(feed(p, a, dummySet + ack, s, 64).last == PART);
        assert(feed(p, a, dummy24, s, 128).last == DONE);
        assert(near(s.vpack, 26.911f) && near(s.ibat, 12.219f) && near(s.soc, 65.83f, 0.01f));
        assert(near(s.charge, 181.036f) && near(s.capacity, 275.f));
        assert(s.nTemp == 2 && near(s.temp[0], 26.8f) && near(s.temp[1], 24.8f));
        assert(cellsAre(s, {3362, 3364, 3365, 3370, 3364, 3362, 3365, 3362}));

        // no device info: the 32S default fails the plausibility check, 24S is used
        Jk q;
        Sample t;
        assert(feed(q, a, dummySet + dummy24, t, 23).last == DONE && near(t.vpack, 26.911f) && t.nCells == 8);
    }

    // SYSSI_BLE_16S (JK02_24S frame), synthesized 16-cell 81 Ah settings
    {
        Jk p;
        Assembler a;
        Sample s;
        assert(feed(p, a, dummyInfo + settings(16, 81000) + syssi, s, 128).last == DONE);
        assert(near(s.vpack, 53.251f) && near(s.ibat, 0.f) && near(s.soc, 84.56f, 0.01f));
        assert(near(s.charge, 68.494f) && near(s.capacity, 81.f));
        assert(s.nTemp == 2 && near(s.temp[0], 19.0f) && near(s.temp[1], 19.1f));
        assert(cellsAre(s, {3327, 3329, 3329, 3327, 3329, 3329, 3327, 3329, 3329, 3329, 3329, 3327, 3329, 3329,
                            3329, 3329}));
    }

    // NEW11_16S cell voltages (32S layout), with a 16-cell settings frame; the dummy's 8-cell one does not fit
    {
        Jk p;
        Assembler a;
        Sample s;
        assert(feed(p, a, dummySet + dummy32, s).last == BAD && s.nCells == 0);
        assert(feed(p, a, settings(16, 100000) + dummy32, s).last == DONE);
        assert(cellsAre(s, {3347, 3346, 3346, 3343, 3346, 3348, 3347, 3346, 3346, 3346, 3349, 3347, 3349, 3348,
                            3347, 3347}));
    }

    // ISSUE_365_B2A8S20P fw 11.50: capacity from the settings (320 Ah), SOC from the BMS-aged 251.235 Ah
    {
        Jk p;
        Assembler a;
        Sample s;
        assert(feed(p, a, i377Info + i365Set + i365, s, 64).last == DONE);
        assert(near(s.vpack, 13.405f) && near(s.ibat, 33.292f) && near(s.soc, 65.87f, 0.01f));
        assert(near(s.charge, 165.5f) && near(s.capacity, 320.f));
        assert(cellsAre(s, {3357, 3341, 3354, 3352}));
        assert(s.nTemp == 2 && near(s.temp[0], 30.0f) && near(s.temp[1], 30.4f)); // batmon decoder output
    }

    // DISC_432_BD6A32S fw 20.19: 32 cells
    {
        Jk p;
        Assembler a;
        Sample s;
        assert(feed(p, a, d432Set + d432, s, 128).last == DONE);
        assert(near(s.vpack, 105.9f, 0.05f) && near(s.ibat, -9.81f, 0.01f) && near(s.capacity, 350.f));
        assert(cellsAre(s, {3311, 3311, 3311, 3311, 3308, 3308, 3308, 3308, 3311, 3311, 3311, 3311, 3311, 3311,
                            3311, 3311, 3306, 3311, 3311, 3311, 3311, 3311, 3311, 3311, 3306, 3308, 3306, 3311,
                            3311, 3311, 3311, 3311}));
        assert(s.nTemp == 2 && near(s.temp[0], 31.1f) && near(s.temp[1], 30.9f));
        assert(near(s.vcellMax(), 3.311f) && near(s.vcellMin(), 3.306f));

        // T3..T5 follow their presence bits in byte 294 (test_jk_t3_t5_follow_the_presence_bits); absent ones are
        // left out rather than kept as NaN
        auto t = d432;
        t[294] = (char) 0x88, fixSum(t);
        assert(feed(p, a, t, s).last == DONE && s.nTemp == 3 && near(s.temp[2], 33.0f));
        t[294] = (char) 0xa0, t[258] = (char) 0xf4, t[259] = 0x01, fixSum(t); // only T5, 50.0 °C
        assert(feed(p, a, t, s).last == DONE && s.nTemp == 3 && near(s.temp[2], 50.0f));
        t[130 + 32] = (char) 0x30, t[131 + 32] = (char) 0xf8, fixSum(t); // T1 -2000: no probe
        assert(feed(p, a, t, s).last == DONE && s.nTemp == 2 && near(s.temp[0], 30.9f));
    }

    // issue #377 stream, sw 19.04: frames split across notifications, junk between them, a corrupt frame;
    // expected values from batmon's decoder (_decode_sample)
    for (size_t chunk: {20, 23, 64, 128, 244}) {
        Jk p;
        Assembler a;
        Sample s;
        const std::string stream = i377Info + unhex("aa5590ebc801010000000000000000000000004441540d0a") + i377Set +
                                   i377 + "AT\r\n" + i377Bad + i377 + "AT\r\n" + i377;
        const Fed r = feed(p, a, stream, s, chunk);
        assert(r.part == 2 && r.done == 3 && r.bad >= 1 && r.last == DONE);
        assert(near(s.vpack, 26.943f) && near(s.ibat, 0.445f) && near(s.charge, 273.753f) && near(s.capacity, 280.f));
        assert(near(s.soc, 99.0f, 0.01f) && s.nTemp == 2 && near(s.temp[0], 27.7f) && near(s.temp[1], 27.5f));
        assert(cellsAre(s, {3367, 3366, 3366, 3366, 3373, 3370, 3372, 3367}));
    }

    // known-bad
    {
        Jk p;
        Assembler a;
        Sample s;
        assert(feed(p, a, d432Set, s).last == PART);
        auto bad = d432;
        bad[100] ^= 1; // checksum
        assert(feed(p, a, bad, s).last == BAD && std::isnan(s.vpack));
        assert(p.decode((const uint8_t *) d432.data(), 299, s) == BAD); // wrong length
        bad = d432, bad[3] = (char) 0x91;                                // header
        Fed r = feed(p, a, bad, s);
        assert(r.part + r.done + r.bad == 0 && a.n < 4);
        // a valid sum over spliced fields (#391): pack voltage 1216000 V
        bad = d432, bad[153] = 0x48, fixSum(bad);
        assert(feed(p, a, bad, s).last == BAD);
        bad = d432, bad[6] = (char) 0xff, bad[7] = (char) 0xff, fixSum(bad); // cell 65.5 V
        assert(feed(p, a, bad, s).last == BAD);
        bad = d432, bad[173] = 101, fixSum(bad); // SOC
        assert(feed(p, a, bad, s).last == BAD && std::isnan(s.vpack));
        // settings with 0 or 33 cells
        auto st = settings(33, 1000);
        assert(feed(p, a, st, s).last == BAD);
        st = settings(0, 1000);
        assert(feed(p, a, st, s).last == BAD);

        // garbage, a truncated frame (a lost notification: the next header falls inside its window), then a good one
        a.dropped = 0;
        r = feed(p, a, std::string("\x55\xaa\x01\x55", 4) + d432.substr(0, 200) + d432, s, 128);
        assert(r.done == 1 && r.bad == 1 && near(s.vpack, 105.9f, 0.05f) && a.dropped == 4 + 199);
        // a lost notification whose window still passes the sum and the plausibility check (#391): the header
        // inside rejects it and the next frame survives
        auto head = d432.substr(0, 200);
        const std::string win = head + d432.substr(0, 100);
        uint8_t sum = 0;
        for (size_t i = 0; i < 299; ++i) sum += (uint8_t) win[i];
        head[120] = (char) (head[120] + (uint8_t) win[299] - sum); // a wire resistance, not decoded
        r = feed(p, a, head + d432, s, 128);
        assert(r.done == 1 && r.bad == 1);
        // only part of a frame: no frame
        s.clear();
        Assembler b;
        r = feed(p, b, d432.substr(0, 299), s);
        assert(r.part + r.done + r.bad == 0 && std::isnan(s.vpack));
    }

    puts("bms-jk-test: ok");
}
