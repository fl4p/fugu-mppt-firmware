// ble/bms/daly.h and the Assembler against batmon-ha's Daly fixtures (bmslib/test/data/daly_fixtures.py,
// daly2_fixtures.py, the #416 replies in test_daly_ble_connect.py) and its request builders
#include <cassert>
#include <cstdio>
#include <string>

#include "ble/bms/daly.h"

using namespace bms;

static std::string unhex(const char *s) {
    std::string o;
    for (; s[0] && s[1]; s += 2) o += (char) std::stoi(std::string(s, 2), nullptr, 16);
    return o;
}

static bool near(float a, float b) { return fabsf(a - b) < 1e-3f; }

// last decode result, -1: no frame
static int feed(Proto &p, Assembler &a, const std::string &bytes, Sample &s, size_t chunk = 5) {
    int r = -1;
    for (size_t i = 0; i < bytes.size(); i += chunk) {
        a.push((const uint8_t *) bytes.data() + i, std::min(chunk, bytes.size() - i));
        const uint8_t *f;
        while (size_t n = a.next(p, f))
            if ((r = p.decode(f, n, s)) == BAD) a.reject();
    }
    return r;
}

// A5 01 <cmd> 08 <payload> <sum>, as batmon's daly_uart_fixtures._wrap_response
static std::string a5(uint8_t cmd, const char *payload) {
    std::string f = std::string("\xa5\x01", 2) + (char) cmd + '\x08' + unhex(payload);
    uint8_t sum = 0;
    for (char c: f) sum += (uint8_t) c;
    return f + (char) sum;
}

static bool req(Proto &p, uint8_t step, const char *hex) {
    uint8_t out[REQ_MAX];
    const std::string want = unhex(hex);
    return p.request(step, out) == want.size() && !memcmp(out, want.data(), want.size());
}

static bool noReq(Proto &p, uint8_t step) {
    uint8_t out[REQ_MAX];
    return p.request(step, out) == 0;
}

static const std::string ST_4S2T = unhex("a501940804020000000000438b"); // #416: 4 cells, 2 sensors
static const std::string SOC_416 = unhex("a501900800850000753001e44d");  // #416: 13.3 V, 0 A, 48.4 %

// a cycle up to command `cmd` with status `st`
static void upTo(Daly &p, Assembler &a, Sample &s, uint8_t cmd, const std::string &st = ST_4S2T) {
    uint8_t out[REQ_MAX];
    p.reset(), a.clear(), s.clear();
    p.request(0, out);
    if (cmd == 0x94) return;
    assert(feed(p, a, st, s) == PART && p.request(1, out) == 13 && out[2] == 0x90);
    if (cmd == 0x90) return;
    assert(feed(p, a, SOC_416, s) == PART && p.request(2, out) == 13 && out[2] == 0x93);
    if (cmd == 0x93) return;
    assert(feed(p, a, a5(0x93, "010101ca0003dd38"), s) == PART && p.request(3, out) == 13 && out[2] == cmd);
}

static void testDaly() {
    Daly p;
    Assembler a;
    Sample s;

    // full 4S cycle, requests as batmon's daly_command_message(cmd, addr_byte=0x80)
    p.reset();
    assert(req(p, 0, "a58094080000000000000000c1"));
    assert(noReq(p, 1)); // nothing before the reply
    assert(feed(p, a, std::string("\x00\x77", 2) + ST_4S2T, s) == PART && a.dropped == 2);
    assert(req(p, 1, "a58090080000000000000000bd"));
    assert(feed(p, a, SOC_416, s, 3) == PART);
    assert(near(s.vpack, 13.3f) && near(s.ibat, 0.f) && near(s.soc, 48.4f));
    assert(req(p, 2, "a58093080000000000000000c0"));
    assert(feed(p, a, a5(0x93, "010101ca0003dd38"), s) == PART && near(s.charge, 253.24f)); // STATUS_DSG_ON
    assert(req(p, 3, "a58095080000000000000000c2"));
    // VOLTAGES_4CELL: two frames, the first asks for no request
    assert(feed(p, a, a5(0x95, "010ce40d160d0c00"), s) == PART && noReq(p, 4));
    assert(feed(p, a, a5(0x95, "020d1b0000000000"), s) == PART);
    assert(s.nCells == 4 && s.cell_mV[0] == 3300 && s.cell_mV[1] == 3350 && s.cell_mV[2] == 3340 &&
           s.cell_mV[3] == 3355);
    assert(req(p, 5, "a58096080000000000000000c3"));
    assert(feed(p, a, a5(0x96, "0118aaffffffff00"), s) == DONE); // TEMPS_ONE_ABOVE_127, 2 of 7 used
    assert(s.nTemp == 2 && near(s.temp[0], -16.f) && near(s.temp[1], 130.f));
    assert(noReq(p, 6));
    assert(feed(p, a, SOC_416, s) == BAD); // after DONE
    assert(std::isnan(s.capacity));

    // SOC fixtures, batmon current +5 / +300 A discharge
    upTo(p, a, s, 0x90);
    assert(feed(p, a, a5(0x90, "0108000075620311"), s) == PART);
    assert(near(s.vpack, 26.4f) && near(s.ibat, -5.f) && near(s.soc, 78.5f));
    upTo(p, a, s, 0x90);
    assert(feed(p, a, unhex("a50190080214000080e801f4b1"), s) == PART); // daly_uart SOC_HIGH_CURRENT
    assert(near(s.vpack, 53.2f) && near(s.ibat, -300.f) && near(s.soc, 50.f));

    // STATUS_DSG_OFF
    upTo(p, a, s, 0x93);
    assert(feed(p, a, a5(0x93, "0101015d0003da2c"), s) == PART && near(s.charge, 252.46f));

    // STATES_8CELL: 8 cells in 3 frames, 1 sensor
    upTo(p, a, s, 0x95, a5(0x94, "08010000020035dc"));
    assert(feed(p, a, a5(0x95, "010ce40ce50ce600"), s) == PART && noReq(p, 4));
    assert(feed(p, a, a5(0x95, "020ce70ce80ce900"), s) == PART && noReq(p, 5));
    assert(feed(p, a, a5(0x95, "030cea0ceb000000"), s) == PART && s.nCells == 8 && s.cell_mV[7] == 3307);
    assert(req(p, 6, "a58096080000000000000000c3"));
    assert(feed(p, a, a5(0x96, "0141000000000000"), s) == DONE && s.nTemp == 1 && near(s.temp[0], 25.f));

    // STATES_4CELL_AA_FLAGS (R24TK, #429): 4 cells, 2 sensors
    upTo(p, a, s, 0x95, unhex("a501940804020000aa00014033"));

    // VOLTAGES_3CELL_HIGH, 0 sensors: the cells end the cycle; 0x8000 is 32768 mV
    upTo(p, a, s, 0x95, a5(0x94, "0300000000000000"));
    assert(feed(p, a, a5(0x95, "010ce40d16800000"), s) == DONE);
    assert(s.nCells == 3 && s.cell_mV[2] == 32768 && s.nTemp == 0);

    // frames numbered from 0 (Daly V1.2 document)
    upTo(p, a, s, 0x95);
    assert(feed(p, a, a5(0x95, "000ce40d160d0c00"), s) == PART);
    assert(feed(p, a, a5(0x95, "010d1b0000000000"), s) == PART && s.nCells == 4 && s.cell_mV[3] == 3355);

    // more cells than CELLS_MAX: none delivered, the temperatures follow 0x93
    upTo(p, a, s, 0x96, a5(0x94, "2801000000000000"));
    assert(s.nCells == 0);

    // known-bad
    upTo(p, a, s, 0x94);
    assert(feed(p, a, a5(0x94, "8081000000000000"), s) == BAD); // STATES_HIGH_COUNTS: 128 cells, 129 sensors
    assert(feed(p, a, a5(0x94, "0000000000000000"), s) == BAD); // no cells
    assert(feed(p, a, SOC_416, s) == BAD);                      // not the requested command
    std::string bad = ST_4S2T;
    bad[5] ^= 1;
    assert(feed(p, a, bad, s) == BAD); // checksum
    bad = ST_4S2T, bad[0] = (char) 0xa6;
    assert(feed(p, a, bad, s) == -1); // header
    bad = ST_4S2T, bad[1] = 0;
    assert(feed(p, a, bad, s) == -1); // board number
    bad = ST_4S2T, bad[3] = 9;
    assert(feed(p, a, bad, s) == -1); // length byte
    a.clear();
    assert(feed(p, a, unhex("a58094080000000000000000c1"), s) == -1); // echo of the request
    a.clear();
    assert(feed(p, a, ST_4S2T.substr(0, 12), s) == -1 && a.n == 12); // truncated: waits for one frame only
    a.clear();
    assert(feed(p, a, std::string("\xa5\x01\x94\x08\xa5", 5) + ST_4S2T, s, 32) == PART); // a frame inside a bad one
    upTo(p, a, s, 0x93);
    assert(feed(p, a, a5(0x90, "0108000075620fff"), s) == BAD); // wrong command; SOC 409.5 % would fail too
    upTo(p, a, s, 0x90);
    assert(feed(p, a, a5(0x90, "0108000075620fff"), s) == BAD);
    upTo(p, a, s, 0x95);
    assert(feed(p, a, a5(0x95, "020d1b0000000000"), s) == BAD); // second frame first
    upTo(p, a, s, 0x95);
    assert(feed(p, a, a5(0x95, "010ce40d160d0c00"), s) == PART);
    assert(feed(p, a, a5(0x95, "030d1b0000000000"), s) == BAD); // a gap

    // host address: 0x80, after an unanswered cycle 0x40, kept once answered and over reset()
    Daly q;
    q.reset();
    assert(req(q, 0, "a58094080000000000000000c1"));
    assert(req(q, 0, "a5409408000000000000000081"));
    a.clear();
    assert(feed(q, a, ST_4S2T, s) == PART && req(q, 1, "a540900800000000000000007d"));
    assert(req(q, 0, "a5409408000000000000000081"));
    q.reset();
    assert(req(q, 0, "a5409408000000000000000081"));
    assert(req(q, 0, "a58094080000000000000000c1"));
}

static const char *D2_4S = // aiobmsble RESP_INFO, batmon daly2_fixtures.AIOBMSBLE_4S
        "d2037c101f10291033103d000000000000000000000000000000000000000000000000000000000000000000000000000000"
        "0000000000000000000000000000000000003c003d003e003f0000000000000000008c754e0384103d101f0000000000000d"
        "80000400040039000100000001102e0141002a0000000000000000a0df";

static std::string recrc(std::string f) {
    const uint16_t c = Daly2::crc16((const uint8_t *) f.data(), f.size() - 2);
    f[f.size() - 2] = (char) c, f[f.size() - 1] = (char) (c >> 8);
    return f;
}

static void testDaly2() {
    Daly2 p;
    Assembler a;
    Sample s;
    assert(req(p, 0, "d2030000003ed7b9") && noReq(p, 1));
    assert(Daly2::crc16((const uint8_t *) "\xd2\x03\x00\x00\x00\x3e", 6) == 0xb9d7);

    const std::string fx = unhex(D2_4S);
    assert(fx.size() == 129);
    // an echo of the request and noise before the reply, 20-byte notifications
    assert(feed(p, a, unhex("d2030000003ed7b9") + std::string("\x01\xd2", 2) + fx, s, 20) == DONE);
    assert(a.dropped == 10);
    assert(near(s.vpack, 14.f) && near(s.ibat, -3.f) && near(s.soc, 90.f) && near(s.charge, 345.6f));
    assert(s.nCells == 4 && s.cell_mV[0] == 4127 && s.cell_mV[1] == 4137 && s.cell_mV[2] == 4147 &&
           s.cell_mV[3] == 4157);
    assert(s.nTemp == 4 && near(s.temp[0], 20.f) && near(s.temp[1], 21.f) && near(s.temp[2], 22.f) &&
           near(s.temp[3], 23.f));
    assert(std::isnan(s.capacity));

    // a sensor reading 0 is no reading
    std::string f = fx;
    f[3 + 66] = 0, f[3 + 67] = 0;
    s.clear();
    assert(feed(p, a, recrc(f), s) == DONE && s.nTemp == 3 && near(s.temp[1], 22.f));

    // more cells than CELLS_MAX: none delivered
    f = fx, f[3 + 99] = 40;
    assert(feed(p, a, recrc(f), s) == DONE && s.nCells == 0 && near(s.vpack, 14.f));

    // known-bad
    f = fx, f[10] ^= 0xff;
    s.clear();
    assert(feed(p, a, f, s) == BAD && std::isnan(s.vpack)); // CRC
    f = fx, f[3 + 85] = (char) 0xff;
    assert(feed(p, a, recrc(f), s) == BAD); // SOC 102.3 %
    a.clear();
    f = fx, f[0] = (char) 0xd1;
    assert(feed(p, a, recrc(f), s) == -1); // slave address
    f = fx, f[1] = 0x04;
    assert(feed(p, a, recrc(f), s) == -1); // function
    f = fx, f[2] = 0x7a;
    assert(feed(p, a, recrc(f), s) == -1); // byte count
    a.clear();
    assert(feed(p, a, fx.substr(0, 128), s) == -1 && a.n == 128); // truncated
    a.clear();
    assert(feed(p, a, unhex("d2830201") + fx, s, 64) == DONE); // a Modbus exception reply is skipped
}

int main() {
    testDaly();
    testDaly2();
    puts("bms-daly-test: ok");
}
