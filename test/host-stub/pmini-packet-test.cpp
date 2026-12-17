// Focused host tests for the codec-2 wire adapter. Build this file with
// src/tele/pmini_packet.cpp; the stub below records the exact row words that
// would be handed to the native MTP2 encoder.
#include "src/tele/pmini_packet.h"
#include "src/tele/pmini_codec.h"

#include <cassert>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

static std::vector<std::uint32_t> encodedWords;
static bool failCodec = false;
static std::size_t encodedRows = 0, encodedCols = 0;

bool pminiEncodeColumns(PminiColumnFill fill, void *ctx, std::size_t rows, std::size_t cols, std::string &out) {
    encodedWords.assign(rows * cols, 0);
    std::vector<std::uint32_t> column(rows);
    for (std::size_t c = 0; c < cols; ++c) {
        fill(ctx, c, column.data());
        for (std::size_t r = 0; r < rows; ++r) encodedWords[r * cols + c] = column[r];
    }
    encodedRows = rows; encodedCols = cols;
    out += "MTP2stub";
    if (failCodec) return false;
    return true;
}

static void uv(std::string &s, std::uint64_t v) {
    while (v >= 128) { s.push_back(char((v & 127) | 128)); v >>= 7; }
    s.push_back(char(v));
}

static std::string table() {
    std::string f(1, char(2));
    auto entry = [&](unsigned sid, const char *name, unsigned dt) {
        uv(f, sid); f += name; f.push_back(0); f.push_back(char(dt));
    };
    entry(1, "mppt", 0); entry(2, "device", 0); entry(3, "fry", 0);
    entry(4, "I", 9); entry(5, "count", 4); entry(6, "wide", 10);
    f.push_back(0);
    return f;
}

static std::string data(std::uint32_t bits, std::uint16_t count, std::uint64_t ts,
                        bool includeI = true, bool includeCount = true, bool reverse = false,
                        bool = false) {
    std::string f(1, char(1)); uv(f, 1); uv(f, 2); uv(f, 3); f.push_back(0);
    auto i = [&] { uv(f, 4); f.append(reinterpret_cast<const char *>(&bits), 4); };
    auto c = [&] { uv(f, 5); f.push_back(char(count)); f.push_back(char(count >> 8)); };
    if (reverse) { if (includeCount) c(); if (includeI) i(); }
    else { if (includeI) i(); if (includeCount) c(); }
    f.push_back(0); uv(f, ts); return f;
}

static std::string wire(const std::string &frame) {
    std::string out; uv(out, frame.size()); out += frame; return out;
}

static std::string f64data() {
    std::string f(1, char(1)); uv(f, 1); uv(f, 2); uv(f, 3); f.push_back(0);
    const double value = 1.0;
    uv(f, 6); f.append(reinterpret_cast<const char *>(&value), sizeof value);
    f.push_back(0); uv(f, 3); return f;
}

int main() {
    const std::string tbl = wire(table());
    const std::string d1 = wire(data(0x3f800000u, 0x1234, 0x100000001ull));
    const std::string d2 = wire(data(0x40000000u, 0, 0x100000002ull, true, false));

    // Tables in one batch are copied as literals; omitted fields survive in
    // the presence column and the private SID map is not shared with a source.
    PminiPacket p;
    std::string in = tbl + d1 + d2, out = "caller-prefix";
    assert(p.packet(reinterpret_cast<const std::uint8_t *>(in.data()), in.size(), out));
    assert(out.compare(0, 13, "caller-prefix") == 0);
    assert(out.find("PMA2") == 13);
    assert(out.find(tbl) != std::string::npos);
    assert(encodedRows == 2 && encodedCols == 5);
    assert(encodedWords[0] == 1 && encodedWords[1] == 1 && encodedWords[2] == 3);
    assert(encodedWords[5] == 2 && encodedWords[6] == 1 && encodedWords[7] == 1);
    assert(encodedWords[8] == 0x40000000u && encodedWords[9] == 0);

    // Native append failure must roll back the WHOLE envelope, including metadata.
    failCodec = true;
    std::string failed = "prefix";
    assert(!p.packet(reinterpret_cast<const std::uint8_t *>(in.data()), in.size(), failed));
    assert(failed == "prefix");
    failCodec = false;

    // A field introduced in a later sparse row may precede an existing field;
    // the adapter derives a valid union order instead of assuming first-seen.
    PminiPacket late;
    std::string unchanged = "keep";
    const std::string lateInput = tbl + d2 + wire(data(3, 4, 5, true, true, true));
    assert(late.packet(reinterpret_cast<const std::uint8_t *>(lateInput.data()), lateInput.size(), unchanged));

    // A valid table-only packet is a fallback, but its table is still learned.
    PminiPacket split;
    unchanged = "keep";
    assert(!split.packet(reinterpret_cast<const std::uint8_t *>(tbl.data()), tbl.size(), unchanged));
    assert(unchanged == "keep");
    assert(split.packet(reinterpret_cast<const std::uint8_t *>(d1.data()), d1.size(), unchanged));
    split.reset();
    unchanged = "keep";
    assert(!split.packet(reinterpret_cast<const std::uint8_t *>(d1.data()), d1.size(), unchanged));
    assert(unchanged == "keep");

    // Reordered fields and f64 require tamp fallback.
    PminiPacket bad;
    std::string reorder = tbl + d1 + wire(data(1, 2, 3, true, true, true));
    unchanged = "keep";
    assert(!bad.packet(reinterpret_cast<const std::uint8_t *>(reorder.data()), reorder.size(), unchanged));
    PminiPacket f64;
    unchanged = "keep";
    assert(!f64.packet(reinterpret_cast<const std::uint8_t *>(tbl.data() + 0), tbl.size(), unchanged));
    const std::string wide = tbl + wire(f64data());
    assert(!f64.packet(reinterpret_cast<const std::uint8_t *>(wide.data()), wide.size(), unchanged));

    // Truncated length-prefixed frames and unknown field SIDs are never
    // interpreted as an empty/verified packet.
    PminiPacket malformed;
    const std::string trunc = std::string(1, char(5)) + "\x01";
    unchanged = "keep";
    assert(!malformed.packet(reinterpret_cast<const std::uint8_t *>(trunc.data()), trunc.size(), unchanged));
    assert(unchanged == "keep");

    // A table preceding a malformed data frame is not published into the
    // private cache; otherwise an attacker could poison the next batch.
    PminiPacket polluted;
    const std::string badBatch = tbl + trunc;
    assert(!polluted.packet(reinterpret_cast<const std::uint8_t *>(badBatch.data()), badBatch.size(), unchanged));
    assert(!polluted.packet(reinterpret_cast<const std::uint8_t *>(d1.data()), d1.size(), unchanged));

    // More than 32 fields: version 2 with ceil(n/32) presence words; 32 stays version 1; 61 is refused.
    auto manyFields = [](unsigned n, std::string &out) {
        std::string t(1, char(2));
        auto entry = [&](unsigned sid, const std::string &name, unsigned dt) {
            uv(t, sid); t += name; t.push_back(0); t.push_back(char(dt));
        };
        entry(1, "mppt", 0); entry(2, "device", 0); entry(3, "fry", 0);
        for (unsigned k = 0; k < n; ++k) entry(4 + k, "f" + std::to_string(k), 4);
        t.push_back(0);
        auto row = [&](unsigned from, unsigned to, std::uint64_t ts) {
            std::string f(1, char(1)); uv(f, 1); uv(f, 2); uv(f, 3); f.push_back(0);
            for (unsigned k = from; k < to; ++k) { uv(f, 4 + k); f.push_back(char(k + 1)); f.push_back(0); }
            f.push_back(0); uv(f, ts); return wire(f);
        };
        const std::string in = wire(t) + row(0, n, 10) + row(0, 1, 11) + row(n - 1, n, 12);
        PminiPacket q;
        return q.packet(reinterpret_cast<const std::uint8_t *>(in.data()), in.size(), out);
    };
    std::string v;
    assert(manyFields(40, v) && v[4] == 2 && encodedRows == 3 && encodedCols == 2 + 2 + 40);
    assert(encodedWords[2] == 0xffffffffu && encodedWords[3] == 0xffu && encodedWords[4] == 1 && encodedWords[43] == 40);
    const std::size_t r1 = encodedCols, r2 = 2 * encodedCols;
    assert(encodedWords[r1 + 2] == 1 && encodedWords[r1 + 3] == 0 && encodedWords[r1 + 5] == 0);
    assert(encodedWords[r2 + 2] == 0 && encodedWords[r2 + 3] == 0x80u && encodedWords[r2 + 43] == 40 && encodedWords[r2 + 4] == 0);
    v.clear();
    assert(manyFields(32, v) && v[4] == 1 && encodedCols == 3 + 32 && encodedWords[2] == 0xffffffffu);
    v.clear();
    assert(manyFields(60, v) && v[4] == 2 && encodedCols == 64);
    v = "keep";
    assert(!manyFields(61, v) && v == "keep");
    return 0;
}
