#include "pmini_packet.h"

#include "pmini_codec.h"
#include "sym_line_protocol.h"

#include <algorithm>
#include <cstring>
#include <new>
#include <vector>

namespace {
constexpr std::size_t kMaxInput = 8192;
constexpr std::size_t kMaxRows = 128;
constexpr std::size_t kMaxFields = 60; // + 2 timestamp + 2 presence = pmini's 64 columns
constexpr std::size_t kMaxSids = 4096;
constexpr std::size_t kMaxEvents = 512;
constexpr std::size_t kMaxPrefix = 4096;
constexpr std::uint8_t kEnvelopeVersion = 1; // 2: ceil(fields/32) presence columns
constexpr std::uint8_t kTableEvent = 0;
constexpr std::uint8_t kDataEvent = 1;
constexpr char kMagic[] = "PMA2";

struct SchemaField { std::uint16_t sid; std::uint8_t dt; };
struct Row {
    std::uint64_t timestamp = 0;
    std::uint16_t fieldAt = 0;
    std::uint8_t fieldCount = 0;
};

bool readVarint(const std::uint8_t *p, const std::uint8_t *end,
                std::uint64_t &value, std::size_t &used) {
    value = 0; used = 0;
    for (unsigned shift = 0; shift < 64 && p + used < end && used < 10; ++used) {
        const std::uint8_t b = p[used];
        if (used == 9 && b > 1) return false;
        value |= std::uint64_t(b & 0x7f) << shift;
        if ((b & 0x80) == 0) {
            ++used;
            if (used > 1 && value < (std::uint64_t(1) << (7 * (used - 1)))) return false;
            return true;
        }
        shift += 7;
    }
    return false;
}

void putPVarint(std::string &out, std::uint64_t value) {
    while (value >= 0x80) { out.push_back(char((value & 0x7f) | 0x80)); value >>= 7; }
    out.push_back(char(value));
}

bool knownString(const std::vector<std::uint8_t> &types, std::uint64_t sid) {
    return sid != 0 && sid < types.size() && types[std::size_t(sid)] == std::uint8_t(WireDT::Str);
}

bool knownNumeric(const std::vector<std::uint8_t> &types, std::uint64_t sid, std::uint8_t &dt) {
    if (sid == 0 || sid >= types.size()) return false;
    dt = types[std::size_t(sid)];
    return dt != std::uint8_t(WireDT::Str) && dt <= std::uint8_t(WireDT::F64);
}

bool applyTable(const std::uint8_t *frame, std::size_t n, std::vector<std::uint8_t> &types) {
    if (n < 2 || frame[0] != std::uint8_t(FrameT::Table)) return false;
    const std::uint8_t *p = frame + 1, *end = frame + n;
    std::uint64_t maxSid = 0;
    // Validate the complete frame before changing the private map.
    for (;;) {
        std::uint64_t sid = 0; std::size_t su = 0;
        if (!readVarint(p, end, sid, su)) return false;
        p += su;
        if (sid == 0) break;
        if (sid > kMaxSids) return false;
        const auto *z = static_cast<const std::uint8_t *>(std::memchr(p, 0, std::size_t(end - p)));
        if (z == nullptr || z + 1 >= end || z[1] > std::uint8_t(WireDT::F64)) return false;
        maxSid = std::max(maxSid, sid); p = z + 2;
    }
    if (p != end) return false;
    if (maxSid >= types.size()) types.resize(std::size_t(maxSid) + 1, 0xff);
    p = frame + 1;
    for (;;) {
        std::uint64_t sid = 0; std::size_t su = 0;
        if (!readVarint(p, end, sid, su)) return false;
        p += su;
        if (sid == 0) return true;
        const auto *z = static_cast<const std::uint8_t *>(std::memchr(p, 0, std::size_t(end - p)));
        types[std::size_t(sid)] = z[1]; p = z + 2;
    }
}

std::uint32_t crc32(const std::uint8_t *p, std::size_t n) {
    std::uint32_t crc = 0xffffffffu;
    while (n--) {
        crc ^= *p++;
        for (unsigned bit = 0; bit != 8; ++bit)
            crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
    }
    return crc ^ 0xffffffffu;
}

void putU32LE(std::string &out, std::uint32_t v) {
    out.push_back(char(v)); out.push_back(char(v >> 8));
    out.push_back(char(v >> 16)); out.push_back(char(v >> 24));
}
} // namespace

void PminiPacket::reset() {
    sidTypes_.clear();
    sidTypes_.shrink_to_fit();
}

bool PminiPacket::observeTables(const std::uint8_t *in, std::size_t n) {
    if (!in || !n || n > kMaxInput) return false;
    try {
        auto types = sidTypes_;
        std::size_t at = 0, count = 0;
        while (at < n) {
            std::uint64_t len = 0; std::size_t used = 0;
            if (++count > kMaxEvents || !readVarint(in + at, in + n, len, used) ||
                !len || len > n - at - used) return false;
            at += used;
            if (in[at] == std::uint8_t(FrameT::Table)) {
                if (!applyTable(in + at, std::size_t(len), types)) return false;
            } else if (in[at] != std::uint8_t(FrameT::Data)) return false;
            at += std::size_t(len);
        }
        sidTypes_.swap(types);
        return true;
    } catch (const std::bad_alloc &) { return false; }
}

namespace {
// Fills one MTP2 column by re-walking each row's fields in the input, so no
// rows x cols word matrix or per-field index is held during the encode.
struct Columns {
    const std::uint8_t *in, *end;
    const Row *rows;
    std::size_t nrows;
    const SchemaField *schema;
    const std::uint8_t *pos; // SID -> schema index
    std::size_t lead;        // timestamp + presence columns
};

void fillColumn(void *ctx, std::size_t c, std::uint32_t *dst) {
    const auto &k = *static_cast<const Columns *>(ctx);
    for (std::size_t r = 0; r < k.nrows; ++r) {
        const Row &row = k.rows[r];
        if (c < 2) {
            dst[r] = std::uint32_t(row.timestamp >> (32 * c));
            continue;
        }
        const bool mask = c < k.lead;
        std::uint32_t value = 0;
        const std::uint8_t *p = k.in + row.fieldAt;
        for (unsigned i = 0; i < row.fieldCount; ++i) {
            std::uint64_t sid = 0; std::size_t su = 0;
            readVarint(p, k.end, sid, su); // validated by packet()
            p += su;
            const std::size_t at = k.pos[sid];
            const std::size_t width = dtSize(WireDT(k.schema[at].dt));
            if (mask) {
                if (at / 32 == c - 2) value |= std::uint32_t(1u) << (at % 32);
            } else if (at == c - k.lead) {
                for (std::size_t b = 0; b < width; ++b) value |= std::uint32_t(p[b]) << (8 * b);
                break;
            }
            p += width;
        }
        dst[r] = value;
    }
}
} // namespace

bool PminiPacket::packet(const std::uint8_t *in, std::size_t n, std::string &out) {
    const std::size_t start = out.size();
    try {
    if (in == nullptr || n == 0 || n > kMaxInput) return false;
    std::vector<std::uint8_t> types = sidTypes_;
    if (types.empty()) types.resize(1, 0xff); // SID zero is reserved.

    // Pre-scan the outer framing to size the row list exactly.
    std::size_t events = 0, dataFrames = 0;
    for (std::size_t at = 0; at < n;) {
        std::uint64_t flen = 0; std::size_t lu = 0;
        if (!readVarint(in + at, in + n, flen, lu) || flen == 0 || flen > n - at - lu)
            return false;
        if (in[at + lu] == std::uint8_t(FrameT::Data)) ++dataFrames;
        at += lu + std::size_t(flen);
        if (++events > kMaxEvents) return false;
    }
    if (dataFrames > kMaxRows) return false;

    std::vector<Row> rows;
    rows.reserve(dataFrames);
    SchemaField schema[kMaxFields];
    std::size_t fieldCount = 0;
    std::uint64_t edges[kMaxFields] = {};
    std::size_t prefixAt = 0, prefixLen = 0;
    std::size_t at = 0;

    while (at < n) {
        std::uint64_t flen = 0; std::size_t lu = 0;
        readVarint(in + at, in + n, flen, lu); // checked by the pre-scan
        at += lu;
        const std::uint8_t *frame = in + at;
        const std::size_t frameLen = std::size_t(flen);
        at += frameLen;

        if (frame[0] == std::uint8_t(FrameT::Table)) {
            if (!applyTable(frame, frameLen, types)) return false;
            continue;
        }
        if (frame[0] != std::uint8_t(FrameT::Data)) return false;

        const std::uint8_t *p = frame + 1, *end = frame + frameLen;
        std::uint64_t sid = 0; std::size_t su = 0;
        if (!readVarint(p, end, sid, su)) return false;
        p += su;
        if (!knownString(types, sid)) return false;

        const std::uint8_t *tagEnd = nullptr;
        for (;;) {
            if (p >= end) return false;
            if (*p == 0) { tagEnd = p + 1; ++p; break; }
            std::uint64_t key = 0, value = 0; std::size_t ku = 0, vu = 0;
            if (!readVarint(p, end, key, ku)) return false;
            p += ku;
            if (!readVarint(p, end, value, vu)) return false;
            p += vu;
            if (!knownString(types, key) || !knownString(types, value)) return false;
        }
        const std::size_t tagLen = std::size_t(tagEnd - frame);
        if (rows.empty()) {
            prefixAt = std::size_t(frame - in); prefixLen = tagLen;
            if (prefixLen > kMaxPrefix) return false;
        } else if (prefixLen != tagLen || std::memcmp(in + prefixAt, frame, prefixLen) != 0) {
            return false; // mixed measurement or tags
        }

        // Union in first-seen order plus a stable topological constraint per
        // adjacent field pair: sparse telemetry may introduce a field late,
        // before one seen in the first row.
        Row row;
        std::uint64_t presence = 0;
        row.fieldAt = static_cast<std::uint16_t>(p - in);
        std::size_t prev = kMaxFields;
        while (p < end && *p != 0) {
            std::uint64_t fsid = 0; std::size_t fu = 0;
            if (!readVarint(p, end, fsid, fu)) return false;
            p += fu;
            std::uint8_t dt = 0;
            if (!knownNumeric(types, fsid, dt) || dt == std::uint8_t(WireDT::F64)) return false;
            const std::size_t width = dtSize(WireDT(dt));
            if (width == 0 || width > 4 || std::size_t(end - p) < width) return false;
            std::size_t pos = fieldCount;
            for (std::size_t i = 0; i < fieldCount; ++i)
                if (schema[i].sid == fsid) { pos = i; break; }
            if (pos == fieldCount) {
                if (fieldCount >= kMaxFields) return false;
                schema[fieldCount++] = {static_cast<std::uint16_t>(fsid), dt};
            } else if (schema[pos].dt != dt) {
                return false;
            }
            const std::uint64_t bit = std::uint64_t(1) << pos;
            if ((presence & bit) || row.fieldCount == 0xffu) return false; // duplicate field
            presence |= bit;
            if (prev != kMaxFields) edges[prev] |= bit;
            prev = pos;
            ++row.fieldCount;
            p += width;
        }
        if (p >= end || *p++ != 0) return false;
        std::uint64_t timestamp = 0; std::size_t tu = 0;
        if (!readVarint(p, end, timestamp, tu) || p + tu != end) return false;
        row.timestamp = timestamp;
        rows.push_back(row);
    }
    if (rows.empty()) {
        // A complete table-only batch is a normal tamp fallback, but it is
        // authoritative stream state and can seed the next split batch.
        sidTypes_.swap(types);
        return false;
    }
    if (!fieldCount) return false;

    std::uint8_t order[kMaxFields];
    std::uint64_t placed = 0;
    for (std::size_t k = 0; k < fieldCount; ++k) {
        bool chose = false;
        for (std::size_t i = 0; i < fieldCount; ++i) {
            if (placed & (std::uint64_t(1) << i)) continue;
            bool hasIncoming = false;
            for (std::size_t a = 0; a < fieldCount; ++a)
                if (!(placed & (std::uint64_t(1) << a)) && (edges[a] & (std::uint64_t(1) << i)))
                    { hasIncoming = true; break; }
            if (!hasIncoming) {
                order[k] = std::uint8_t(i);
                placed |= std::uint64_t(1) << i;
                chose = true;
                break;
            }
        }
        if (!chose) return false; // contradictory per-row order
    }
    SchemaField ordered[kMaxFields];
    std::vector<std::uint8_t> pos(types.size(), 0);
    for (std::size_t k = 0; k < fieldCount; ++k) {
        ordered[k] = schema[order[k]];
        pos[ordered[k].sid] = std::uint8_t(k);
    }

    // Append the envelope and shard directly; rollback includes the codec
    // caller's prefix and never hashes bytes preceding this envelope.
    // Reserve the envelope once (table frames make it large); the codec
    // reserves the shard when it closes its block.
    std::size_t envelope = 5 + 3 * 10 + prefixLen + 4 * fieldCount;
    for (std::size_t e = 0; e < n;) {
        std::uint64_t flen = 0; std::size_t lu = 0;
        readVarint(in + e, in + n, flen, lu);
        const std::size_t len = lu + std::size_t(flen);
        envelope += in[e + lu] == std::uint8_t(FrameT::Data) ? 1 : 3 + len;
        e += len;
    }
    out.reserve(start + envelope + 16);
    out.append(kMagic, sizeof(kMagic) - 1);
    const std::size_t presenceCols = (fieldCount + 31) / 32;
    out.push_back(char(kEnvelopeVersion + (presenceCols > 1)));
    putPVarint(out, events);
    putPVarint(out, prefixLen);
    out.append(reinterpret_cast<const char *>(in + prefixAt), prefixLen);
    putPVarint(out, fieldCount);
    for (std::size_t k = 0; k < fieldCount; ++k) { putPVarint(out, ordered[k].sid); out.push_back(char(ordered[k].dt)); }
    for (std::size_t e = 0; e < n;) {
        std::uint64_t flen = 0; std::size_t lu = 0;
        readVarint(in + e, in + n, flen, lu);
        const std::size_t len = lu + std::size_t(flen);
        if (in[e + lu] == std::uint8_t(FrameT::Data)) out.push_back(char(kDataEvent));
        else {
            // Length prefix and frame together: table bytes are exactly
            // replayable even if a future writer changes its varint helper.
            out.push_back(char(kTableEvent));
            putPVarint(out, len);
            out.append(reinterpret_cast<const char *>(in + e), len);
        }
        e += len;
    }
    const auto shardAt = out.size();
    Columns cols{in, in + n, rows.data(), rows.size(), ordered, pos.data(), 2 + presenceCols};
    if (!pminiEncodeColumns(fillColumn, &cols, rows.size(), cols.lead + fieldCount, out) || out.size() - shardAt < 4) {
        out.resize(start); return false;
    }
    putU32LE(out, crc32(reinterpret_cast<const std::uint8_t *>(out.data() + start), out.size() - start));
    sidTypes_.swap(types);
    return true;
    } catch (const std::bad_alloc &) {
        out.resize(start);
        return false;
    }
}
