#include "tele_packet.h"
#include <algorithm>
#include <cstdint>
#include <new>

namespace {
// Strict canonical length prefix; no out-of-range pointer arithmetic.
// Returns the frame count (0 = malformed); stop > 0 returns the end offset
// of frame number stop instead.
size_t frameEnds(std::string_view raw, size_t stop = 0) {
    size_t at = 0, count = 0;
    while (at < raw.size()) {
        uint64_t n = 0; unsigned shift = 0, bytes = 0; uint8_t byte;
        do {
            if (at == raw.size() || bytes == 10) return 0;
            byte = uint8_t(raw[at++]);
            if (shift == 63 && (byte & 0x7e)) return 0;
            n |= uint64_t(byte & 127) << shift;
            shift += 7; ++bytes;
        } while (byte & 128);
        if ((bytes > 1 && byte == 0) || !n || n > raw.size() - at) return 0;
        at += size_t(n);
        if (++count == stop) return at;
        if (count > 512) return 0;
    }
    return count;
}
}

bool TelePacketEncoder::split(std::string_view raw, size_t limit, std::vector<std::string> &out, PminiPacket &candidate) {
    const size_t frames = frameEnds(raw);
    if (!frames) return false;
    // Try pmini before allocating tamp's worst-case output buffer. Never keep
    // a full raw candidate alive alongside the adapter's scratch space.
    PminiPacket trial = candidate;
    std::string best(1, '\2');
    const bool encoded = trial.packet(reinterpret_cast<const uint8_t *>(raw.data()), raw.size(), best);
    if (!encoded) best.clear();
    // Tamp only has to beat pmini: cap its output so it never allocates
    // the worst case next to a pmini candidate.
    {
        std::string compressed(1, '\1');
        const size_t cap = std::min(TampCompress::worstCase(raw.size()), best.empty() ? SIZE_MAX : best.size() + 8); // tamp wants 6 B headroom
        if (tamp_.packet(reinterpret_cast<const uint8_t *>(raw.data()), raw.size(), compressed, cap) &&
            (best.empty() || compressed.size() < best.size())) best.swap(compressed);
    }
    if (best.empty() || raw.size() + 1 < best.size()) {
        best.assign(1, '\0'); best.append(raw.data(), raw.size());
    }
    if (best.size() <= limit) {
        // A fallback may contain the heartbeat table needed by the NEXT batch,
        // even when earlier data has unknown SIDs. Do not apply it retroactively.
        if (!encoded && !trial.observeTables(reinterpret_cast<const uint8_t *>(raw.data()), raw.size())) return false;
        out.push_back(std::move(best));
        candidate = std::move(trial);
        return true;
    }
    // Recursive children only see state from packets actually retained.
    std::string().swap(best);
    if (frames < 2) return false;
    const size_t cut = frameEnds(raw, frames / 2);
    return split(raw.substr(0, cut), limit, out, candidate) && split(raw.substr(cut), limit, out, candidate);
}

bool TelePacketEncoder::pack(std::string_view raw, size_t limit, std::vector<std::string> &out) {
    if (raw.empty() || raw.size() > TelePacketBatch::MAX_RAW_INPUT || limit < 2) return false;
    try {
        std::vector<std::string> packets;
        PminiPacket candidate = pmini_;
        if (!split(raw, limit, packets, candidate)) return false;
        out.insert(out.end(), std::make_move_iterator(packets.begin()), std::make_move_iterator(packets.end()));
        pmini_ = std::move(candidate);
        return true;
    } catch (const std::bad_alloc &) { return false; }
}
