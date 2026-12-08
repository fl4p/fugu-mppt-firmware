// Deterministic malformed-input sweep. This is intentionally small enough for
// ASAN/UBSAN runs while exercising every varint/frame boundary repeatedly.
#include "src/tele/pmini_packet.h"
#include "src/tele/pmini_codec.h"

#include <cassert>
#include <cstdint>
#include <random>
#include <string>
#include <vector>

bool pminiEncodeColumns(PminiColumnFill fill, void *ctx, std::size_t rows, std::size_t cols, std::string &out) {
    std::vector<std::uint32_t> column(rows);
    for (std::size_t c = 0; c < cols; ++c) fill(ctx, c, column.data());
    out += "MTP2";
    return true;
}

int main() {
    std::mt19937 gen(0x504d494eu);
    std::uniform_int_distribution<unsigned> length(0, 8192), byte(0, 255);
    PminiPacket packet;
    for (unsigned trial = 0; trial != 100000; ++trial) {
        std::string input(length(gen), '\0');
        for (char &c : input) c = char(byte(gen));
        std::string output = "unchanged";
        const bool ok = packet.packet(reinterpret_cast<const std::uint8_t *>(input.data()), input.size(), output);
        if (!ok) assert(output == "unchanged");
    }
    return 0;
}
