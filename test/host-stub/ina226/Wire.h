#pragma once
// INA226 host test: TwoWire backed by a fake INA226 register file with injectable read failures.
#include <cstdint>
#include <cstddef>

// Registers 0-7 as on the chip; 0xFE/0xFF (IDs) read as 0, so init() stops before its alert self-tests.
struct FakeIna {
    uint16_t reg[8] = {0x4127, 0, 0, 0, 0, 0, 0, 0};
    int failReads = 0;   // >0: next n reads fail, <0: all reads fail
    bool confStuck = false; // CONF ignores writes (a NAKed write reads back the old value)
    void reset() { for (auto &r : reg) r = 0; reg[0] = 0x4127; } // power-on / RST
};
inline FakeIna g_ina;

class TwoWire {
    uint8_t buf_[3]{};
    uint8_t n_ = 0, ptr_ = 0, avail_ = 0, rd_[2]{};
public:
    void beginTransmission(int) { n_ = 0; }
    size_t write(uint8_t b) { if (n_ < 3) buf_[n_++] = b; return 1; }
    uint8_t endTransmission(bool = true) {
        if (n_ >= 1) ptr_ = buf_[0];
        if (n_ == 3 && ptr_ < 8) {
            uint16_t v = buf_[1] << 8 | buf_[2];
            if (ptr_ == 0) { if (v & 0x8000) g_ina.reset(); else if (!g_ina.confStuck) g_ina.reg[0] = (v & 0x0FFF) | 0x4000; }
            else if (ptr_ >= 5) g_ina.reg[ptr_] = ptr_ == 6 ? (v & 0xFC03) : v;
        }
        return 0;
    }
    uint8_t requestFrom(uint8_t, uint8_t len) {
        avail_ = 0;
        if (g_ina.failReads < 0 || (g_ina.failReads > 0 && g_ina.failReads--)) return 0;
        uint16_t v = ptr_ < 8 ? g_ina.reg[ptr_] : 0;
        if (ptr_ == 6) g_ina.reg[6] &= ~0x0018; // AFF + CVRF clear on read
        rd_[0] = v >> 8, rd_[1] = v & 0xFF, avail_ = len;
        return len;
    }
    int available() { return avail_; }
    int read() { return avail_ ? rd_[2 - avail_--] : -1; }
};
inline TwoWire Wire;
