#pragma once

// BLE BMS protocols: poll requests, notification framing and frame decoding. No I/O, no allocation.

#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>

namespace bms {

static constexpr uint8_t CELLS_MAX = 32, TEMPS_MAX = 4;
static constexpr size_t REQ_MAX = 24, FRAME_MAX = 320;

// Values of one poll cycle. NaN or a zero count: not delivered.
struct Sample {
    float vpack = NAN;    // [V]
    float ibat = NAN;     // [A], charge positive
    float charge = NAN;   // [Ah] remaining
    float capacity = NAN; // [Ah] nominal
    float soc = NAN;      // [%]
    float temp[TEMPS_MAX] = {NAN, NAN, NAN, NAN}; // [°C] battery sensors, not the MOSFETs
    uint8_t nTemp = 0, nCells = 0;
    uint16_t cell_mV[CELLS_MAX] = {};

    void clear() { *this = Sample{}; }

    float vcellMax() const {
        uint16_t m = 0;
        for (uint8_t i = 0; i < nCells; ++i) m = cell_mV[i] > m ? cell_mV[i] : m;
        return nCells ? m * 1e-3f : NAN;
    }

    float vcellMin() const {
        uint16_t m = 0xffff;
        for (uint8_t i = 0; i < nCells; ++i) m = cell_mV[i] < m ? cell_mV[i] : m;
        return nCells ? m * 1e-3f : NAN;
    }

    void addTemp(float t) {
        if (nTemp < TEMPS_MAX) temp[nTemp++] = t;
    }
};

enum Result : uint8_t {
    BAD,  // invalid or not for us: dropped
    PART, // accepted, the cycle goes on with the next request
    DONE, // accepted, the sample is complete
};

// GATT service and characteristics, 16-bit UUIDs
struct Uuids {
    uint16_t svc, notify, write;
};

struct Proto {
    const char *name;
    Uuids uuids;

    // a new connection
    virtual void reset() {}

    // request `step` of a poll cycle into out (REQ_MAX bytes); 0: nothing to send, more reply frames are due
    virtual size_t request(uint8_t step, uint8_t *out) = 0;

    // length of the frame starting at b[0] (n bytes so far): > 0 complete length, 0 more bytes needed,
    // < 0 b[0] does not start a frame
    virtual int frameLen(const uint8_t *b, size_t n) const = 0;

    // a whole frame of frameLen() bytes, merged into s
    virtual Result decode(const uint8_t *f, size_t n, Sample &s) = 0;

    constexpr Proto(const char *name, Uuids u) : name(name), uuids(u) {}
};

// Reassembles notifications into frames with Proto::frameLen
struct Assembler {
    uint8_t buf[FRAME_MAX];
    size_t n = 0;
    uint32_t dropped = 0; // bytes skipped before a frame start

    void clear() { n = 0, consumed = 0; }

    // append what fits, returns the bytes taken: drain next(), then push the rest
    size_t push(const uint8_t *d, size_t len) {
        compact();
        if (n == sizeof buf) dropped += n, n = 0; // drained and still full: no frame start in it
        const size_t k = len < sizeof buf - n ? len : sizeof buf - n;
        memcpy(buf + n, d, k);
        n += k;
        return k;
    }

    // the frame from next() did not decode: skip only its first byte, a real frame may start inside it
    void reject() { consumed = consumed ? 1 : 0; }

    // the next complete frame, valid until the following call; 0: none yet
    size_t next(const Proto &p, const uint8_t *&frame) {
        compact();
        while (n) {
            const int l = p.frameLen(buf, n);
            if (l < 0 || (size_t) l > sizeof buf) {
                memmove(buf, buf + 1, --n);
                ++dropped;
                continue;
            }
            if (l == 0 || (size_t) l > n) return 0;
            frame = buf, consumed = (size_t) l;
            return (size_t) l;
        }
        return 0;
    }

private:
    size_t consumed = 0;

    void compact() {
        if (!consumed) return;
        memmove(buf, buf + consumed, n - consumed);
        n -= consumed;
        consumed = 0;
    }
};

inline uint16_t be16(const uint8_t *p) { return (uint16_t) (p[0] << 8 | p[1]); }
inline uint16_t le16(const uint8_t *p) { return (uint16_t) (p[1] << 8 | p[0]); }
inline uint32_t le32(const uint8_t *p) { return (uint32_t) le16(p) | (uint32_t) le16(p + 2) << 16; }

} // namespace bms
