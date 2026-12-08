// bms_adv_frame.h against frames from batmon-ha's encoder (bmslib/adv_broadcast.py)
#include <cassert>
#include <cstdio>
#include <string>

#include "ble/bms_adv_frame.h"

using namespace bms_adv;

static std::string unhex(const char *s) {
    std::string o;
    for (; s[0] && s[1]; s += 2) o += (char) std::stoi(std::string(s, 2), nullptr, 16);
    return o;
}

static bool near(float a, float b) { return fabsf(a - b) < 1e-4f; }

int main() {
    uint8_t key[KEY_MAX];
    assert(parseKey("000102030405060708090a0b0c0d0e0f", key) == 16);
    assert(!parseKey("00010203", key) && !parseKey("000102030405060708090a0b0c0d0eXX", key));

    // flags AD in front, then the frame: encode_frame(k, 1765200000, 3.412, -12.345, 26.78, 123.4, 280, 0.012, [21.6, -5.4])
    auto ad = unhex("020106" "1bffffffb70180d03669540d2efb760ad204f00a0c0016fbd9e70eec");
    auto *f = find((const uint8_t *) ad.data(), ad.size());
    assert(f);
    Frame o{};
    assert(decode(f, key, 16, o));
    assert(o.counter == 1765200000u && near(o.vcell, 3.412f) && near(o.ibat, -12.34f) && near(o.vpack, 26.78f));
    assert(near(o.charge, 123.4f) && near(o.capacity, 280.f) && near(o.delta, 0.012f));
    assert(o.temp[0] == 22.f && o.temp[1] == -5.f);

    // missing fields
    auto ad2 = unhex("1bffffffb70107000000e40c0080ffffffffffffffff80805e6adadc");
    assert(decode(find((const uint8_t *) ad2.data(), ad2.size()), key, 16, o));
    assert(o.counter == 7 && near(o.vcell, 3.3f) && std::isnan(o.ibat) && std::isnan(o.vpack) && std::isnan(o.charge));
    assert(std::isnan(o.capacity) && std::isnan(o.delta) && std::isnan(o.temp[0]) && std::isnan(o.temp[1]));

    // known-bad: a changed value, a changed tag, another key
    for (int i: {6, 9, 21}) {
        auto bad = ad;
        bad[3 + 4 + i] ^= 1;
        assert(!decode(find((const uint8_t *) bad.data(), bad.size()), key, 16, o));
    }
    key[0] ^= 1;
    assert(!decode(f, key, 16, o));

    // not ours: another length, company or magic, a truncated AD
    assert(!find((const uint8_t *) ad.data(), ad.size() - 1));
    for (int i: {3, 4, 5, 6, 7}) {
        auto x = ad;
        x[i] ^= 0x10;
        assert(!find((const uint8_t *) x.data(), x.size()));
    }
    printf("bms-adv-test OK\n");
    return 0;
}
