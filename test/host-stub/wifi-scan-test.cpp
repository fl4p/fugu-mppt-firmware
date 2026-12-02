// Host tests for src/net/wifi_scan_list.h: `wifi scan` dedup, order, cap and SSID sanitizing.
//   clang++ -std=gnu++20 -I src -o /tmp/wifi-scan-test test/host-stub/wifi-scan-test.cpp && /tmp/wifi-scan-test

#include <cstdio>
#include <string>
#include <vector>

#include "net/wifi_scan_list.h"

static int fails = 0;
#define CHECK(c) do { if (!(c)) { printf("FAIL %s:%d %s\n", __FILE__, __LINE__, #c); ++fails; } } while (0)

struct Ap { const char *ssid; int rssi; };

static std::string pick(const std::vector<Ap> &v, uint8_t max) {
    uint8_t out[32];
    const uint8_t k = wifiScanPick((int) v.size(), [&](int i) { return v[i].ssid; }, [&](int i) { return v[i].rssi; },
                                   out, max);
    std::string s;
    for (uint8_t i = 0; i < k; ++i) s += std::string(v[out[i]].ssid) + "/" + std::to_string(v[out[i]].rssi) + " ";
    return s;
}

int main() {
    CHECK(pick({}, 20).empty());
    CHECK(pick({{"", -40}, {"", -30}}, 20).empty());                                    // hidden skipped
    CHECK(pick({{"a", -70}, {"b", -50}, {"c", -60}}, 20) == "b/-50 c/-60 a/-70 ");     // strongest first
    CHECK(pick({{"a", -70}, {"a", -40}, {"b", -50}, {"a", -80}}, 20) == "a/-40 b/-50 "); // one per SSID, strongest
    CHECK(pick({{"a", -40}, {"b", -50}, {"c", -60}, {"d", -30}}, 2) == "d/-30 a/-40 "); // cap keeps the strongest
    CHECK(pick({{"a", -90}, {"b", -50}, {"c", -60}, {"a", -40}}, 2) == "a/-40 b/-50 "); // a dropped, then back stronger
    CHECK(pick({{"a", -50}, {"b", -50}}, 20) == "a/-50 b/-50 ");                       // ties keep scan order

    std::vector<Ap> many;
    static char names[40][4];
    for (int i = 0; i < 40; ++i) {
        snprintf(names[i], sizeof names[i], "n%d", i);
        many.push_back({names[i], -90 + i});
    }
    const std::string m = pick(many, 20);
    CHECK(m.rfind("n39/-51 n38/-52 ", 0) == 0);
    CHECK(m.find("n19/") == std::string::npos && m.find("n20/-70 ") != std::string::npos);

    char d[33];
    wifiSsidPrintable(d, "caf\xc3\xa9\r\nOK: x");
    CHECK(std::string(d) == "caf????OK: x"); // no newline can forge a marker line
    wifiSsidPrintable(d, "0123456789012345678901234567890123456789");
    CHECK(std::string(d).size() == 32);
    wifiSsidPrintable(d, "my net");
    CHECK(std::string(d) == "my net");

    printf("%s (%d failures)\n", fails ? "FAILED" : "PASSED", fails);
    return fails != 0;
}
