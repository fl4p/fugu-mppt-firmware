// PeakScan per-point cap: a candidate whose Vin keeps swinging is measured after kPointMs and the scan finishes,
// but such a reading never makes the scan move.
#include <cmath>
#include <cstdio>
#include <cstring>
#include "esp_log.h"
#include "control/peak_scan.h"

static int fails = 0;
static void check(const char *name, bool ok) {
    printf("%s %s\n", ok ? "ok  " : "FAIL", name);
    fails += !ok;
}

// bounceMs: how long candidate 0's Vin swings +-5 % (0: settles at once), pHi/pLo: its power while swinging / after
static void run(PeakScan &s, uint32_t bounceMs, float pHi, float pLo, bool *moved) {
    s.n = 6, s.voc = 76.f, s.nearDv = 0, s.interval = 0;
    const float pRef = 60.f, vin0 = 31.5f;
    uint32_t now = 1000, tProbe0 = 0;
    *moved = false;
    if (!s.begin(vin0, pRef, 3000, 30.f, now, true, false, PeakScan::kVmpFallback * 76.f / 6)) return;
    for (int i = 0; i < 200000 && s.active(); ++i) {
        now += 2;
        const bool c0 = s.phase == PeakScan::Probe && s.k == 0;
        const float vt = s.phase == PeakScan::Probe || s.phase == PeakScan::Go ? s.vc[s.k] : s.v0;
        if (c0 && !tProbe0) tProbe0 = now;
        const bool swing = c0 && now - tProbe0 < bounceMs;
        const float vin = swing ? vt * (1 + 0.05f * std::sin((float) now * 0.02f)) : vt;
        const float pw = c0 ? (swing ? pHi : pLo) : s.phase == PeakScan::Probe ? 0.5f * pRef : pRef;
        s.update(now, vin, vin, pw, 3000, 30.f, 1e9f, [] { return 300.f; });
        if (s.phase == PeakScan::Go) *moved = true;
    }
}

int main() {
    bool moved;
    PeakScan a{}, b{}, c{};
    PeakScan &s = a;
    run(a, 1u << 30, 3.f, 3.f, &moved);
    check("dark candidate swinging for good: scan finishes", !s.active() && s.ended != 4);
    check("dark candidate: no move", !moved);
    run(b, 5000, 66.f, 54.f, &moved);
    check("swinging candidate reading +10 % until 5 s, then -10 %: no move", !moved && b.ended != 4);
    run(c, 0, 66.f, 66.f, &moved);
    check("settled candidate +10 %: moves", moved);
    return fails ? 1 : 0;
}
