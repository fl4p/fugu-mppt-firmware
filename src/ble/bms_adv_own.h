#pragma once

#include <cstdint>

namespace bms_adv {

// Who writes the BMS values: the feed, or the advert path after `takeover` ticks without a feed write.
// gen: the feed's accepted-value count, now: ticks.
struct Owner {
    uint32_t genSeen = 0, genTicks = 0;
    bool owning = false;

    bool seen(uint32_t gen, uint32_t now) {
        if (gen == genSeen) return false;
        genSeen = gen, genTicks = now;
        return true;
    }

    enum Take : uint8_t { TAKEN, HANDED_BACK, NOT_TAKEN };

    // a valid advert frame arrived
    Take take(uint32_t gen, uint32_t now, uint32_t takeover) {
        const bool wrote = seen(gen, now);
        if (owning && wrote) {
            owning = false;
            return HANDED_BACK;
        }
        // any feed write within takeover keeps the feed: two producers into the ibat integrator race
        if (!owning && now - genTicks <= takeover) return NOT_TAKEN;
        owning = true;
        return TAKEN;
    }

    enum Tick : uint8_t { KEPT, FEED_BACK, STOPPED };

    // periodic; valid: the charger still has a fresh cell voltage
    Tick tick(uint32_t gen, uint32_t now, bool valid) {
        const bool wrote = seen(gen, now);
        if (!owning) return KEPT;
        if (wrote) return owning = false, FEED_BACK;
        if (!valid) return owning = false, STOPPED;
        return KEPT;
    }
};

} // namespace bms_adv
