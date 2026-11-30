#pragma once

#include <atomic>
#include <cstdint>

// Pending restart and bootloader copy in one word, so neither starts while the other holds it.
// 0: free; kCopy: a bootloader copy owns it; else the deadline (ms, even) of a pending restart.
// request() arms kQueueMs and is true only for the first call; teardown() re-arms kTeardownMs; overdue()
// then tells the requesting core to reset without the teardown.
struct RestartReq {
    static constexpr uint32_t kQueueMs = 5000, kTeardownMs = 20000, kCopy = 1;
    std::atomic<uint32_t> word{0};

    static uint32_t at(uint32_t ms) { return (ms & ~1u) ? ms & ~1u : 2; }

    bool request(uint32_t nowMs) {
        uint32_t w = 0;
        return word.compare_exchange_strong(w, at(nowMs + kQueueMs));
    }
    // false while a bootloader copy owns the word
    bool teardown(uint32_t nowMs) {
        uint32_t w = word.load();
        do {
            if (w == kCopy) return false;
        } while (!word.compare_exchange_weak(w, at(nowMs + kTeardownMs)));
        return true;
    }
    void cancel() {
        uint32_t w = word.load();
        while (w > kCopy && !word.compare_exchange_weak(w, 0)) {}
    }
    // true when free or already owned by a copy (a failed copy keeps it)
    bool claimCopy() {
        uint32_t w = 0;
        return word.compare_exchange_strong(w, kCopy) || w == kCopy;
    }
    void releaseCopy() {
        uint32_t w = kCopy;
        word.compare_exchange_strong(w, 0);
    }
    [[nodiscard]] bool pending() const { return word.load() > kCopy; }
    [[nodiscard]] __attribute__((always_inline)) inline bool overdue(uint32_t nowMs) const {
        const uint32_t w = word.load(std::memory_order_relaxed);
        return w > kCopy && (int32_t) (nowMs - w) >= 0;
    }
};

inline RestartReq g_restart;
