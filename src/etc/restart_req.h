#pragma once

#include <atomic>
#include <cstdint>

// Restart deadline shared by the core that asks for a restart and the core that tears down. request()
// arms kQueueMs and is true only for the first call; teardown() re-arms kTeardownMs; overdue() then tells
// the requesting core to reset without the teardown. 0 = no restart pending.
struct RestartReq {
    static constexpr uint32_t kQueueMs = 5000, kTeardownMs = 20000;
    std::atomic<uint32_t> deadlineMs{0};

    bool request(uint32_t nowMs) {
        uint32_t none = 0;
        return deadlineMs.compare_exchange_strong(none, (nowMs + kQueueMs) | 1);
    }
    void teardown(uint32_t nowMs) { deadlineMs.store((nowMs + kTeardownMs) | 1); }
    void cancel() { deadlineMs.store(0); }
    [[nodiscard]] __attribute__((always_inline)) inline bool overdue(uint32_t nowMs) const {
        const uint32_t d = deadlineMs.load(std::memory_order_relaxed);
        return d && (int32_t) (nowMs - d) >= 0;
    }
};
