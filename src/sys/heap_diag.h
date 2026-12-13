#pragma once

#include <cstdint>

// Heap evidence: a failed-allocation hook that only records, and a printer for the core-0
// low-frequency loop (failed allocations, low free heap), both rate-limited.
void heapDiagBegin();

void heapDiagLf(uint32_t nowMs);

// operator new on the task holding a HeapRtcScope prefers RTC fast RAM, which is not DMA-capable
// and otherwise idle, so a transient working set there leaves DMA memory to Wi-Fi/lwIP.
// One scope at a time.
struct HeapRtcScope {
    HeapRtcScope();
    ~HeapRtcScope();
};
