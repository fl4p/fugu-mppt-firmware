#pragma once

#include <cstddef>
#include <cstdint>
#include <sdkconfig.h>

// Heap evidence: a failed-allocation hook that only records, and a printer for the core-0
// low-frequency loop (failed allocations, low free heap), both rate-limited.
void heapDiagBegin();

void heapDiagLf(uint32_t nowMs);

#if CONFIG_FUGU_HEAP_LOWS
// Allocations that set a new DMA or INTERNAL free low; reset restarts both lows from the current free.
void heapLowsHook(size_t size, uint32_t caps); // from the heap alloc hook
void heapLowsPrint(bool reset);
#endif

// operator new on the task holding a HeapRtcScope prefers RTC fast RAM (not DMA-capable, last in
// malloc's order), so a transient working set there leaves DMA memory to Wi-Fi/lwIP.
// One scope at a time, never nested. Blocks allocated inside stay where they are after it ends.
struct HeapRtcScope {
    HeapRtcScope();
    ~HeapRtcScope();
};
