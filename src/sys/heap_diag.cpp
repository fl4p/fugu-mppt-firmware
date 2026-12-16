#include "heap_diag.h"

#include <esp_heap_caps.h>
#include <esp_log.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#ifdef __XTENSA__
#include <esp_debug_helpers.h>
#include <esp_cpu_utils.h>
#endif

#include "net_guard.h"

#include <cstdlib>
#include <new>
#include <atomic>

static std::atomic<TaskHandle_t> s_rtcTask{nullptr};

HeapRtcScope::HeapRtcScope() { s_rtcTask = xTaskGetCurrentTaskHandle(); }

HeapRtcScope::~HeapRtcScope() { s_rtcTask = nullptr; }

void *operator new(size_t n) {
    if (!n) n = 1;
    const TaskHandle_t t = s_rtcTask.load(std::memory_order_relaxed);
    void *p = t && t == xTaskGetCurrentTaskHandle()
                  ? heap_caps_malloc_prefer(n, 2, MALLOC_CAP_RTCRAM, MALLOC_CAP_DEFAULT)
                  : malloc(n);
    if (!p) throw std::bad_alloc();
    return p;
}

// Last failed allocation. Written by the hook on any task/core, read under s_mux by the printer.
struct AllocFail {
    uint32_t size, caps, freeB;
    const char *fn;
    char task[configMAX_TASK_NAME_LEN];
    uint32_t pc[6];
};

static AllocFail s_fail;
static volatile uint32_t s_failCount = 0;
static portMUX_TYPE s_mux = portMUX_INITIALIZER_UNLOCKED;

// Runs inside the failing malloc (no heap lock held, possibly on the RT core): no allocation, no
// blocking, only a short spinlock section.
static void onAllocFailed(size_t size, uint32_t caps, const char *fn) {
    AllocFail f;
    f.size = size;
    f.caps = caps;
    f.fn = fn;
    f.freeB = heap_caps_get_free_size(MALLOC_CAP_DEFAULT); // reads counters, no lock
    const char *t = pcTaskGetName(nullptr);
    size_t i = 0;
    for (; t && t[i] && i + 1 < sizeof(f.task); ++i) f.task[i] = t[i];
    f.task[i] = 0;
    for (auto &p: f.pc) p = 0;
#ifdef __XTENSA__
    esp_backtrace_frame_t fr;
    esp_backtrace_get_start(&fr.pc, &fr.sp, &fr.next_pc);
    // skip heap_caps_alloc_failed and the heap_caps_malloc* frame
    for (int k = 0, j = 0; j < 6 && esp_backtrace_get_next_frame(&fr); ++k)
        if (k >= 2) f.pc[j++] = esp_cpu_process_stack_pc(fr.pc);
#endif
    portENTER_CRITICAL_SAFE(&s_mux);
    s_fail = f;
    s_failCount = s_failCount + 1;
    portEXIT_CRITICAL_SAFE(&s_mux);
}

#if CONFIG_FUGU_HEAP_LOWS
#include <esp_attr.h>
#include <esp_private/cache_utils.h>
#include <cstring>
#include "console/logging.h"

// Each allocation after which the DMA or INTERNAL min-ever free is lower than at the previous one (also
// transients inside the heap call, e.g. a realloc that moves), with task and caller. Reset restarts the
// minimum (IDF local-minimum monitor).
struct HeapLow {
    uint32_t ms, dma, intl, minDma, minInt, size, caps, pc[4];
    char task[configMAX_TASK_NAME_LEN];
};
static constexpr unsigned N_LOWS = 24;
static HeapLow s_lows[N_LOWS];
static uint32_t s_lowN, s_lowDma = UINT32_MAX, s_lowInt = UINT32_MAX, s_lowSkip;

// Allocations of at least BIG_MIN bytes, all of them (not only those that set a new minimum).
static constexpr unsigned N_BIG = 8, BIG_MIN = 2048;
static HeapLow s_big[N_BIG];
static uint32_t s_bigN;

static IRAM_ATTR __attribute__((noinline)) void heapLowFill(HeapLow &l, size_t size, uint32_t caps) {
    l.ms = (xPortInIsrContext() ? xTaskGetTickCountFromISR() : xTaskGetTickCount()) * portTICK_PERIOD_MS;
    l.size = size, l.caps = caps;
    l.dma = heap_caps_get_free_size(MALLOC_CAP_DMA), l.intl = heap_caps_get_free_size(MALLOC_CAP_INTERNAL);
    const char *t = xPortInIsrContext() ? "ISR" : pcTaskGetName(nullptr);
    for (size_t i = 0; t && t[i] && i + 1 < sizeof(l.task); ++i) l.task[i] = t[i];
#ifdef __XTENSA__
    esp_backtrace_frame_t fr;
    esp_backtrace_get_start(&fr.pc, &fr.sp, &fr.next_pc);
    for (int k = 0, j = 0; j < 4 && esp_backtrace_get_next_frame(&fr); ++k)
        if (k >= 3) l.pc[j++] = esp_cpu_process_stack_pc(fr.pc); // skip the hook frames
#endif
}

IRAM_ATTR void heapLowsHook(size_t size, uint32_t caps) {
    if (xTaskGetSchedulerState() == taskSCHEDULER_NOT_STARTED) return;
    if (!spi_flash_cache_enabled()) { // free sizes are flash code
        s_lowSkip = s_lowSkip + 1;
        return;
    }
    const uint32_t d = heap_caps_get_minimum_free_size(MALLOC_CAP_DMA),
                   in = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
    const bool big = size >= BIG_MIN, low = d < s_lowDma || in < s_lowInt;
    if (!big && !low) return;
    HeapLow l{};
    l.minDma = d, l.minInt = in;
    heapLowFill(l, size, caps);
    portENTER_CRITICAL_SAFE(&s_mux);
    if (big) s_big[s_bigN++ % N_BIG] = l;
    if (d < s_lowDma || in < s_lowInt) {
        if (d < s_lowDma) s_lowDma = d;
        if (in < s_lowInt) s_lowInt = in;
        s_lows[s_lowN++ % N_LOWS] = l;
    }
    portEXIT_CRITICAL_SAFE(&s_mux);
}

static void heapLowLine(const HeapLow &l) {
    UART_LOG("  %lu %lu %lu (%lu %lu) %lu 0x%lx %s 0x%08lx 0x%08lx 0x%08lx 0x%08lx", (unsigned long) l.ms,
             (unsigned long) l.minDma, (unsigned long) l.minInt, (unsigned long) l.dma, (unsigned long) l.intl,
             (unsigned long) l.size, (unsigned long) l.caps, l.task, (unsigned long) l.pc[0], (unsigned long) l.pc[1],
             (unsigned long) l.pc[2], (unsigned long) l.pc[3]);
}

void heapLowsPrint(bool reset) {
    static HeapLow c[N_LOWS], b[N_BIG]; // console task only; keeps them off its stack
    uint32_t n, skip, nb, rDma = 0, rInt = 0;
    portENTER_CRITICAL(&s_mux);
    n = s_lowN, skip = s_lowSkip, nb = s_bigN;
    memcpy(c, s_lows, sizeof c);
    memcpy(b, s_big, sizeof b);
    if (reset) s_lowN = s_lowSkip = s_bigN = 0;
    portEXIT_CRITICAL(&s_mux);
    if (reset) { // snapshot before printing, so the reply's own traffic lands in the next interval
        heap_caps_monitor_local_minimum_free_size_start(); // allocates once, asserts on failure
        rDma = heap_caps_get_minimum_free_size(MALLOC_CAP_DMA), rInt = heap_caps_get_minimum_free_size(MALLOC_CAP_INTERNAL);
        portENTER_CRITICAL(&s_mux);
        s_lowDma = rDma, s_lowInt = rInt;
        portEXIT_CRITICAL(&s_mux);
    }
    UART_LOG("heap lows: %lu since reset (last %u), %lu allocs unchecked (cache off): ms min-dma min-int (free dma int) size caps task bt",
             (unsigned long) n, N_LOWS, (unsigned long) skip);
    for (uint32_t i = n > N_LOWS ? n - N_LOWS : 0; i < n; ++i) heapLowLine(c[i % N_LOWS]);
    UART_LOG("heap bigs: %lu allocs >= %u B since reset (last %u)", (unsigned long) nb, BIG_MIN, N_BIG);
    for (uint32_t i = nb > N_BIG ? nb - N_BIG : 0; i < nb; ++i) heapLowLine(b[i % N_BIG]);
    if (reset) UART_LOG("heap lows: reset at dma %lu int %lu", (unsigned long) rDma, (unsigned long) rInt);
}
#endif

void heapDiagBegin() {
    heap_caps_register_failed_alloc_callback(onAllocFailed);
}

void heapDiagLf(uint32_t nowMs) {
    static uint32_t reported = 0;
    static LogLimiter failLog{5, 10000}, lowLog{1, 60000};

    if (const uint32_t n = s_failCount; n != reported && failLog.allow(nowMs)) {
        AllocFail f;
        portENTER_CRITICAL(&s_mux);
        f = s_fail;
        portEXIT_CRITICAL(&s_mux);
        ESP_LOGE("heap", "alloc failed (%lu new, %lu total): %lu B caps 0x%lx %s task %s free %lu, now free %u largest %u"
                 " bt 0x%08lx 0x%08lx 0x%08lx 0x%08lx 0x%08lx 0x%08lx",
                 (unsigned long) (n - reported), (unsigned long) n, (unsigned long) f.size, (unsigned long) f.caps,
                 f.fn ? f.fn : "?", f.task, (unsigned long) f.freeB, (unsigned) heap_caps_get_free_size(MALLOC_CAP_DEFAULT),
                 (unsigned) heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT),
                 (unsigned long) f.pc[0], (unsigned long) f.pc[1], (unsigned long) f.pc[2], (unsigned long) f.pc[3],
                 (unsigned long) f.pc[4], (unsigned long) f.pc[5]);
        reported = n;
    }

    const size_t freeB = heap_caps_get_free_size(MALLOC_CAP_DEFAULT);
    if (freeB < 8 * 1024 && lowLog.allow(nowMs))
        ESP_LOGW("heap", "low heap: free %u min %u largest %u", (unsigned) freeB,
                 (unsigned) heap_caps_get_minimum_free_size(MALLOC_CAP_DEFAULT),
                 (unsigned) heap_caps_get_largest_free_block(MALLOC_CAP_INTERNAL));
}

#if CONFIG_FUGU_PBUF_PROBE
#include <cstring>
#include <esp_attr.h>
#include <esp_memory_utils.h>
#include <lwip/pbuf.h>

// Filled once, right before lwIP aborts on a pbuf whose ref count is already 0; the core dump
// includes it (gdb: p/x g_pbufProbe). mem holds [p - 128, p + 256): TLSF header at p - 8, the
// struct pbuf at p, then its payload.
struct PbufProbe {
    uint32_t magic; // 'PBF0' once filled
    uint32_t p, caller, mem0, freeB, largest;
    int32_t heapOk; // heap_caps_check_integrity_all(); errors also go to the UART
    char task[configMAX_TASK_NAME_LEN];
    uint8_t mem[384];
};
COREDUMP_DRAM_ATTR PbufProbe g_pbufProbe;

static void __attribute__((noinline, cold)) pbufProbeStash(const struct pbuf *p, void *caller) {
    auto &s = g_pbufProbe;
    s.p = (uint32_t) p;
    s.caller = (uint32_t) caller;
    const char *t = pcTaskGetName(nullptr);
    strlcpy(s.task, t ? t : "?", sizeof(s.task));
    const auto *m = (const uint8_t *) p - 128;
    if (esp_ptr_in_dram(m) && esp_ptr_in_dram(m + sizeof(s.mem) - 1)) {
        memcpy(s.mem, m, sizeof(s.mem));
        s.mem0 = (uint32_t) m;
    }
    s.freeB = heap_caps_get_free_size(MALLOC_CAP_DEFAULT);
    s.largest = heap_caps_get_largest_free_block(MALLOC_CAP_DEFAULT);
    s.magic = 0x30464250; // set before the scan, which may itself abort on a broken heap
    s.heapOk = heap_caps_check_integrity_all(true);
}

extern "C" u8_t __real_pbuf_free(struct pbuf *p);

extern "C" u8_t __wrap_pbuf_free(struct pbuf *p) {
    if (__builtin_expect(p && !p->ref, 0)) pbufProbeStash(p, __builtin_return_address(0));
    return __real_pbuf_free(p);
}
#endif
