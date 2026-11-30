#pragma once
// host-test shim for src/console/logging.h (plot-test: -I test/host-stub/logshim) — just enough for plot.h to compile and run.
// printf_mux / UART_LOG are routed to stdout; ESP_LOG* comes from esp_log.h.

#include <atomic>
#include <cstdarg>
#include <cstdio>
#include <functional>

#include "esp_log.h"

inline void printf_mux(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(stdout, fmt, ap);
    va_end(ap);
}

inline void UART_LOG(const char *fmt, ...) {
    va_list ap;
    va_start(ap, fmt);
    std::vfprintf(stdout, fmt, ap);
    std::fputc('\n', stdout);
    va_end(ap);
}

inline void loggingEnableDefer() {}
inline void enable_esp_log_to_telnet() {}
inline void flush_async_uart_log() {}
inline void process_queued_tasks() {}
inline void enqueue_task(std::function<void(void)> &&) {}
typedef void (*RtDeferredFn)(void *ctx, float a, float b);
inline bool rt_defer(RtDeferredFn, void *, float = 0, float = 0) { return true; }

typedef void (*LogCallback)(const char *, unsigned short);
// registered sinks, for tests that emit a log line from another thread (g_stubLogCbs)
inline std::atomic<LogCallback> g_stubLogCbs[4] = {};
// like the firmware, a newly added sink gets the boot log replayed synchronously on the caller's task
inline const char *g_stubReplay = nullptr;
inline void addLogCallback(LogCallback cb, bool replay = true) {
    for (auto &c: g_stubLogCbs) if (c == cb) return;
    for (auto &c: g_stubLogCbs) {
        LogCallback none = nullptr;
        if (c.compare_exchange_strong(none, cb)) {
            if (replay && g_stubReplay) cb(g_stubReplay, (unsigned short) __builtin_strlen(g_stubReplay));
            return;
        }
    }
}
inline void removeLogCallback(LogCallback cb) {
    for (auto &c: g_stubLogCbs) {
        LogCallback x = cb;
        c.compare_exchange_strong(x, nullptr);
    }
}

class ESPTelnet;
inline void set_logging_telnet(ESPTelnet *) {}
