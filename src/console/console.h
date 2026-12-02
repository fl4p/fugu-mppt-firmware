#pragma once

#include <esp_log.h>          // ESP_LOGW (LOG_VALUE_* helpers below)
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>   // QueueHandle_t

#include "util.h"

void uartInit(int port_num);

void consoleInit();

int console_write_usb(const char *buf, unsigned int len);

void loopUart(time_ms nowMs);

// One line buffer per input stream, so bytes from one console never land in another's command.
struct ConsoleLine {
    static constexpr uint8_t bufSiz = 128;
    char buf[bufSiz];
    uint8_t pos;
    time_ms lastMs;
};

// ro: see handleCommand. self: the log sink that writes to this connection (skipped when mirroring the result)
void loopConsole(ConsoleLine &ln, int read(char *buf, size_t len), int write(const char *buf, size_t len),
                 time_ms nowMs, const char *ro, void self(const char *s, uint16_t len));

// Installed by a transport whose output is buffered and drained asynchronously from its own loop
// (BLE), so a long-running blocking command (e.g. an OTA download) can push pending output mid-run
// instead of stalling until it returns. Null for synchronous transports (UART/USB). consoleFlush()
// is the no-arg entry point such commands call.
extern void (*consoleFlushHook)();
void consoleFlush();

// Free bytes of a buffered console output that drops what does not fit (BLE log share, TLS), set by that
// transport; SIZE_MAX while it has no client.
extern size_t (*consoleRoomHook[2])();
// True when `need` bytes (plus a reserve for other log lines) fit every buffered console output, or after 10 s
// without (a stalled client). since: the caller's wait start, 0 while not waiting.
bool consolePace(size_t need, int64_t &since);

// Deferred multi-line output: prints lines i..n-1 by line(i), up to 4 per call while consolePace() lets it. True
// once all are out and room for a tail (summary, OK marker) of 2 lineMax is free.
template<class F>
bool consolePrintPaced(uint8_t &i, uint8_t n, size_t lineMax, int64_t &since, F line) {
    for (uint8_t k = 0; k < 4 && i < n; ++k, ++i) {
        if (!consolePace(lineMax, since)) return false;
        line(i);
    }
    return i == n && consolePace(2 * lineMax, since);
}

// Write to the UART/USB console while a command from it runs, else null. Output through it bypasses
// the log and its mirrors (telnet, MQTT, BLE).
extern int (*consoleLocalWrite)(const char *buf, size_t len);

// Queue one command line for handleCommand() on loopNetwork_task (process_queued_tasks), not inline in
// the transport's receive callback: a teardown command would destroy the transport under itself.
void consoleDispatchAsync(const char *line, size_t len, const char *ro);

extern time_us lastTimeOutUs;



static constexpr int UART_BUF_SIZE = 1024;
extern QueueHandle_t uart_queue;



inline void LOG_VALUE_IGNORED(const char * tag, const char *name, size_t len, const char *str) {
    ESP_LOGW(tag, "%s ignored, invalid value '%.*s'",  name, len, str);
}

inline void LOG_VALUE_NOT_FINITE(const char * tag, const char *name, const char *group) {
    ESP_LOGW(tag, "%s in %s is not finite",  name, group);
}

