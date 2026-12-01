#include "boot_diag.h"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <esp_attr.h>
#include <esp_memory_utils.h>
#include <esp_timer.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <esp32-hal.h>

#include "console/logging.h"

#define BD_MAGIC 0xB0D1A602u

struct PanicRec {
    uint32_t magic, boot, upMs, pc;
    uint8_t core, pad[3];
    char task[2][12];
    char reason[48];
};

static RTC_NOINIT_ATTR PanicRec s_panic;
static RTC_NOINIT_ATTR uint32_t s_bootMagic, s_boot;

extern "C" char *g_panic_abort_details;

// Runs from arduino-esp32's esp_panic_handler wrapper, before ESP-IDF's handler; numbers first, text last.
static IRAM_ATTR void onPanic(arduino_panic_info_t *info, void *) {
    static DRAM_ATTR bool entered; // a nested panic keeps the first one's record
    if (entered) return;
    entered = true;
    auto &r = s_panic;
    r.magic = 0;
    r.boot = s_boot;
    r.upMs = (uint32_t) (esp_timer_get_time() / 1000);
    r.pc = (uint32_t) info->pc;
    r.core = (uint8_t) info->core;
    for (int c = 0; c < 2; ++c) {
        const char *n = pcTaskGetName(xTaskGetCurrentTaskHandleForCore(c));
        for (int i = 0; i < 11; ++i) r.task[c][i] = (n && esp_ptr_in_dram(n)) ? n[i] : 0;
        r.task[c][11] = 0;
    }
    r.reason[0] = 0;
    r.magic = BD_MAGIC;
    const char *d = g_panic_abort_details;
    if (!d || !esp_ptr_in_dram(d)) d = info->reason; // exception reason; for an abort without DRAM details, the break trap
    if (d) {
        int i = 0;
        for (; i < (int) sizeof(r.reason) - 1 && d[i]; ++i) r.reason[i] = d[i];
        r.reason[i] = 0;
    }
}

static struct {
    const char *label[12];
    uint16_t ms[12];
    uint8_t n;
    uint32_t lastMs;
} s_marks;

void bootDiagBegin() {
    if (s_bootMagic != BD_MAGIC) {
        s_bootMagic = BD_MAGIC;
        s_boot = 0;
        s_panic.magic = 0;
    }
    ++s_boot;
    set_arduino_panic_handler(onPanic, nullptr);
    s_marks.lastMs = (uint32_t) (esp_timer_get_time() / 1000);
}

void bootMark(const char *label) {
    const uint32_t now = (uint32_t) (esp_timer_get_time() / 1000);
    if (s_marks.n < 12) {
        s_marks.label[s_marks.n] = label;
        s_marks.ms[s_marks.n++] = (uint16_t) std::min<uint32_t>(now - s_marks.lastMs, 0xffff);
    }
    s_marks.lastMs = now;
}

void bootDiagPrint() {
    char b[200];
    int o = snprintf(b, sizeof(b), "setup ms (done at %lu):", (unsigned long) s_marks.lastMs);
    for (int i = 0; i < s_marks.n && o < (int) sizeof(b); ++i)
        o += snprintf(b + o, sizeof(b) - o, " %s %u", s_marks.label[i], (unsigned) s_marks.ms[i]);
    UART_LOG("%s", b);
    const auto &r = s_panic;
    if (r.magic != BD_MAGIC) {
        UART_LOG("prev fault: none since power-on");
        return;
    }
    // reworded so log watchers don't take this old record for a new fault
    const char *rs = r.reason[0] ? r.reason : "?", *tag = "";
    if (!strncmp(rs, "abort() was called ", 19)) rs += 19, tag = "abort ";
    else if (!strncmp(rs, "assert failed: ", 15)) rs += 15, tag = "assert ";
    UART_LOG("prev fault: %lu boot(s) ago at %lu.%03lu s, core %u pc 0x%08lx, tasks %.11s/%.11s: %s%.47s",
             (unsigned long) (s_boot - r.boot), (unsigned long) (r.upMs / 1000), (unsigned long) (r.upMs % 1000),
             (unsigned) r.core, (unsigned long) r.pc, r.task[0], r.task[1], tag, rs);
}
