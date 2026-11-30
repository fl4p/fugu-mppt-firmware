// ESP_LOGx on the RT core while core 0 holds IDF's log level mutex: MAIN_SRC=../test/main_log_lock.cpp,
// run with test/rt_task_qemu.py <build dir> (QEMU) or on a bench board
#include <Arduino.h>
#include <esp_log.h>
#include <esp_private/log_lock.h>

#include "console/logging.h"
#include "util.h"

time_us loopWallClockUs_ = 0;
volatile uint32_t loopWallTicks_ = 0;
void systemRestart() { esp_restart(); }
void consoleFlush() {}

static int fails = 0;
static volatile int64_t s_dt;

static void rtLog(void *) {
    const int64_t t0 = esp_timer_get_time();
    ESP_LOGI("lltest", "from the RT core");
    s_dt = esp_timer_get_time() - t0;
    vTaskDelete(nullptr);
}

static void run(const char *name, bool hold, int64_t maxUs) {
    s_dt = -1;
    if (hold) esp_log_impl_lock();
    xTaskCreatePinnedToCore(rtLog, "rtLog", 4096, nullptr, 20, nullptr, RT_CORE);
    delay(50);
    if (hold) esp_log_impl_unlock();
    delay(20);
    const bool pass = s_dt >= 0 && s_dt <= maxUs;
    if (!pass) ++fails;
    printf("RTTEST %s %s: %lld us (max %lld)\n", pass ? "PASS" : "FAIL", name, s_dt, maxUs);
}

void setup() {
    printf("RTTEST begin\n");
    run("uncontended, line printed", false, 50000);
    run("log lock held by core 0", true, 2000);
    logLockPrint();
    printf("RTTEST done %d failures\n", fails);
}

void loop() { delay(1000); }
