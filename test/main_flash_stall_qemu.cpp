// RT-loop stall during SPI flash erase/program, and a flash-resident call from an IRAM ISR while caches are off.
// Build + run: see test/flash_stall_qemu.py
#include <Arduino.h>
#include <esp_partition.h>
#include <esp_timer.h>
#include <driver/gptimer.h>
#include <esp_memory_utils.h>

#include "util.h"
#include "fugu_flash_chip.h"
#include "etc/flash_probe.h"

time_us loopWallClockUs_ = 0;
volatile uint32_t loopWallTicks_ = 0;
void systemRestart() { esp_restart(); }
void consoleFlush() {}

static TaskHandle_t rtTask_, waiter_;
static volatile bool rtRun_;
static volatile uint32_t rtMaxGap_, rtIters_;
static volatile uint32_t isrCount_, isrAcc_;
static volatile bool isrCallFlash_;
static volatile bool rtTouchDrom_;
static volatile uint32_t rtSink_;

// 4 KB of rodata in flash (DROM): 128 cache lines of 32 bytes
__attribute__((aligned(32))) static const uint32_t kDrom[1024] = {1, 2, 3, 4, 5, 6, 7, 8};

static void IRAM_ATTR rtLoop(void *) {
    for (;;) {
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        int64_t last = esp_timer_get_time();
        uint32_t mx = 0, n = 0;
        while (rtRun_) {
            if (rtTouchDrom_) rtSink_ += kDrom[(n * 8) & 1023]; // one new line per iteration, then hits
            const int64_t t = esp_timer_get_time();
            const uint32_t g = (uint32_t)(t - last);
            if (g > mx) mx = g;
            last = t;
            ++n;
        }
        rtMaxGap_ = mx;
        rtIters_ = n;
        xTaskNotifyGive(waiter_);
    }
}

// deliberately not IRAM_ATTR: lives in flash (IROM)
extern "C" __attribute__((noinline, noipa)) uint32_t flashResident(uint32_t x) { return x * 3 + 1; }

static bool IRAM_ATTR onAlarm(gptimer_handle_t, const gptimer_alarm_event_data_t *, void *) {
    ++isrCount_;
    if (isrCallFlash_) isrAcc_ += flashResident(isrCount_);
    return false;
}

static const esp_partition_t *part_;

static void measure(const char *name, void (*op)()) {
    waiter_ = xTaskGetCurrentTaskHandle();
    rtRun_ = true;
    xTaskNotifyGive(rtTask_);
    vTaskDelay(pdMS_TO_TICKS(20));
    const uint32_t isr0 = isrCount_;
    const int64_t t0 = esp_timer_get_time();
    op();
    const int64_t t1 = esp_timer_get_time();
    const uint32_t isr = isrCount_ - isr0;
    vTaskDelay(pdMS_TO_TICKS(20));
    rtRun_ = false;
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    printf("FSTALL %s op_us=%lld max_gap_us=%lu iters=%lu isr=%lu t0=%lld\n", name, (long long)(t1 - t0),
           (unsigned long)rtMaxGap_, (unsigned long)rtIters_, (unsigned long)isr, (long long)t0);
}

static void opNone() {}
static void opErase4k() { ESP_ERROR_CHECK(esp_partition_erase_range(part_, 0, 4096)); }
static void opErase64k() { ESP_ERROR_CHECK(esp_partition_erase_range(part_, 0x10000, 0x10000)); }
static void opWrite4k() {
    static uint8_t buf[4096];
    for (size_t i = 0; i < sizeof(buf); ++i) buf[i] = (uint8_t)i;
    ESP_ERROR_CHECK(esp_partition_write(part_, 0, buf, sizeof(buf)));
}

static void timerSetup(void *) {
    gptimer_handle_t t = nullptr;
    gptimer_config_t cfg = {};
    cfg.clk_src = GPTIMER_CLK_SRC_DEFAULT;
    cfg.direction = GPTIMER_COUNT_UP;
    cfg.resolution_hz = 1000000;
    ESP_ERROR_CHECK(gptimer_new_timer(&cfg, &t));
    gptimer_event_callbacks_t cbs = {};
    cbs.on_alarm = onAlarm;
    ESP_ERROR_CHECK(gptimer_register_event_callbacks(t, &cbs, nullptr));
    gptimer_alarm_config_t al = {};
    al.alarm_count = 500;
    al.flags.auto_reload_on_alarm = true;
    ESP_ERROR_CHECK(gptimer_set_alarm_action(t, &al));
    ESP_ERROR_CHECK(gptimer_enable(t));
    ESP_ERROR_CHECK(gptimer_start(t));
    xTaskNotifyGive((TaskHandle_t)waiter_);
    vTaskDelete(nullptr);
}

static void flashTask(void *) {
    part_ = esp_partition_find_first(ESP_PARTITION_TYPE_APP, ESP_PARTITION_SUBTYPE_APP_OTA_1, nullptr);
    if (!part_) {
        printf("FSTALL FAIL no ota_1 partition\n");
        vTaskDelete(nullptr);
    }
    printf("FSTALL begin part=0x%lx flashResident=%p in_irom=%d\n", (unsigned long)part_->address,
           (void *)flashResident, (int)esp_ptr_executable((void *)flashResident) && !esp_ptr_in_iram((void *)flashResident));
    if (fugu_flash_sus_built()) {
        // the firmware's boot self-test: manual 75h/7Ah suspend, then an auto-suspend erase under cache reads
        flashSuspendProbe();
        char buf[256];
        flashSusProbeFmt(buf, sizeof(buf));
        printf("FSTALL probe %s\n", buf);
        fugu_flash_sus_set(false);
    }
    xTaskCreatePinnedToCore(rtLoop, "rt", 4096, nullptr, configMAX_PRIORITIES - 2, &rtTask_, 1);
    measure("baseline", opNone);
    measure("erase4k", opErase4k);
    measure("write4k", opWrite4k);
    measure("erase64k", opErase64k);

    // IRAM ISR on core 1 keeps firing while the caches are off
    waiter_ = xTaskGetCurrentTaskHandle();
    xTaskCreatePinnedToCore(timerSetup, "tmr", 4096, nullptr, 5, nullptr, 1);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
    measure("erase4k-iram-isr", opErase4k);

    if (fugu_flash_sus_built()) {
        // caches stay on, the hardware suspends the erase for each cache miss
        fugu_flash_sus_set(true);
        printf("FSTALL sus on=%d\n", (int)fugu_flash_sus_on());
        measure("sus-erase4k", opErase4k);
        measure("sus-write4k", opWrite4k);
        measure("sus-erase64k", opErase64k);
        rtTouchDrom_ = true;
        measure("sus-erase4k-rt-drom", opErase4k);
        rtTouchDrom_ = false;
        isrCallFlash_ = true;
        measure("sus-erase4k-isr-calls-flash", opErase4k);
        isrCallFlash_ = false;
        fugu_flash_sus_set(false);
    }

    printf("FSTALL fault-test start\n");
    isrCallFlash_ = true;
    measure("erase4k-isr-calls-flash", opErase4k);
    printf("FSTALL fault-test survived acc=%lu\n", (unsigned long)isrAcc_);
    printf("FSTALL done\n");
    vTaskDelete(nullptr);
}

void setup() {
    xTaskCreatePinnedToCore(flashTask, "flash", 4096, nullptr, 5, nullptr, 0);
}

void loop() { delay(1000); }
