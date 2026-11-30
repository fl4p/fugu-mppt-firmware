// Boot watchdog over setup() and the deferred confirm of a PENDING_VERIFY OTA image
#include "sdkconfig.h"
#include "console/logging.h"

#include <Arduino.h>
#include <esp_timer.h>
#include <esp_ota_ops.h>
#ifdef CONFIG_BOOTGUARD_ENABLE
#include "bootguard.h"
#endif
#include <fugu_flash_chip.h>

#include "app_main.h"
#include "util.h"


// A freshly-OTA'd image boots as ESP_OTA_IMG_PENDING_VERIFY (CONFIG_BOOTLOADER_APP_ROLLBACK_ENABLE).
// setup() is otherwise unguarded — loopRT (and its WDT coupling) only exists after setup() returns,
// and the TWDT watches idle, which a yielding hang keeps feeding — so a one-shot esp_timer covers the
// whole setup() window: if setup() never finishes, reboot, and the bootloader reverts to the previous
// slot since this image was never confirmed.
static constexpr int BOOT_WATCHDOG_TIMEOUT_S = 30;
static constexpr uint32_t OTA_VALIDATE_UPTIME_MS = 20000;
static constexpr uint32_t OTA_CONFIRM_DEADLINE_MS = 2 * 3600 * 1000;

// A flash erase/program now won't stall the RT loop at power: auto-suspend passed its boot self-test,
// or the converter is off or near idle.
bool flashWriteSafe() {
    return fugu_flash_sus_on() || converter.disabled() || std::fabs(mppt.meter.rtPower.load(std::memory_order_relaxed)) < 5.f;
}
static esp_timer_handle_t s_bootWdt = nullptr;

static void bootWatchdogFire(void *) {
    ESP_LOGE("main", "boot watchdog: setup() didn't finish in %ds — restarting (rollback if unconfirmed)",
             BOOT_WATCHDOG_TIMEOUT_S);
    esp_restart();
}

void bootWatchdogArm() {
    const esp_timer_create_args_t args = {
        .callback = bootWatchdogFire,
        .arg = nullptr,
        .dispatch_method = ESP_TIMER_TASK,
        .name = "bootWdt",
        .skip_unhandled_events = false,
    };
    if (esp_timer_create(&args, &s_bootWdt) == ESP_OK)
        esp_timer_start_once(s_bootWdt, (uint64_t) BOOT_WATCHDOG_TIMEOUT_S * 1000000ULL);
    else
        ESP_LOGE("main", "failed to arm boot watchdog");
}

void bootWatchdogDisarm() {
    if (!s_bootWdt) return;
    esp_timer_stop(s_bootWdt);
    esp_timer_delete(s_bootWdt);
    s_bootWdt = nullptr;
}

// Keep the rollback net armed until WE say so.
//
// Arduino's initArduino() otherwise confirms a PENDING_VERIFY image itself
// (managed_components/espressif__arduino-esp32/cores/esp32/esp32-hal-misc.c:312) whenever
// CONFIG_APP_ROLLBACK_ENABLE=y: the weak verifyRollbackLater() returns false and the weak
// verifyOta() returns true unconditionally, so the image is marked valid before setup() runs —
// before the boot watchdog is even armed — and lfMarkOtaValid() below then always finds a
// non-pending state and skips. Measured on flu 2026-09-08: a fresh BLE OTA reported
// `rollback=VALID` at 8 s uptime, well inside the 20 s gate. That is the safety net silently
// absent, so a bad image boot-loops instead of reverting.
//
// Overriding the hook defers the decision to lfMarkOtaValid(), which confirms only once the RT
// loop is proven healthy. C linkage: the weak symbol comes from a C translation unit.
#ifdef CONFIG_APP_ROLLBACK_ENABLE
extern "C" bool verifyRollbackLater() { return true; }
#endif

// Confirm a PENDING_VERIFY image once the RT loop is proven alive (sampling). Runs from loopLF on
// core 0 (one-shot otadata flash write). Non-pending state (normal flash) → cheap skip. Until this
// runs, a reset reverts to the previous slot — that's the rollback safety net.
void lfMarkOtaValid() {
    static bool done = false, healthy = false, deferred = false;
    if (done || millis() < OTA_VALIDATE_UPTIME_MS) return;
    if (!timeLastSampler || (wallClockUs() - timeLastSampler) > 1000000ULL) return; // RT sampler alive?
    if (!healthy) {
        healthy = true;
#ifdef CONFIG_BOOTGUARD_ENABLE
        bootguard_mark_healthy();
#endif
    }
    if (!deferred) {
        esp_ota_img_states_t st;
        if (esp_ota_get_state_partition(esp_ota_get_running_partition(), &st) != ESP_OK ||
            st != ESP_OTA_IMG_PENDING_VERIFY) {
            done = true;
            return;
        }
    }
    // without flash auto-suspend the otadata erase stalls the RT loop ~60 ms: wait for low power
    if (!flashWriteSafe()) {
        if (millis() < OTA_CONFIRM_DEADLINE_MS) {
            if (!deferred) ESP_LOGW("main", "OTA confirm deferred until output < 5 W (a reset now rolls back)");
            deferred = true;
            return;
        }
        ESP_LOGW("main", "OTA confirm deadline, writing at power");
    }

    done = true;
    if (esp_ota_mark_app_valid_cancel_rollback() == ESP_OK)
        ESP_LOGI("main", "OTA image confirmed valid (rollback cancelled)");
    else
        ESP_LOGE("main", "failed to confirm OTA image valid");
}
