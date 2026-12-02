#include "setup_code.h"

#include <esp_log.h>
#include <esp_random.h>
#include <nvs.h>

int nvsGetU32(const char *key, uint32_t &v) {
    nvs_handle_t h;
    esp_err_t e = nvs_open("storage", NVS_READONLY, &h);
    if (e == ESP_OK) {
        e = nvs_get_u32(h, key, &v);
        nvs_close(h);
    }
    return e == ESP_OK ? 1 : e == ESP_ERR_NVS_NOT_FOUND ? 0 : -1;
}

bool nvsSetU32(const char *key, uint32_t v) {
    nvs_handle_t h;
    if (nvs_open("storage", NVS_READWRITE, &h) != ESP_OK) return false;
    const bool ok = nvs_set_u32(h, key, v) == ESP_OK && nvs_commit(h) == ESP_OK;
    nvs_close(h);
    return ok;
}

bool setupCode(uint32_t &code, bool create, bool renew) {
    static uint32_t cached = UINT32_MAX;
    if (cached > 999999 || renew) {
        uint32_t v;
        const int r = renew ? 0 : nvsGetU32("setup_code", v);
        if (r < 0) {
            ESP_LOGE("setup", "setup code: NVS read failed");
            return false;
        }
        if (!r) {
            if (!create) return false;
            // 4294000000 = 4294e6 keeps the digits uniform; 123456 is the BLE stack's default passkey,
            // which it logs when used
            do v = esp_random(); while (v >= 4294000000u || v % 1000000 == 123456);
            v %= 1000000;
            if (!nvsSetU32("setup_code", v)) {
                ESP_LOGE("setup", "setup code: NVS write failed");
                return false;
            }
            ESP_LOGI("setup", "setup code generated");
        } else if (v > 999999) {
            ESP_LOGE("setup", "setup code in NVS invalid");
            return false;
        }
        cached = v;
    }
    code = cached;
    return true;
}
