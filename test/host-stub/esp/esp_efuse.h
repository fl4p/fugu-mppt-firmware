#pragma once
#include <cstddef>
#include <cstring>
#include "esp_err.h"
typedef struct esp_efuse_desc_t esp_efuse_desc_t;
// Programmed factory MAC, as on silicon (sys/qemu.h keys on a blank one)
inline esp_err_t esp_efuse_read_field_blob(const esp_efuse_desc_t *[], void *dst, size_t bits) {
    memset(dst, 0x5a, bits / 8);
    return ESP_OK;
}
