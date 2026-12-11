#pragma once

#include <esp_efuse.h>
#include <esp_efuse_table.h>

// QEMU boots with a blank factory MAC (the efuse images the QEMU scripts write leave it unset). Every
// real chip has it programmed by Espressif, so this cannot trigger on silicon.
inline bool runningInQemu() {
    static int8_t q = -1;
    if (q < 0) {
        uint8_t mac[6] = {};
        // a failed read must not count as QEMU: callers skip hardware (incl. the MCU temperature sensor)
        q = esp_efuse_read_field_blob(ESP_EFUSE_MAC_FACTORY, mac, 48) == ESP_OK &&
            !(mac[0] | mac[1] | mac[2] | mac[3] | mac[4] | mac[5]);
    }
    return q;
}
