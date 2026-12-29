#pragma once
#include <cstdint>
extern int64_t g_simUs;
inline void esp_rom_delay_us(uint32_t us) { g_simUs += us; }
