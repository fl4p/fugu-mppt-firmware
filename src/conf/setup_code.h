#pragma once

#include <cstdint>

// Device setup code: six random digits in NVS ("storage"/setup_code). With create, a missing code is
// generated and stored (call with the radio on: without RF esp_random is only a PRNG). false: no
// code, an NVS error or a stored value above 999999. renew: replace the stored code (on a failed
// write the old one stays).
bool setupCode(uint32_t &code, bool create, bool renew = false);

// u32 in NVS "storage". nvsGetU32: 1 found, 0 absent, -1 error.
int nvsGetU32(const char *key, uint32_t &v);
bool nvsSetU32(const char *key, uint32_t v);
