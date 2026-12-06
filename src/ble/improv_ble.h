#pragma once

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif


// Improv Wi-Fi over BLE (improv-wifi.com/ble), a GATT service next to the NUS console.
// Credentials are accepted only while the device is offline: no network configured, or
// Wi-Fi down for wifi.conf::improv_offline_s. Online, the state reads "provisioned" and
// credentials are refused. A negative improv_offline_s disables Improv (no GATT service).
// Unless ble_security=none, "authorized" also needs the BLE pairing window open.

#include <cstddef>
#include <cstdint>

#include "../util.h"   // time_ms

class BLEServer;

#ifdef CONFIG_FUGU_WITH_IMPROV

// writeProps: the console RX write flags; the RPC characteristic takes the same security.
void improvCreateService(BLEServer *srv, uint32_t writeProps);
void improvTick(time_ms nowMs);          // network loop
size_t improvAdvPayload(uint8_t *ad);    // 31-byte Improv advert while offered, else 0
void improvRxReset();                    // drop a partial RPC and the last result (connect, disconnect)
bool improvProvisioning();               // a credentials connect is in progress

#else

inline void improvCreateService(BLEServer *, uint32_t) {}
inline void improvTick(time_ms) {}
inline size_t improvAdvPayload(uint8_t *) { return 0; }
inline void improvRxReset() {}
inline bool improvProvisioning() { return false; }

#endif
