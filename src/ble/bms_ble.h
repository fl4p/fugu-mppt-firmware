#pragma once

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

#include <cstdint>

#include "../util.h"

// BLE BMS client: a GATT connection to the BMS that bms.conf names (type, address). Its values feed the charger when
// charger.conf has bms_source=ble. Runs on the stack the ble service brought up.

#ifdef CONFIG_FUGU_WITH_BLE_BMS

bool bmsBleStart();                         // read bms.conf; false: not configured or no BLE stack
void bmsBleStop();                          // disconnect, end scans
void bmsBleTick(time_ms nowMs);             // connect, poll, deliver (network loop)
bool bmsBleOwnsConn(uint16_t connHandle);   // the BMS link: GAP listeners of the console ignore its events
bool bmsBleIsPeer(const uint8_t *addr);     // the BMS address (NimBLE order), connected or connecting
bool bmsBleLinked();                        // the BMS link is up
bool bmsBleBusy();                          // scanning or connecting: no other discovery may start
bool bmsBleFeeding();                       // running and the charger's BMS source
const char *bmsBleState();                  // short state for `svc list`
const char *bmsBleCommand(const char *sub, const char *arg); // `bms [status|scan [s]]`, nullptr or an error
void bmsBleScanReport(time_ms nowMs);       // print finished `bms scan` results (ble and bms service ticks)

#else

inline bool bmsBleOwnsConn(uint16_t) { return false; }
inline bool bmsBleIsPeer(const uint8_t *) { return false; }
inline bool bmsBleLinked() { return false; }
inline bool bmsBleBusy() { return false; }
inline bool bmsBleFeeding() { return false; }
inline void bmsBleStop() {}
inline void bmsBleScanReport(time_ms) {}

#endif
