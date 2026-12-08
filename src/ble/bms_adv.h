#pragma once

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

#include "../util.h"

// BMS data from authenticated BLE advertisements (bms_adv_frame.h), a fallback for the MQTT / Home Assistant feed:
// a passive scan runs while ble.conf has bms_adv_key; frames feed the charger only after that feed has been silent
// for TAKEOVER_S, and until it delivers again.

#ifdef CONFIG_FUGU_WITH_BMS_ADV

void bmsAdvInit();               // read ble.conf (from bleConsoleBegin)
void bmsAdvTick(time_ms nowMs);  // keep the scan running, apply a pending frame (BLE console loop)
void bmsAdvStop();               // cancel the scan
void bmsAdvStatus();             // print the state (`ble`)

#else

inline void bmsAdvInit() {}
inline void bmsAdvTick(time_ms) {}
inline void bmsAdvStop() {}
inline void bmsAdvStatus() {}

#endif
