#pragma once

class String; // Arduino String (handleCommand); forward-declared to avoid pulling <Arduino.h>

// Console command layer. setupCli() builds the SimpleCLI command table once at boot;
// handleCommand() parses one whole input line (from UART/USB/telnet/BLE/MQTT — same string
// protocol) through it and returns false on a parse error or handler-rejected input, true
// otherwise. ro (the reason, e.g. "telnet.conf trusted=0") marks an untrusted console: a line runs only if
// every command in it is read-only (kRoCmds), else false.
// See website/docs/reference/console.md.
void setupCli();
bool handleCommand(const String &inp, const char *ro = nullptr);
// The last handleCommand() line ends later: its handler prints the OK/ERR marker itself (logCmdResult).
bool cmdDeferred();

// Runs the charger/limits loaders on the given files (nullptr or absent file = skip; an empty file
// is checked), logs loader errors and unknown keys. false if a loader rejected its file.
bool confCheck(const char *chargerPath, const char *limitsPath, const char *mqttPath = nullptr);

#if CONFIG_ESP_COREDUMP_ENABLE_TO_FLASH
// Stamp a wall-clock estimate of the crash time on the first synced boot after a new dump appears.
// Idempotent; safe to call every low-frequency tick. No-op once stamped or when no dump exists.
void coredumpStampIfNew();
#endif
