#pragma once

#include <cstdint>

// `ha find`: browses _home-assistant._tcp over mDNS for ms (nullptr) or returns why not. haFindTick() prints the
// result (ha_find_fmt.h) and the line's OK/ERR marker.
const char *haFindStart(uint32_t ms, const char *line);
void haFindTick(bool wifiOff);
void haFindCancel(); // silently
void haFindMdnsEnd(); // before mdns_free(): ends a running query with ERR, waits up to its timeout
