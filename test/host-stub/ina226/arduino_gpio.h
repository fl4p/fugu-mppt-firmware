#pragma once
#include "Arduino.h"
#define INPUT_PULLUP 2
#define FALLING 2
inline int digitalPinToInterrupt(int p) { return p; }
inline void attachInterrupt(int, void (*)(), int) {}
inline void detachInterrupt(int) {}
inline void delayMicroseconds(uint32_t) {}
