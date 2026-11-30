#pragma once
// main.cpp globals and the entry points of its parts: setup.cpp, lf_tasks.cpp, net/net_loop.cpp,
// sys/boot_confirm.cpp, sys/idle_profile.cpp

#include <atomic>

#include "adc/sampling.h"
#include "converter/buck.h"
#include "control/mppt.h"
#include "conf/conf.h"
#include "viz/led.h"
#include "conf/key-value.h"
#include "app_state.h"

extern ADC_Sampler adcSampler;
extern VIinVout<const Sensor *> sensors;
extern SynchronousConverter converter;
extern MpptController mppt;
extern LedIndicator led;
extern KeyValueStorage nvs;

constexpr auto lfPeriod = 3000000ULL; // low-frequency work period, us
extern time_us timeLastSampler;       // last fresh Vout sample, 0 before the first
extern time_us lastTimeOutUs;
extern uint32_t lastNSamples;
extern std::atomic<bool> g_idleZero; // the running calibration is an idle re-zero

void loopRT(void *arg);
void systemRestart();
void stopAndBackoff(uint32_t secondsDelay, const char *who = "stopAndBackoff");

// setup.cpp
ConfFile loadConfSafe(const char *path, bool fatal = true, bool noWarnIfMissing = false);

// sys/boot_confirm.cpp
void bootWatchdogArm();
void bootWatchdogDisarm();
void lfMarkOtaValid();
bool flashWriteSafe();

// lf_tasks.cpp
void wireGuardLoad();
void loopLF(const time_us &nowUs, bool interim);

// sys/idle_profile.cpp
// board.conf idle_cpu_mhz, ble.conf idle_adv_ms, tele.conf idle_interval_ms
void idleProfileSetup(long mhz, long advMs, long teleMs);
void idleProfileTick(time_ms nowMs);
void idleZeroTick(time_ms nowMs);
bool idleProfileSuspended();
bool selftestMaintenance(); // work the daily `selftest bflow` must not interrupt

// net/net_loop.cpp
void networkLoopTick();
const char *wifiPsName(); // "-" unset, else the modem sleep level
