---
title: Real-time latency
sidebar_position: 4
description: "The converter control loop must respond to a load transient fast enough to keep output overshoot small."
---

# Real-time latency

*Original hand-written note: [doc/dev-notes/Real-Time Latency.md](https://github.com/fl4p/fugu-mppt-firmware/blob/main/doc/dev-notes/Real-Time%20Latency.md).*

The converter control loop must respond to a load transient fast enough to keep output overshoot small. Latency here
is the time from an input change to the PWM response. For protection, only the worst case counts, not the mean.

With networking enabled, the ESP32 runs code that can block for milliseconds. The firmware therefore splits the work
across the two cores: the real-time (RT) loop owns core 1, and everything else runs on core 0.

## Latency budget and watchdogs

`loopRT` (`src/main.cpp`) runs once per ADC sample: sampling, protection, the PD controllers, MPPT, and the PWM update (see
[Control loop](../../internals/control-loop.md)).
Three supervisors on the same task detect a loop that falls behind:

| Supervisor | Trips when | Action |
|---|---|---|
| Loop-rate watchdog (`lfWatchdog`) | Vout samples per second stay below half the nominal Vout sample rate for 3 consecutive ~3 s windows while the converter is enabled (not in manual PWM, not within 2 s after a calibration) | `Loop latency high (…), shutdown!`, `stopAndBackoff(4)` |
| ADC stall watchdog (`AdcStallGuard`) | The ADC reports an error; no fresh sample arrived for 200 ms outside calibration; no sample at all 20 s after `adcSampler.begin()` outside calibration; or `calibrationStuckRt()`: a calibration without progress: no sample of a sensor still calibrating for 20 sample periods (at least 1 s), or a calibration running longer than twice its expected time, even while samples arrive (from the slowest sensor's sample rate, 10 s to 120 s; a halt of the sampler does not count) | `converter.disable()` first, since the reset and the log can block (INA226 reset, log mutex); then `resetPeripherals()` at most every 300 ms (every 5 s before the first sample, unless the ADC reports an error), plus a new calibration when one is stuck; `ADC stall <n> ms, shutdown` and `stopAndBackoff(16)` if the stall persists > 800 ms, repeated only once that 16 s start hold has ended; system restart after 60 s of stall |
| No-sample check | No sample at all 20 s after `adcSampler.begin()` | `Never got a sample! Please check ADC` at most every 5 s, converter disabled. The loop does not block, so a calibration still in progress gets every sample |

The threshold is derived at boot from the ADC settings: the configured per-channel rate of the Vout ADC, scaled by
Vout's share of the polling order. An INA226 contributes its nominal rate from the conversion time, not a measured one,
so a slow chip cannot lower its own threshold. The boot log and `rt-stats` report the value (`loop-rate watchdog <n> Hz`).

The per-sample OV/OC cutouts in `mppt.protect` are independent of these supervisors and run on every sample that
arrives.

The status line reports `lag=` in µs: the longest interval between two loop iterations while the converter was enabled,
since the last `reset-lag` or automatic re-sweep (periodic, power-doubled, or retry). The `lag` telemetry field carries
the same value.

## RT loop structure

The loop blocks on a task notification given by the ADC interrupt, which also lets the idle task run while the ADC
converts. It never sleeps voluntarily. The following code shows the structure in simplified form:

```cpp
void adcAlertIsr() {
    vTaskNotifyGiveFromISR(rtTask, &woken);
}

void loopRT() {
    while (true) {
        if (ulTaskNotifyTake(pdTRUE, pdMS_TO_TICKS(1))) { // clear-on-exit
            adcRead();
            protect();
            updateControl();
            pwmWrite();
        }
    }
}

void setup() {
    xTaskCreatePinnedToCore(loopRT, "loopRt", 6144, nullptr, RT_PRIO, nullptr, RT_CORE); // RT_PRIO = 20
    // Arduino loop() = network loop, core 0
}
```

The loop follows these design rules:

- The loop waits on task notifications, not semaphores. `TaskNotification` (`src/rt/rt.h`) wraps them. FreeRTOS
  documents them as faster than a binary semaphore.
- The notification clears on exit. `wait()` calls `ulTaskNotifyTake(pdTRUE, …)` and treats any non-zero count as one
  wake-up, so `read()` drains everything that accumulated. A decrement-by-one variant that returns true only for a
  count of exactly one starves `read()` whenever notifications pile up. This happens, for example, during the 1 s
  start-up delay that `CONFIG_FREERTOS_GENERATE_RUN_TIME_STATS` adds before the loop starts.
- Blocking on the ADC is the only wait. The RT path has no `yield()` or `vTaskDelay()`.
- The 1 ms wait timeout is one tick. It applies to the [internal ADC](../../guide/hardware/internal-adc.md). The INA226 backend derives its timeout from the
  conversion time. `CONFIG_FREERTOS_HZ=1000` sets the shortest time a task can wait. Raising it to 10 kHz costs a lot
  of scheduler overhead, so 2 kHz would be the next step to evaluate.
- `loopRT` runs at priority 20. It sits above the lwIP TCP/IP task (18) but below the Wi-Fi and Bluetooth controller
  tasks (23), which are pinned to core 0.

## Core layout and affinity

`RT_CORE` is `1` and `NON_RT_CORE` is `0` (`src/util.h`). The Arduino `loop()` on core 0 runs `loopNetwork_task`
(console, Wi-Fi, telemetry, MQTT, `loopLF`) and asserts that it runs on core 0. Arduino's `loop()` is not suitable
for RT work because the runtime does UART work between calls.

`sdkconfig.defaults` pins every Arduino and network task to core 0:

```ini
CONFIG_ARDUINO_RUNNING_CORE=0
CONFIG_ARDUINO_RUN_CORE0=y
CONFIG_ARDUINO_EVENT_RUNNING_CORE=0
CONFIG_ARDUINO_EVENT_RUN_CORE0=y
CONFIG_ARDUINO_SERIAL_EVENT_TASK_RUNNING_CORE=0
CONFIG_ARDUINO_SERIAL_EVENT_RUN_CORE0=y
CONFIG_ARDUINO_UDP_RUNNING_CORE=0
CONFIG_ARDUINO_UDP_RUN_CORE0=y

CONFIG_MQTT_TASK_CORE_SELECTION_ENABLED=y
CONFIG_MQTT_USE_CORE_0=y

CONFIG_LWIP_TCPIP_TASK_AFFINITY_CPU0=y
CONFIG_LWIP_TCPIP_TASK_AFFINITY=0x0
CONFIG_MDNS_TASK_AFFINITY_CPU0=y
CONFIG_MDNS_TASK_AFFINITY=0x0
CONFIG_PTHREAD_DEFAULT_CORE_NO_AFFINITY=0x0

CONFIG_ESP_TIMER_ISR_AFFINITY_CPU0=y
CONFIG_ESP_TIMER_TASK_AFFINITY_CPU0=y
```

With BLE enabled, `sdkconfig.d/ble` adds `CONFIG_BT_CTRL_PINNED_TO_CORE_0=y` and `CONFIG_BT_NIMBLE_PINNED_TO_CORE_0=y`.
The Wi-Fi task stays on its IDF default, core 0.

`src/rt/rt_core_check.h` turns placement drift into a build error: Arduino runtime, main task, esp_timer task and ISR,
lwIP, mDNS, default pthread core, NimBLE host, Wi-Fi, and MQTT tasks must all be off `RT_CORE`. A FreeRTOS timer
service task pinned to `RT_CORE` produces a build warning.

### Why core 1

The two ESP32-S3 cores are symmetric, so the choice of core only affects isolation. The tasks that produce
non-RT load (Wi-Fi, lwIP, MQTT, console, services, NVS/littlefs/OTA writers) run on core 0, and with the RT loop on
core 1 their CPU time never preempts it. Flash writes are the exception. See
[Flash-cache-disable windows](#flash-cache-disable-windows).

Moving the RT loop to core 0 would mean flipping every `_CORE0`/`_CPU0`/`_PINNED_TO_CORE_0` setting above to its core-1
counterpart and changing the core-0 assert in `loopNetwork_task`, for no gain.

## Interrupts

### esp_timer ISR

IDF defaults the esp_timer ISR to core 0, and the firmware keeps it there (`CONFIG_ESP_TIMER_ISR_AFFINITY_CPU0=y`). No
code in the firmware uses `ESP_TIMER_ISR` dispatch. IDF's own esp_timer users (Wi-Fi, MQTT, NimBLE, FreeRTOS timers)
dispatch to the esp_timer task on core 0. An ISR on the RT core would only add periodic preemption to the ADC/MPPT/PWM
path. Move it to core 1 only if a future safety callback must run in ISR context on the RT core, and update the check
in `rt_core_check.h` with it.

### GPIO alert ISR (INA226, ADS1x15)

The INA226 and ADS1x15 backends attach a falling-edge interrupt on the ALERT pin whose handler notifies the RT task.
On core 0 that notify is cross-core and has to raise a scheduler interrupt on core 1, which adds latency and jitter to
the wake-up the RT loop blocks on. The handler belongs on `RT_CORE`.

The GPIO ISR is one shared service, not a per-pin interrupt. arduino-esp32's `attachInterrupt()` installs it lazily on
first use, on the calling core, and the first call comes from `setupSensors()` in `setup()` on core 0. The firmware
therefore installs the service on `RT_CORE` before any `attachInterrupt()` (`pinGpioIsrToRtCore()`, gated by
`PIN_GPIO_ISR_TO_RT_CORE`, default `1`). The later lazy install is a no-op.

Two constraints apply to that install:

- Use a pinned task, not `esp_ipc_call_blocking()`. `gpio_install_isr_service()` performs its own
  `esp_ipc_call_blocking()` to allocate the interrupt on the calling core. Called from inside an IPC callback on
  `RT_CORE`, the core's single IPC worker waits on itself and `setup()` deadlocks permanently, before `loopRT` or any
  network service exists. The firmware runs the install in a short-lived task pinned to `RT_CORE` that notifies
  `setup()` when done.
- Install with flags `0` unless the dispatcher is in IRAM. `attachInterrupt()` registers arduino-esp32's
  `__onPinInterrupt` dispatcher, which lives in flash by default. An IRAM service keeps firing while the flash cache is
  disabled and then jumps into that dispatcher, which panics with `Cache disabled but cached memory region accessed`. A
  mock-ADC configuration never attaches the interrupt and cannot reproduce this. With flags `0` the alert is masked for
  the cache-off window. The core affinity comes from the installing task, not from the flag.

`CONFIG_FUGU_GPIO_ISR_IRAM` (ESP32-S3 only, default off) installs the service with `ESP_INTR_FLAG_IRAM`, so the alerts
and the `ina226_ov` gate trip keep running during a cache-off flash write. It takes effect only where
`main/rt_iram_extra.lf` places `__onPinInterrupt` in IRAM, so not with `FUGU_RT_FLASH=1`. It has not yet been tested on
the cache-off path.

A late or missed alert starves the sampler, and the loop-rate watchdog then shuts the converter down. That shutdown is
correct. The starvation is the fault to fix.

### IRAM requirements

Two IRAM requirements apply to interrupt handlers:

- The continuous-ADC conversion-done callback and everything it calls are `IRAM_ATTR`
  (`s_conv_done_cb`, `ADC_ESP32_Cont::convDoneCallback`, `TaskNotification::notifyFromIsr`), and
  `CONFIG_ADC_CONTINUOUS_ISR_IRAM_SAFE=y` is required. `adc_esp32_cont.cpp` fails the build without it. This ISR keeps
  running during flash operations.
- Anything reached from an IRAM-safe ISR must be in IRAM or DRAM. An ISR that calls into flash code must not be
  installed as IRAM-safe.

## What stalls the RT core

Core pinning isolates the RT loop from core 0's CPU time. It does not isolate it from shared resources: the flash
cache, kernel spinlocks, and the heap lock.

### Flash-cache-disable windows

Without flash auto-suspend, a littlefs read or write, an NVS commit, an OTA write, or an erase disables the SPI-flash
cache for its duration, and IDF parks the other core in IRAM while the operation runs. Only IRAM-safe interrupts keep
running on core 1, which here is the continuous-ADC DMA ISR. The rest of the RT loop, including protection, stops. The
INA226 alert ISR is masked (flags `0`, see above), so every such flash operation freezes the INA226 sampler for the
operation's duration. This is the behaviour on the classic ESP32, and on the ESP32-S3 while auto-suspend is not active.

On the ESP32-S3 the firmware keeps the caches on during flash writes with two measures:

- Flash auto-suspend (`CONFIG_SPI_FLASH_AUTO_SUSPEND` in `sdkconfig.defaults.esp32s3`): the flash chip suspends an
  erase or program when the cache needs to read. The chip driver in `components/fugu_flash_chip` still disables the
  caches until a boot self-test (`src/sys/flash_probe.cpp`) has verified suspend and resume on the fitted chip. A chip
  that fails the test stays in cache-off mode. The test suspends an erase by command, then runs a sector erase and 16
  page programs with the caches on while the other core reads flash, and checks the read data, the read stalls and
  the written data.
- RT path in IRAM: `main/rt_iram.lf` and `main/rt_iram_extra.lf` place the RT-loop functions, including the INA226
  register reads and the I2C master transaction, in IRAM. They were generated from [rtprof](profiling.md#rtprof)
  profiles. Building with the environment variable `FUGU_RT_FLASH=1` leaves the RT path in flash.

Code or data that still lives in flash costs a slow cache miss while an erase is suspended (about 260 µs, see
[Kernel critical sections from core 0](#kernel-critical-sections-from-core-0)).

The virtual-converter simulation (`CONFIG_FUGU_WITH_VCONV`) is not in the IRAM set. In a simulated-converter build,
about one configuration write in five stalled the loop for 14–42 ms, while 2–3 ms was typical. With the simulation
and the libm functions it calls placed in IRAM for a test, 75 writes stayed at or below 2.5 ms. Flash lag measured on
a simulated-converter build therefore does not carry over to a real converter.
[`rtprof flash`](profiling.md#rtprof) shows which code runs during flash operations.

`bootinfo` reports the state in its `flash-suspend:` line: the self-test result, `auto:` with the erase phase and
`prog=` with the page-program phase (result, duration, worst read stall), `-> active` or `-> caches-off`, and
`lag flash/other <a>/<b>us (<task> at <s>s[, running])`, the worst loop gap that overlapped a flash operation and the
worst one otherwise. The bracket names the task that started the flash operation behind the first gap, the uptime
at which it occurred, and whether that operation was still running when the loop resumed. `reset-lag` clears both
gaps. The line ends with `isr core adc/alert <a>/<b>`, the core on which the continuous-ADC callback and the INA226
alert handler last ran (`255` = not yet). A soft reset of the same firmware within an hour of the test reuses its result
and marks it `(cached)`.

A panic or watchdog reset while auto-suspend was active marks the result `error(crash)`. The firmware then stays in
cache-off mode until a power-on, a USB or external reset, a new firmware image or the console command `flash-retest`,
each of which runs the test again. The
tag records that suspend was active at the reset, not that it caused it. `crash erase` and `crash write` (see the
[console reference](../../reference/console.md)) panic during a flash erase or page program to check that the core
dump is still written in that state.

In this firmware, flash operations come from console `get-config` and `set-config`, coulomb-counter and statistics
persistence (`/littlefs/stats`), configuration saves, NVS, and OTA.

Keep flash operations off the hot path: persist at a low cadence and avoid scripts that poll `get-config`. Protection
that must survive a flash operation belongs in hardware. See
[Off-loading protection to hardware](#off-loading-protection-to-hardware).

### Kernel critical sections from core 0

All FreeRTOS kernel data is guarded by one spinlock, `xKernelLock`. Taking it masks interrupts on the calling
core, and the other core spins on it in every kernel call: the conversion-done callback and the INA226 alert
handler in `vTaskNotifyGiveFromISR()`, the RT task in `ulTaskNotifyTake()`, and the core-1 tick. A core-0
critical section of length *S* therefore delays the next RT iteration by up to *S*.

`uxTaskGetSystemState()` holds that lock while it fills a record for every task, including the stack high-water
mark, which it counts byte by byte over each task's untouched stack. That scan costs about 6–7 cycles per byte
(about 40 ns at 160 MHz) and dominates: with about 17 tasks it held the lock for about 2 ms, and the loop gap
rose from one sample period to 2.6 ms. On the ESP32-S3 the kernel is in IRAM (`CONFIG_FREERTOS_IN_IRAM` in `sdkconfig.defaults.esp32s3`), so a flash operation
does not lengthen it; the time is the scan itself.

`tasks` and `rt-stats` therefore do not call it. They walk the task lists themselves under the kernel lock
(`prvTakeKernelLock()`), in chunks: a chunk restarts at a list index from that list's head, copies at most two
tasks not seen yet with `vTaskGetInfo(…, pdFALSE, …)` (no stack scan), and releases the lock at that count or at
the end of the list. No list pointer is kept across a release, so a task created or deleted between chunks can
only be missed or seen twice; the commands deduplicate, repeat the walk, and print `(n of m tasks listed)` if
tasks are still missing. They sleep at least 1 ms between chunks, so one control-loop iteration waits for at
most one chunk.

The walk reads a small table in flash (`xTaskGetNext()` keeps its list of non-ready lists in `.rodata`). A cache
miss there costs about 1 µs, but about 260 µs while a flash erase is suspended. A chunk therefore checks under
the lock that no flash operation is in progress and otherwise retries later; no new operation can start while
the lock is held.

The stack high-water mark in `tasks` is counted outside the lock, over the stack bounds copied in the chunk.
`uxTaskGetStackHighWaterMark()` is not used, because it dereferences the task handle, which may already be
stale.

Do not add calls that hold the kernel lock for long on core 0: `uxTaskGetSystemState()`, `vTaskList()` and
`vTaskGetRunTimeStats()` all scan every stack under it.

### Heap-lock contention

Both cores share one global heap lock. A heap operation on core 1 waits whenever core 0 holds that lock for a long
time, for example during the large Wi-Fi, lwIP and MQTT-TLS allocations at boot, or while console output is formatted
and mirrored.

Earlier firmware allocated one heap buffer per deferred log line on core 1 (`new (std::nothrow) char[201]`). That
design showed two stalls:

- During boot, a one-shot spike in the `adc.update.handleSensorCalib` rtcount label (max 9 ms at an early `maxNum`,
  mean about 1 µs). The first sensor calibration completes with two or three back-to-back `ESP_LOGI` calls
  (`src/adc/sampling.h`), each a contended allocation.
- On every console command, which logs `received serial command`, prints its response and an `OK:` marker through the
  console mux. This stalled the RT loop below the watchdog floor for a whole window even for commands that touch
  neither flash nor hardware (`hostname`, `ip`, `uptime`), so a discovery or health poller sending those commands shut
  the converter down on every poll.

Deferred logging now uses a fixed ring and never allocates (see [Logging](logging.md#rt-log-ring)).
`CONFIG_FUGU_RT_ALLOC_COUNT` (default on for the ESP32-S3) counts the heap operations of the RT task through heap
hooks. `rt-stats` and `bootinfo` print them as `rt-alloc: <n> allocs, <m> frees by loopRt …`; in steady state the count
must not grow. `CONFIG_FUGU_RT_ALLOC_TRACE` also records backtraces of the first 8 distinct allocation and free sites.

The loop-rate watchdog requires three consecutive starved windows before it backs off, so a single core-0 stall cannot
trip it.

Avoid logging from the RT loop in steady state, and avoid polling a converter's console.

### Log level lock

With per-tag log levels (`CONFIG_LOG_TAG_LEVEL_IMPL_CACHE_AND_LINKED_LIST`, log version 1), every `ESP_LOGx` call that
passes the compile-time level looks up its tag's runtime level under one mutex shared by all tasks
(`esp_log_level_get_timeout()`). It does so before the level filter, so a call whose line is then dropped also takes
the mutex. A caller waits for up to 10 ms (`MAX_MUTEX_WAIT_MS` in ESP-IDF's `log_lock.c`) and then drops the line.

On the RT core the firmware only tries the mutex: if a core-0 task holds it, the line is dropped at once instead of
stalling the loop. Link-time wrappers of `esp_log_impl_lock_timeout()` and `xQueueSemaphoreTake()`
(`src/console/logging.cpp`) set the timeout to zero for that call on core 1. `test/main_log_lock.cpp` checks this under QEMU
with `test/rt_task_qemu.py`: with core 0 holding the mutex, the core-1 call returns in about 0.2 ms, against 10.8 ms
without the wrappers.

`bootinfo` prints the RT-core takes of this mutex since boot:

```
log-lock rt: waits=<n> (flash <m>) dropped=<d> max=<us>us at <s>s[ flash]
```

`waits` counts takes of 50 µs or more, `flash <m>` those that overlapped a flash operation, `dropped` the lines lost
because core 0 held the mutex. `max` is the longest take, with the uptime and whether a flash operation overlapped
it.

`etc/rt_callgraph.py rt <elf> --iram-only --sites` lists the `ESP_LOGx` call sites the RT loop can reach (see
[Static call graph](profiling.md#static-call-graph)).

### Logging on small-stack system tasks

Logging from a small-stack system task can hang a device in `setup()`, where only a serial reflash recovers it. The RT core keeps running.

The boot-log backlog and remote log sinks are described in [Logging](logging.md). They route `ESP_LOGx` output
through `vprintf_mux`, including output from system tasks.

`vprintf_mux` formats into a 300-byte stack buffer and calls the sink callbacks. On the IDF Wi-Fi task, whose stack is
3072 bytes (set inside ESP-IDF; there is no `CONFIG_ESP_WIFI_TASK_STACK_SIZE`), a connect or reconnect burst through that path
overflows the stack (`***ERROR*** A stack overflow in task wifi has been detected`) and the device reboot-loops
before any network service starts. A board that never associates with
a real access point does not reproduce it. The firmware guards against it in three places:

- `vprintf_()` detects the Wi-Fi task by name (only in task context, checked with `xPortCanYield()`) and sends its
  output to the default `vprintf` (UART only), bypassing `vprintf_mux`.
- `enable_esp_log_to_telnet()` is called after `registerServices()`, late in `setup()`.
- `CONFIG_ESP_SYSTEM_EVENT_TASK_STACK_SIZE=4096` gives the system event task, which also logs through the hook, room
  for the same path.

Any small-stack system task that logs through `vprintf_mux` has the same risk.

## Internal ADC (continuous mode)

`ADC_ESP32_Cont` (`src/adc/adc_esp32_cont.h`) drives ADC1 through the IDF continuous (DMA) driver. Two properties of
this backend affect latency:

- The conversion time is fixed. `esp_adc/adc_continuous.h` does not expose it, and the ADC appears to run at its
  shortest conversion time, which makes single-shot readings noisy. The firmware samples continuously at a high raw
  rate (up to 83 kHz on the ESP32-S3) and averages in `read()`: `sensor.conf::esp32adc1_sr` sets the raw rate and
  `esp32adc1_avg` (1–1023) the number of conversions per delivered sample.
- `read()` runs on the RT loop. If the loop drains the DMA ring too slowly, samples are lost. A dedicated
  higher-priority task that only drains and averages, with a fast OV/OC shutdown path of its own, would shorten the
  response to a load disconnect or short circuit. The firmware does not have one.

### DMA descriptor headroom

The IDF driver keeps a fixed `INTERNAL_BUF_NUM = 5` frames of DMA descriptors. `max_store_buf_size` sizes only the
software ring, and `flush_pool` does not help, because a stalled conversion-done ISR starves the descriptors, not the pool.
Headroom is therefore five frame times, set by `conv_frame_size = ADC1_READ_LEN / 2`:

| `ADC1_READ_LEN` | `conv_frame_size` | Frame time at 83 kHz | DMA headroom (5 frames) | Conversion-done latency |
|---|---|---|---|---|
| 128 | 64 B | ~192 µs | ~0.96 ms | ~192 µs |
| 256 (current) | 128 B | ~0.38 ms | ~1.9 ms | ~384 µs |

At 64 B frames the headroom is shorter than a 1–2 ms kernel critical section on core 0 (such as a
`uxTaskGetSystemState()` call), and the DMA halts until `resetPeripherals()` restarts it. Above 1.9 ms the ADC stall
watchdog recovers the DMA. `ADC1_READ_LEN` of 384 or 512 buys more headroom at the cost of more latency.
Frame time scales inversely with `esp32adc1_sr`.

### No-sample watchdog

`isGood()` returns false when the DMA has delivered nothing for 250 ms (`kNoDataTimeoutUs`), so a stalled ADC halts
the converter instead of running MPPT on a stale input voltage. `read()` is both the only DMA drain and the only place
that refreshes the watchdog, so `ADC_Sampler::_updateAdc` calls `read()` first and checks `isGood()` afterwards. If
the check came first, a single long gap would latch the ADC as dead permanently. In general, a liveness
watchdog must never gate the operation that proves liveness.

## Off-loading protection to hardware

The INA226 can raise its ALERT output on bus over-voltage. Wired to the gate driver's shutdown input, it turns the
converter off independently of the firmware, the flash cache, and core scheduling. The INA226's shortest conversion time
is 140 µs.

The INA226 has a single ALERT pin, which the INA226 backend uses as the conversion-ready interrupt by default. Setting
`sensor.conf::ina226_ov` turns it into a latched bus over-voltage alert instead: its ISR forces the gates off (MCPWM gate
driver only) and the converter backs off, and the backend polls for conversions. This firmware path still depends on
the GPIO ISR running, so it stops during a cache-off flash write unless `CONFIG_FUGU_GPIO_ISR_IRAM` is set. See
[sensor.conf](../../reference/config/sensor.md).

## Measuring latency

Each tool answers a different question about latency:

| Tool | Answers | Reference |
|---|---|---|
| `lag=` in the status line | Longest loop interval since the last `reset-lag` | [Console](../../reference/console.md) |
| `rtcount("label")` + `reset-lag` | Which section of the RT loop is slow (count, total, mean, max, and the sample index of the max) | [rtcount](rtcount.md) |
| `rt-stats` | CPU % per task and core over about 2 s, RT-task heap operations, and the loop-rate watchdog threshold | [Profiling](profiling.md) |
| `tasks` | Task placement, priority, stack headroom | [Console](../../reference/console.md) |
| `bootinfo` `flash-suspend:` line | Flash auto-suspend state and the worst loop gap during and outside flash operations | [Flash-cache-disable windows](#flash-cache-disable-windows) |
| `rtprof` (`CONFIG_FUGU_WITH_RTPROF`) | Which core-1 code is sampled most often | [Profiling](profiling.md#rtprof) |
| Sampling profiler (`CONFIG_FUGU_WITH_SPROFILER`), SystemView, gprof | Where time goes on average | [Profiling](profiling.md) |

`rt-stats` and `tasks` read the task counters a few tasks at a time and print the longest loop gap seen while they
ran. See [Kernel critical sections from core 0](#kernel-critical-sections-from-core-0).

GCC's `-pg` instrumentation inserts a call to `mcount` (or `_mcount`, `__mcount`) at every function entry, and the
target has to provide that function: the Espressif gprof component listed under [Profiling](profiling.md), or an
implementation built on the esp32-semihosting-profiler.

### Reading rtcount output

For latency, sort by `max`: the maximum execution time of a block, not its mean, determines the response time. `maxNum`
is the sample index at which the maximum occurred, so a small `maxNum` points to start-up. A label's time is measured
from the previous `rtcount()` call, so a stall anywhere between two labels is attributed to the second.

The dumps below come from an earlier firmware version (2024) whose rtcount printed integer microseconds and a 32-bit
`tot`. The current version prints fractional microseconds and adds `min`/`minNum` columns. Several labels show maxima
of 32–38 ms. The console excerpt comes from a mock-ADC build of the same version, whose status line printed `lag` in
ms; it shows `lag` jumping from 0.9 ms to 34.8 ms across a sweep start that also wrote `/littlefs/stats`. That build
ran the RT loop from flash with caches disabled during flash writes.

<details>
<summary>Example rtcount dumps (2024 firmware)</summary>

```
rtcount_print :
key                          num       tot   mean    max maxNum
adc.update              36761737 201234640      5  34734 10528868
mppt.update             12244296 161811306     13    753 8302755
protect                 36732884 298683769      8    537 10520083
adc.update.hasData      36761736 1576494944     42    277 24928691

```

```
rtcount_print :
key                          num       tot   mean    max maxNum
mppt.update             18930352 396081207     20    755 18452797
mppt.startSweep               11      7598    690    722      7
adc.update.handleSensorCalib  56848970 104091131      1    435  53647
protect                 56790990 549161721      9    367      0
adc.update.hasData      56887286 1304901885     22    296 54448783
adc.update              56887286  81186758      1    294 55961535
loopNewData             56844290  83121435      1    293 51416048
adc.update.getSample    56848970 262392390      4    279 43230846
adc.update.AddSampleVirtual  18948096  67719059      3    259 18136411
adc.update.addSample    56848970 167718961      2    232 28838738
adc.update.pre          56887287  71026559      1  
```

```
rtcount_print :
key                                  num       tot   mean    max maxNum
adc.update.getSample           178010278 476241806      2  34601 107427244
mppt.update                     59288893 1005532037     16  34426 35777832
protect                        177865294 1406598724      7  32692 58894801
micros                         178154656 405998661      2  32623 156025214
mppt.startSweep                      253    183189    724    766    137
adc.update.AddSampleVirtual     59306279 203131843      3    538 43849404
adc.update.hasData             178154655 1056389751      5    536 83190215
adc.update                     178154655 255527731      1    530 156025232


rtcount_print :
key                                  num       tot   mean    max maxNum
protect                        720495257 1193071824      1  38146 115103855
adc.update.hasData             721038471 3386893558      4  36684 345675918
mppt.update                    240165136 4108143820     17    847 182623930
mppt.startSweep                        2      1438    719    754      1
start                          721038472 781230800      1    530 576578725
adc.update.handleSensorCalib   720540801  31003272      0    419 547443066
adc.update.AddSampleVirtual    240177087 855618884      3    301 158338037
adc.update.addSample           720540801 794266807      1    292 287884402
protect.pre                    720495257 274942314      0    284 676866487
loopNewData                    720531260  84327997      0    283 662507698
micros                         721038473 727540760      1    283 57643726
adc.update.pre                 721038473  24744438      0    237 144052547
adc.update.startReading        720540801 120960605      0    229 100746055
adc.update.getSample           720540801 1166212132      1    131 585236293
adc.update                     721038473  47885776      0    120 201659165
mppt.update.pre                240165137    344493      0     99 9590907
mppt.startSweep.pre                    2        18      9     11      0


```

```
V=56.45/29.18 I= 1.3/ 2.39A  71.8W -34℃31℃ 1136sps  0㎅/s PWM(H|L|Lm)= 218| 185| 185 st=↑MPPT,1 lag=0.9ms lt=0.9ms N=4788104 rssi=-12
I (6010354) mppt: periodic zero-current calibration
PWM disabled (duty cycle was 245)
I (6010355) mppt: Start sweep
I (6010355) mppt: Start calibration
I (6010355) sensor: U_in_raw reset calibration
I (6010355) adc_fake: Reset channel 1 at 1715387325
I (6010355) adc_fake: Reset channel 2 at 1715387325
I (6010355) sensor: U_out_raw reset calibration
I (6010355) adc_fake: Reset channel 1 at 1715387325
I (6010370) sampler: Sensor U_in_raw calibration: avg=56.4545 std=0.000000
I (6010370) sampler: Sensor Io calibration: avg=0.0000 std=0.000000
I (6010370) sampler: Sensor Io midpoint-calibrated: 0.000000
I (6010371) sampler: Sensor U_out_raw calibration: avg=29.1818 std=0.000000
I (6010371) sampler: Calibration done!
Backflow switch disabled
I (6010579) store: Wrote /littlefs/stats (size 32)
I (6010580) flash: Wrote flash value /littlefs/stats
V=56.45/29.18 I= 0.0/ 0.00A   0.0W -34℃31℃  0sps  0㎅/s PWM(H|L|Lm)=  65| 123| 123 st=SWEEP,1 lag=34.8ms lt=34.8ms N=2608 rssi=-12
Current above threshold 0.20
Backflow switch enabled
Low-side switch enabled
V=56.45/29.18 I= 1.1/ 2.09A  62.8W -34℃31℃ 1135sps  0㎅/s PWM(H|L|Lm)= 209| 178| 178 st=SWEEP,1 lag=34.8ms lt=34.8ms N=14613 rssi=-12
V=56.45/29.18 I= 1.4/ 2.63A  79.0W -34℃31℃ 1137sps  0㎅/s PWM(H|L|Lm)= 354| 302| 302 st=SWEEP,1 lag=34.8ms lt=34.8ms N=26624 rssi=-12
V=56.45/29.18 I= 1.5/ 2.83A  85.1W -34℃31℃ 1136sps  0㎅/s PWM(H|L|Lm)= 498| 424| 424 st=SWEEP,1 lag=34.8ms lt=34.8ms N=38633 rssi=-11
V=56.45/29.18 I= 1.6/ 2.96A  89.0W -34℃31℃ 1135sps  0㎅/s PW
```

</details>

## Checklist

Check every change that touches the RT core against these rules:

- Pin nothing to core 1 except `loopRT` and short-lived setup tasks such as the GPIO ISR installer, and never move a
  system task there. `rt_core_check.h` must keep building.
- Do not call `vTaskDelay()`, `yield()` or anything that blocks on I/O from `loopRT`. Block only on the ADC.
- Do not log from the RT loop in steady state. Deferred lines are formatted on core 0, but a full 16-slot ring drops
  lines.
- Do not allocate on the RT path. `rtcount` and the log ring use fixed tables for this reason; `rt-stats` shows the
  RT task's heap operations.
- Install an interrupt with `ESP_INTR_FLAG_IRAM` only if the handler and everything it calls is in IRAM. Install
  flash-resident handlers with flags `0`.
- Install interrupts that wake the RT loop from a task on `RT_CORE`, never through `esp_ipc_call_blocking()` to the
  same core.
- Keep flash writes rare and short. Do not poll `get-config` on a converter under load.
- Keep new RT-path code in IRAM on the ESP32-S3 (`main/rt_iram.lf`, regenerated with `etc/rtprof_map.py`). Check a
  change with `etc/rtprof_map.py --edges - <elf>`: a per-iteration function in that list runs from flash.
  CI checks the fleet build with the [RT path guard](profiling.md#rt-path-guard).
- Put a liveness watchdog after the operation that proves liveness, never in front of it.
- Keep heavy log formatting off small-stack system tasks.
- Check a change with `rtcount` maxima and `lag=`, not with means.

## Further reading

These sources cover the topics on this page in more depth:

- [ESP-IDF Speed Optimization, ESP32-S3](https://docs.espressif.com/projects/esp-idf/en/stable/esp32s3/api-guides/performance/speed.html):
  measuring performance, targeted optimizations, the priorities of built-in tasks, and IRAM-safe interrupt handlers.
- [ESP-IDF Speed Optimization, choosing task priorities (ESP32-H2 edition)](https://docs.espressif.com/projects/esp-idf/en/stable/esp32h2/api-guides/performance/speed.html#choosing-task-priorities-of-the-application):
  the guidance behind `RT_PRIO = 20`. It recommends priority 19 for time-critical tasks that do no networking,
  preempting lwIP (18), and the highest priority (24) only for very short bursts.
- [ESP-IDF Linker Script Generation](https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-guides/linker-script-generation.html):
  placing functions in IRAM with `noflash` fragments; the
  [FreeRTOS `linker.lf` in ESP-IDF v4.2.2](https://github.com/espressif/esp-idf/blob/v4.2.2/components/freertos/linker.lf)
  is a worked example.
- [ESP32: 3 million external interrupts per second](https://github.com/MacLeod-D/ESp32-Fast-external-IRQs): fast
  external-interrupt handling on the ESP32.
- [Increasing RTOS Tick Rate, >1000Hz](https://www.esp32.com/viewtopic.php?t=1341#p6082) (ESP32 forum): raising
  `CONFIG_FREERTOS_HZ` for sub-millisecond waits.
- [Getting error message: "Task watchdog got triggered"](https://esp32.com/viewtopic.php?t=14477) (ESP32 forum):
  task watchdog triggers with several FreeRTOS tasks.
- [GCC Instrumentation Options](https://gcc.gnu.org/onlinedocs/gcc/Instrumentation-Options.html): `-pg` and the other
  instrumentation flags.
- [How does GCC's `-pg` flag work in relation to profilers?](https://stackoverflow.com/a/7290284/2950527) (Stack
  Overflow): how the inserted `mcount` calls feed gprof.
- [GNU gprof manual](https://www.math.utah.edu/docs/info/gprof_toc.html) and
  [gprof: a Call Graph Execution Profiler](https://docs-archive.freebsd.org/44doc/psd/18.gprof/paper.pdf) (Graham,
  Kessler, McKusick): the profiler that `-pg` output is made for.
