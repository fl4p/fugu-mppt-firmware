---
title: Testing
sidebar_position: 6
---

# Testing

The firmware has these test layers. The following table lists them from fastest to most hardware-dependent.

| Layer | Where | Needs |
|---|---|---|
| Host unit tests | `test/host-stub/*-test.cpp` | A C++ compiler (clang++) |
| Host closed-loop simulation | `test/host-stub/mppt-sim.cpp` (`mppt-sim.sh`) | A C++ compiler |
| Host Python tests | `test/host_py/test_*.py`, `etc/test_*.py` | Python (`.venv`) |
| QEMU tests | `test/unity_qemu.py`, `test/fw_boot_qemu.py`, `test/rt_task_qemu.py`, `test/bl_ota_qemu.py`, `test/flash_stall_qemu.py` | ESP-IDF with QEMU; flash timing needs a patched QEMU |
| On-target unit tests | `test/test_*.cpp` (Unity) | An ESP32-S3 board with no powered stage (drives gate pins) |
| End-to-end tests | `etc/e2e-test/` | A device over serial/telnet; some clusters need a power stage |

For power-stage tests with a programmable supply and load, see [Automated Bench Tests](../lab/automated-bench-tests.md).

## Host unit tests

Each `test/host-stub/*-test.cpp` builds into its own executable. `test/host-stub/host-tests.sh` builds and runs all
of them except `scope-test` (an endless streaming prototype) and
`conf-hash-test` (a helper that `test/host_py/test_conf_hash.py` builds), in parallel (`-j N`, default 4) or the ones named, and exits non-zero if any fails; `--list` prints the names.
`--affected FILE...` prints the tests whose sources or included headers contain one of the files; a directory, such as
a submodule pin, matches the files under it.
Known failures are reported as `XFAIL` with their reason. The header comment of each test gives its compile command. Shims for the ESP-IDF and Arduino headers live in `test/host-stub/`
(`esp/`, `freertos/`, `mqtt-stub/`, and the `arduino-shim` submodule). Some tests also compile firmware sources, for
example `src/sim/vconv.cpp` or `components/virtual-fat12/src/vfat.cpp`. `ina226-ov-fault-test` builds the INA226_WE
submodule against a fake chip in `test/host-stub/ina226/`; the CI workflow and the pre-push hook fetch that one
submodule for the host tests.

The `vfat-core-test` entry runs the `virtual-fat12` package's own core suite
(`components/virtual-fat12/test/test_vfat.cpp`) alongside the firmware-side `vfat-test`, so the standard host run
keeps the FAT12 core coverage without a second copy of it in `test/host-stub/`. The following command builds and
runs one test:

```bash
clang++ -std=gnu++17 -fexceptions -I test/host-stub -I src \
    -o /tmp/service-test test/host-stub/service-test.cpp && /tmp/service-test
```

Tests that link more of the firmware have a wrapper script in `test/host-stub/` that builds and runs them:
`calib-noise-test.sh`, `izero-test.sh`, `settle-test.sh` and `vconv-spice-check.sh`.

The `Host tests` GitHub workflow runs `host-tests.sh`, `pmini-tests.sh` and the closed-loop scenarios on Linux for every push to `main`
and every pull request that changes `src/`, `test/host-stub/`, `config/` or `components/virtual-fat12/`.

### Closed-loop simulation

`test/host-stub/mppt-sim.sh [scenario ...]` builds `mppt-sim.cpp` with the real `src/control/mppt.cpp`, sensor setup and the
virtual converter plant (`src/sim/vconv.cpp`), then runs the named scenarios (default: all, `--list` prints them). The
exit status reports whether any scenario failed. `-j N` runs N scenarios at a time; `--shift` repeats each scenario
with its events later (see [Simulation](simulation.md)). `minpulse-sim.sh` runs closed-loop checks on top of it.

## Host Python tests

The Python tests need no device. Most run directly, for example
`.venv/bin/python3 test/host_py/test_conf_hash.py -v` or `.venv/bin/python3 etc/test_ota_common.py`; all of them run
under `.venv/bin/python3 -m pytest <file>`, which the files without a `__main__` block need.
`test/host_py/` covers the config, coredump and migration helpers; `etc/test_*.py` cover the console client and the
OTA tools. Besides pytest they need `rich`, `pyserial` and `numpy`, the `etc/fugu` and `etc/idf-devtools` submodules,
and the esp-ota-ble host modules at the version pinned in `main/idf_component.yml`.
The `Python tests` GitHub workflow runs both directories on Linux for every push to `main` and every pull request that
changes `etc/`, `test/host_py/`, `test/host-stub/mppt-sim*`, `config/`, `src/`, `website/docs/`,
`main/Kconfig.projbuild`, `sdkconfig.defaults` or the workflow itself (the key and command tables and the docs are
checked against the firmware).

## Pre-push hook

`etc/pre-push-tests.sh --install` installs a git pre-push hook for the clone and all its worktrees. Before a push to
`main`, the hook runs these tests against the pushed commit on a remote host (`PREPUSH_HOST`, through `offload`):

- the host unit tests that `host-tests.sh --affected` selects for the changed files, built and run in an Ubuntu 24.04
  container with its clang, the compiler and C++ library of CI's `ubuntu-latest` (`PREPUSH_HOST_IMAGE`, built on
  first use; empty runs them with the host's own clang);
- the Python suite, when the `Python tests` workflow would run;
- the closed-loop scenarios that `mppt-sim.sh --affected` selects for the changed files (see
  [Scenario selection](simulation.md#scenario-selection)), on a second host (`PREPUSH_SIM_HOST`) of CI's architecture and
  compiler, because simulation results differ between platforms; `PREPUSH_FULL_SIM=1` runs all of them;
- the weather scenarios of that selection at shifted event times (`mppt-sim.sh --shift`, shifts `PREPUSH_SHIFTS`), when
  control code or the simulator changed;
- the fleet build with CI's fleet checks (RT path guard `etc/rt_callgraph.py check` against
  `main/rt_reach.baseline`, no TLS client, image layout; the build defaults and limits come from the pushed commit's workflow), when the `Firmware build` workflow would run, on the second host with ESP-IDF 6.0.3 (`PREPUSH_IDF`, default `~/esp/idf6.0.3`).

A test that fails or cannot run refuses the push; logs stay in `/tmp/prepush-<sha8>`. `SKIP_PREPUSH_TESTS=1` skips
the hook once. A run can take longer than the remote keeps the push connection open, so run
`etc/pre-push-tests.sh --check [REV]` first: it runs the same tests for `REV` (default `HEAD`) against `origin/main`. A
pass is recorded for the tree of the tested paths, so the push after it, or after a rebase over commits outside those
paths, skips the run.

The simulator's pass line names the selection it ran, for example
`PASS mppt-sim on <host>: quick 161 + long 42 (cv-hold-* wx-bms-* wx-cloud-cv* wx-ovl-*)`. The other firmware builds, the QEMU tests and the
full scenario list on every change run in CI.

## On-target unit tests

`RUN_TESTS=1` builds the Unity suite by swapping `src/main.cpp` for `test/main.cpp`.

:::danger Bare board only
Run the suite on a dev board or on a Fugu board with the power stage unpowered (no PV, no battery). The suite
drives GPIO 1, 2, 4-9, and 21 as outputs, an MCPWM build also 35 and 37 (scope duty sweep). GPIO 21 is the high-side gate input on Fugu2 boards. The ISR tests pulse
it for about 1 µs and leave it LOW, but it still switches the gate. `idf.py flash` also overwrites the littlefs
config with `config/lab/dry_mock`. If the littlefs config must be kept, use `app-flash`.
:::

To build and flash the suite and open the console, run:

```bash
RUN_TESTS=1 idf.py -B build/tests build
RUN_TESTS=1 idf.py -B build/tests -p $ESPPORT flash
python3 etc/fugu_console.py -p $ESPPORT      # then press RESET/EN to see the Unity output
```

The suite runs once from `setup()`, so press the board's RESET/EN button after the console is open. As an
alternative, `idf.py -p $ESPPORT flash monitor` resets the board and attaches in one step.

The PWM/MCPWM tests only run in an MCPWM build (`CONFIG_FUGU_WITH_MCPWM=y`). The software suite passes without it.

`TEST_ADC_HW=1` together with `RUN_TESTS=1` builds a suite that runs only the internal-ADC and INA226 liveness tests
(`test/test_adc_hw.cpp`) and skips the tests that drive gate pins.

Without a board, `python3 test/unity_qemu.py` (after `. ./idf-export.sh`) builds the suite in `build/qemu`, runs it in
QEMU (esp32s3), and exits non-zero on a failure or crash. QEMU's flash has no QIO mode, so the script sets DIO in that
build directory's sdkconfig only. The tests that need real pin edges (GPIO interrupts, MCPWM output and capture)
detect QEMU by its blank factory MAC and report as Ignored.

`python3 test/fw_boot_qemu.py` boots the full firmware in QEMU instead of the test suite. It builds once in
`build/qemu-fw` with `sdkconfig.d/qemu` layered and writes a littlefs image per board config, so a new config needs no
rebuild. Each boot runs 30 s past `setup() done.` (device time), then the script sends `bootinfo` and checks its
`setup:` line. A panic, abort, reset or missing reply fails the case. By default `config/lab/dry_mock` must report
`setup: ok`, a copy without a current channel must report `setup: FAILED: sensor.conf: no current channel`, and a
copy with `vdd_ch` but no `esp32adc1_*` keys must fail on `esp32adc1_avg` after the first sensors exist, without
crashing.
`--config DIR --expect ok|fail[:TEXT]` checks another config.

The QEMU build, the script and the firmware work around these differences from the chip:

- CPENABLE resets to 0, so FPU code in a global constructor traps. `sdkconfig.d/qemu` sets
  `CONFIG_FREERTOS_FPU_IN_ISR`, which lets the coprocessor exception handler enable the FPU outside a task.
  QEMU releases from `esp-develop-9.2.2-20261109` on reset it like the chip; IDF 6.0.3 still pins an older build.
- The SAR ADC is not modelled. The script programs the efuse block version that carries ADC calibration, so IDF
  skips its ADC self-calibration.
- RMT, the temperature sensor and Bluetooth are missing. The LED, the MCU temperature sensor and the BLE console
  stay off when `runningInQemu()` (`src/sys/qemu.h`) is true.
- CCOUNT runs at 40 MHz, and host load makes task timing jitter. The cycle-counter and fake-ADC timing self-checks
  are skipped.

`MAIN_SRC=<file>` replaces the application sources with one file that provides `setup()`/`loop()`, for example
`MAIN_SRC=../test/main_ads_rate.cpp idf.py -B build/ads-rate build`. The `test_*.cpp` files run under
`test/main.cpp` via `RUN_TESTS=1`. They aren't entry points.

| Entry point | Purpose |
|---|---|
| `test/main_ads_rate.cpp` | ADS1x15 sample-rate check on a board |
| `test/main_rt_task.cpp` | RT task start-up check, run in QEMU by `test/rt_task_qemu.py <build-dir>` |
| `test/main_bl_ota.cpp` | Bootloader OTA refusal cases and install, run in QEMU by `test/bl_ota_qemu.py <build-dir>` |
| `test/main_log_lock.cpp` | RT-core log line while core 0 holds the log level lock, run in QEMU by `test/rt_task_qemu.py <build-dir>` |
| `test/main_flash_stall_qemu.cpp` | Core-1 loop gap during flash erase and program, and a flash call from an IRAM ISR with caches off, run by `test/flash_stall_qemu.py` |

These QEMU tests expect a build in its own directory with `CONFIG_ESPTOOLPY_FLASHMODE_DIO=y` in that build's
sdkconfig; the command is in each script's header.

## Flash timing in QEMU

Stock QEMU completes a flash erase or program instantly and never turns the caches off, so it can't show a flash
stall. The patched QEMU in [fl4p/qemu](https://github.com/fl4p/qemu/tree/flash-timing), branch `flash-timing`, adds:

- busy times for erase and program, from the flash chip's datasheet;
- a fault when a core fetches from flash while the caches are off;
- the flash's auto-suspend.

`test/flash_stall_qemu.py --qemu <binary> --expect timing|sus|stock` runs QEMU with `-icount`, so guest time
follows the instruction count, and checks a build against one of these outcomes:

| `--expect` | Build | Pass condition |
|---|---|---|
| `timing` | Caches off during flash operations | A 4 KB erase stalls core 1 for 30 ms or more; the flash call from the IRAM ISR faults |
| `sus` | Auto-suspend (`test/sdkconfig.flash_stall_qemu_sus`) | A caches-off 4 KB erase still stalls 30 ms or more; with auto-suspend every loop gap stays under 2 ms; the flash-suspend self-test passes |
| `stock` | Either build, on stock QEMU | No stall above 5 ms and no fault |

## End-to-end tests

`etc/e2e-test/run_e2e.py` groups the `test_*.py` scripts into clusters by the setup they need. It skips the
scripts whose prerequisites are missing and exits 1 on any failure. A run where nothing passed or failed
(everything skipped) exits 2 and doesn't count as a pass.

The following table lists the clusters, their setup, and whether they're safe to run on a live converter.

| Cluster | Setup | Safe on live converters |
|---|---|:---:|
| `console` | Any device, console only | Mostly: it runs `tasks`/`rt-stats`; check their `loop gap during command` line |
| `mock` | A mock-ADC build over serial | n/a |
| `destructive` | Bench unit only: deliberately panics, reboots, fuzzes | **No** |
| `power` | Real converter with coil; drives the half-bridge | **No** |
| `wifi` | Controllable access point / router rig | No |

The following commands list the tests and run clusters over serial or telnet:

```bash
python etc/e2e-test/run_e2e.py --list
python etc/e2e-test/run_e2e.py --cluster console --serial <serial-port>
python etc/e2e-test/run_e2e.py --cluster console --telnet <device-ip>:23 --mqtt-host <broker-ip>
python etc/e2e-test/run_e2e.py --cluster destructive --serial <serial-port> --with-fuzz
```

Tests that need extra setup read it from flags or from these environment variables: `$MQTT_HOST`,
`$RESTART_URL`, `$E2E_SSID`, `$E2E_OTHER_SSID`, `$E2E_PSK`, `$E2E_ROUTER`, `$E2E_ROUTER_WAN_IP`.

## Without hardware

Four setups run the control code without a power stage:

- `config/lab/dry_mock` runs the firmware on any ESP32-S3 dev board with a sinusoidal mock ADC. See
  [Mock ADC](#mock-adc).
- `CONFIG_FUGU_WITH_VCONV=y` with `config/lab/vconv_mock` closes the loop around a simulated converter. See
  [Build options](../guide/getting-started/build-options.md#control-loop-work-without-hardware).
- `config/lab/wokwi_mock` runs in the [Wokwi](https://wokwi.com) simulator.
- The host simulator `test/host-stub/mppt-sim.sh` runs the control path against the same plant in simulated time,
  without a board. See [Simulation](simulation.md#host-simulator).

### Mock ADC

Use `config/lab/dry_mock` to check the firmware, console, Wi-Fi, and services on a new chip or build. It replaces
all sensors with a fake ADC that produces sinusoidal readings, so the control loop runs without a power stage.

To provision a copy of the mock configuration and open the console, run:

```bash
cp -r config/lab/dry_mock /tmp/mock
cp config/fmetal/conf/charger.conf /tmp/mock/conf/   # dry_mock has no charger.conf
rm -f /tmp/mock/conf/mqtt.conf                        # lab broker settings, not yours
export ESPPORT=/dev/cu.usbmodemXXXX
./provision.py /tmp/mock
python3 etc/fugu_console.py -p $ESPPORT
```

The copy adds `charger.conf` because the firmware requires `charger.conf::vout_max`. Without it, setup logs
`error during sensor/converter/tracker setup: vout_max must be a positive finite voltage …` and the control loop
does not start.

In the console, run these commands:

```
uptime
sensor
status
wifi add <ssid>:<password>
restart
```

Then check the following:

- [ ] No `E (…)` error lines in the boot log. `board.conf expects MCU …` means the config does not match the chip.
  See [ESP32 variants](../guide/hardware/esp32-variants.md).
- [ ] `sensor` lists `vin`, `vout`, and `iout` with changing values.
- [ ] `ip` shows an address after the restart, and `svc list` shows the network services you expect.

:::danger
Never provision a mock configuration on a board that is wired to a panel, supply, or battery. The protections act
on the fake readings, not on the real voltages. `dry_mock` also sets zero dead-time, and its half-bridge pins may not
match your board's.
:::
