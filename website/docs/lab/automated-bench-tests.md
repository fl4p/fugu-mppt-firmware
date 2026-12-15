---
title: Automated bench tests
sidebar_position: 7
description: "This test matrix gives repeatable, scriptable coverage of the protection, control, MPPT, and charger paths under controlled load conditions, without needing sun or a real battery."
---

# Automated bench tests

*Original hand-written note: [doc/Test Cases.MD](https://github.com/fl4p/fugu-mppt-firmware/blob/main/doc/Test%20Cases.MD).*

This test matrix gives repeatable, scriptable coverage of the protection, control, MPPT, and charger
paths under controlled load conditions, without needing sun or a real battery. It exercises the
converter against a programmable power supply on the input and a programmable electronic load / sink
(or battery emulator) on the output.


## Bench setup

The converter under test sits between the input source and the output sink, and you control it over
its console:

```
   [ PSU / PV emulator ] --Vin--> [ FUGU under test ] --Vout--> [ e-load / battery-sim ]
                                     |
                              console (serial / telnet / BLE)
```

The bench has four parts:

- Input source:
  - A plain CV/CC bench PSU is enough for protection and transient tests (set V, set I-limit).
  - Real MPPT tracking needs a PV/solar-array simulator (Keysight, Chroma) or a PSU with a known
    series resistance, so that an MPP exists. A stiff CV source has no maximum power point, and the
    [tracker](../internals/mppt-tracker.md) just walks to the current limit.
  - As an in-house alternative, a second Fugu boost in `mode=pvemu` emulates the panel curve at its
    output (`pv` console command, `config/lab/boost_pv`). The PV emulator section of the
    [power loop page](power-loop.md) lists the rig caveats.
- Output sink: an electronic load acts as the battery emulator.
  - CV mode sets a fixed pack voltage. The charger sees a battery clamped at that voltage.
  - CC mode sets a fixed sink current, which defines the operating point and charge current.
  - Reverse-current and battery-interrupt tests require a bidirectional source-sink.
- Control and observation: drive everything from `etc/fugu_console.py`
  (`-p <serial>` / `--ip <host>` / `--ble`). Send one command per step with `-c "<cmd>"`
  (repeatable), pipe a batch of commands to `--stdin`, or use the interactive REPL (the default with
  no mode flag). Telemetry goes to InfluxDB. The per-sample `scope` TCP stream is useful for
  transient capture.
- Config: use `config/lab/buck_bench` only with the 29 V battery/emulator setup. Provision an
  open-output SW-node sweep with `config/lab/buck_bench_open_output` instead. Its explicit name and
  separate complete profile guard against carrying the 60 V open-output threshold back to a
  connected battery (see [Lab config profiles](config-profiles.md#battery-vs-open-output)).
  `reverse_current_paranoia` differs between configs and changes several thresholds below.

The thresholds quoted below come from `config/fmetal/conf/limits.conf` / `charger.conf`, the Fugu2 buck
(`hv_max=85`, `lv_max=60`, `hv_i_max=30`, `lv_i_max=32`, `temp_max=90`, `temp_derate=70`,
`vout_max=29` pack, `cv_float=3.37`, `cv_eoc=3.57`). Below, `Vin_max`, `Vout_max`, `Iin_max`, and `Iout_max`
name the role limits the firmware derives from the side keys: in a buck 85, 60, 30, and 32
([limits.conf](../reference/config/limits.md)). These values aren't compiled in, so read the actual conf on the
unit under test.

## Console commands used by the tests

The tests use these console commands:

| command | effect |
|---|---|
| `dc N [ls]` | manual PWM, fade HS duty to `N` (optional manual LS hold) |
| `mppt` | re-enable auto MPPT (leave [manual mode](../guide/operating-modes.md#manual-pwm)) |
| `sweep` | force a global sweep / re-calibration |
| `sync on\|off\|forced\|forced!` | LS rectifier mode (manual PWM only; `forced` arms the bring-up gate, `forced!` engages at once) |
| `bf 0/1` | backflow switch (manual PWM only) |
| `fan N` | fan output; automatic cooling can replace it on the next temperature poll (see [Console commands](../reference/console.md)) |
| `set-config <file> <k> <v>` | write a conf key to flash. Most keys take effect at the next boot; `limits.conf` is read only at boot |
| `ovset <V>` | live output-OV threshold (`0` clears it) |
| `rt-stats`, `sensor` | timing / sensor readout for pass checks |

---

## 1. Protection / shutdown

Each test should assert a single trip event, not a repeating storm. Capture the console for N
seconds and count `shutdown` / `Converter enabled` lines.

### 1.1 Vout > Vin shutdown in manual mode
- **Setup**: Vin low or absent (e.g. PSU 8 V), output sink CV at 26 V (Vout > Vin).
- **Action**: `dc 10`.
- **Expected**: converter enables once, `protect()` trips on `Vout(avg) > 1.25·(Vin(avg)+1 V)`, or
  instantaneously `Vout > 2·(Vin+0.5 V)`, logs one
  `MPPT: Vout .. > Vin .., shutdown duty=..`, then stays off. The trip arms a protection backoff, and
  afterwards the buck start condition (`Vin > Vout + 1`) keeps the converter from fading in again.
- **Pass**: exactly one enable/trip/disable cycle; no repeating warnings; unit stays in manual mode,
  converter disabled.
- **Fail mode this guards**: a converter that re-fades every few ms after the trip (warning flood).

### 1.2 Output over-voltage (OV)
- **Setup**: charging normally, then drive output sink voltage above the OV threshold. It is
  `min(ovset, Vout_max)` if an `ovset` is set. Otherwise it is
  `min(base·(paranoia ? 1.03 : 1.5), Vout_max)`, where the base is the PSU setpoint (`psu_vout` or `psu <V>`; PV emulator: `pvemu_voc`) in
  PSU/PV mode and `Vbat_max` otherwise, and `paranoia` is `limits.conf::reverse_current_paranoia`
  (default 1). A bench profile with `reverse_current_paranoia=0` and a 29 V pack gives 43.5 V, not
  29.9 V. Compute it from the unit's `limits.conf`, `charger.conf`, mode and `ovset`; `status` shows
  `Vbat_max` and whether an explicit `ovset` is in force.
- **Expected**: `shutdownDcdc()`, `Vout .. > .. + 5pct!` warning, LCD "OV shutdown". If the condition
  persists >20 s outside PSU/PV mode, `Vbat_max` is cleared and re-detected via calibration, unless it was set
  with `vset`.
- **Pass**: shutdown within one control tick of the threshold crossing; recovers when voltage drops.

### 1.3 Battery interrupt (load disconnect)
- **Setup**: charging at moderate current, then open the output (sink off / relay).
- **Expected**: Vout spikes (target ≤ +10 %), OV protection catches it, slow recovery. Watch for
  overshoot beyond `Vout_max` and any LS reverse-current event.
- **Pass**: no sustained OV, no reverse-current trip latch-up; energy meter committed.

### 1.4 Input over-voltage
- **Setup**: ramp PSU above `Vin_max` (85 V).
- **Expected**: `Vin .. > ..!` warning, shutdown. (Mind the board's absolute max and ramp gently.)

### 1.5 Output over-current
- **Setup**: sink in CC, step current above `Iout_max·1.5` (instantaneous), or above
  `Iout_max·1.25` sustained (med3) / `1.15` averaged (ewm).
- **Expected**: `Iout .. >lim .., shutdown`. Verify each of the three thresholds (last/med3/ewm)
  trips on its own time-scale.

### 1.6 Input over-current
- **Setup**: low Vin, high duty so Iin climbs above `Iin_max·1.3`.
- **Expected**: `Iin .. >1.3x lim .., shutdown`.

### 1.7 Supply under-voltage (board brownout)
- **Setup**: lower both Vin and Vout below ~9 V (board derives its own supply from
  max(Vin,Vout) − 0.3 V diode). Also check the `vin_min` (10.5 V) input floor in auto mode. At
  `Vin = vin_min` the unit should not start / should shut down.
- **Expected**: `Supply under-voltage!`, shutdown, meter commit. `startCondition` uses a higher 9.5 V
  bar (hysteresis) so it won't immediately restart.
- **Note**: manual mode passes `ignoreUV=true`, so this UV path is bypassed under `dc`; test in auto
  mode.

### 1.8 Reverse current
- **Setup**: bidirectional source-sink pushes current into the output (Vout source > converter).
- **Expected**: progressive response: disable backflow switch, set LS to min duty, then on negative
  averaged current `Reverse avg current .., shutdown!`. Behavior depends on
  `reverse_current_paranoia`.

### 1.9 Over-temperature derate & cutout
- **Setup**: heat the NTC (heat gun / climate chamber) or spoof via a thermistor box.
- **Expected**: above `temp_derate` (70 °C) `P_max` scales down linearly to zero at `temp_max`
  (90 °C); above `temp_max` (NTC or MCU) → shutdown. Also `startCondition` blocks restart while hot.
- **Pass**: power follows the derate ramp; clean cutout and recovery.

---

## 2. MPPT tracking

Requires a solar array simulator, the Fugu PV emulator, or a PSU with a series resistor.

### 2.1 Global sweep finds MPP
- **Setup**: PV emulator at a fixed I-V curve.
- **Action**: `sweep`.
- **Expected**: duty ramps 0→max, peak power captured, settles near the emulated MPP voltage.
- **Pass**: tracked power ≥ 98 % of the curve's true Pmax.

### 2.2 P&O convergence (fast then slow)
- **Setup**: steady curve after a sweep.
- **Expected**: fast P&O closes on MPP, then slow P&O; duty dither stays bounded.

### 2.3 Irradiance step
- **Setup**: step the PV emulator curve (e.g. 100 %→40 % Isc) and back.
- **Expected**: tracker re-converges to the new MPP without an OV/OC trip; measure settling time.

### 2.4 Periodic re-sweep
- **Expected**: a fresh sweep ~every 30 min (or on major power change). Confirm it is suppressed
  while the battery is full / in CV (recharge-after-full guard).

### 2.5 Partial shading / multi-peak
- **Setup**: a two-step (shaded) curve: the Fugu PV emulator with `pv shade 1,1,0.4`, or a solar array simulator.
- **Expected**: global sweep finds the global peak, not a local one.

### 2.6 Low-power / cloudy
- **Setup**: very low Isc curve (a few W).
- **Expected**: stable tracking, no oscillation/chatter at minimum duty; correct CCM↔DCM handling.

---

## 3. Load-step & transient response

### 3.1 Output load step up/down
- **Setup**: sink CC, step current light↔heavy.
- **Expected**: Vout stays regulated; no OV on dump, no UV-driven trip on step-up. Capture with
  `scope`.

### 3.2 Input voltage step
- **Setup**: step PSU voltage within range.
- **Expected**: control re-settles; no trip.

### 3.3 CCM ↔ DCM transition
- **Setup**: sweep load current down through the DCM boundary (set by Vin/Vout and coil L).
- **Expected**: LS rectifier diode-emulation behaves (no reverse current); compare `CCM(H|L|Lm)`
  counters against expectation. See [Diode emulation](../internals/diode-emulation.md).

### 3.4 `sync` / `bf` mode coverage
- Exercise `sync on/off/forced` and `bf 0/1` at a fixed `dc` operating point; verify reverse-current
  safety in each combination (bench only).

---

## 4. Charger CV/CC

Requires a battery emulator on the output.

### 4.0 CV with no battery (PV only)
- **Setup**: input source only, no battery / open output (or sink in high-impedance).
- **Expected**: output regulates to the charger's no-BMS target, `charger.conf::vout_max_fallback`
  (cells × `cv_float`, 26.96 V for the 29 V pack), and holds CV there. With a BMS topic configured but no data,
  the target is `vout_offset_max` lower.

### 4.1 CC phase
- **Setup**: sink CV below the CV knee; ample input power.
- **Expected**: charger holds `Iout_max` / `charger.Iout_max()`; CC limit is the active controller.

### 4.2 CV phase & taper
- **Setup**: sink CV at/near `Vbat_max`.
- **Expected**: enters CV, current tapers along the LFP termination line between `cv_float` and
  `cv_eoc`. See [LFP charging](../guide/charging/lfp-charging.md).

### 4.3 Termination
- **Setup**: continue CV until tail current < `tail_c_rate·bat_c`.
- **Expected**: charge terminates; no re-dump.

### 4.4 Recharge-after-full
- **Setup**: emulate a full pack (Vout clamped high), leave running ≥ 30 min.
- **Expected**: periodic sweep is gated off while full/CV, so there is no charge pulse into the full pack.

### 4.5 BMS cell-voltage coupling vs fallback
- **Setup**: publish a high cell voltage over MQTT, then stop publishing (let it go stale > 180 s).
- **Expected**: charger uses BMS max-cell while fresh; once stale, the output limit falls to
  `vout_max_fallback` − `vout_offset_max` (see [stale cell data](../internals/bms-feeds.md#stale-cell-data)).

---

## 5. Steady-state efficiency & thermal

### 5.1 Efficiency map
- Sweep (Vin, Vout, Iout) grid points; log Pin/Pout for an efficiency surface.

### 5.2 Sustained full power / thermal soak
- Hold near `P_max` and watch the temp-derate engage at `temp_derate`; confirm fan curve
  (`fan N` baseline vs auto).

---

## 6. Startup conditions

### 6.1 startCondition gating
- Verify no start when: NTC above `temp_max − 3` or MCU at/above `temp_max − 3` (87 °C with
  `temp_max=90`), or a fitted temperature sensor is stale; supply < 9.5 V; or the Vin/Vout polarity is wrong
  for the topology (buck needs Vin > Vout+1 and `Vout/Vin` below the low-side minimum-pulse start ratio,
  block reason `minpulse-M`; boost needs Vin < Vout+1).

### 6.2 Cold/low-light start
- Ramp input from below threshold; confirm clean first sweep once `startCondition` is met.

---

## 7. Boost topology  *(if `converter.conf: topo=boost`)*

Mirror the buck cases with Vin < Vout: OV on output, reverse current, MPP tracking, and the
`startCondition` polarity check (Vin < Vout+1).

---

## Automated gate-driver test

`etc/mcpwm_gate_verify.py` is a closed-loop PWM verifier. It drives the device over serial or
telnet while capturing HS/LS gates on a PicoScope 2000. It asserts frequency, HS-duty linearity,
LS pulse position/width across an HS × LS grid, dead-time and no shoot-through, and the hardware
fault brake.

The verifier refuses to run against any host outside its bench/mock allow-list (bare `fugu` or
`fugu-esp32s3-*` hostnames) unless you pass `--force-host`. It refuses to start at all without
`--stage-disconnected`.

:::danger
The allow-list is a name check only. An unnamed board, including a real converter, reports the default
`fugu-esp32s3-…` hostname and passes it, and the verifier then drives near-full gate duty. Disconnect the power
stage (no panel, no battery, no supply, caps discharged), then confirm it with `--stage-disconnected`.
:::

Run it over serial or telnet:

    python3 etc/mcpwm_gate_verify.py --serial <serial-port> --stage-disconnected [--skip-fault]
    python3 etc/mcpwm_gate_verify.py --ip <device-ip> --port <telnet-port> --stage-disconnected [--skip-fault]

Wire Ch A to `board.conf::pwm_hi` and Ch B to `board.conf::pwm_li`, both DC-coupled at the 5 V
range. For Phase 4, also wire a free GPIO (set with `--fault-driver-pin`, default 14) to
`board.conf::pwm_fault_pin`.

The fault-driver pin must not be assigned in `board.conf`, an ADC1 pad, or a reserved pin. The
default 14 is `pwm_li` on Fugu2 boards. The device refuses such a pin (`gpio` fails), and the
verifier then reports a failed `fault_driver_pin` row and skips the brake test.

---

## Automation notes

Follow these practices when you script the cases:

- Wrap each case as: set PSU + load → issue console command(s) → wait → read console/telemetry →
  assert. The PASS/FAIL/SKIP console exerciser in `etc/e2e-test/test_console_plan.py` is a model to
  extend.
- Always assert single-trip behavior (count log lines). Repeating storms are themselves a bug class
  (see 1.1).
- Restore limits and `mppt` (auto mode) at the end of each case.
- For trip tests, prefer lowering a limit to provoke a trip at safe currents/voltages instead of
  driving real over-stress. `set-config` doesn't change the running limits, so a trip test right
  after it still acts at the boot-time limit.

:::warning Lowered limits need a restart
`dc 0`, `set-config limits.conf <k> <v>`, `get-config` to read it back, `restart`, then confirm the
new value before applying power. The value must still pass the `Limits` checks
(`Vin_max > vin_min`, `p_max < Vin_max·Iin_max < 4·p_max`, `temp_derate < temp_max`, 20 < `temp_max` < 120),
or setup fails at boot. Restore the same way. Use `ovset` for a live
output-OV threshold.
:::
