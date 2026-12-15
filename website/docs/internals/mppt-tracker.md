---
title: MPP tracker
sidebar_position: 5
---

# MPP tracker

*Configuration: [`tracker.conf`](../reference/config/tracker.md), [`limits.conf`](../reference/config/limits.md), [`converter.conf`](../reference/config/converter.md)*

*Original hand-written note: the README section [MPPT Algorithm](https://github.com/fl4p/fugu-mppt-firmware#mppt-algorithm).*

The tracker finds and follows the maximum power point (MPP) of the solar input by moving the converter duty cycle.
It runs inside the [control loop](control-loop.md) only while no limiter is active.

## Phases

Tracking runs in three phases:

1. Global sweep: the duty cycle rises from 0 and the tracker captures the MPP. The sweep ends when a limiter
   becomes active (input undervoltage, output overvoltage, overcurrent, power limit) or the duty reaches its maximum.
2. Fast tracking: perturb & observe (P&O) around the captured MPP.
3. Slow tracking: P&O with a lower rate, smaller steps, and a smaller mean tracking error. A new power maximum,
   a major drop in power (clouds, partial shading), a limiter, or 45 s without a direction reversal switches
   back to fast tracking.

A new global sweep runs every 30 minutes (`sweep_interval`) so the tracker does not stay on a local maximum, which happens with
partially shaded strings. A sweep takes about 5–15 s, longer when a limiter holds the ramp back (see
[Global sweep](global-sweep.md)). Sweeping too often or too slowly costs yield. On a buck, once a sweep has shown a
shaded string, a [partial peak scan](peak-scan.md) checks the other local maxima in a few seconds (at most
2.6 s per probe), every 5 minutes and after a sustained change.

In low light, power changes between P&O steps stay below the tracker's thresholds, so P&O cannot follow an
MPP that moves while the light changes (see [Perturb & observe](perturb-observe.md)). If the last sweep
captured less than 5 % of `limits.conf::p_max`, the tracker therefore starts another sweep once power has
doubled since that sweep, at most every 2 minutes. At dawn this adds a few short sweeps while the power is
still low.

The following state diagram shows the transitions between the phases:

```mermaid
stateDiagram-v2
    [*] --> Sweep: start
    Sweep --> ReturnPass: 2+ maxima
    Sweep --> FadeToMPP: sweep end
    Sweep --> Backoff: low power
    ReturnPass --> Fast: pass ended
    ReturnPass --> FadeToMPP: timeout
    FadeToMPP --> Landing: duty reached
    FadeToMPP --> Fast: no landing
    Landing --> Fast: assessed
    Fast --> Slow: stable
    Slow --> Fast: change
    Fast --> Sweep: re-sweep
    Backoff --> Sweep: retry
```

| Transition | Label | Condition |
|---|---|---|
| → Sweep | start | Boot, `sweep` command, `sweep_interval` (30 min), low-light power ×2, or re-sweep |
| Sweep → ReturnPass | 2+ maxima | Limiter or max duty on a bright buck sweep with 2+ local maxima, at most 6 recorded (see [Return pass](global-sweep.md#return-pass)) |
| Sweep → FadeToMPP | sweep end | Limiter or max duty, otherwise |
| Sweep → Backoff | low power | Best power < 0.2 % of `p_max` |
| ReturnPass → Fast | pass ended | Landed on the best probe, or a limiter stopped it (no landing) |
| ReturnPass → FadeToMPP | timeout | 30 s timeout; fades to the captured duty, no landing |
| FadeToMPP → Landing | duty reached | Target duty reached |
| FadeToMPP → Fast | no landing | Stopped by a limiter, or duty reached after a timeout |
| Landing → Fast | assessed | Power settled (trim, verdict), or a limiter took over or 10 s passed (no verdict) |
| Fast → Slow | stable | P > 2 W, no new MPP for 30 s, last takeover > 30 s ago and reversed since, last reversal < 45 s ago |
| Slow → Fast | change | New MPP, MPP reset, 45 s without reversal, limiter, or P ≤ 0.5 W |
| Fast → Sweep | re-sweep | Flagged sweep or Vout-cap re-sweep |
| Backoff → Sweep | retry | Next start, or Vout cap lifted |

## Global sweep

A sweep calibrates the sensors, ramps the duty from 0 until a limiter or the maximum duty stops it, and records the
MPP. The loop then fades to the MPP, or, on a bright buck sweep with two or more maxima, probes them on a return pass;
a sweep that finds no usable power backs off instead. [Global sweep](global-sweep.md) describes the ramp, the return pass, the landing trim, the no-MPP backoff, the Vout cap re-sweep and the sweep verdict.

## Perturb & observe

P&O averages power and Vin over each tracker period and reverses the direction when the power falls by more than a
threshold, or when Vin has moved 5 % in the steered direction since the last reversal. [Perturb &
observe](perturb-observe.md) describes the exceptions to these rules, the power signal, the settle window, fast and
slow mode with the slow-mode Vin band, the plant moving against the step, and the thresholds.

## Partial peak scan

On a buck, once a sweep has shown a shaded string, the scan probes one voltage per candidate maximum and moves to the best probe if it beats the operating point. [Partial peak scan](peak-scan.md) describes the candidates, rising light, the near-point probes, the learned substring count and the schedule.

## Sweep gating {#when-the-tracker-does-not-sweep}

The tracker skips every scheduled automatic sweep (periodic, low-light power-doubled, and the re-sweeps after a
flagged sweep or a lifted Vout cap) under these conditions:

| Condition                                             | Why                                                           |
|-------------------------------------------------------|---------------------------------------------------------------|
| PSU or PV emulator mode                               | No MPP to track; the output is regulated to a setpoint        |
| A sweep is already running                            |                                                               |
| Charge hold (terminated, too cold, CV hold at `cv_eoc`, paused on stale BMS data, stale near full) | Ramping duty from 0 would dump a charge pulse into a full pack |
| Partial-charge hold, until 60 s pass without a limit other than a touch | While PV covers the load, the Vout limiter holds the pack at the hold target |
| Control mode is CV (output-voltage limited), other than a limiter touch under 250 ms | Same: the pack is full or the output is disconnected          |
| A protection backoff is pending                       | A sweep into an active trip timer would stall                 |
| A flash operation is pending                          | The sweep start runs from flash                               |

The periodic sweep and a scheduled re-sweep wait: they start once the condition clears.

At the partial-charge ceiling the charger follows the load, and when shade drops the input below the load the
converter tracks again, so it sweeps; the Vout limit still caps the ramp. While PV covers the load, the Vout limiter
holds the pin and hands back to MPPT between its takeovers, so the hold waits for 60 s free of a limit, not for one
tracking tick.

A no-MPP backoff of a sweep that the Vout cap cut ends when the cap rises more than 0.2 V above both that cap and
Vout. The sweep then starts at once and checks only for PSU or PV emulator mode, not the conditions above.

When a BMS cell-voltage source is configured, the sweep at start-up and after a shutdown also waits for the BMS. It
is skipped while termination is active and the BMS data is fresh (unless the pack discharges below float, see
[start while full](charger.md#start-while-full)) or the cells went [stale near full](bms-feeds.md#stale-near-full), and
it waits up to 12 s for the first termination decision. A fresh-to-stale BMS edge re-arms that wait at most once per 10 min, so a flapping BMS
cannot block the sweep indefinitely. See [charge termination](../guide/charging/lfp-charging.md).

`tracker.conf::target_duty_cycle` (any value in [0, 1], including an explicit 0) skips the sweep entirely and holds a
fixed duty (manual PWM); 0 holds the converter off.

## Configuration

The tracker reads these keys from `tracker.conf`:

| Key                                                                  | Default | Effect                                               |
|----------------------------------------------------------------------|---------|------------------------------------------------------|
| [`sweep_speed`](../reference/config/tracker.md)                      | 4.0     | Sweep speed; scales the per-tick cap and the limit-tracking gain (min 0.1) |
| [`sweep_pace`](../reference/config/tracker.md)                       | 4.0     | Largest sweep speed-up where Vin moves slowly, 1..8; 1 = off |
| [`sweep_interval`](../reference/config/tracker.md)                   | 1800    | Global sweep period [s], 60..65535                   |
| [`sweep_verify`](../reference/config/tracker.md)                     | 0.10    | [Sweep verdict](global-sweep.md#sweep-verdict) tolerance; 0 = off   |
| [`target_duty_cycle`](../reference/config/tracker.md)                | absent  | Fixed duty fraction; if set (0 included) disables sweep and P&O |
| [`scan_interval`](../reference/config/tracker.md)                    | 300     | Partial peak scan period [s]; 0 = triggered only     |
| [`scan_trigger`](../reference/config/tracker.md)                     | 1       | Also scan after a sustained Vin or power change      |
| [`scan_near_v`](../reference/config/tracker.md)                      | 2.0     | [Near-point probe](peak-scan.md#near-point-probes) offset [V]; 0 = off |
| [`pv_substrings`](../reference/config/tracker.md)                    | 0       | Learned [substring count](peak-scan.md#substring-count) (2..6), 1 = single peak; 0 = learn again |

Console: `sweep` starts a global sweep, `mppt` returns to automatic tracking, `speed <x>` scales the P&O step. See
[Console](../reference/console.md).
