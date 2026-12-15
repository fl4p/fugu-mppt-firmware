---
title: tracker.conf
sidebar_position: 7
---

# tracker.conf

`tracker.conf` configures the MPPT tracker. The file is optional; the firmware reads it at boot, so reboot after
`set-config` (see [When changes take effect](index.md#when-changes-take-effect)).

| key                 | unit | type  | default | description                                                          |
|---------------------|------|-------|---------|----------------------------------------------------------------------|
| `target_duty_cycle` |      | float | absent  | Fixed duty cycle fraction (0–1 of pwmMaxDriver); if set, boots into manual PWM mode with hard-fixed duty (no PD control, no MPPT tracking); an explicit `0` boots manual at duty 0 (converter off). Overrides `converter.conf` `mode=psu` and `mode=pvemu`. Absent, or outside 0..1 (logged): MPPT |
| `sweep_speed`       |      | float | 4.0     | Global-sweep speed; scales both per-tick cap and limit-tracking gain (clamp ≥ 0.1) |
| `sweep_pace`        |      | float | 4.0     | Largest [sweep](../../internals/global-sweep.md) speed-up where Vin moves slowly with the duty (near Voc, and towards the Vin floor), 1..8; 1 = off (a ramp linear in duty). Bounded further by the sensor filter delay: none at low sample rates with long filters |
| `sweep_interval`    | s    | long  | 1800    | Period of the [global sweep](../../internals/global-sweep.md) (60..65535) |
| `sweep_verify`      |      | float | 0.10    | [Sweep verdict](../../internals/global-sweep.md#sweep-verdict): flag a sweep when a return-pass probe differs from the down-pass power at its maximum, or the settled landing power from the MPP it aimed at, by more than this fraction. A flagged sweep does not teach `pv_substrings` and can start a peak scan, or one re-sweep when it recorded one maximum and `pv_substrings` is 0. 0 = off; a negative value reads as 0 |
| `pv_substrings`     |      | byte  | 0       | Learned bypass-diode [substring count](../../internals/substring-count.md) of the partial peak scan (2..6, a larger value reads as 6), written by the converter after a shaded sweep; 1 = single peak (two verified single-maximum sweeps in a row): no scan, no re-sweep. 0 = learn again; a change takes effect at the next boot, and a count learned before then is not written over it, unless the file held 0 at boot |
| `scan_interval`     | s    | long  | 300     | Period of the [partial peak scan](../../internals/peak-scan.md) (0..65535); 0 = triggered scans only |
| `scan_trigger`      |      | byte  | 1       | 1 = also scan after a sustained change of Vin or power since the last scan or sweep |
| `scan_near_v`       | V    | float | 2.0     | Offset of the [near-point probes](../../internals/near-probe.md) at Vin ± this value at the start of each peak scan, or alone once per `scan_interval` when no scan candidate is left (0..25.5, 0.1 V steps). A side more than 0.5 % above both start readings moves the operating point there when the other side does not reach them, the start power held and no candidate wins ([near move](../../internals/near-probe.md#near-move)); 0 = off |

## Examples

To sweep once an hour and scan only on a trigger:

```ini title="tracker.conf"
sweep_interval=3600
scan_interval=0
```

On a bench board, an explicit `target_duty_cycle=0` boots into manual PWM at duty 0, as after `dc 0`, so the
converter stays off on power-up instead of sweeping:

```ini title="tracker.conf"
target_duty_cycle=0
```

From the console, set a key with `set-config` and reboot:

```
set-config tracker.conf sweep_interval 3600
restart
```
