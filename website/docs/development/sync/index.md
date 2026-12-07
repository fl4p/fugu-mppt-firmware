---
title: Multi-converter sync
sidebar_position: 1
---

# Multi-converter sync

:::note Experimental
Multi-converter clock sync is a development feature with no production use case yet. It is kept for
experiments with interleaved or paralleled converters.
:::

Several converters on the same bus can phase-lock their MCPWM switching clocks. They can lock wirelessly from
Wi-Fi beacons (`bsync`, µs-class) or over a sync wire (`wsync`, ns-class).

## Why

Free-running converters switch at slightly different frequencies (crystal tolerance, tens of ppm), so their
switching nodes beat against each other. Locking the clocks gives two results:

- Zero average frequency offset between converters, so no beat.
- A fixed, configurable phase between converters, e.g. 180° for interleaved operation.

## Requirements

Both methods need the MCPWM gate driver (`CONFIG_FUGU_WITH_MCPWM=y`, the default gate driver on the ESP32-S3) and
identical `pwm_freq` on all converters. See [MCPWM driver](../../internals/pwm-drivers.md).

The console command `sync on|off|forced` is unrelated: it switches synchronous rectification. The clock-sync
diagnostics are `svc list` (bsync status) and `wsync` (wired sync).

## Methods compared

The following table compares the two methods.

| | Beacon sync (`bsync`) | Wired sync (`wsync`) |
|---|---|---|
| Kconfig | `CONFIG_FUGU_WITH_BSYNC` (default `n`, needs `FUGU_WITH_NETW` + the MCPWM gate driver, the S3 default) | `CONFIG_FUGU_WITH_WSYNC` (on in this repo's `sdkconfig.defaults`; bare Kconfig default `n`; needs `FUGU_WITH_MCPWM`). See [build options](../../guide/getting-started/build-options.md) |
| Timebase | TSF timestamps of 802.11 beacons from one shared AP, received RX-only | Pulse from a leader converter, locked to its timer TEZ |
| Actuation | Software servo (1 Hz) trims the period by dithering it between P and P+1 | Hardware: the follower reloads its timer counter on each sync edge |
| Relative phase | ~±1–3 µs; ±0.5 µs p2p with a dedicated beacon node | Up to one timer tick (6.25 ns) |
| Wiring | None | AC-coupled sync wire and a GPIO per board |
| Configuration | [`sync.conf`](../../reference/config/sync.md): `bssid`, `channel`, `phase_us`, `hw_only`, `bw` (`kp`, `ki`), `enabled` | [`sync.conf`](../../reference/config/sync.md): `wired_role`, `wired_phase_deg`, `wired_phase_ns`; `board.conf` `pwm_sync_pin` |
| Radio | Sniffs beacons receive-only; keeps the receiver on after `wifi off`. An associated STA link stays up and pins the channel unless `wifi off` | Not used |
| Suited for | Frequency lock and coarse phase, no wiring | Degree-level phase, e.g. interleaved current sharing |

The diagram shows the clock source of each method.

```mermaid
flowchart LR
    subgraph bsync
        AP[AP or beacon node] -. beacons .-> A1[converter A]
        AP -. beacons .-> B1[converter B]
    end
    subgraph wsync
        L[leader] -- sync wire --> F[follower]
    end
```

## Beacon sync

Each converter sniffs the beacons of the same access point. The hardware stamps both the AP's TSF timestamp (at
transmit) and the local arrival time, so the AP's clock serves as a common view. The AP's own crystal error cancels
between receivers. An alpha-beta filter tracks offset and drift, and the servo feeds the measured drift forward
into the period trim. When beacons go stale (> 3 s), the servo coasts. It never reports lock without a fresh
timebase.

A busy household AP next to a switching converter delivers only a fraction of its 10 beacons/s. A dedicated
beacon node (a minimal ESP32-S3 softAP on a quiet channel) gives the full rate and better stability.

The following pages cover beacon sync in detail:

- [Beacon clock sync (bsync)](beacon-sync.md): mechanism, setup, measured performance
- [bsync Beacon Node](beacon-node.md): the dedicated beacon source

## Wired sync

One converter is the `leader` and emits a ~1 µs pulse once per period. `follower` converters reload their timer to 0
on its rising edge, so a follower never runs free for more than one period. The follower period is 2 ticks
shorter than nominal, so the sync only ever truncates an already-wrapped period and the gates keep their normal
dead-band. The phase offset is set on the leader.

:::danger
The sync edge acts on the low-side gate only, so an arbitrary-phase jump does not land in a clean period start.
Qualify the wire before arming a follower. See [Wired clock sync](wired-sync.md) for the coupling circuit and bench
checklist.
:::

The following page covers wired sync in detail:

- [Wired clock sync (wsync)](wired-sync.md): configuration, coupling circuit, USB-pad variant

## Combining both

`bsync` and `wired_role=follower` are mutually exclusive. The `bsync` service refuses to start on a follower. Run
`bsync` on the leader, or in wireless-only setups.
