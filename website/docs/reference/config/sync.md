---
title: sync.conf
sidebar_position: 16
---

# sync.conf

`sync.conf` configures both ways of locking the MCPWM switching clock of several converters: wired
sync over a sync wire, and beacon sync (the `bsync` service) to a shared timebase recovered from
sniffed 802.11 beacons. See [Switching-clock sync](../../development/sync/index.md).

## Wired sync

These keys need a build with `CONFIG_FUGU_WITH_WSYNC` and the MCPWM gate driver. The firmware reads
them at boot, so reboot after `set-config`. The sync pin is `board.conf::pwm_sync_pin`. See
[Wired clock sync](../../development/sync/wired-sync.md).

| key               | unit | type  | default | description |
|-------------------|------|-------|---------|-------------|
| `wired_role`      |      | enum  | none    | `none`, `leader` (emits a TEZ pulse on `board.conf::pwm_sync_pin`) or `follower` (phase-reloads its timer from that pin). Another value fails setup; a build without wired sync only warns |
| `wired_phase_deg` | °    | float | 0       | Leader only: pulse offset from its TEZ as an angle (= follower period-start shift; `180` for interleave), within ±360. Ignored on a follower (reload fixed at 0) |
| `wired_phase_ns`  | ns   | float | 0       | Leader only: additive trim on `wired_phase_deg` for wire and receiver propagation delay (a time, so it does not scale with `pwm_freq`), within ± one PWM period |

## Beacon sync

The `bsync` service exists only in `CONFIG_FUGU_WITH_BSYNC` builds, which need NETW and MCPWM. See
[Beacon clock sync](../../development/sync/beacon-sync.md).

Sniffing is receive-only (no association or TX), so sync also works while Wi-Fi is "off" for
precision measurements. All participating devices must point `bssid` and `channel` at the *same* AP.

`enabled` and `log_level` belong to the `bsync` service, not to wired sync. See
[Service architecture](../services.md#per-service-conf-file).

The service reads the keys below when it starts, so `svc rs bsync` applies a change. A missing or
malformed `bssid`, or a `channel` outside 1–14, fails the start. It also refuses to start on a
wired-sync follower or while a `pwm-freq` change is pending, and while it runs it refuses `pwm-freq`.

| key         | unit | type   | default | description |
|-------------|------|--------|---------|-------------|
| `bssid`     |      | string | —       | Sync AP BSSID `aa:bb:cc:dd:ee:ff` (required; same on all devices) |
| `channel`   |      | int    | 1       | Wi-Fi channel of the sync AP, 1–14 (used only while unassociated) |
| `phase_us`  | µs   | float  | 0       | Per-device target phase offset on the shared grid (interleaving) |
| `bw`        |      | float  | 1.0     | Loop-bandwidth scale, clamped to 0.05–4: lower = less phase breathing, slower lock |
| `kp`        |      | float  | 5e-6    | Servo P gain, period-ticks per phase-error-tick (×bw) |
| `ki`        | 1/s  | float  | 2.5e-7  | Servo I gain, steady-state crystal-offset trim (×bw²) |
| `hw_only`   |      | bool   | 0       | Accept only full-IE (hw TBTT) beacons; drops short injected frames |
| `enabled`   |      | bool   | 0       | Start the `bsync` service at boot |
| `log_level` |      | enum   | info    | Verbosity: `error`, `warn` or `info` |

## Older keys

Earlier firmware read the wired-sync keys from `converter.conf` (`sync_role`, `sync_phase_deg`,
`sync_phase_ns`) and the beacon keys from `bsync.conf`. A key left in either place fails setup
and names its new place, unless `sync.conf` holds the same value; then setup only warns.
`etc/migrate_side_keys.py` moves them: `dir` for a conf directory, `live` for the console commands
that migrate a running board in two steps around the update.
