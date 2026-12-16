*this document is an LLM generated placeholder*

# Late-cell-frame cap without Vout authority: rework parked (2026-12-16)

## Goal

`charger.h` caps bulk charging at the bus + 0.1 V when the BMS cell frame is late (`cellLateCap()`). On origin/main
(c3db7668) a converter **without Vout authority** keeps any finite pin, so a frame that goes late there leaves
`Vbat_max` (29 V, 40 A in the host test). Branch `late-cap-no-authority` (8e2f4a6c) followed the bus every tick;
its review found stranding on a falling bus, a reset float glide and a warning per tick.

## Revisions on branch `late-cap-latch` (local, 34f3f35c on c3db7668)

| Rev | Change | Codex verdict |
|---|---|---|
| 1 | No-authority branch caps once per frame (`_lateCapTicks`), re-caps when the pin sits at `Vbat_max − 0.01` | reject: authority flip in a dip strands both at 25.6 V; 10 mV sentinel; 0 V reading leaves 29 V/40 A; a later hold replaces the cap; 0.3 A current cap on regaining the bus |
| 2 | One latch `lateCapV()` per frame for both branches, first bus reading > 0.5 × `Vbat_max`, unlatched stale limit before; release clears it | reject: losing authority undoes an EOC correction (27.08 → 27.40 V); current cap classified by the wrong event |
| 3 | No-authority branch keeps `min(pin, cap)`; it arms `_lateIlim` = half `Iout_max()`; frame stamp read once | hold: see below |

Host tests: 9 late-cap tests, all reproduce review sequences; rev 3 passes the suite; origin fails 8 and rev 1 fails 6 of the first 7,
rev 2 fails 3 of all 9. mppt-sim (207 scenarios `--affected src/charge/charger.h`, pgx93): revs 1 and 2 pass; rev 3 not run
to the end (stopped when parked).

## Open findings (Codex pass 3)

1. **Lost release, high direction.** PSU mode late at 28.5 V; RT `releaseVoutPinning()` (PSU off) between the bus
   read and the latch store keeps 28.6 V for the rest of the frame. Needs PSU mode (not used on the fleet). Same
   window can attribute a cap to a frame that arrives during the store.
2. **Stale ramp inherits a hold pin.** The stale path reads `lateI` as "the pin is the late cap"; with `_lateIlim`
   armed by the no-authority branch, a hot-hold seed (27.7 V) carries into the 600 s stale ramp (27.68 vs 27.38 V at
   189 s). Regression against origin.
3. **`_lateIlim` survives pack detection** (charger update skipped), so a new late frame keeps the old current cap.
4. **One 0 V reading at the late edge** sets the pin to the unlatched fallback 26.2 V, which `min(pin, cap)` keeps
   after the bus recovers, also past expiry while the bus stays above the fallback.
5. **Holds and releases still erase EOC corrections** within one frame (pre-existing mechanism).
6. **Authoritative bulk writes `Vbat_max` to the shared pin before the cap** inside one update; RT can read it
   (pre-existing).

Bounded low-side cases accepted for now: a `vout_avg` contaminated by idle readings (pack re-detect) gives a low cap
until the next frame or expiry (≤ ~158 s); PSU-off leaves the pin released until the next LF update (pre-existing).

## Design problem

Holds, EOC feedback, releases (some on the RT core) and the late cap all write `vpack_pin`, and each later reader
infers provenance from its value or from `_lateIlim`. A redesign would apply the late cap as its own limit in
`Vout_max()` (as `_lateIlim` is in `Iout_max()`), owned by the LF task, with the current cap keyed to the same frame
stamp. Not started (Fab, 2026-12-16: park).

## Records

- Codex logs: session scratchpad `codex-review-latecap{,2,3}` (not kept).
- Tests: `test/host-stub/charger-term-test.cpp` on `late-cap-latch`, `test_late_cap_*`.
