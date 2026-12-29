*this document is an LLM generated placeholder*

# MCPWM force latch vs. the INA226 OV alert ISR (2026-12-29)

Open after the HS-short clamp OV fix (sticky `ovOff`, re-checked after the LS-driving writes). Only matters with `sensor.conf ina226_ov` on
(off on fry and flat) and, for the clamp parts, `board.conf hs_clamp=1` (default 0, set in no config).

## Findings (third Codex review of the clamp fix, verified against IDF 6.0.3)

1. **Force-register RMW race (high).** Both generators' continuous-force fields share one 32-bit register
   (`gen_force`); `mcpwm_ll_gen_set_continue_force_level()` does bit-field read-modify-writes
   (`esp_hal_mcpwm/esp32s3/include/hal/mcpwm_ll.h`). A task-side force write (`drvShutdown()`, `forceLevels`,
   `forceHsLow`, `clearForce`) interrupted by the alert ISR's `forceShutdown()` writes back the stale field and
   undoes the ISR's force on the other generator. Affects normal switching too, not only the clamp.
2. **Start races the alert (high).** `pwmPerturb()` enabling clears `ovOff`, then `clearForce()` releases the force
   latch unconditionally (`src/converter/buck.h` ~462). An alert in between is undone; the converter switches until
   `protect()` consumes `g_hwOvTrip` on the next sample.
3. **Transient LS drive (high, second review).** A `disable()`/`lsPulse()` that read `ovOff` before the ISR can
   drive the LS after the ISR's force-off until its re-check; from core 0 (preemptible) that is unbounded. A
   spinlock around only the LS-driving writes (tried, ad9d97ff) does not close it because of 1., adds a blocking
   sink to `disable()` on the RT path (`rt_callgraph.py`), and its section ran from flash (`lsPulse()` not IRAM).
4. **Trips without the hook (low).** An alert before `g_hwOvIsrHook` is installed (`setup.cpp`), and the polled
   AFF path in `pollConversion()` (`ina226.h`, `if (me & 0x10) g_hwOvTrip = true;`), set the trip without the
   force-off or `ovOff`.

## Proposed design

- Move the latch into `McpwmDriver`: one `portMUX_TYPE`, a `forcedOff` flag, and every force write through it
  (`IRAM_ATTR`, noinline; the critical section is a new RT sink, update `main/rt_reach.baseline` deliberately). `isrShutdown()` sets the flag and forces both low; `forceLevels`/`forceHsLow` refuse
  while it is set; only `releaseForStart()` clears flag + force in one locked step (replaces the enabling
  `ovOff.store(false)` + `clearForce()`).
- `ovOff` stays for LEDC and the clamp decisions.
- Polled AFF calls `g_hwOvIsrHook` like `ovLost()`; install the hook before `armOv()`.
- Check with `etc/rt_callgraph.py check` and the IRAM symbol set.

## Validation

Touches every `disable()`/start of the fleet's gate driver: bench139c first (MCPWM, `ina226_ov` on, alert pin
driven by an over-voltage on the bus, scope on HS/LS gates), then the sims (`hs-*`, protection scenarios).
