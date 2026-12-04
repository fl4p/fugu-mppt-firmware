*this document is an LLM generated placeholder*

# Peak-scan log field check, 2026-12-04 (fry, flat)

Read-only. Nothing was sent to the devices. Window: 2026-12-04 00:00 to 14:00 UTC (day still running). Daylight scans
start at 07:45 (flat) and 07:48 (fry). Sources: havan `pv/fugu_console.log.1` + `pv/fugu_console.log`,
`~/pv/near/2026-12-04.jsonl`.

## Firmware

- Both ran `fry-brk1-1473-gf48932fa` until midday. Then both were OTA'd to **`fry-brk1-1487-g293ec814`**: flat at 12:46,
  fry at 12:51 (`ota-owners.jsonl`, both `ok, VALID`). Between f48932fa and 293ec814 there is no change to
  `src/control/peak_scan.h` or `mppt.cpp`, so the scan logging is the same on both builds.
- Other resets: flat got a commanded `restart` at 12:35:33 (`hn`, `hostname`, `restart` from another session;
  `reset reason: SW`). No other boots.
- Other sessions ran `dc 0` + `measure-coil l0 [f=21500]` and then `mppt` on fry (09:41 to 09:43) and on flat
  (09:42 to 09:44).

## Results

| Check | fry | flat |
|---|---|---|
| `scan near` lines (log = jsonl, raw text identical) | 73 = 73 | 75 = 75 |
| Ratio tokens not `x<int>.<3 digits>` / `x0.000` | 0 / 0 | 0 / 0 |
| Near ratio range | 0.861 to 1.036 | 0.939 to 1.047 |
| `+2.0V n/a` (probe out of range, expected) | 6 | 1 |
| `scan: P` verdicts (`moving` / `heat`) | 41 (2 / 1) | 36 (1 / 2) |
| `scan: all` lines, each right after its `P` line, probe count equal | 41/41 | 36/36 |
| Ended early: `ended by sweep` | 3 (1 in near, 2 in probe) | 1 (in probe) |
| Ended early: `aborted` / `reset` / `timed out` / return pass | 0 / 0 / 0 / 0 | 0 / 0 / 0 / 0 |
| Longest daylight gap between scan events | 12 min (08:40 to 08:52) | 11 min (09:38 to 09:49) |
| ADC stall / no sample / `Loop latency high` / ina22x timeout / panic | **none** | **none** |

1. **Near probes: pass.** Every line matches the full format, including the suffix order `drift`, `near only`,
   `moving ±`. The jsonl's `minus`/`plus` equal the log tokens for all 148 records. Examples:
   flat 07:45:24 `-2.0V x0.945, +2.0V x1.032, ref 10.7->10.5 W, drift`; fry 09:28:01 `x0.980 / x0.972`;
   flat 10:10:49 `x1.006 / x0.965, near only, moving -`.
2. **Ended-early lines: pass.** All four come within 1 s after `power-doubled sweep & sensor calibration` and
   `Start sweep`, one per scan, never twice. Each start V is plausible:
   - fry 07:48:31, 54.7 V, in near: the scan was still in its near phase, so no near line came before it.
   - fry 07:58:09 (62.3 V) and 08:19:24 (62.4 V), in probe: each comes right after that scan's `scan near` line at the
     same v0.
   - flat 07:59:52, 67.0 V, in probe: there is no near line, which matches the code. At 07:54 the +2 V point (64.1 V)
     was already above 0.95·Voc, so at 67 V both near points were out of range (`armNear` gives rv[0] NAN, so
     `logNear` is skipped).

   Observation: flat ran at about 27 W on the high-V local peak (65 to 67 V). The preempting sweep found 58.5 W at 41.2 V.
   This is the morning wrong-peak case. The power-doubled sweep caught it before the scan reached its lower probes.
3. **`scan: all`: pass.** Present after every verdict with the same probe count. It is parsed by `sweep_surface.py`
   **at origin/main** (see the tooling note below).
4. **Gaps: pass.** No gap over about 12 min while converting. The flat 12-02 symptom did not recur.
5. **Errors: none.** The only `ina22x` lines are the self-test summaries from `sensor` commands (fry 12:05, 12:55)
   and from the OTA boot (fry 12:53:27). All show `read failures 0`.
6. **sweep_surface** (origin/main c706e211, `MPLBACKEND=Agg`):
   - fry: 17 sweeps, 2297 operating points, **75 scan probes, 3 scans ended early, 140 near probes**
   - flat: 18 sweeps, 2343 operating points, **63 scan probes, 1 scan ended early, 149 near probes**

   These counts match the log: fry 28×2 + 10×1 + 3×3 = 75 `all` probes, flat 27×2 + 9 = 63. Near probes = 2 × lines
   − `n/a` (146 − 6, 150 − 1). Both HTML files have a `scan ended early` trace (symbol `x`, `#dc2626`), the
   `scan probe (stay|moved)` traces and `near probe`. Output: `/tmp/sf-fry-1204.html`, `/tmp/sf-flat-1204.html`.

## Tooling note

The shared main checkout was 43 commits behind origin/main and still had the pre-575864ed `sweep_surface.py`. Run from
there, it reports **41 / 36 scan probes and 0 scans ended early**. Its grep and regexes know neither the
`scan: all` line nor `ended by sweep`, so it plots only the best probe of each scan and no red x. The parser
on origin/main (6f0aba59, 575864ed) already handles both. **No code fix is needed**: run it from an up-to-date checkout,
or realign the shared one (`etc/realign-checkout.py`).
