*this document is an LLM generated placeholder*

# Standalone pmini dependency

The generic MTP2 implementations now live in the existing standalone pmini
repository. PMA2, telemetry schemas, transport batching, deadlines and raw/tamp
fallback remain here. This extraction does not change the wire format or defaults.

`third_party/pmini.lock.json` pins the exact upstream commit and SHA-256 of each
vendored file. The C++ wrappers retain existing build/test paths. Browser pages
load `pmini.js` before `teledec.js`; Node resolves it through CommonJS. Keep both
files together when distributing the config tool. The PMA2 decoder still enforces
its 8192-byte envelope bound before calling the generic MTP2 decoder.

The Python receiver has a separate pin in `etc/fugu/pmini.lock.json`: distribute
`pmini.py`, `_pmini_mtp2.py` and `PMINI-LICENSE` together. Its compatibility import
keeps existing `teledec.py` and receiver deployment APIs intact. Receivers already
running the old decoder remain wire-compatible and need no coordinated rollout.

To refresh a snapshot, check out the intended pmini revision, copy exactly the
source-to-path mappings listed in each lock file, and update revision and hashes.
Run upstream CMake/CTest and `tests/test_portable.py`, then fugu's native
`test/host-stub/pmini-tests.sh`, Python `test_teledec_pmini.py`, and config-tool
Node tests. Review changes to the generic codec independently of PMA2.

The upstream repository is [fl4p/pmini](https://github.com/fl4p/pmini), private
because its existing history includes vehicle-derived example profiles. Vendored
snapshots keep public firmware builds reproducible without private-repository
access. Publish upstream and fugu-py commits before the firmware integration.

## Extraction validation (2026-11-27)

Prepared from firmware `283c0248` and standalone pmini `47e3db9`, in isolated
clones. The generic native source/header and strict Python implementation were
copied unchanged. JS is the same MTP2 decoder with its PMA2-specific packet-size
cap removed and a standalone UMD export; PMA2 keeps that cap at its boundary.

- Standalone CMake/CTest native golden/invalid-input/append-CRC test passed.
- Existing standalone host run: 190 passed, 36 board/live tests deselected.
- Portable suite after adding fuzz: 4 passed, including deployed golden vectors,
  200 deterministic native round trips (including 128x64), every-bit CRC rejection,
  and 1000 CRC-valid mutation cases compared between Python and JavaScript.
- Portable suite also passed with ASAN/UBSAN native builds.
- Fugu native codec, PMA2 adapter, packet batching and MQTT host tests passed,
  both regular and ASAN/UBSAN builds. Python PMA2: 5 passed.
- Config-tool Node/jsdom suite: 393 passed, zero skips. Browser UMD dependency
  loading and website tool-copy packaging were exercised.
- Synthetic host benchmark (100x24 words, 1000 calls, `-O2`): 76-byte shard,
  38.3 us/encode. This includes no packet assembly and is not a device timing.

No new device flash, receiver deployment or full firmware build was performed.
The native wrapper cross-compiled warning-clean for ESP32 and ESP32-S3. The live
deployment remains unchanged.

## Review closure

Independent review verified codec/Python byte identity and reran portable,
PMA2 and browser-loader tests. It found that CMake Release disabled the inherited
assert-based native test. The test now explicitly keeps assertions active, and
CI runs the Release configuration. A deliberately corrupted golden compiled
with `-DNDEBUG` exits with an assertion failure; the correct golden passes and
reports 75 encoded bytes. Release CTest took 0.22 s on the host.

Test-check review: malformed inputs still fail explicitly; invalid dimensions
remain rejected at zero and the upper boundary; CMake invokes the real encoder;
the test checks exact wire bytes and the dependency manifests hash actual source;
no verification state is cached; host/cross-compile/device verification remain
distinguished above; the known-bad golden fails; assertions were restored rather
than removing the check. The native codec itself is unchanged.

## Refresh 2026-12-02 (pmini 522c420)

The encoder no longer reserves its worst-case buffers up front: on real telemetry
shards it used about a third of them, and fry/flat ran out of heap during encodes
(min-ever 392 B). Output is byte-identical on 259 replayed batches; upstream CTest,
portable tests (also ASan/UBSan) and `pmini-tests.sh` (also ASan/UBSan) passed.
The batch cap went from 2048 to 1536 bytes: host peak per pack 15.4 KB → 9.6 KB,
wire size +1.7 points (34.2 % vs 32.5 % of raw).

On target (bench S3, fleet options + vconv, ~22 min each, `pmini encode` stat line): old codec with
the 2048-byte cap: max heap drop per encode 22.2 KB, min-ever internal 5.2 KB / DMA 0.4 KB;
this refresh with 1536 bytes: 14.4 KB, min-ever 15.0 KB / 7.2 KB. The slowest encode stays
near 200 ms in both (wall time on the low-priority flush task).

## Local codec change 2026-12-08 (upstream 243b5fc, 2026-12-14)

The vendored `native/pmini_codec.{cpp,h}` differed from revision 522c420 until upstream took the change: the encoder
is heap-allocated with its histogram and dictionary scratch as members (off the caller's
stack), takes columns on demand through `pminiEncodeColumns` (`pminiEncode` wraps it),
writes rANS bytes straight into the output and reserves its symbol buffer instead of
growing it by doubling. Output is byte-identical by the upstream golden test (one 32 x 8 matrix) and a one-off
comparison of the saved fry/flat corpus in 148 batches of 1536 bytes (not a committed test); the
committed native replay checks round trips at 2048 bytes (111 batches), not byte identity.
fl4p/pmini 243b5fc carries the same files (upstream CTest, pytest and the sanitizer run pass);
`third_party/pmini.lock.json` points at it.

## Heap on target 2026-12-13 (bench139c)

Question: why internal free heap kept falling with pmini on (12-08: min-ever 7.6 → 4.9 → 1.96 KB, DMA 232 B,
282 tcpip alloc failures).

Evidence, 12-08 run (Influx `heap`/`heap_min` of bench139c, havan console log):

- No steady leak or growing container: the free baseline was flat (19.3 KB, then 13.9 KB for 1.4 h).
- It stepped down twice, exactly at the two `svc restart tele` (19:59:03 UTC −3.0 KB, 20:00:18 −2.4 KB).
  `onStop()` `vTaskDelete`d the flush task wherever it was, including mid-encode, and its heap stayed allocated.
- Points sampled during an encode (their `heap_min` is the local monitor minimum) show ~4.5 KB own use, as on
  the host. The 10 KB "max heap drop" adds other tasks' allocations during the 130–190 ms encode.
- The failed allocations were tcpip pbufs needing DMA-capable memory (caps 0x80c). Meanwhile ~7.7 KB of RTC fast
  RAM (INTERNAL − DMA free) sat unused: it is last in malloc's order, so the encoder took DMA DRAM.

Host: 600 batches of an mppt-shaped sparse stream through `TelePacketEncoder::pack()` return every allocation
after each batch (live bytes constant, 43–45 allocations per pack, peak 5.4 KB on 64-bit), now a check in
`pmini-heap-test.cpp`. The `pointsQ` blocks never shrink after a backlog, but the 12-08 baseline showed no such
step, so that stays a latent item.

Fix (5629de14, aac97c40, 9bbac4a1): the flush task parks between flushes and is deleted there (force-delete after 1 s, removed after review);
`HeapRtcScope` makes `operator new` on that task prefer RTC fast RAM during the pmini pack and the tamp
compression; `svc list` shows the encode stats with the DMA drop. A diagnostic build counted the allocations
inside the encode window: pmini 0 B in DMA memory (8.7 KB gross in RTC RAM), other tasks up to 13 KB of DMA,
largest single 1700 B by `wifi`.

A/B on bench139c (vconv + HA_BMS, fleet options, tele enabled=1 binary=1, fresh boot per half; INTERNAL /
DMA min-ever in bytes, free INTERNAL/DMA ~15.9/8.2 KB throughout):

| run | image | 30 min | 60 min | 90 min | 120 min | 150 min | alloc failed |
|---|---|---|---|---|---|---|---|
| A pmini=1 | 1680-gaac97c40 | 3248 / 1940 | 3112 / 1804 | 2900 / 1592 | 2768 / 1592 | 2224 / 1048 | 0 |
| B pmini=0 (tamp) | 1680-gaac97c40 | 652 / 72 | 652 / 72 | 652 / 72 | 652 / 72 | 652 / 72 | 66 (tcpip, DMA) |
| C pmini=0, tamp in RTC RAM | 1681-g9bbac4a1 | 1312 / 732 | 1312 / 732 | | | | 1 (wifi 1700 B) |

Gate (min-ever ≥ 10 KB, DMA ≥ 4 KB, no trend, no alloc failure, ≤ 3 KB worse than pmini=0): A has no free-heap
trend, no alloc failure and is better than B, but fails the absolute min-ever limits; B fails them too, and its
DMA min-ever was 844 B at 43 s uptime, so this bench config (BLE, HA client, vconv) cannot meet them with
telemetry on. pmini encode max 188–223 ms (12-08: 131–170 ms; RTC RAM is slower). Three `svc restart tele`
moved the baseline by −20 B (12-08: −2.4 to −3.0 KB each). teleflush STKFREE: 1652 B with pmini, 2640 B without.

Codex review 12-13 (fixed after the A/B, not re-run on the bench): a forced delete mid-send could leave lwIP
using the task's freed stack (no tcpip core locking), so a task that does not park within 1 s is now kept and the
next start refuses until it parks; the per-encode `heap_caps_monitor_local_minimum_free_size_*` allocates and
asserts on failure, replaced by the change in min-ever free across the pack (`svc list` now shows that sum);
the scope selector and stop flags are atomics. Blocks allocated inside the scope (pending packet strings, the
SID map) can stay in RTC RAM after it ends. operator new returns malloc's 4-byte alignment where C++ asks 8,
as libstdc++'s did before.

Not verified: fry/flat, a run longer than 2.5 h, the kept-busy-task path, the bad_alloc path inside pack(), C beyond
1 h.

## fry trial 2026-12-14 (stopped at the first reading)

fry on 1728, midday (~230 W), tele binary=1; before: INTERNAL min-ever 12196 B, DMA 8024 B (flat, control, on 1738
= 1728 + a meter change: 12008 B). `pmini 1` + `svc restart tele` at 13:41 UTC: after 55 batches INTERNAL min-ever
9720 B (pmini's own counter: -2472 B, all in the first two encodes), DMA min-ever 8020 B (pmini DMA drop 0).
The pre-set stop rule (INTERNAL min-ever < 10240) fired; reverted to pmini=0 at 13:42, no watcher installed.
On the S3 RTC fast RAM carries MALLOC_CAP_INTERNAL (`heap/port/esp32s3/memory_layout.c`), so the INTERNAL
drop is mostly pmini's scratch in the RTC pool it was moved to; the DMA pool, where the 12-08 failures were,
did not move. A rerun gated on DMA min-ever (and INTERNAL less the RTC pool) is a decision for Fab.

## fry trial 2 2026-12-14..16 (DMA gate)

RTC fast RAM's caps (`memory_layout.c`): RTCRAM at priority 0, DEFAULT|8BIT|INTERNAL at priority 2, never DMA.
Any plain malloc falls back to it once DIRAM cannot serve; DMA allocations never land there. DIRAM is part of
INTERNAL, so DMA min-ever >= 4 KB also leaves a non-DMA allocation >= 4 KB: the DMA floor covers both, INTERNAL
stays only as a backstop (7168 B). Watcher verdict gap moved from INTERNAL to DMA (70763edf).

`pmini 1` + `svc restart tele` on fry at 14:13 UTC (fry up 13.9 h, lows include the first trial: INTERNAL 9172,
DMA 7472 B; flat on 1738 up 1.2 h: 13364 / 9192 B). havan `pmini-trial.timer` every 30 min to 12-16 14:13 UTC,
log `~/pv/pmini-trial2.jsonl`. First reading 14:15: fry 8432 / 7472 B (pmini -740 B, DMA -0, 247 batches, max
pack 166 ms), teleflush stack free 1664 B (pmini=0: ~2660); flat 13240 / 9068 B.

Trial 2 ended 12-14 16:50 UTC, confounded: another session OTA'd 1755 (app + bootloader) to fry at 16:33, and right
after the bootloader write fry logged `alloc failed 1700 B caps 0x1800 task wifi`; flat (pmini=0) logged the same
failure after its own bootloader write at 16:44. Lows before the OTA (2.3 h, pmini on): fry 7916 / 6956 B, flat
11924 / 7752 B.

## fry trial 3 2026-12-15 (stopped at the first reading)

fry on 1755, up 16.3 h, before: INTERNAL min-ever 9016, DMA 7520 B. `pmini 1` + `svc restart tele` at 08:57 UTC
(26 h planned). First reading 08:59: INTERNAL 6388 (< 7168 backstop), DMA 5152 B; pmini's own counter -260 B,
DMA -0, 236 batches. Reverted by the watcher. pmini's counter covers only the pack; the 2.4 KB DMA drop in those
2 min is unattributed (tele restart, the watcher's own reads, or something allocating on top of pmini's persistent
state). Watcher timer disabled.

## Heap-low attribution on bench139c 2026-12-15

Bench image = A2 flags (vconv_s3 + HA_BMS + EXTPORT) + `CONFIG_FUGU_HEAP_LOWS` (branch `heaplow-diag`): the heap
alloc hook records each allocation after which DMA or INTERNAL free is below every earlier value since
`heap lows reset`, with task and 4 caller PCs. tele binary=1, ftp, scope on as on fry. Two runs of the same 9 steps
(idle, the watcher's reads, set-config alone, tele restart, pmini on + 10 min, pmini off).

- Every recorded new low is Wi-Fi traffic (`esf_buf_alloc_dynamic` via `wifi_malloc`, 1700 B, in bursts of 1-3,
  with lwIP pbufs) or a conf write: `set-config` makes picolibc allocate a 4096 B stdio buffer (`fwrite`,
  loopTask) while the file is written, two for a write that reads first.
- pmini never appears: its scratch goes to RTC RAM, not DMA. Steps with pmini on look like steps with it off.
- fry trial 3's 2.4 KB DMA drop in 2 min fits `set-config tele.conf pmini 1` (4 KB buffer) plus a Wi-Fi burst,
  both present without pmini.
- The bench's DMA min-ever reached 804 B (INTERNAL 1376 B) within minutes of boot with pmini off, but no hook
  record went below 4724 B and none was skipped with the cache off, so that low comes from a transient the
  post-allocation free does not show (e.g. a realloc that moves inside one heap call). A variant that records
  min-ever drops instead (on the branch, QEMU-booted) has not run on the bench yet.

Not verified: fry/flat (no hook there), the 804 B transient's source.

## 128 B stdio buffer + min-ever variant, bench139c run 3 2026-12-15

Image `fry-brk1-1812-g47353e9a` (A2 flags + `CONFIG_FUGU_HEAP_LOWS`, min-ever recorder, `smallBuf()` on conf,
stats, staging, CA and console file opens; boot-guard record 8 B to match the bench's Dec-11 bootloader). Same
fry-like services. Steps: boot, 10 min idle, set-config, get-config, tele restart, the watcher's reads, 10 min idle;
each ends with `heap lows reset`. Log `/tmp/heaplow/run3.log` (not kept). Reviewed by Codex the same day.

- The conf read's stdio buffer is now 128 B (`__bufio_buffer_allocate_locked`, seen twice). Opening a conf file
  requests 664 B littlefs fd (path-length dependent) + 76 B FILE + 92 B lock + 128 B buffer, freed at close.
- None of the 139 retained records is a 4096 B request. That does not prove there was none: the hook keeps only
  allocations that set a new minimum, the ring kept 139 of 528, and a 4 KB allocation with enough free heap
  leaves no record.
- The write path was not exercised: `set-config tele.conf pmini 0` found the value already 0 and skips the write.
  The 128 B buffer on writes is covered by the code change only. FTP (RETR/APPE/STOR) got `smallBuf()` afterwards:
  its 1024 B reads and writes of 128 B or more bypass the stdio buffer (picolibc fast path), so only small `recv`
  chunks are copied; not measured on hardware.
- Recorded min-ever drops come from Wi-Fi buffers (`wifi_malloc` -> `esf_buf_alloc_dynamic`, 1700 B, up to 4 in
  1 ms), the MQTT TLS transport's `select()` (168 + 24 B), lwIP pbufs, `std::string`s in loopTask (513/445 B),
  conf parsing, and smaller ones (NimBLE, `String` in teleflush, timers). The IDF minimum is a sum of per-region
  historical minima, so a step's minimum need not come from one simultaneous load, and the recorded caller is the
  allocation that observed the drop, not necessarily the cause.
- Lowest DMA min-ever per step: 6724 (boot), 4780, 7212, 4676, 3244 (tele restart), 8852 (watcher reads), 3020
  (idle) B. Two steps are below the 4 KB DMA gate of trial 2.
- The 804 B low of runs 1-2 is still unattributed: in run 1 it appeared during idle before any conf command (boot
  868 B), and run 2 continued the same boot. The earlier recorder tracked current free, a different measure.
- `heap lows reset` prints its reset values after printing the old ring, so they already include drops from the
  reply (get-config step: printed 4160 B). How much the console's own MQTT replies lower the minimum is not
  measured.
- Recorder limits: bench-only, 2.9 KB of static arrays (bench minima are not fleet minima), unlocked threshold
  reads, ISR allocations carry the interrupted task's name.

Landed on main 83e33593 (smallBuf + `CONFIG_FUGU_HEAP_LOWS`, off by default). fry/flat get the 128 B buffer with
their next OTA; not measured there. Open: a real conf change and an FTP transfer with 4096 B requests counted
directly (not via the minimum), and reset snapshots taken before the reply.

## Allocations >= 2 KB and TCP window A/B, bench139c run 4 2026-12-16

The recorder now also lists every allocation of 2048 B or more (count + last 8), and the reset snapshot is taken
before the reply is printed. Image A = main 1916d563 with A2 flags + `CONFIG_FUGU_HEAP_LOWS`; image B = A with
`LWIP_TCP_WND_DEFAULT` 5760 -> 2880 and `ESP_WIFI_RX_BA_WIN` 4 -> 2. Same fry-like services on both. Steps: boot,
5 min idle, two real conf writes (`tele.conf log_level` warn, then info), FTP 3x (24 KB STOR + RETR from havan),
10 min idle. Logs `/tmp/heaplow/run4A.log`, `run4B.log` (not kept).

- Successful allocations >= 2048 B after boot (hooked, scheduler running, cache on; all skip counts 0): 0 on
  both images, through both conf writes, six FTP transfers and the idle steps. The boot interval's 28 are init (NimBLE, Wi-Fi, task stacks); its one 4096 B after boot is the teleflush
  task stack (`TelemetryService::onStart`), not a stdio buffer. A file write at ~730 s (path not in the stack)
  took a 655 B littlefs fd and the 128 B buffer (`fwrite`).
- FTP gives the deepest DMA low on both images, with Wi-Fi buffer pressure: on A, DMA free fell 9884 -> 1220 B
  within 52 ms over several 1700 B Wi-Fi buffers (`esf_buf_alloc_dynamic`); the min-ever reached 640 B 4.2 s after
  the first drop. The min-ever sums per-region minima, frees and socket backlog are not recorded, and the probe
  mixes STOR and RETR, so "RX piles up faster than loopTask drains it" is plausible but not shown. Candidate for
  the earlier sub-1 KB lows; not shown for those runs.

DMA min-ever per interval [B]:

| Step | A (5760 / BA 4) | B (2880 / BA 2) |
|---|---:|---:|
| boot (includes one FTP probe on A) | 308 | 4824 |
| idle 5 min | 3100 | 5776 |
| set-config warn | 2484 | 7524 |
| set-config info | 2660 | 5420 |
| FTP | 640 | 888 |
| idle 10 min | 2276 | 5504 |

FTP throughput (3 rounds, KB/s): upload A 47/42/41, B 31/36/27; download A 104/101/103, B 97/103/76. OTA
download (device-reported, one each): A2 77, A 72, B 67 KB/s.

- B lifts the non-FTP lows by 2.7-5 KB but the FTP low only by 248 B, and costs ~28 % FTP upload. Deferred:
  one run per image, both settings changed together, boot intervals not comparable (A had an extra FTP probe), so the gain is not shown to repeat.
- One run each, on the bench build (3.8 KB of recorder arrays, vconv, HA BMS, EXTPORT); fry/flat on 1837 read
  20.5 / 21.4 KB DMA min-ever after 8.8 h, without an FTP upload in that time.
