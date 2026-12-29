// Host closed-loop simulator: the real RT control path (ADC_Sampler + Sensor filters, MpptController
// protect()/update(), PD controllers, tracker, SynchronousConverter) driving the VirtualConverter
// plant through the firmware's own vconv ADC backend (adc/vconv.h) and PWM driver (pwm/vconv.h), as
// on a CONFIG_FUGU_WITH_VCONV build. loopRT/loopRTNewData/stopAndBackoff and the low-frequency
// control work of loopLF (lfControl, lfWatchdog, lfStuckWatchdog) are replicated from main.cpp.
// Time is simulated: every ADC timer tick (1 / vconv.conf::adc_freq, quantized to 1 MHz like the
// gptimer) advances esp_timer_get_time() and steps the plant once (ADC_VConv::hasData).
// Config: config/lab/vconv_mock/conf is copied to /tmp/mppt-sim-XXXXXX/littlefs/conf and read from
// there through the /littlefs fopen redirect (esp/sim_prelude.h); converter.conf mode psu -> mppt,
// per-scenario keys appended to vconv.conf / limits.conf. Stubs: test/host-stub/esp/.
//
//   test/host-stub/mppt-sim.sh [scenario ...]   # builds /tmp/mppt-sim.<checkout cksum> (or $OUT), runs the scenarios (default all)
//   /tmp/mppt-sim <scenario>   # sanity | a | b | c | d-cloud | d-cloud-ramp | d-bus04 | d-bus08 | d-bus12 |
//                              # d-noise | e | e-bleed; suffix -p0 = limits.conf reverse_current_paranoia=0
//                              # e*: battery open at 60 s, back at 180 s: on within 5 s ("== RECONNECT")
//                              # shade | shade-cv: half-shaded string (two peaks)
//                              # idle-wake: start refused only by InhibitIdle while Vin rises (armed sweep and not)
//                              # bat-auto: charger.conf vout_max=auto, 26 V pack: no switching before detection, then 8 cells
//                              #   (28.8 V) and MPPT; -nobat (output open, divider load: C_out decays from 27 V), -gap (17 V): never detected,
//                              #   never switching, also not with a manual duty from 60 s
//                              # bat-auto-swap: 8-cell pack charging, removed, a 4-cell pack: re-detected as 4 cells;
//                              #   bat-swap-explicit: the same with vout_max=29, the count untouched
//                              # ov-persist: charging at 26 V, then the pack at 30.5 V (above the 29.87 V OV threshold):
//                              #   manual duty, repeated Vout-OV trips keep the configured vout_max=29; bat-auto-ov: the
//                              #   same with vout_max=auto: the pack is cleared, no switching until detected again;
//                              #   bat-auto-ov-vset: a `vset`, a swap to 4 cells, then the same at 15.5 V: cleared
//                              # manual-bf-off-p0: `dc` ramped to 0 opens BF; ov-after-idle: one OV after 60 s idle is not persistent
//                              # psu-boost-dark: fry in boost, battery in, dark PV string out, `psu` 32..80 V (SIM_DWELL)
//                              # psu-boost-cold: the same, `psu 32` from the night state: string at 6.85 V, battery behind the open backflow switch
//                              # psu-boost-cold-ho: its gate pumped from HO (in_bf_ho), so only HS pulses close it (board.conf bf_pump)
//                              # psu-boost-cold-ho-short: the HV side shorts on the first pump tick; the pump must stop before BF closes
//                              # pvemu-buck: mode=pvemu (Isc 4 A, Voc 38 V) on a buck from 72 V into 40/15/8/5/40 ohm (SIM_DWELL,
//                              #   SIM_PV_TRACE=s traces each step): Vout on the curve at the load-line crossing
//                              # hs-short, hs-short-bfclosed, hs-cal, hs-dawn, hs-dawn-nozero: HS-short check
//                              # bf-ok, bf-open, bf-closed: `selftest bflow` (vconv.conf bflow_model=1)
//                              # bf-daily-flat: the daily run from MPPT at ~160 W in CCM on flat's plant
//                              # mc-flat: `measure-coil l0` entered from MPPT at ~160 W in CCM on flat's plant
//                              # mc-flat-lowf: the same at 22 kHz (the sweep after `f=`, not the switch to it)
//                              # mc-flat-ramp: the same entered by the `dc 0` ramp-down (SIM_MC_RAMP=1)
//                              # mc-flat-f20 / mc-boost-dark-f20: a 48.6 uH coil at 20 kHz (f= under the 1 ohm floor)
//                              # mc-flat-ton: the same with a plant HS on-time offset of -100 ns (vconv.conf t_on_ofs)
//                              # mc-boost-dark: `measure-coil l0` in boost at night (battery in, dark string out); -lowf at 21.5 kHz,
//                              #   -ton with a plant LS on-time offset of +100 ns and no coil DC bias
//                              # mc-boost-open: the same with the output unloaded, the 80 V trip
//                              # mc-boost-bfopen: the same with the backflow switch stuck open: the start aborts
//                              # mc-boost-virt: the firmware task with Iin computed from Iout: refused
//                              # mc-flat-trip-late: a shutdown after 20 DCM rows: fitted, nothing for coil.conf
//                              # mc-flat-ring: mc-flat with flat's switch-node ring on: the clean run writes L
//                              # mc-flat-sync: mc-flat-ring as `l0 sync`: LS window opens, no reverse current, off after
//                              # mc-boost-weakpump: a gate pump that needs > 8.6 % LS duty (fry 11-26): the step closes it;
//                              #   -old: the fixed 7.8 % probe duty aborts
//                              # mc-boost-slowpump: a gate pump with in_bf_tau 14 s: the 3 retried steps close it
//                              # dcd-stop-flat|fry: manual ramp-down from CCM that stops just below Vout/Voc (dcd-slow-*: 3x slower)
//                              # dcd-ccm-flat|fry: deep CCM, P&O and a slow power-limiter retreat
//                              # dcd-hv-step|train-flat|fry: 700-count duty cut at Vin ~80 V near the CCM boundary, one
//                              #   step / the manual ramp: LS to its minimum, no reverse coil current, LS back
//                              # sync-off-race: console `sync off` in manual mode, also raced by an RT stop: LS off
//                              # mc-flat-iofs-p/-n: the same with a +0.5/-0.5 A Iout sensor offset
//                              # hs-night-ov*, hs-night-race*: OV alert / core-0 disable() around the LS ramp and hold
//   weather scenarios (PV string of 1..3 substrings, irradiance played from a time series; "== SUMMARY" line):
//     wx-cloud          recorded cloudy quarter hour (flat, 2026-11-14 11:20 UTC), full sun <-> cloud
//     wx-cloud-n1       same with the single peak known (pv_substrings=1): no re-sweep after a flagged sweep
//     wx-cloud-cv       same with the battery at the Vout cap in full sun; -ripple adds 100 Hz bus ripple
//     wx-edge-a, wx-edge-b  flat 2026-12-04 cloud edges (light and battery EMF replayed; -a has a -1.1 V load step);
//                       wx-edge-ramp: steady light, -20 % / +23 % edges in 60..120 s ("== VOFF": Vin off the GMPP;
//                       -a, -b: "== EDGE" PASS/FAIL)
//     wx-shade2, wx-shade3            static partial shade on a 6-substring string (2 modules x 3 bypass diodes)
//     wx-shade2-move, wx-shade3-move  shade moves, the global maximum changes peak after the boot sweep
//     wx-shade-walk                   a shadow walks across the substrings, the global peak moves several times
//     wx-shade-cloud    shaded substring under the cloud series (second peak comes and goes)
//     wx-shade-rise     dim unshaded boot sweep, then light rises on 4 of 6 substrings, 2 stay shaded: a lower-voltage
//                       peak grows from below the tracked one to ~3x it at low power (SIM_RISE, pv_substrings=6)
//     wx-shade-learn    wx-shade2 shade for two sweeps (learns the substrings), clear at 1900 s, back at 2000..2300 s
//     wx-shade-gen      SIM_SHADE=k,s,mode[,k2,s0,tr]: k substrings at s, k2 at (1 + s) / 2; mode a: shade comes over
//                       120..120 + tr s (tr 300), l: lifts, r: ramps from s0, s: static, u: unshaded boot, steps
//                       to s0 at 120 s and to s at 120 + tr s, v: as u with the k2 unshaded before 120 + tr s (SIM_P, default 300 W; T 1800 s); needs
//                       SIM_CONF=tracker.conf:pv_substrings=6 for scans; SIM_VOCDRIFT=d[,t1,t0]: Voc x (1 + d) from t0 (0) to t1 (T)
//     scan-static       no closed loop: scan probe placement against the exact plant's maxima over a shade grid,
//                       one STATIC line per case and share variant (SIM_STATIC_KDEF=1: Vmpp/Voc not learned)
//     every wx run with scans: one "== PROBE" line per scan (probes vs the plant's maxima and power at the scan start;
//     outcome from the maximum the operating point is on 5 s after the scan: ok / HIT / MISS-place / MISS-noise /
//     WRONG / PARTIAL / light), "== PROBES" totals, "==   scan begin" (the firmware's floor / skip line, first 40);
//     "== SCAN" counts scans with a verdict line; probe factors below / above
//     the operating point: SIM_SCAN_LOW, SIM_SCAN_UP (PeakScan::probeLow/High; SIM_SCAN_UP=0.97: the rule before 11-24), SIM_SCAN_HEAT (PeakScan::heatCut, 0: off),
//     SIM_SCAN_RISE (PeakScan::riseK, rising-light factor; 1e9: off)
//     wx-dawn, wx-dusk  irradiance through the start threshold; wx-dawn: no-MPP backoff doubles 30..300 s ("== NOMPP")
//     wx-low, wx-mid    steady light rising slowly, MPP 2 -> 20 W in 30 min / 55 -> 110 W in 10 min, sensor noise
//     wx-calfail        wx-mid with +-1.3 V bus ripple, every calibration fails: off 4 s per failure, the restart keeps the old zeros,
//                       calibrations keep the 30 min cadence ("== CALFAIL")
//     wx-steady-20, wx-steady-60  steady light, MPP 20 / 60 W on fry's string, wx-low's sensor noise, 1 h after 120 s
//                       ("== MAXRESET": slow mode's MPP record resets per hour; the Vin band is armed above 50 W);
//                       SIM_NOISE_IOUT=A replaces the 0.02 A current-sensor noise
//     wx-low-slow       wx-low with power-sensor filter length 60 (slow sensor profile; SIM_ADC_HZ=200 for ADS-like rates)
//     wx-sweep-fall, wx-sweep-rise, wx-sweep-shade   cloud edge during a sweep (-shade: two peaks)
//     wx-sweep-gust, wx-sweep-learn[-off], wx-sweep-scan, wx-sweep-return[-low]   sweep verdict: one re-sweep (one maximum,
//                       no substring count), no learning from a flagged sweep (-off: sweep_verify=0 learns from it),
//                       scan on a flag, the return pass picking the better of two maxima after a cloud edge (-low:
//                       the global peak near the Vin floor, three weaker maxima above it)
//     wx-scan-dark      fry 12-21: 3 of 6 substrings at 2 %, upward probes in the near-zero-current region must still
//                       settle and finish (they all timed out before the per-point cap)
//     wx-scan-low       -low's shade arriving after the boot sweep (pv_substrings=6): a scan reaches the peak within
//                       1.05 x the Vin floor, as the sweep ran there ("== SCANLOW" harvest, wrong-peak)
//     wx-hold-shade     fry 2026-12-12: holiday partial hold (60 % ceiling, BMS charge at it) follows a 5 A house load in
//                       sun, then shade on 3 of 6 substrings drops the ~70 V plateau (~59 W) below the load, the GMPP
//                       (~100 W) at ~31 V: PV-limited in the hold, a scan must find it (fails while any charge hold
//                       gated scans); -low: the field's 49 W plateau, below the scan's 50 W floor, sweep_interval 600,
//                       shade at 900 s: the periodic sweep finds it (fails while the partial hold gated sweeps). "== HOLDSHADE"
//                       PASS = before the shade in the hold all along, ibat mean within 0.3 A, max <= 3 A, <= 0.02 Ah in,
//                       CV >= 50 %;
//                       after it harvest >= 90 % (-low 75) of GMPP, wrong-peak < 120 s (-low 600)
//     wx-morning-shade-a, -b  fry's clear mornings 12-07 / 12-08: tracked on a diffuse plateau at ~65-70 V after a dim
//                       sweep that ended at the Vin floor, while a 3-substring peak at ~34 V grows to ~3x it; its
//                       candidate (0.97 x 3 shares) falls just below the scan floor and is probed at the floor
//                       (SIM_MORNING, SIM_VBAT; "== MORNING" PASS = harvest >= 95 %)
//     wx-bms-late, wx-bms-none, wx-bms-full   boot sweep under the 26.8 V fallback cap before BMS cell data (SIM_BMS_AT,
//                       default 20 s): -late re-sweeps once the data lifts the cap, -none/-full keep the boot sweep ("== BMSCAP")
//     wx-bms-high       wx-bms-late with the pack (27.1 V) above the cap at boot: the cap cuts the boot sweep at 0 W; its
//                       no-MPP backoff ends when the BMS data lifts the cap, then a sweep finds the MPP ("== BMSCAP")
//     wx-sweep-preempt  a requested sweep pre-empts a scheduled re-sweep, which then does not count to the 10 min cap
//     wx-sweep-fall-n1, wx-sweep-rise-n1, wx-sweep-one   single peak known (pv_substrings=1): no re-sweep; -one learns
//                       it from two verified sweeps; "== VERDICT" PASS/FAIL
//     wx-ovl-*          output limiter vs a left-side operating point (#70), Iout limit lv_i_max, thermal power derate by
//                       chip temperature; "== OVL" PASS = no Iout-OC trip:
//       wx-ovl-shade      wx-shade3-move shade, lv_i_max 4.7 A: limited on the 33 V peak, the shade lifts (0.3 -> 0.8)
//                         until the valley passes the limit (reproduces #70, not in the default list)
//       wx-ovl-shade-temp wx-shade3-move shade, lv_i_max 6.5 A: on the 33 V peak (144 W), derate at 600 s to 100 W, below
//                         the valley (reproduces #70, not in the default list)
//       wx-ovl-shade-hold the same with the derate to 125 W, above the valley: held on the 33 V peak's right shoulder
//       wx-ovl-sun        1500 W string, 35 A: sun returns (0.25 -> 1 in SIM_OVL_EDGE s, default 2) from the dim MPP
//       wx-ovl-ctl        1500 W string in full sun: the sweep ends at the Iout limit, a derate to 400 W from 300 s, a
//                         sweep into it at 450 s
//       wx-ovl-bad        detector calibration, must FAIL: light 0.2 -> 1 in one tick
//       SIM_IOUT_MAX=<A> overrides lv_i_max
//     wx-mp-ramp, wx-mp-psu, wx-mp-psu-nosink  source Voc slowly 1.25 -> 1.02 -> 1.25 x Vbat (LS min pulse ratio
//                       limit): weak PV / stiff sinking source into a full battery / non-sinking bench PSU; the
//                       == REVERSE line has the plant's reverse output current and the starts
//     wx-mp-manual      the -psu source with manual duty 0.8 (stop, then the manual restart waits for the start ratio)
//     wx-mp-ccm         stiff source into a charging battery, Voc 1.3 -> 1.02 x Vbat: CCM until the duty limit, then DCM
//     wx-sun-fry, wx-sun-flat   steady sun, MPP SIM_P W (default 70), the board's L, string and Vin (fry ~64 V, flat ~55 V);
//                       SIM_SWEEP_AT=t requests a sweep at t [s] and starts the stats there
//     wx-dusk-land-fry  wx-sun-fry at dusk (6 W, Voc ~66 V there, Vmpp ~55 V, bat 25.8 V), a sweep at 100 s: the ramp
//                       outruns Vin through the input caps, the captured duty lies past the MPP (field fry 2026-11-18)
//     wx-ramp-fry, wx-ramp-flat wx-sun with irradiance changing SIM_RAMP %/min (default 2, exponential) from 120 s
//     wx-wob-fry, wx-wob-flat   wx-sun with irradiance x (1 + a sin 2 pi f t), SIM_WOB=a,f (default 0.005,0.2)
//     wx-dstep          static P(D): dusk light SIM_GC (0.039), duty SIM_DSTEP=d0,d1,step,dwell up and back, one DSTEP
//                       line per step (Vin, PV and measured power, LS); manual mode, or SIM_DSTEP_MPPT=1 for MPPT with
//                       the tracker frozen (diode emulation as in tracking)
//   SIM_VOUT_GLITCH=t0,dv,ms[,period]  the Vout reading is dv off for ms from t0 [s], again every period [s]: a
//     limiter D-term touch as flat's Vout sense gave it after an LS drop to its min (2026-12-02), any scenario
//   SIM_VOUT_SAW=amp,period[,phase]  the Vout reading is off by a sawtooth in the HS count, amp [V] peak, rising over
//     period counts then dropping (flat 2026-12-02: about 0.3..0.5 V, 80 counts, no Vout RC): fake P(D) maxima per tooth
//   SIM_NOISE=fry|flat|<file.fnz>  replay sensor noise measured on a converter (test/host-stub/noise/, made by
//     noise_profile.py; looped): residuals added to Vin/Vout/Iout, Iout's scaled by Iout/Iout(capture)^SIM_NOISE_EXP (default 1),
//     x SIM_NOISE_GAIN, starting SIM_NOISE_OFS s into the profile; INA226 LSB quantisation, the boards' filt_len 20, SIM_ADC_HZ defaults to the capture rate
//     fry-wander, flat-wander, fry3-wander: Iout keeps its slow wander below 0.3 Hz (noise_profile.py --keep-slow;
//     fry3: a capture with 3 % p-p at ~0.2 Hz). The == TRACKER line ends with the tracking loss in J, the part in slow
//     mode and the largest Vin offset from the MPP in slow mode
//     fry-inv, var-inv, china-inv, pv8a-inv, heater-inv: inverter on the DC bus (2x-line ripple; china-inv and
//     pv8a-inv spiky with aliased harmonics, heater-inv a 500 W heater switching too), made by inverter_profiles.py
//     fry-inv2500, flat-inv2500: own ~2.5 kW inverter, 2026-12-04 midday (fry 512 sps, flat 1468 sps), scaled by
//     telemetry, Iout ref 22.1 / 25.6 A (the converter's output; the battery was discharging 50-75 A)
//   ripple filter: SIM_CONF=sensor.conf:ripple_filter=notch|comb|both; SIM_NOTCH_DB=-15 sets the notch depth (the
//     depth every build before the gainAmp fix had); bus ripple on any scenario with
//     SIM_CONF=vconv.conf:vbat_ac_amp=0.26,vconv.conf:vbat_ac_freq=100,vconv.conf:vbat_ac_shape=0|1|2 (sine, |sin|,
//     spiky); SIM_RIPPLE_DRIFT=dHz,period swings its frequency +-dHz with that period [s] (off-grid inverter)
//   SIM_RIPPLE_SPLIT (limiters on a pre-comb tap): experiment on branch filterauto-review3 only, not on main
//   despike: SIM_CONF=sensor.conf:despike=8 (fry/flat run 8; the sim default is the conf default 0)
//   filter knobs: SIM_CONF=sensor.conf:notch_q=20,sensor.conf:notch_depth=-15,sensor.conf:<side>_filt_len=N (after
//     SIM_NOISE's 20, so they win); the "# filters" line prints the knobs in effect and each EWM's 99 % settling time
//   == ENERGY (wx runs): PV harvest over the whole run (from 0: boot sweep, off, sweeps, scans, limiter, wrong peak)
//     and from statsFrom, seconds per mode, trips, plant Vout over the Vout cap / Iout over the Iout limit (time above
//     a deadband, max, integral; Vout per 20 ms chunk at its per-cycle max, an upper bound), then the same safety
//     stats from t = 0 ("from 0", the energy's interval), the cap-compliant harvest (PV power x the share of the
//     chunk's mean Iout within min((Vout cap - vbat) / rbat, Iout limit); % of cap-limited, whole run and from
//     statsFrom) and the trip causes from t = 0. == CVFILT (cv-hold runs): unit 1's output energy and charge, cell time over cv_eoc (+15 mV), unit 1's
//     plant Iout over its limit, trips
//   SIM_DPN=t  wx runs: the tracker's output held from t [s], fast mode for the first half of the rest, slow mode for the
//     second: == DPNOISE has per mode the std of dP between consecutive period averages at a fixed duty (sigma_dP0),
//     the share of periods whose dP passes the tracker's threshold, and the ripple detector's SNR
//   SIM_T=600 wx run length [s], SIM_TR=5 wx trace interval [s], SIM_V=1 firmware log in wx/shade runs
//   SIM_TSHIFT=30 wx: weather events, windows and run length 30 s later (mppt-sim.sh --shift)
//   SIM_KEEP_FS=1 keeps the temp littlefs dir (/tmp/mppt-sim-XXXXXX), removed at exit otherwise
//   SIM_FINE=t0,t1 /tmp/mppt-sim c              # per-tick sensor trace between t0 and t1 [s]
//   SIM_TTRACE=t0,t1 /tmp/mppt-sim wx-dusk      # one line per tracker decision (duty, Vin, P, direction, LS) in t0..t1
//   SIM_PDUMP=<file>  per RT tick float32 t, Iout ewm, Vout ewm, HS count, slow mode, PV power; SIM_HOLD=t: wx runs hold the duty from t [s]
//   SIM_DC=ta,duty,tb  wx runs: console `dc duty` at ta [s], `mppt` at tb [s]
//   SIM_INA_US=T  Iout/Vout read as INA226 conversion means (continuous shunt+bus, AVG 1): Iout over [t-2T, t-T],
//     Vout over [t-T, t]; the plant steps in 10 us pieces (flat 332, fry 1100); T is capped at half the ADC tick
//   SIM_CIN=t,passes,pass_ms,dv  wx runs: console `cin-probe` at t [s]; SIM_TELE=<file>: t Ui P duty every 20 ms
//   SIM_KICK=t,counts[,period]  wx runs: the duty jumps by counts at t [s] while tracking (again every period [s]);
//     with SIM_HOLD=t+1 the P&O stays put there, so only scans and sweeps can bring it back
//   SIM_ADC_HZ=3000 /tmp/mppt-sim a             # ADC tick rate [Hz], default 450
//   SIM_PHASE_US=500 /tmp/mppt-sim a          # a/b/c/e: plant runs n us past the event before the next ADC tick
//   SIM_CONF="coil.conf:L0=80e-6,vconv.conf:plant_c_out=470e-6" /tmp/mppt-sim a   # board overrides
//   rect-cal (rectCalRt/rectCalLf wired as in main.cpp; the automatic start is off, SIM_RCAL_AUTO=1 enables it):
//     rcal         `rect-cal force` at full power (CCM), LS body-diode drop 0.7 V, sensor noise
//     rcal-bus     same, battery +2.5 % linear over 30 s from the start (shared bus)
//     rcal-cloud   same, Isc x0.7 and Voc -1.8 % step 12 s after the start
//     rcal-ov      same, Vin trip (hv_max) 2 % above Voc: the run must stop short of it
//     rcal-low     same, a cloud 0.2 s after the start: Isc 2 A, Voc -3 % (soft panel, knee lifts Vin)
//     rcal-sun     80 uH board, Isc 5.6 A / Voc 79.6 V, 5 nF switch node ringing at Q 40 (non-monotonic late side)
//     rcal-flat    flat (51 uH, 326 kHz ring, 1470 sps), ~390 W at Vin ~55 V, Vout +0.6 V for 2 ms every 1-3 s:
//                  D-only Vout limiter touches below the cap must not abort the run
//     rcal-pv      plain rect-cal force on the SIM_RING board plant (default fry), panel SIM_PV="isc,voc,k" (default
//                  5.6,79.6,0.78): k moves the start Vin, isc the power, voc the calibration duty
//     rcal*: SIM_NOISE_IOUT=<A> Iout noise sigma (default 0.01); the plant's zero crossing at the calibration point
//     ("truth": LS count where the coil current at LS turn-off crosses zero, stiff sources at the run's mean plant
//     Vin/Vout, so dead time, diode drop and the ring current at HS turn-on are in it) is printed against ideal
//     rcal-low-bus rcal-low on a swinging bus (+-0.4 % / 23 s, +-0.2 % / 7.3 s, 0.15 % steps every 2-6 s)
//   switch-node ring (DCM Iout ripple vs duty; vconv.conf ring_c/ring_q), board = fry | flat (L0, L, ring f, Q
//   fitted to field sweeps), suffix -off = same board with the ring disabled, -damped = ring at Q 0.5 (no
//   oscillation, but the ring branch: node charge, and the HS body diode returns clamp charge to the input):
//     ring-sweep-<board>   ~150-180 W morning sun, global sweep at 60 s: ripple seen in the sweep, chosen peak
//     ring-weak-<board>    steady ~45 W, the whole operating range in DCM: does P&O sit on a ripple maximum
//     ring-coil-<board>    `measure-coil l0` flow (old 10-step median, new 48-step ring fit) against the plant,
//                          then the MPPT restore; -weak: at ~40 W (soft source)
//   SIM_RING=fry|flat|fry-hq|fry-off|flat-damped|... applies a board plant (test/host-stub/plant_boards.h: ring, diode
//     drop, dead time, conduction and switching loss, fitted to the LTspice bench) to any other scenario; wx-* default
//     to fry, SIM_RING=ideal = the lossless vconv_mock plant without ring. -hq: Q of the undamped bench (more ripple)
//     Board presets run the field boards' firmware timing: MCPWM 160 MHz (4103 counts at 39 kHz, minLS 320),
//     rect_offset_ns 0 (fry's live -1312: SIM_PLANT=fry:rect_offset_ns=-1312; never in rcal*, which start
//     uncalibrated). -ledc anywhere in the board tag (fry-ledc, fry-hq-ledc, fry-ledc-off) or SIM_DRV=ledc: the LEDC
//     timing (2047 counts, rect_offset 0) of every result before 2026-11-19; SIM_DRV=mcpwm also on the ideal plant
//   SIM_PLANT="fry:ring_q=40,fry:rect_offset_ns=0,..." overrides board fields
//   top of charge on a shared bus ("== CVHOLD" PASS/FAIL line), fry's board, charger.conf as on fry/flat (cv_eoc 3.5,
//   ceiling 3.55, 280 Ah, iout_max 40, cv_hold_max_s 5400) and a balance run from the start. Unit 1 is the firmware,
//   unit 2 a second BatteryCharger driving a current source; one 8s pack (lfp_pack.h topOfCharge(), the 11-23 fit:
//   R0 2.1 mOhm, flat OCV, a 410 s polarization that grows with the charge in, so 3.500 V takes ~7 A tapering over
//   hours; the high cell 17 Ah ahead of the others) behind 20 mOhm of cable, a house load of SIM_BASE_A (2 A; field
//   median 2-4 A, 5th percentile 0.4 A) on the bus, one BMS feeding both chargers (ibat every 4 s, highest cell every
//   12 s, 1 mV); PV SIM_PV_W per unit (560):
//     cv-hold-pair     both units at ~20 A into cv_eoc: peak <= cv_eoc + 15 mV to hold + 300 s, then +-10 mV, no latch
//     cv-hold-pair-lag the same fixture with the BMS ibat frame one 4 s frame late (phaseC 4, lagI true)
//     cv-hold-pair-phase0 the same fixture with the cell frame at phase 0 (normal, current not lagged)
//     cv-hold-offset   unit 2's Vout reads 0 / -0.15 / -0.9 V idle / both converting / alone, 90 min
//     cv-hold-gap      no BMS frames 1800..2000 s: both units pause on the stale data and run again within 60 s
//     cv-hold-gap-plain  no balance run, no BMS frames for 200 s from 60 s after both entered the hold (field 12-01):
//                      both pause, run again within 60 s and latch on the tail (marked full) after the gap
//     cv-hold-load     900 W on 30 s / off 30 s from 1200 s: cell <= cv_eoc + 15 mV
//     cv-hold-reboot   unit 2 restarts at 1200 s
//     cv-hold-reboot-full  fry/flat 11-27 12:15: cv_hold_max_s 180, no balance run, bat_c 245, unit 2's Vout -0.9 V alone;
//                      unit 2 restarts 120 s after both latched (its termination kept in RTC): it must come back
//                      terminated within 60 s, no hold after the restart, pack current <= 0.5 A on average after it
//     cv-hold-reboot-late  the same, unit 2's BMS frames from 25 s after the restart: its start sweep (the 12 s BMS
//                      wait over) runs before the latch returns (terminated within 60 s, mean pack current <= 0.5 A)
//     cv-hold-mask     a 1080 W load (with the base) for 900 s takes the PV current (ibat ~1 A): the line crosses low,
//                      no hold below the band
//     cv-hold-day      a day from ~80 % SoC ("== CVDAY" PASS/FAIL line; no balance run, the pack 70 Ah below the fit's
//                      start): clouds to 10..20 % for 1..5 min and 900 W loads for 1..5 min until the
//                      cell reaches the approach band, then clear sun to the latch (~8900 s simulated, ~3 min on an idle
//                      core). Events on the pack: a 200 s BMS gap at -62 Ah; at -56 Ah a 300 s cloud (20 %) with
//                      a 180 W load (with the base; ibat ~1 A) and unit 2 restarting 30 s into it (flat 2026-11-24);
//                      unit 2 restarts again
//                      when the BMS cell reaches cv_eoc - 25 mV. Checks: no hold or latch with the BMS cell below cv_eoc -
//                      cv_hold_band (fails on charger.h before bd9581b7: unit 2 holds at ~3.37 V), a hold, the cell <=
//                      cv_eoc + 15 mV from the first hold on (the cv-hold-pair/-load tolerance), both units latched or in
//                      a hold shorter than cv_hold_max_s at the end; reports Ah/Wh into the pack and the time at the top
//     cv-hold-regap    no BMS frames for 280 s from 800 s mid-hold (stale pause, resume at ~3.36 V); cv-hold-recloud:
//                      light to 5 % for 300 s, back over 200 s (cell ~3.37 V). Both: pack 5 Ah above the fit's 0 (hold
//                      ~5 A), tauP x0.35 (the field's polarization rebuild, unless SIM_PACK_TAU), 700 W per unit, the
//                      measured BMS cell intervals, bat_c 245. The hold re-enters with an overshoot (field 11-25:
//                      3.521 / 3.519 V; here 3.513 / 3.530 V): re-entry peak <= cv_ceiling - 10 mV, back at cv_eoc
//                      within 1200 s after the event.
//     cv-hold-recloud-early  the cloud at 300 s, the fit's tauP, while the cell still comes down from the entry peak
//                      (3.505 V), same checks. Entry peaks not checked (see runCvHold).
//     cv-hold-dawn-full  unit 1 alone with its latch kept overnight, pack at float (~3.33 V), house load: dawn from
//                      300 s; it starts and covers the load (mean ibat within +-0.5 A over the last 600 s, cell <=
//                      cv_float + 5 mV, still terminated, mode time counted from dawn; fails on firmware before
//                      fullHoldsOff: -2 A). -idle: no load, no start. -offset: pack ~3.34 V, unit 1's Vout -0.9 V alone
//                      SIM_RECLOUD=low_s,back_s,light  SIM_RE_AT=t  SIM_PACK_A0=ah
//     cv-hold-stale-full  both terminated, no BMS frames for 2400 s from latch + 60 s, 8 A load, unit 2's Vout -0.9 V
//                      alone, vout_offset_max 1.0: the cell stays <= cv_float + 10 mV from gap + 300 s (fry/flat 2026-12-06)
//                      -offset: vout_offset_max 0.6 (default), below the error (fails without the stale-full hold-off)
//                      -reboot: -offset, the gap from both in the CV hold + 60 s, unit 2 soft-resets at gap + 600 s and
//                      must stay off (no verified full: only the retained hold-off covers it)
//                      -restore: -offset, unit 2 soft-resets at latch + 60 s with fresh BMS data and restores its latch,
//                      the gap starts 400 s later: the stale release of the restored latch must hold it off (fry/flat 2026-12-10)
//                      -drain: -offset, a 3 h gap, 80 A until the idle Vout releases the hold-off (sag), then 8 A: the
//                      units run at most 10 min (or recharge_dod x bat_c out), hold off again; cell <= cv_eoc - 50 mV
//                      -sag: -offset, a 6 h gap, 2 kW (~80 A) on 40 min / off 20 min from the gap on: a sag that recurs
//                      while the pack is near full; cell <= cv_eoc - 50 mV. SIM_SAG=W,on_s,off_s
//                      -dod: -offset, a 5 h gap of the cell frames only (ibat continues), recharge_dod 0.05, unit 1's idle
//                      Vout +1.5 V: released after recharge_dod x bat_c measured, off again with half of it back
//     cv-hold-stale-bulk  pack 130 Ah below the top, no BMS frames for 900 s from 300 s: it keeps charging (mean ibat
//                      > 2 A from gap + 200 s), no stale-full hold-off
//     cv-hold-stale-knee  cv-hold-pair's pack near the top, no BMS frames for 1000 s from 30 s (bulk at the knee): the
//                      cell stays below cv_ceiling (3.70 V when bulk runs blind until the cells expire); unit 1's
//                      Vout_max stays below Vbat_max from gap + 60 s until the cells expire; charging resumes after it
//     cv-hold-stale-knee-cverr  the same, unit 2's Vout reading 0.8 V low while its Vout cap limits it; both: unit 2's
//                      current from gap + 60 s at most 75 % of the 20 s before the gap, at least 1 A
//     cv-hold-ripple   cv-hold-pair with a sawtooth on unit 1's Vout reading (SIM_RIPPLE p-p, 0.8 V; SIM_RIPPLE_P period,
//                      1.3 s): the pair checks, unit 1 >= 25 % of the hold current; -solo: unit 2 down, the pair checks
//     all: no ceiling latch, the plant's highest cell stays below cv_ceiling. Unit 2's output current follows
//     min(its PV current, Iout_max(), the current that puts its sensed Vout at Vout_max()) with a 0.3 s lag: no
//     tracking loss, PD loop or diode emulation. Its charger updates every 3 s with main.cpp's authority (running and
//     iout > 0.5 A or holding). A restart: charger rebuilt 5 s later (state from its ChargerRtc), BMS frames from 10 s,
//     starts as loopRTNewData (not full; BMS data decided or a 12 s wait), then ramps to its PV current over 5 s
//     (the sweep). Vout error: linear in 0..2 A own and 0..5 A sibling current. Overrides:
//     SIM_VOUT_ERR=u:idle,both,alone[;u:...]  SIM_LOAD=W,on_s,off_s,from_s (W,1,0,0: constant)  SIM_REBOOT_AT=t
//     SIM_BMS_GAP=t,len[,t2,len2]  SIM_BMS=ibat_phase,cell_phase,lag (lag 1: ibat one frame late)  SIM_BASE_A=A  SIM_T
//     SIM_TR  SIM_PACK_RP=x (scales the pack's polarization, lfp_pack.h topOfCharge())
//     SIM_CLOUD=t,len,light,ramp_s  (cv-hold-* but -day: one cloud on both units, light 0..1, linear edges)
//     SIM_IBAT_NOISE=A (alternating +-A on the BMS ibat frames)  SIM_CELL_DT=s[,s..][@t] (cell frame intervals from t)
//   cv-hold-partial-shade, -shade-cap, -sun, -steps, -windup, -pair, -pair-dyn, -pair-buried: the charger's partial hold ("== PARTIAL")
//
#include <algorithm>
#include <cmath>
#include <csignal>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>
#include <filesystem>
#include <functional>
#include <optional>
#include <random>
#include <unistd.h>

#include "adc/sampling.h"
#include "adc/adc_stall.h"
#include "adc/sensor_setup.h"
#include "converter/buck.h"
#include "control/mppt.h"
#include "app_state.h"
#include "sim/vconv.h"
#include "sim_alloc.h"
#include "selftest/coil_fit.h"
#include "selftest/bflow_test.h"
#include "selftest/measure_coil.h"
#include <thread>
#include "plant_boards.h"
#include "lfp_pack.h"

#if __has_include("control/peak_scan.h")
#define SCAN_ACTIVE() mppt.scan.active()
#define SCAN_ACTIVE_DEFINED 1
#else
#define SCAN_ACTIVE() false // a tree without the partial scan
#define SCAN_ACTIVE_DEFINED 0
#endif

// ---- globals owned by main.cpp on target ----
ADC_Sampler adcSampler{};
VIinVout<const Sensor *> sensors{nullptr, nullptr, nullptr, nullptr};
SynchronousConverter converter;
static LCD simLcd;
MpptController mppt{adcSampler, sensors, converter, simLcd};
time_us loopWallClockUs_ = 0;
volatile uint32_t loopWallTicks_ = 0;
time_us lastLoopTime = 0, timeLastSampler = 0, delayStartUntil = 0, lastTimeOutUs = 0, lastLfWorkUs = 0;
uint32_t lastNSamples = 0;
unsigned long lastMpptUpdateNumSamples = 0;
AppState g_app{};
static const auto lfPeriod = 3000000ULL;

extern std::string g_simFsRoot;
extern uint32_t g_simTickUs;
extern void (*g_simLogHook)(char lvl, const char *tag, const char *msg);
extern float g_simChipTemp;

// ---- trace / event capture ----
struct Trip {
    double t;
    std::string who;
    unsigned sec;
};
static std::vector<Trip> g_trips;
// "who xN, ..." of g_trips from index i0
static std::string tripCauses(size_t i0) {
    std::vector<std::pair<std::string, int>> n;
    for (size_t i = i0; i < g_trips.size(); ++i) {
        auto it = std::find_if(n.begin(), n.end(), [&](auto &p) { return p.first == g_trips[i].who; });
        if (it == n.end()) n.emplace_back(g_trips[i].who, 1);
        else ++it->second;
    }
    std::string r;
    for (auto &[w, c]: n) r += (r.empty() ? "" : ", ") + w + " x" + std::to_string(c);
    return r;
}
static std::vector<double> g_sweepT; // "Start sweep" log times
static std::vector<double> g_calFailT, g_onT; // "Calibration failed" log times, converter off -> on edges
static unsigned g_calStarts = 0;
static unsigned g_ovPersistN = 0; // "Vout OV persists" log lines
static std::vector<std::string> g_logSince; // log lines after the scenario event
static uint32_t g_bfLowI; // "Low current ..., disable backflow": the reverse-current guard opened a closed BF
static double g_eventT = -1;
static std::vector<double> g_slowDownT; // "Slow mode, duty" log times (slow-mode entries)
static std::vector<std::pair<double, std::string>> g_scanBegin; // "scan: floor" lines (time, text)
static std::vector<double> g_maxResetT; // tracker "Reset maxPower" log times
static std::vector<std::pair<double, char>> g_scanT; // scan verdict log times; m = moved, l = light changed, - = stayed
static char g_scanEnd = 0; // last "scan: P" line: m, l, -; 0 = consumed
static float g_scanBestV = 0;
// sweep verdict events: v verified, f flagged, F flagged + scan, p return-pass probe, r re-sweep scheduled, L learned,
// 1 single peak learned, s scan
static std::string g_verdict;
struct SweepStop {
    double t;
    float p, v;
};
static std::vector<SweepStop> g_stops; // "Stop sweep" lines with an MPP
static double g_fineT0 = 0, g_fineT1 = 0; // env SIM_FINE=t0,t1: per-tick sensor trace window
static double g_trkT0 = 0, g_trkT1 = 0; // env SIM_TTRACE=t0,t1: one line per tracker decision
static double g_rampSec = 0, g_rampT0 = 0, g_rampFrom = 0, g_rampTo = 0; // linear Isc ramp
static bool g_verbose = true;
static double g_qOut = 0; // plant output charge [C], per RT iteration (cycle-average Iout x dt)
static unsigned g_nStarts = 0; // converter off -> on edges

// ---- board plant (ring-* scenarios, SIM_RING; wx-* default to fry) ----
static PlantBoard g_board;
static const PlantBoard *g_ring = nullptr;
static bool g_ringOn = false, g_ringDamped = false; // damped: Q 0.5, ring branch without oscillation
// gate-driver timing of the board presets: MCPWM 160 MHz as live (4103 counts at 39 kHz), -ledc / SIM_DRV=ledc: the
// LEDC timing of the results before 2026-11-19 (2047 counts, rect_offset 0); SIM_DRV=mcpwm also on the ideal plant
static bool g_drvMcpwm = false, g_liveOffset = true; // rcal* start uncalibrated (no board rect_offset)
static bool g_batAuto = false; // bat-auto*: charger.conf vout_max=auto (vout_max_fallback dropped), board.conf bflow_bat=1
static void (*g_tickHook)() = nullptr; // called after every RT iteration of run()
static void (*g_afterHsHook)() = nullptr; // called in loopRTNewData right after hsShortRt (an ISR landing there)
static FILE *g_pDump = nullptr; // SIM_PDUMP=<file>: per tick t, Iout ewm, Vout ewm, HS count (float32)

static bool cutSuffix(std::string &t, const char *sfx) {
    const size_t n = strlen(sfx);
    if (t.size() <= n || t.compare(t.size() - n, n, sfx)) return false;
    t.resize(t.size() - n);
    return true;
}

// "...-fry[-hq][-off]" / "...-flat[-damped]" or SIM_RING: pick the board; returns the name without the suffix
static std::string ringBoardFrom(std::string sc) {
    plantBoardsFromEnv();
    const char *env = getenv("SIM_RING");
    std::string tag = sc;
    if (sc.rfind("ring-", 0) != 0) {
        if (!env || !strcmp(env, "ideal")) return sc;
        tag = std::string("x-") + env;
    }
    const size_t lp = tag.find("-ledc"); // anywhere in the board tag: fry-ledc, fry-hq-ledc, fry-ledc-off
    const bool ledc = lp != std::string::npos;
    if (ledc) tag.erase(lp, 5);
    g_ringOn = !cutSuffix(tag, "-off");
    g_ringDamped = cutSuffix(tag, "-damped");
    const bool hq = cutSuffix(tag, "-hq");
    for (auto &b: kPlantBoards) {
        const std::string sfx = std::string("-") + b.name;
        if (cutSuffix(tag, sfx.c_str())) {
            g_board = hq ? highQ(b) : b;
            if (g_ringDamped) g_board.ringQ = 0.5f;
            g_ring = &g_board;
            g_drvMcpwm = !ledc;
            if (sc.rfind("ring-", 0) == 0) sc = tag;
            return sc;
        }
    }
    printf("ring board? %s\n", tag.c_str());
    exit(1);
}

static double tNow() { return (double) esp_timer_get_time() * 1e-6; }

// ---- measured sensor noise (SIM_NOISE) ----
float (*g_simSenseHook)(uint8_t ch, float x) = nullptr;
bool g_simAdcMute = false;

// SIM_INA_US=T: INA226 continuous shunt+bus conversion, AVG 1: Iout = mean over [t-2T, t-T], Vout over [t-T, t]
void (*g_simInaStep)(float) = nullptr;
float (*g_simInaSense)(uint8_t, float) = nullptr;
static constexpr float kInaSub = 10e-6f;
static size_t g_inaM = 0, g_inaMeff = SIZE_MAX, g_inaHead = 0;
static std::vector<std::pair<float, float>> g_inaRing(512);

static void inaStep(float dt) {
    const int n = std::max(1, (int) std::lround(dt / kInaSub));
    // one sequential ADC: a shunt+bus pair cannot outlast the sample period (fry: 2 x 1100 us > 1953 us at 512 Hz)
    if (const size_t m = std::min(g_inaM, std::max<size_t>(1, (size_t) n / 2)); m < g_inaMeff) {
        g_inaMeff = m;
        printf("# INA226 window %.0f us per conversion\n", (double) m * dt / n * 1e6);
    }
    for (int k = 0; k < n; ++k) {
        g_vconv.stepSeconds(dt / (float) n, 39000);
        g_inaRing[g_inaHead++ % g_inaRing.size()] = {g_vconv.getIoutSense(), g_vconv.getVoutSense()};
    }
}

static float inaSense(uint8_t ch, float x) {
    if (ch != 1 && ch != 2) return x;
    const size_t m = std::min(g_inaM, g_inaMeff), off = ch == 2 ? m : 0;
    if (g_inaHead < off + m) return x;
    float sum = 0;
    for (size_t k = 0; k < m; ++k) {
        auto &e = g_inaRing[(g_inaHead - 1 - off - k) % g_inaRing.size()];
        sum += ch == 2 ? e.first : e.second;
    }
    return sum / (float) m;
}
static struct {
    float fs[3], lsb[3], iRef = 1, gain = 1, exp = 1;
    uint64_t ofs = 0; // ticks
    std::vector<int16_t> v[3]; // vin, vout, iout (ADC_VConv channels 0..2)
} g_noise;

static float noiseHook(uint8_t ch, float x) {
    if (ch > 2) return x;
    const auto &v = g_noise.v[ch];
    // by ADC tick: a channel at the tick rate replays sample for sample (a skipped or repeated sample is a
    // phase step in the ripple, which the notch passes)
    const uint64_t tick = esp_timer_get_time() / g_simTickUs + g_noise.ofs;
    const float k = g_noise.fs[ch] * g_simTickUs * 1e-6f;
    const size_t i = (size_t) (std::fabs(k - 1) < 0.01f ? tick : (uint64_t) ((double) tick * k)) % v.size();
    float r = (float) v[i] * g_noise.lsb[ch] * g_noise.gain;
    if (ch == 0) return x + r;
    if (ch == 2) r *= std::pow(std::max(x, 0.f) / g_noise.iRef, g_noise.exp);
    const float q = ch == 1 ? 0.0025f : 35.f / 32768; // INA226 bus (x2 divider) and current LSB
    return std::round((x + r) / q) * q;
}

static void noiseLoad(const char *name) {
    std::string p = name;
    if (p.find('/') == std::string::npos) p = std::string(SIM_REPO_ROOT) + "/test/host-stub/noise/" + p + ".fnz";
    FILE *f = ::fopen(p.c_str(), "rb");
    char magic[4];
    if (!f || fread(magic, 1, 4, f) != 4 || memcmp(magic, "FNZ1", 4) || fread(&g_noise.iRef, 4, 1, f) != 1) {
        printf("SIM_NOISE: cannot read %s\n", p.c_str());
        exit(1);
    }
    for (int c = 0; c < 3; ++c) {
        uint32_t n = 0;
        if (fread(&g_noise.fs[c], 4, 1, f) != 1 || fread(&g_noise.lsb[c], 4, 1, f) != 1 || fread(&n, 4, 1, f) != 1 || !n) exit(1);
        g_noise.v[c].resize(n);
        if (fread(g_noise.v[c].data(), 2, n, f) != n) exit(1);
    }
    fclose(f);
    if (const char *e = getenv("SIM_NOISE_GAIN")) g_noise.gain = atof(e);
    if (const char *e = getenv("SIM_NOISE_EXP")) g_noise.exp = atof(e);
    if (const char *e = getenv("SIM_NOISE_OFS")) g_noise.ofs = (uint64_t) (atof(e) * g_noise.fs[2]);
    if (!getenv("SIM_ADC_HZ")) setenv("SIM_ADC_HZ", std::to_string(std::lround(g_noise.fs[2])).c_str(), 1);
    g_simSenseHook = noiseHook;
    printf("# noise %s: %.0f s at %.0f Hz, Iout ref %.2f A, gain %.2f, exp %.2f\n", p.c_str(),
           g_noise.v[2].size() / g_noise.fs[2], g_noise.fs[2], g_noise.iRef, g_noise.gain, g_noise.exp);
}

static bool g_clampIgnoredLog = false;
static int g_psuTrips = 0; // PSU fast-retry / escalated / latch log lines (counted shutdownDcdc trips)
static int g_lsMinN = 0; // "-> pwmRectMin" log lines: a duty decrease dropped the LS to its minimum
static bool g_ioTrack = false; // track g_ioMin until the converter turns off
// min plant cycle-mean output current while tracked: g_ioMin with an LS window wider than its minimum + T/64 (the
// min pulse alone leaves ~V_o*t/L of reverse current near zero load), g_ioMin0 any
static float g_ioMin = 0, g_ioMin0 = 0;
static uint16_t g_ioMinD = 0, g_ioMinLs = 0; // HS / LS counts at g_ioMin
static void ioMinTick() {
    if (converter.disabled()) g_ioTrack = false;
    if (!g_ioTrack) return;
    const float i = g_vconv.getIoutAvg();
    g_ioMin0 = std::min(g_ioMin0, i);
    if (i < g_ioMin && converter.getRectOnPwmCnt() > converter.getRectOnPwmMin() + converter.pwmMaxDriver() / 64)
        g_ioMin = i, g_ioMinD = converter.getCtrlOnPwmCnt(), g_ioMinLs = converter.getRectOnPwmCnt();
}

static void mcLog(const char *msg);
static void logHook(char lvl, const char *tag, const char *msg) {
    if (strstr(msg, "hs_clamp ignored")) g_clampIgnoredLog = true;
    if (strstr(msg, "stale-full") || strstr(msg, "stale near full") || strstr(msg, ">lim "))
        printf("%9.2f [%s] %s\n", tNow(), tag, msg);
    if (strstr(msg, "-> pwmRectMin=")) ++g_lsMinN;
    // backoff log of MpptController::shutdownDcdc: "backoff %lus [%s]..."
    unsigned sec;
    char who[64];
    if (sscanf(msg, "backoff %us [%63[^]]]", &sec, who) == 2) g_trips.push_back({tNow(), who, sec});
    if (!strncmp(msg, "PSU fast retry [", 16) || !strncmp(msg, "PSU escalated backoff", 21) || !strncmp(msg, "PSU latch [", 11))
        ++g_psuTrips;
    if (!strcmp(msg, "Start sweep")) g_sweepT.push_back(tNow());
    if (const char *m = strncmp(msg, "Stop sweep ", 11) ? nullptr : strstr(msg, "MPP=(")) {
        float p, v;
        unsigned d;
        if (sscanf(m, "MPP=(%fW,%u,%fV", &p, &d, &v) == 3) g_stops.push_back({tNow(), p, v});
    }
    if (!strncmp(msg, "Calibration failed", 18)) g_calFailT.push_back(tNow());
    if (!strcmp(msg, "Start calibration")) ++g_calStarts;
    if (!strncmp(msg, "Vout OV persists", 16)) ++g_ovPersistN;
    if (strstr(msg, "disable backflow")) ++g_bfLowI;
    if (!strcmp(tag, "uart")) mcLog(msg);
    if (!strncmp(msg, "Slow mode, duty", 15)) g_slowDownT.push_back(tNow());
    if (!strncmp(msg, "Reset maxPower", 14)) g_maxResetT.push_back(tNow());
    if (!strncmp(msg, "sweep verified", 14)) g_verdict += 'v';
    if (!strncmp(msg, "sweep flagged", 13)) g_verdict += strstr(msg, "scan now") ? 'F' : 'f';
    if (!strncmp(msg, "sweep return:", 13) && strstr(msg, "down")) g_verdict += 'p';
    if (!strncmp(msg, "re-sweep in", 11)) g_verdict += 'r';
    if (strstr(msg, "learned from the sweep")) g_verdict += 'L';
    if (strstr(msg, "single peak learned")) g_verdict += '1';
    if (!strncmp(msg, "scan: P", 7)) g_verdict += 's';
    if (!strncmp(msg, "scan: P", 7)) {
        const char *b = strstr(msg, " at ");
        b = b ? strstr(b + 4, " at ") : nullptr;
        g_scanBestV = b ? (float) atof(b + 4) : 0;
        g_scanEnd = strstr(msg, "moving") ? 'm' : strstr(msg, "light changed") ? 'l' : '-';
    }
    if (!strncmp(msg, "scan: floor", 11)) g_scanBegin.emplace_back(tNow(), msg + 6);
    // one per scan with a verdict: its "scan: P" line, or the near line of a scan without candidates
    if (!strncmp(msg, "scan: P", 7) || (!strncmp(msg, "scan near:", 10) && strstr(msg, "near only")))
        g_scanT.emplace_back(tNow(), strstr(msg, "moving") ? 'm' : strstr(msg, "light changed") ? 'l' : '-');
    char line[640];
    snprintf(line, sizeof line, "%9.4f %c %-8s %s", tNow(), lvl, tag, msg);
    if (g_eventT >= 0 && g_logSince.size() < 400) g_logSince.emplace_back(line);
    // rate-limit the per-tick chatter ("Limiting!", "Current above/below threshold")
    static double winT = -1;
    static int winN = 0;
    if (tNow() - winT > 1.0) { winT = tNow(); winN = 0; }
    if (g_verbose && (lvl != 'U' || ++winN <= 6)) printf("%s\n", line);
}

// ---- replicated main.cpp RT path ----
void systemRestart() {
    printf("%9.4f !!! systemRestart() requested (not modelled, sim continues)\n", tNow());
}

void stopAndBackoff(uint32_t secondsDelay, const char *who = "stopAndBackoff") {
    const bool psuFast = g_app.psuMode() && secondsDelay <= 5;
    if (!converter.disabled() || mppt.isSweeping())
        mppt.shutdownDcdc(who, psuFast ? 0 : std::min<uint32_t>(secondsDelay, 5));
    delayStartUntil = wallClockUs() + (psuFast ? 100000ULL : static_cast<time_us>(secondsDelay) * 1000000ULL);
}

template<class C>
static bool fullHoldsOff(const C &c) {
    if constexpr (requires { c.fullHoldsOff(); }) return c.fullHoldsOff();
    else return bool(c.termCond) && c.batSt.haveValidCellVoltage();
}

static void loopRTNewData(time_ms nowMs) {
    auto nSamples = sensors.Vout->numSamples;
    bool haveNewSample = (nSamples - lastMpptUpdateNumSamples) > 0;
    mppt.applyPendingPsuCommandRt(haveNewSample);
    if (haveNewSample) {
        timeLastSampler = wallClockUs();
        mppt.rectCalRt();
        mppt.hsShortRt((uint32_t) nowMs);
        if (g_afterHsHook) g_afterHsHook();
    }

    if (mppt.converter.disabled() && (!mppt.hsFaultState() || mppt.hsFaultState() == MpptController::HsOff))
        g_hwOvTrip = false;

    if (unlikely(adcSampler.isCalibrating())) {
        mppt.shutdownDcdc("calib", 0);
    } else {
        if (mppt.active() or g_app.manualPwm()) {
            bool mppt_ok = true;
            if (!mppt.converter.disabled()) {
                mppt_ok &= mppt.protect(g_app.manualPwm());
                mppt_ok &= mppt.protectLf(g_app.manualPwm());
            }
            if (mppt_ok) {
                if (haveNewSample) {
                    if (!g_app.manualPwm()) mppt.update();
                    else mppt.updateManual();
                    lastMpptUpdateNumSamples = nSamples;
                }
            } else {
                stopAndBackoff(4);
            }
        } else if (wallClockUs() > delayStartUntil && !mppt.startBlockReasonRt()) {
            if (g_app.psuMode()) {
                mppt.psuArm();
                delayStartUntil = wallClockUs() + 4 * 1000000ULL;
                ESP_LOGI("mppt", "PSU: arming converter from cold start");
            } else if (!g_app.manualPwm()) {
                static int64_t bmsBootDeadline = 0;
                static int64_t bmsRearmAllowedUs = 0;
                static bool bmsWasFresh = false;
                constexpr int64_t BMS_BOOT_WAIT_US = 12'000'000;
                constexpr int64_t BMS_REARM_MIN_US = 10ll * 60 * 1000000;
                bool bmsFresh = mppt.charger.batSt.haveValidCellVoltage();
                bool full = fullHoldsOff(mppt.charger);
                bool waitingForBms = mppt.charger.hasBmsCellSource()
                                     && (!mppt.charger.terminationDecided() || !bmsFresh);
                if (bmsWasFresh && !bmsFresh && esp_timer_get_time() > bmsRearmAllowedUs) {
                    bmsBootDeadline = 0;
                    bmsRearmAllowedUs = esp_timer_get_time() + BMS_REARM_MIN_US;
                }
                bmsWasFresh = bmsFresh;
                if (waitingForBms && bmsBootDeadline == 0)
                    bmsBootDeadline = esp_timer_get_time() + BMS_BOOT_WAIT_US;
                bool bmsWaitElapsed = bmsBootDeadline != 0 && esp_timer_get_time() > bmsBootDeadline;
                if (!full && (!waitingForBms || bmsWaitElapsed)) {
                    mppt.startSweep();
                    delayStartUntil = wallClockUs() + 4 * 1000000ULL;
                }
            }
        }
        if (haveNewSample) {
            auto lv = converter.boost() ? sensors.Vin : sensors.Vout;
            mppt.lvPgood.update(lv->med3.get(), lv->ewm.avg.get(), lv->numSamples, !mppt.inBackoff(),
                                (uint32_t) nowMs);
        }
    }
    if (g_app.manualPwm()) {
        if (!converter.disabled()) converter.pwmPerturb(0);
    }
}

// one iteration of loopRT's while(true) body
static void loopRTIterBody() {
    setWallClockUs(esp_timer_get_time());
    auto &nowUs(loopWallClockUs_);
    time_ms nowMs = nowUs / 1000ULL;

    if (unlikely(adcSampler.adcResetPending())) {
        if (adcSampler.halted) {
            adcSampler.dropAdcReset();
        } else {
            stopAndBackoff(6);
            bool ok = adcSampler.applyAdcResetRt();
            setWallClockUs(esp_timer_get_time());
            stopAndBackoff(ok ? 6 : 30);
            if (timeLastSampler) timeLastSampler = nowUs;
        }
    }

    auto samplerRet = adcSampler.update();
    converter.applyPendingDeadTimeRt();
    mppt.applyPendingPwmFreqRt();
    if (adcSampler.halted) return;
    if (samplerRet == ADC_Sampler::UpdateRet::CalibFailure)
        stopAndBackoff(4, "calib-fail");

    static AdcStallGuard adcGuard; // startMs 0: the sim's sampler starts at boot
    const uint8_t adcAct = adcGuard.step({nowMs, adcSampler.calibrationStuckRt(nowUs),
                                          samplerRet == ADC_Sampler::UpdateRet::AdcError,
                                          samplerRet == ADC_Sampler::UpdateRet::NewData, adcSampler.isCalibrating(),
                                          timeLastSampler != 0, timeLastSampler && nowUs - timeLastSampler > 200000,
                                          !mppt.inBackoff() && nowUs >= delayStartUntil});
    if (adcAct & (AdcStallGuard::Reset | AdcStallGuard::NoSample)) converter.disable();
    if (adcAct & AdcStallGuard::Shutdown) stopAndBackoff(16);
    if (adcAct & AdcStallGuard::Stalled) mppt.lvPgood.release();
    if (adcAct & AdcStallGuard::Shutdown)
        ESP_LOGE("main", "ADC stall %llu ms, shutdown (nSamples=%lu)", nowMs - adcGuard.stalledSinceMs,
                 lastMpptUpdateNumSamples);
    if (adcAct & AdcStallGuard::Reset) {
        adcSampler.resetPeripherals();
        if (adcAct & AdcStallGuard::Recalibrate) adcSampler.startCalibration();
    }
    if (adcAct & AdcStallGuard::Log) ESP_LOGE("main", "Never got a sample! Please check ADC");
    if (adcAct & AdcStallGuard::Restart) systemRestart();

    if (samplerRet != ADC_Sampler::UpdateRet::NewData) {
        mppt.applyPendingPsuCommandRt(false);
        if (adcSampler.isCalibrating() && mppt.boardPowerSupplyUnderVoltage()) {
            ESP_LOGW("main", "Board power supply UV %.2f!", mppt.boardPowerSupplyVoltage());
            adcSampler.cancelCalibration();
        }
    } else {
        loopRTNewData(nowMs);
    }

    auto lag = nowUs - lastLoopTime;
    if (lastLoopTime && lag > g_app.maxLoopLag && !converter.disabled()) g_app.maxLoopLag = lag;
    lastLoopTime = nowUs;
}

// SIM_NOALLOC=<s>: heap use inside the RT iteration after <s> simulated seconds fails the run
static double g_noAllocAfter = -1;

static void loopRTIter() {
    g_simRtAlloc.armed = g_noAllocAfter >= 0 && tNow() >= g_noAllocAfter;
    g_simRtAlloc.active = true;
    loopRTIterBody();
    g_simRtAlloc.active = false;
}

// ---- replicated loopLF control work (core 0 on target, every lfPeriod) ----
static void lfWatchdog(time_us nowUs, uint32_t dt, uint32_t sps, uint32_t nSamples) {
    static uint8_t starvedWindows = 0;
    constexpr uint8_t TRIP_WINDOWS = 3;
    bool starved = (dt > (lfPeriod * 0.9f)) && sps < g_app.loopRateMin && !converter.disabled() &&
                   nSamples > max(g_app.loopRateMin * 5, 200) &&
                   !g_app.manualPwm() && lastTimeOutUs && (nowUs - adcSampler.getTimeLastCalibrationUs()) > 2000000;
    if (!starved) { starvedWindows = 0; return; }
    if (++starvedWindows < TRIP_WINDOWS) {
        ESP_LOGW("main", "Loop latency high (%lu<%hu Hz), window %d/%d", (unsigned long) sps, g_app.loopRateMin,
                 (int) starvedWindows, (int) TRIP_WINDOWS);
        return;
    }
    starvedWindows = 0;
    ESP_LOGE("main", "Loop latency high (%lu<%hu Hz), shutdown!", (unsigned long) sps, g_app.loopRateMin);
    stopAndBackoff(4);
}

// vout_max=auto pending (an older tree has no auto)
template<class P>
static bool awaitingPack(const P &p) {
    if constexpr (requires { p.awaitingDetect(); }) return p.awaitingDetect();
    return false;
}

static void lfStuckWatchdog() {
    static int64_t stuckSinceUs = 0;
    static bool triedRelease = false;
    constexpr int64_t RELEASE_US = 30ll * 1000000ll;
    constexpr int64_t TIMEOUT_US = 2ll * 3600ll * 1000000ll;
    const int64_t nowUs = esp_timer_get_time();
    bool headroom = sensors.Vin && sensors.Vout
                    && (converter.boost()
                            ? sensors.Vin->ewm.avg.get() > mppt.limits.Vin_min + 2.0f
                            : sensors.Vin->ewm.avg.get() > sensors.Vout->ewm.avg.get() + 8.0f);
    bool noPower = sensors.Iout && fabsf(sensors.Iout->ewm.avg.get()) < 0.3f;
    const float psuSetpoint = mppt.getPsuSetpoint();
    bool stuck = headroom && noPower && !g_app.manualPwm() && !mppt.noMppBackoff() && !awaitingPack(mppt.charger.params)
                 && (g_app.psuMode()
                         ? (std::isfinite(psuSetpoint) && !mppt.isPsuLatched() && sensors.Vout->ewm.avg.get() < psuSetpoint - 2.0f)
                         : !mppt.charger.chargeHold() && !mppt.charger.cellLateCap());
    if (!stuck) { stuckSinceUs = 0; triedRelease = false; return; }
    if (!stuckSinceUs) { stuckSinceUs = nowUs; return; }
    if (!triedRelease && (nowUs - stuckSinceUs) >= RELEASE_US) {
        triedRelease = true;
        if (!g_app.psuMode() && mppt.releaseCvFloorLatch("stuck watchdog")) {
            ESP_LOGW("main", "stuck watchdog: released CV-floor latch in place, retrying");
            return;
        }
    }
    if ((nowUs - stuckSinceUs) < TIMEOUT_US) return;
    ESP_LOGE("main", "No output despite headroom, restarting");
    systemRestart();
}

// main.cpp's charger.update() call; older charger.h revisions lack probing, holdWakeV or sweep (sensitivity runs)
template<class C>
static void chargerUpdate(C &c, float vout, float iout, bool authority, bool psu, bool sweep, float holdWakeV = NAN,
                          bool probing = false) {
    if constexpr (requires { c.update(vout, iout, authority, psu, sweep, holdWakeV, probing); })
        c.update(vout, iout, authority, psu, sweep, holdWakeV, probing);
    else if constexpr (requires { c.update(vout, iout, authority, psu, sweep, holdWakeV); })
        c.update(vout, iout, authority, psu, sweep, holdWakeV);
    else if constexpr (requires { c.update(vout, iout, authority, psu, sweep); })
        c.update(vout, iout, authority, psu, sweep);
    else c.update(vout, iout, authority, psu);
}

template<class M>
static bool mpptProbing(const M &m) {
    if constexpr (requires { m.isProbing(); }) return m.isProbing();
    else return m.isSweeping();
}

template<class M>
static float noMppVoutCap(const M &m) {
    if constexpr (requires { m.noMppVoutCap(); }) return m.noMppVoutCap();
    else return 0.f;
}

// main.cpp's vout_max=auto detection; true while the charger waits for it (an older tree has none)
template<class M>
static bool batDetect(M &m) {
    if constexpr (requires { m.batDetectLf(); }) {
        m.batDetectLf();
        return awaitingPack(m.charger.params);
    }
    return false;
}

static void lfControl() {
    mppt.ntc.read();
    mppt.ucTemp.read();
    mppt.updateFan();
    if (sensors.Vout && sensors.Iout) {
        const float vout = sensors.Vout->ewm.avg.get();
        const float iout = sensors.Iout->ewm.avg.get();
        uint16_t pwmMargin = mppt.converter.pwmCtrlMax / 256;
        if (pwmMargin < 8) pwmMargin = 8;
        const uint16_t minAuthorityPwm = mppt.converter.getCtrlOnPwmMin() + pwmMargin;
        const bool currentShowsAuthority = std::isfinite(iout) && (iout > 0.5f || mppt.charger.chargeHold());
        const bool voutAuthority = !mppt.converter.disabled()
                                   && !g_app.manualPwm()
                                   && mppt.converter.getCtrlOnPwmCnt() > minAuthorityPwm
                                   && currentShowsAuthority;
        const bool holdCanWake = !g_app.manualPwm() && !g_app.psuMode()
                                 && (!mppt.converter.disabled() || noMppVoutCap(mppt) > 0.f);
        const float holdWakeV = holdCanWake && std::isfinite(vout) && vout > 0.f ? vout : NAN;
        if (batDetect(mppt)) return;
        chargerUpdate(mppt.charger, vout, iout, voutAuthority, g_app.psuMode(), mppt.isSweeping(), holdWakeV,
                      mpptProbing(mppt));
    }
}

static void loopLF(time_us nowUs) {
    auto &nSamples(sensors.Vout ? sensors.Vout->numSamples : lastNSamples);
    static time_us lastWindowUs = 0;
    auto dt = nowUs - lastWindowUs;
    uint32_t sps = (dt > 20000) ? (uint64_t) (nSamples - lastNSamples) * 1000000llu / dt : 0;
    lfWatchdog(nowUs, dt, sps, nSamples);
    lfStuckWatchdog();
    lfControl();
    mppt.rectCalLf();
    mppt.scanLf(false); // flash writes not simulated; saved and reloaded at the end of the run
    lastTimeOutUs = wallClockUs();
    lastNSamples = nSamples;
    lastWindowUs = nowUs;
}

// ---- harness ----
static const char *modeStr() {
    if (mppt.converter.disabled()) return mppt.inBackoff() ? "OFF/backoff" : "OFF";
    return MpptState2String[(int) mppt.getState()];
}

static void traceLine(const char *pfx = "") {
    auto s = mppt.teleSnap();
    printf("%9.4f %sVin=%5.1f Vout=%6.3f Iout=%6.2f P=%6.1f D=%4u %-11s lim=%2u | plant Vin=%5.1f Vout=%6.3f Iout=%6.2f\n",
           tNow(), pfx, sensors.Vin->ewm.avg.get(), sensors.Vout->ewm.avg.get(), sensors.Iout->ewm.avg.get(),
           sensors.Vout->ewm.avg.get() * sensors.Iout->ewm.avg.get(), converter.getCtrlOnPwmCnt(), modeStr(),
           (unsigned) s.limIdx, g_vconv.getVin(), g_vconv.getVout(), g_vconv.getIoutAvg());
}

static void writeConf(const std::string &dir, const char *file,
                      const std::vector<std::pair<std::string, std::string>> &kv) {
    // replaces a key instead of appending a duplicate (the firmware's parser warns on those)
    std::string p = dir + "/" + file, keep;
    if (FILE *f = ::fopen(p.c_str(), "r")) {
        char buf[512];
        while (fgets(buf, sizeof buf, f)) {
            std::string l = buf, k = l.substr(0, l.find('='));
            k.erase(0, k.find_first_not_of(" \t"));
            k.erase(k.find_last_not_of(" \t\r\n") + 1);
            bool drop = l.find('=') != std::string::npos && l.find('#') > l.find('=');
            if (drop) drop = std::any_of(kv.begin(), kv.end(), [&](auto &e) { return e.first == k; });
            if (!drop) keep += l;
        }
        fclose(f);
    }
    FILE *f = ::fopen(p.c_str(), "w");
    fputs(keep.c_str(), f);
    for (auto &[k, v]: kv) fprintf(f, "\n%s=%s\n", k.c_str(), v.c_str());
    fclose(f);
}

// The temp littlefs is removed at exit (also on SIGINT/SIGTERM/SIGHUP); SIM_KEEP_FS=1 keeps it.
static void simFsRemove() {
    std::error_code ec;
    if (!g_simFsRoot.empty()) std::filesystem::remove_all(g_simFsRoot, ec);
}

static void simFsSignal(int sig) { exit(128 + sig); }

static void boot(const std::vector<std::pair<std::string, std::string>> &vconvOverrides, bool paranoia0) {
    namespace fs = std::filesystem;
    char tmpl[] = "/tmp/mppt-sim-XXXXXX";
    g_simFsRoot = mkdtemp(tmpl);
    if (!getenv("SIM_KEEP_FS")) {
        atexit(simFsRemove);
        for (int sig: {SIGINT, SIGTERM, SIGHUP}) signal(sig, simFsSignal);
    }
    printf("# littlefs %s%s\n", g_simFsRoot.c_str(), getenv("SIM_KEEP_FS") ? " (kept)" : "");
    fflush(stdout);
    std::string confDir = g_simFsRoot + "/littlefs/conf";
    fs::create_directories(confDir);
    std::string src = std::string(SIM_REPO_ROOT) + "/config/lab/vconv_mock/conf";
    for (auto &e: fs::directory_iterator(src)) fs::copy_file(e.path(), confDir + "/" + e.path().filename().string());
    // force mppt (vconv_mock may set mode=psu); BMS-cutoff detection is off in PSU mode
    {
        std::string p = confDir + "/converter.conf";
        std::string s;
        FILE *f = ::fopen(p.c_str(), "r");
        char buf[256];
        while (fgets(buf, sizeof buf, f)) {
            if (!strncmp(buf, "mode=", 5) || !strncmp(buf, "psu_vout=", 9)) continue;
            s += buf;
        }
        fclose(f);
        f = ::fopen(p.c_str(), "w");
        fputs(s.c_str(), f);
        fputs("\nmode=mppt\n", f);
        fclose(f);
    }
    if (g_batAuto) {
        std::string p = confDir + "/charger.conf", t;
        FILE *f = ::fopen(p.c_str(), "r");
        char buf[256];
        while (fgets(buf, sizeof buf, f)) if (strncmp(buf, "vout_max", 8)) t += buf;
        fclose(f);
        f = ::fopen(p.c_str(), "w");
        fputs(t.c_str(), f);
        fputs("\nvout_max=auto\n", f);
        fclose(f);
        writeConf(confDir, "board.conf", {{"bflow_bat", "1"}});
    }
    if (!vconvOverrides.empty()) writeConf(confDir, "vconv.conf", vconvOverrides);
    // pin the ADC tick to a board rate (SIM_ADC_HZ, default ~fmetal's 451 Hz) instead of the mock's
    const char *hzEnv = getenv("SIM_ADC_HZ");
    const int hz = hzEnv ? atoi(hzEnv) : 450;
    writeConf(confDir, "vconv.conf", {{"adc_freq", std::to_string(hz)}});
    if (g_simSenseHook)
        writeConf(confDir, "sensor.conf", {{"hv_v_filt_len", "20"}, {"lv_v_filt_len", "20"}, {"lv_i_filt_len", "20"}, {"hv_i_filt_len", "20"}});
    if (g_ring) writeConf(confDir, "vconv.conf", g_ring->conf(g_ringOn)); // ring_c is at the plant L, set after boot
    // SIM_CONF="coil.conf:L0=80e-6,vconv.conf:plant_c_out=470e-6" appends board overrides
    if (const char *c = getenv("SIM_CONF")) {
        std::string all = c;
        for (size_t i = 0, j; i < all.size(); i = j + 1) {
            j = all.find(',', i);
            if (j == std::string::npos) j = all.size();
            std::string kv = all.substr(i, j - i);
            size_t colon = kv.find(':'), eq = kv.find('=');
            if (colon != std::string::npos && eq != std::string::npos && eq > colon)
                writeConf(confDir, kv.substr(0, colon).c_str(), {{kv.substr(colon + 1, eq - colon - 1), kv.substr(eq + 1)}});
        }
    }
    if (paranoia0) writeConf(confDir, "limits.conf", {{"reverse_current_paranoia", "0"}});
    if (const char *d = getenv("SIM_DRV")) {
        if (strcmp(d, "mcpwm") && strcmp(d, "ledc")) { printf("SIM_DRV=%s: want mcpwm or ledc\n", d); exit(1); }
        g_drvMcpwm = !strcmp(d, "mcpwm");
    }
    if (g_drvMcpwm) writeConf(confDir, "vconv.conf", {{"pwm_clk", "160000000"}});
    if (g_ring) {
        char l0[24];
        snprintf(l0, sizeof l0, "%g", g_ring->l0Conf);
        writeConf(confDir, "coil.conf", {{"L0", l0}});
        if (g_drvMcpwm && g_liveOffset && g_ring->rectOffsetNs != 0) {
            snprintf(l0, sizeof l0, "%g", g_ring->rectOffsetNs);
            writeConf(confDir, "coil.conf", {{"rect_offset_ns", l0}, {"rect_offset_drv", "vconv"}, {"rect_offset_cal", "1"}});
        }
    }

    // setup(): the parts of setupConverterAndMppt() that the RT path needs
    ConfFile boardConf{"/littlefs/conf/board.conf"};
    ConfFile limitsConf{"/littlefs/conf/limits.conf"};
    Limits lim{limitsConf};
    setupSensors(boardConf, lim);
    if (const char *e = getenv("SIM_NOTCH_DB")) adcSampler.notchAmp = NotchFilter::gainAmp((float) atof(e));
    mppt.initSensors(boardConf);
    ConfFile coilConf{"/littlefs/conf/coil.conf"};
    ConfFile chargerConf{"/littlefs/conf/charger.conf"};
    ConfFile converterConf{"/littlefs/conf/converter.conf"};
    mppt.charger.begin(chargerConf);
    converter.init(converterConf, boardConf, coilConf);
    mppt.rectCal.autoRun = getenv("SIM_RCAL_AUTO") && coilConf.getByte("rect_cal_auto", 1);
    mppt.rectCal.persist = rectCalPersist;
    mppt.rectCal.init(converter.getRectOnOffset(), !converter.rectOffsetNeedsCal());
    ConfFile trackerConf{"/littlefs/conf/tracker.conf", true};
    mppt.begin(trackerConf, boardConf, converterConf, lim, TeleConf{});
    if (g_app.setupErr) { printf("setupErr\n"); exit(2); }
    adcSampler.begin(); // loopRT prologue
    setLoopRateMin();
    printf("# sim tick %u us, pwm_freq %lu, Vbat_max %.2f, Iout_max %.1f, p_max %.0f\n", g_simTickUs,
           (unsigned long) converter.getPwmFrequency(), mppt.charger.params.Vbat_max, lim.Iout_max, lim.P_max);
    printf("# gate timing %s: pwmMax %u, minLS %u, maxHS %u, count %.3f ns, rect_offset %d ct\n", g_drvMcpwm ? "mcpwm" : "ledc",
           converter.pwmMaxDriver(), converter.getRectOnPwmMin(), converter.pwmCtrlMax, 1e9f / converter.getPwmTickRate(),
           converter.getRectOnOffset());
    {
        // the knobs in effect (sensor.conf via SIM_CONF); 99 % step settling of the two-pole EWM: 6.64 (span + 1) / 2 ticks
        auto span = [](const Sensor *s) { return s ? s->ewm.avg.span() : 0u; };
        auto ms = [&](const Sensor *s) { return 6.64f * (float) (span(s) + 1) / 2 / (float) hz * 1e3f; };
        printf("# filters ripple %u notch_q %.1f depth %.1f dB despike %.1f | span vin %u vout %u iout %u iin %u | settle99"
               " vin %.0f vout %.0f iout %.0f iin %.0f ms at %d Hz\n", (unsigned) adcSampler.rippleMode, adcSampler.notchQ,
               20 * std::log10(adcSampler.notchAmp), Sensor::despikeK, span(sensors.Vin), span(sensors.Vout),
               span(sensors.Iout), span(sensors.Iin), ms(sensors.Vin), ms(sensors.Vout), ms(sensors.Iout), ms(sensors.Iin), hz);
    }
}

struct Probe {
    double t0;
    float voutPeakSensor = -1, voutPeakPlant = -1;
    float ioutBefore, voutBefore, vinBefore, pBefore;
    size_t tripIdx0;
    double firstOffT = -1;
    // bmsCutoffSignature() terms, evaluated while the converter runs (bmsCutoff() is gated on that)
    uint32_t nOn = 0, nC[4] = {}, nThree = 0, nAll = 0;
    float minIRatio = INFINITY, maxDvRatio = -INFINITY;
};

// call after a tick that started with the converter on: sensors hold what protect() saw
static void probeDetector(Probe &p) {
    const float ioutMin = std::max(1.f, mppt.limits.Iout_max * 0.05f);
    const float dvMin = mppt.charger.params.Vbat_max * 0.02f;
    const float i = sensors.Iout->med3.get(), ia = sensors.Iout->ewm.avg.get();
    const float v = sensors.Vout->med3.get(), va = sensors.Vout->ewm.avg.get();
    const float vi = sensors.Vin->med3.get(), via = sensors.Vin->ewm.avg.get();
    bool c[4] = {ia > ioutMin, i < ia * 0.25f, v > va + dvMin, vi > via};
    int n = 0;
    for (int k = 0; k < 4; ++k) if (c[k]) { ++p.nC[k]; ++n; }
    ++p.nOn;
    if (n == 3) ++p.nThree;
    if (n == 4) ++p.nAll;
    if (c[0]) p.minIRatio = std::min(p.minIRatio, i / ia);
    p.maxDvRatio = std::max(p.maxDvRatio, (v - va) / dvMin);
}

static Probe probeStart() {
    Probe p{};
    p.t0 = tNow();
    g_vconv.takeVoutMax();
    p.ioutBefore = sensors.Iout->ewm.avg.get();
    p.voutBefore = sensors.Vout->ewm.avg.get();
    p.vinBefore = sensors.Vin->ewm.avg.get();
    p.pBefore = p.ioutBefore * p.voutBefore;
    p.tripIdx0 = g_trips.size();
    g_eventT = p.t0;
    g_logSince.clear();
    return p;
}

// run for `sec`, tracing every `traceEvery` s; per-tick trace for the first `fineMs` after start
static void run(double sec, double traceEvery, Probe *probe = nullptr, double fineMs = 0) {
    double tEnd = tNow() + sec, nextTrace = tNow();
    bool wasOn = !converter.disabled();
    while (tNow() < tEnd) {
        if (g_rampSec > 0) {
            double f = std::min(1.0, (tNow() - g_rampT0) / g_rampSec);
            g_vconv.setPv((float) (g_rampFrom + (g_rampTo - g_rampFrom) * f), g_vconv.getVoc(), g_vconv.getPvK());
            if (f >= 1.0) g_rampSec = 0;
        }
        bool onBefore = !converter.disabled();
        const double tIt = tNow();
        loopRTIter();
        g_qOut += g_vconv.getIoutAvg() * (tNow() - tIt);
        if (g_tickHook) g_tickHook();
        if (mppt.sensorPhysicalI) { // loopNetwork_task
            const uint64_t ms = esp_timer_get_time() / 1000;
            selftestUrgent(ms), bfTestTick((uint32_t) ms);
        }
        if (g_pDump) {
            const float r[6] = {(float) tNow(), sensors.Iout->ewm.avg.get(), sensors.Vout->ewm.avg.get(),
                                (float) converter.getCtrlOnPwmCnt(), (float) mppt.tracker.slowMode,
                                g_vconv.getVin() * g_vconv.pvCurrent(g_vconv.getVin())};
            fwrite(r, 4, 6, g_pDump);
        }
        if (probe && onBefore) probeDetector(*probe);
        mppt.tempPollStale(wallClockUs());
        if ((wallClockUs() - lastLfWorkUs) >= lfPeriod or !lastLfWorkUs) {
            loopLF(wallClockUs());
            lastLfWorkUs = wallClockUs();
        }
        bool on = !converter.disabled();
        if (g_trkT1 > 0 && tNow() >= g_trkT0 && tNow() <= g_trkT1) {
            static time_ms lastT = 0;
            const auto &tr = mppt.tracker;
            if (tr._time != lastT) {
                lastT = tr._time;
                const float v = g_vconv.getVin();
                printf("%9.3f trk: D=%u Vin=%.2f/%.2f Ppv=%.2f Pm=%.3f dP=%+.3f ref=%.3f dir=%c%s lim=%u mode=%s dcm=%d M=%.3f sr=%d LS=%u/%u bf=%d Io=%.3f/%.3f\n",
                       tNow(), converter.getCtrlOnPwmCnt(), v, sensors.Vin->ewm.avg.get(), v * g_vconv.pvCurrent(v),
                       tr._curPower, tr.dP, tr._lastPower, tr._direction ? '+' : '-', tr.slowMode ? " slow" : "",
                       (unsigned) mppt.teleSnap().limIdx, modeStr(), (int) converter.inDCM(), g_vconv.getVout() / v,
                       (int) converter.syncRectEnabled_(), converter.getRectOnPwmCnt(), converter.getRectOnPwmMax(),
                       (int) mppt.bflow.state(), g_vconv.getIoutAvg(), sensors.Iout->ewm.avg.get());
            }
        }
        if (g_fineT1 > 0 && tNow() >= g_fineT0 && tNow() <= g_fineT1) {
            printf("%9.4f fine: Vin last=%.2f med=%.2f ewm=%.2f | Vout last=%.3f med=%.3f ewm=%.3f n=%lu | Iout last=%.2f med=%.2f ewm=%.2f | D=%u %s cal=%d\n",
                   tNow(), sensors.Vin->last, sensors.Vin->med3.get(), sensors.Vin->ewm.avg.get(), sensors.Vout->last, sensors.Vout->med3.get(), sensors.Vout->ewm.avg.get(),
                   (unsigned long) sensors.Vout->numSamples, sensors.Iout->last, sensors.Iout->med3.get(),
                   sensors.Iout->ewm.avg.get(), converter.getCtrlOnPwmCnt(), modeStr(), (int) adcSampler.isCalibrating());
        }
        if (probe) {
            probe->voutPeakSensor = std::max(probe->voutPeakSensor, sensors.Vout->last);
            float vMax = g_vconv.takeVoutMax();
            if (tNow() - probe->t0 < 1.0) probe->voutPeakPlant = std::max(probe->voutPeakPlant, vMax);
            if (wasOn && !on && probe->firstOffT < 0) probe->firstOffT = tNow();
            if ((tNow() - probe->t0) * 1e3 < fineMs) traceLine("  ");
        }
        g_nStarts += on && !wasOn;
        if (on && !wasOn) g_onT.push_back(tNow());
        if (on != wasOn && g_verbose) printf("%9.4f --- converter %s\n", tNow(), on ? "ON" : "OFF");
        wasOn = on;
        if (traceEvery > 0 && tNow() >= nextTrace) {
            traceLine();
            nextTrace += traceEvery;
        }
    }
}

static void report(const char *name, const Probe &p) {
    printf("\n== %s: event at t=%.4f s, before: Vin=%.2f Vout=%.3f Iout=%.2f P=%.1f\n", name, p.t0, p.vinBefore,
           p.voutBefore, p.ioutBefore, p.pBefore);
    if (g_trips.size() > p.tripIdx0) {
        auto &t = g_trips[p.tripIdx0];
        printf("== first protection: [%s] backoff %us after %.1f ms\n", t.who.c_str(), t.sec, (t.t - p.t0) * 1e3);
        for (size_t i = p.tripIdx0; i < g_trips.size() && i < p.tripIdx0 + 12; ++i)
            printf("==   trip %zu: t=%.4f (+%.1f ms) [%s] %us\n", i - p.tripIdx0, g_trips[i].t,
                   (g_trips[i].t - p.t0) * 1e3, g_trips[i].who.c_str(), g_trips[i].sec);
        if (g_trips.size() - p.tripIdx0 > 12) printf("==   ... %zu trips total\n", g_trips.size() - p.tripIdx0);
    } else {
        printf("== no protection trip\n");
    }
    printf("== detector terms over %u on-ticks: ioutAvg>min %u, iout<avg/4 %u, dVout>2%%Vbat_max %u, Vin>avg %u;"
           " 3-of-4 %u, all %u; min iout/avg %.3f, max dVout/dvMin %.2f\n",
           p.nOn, p.nC[0], p.nC[1], p.nC[2], p.nC[3], p.nThree, p.nAll, p.minIRatio, p.maxDvRatio);
    if (p.firstOffT >= 0) printf("== converter first off at +%.1f ms\n", (p.firstOffT - p.t0) * 1e3);
    printf("== peak Vout: sensor(last) %.3f V, plant (per PWM cycle, 1 s) %.3f V\n", p.voutPeakSensor, p.voutPeakPlant);
}

static void settle(double sec) {
    run(sec, 2.0);
    traceLine("settled ");
}

// ---- weather scenarios (wx-*) ----
using Track = std::vector<std::pair<float, float>>; // (t [s], value): piecewise linear, held outside

static float trackAt(const Track &tr, double t, float dflt) {
    if (tr.empty()) return dflt;
    if (t <= tr.front().first) return tr.front().second;
    if (t >= tr.back().first) return tr.back().second;
    size_t i = 1;
    while (tr[i].first < t) ++i;
    return tr[i - 1].second + (tr[i].second - tr[i - 1].second) * ((float) t - tr[i - 1].first) / (tr[i].first - tr[i - 1].first);
}

// flat, 2026-11-14 11:20:00..11:35:00 UTC: P / 776 W (1 s means, reduced to 2 % max error)
static const Track kCloud1120 = {
    {0, 0.948f}, {10, 0.943f}, {12, 0.890f}, {14, 0.922f}, {16, 0.630f}, {17, 0.540f}, {18, 0.521f}, {20, 0.387f},
    {25, 0.285f}, {36, 0.249f}, {42, 0.248f}, {48, 0.294f}, {49, 0.328f}, {50, 0.452f}, {52, 0.571f}, {54, 0.784f},
    {56, 0.703f}, {57, 0.712f}, {59, 0.953f}, {61, 0.946f}, {63, 0.834f}, {64, 0.894f}, {65, 0.892f}, {66, 0.815f},
    {67, 0.794f}, {68, 0.889f}, {69, 0.768f}, {70, 0.563f}, {73, 0.522f}, {75, 0.441f}, {77, 0.505f}, {79, 0.504f},
    {81, 0.435f}, {85, 0.397f}, {89, 0.438f}, {91, 0.539f}, {93, 0.762f}, {94, 0.807f}, {95, 0.911f}, {96, 0.940f},
    {101, 0.892f}, {110, 0.901f}, {113, 0.870f}, {114, 0.902f}, {119, 0.883f}, {187, 0.924f}, {189, 0.917f}, {191,
    0.807f}, {192, 0.799f}, {194, 0.880f}, {196, 0.814f}, {197, 0.863f}, {198, 0.826f}, {205, 0.932f}, {211,
    0.955f}, {212, 0.940f}, {213, 0.876f}, {215, 0.892f}, {217, 0.652f}, {218, 0.615f}, {222, 0.369f}, {223,
    0.337f}, {225, 0.392f}, {226, 0.346f}, {228, 0.461f}, {229, 0.354f}, {230, 0.328f}, {232, 0.365f}, {233,
    0.423f}, {234, 0.513f}, {235, 0.659f}, {236, 0.669f}, {237, 0.557f}, {240, 0.521f}, {241, 0.549f}, {243,
    0.879f}, {244, 0.974f}, {251, 0.947f}, {253, 0.900f}, {254, 0.932f}, {258, 0.940f}, {293, 0.927f}, {296,
    0.909f}, {298, 0.830f}, {299, 0.830f}, {301, 0.890f}, {303, 0.904f}, {304, 0.877f}, {306, 0.920f}, {314,
    0.892f}, {315, 0.916f}, {319, 0.909f}, {323, 0.869f}, {324, 0.907f}, {329, 0.913f}, {332, 0.877f}, {336,
    0.937f}, {342, 0.920f}, {347, 0.942f}, {349, 0.888f}, {351, 0.926f}, {353, 0.817f}, {355, 0.883f}, {356,
    0.850f}, {357, 0.740f}, {358, 0.672f}, {360, 0.688f}, {362, 0.574f}, {363, 0.558f}, {364, 0.669f}, {367,
    0.569f}, {369, 0.577f}, {370, 0.548f}, {372, 0.419f}, {375, 0.344f}, {384, 0.302f}, {389, 0.340f}, {390,
    0.380f}, {391, 0.465f}, {393, 0.548f}, {396, 0.524f}, {397, 0.607f}, {398, 0.801f}, {399, 0.937f}, {401,
    0.982f}, {406, 0.979f}, {408, 0.948f}, {415, 0.969f}, {418, 0.920f}, {420, 0.971f}, {429, 0.947f}, {431,
    0.983f}, {438, 0.991f}, {441, 0.978f}, {442, 0.939f}, {443, 0.978f}, {447, 0.989f}, {450, 0.956f}, {451,
    0.983f}, {457, 0.983f}, {458, 0.944f}, {463, 0.987f}, {468, 0.942f}, {471, 0.999f}, {472, 0.968f}, {474,
    1.000f}, {478, 0.985f}, {480, 0.932f}, {482, 0.991f}, {483, 0.956f}, {486, 0.684f}, {488, 0.570f}, {490,
    0.572f}, {491, 0.640f}, {492, 0.628f}, {495, 0.446f}, {496, 0.463f}, {501, 0.382f}, {508, 0.399f}, {512,
    0.502f}, {513, 0.497f}, {514, 0.553f}, {516, 0.828f}, {518, 0.963f}, {519, 0.963f}, {521, 0.890f}, {522,
    0.964f}, {523, 0.972f}, {525, 0.864f}, {526, 0.662f}, {527, 0.531f}, {528, 0.550f}, {530, 0.688f}, {532,
    0.661f}, {533, 0.737f}, {534, 0.904f}, {535, 0.962f}, {536, 0.956f}, {537, 0.926f}, {538, 0.809f}, {539,
    0.782f}, {540, 0.839f}, {542, 0.810f}, {544, 0.626f}, {545, 0.606f}, {547, 0.830f}, {548, 0.842f}, {549,
    0.662f}, {550, 0.432f}, {551, 0.379f}, {563, 0.311f}, {569, 0.325f}, {570, 0.350f}, {572, 0.480f}, {573,
    0.647f}, {574, 0.738f}, {576, 0.645f}, {578, 0.617f}, {586, 0.722f}, {587, 0.760f}, {589, 0.734f}, {590,
    0.812f}, {591, 0.799f}, {594, 0.533f}, {597, 0.378f}, {602, 0.272f}, {606, 0.239f}, {620, 0.247f}, {630,
    0.302f}, {635, 0.368f}, {638, 0.455f}, {642, 0.469f}, {646, 0.284f}, {656, 0.229f}, {808, 0.111f}, {899, 0.116f}
};

// flat 2026-12-04 from 10:18:00 (a) / 11:03:00 (b) UTC, cloud edges: max(P, k x fry P) / 776 W (k 1.134 / 1.146, the
// units' median ratio, so the drift dips stay out of the light), 1 s means reduced to 1 % max error; -V: battery EMF =
// fry Uo - 0.036 x flat I (a: the -1.1 V load step at 816 s that moved Vin at a constant duty)
static const Track kEdge1204a = {
    {0, 0.671f}, {88, 0.647f}, {204, 0.686f}, {282, 0.704f}, {375, 0.699f}, {500, 0.655f}, {561, 0.618f},
    {586, 0.632f}, {637, 0.713f}, {677, 0.711f}, {703, 0.717f}, {742, 0.717f}, {782, 0.716f}, {811, 0.715f},
    {841, 0.700f}, {854, 0.700f}, {884, 0.676f}, {906, 0.647f}, {941, 0.575f}, {959, 0.569f}, {1005, 0.692f},
    {1036, 0.716f}, {1082, 0.693f}, {1144, 0.527f}, {1163, 0.518f}, {1190, 0.561f}, {1205, 0.534f}, {1232, 0.435f},
    {1250, 0.426f}, {1287, 0.425f}, {1351, 0.367f}, {1416, 0.411f}, {1493, 0.421f}, {1560, 0.398f}, {1585, 0.389f},
    {1607, 0.432f}, {1631, 0.516f}, {1677, 0.601f}, {1679, 0.602f}
};
static const Track kEdge1204aV = {
    {0, 26.57f}, {815, 26.59f}, {816, 26.52f}, {817, 26.34f}, {819, 25.74f}, {820, 25.56f}, {838, 25.34f},
    {875, 25.15f}, {965, 25.08f}, {1008, 25.00f}, {1256, 24.92f}, {1492, 24.85f}, {1494, 24.70f}, {1497, 24.84f},
    {1501, 24.80f}, {1513, 24.86f}, {1575, 24.91f}, {1577, 25.08f}, {1581, 24.90f}, {1584, 24.94f}, {1589, 24.86f},
    {1679, 24.85f}
};
static const Track kEdge1204b = {
    {0, 0.772f}, {9, 0.785f}, {72, 0.703f}, {93, 0.677f}, {121, 0.602f}, {142, 0.588f}, {183, 0.470f}, {258, 0.327f},
    {266, 0.305f}, {270, 0.308f}, {318, 0.322f}, {331, 0.354f}, {357, 0.415f}, {380, 0.474f}, {390, 0.512f},
    {420, 0.619f}, {454, 0.680f}, {509, 0.694f}, {528, 0.640f}, {549, 0.555f}, {567, 0.555f}, {589, 0.642f},
    {615, 0.756f}, {638, 0.788f}, {676, 0.786f}, {719, 0.775f}, {741, 0.702f}, {766, 0.603f}, {791, 0.573f},
    {813, 0.608f}, {879, 0.735f}, {919, 0.761f}, {1021, 0.744f}, {1042, 0.710f}, {1062, 0.737f}, {1070, 0.764f},
    {1124, 0.780f}, {1178, 0.796f}, {1256, 0.748f}, {1291, 0.714f}, {1309, 0.725f}, {1339, 0.716f}, {1399, 0.676f},
    {1416, 0.619f}, {1441, 0.508f}, {1450, 0.498f}, {1471, 0.541f}, {1494, 0.554f}, {1521, 0.533f}, {1549, 0.613f},
    {1586, 0.754f}, {1628, 0.809f}, {1666, 0.810f}, {1679, 0.798f}
};
static const Track kEdge1204bV = {
    {0, 24.80f}, {173, 24.78f}, {265, 24.78f}, {498, 24.74f}, {591, 24.73f}, {593, 24.58f}, {594, 24.47f},
    {595, 24.48f}, {597, 24.70f}, {601, 24.58f}, {607, 24.72f}, {674, 24.78f}, {675, 24.85f}, {677, 25.19f},
    {678, 25.20f}, {680, 24.86f}, {682, 24.77f}, {687, 24.95f}, {690, 24.77f}, {795, 24.79f}, {902, 24.80f},
    {1057, 24.78f}, {1059, 25.33f}, {1060, 25.67f}, {1062, 25.79f}, {1068, 25.79f}, {1069, 25.63f}, {1071, 25.09f},
    {1072, 24.92f}, {1088, 24.81f}, {1214, 24.80f}, {1355, 24.76f}, {1367, 24.85f}, {1378, 24.86f}, {1380, 25.42f},
    {1381, 25.75f}, {1383, 25.86f}, {1389, 25.85f}, {1393, 25.28f}, {1398, 25.15f}, {1401, 24.93f}, {1405, 24.87f},
    {1407, 24.78f}, {1411, 25.04f}, {1413, 25.15f}, {1416, 24.92f}, {1469, 24.86f}, {1472, 25.79f}, {1476, 25.89f},
    {1479, 25.90f}, {1480, 25.84f}, {1481, 25.67f}, {1483, 25.13f}, {1484, 24.98f}, {1486, 24.95f}, {1489, 25.90f},
    {1496, 25.97f}, {1497, 25.88f}, {1500, 25.13f}, {1501, 25.00f}, {1537, 24.87f}, {1540, 24.59f}, {1605, 24.49f},
    {1679, 24.56f}
};

struct Wx {
    float voc = 70, k = 0.78f, pClear = 776; // clear-sky string: Voc, Vmpp/Voc, MPP power
    uint8_t n = 1;                           // series substrings (bypass-diode sections), up to 6
    float w[6] = {1, 0, 0, 0, 0, 0};         // their Voc shares (all 0 = equal)
    float vd = 0;                            // bypass-diode drop [V]
    Track cloud, sub[6];                     // irradiance factor of the whole string / per substring
    bool beamShade = false;                  // shade blocks the beam only: substring gets min(cloud, sub)
    float vocLog = 0;                        // Voc(t) = voc + vocLog * ln(irradiance)
    float vbat = 26.6f, rbat = 0.036f;
    Track vbatT;                             // battery EMF profile
    double sweepAt = -1, statsFrom = 0, T = 600;
    std::vector<double> sweepsAt; // further requested sweeps, ascending
    std::string verdict; // sweep verdict events expected (g_verdict), "" = not checked; with sweeps after statsFrom
    size_t sweeps = 0, maxCals = 0; // maxCals: CALFAIL check, 0 = off
    float isc = 0, g[6] = {1, 1, 1, 1, 1, 1}, vocNow = 0;
    float half = 0, vocDrift = 0;           // half-substring shade, Voc drift over T (fraction)
    double driftT = 0, driftT0 = 0;          // Voc drift from driftT0 to driftT (0: T)
    bool exact = false;                      // exact series-string plant
    float gm[6] = {1, 1, 1, 1, 1, 1};        // per-substring Isc mismatch
    float ramp = 0, wobA = 0, wobF = 0;      // irradiance x exp(ramp (t - 120 s)), x (1 + wobA sin(2 pi wobF t))
    Track vocT;                              // source Voc profile (overrides vocLog)
    float iscFix = 0;                        // Isc [A] instead of the one from pClear
    bool noSink = false;                     // source does not sink current (bench PSU); default: sinks above Voc
    float manual = 0;                        // > 0: manual duty (fraction of pwmMax) instead of MPPT
    double bmsAt = -1;                       // BMS frames from then on (ibat every 4 s, highest cell every 12 s)
    float vcell = 0;                         // highest cell [V] the BMS reports
    int bmsResweep = -1;                     // BMSCAP check: 1 a re-sweep must find the MPP, 0 no further sweep
    bool ovl = false;                        // OVL check (wx-ovl-*)
    float ioutMax = 0;                       // limits.conf lv_i_max, 0 = the mock's
    Track chipT;                             // chip temperature [C] (thermal power derate above temp_derate)
    float iload = 0;                         // house load on the bus [A]: ibat = Iout - iload
    float holdAh = 0;                        // > 0: BMS charge [Ah] at t = 0 vs a 280 Ah full reference (partial hold)
    double ah = 0;                           // charge into the pack since t = 0 [Ah]
    double preFrom = -1, preTo = -1;         // HOLDSHADE: window with PV above the load
    double t0 = 0;                           // SIM_TSHIFT

    void init() {
        PvModel m;
        m.set(1, voc, k);
        float best = 0;
        for (float v = 1; v < voc; v += 0.05f) best = std::max(best, v * m.current(v));
        isc = iscFix > 0 ? iscFix : pClear / best;
        vocNow = voc;
        g_vconv.setPv(isc, voc, k);
        g_vconv.setPvBlocking(noSink);
        g_vconv.setBat(vbat - rbat * iload, rbat); // the load as a Thevenin drop of the pack
        if (manual > 0)
            g_app.opMode = OpMode::Manual,
            mppt.manualTarget = (uint16_t) std::lround(manual * (float) converter.pwmMaxDriver());
    }

    // SIM_TSHIFT: the scenario's events d s later, its t = 0 weather until then
    void shift(double d) {
        t0 = d, T += d, statsFrom += d;
        for (double *x : {&sweepAt, &preFrom, &preTo}) if (*x >= 0) *x += d;
        for (double &x : sweepsAt) x += d;
        if (bmsAt > 1) bmsAt += d;
    }

    void apply(double t) {
        t = std::max(0.0, t - t0);
        const float c = trackAt(cloud, t, 1) * std::exp(ramp * (float) std::max(0.0, t - 120)) *
                        (1 + wobA * (float) std::sin(6.283185 * wobF * t));
        float gMax = 0;
        for (uint8_t i = 0; i < n; ++i) {
            const float s = trackAt(sub[i], t, 1);
            if (half > 0) g_vconv.setPvHalf(i, s < 1 ? 1.f / s : 1.f); // half the cells shaded, the other half in full light
            g[i] = (beamShade ? std::min(c, s) : c * s) * gm[i];
            gMax = std::max(gMax, g[i]);
        }
        g_vconv.setPvString(n, g, n > 1 && w[1] > 0 ? w : nullptr, vd);
        if (vocDrift != 0) {
            const double t1 = driftT > 0 ? driftT : T - t0;
            const float v = voc * (1 + vocDrift * (float) std::clamp((t - driftT0) / (t1 - driftT0), 0.0, 1.0));
            if (std::fabs(v - vocNow) > 1e-3f) g_vconv.setPv(isc, vocNow = v, k);
        }
        if (vocLog > 0 || !vocT.empty()) {
            const float v = !vocT.empty() ? trackAt(vocT, t, voc)
                                          : std::max(1.f, voc + vocLog * std::log(std::max(gMax, 1e-30f)));
            if (std::fabs(v - vocNow) > 1e-3f) g_vconv.setPv(isc, vocNow = v, k);
        }
        if (!vbatT.empty()) g_vconv.setBat(trackAt(vbatT, t, vbat) - rbat * iload, rbat);
        if (!chipT.empty()) g_simChipTemp = trackAt(chipT, t, 40);
    }
};

struct Peak {
    float v, p;
};

// local maxima of the plant's P(V) in ascending V; valley[i] separates peak i and i+1
static int pvPeaks(Peak pk[6], float valley[6]) {
    int n = 0;
    float p0 = 0;
    bool rising = true;
    for (float v = 1; v < g_vconv.getVoc() + 0.2f && n < 6; v += 0.1f) {
        const float p = v * g_vconv.pvCurrent(v);
        if (rising && p < p0) pk[n++] = {v - 0.1f, p0}, rising = false;
        else if (!rising && p > p0) valley[n - 1] = v - 0.1f, rising = true;
        p0 = p;
    }
    return n;
}

// ---- switch-node ring analysis (ring-* scenarios) ----
struct SweepPt {
    uint16_t h;
    float vin, vout, iout, ioutSensor;
};
static std::vector<SweepPt> g_sweepPts;
static uint16_t g_sweepEndH = 0, g_sweepEndH6 = 0;
static float g_sweepEndV = 0, g_sweepEndV6 = 0;
static double g_sweepEndT = -1, g_ringRecFrom = 0; // first sweep starting after g_ringRecFrom

static void ringTick() {
    static bool was = false;
    static uint16_t last = 0;
    const bool sw = mppt.getState() == MpptControlMode::Sweep && !converter.disabled();
    const uint16_t h = converter.getCtrlOnPwmCnt();
    if (sw && h > last && g_sweepEndT < 0 && tNow() >= g_ringRecFrom)
        g_sweepPts.push_back({h, g_vconv.getVin(), g_vconv.getVout(), g_vconv.getIoutAvg(), sensors.Iout->ewm.avg.get()});
    if (was && !sw && g_sweepEndT < 0 && !g_sweepPts.empty() && tNow() >= g_ringRecFrom) g_sweepEndT = tNow();
    if (g_sweepEndT >= 0 && !g_sweepEndH && tNow() >= g_sweepEndT + 2.0) g_sweepEndH = h, g_sweepEndV = g_vconv.getVin();
    if (g_sweepEndT >= 0 && !g_sweepEndH6 && tNow() >= g_sweepEndT + 6.0) g_sweepEndH6 = h, g_sweepEndV6 = g_vconv.getVin();
    if (!sw) last = 0;
    else last = std::max(last, h);
    was = sw;
}

// steady PV power versus HS count at the present PV/battery: a copy of the plant stepped to equilibrium at
// each count, LS as the firmware sets it in DCM (voltage ratio with its 1 % worst-case margins)
static std::vector<std::pair<uint16_t, float>> staticCurve(uint16_t hi, uint16_t step) {
    VirtualConverter v = g_vconv;
    const uint16_t pmax = v.getPwm().pwmMax, lsMin = converter.getRectOnPwmMin();
    std::vector<std::pair<uint16_t, float>> out;
    for (uint16_t h = step; h <= hi; h += step) {
        for (int k = 0; k < 3; ++k) {
            const float r = v.getVin() / v.getVout() * (0.99f / 1.01f) - 1.f;
            long ls = std::max<long>(lsMin, std::lround(h * std::max(0.f, r)));
            v.setPwmCount(0, h), v.setPwmCount(1, (uint32_t) std::min<long>(ls, pmax - h - 1));
            v.stepSeconds(0.08f, 39000);
        }
        out.emplace_back(h, v.getVin() * v.pvCurrent(v.getVin()));
    }
    return out;
}

// local maxima of P(count) within +-w points above 50 % of the maximum
static std::vector<std::pair<uint16_t, float>> localMaxima(const std::vector<std::pair<uint16_t, float>> &c, int w) {
    std::vector<std::pair<uint16_t, float>> m;
    float pMax = 0;
    for (auto &p: c) pMax = std::max(pMax, p.second);
    for (int i = 0; i < (int) c.size(); ++i) {
        bool top = c[i].second > 0.5f * pMax;
        for (int j = std::max(0, i - w); top && j <= std::min((int) c.size() - 1, i + w); ++j)
            if (c[j].second > c[i].second) top = false;
        if (top) m.push_back(c[i]);
    }
    return m;
}

static float curveAt(const std::vector<std::pair<uint16_t, float>> &c, uint16_t h) {
    float best = 0;
    int d = 1 << 30;
    for (auto &p: c) if (std::abs((int) p.first - (int) h) < d) d = std::abs((int) p.first - (int) h), best = p.second;
    return best;
}

static void ringSweepReport() {
    const uint16_t pmax = g_vconv.getPwm().pwmMax;
    const float fsw = (float) converter.getPwmFrequency(), tick = 1.f / (fsw * (float) pmax), L = g_vconv.getL();
    float d[coilfit::kMaxPts], vi[coilfit::kMaxPts], vo[coilfit::kMaxPts], io[coilfit::kMaxPts];
    std::vector<float> rLo, rHi, sLo, sHi;
    int n = 0;
    const size_t stride = std::max<size_t>(1, g_sweepPts.size() / 200);
    std::vector<SweepPt> dcm;
    for (auto &p: g_sweepPts) {
        const float D = (float) p.h / (float) pmax, cf = D * p.vin / p.vout;
        if (cf > 0.85f || cf < 0.1f || p.iout < 0.05f) continue;
        dcm.push_back(p);
        const float ideal = (p.vin - p.vout) * p.vin * D * D / (2 * p.vout * fsw * L);
        (cf < 0.5f ? rLo : rHi).push_back(p.iout / ideal - 1);
        (cf < 0.5f ? sLo : sHi).push_back(p.ioutSensor / ideal - 1);
    }
    // thin to <= kMaxPts evenly for the ring fit
    for (size_t k = 0; k < dcm.size() && n < coilfit::kMaxPts; k += std::max<size_t>(1, dcm.size() / coilfit::kMaxPts)) {
        auto &p = dcm[k];
        d[n] = (float) p.h / (float) pmax, vi[n] = p.vin, vo[n] = p.vout, io[n] = p.iout, ++n;
    }
    (void) stride;
    auto pp = [](std::vector<float> v) {
        if (v.size() < 5) return 0.f;
        std::sort(v.begin(), v.end());
        return v[(size_t) (0.95 * (double) (v.size() - 1))] - v[(size_t) (0.05 * (double) (v.size() - 1))];
    };
    const auto f = coilfit::fit(d, vi, vo, io, n, fsw);
    float ratio = 0;
    for (int i = 0; i < n; ++i) ratio += vi[i] / vo[i] / (float) n;
    const float N = f.f > 0 ? 1.f / (f.f * tick * ratio) : 0;
    printf("== RING sweep: %zu rising-duty ticks, %zu in DCM; plant Iout vs ideal DCM, p-p (5-95 %%): conduction <0.5"
           " %.0f %%, 0.5..0.85 %.0f %% (sensor ewm %.0f / %.0f %%)\n", g_sweepPts.size(), dcm.size(), 100 * pp(rLo),
           100 * pp(rHi), 100 * pp(sLo), 100 * pp(sHi));
    printf("== RING sweep fit: ring %.0f kHz (plant %.0f), period %.0f counts here = %.0f at 6.25 ns/count, Vin/Vout %.2f,"
           " ripple +-%.0f %%, %.1f periods; L from the sweep %.1f uH (plant %.1f)\n", f.f * 1e-3f,
           g_vconv.getRingF() * 1e-3f, N, N * tick / 6.25e-9f, ratio, 100 * f.amp, f.periods, f.L * 1e6f, L * 1e6f);
}

static void ringStaticReport(const char *what, const std::vector<double> &dutyHist) {
    const uint16_t hi = converter.pwmCtrlMax;
    const auto c = staticCurve(hi, 2);
    float pMax = 0;
    uint16_t hMax = 0;
    for (auto &p: c) if (p.second > pMax) pMax = p.second, hMax = p.first;
    const auto lm = localMaxima(c, 3);
    printf("== RING static P(count) now: max %.1f W at %u; %zu local maxima above 50 %%:", pMax, hMax, lm.size());
    for (size_t i = 0; i < lm.size() && i < 12; ++i) printf(" %u:%.1f%%", lm[i].first, 100 * lm[i].second / pMax);
    printf("\n");
    if (g_sweepEndT >= 0)
        printf("== RING sweep chose count %u (t=%.1f + 2 s): static P there %.1f %% of the max (max at %u); Vin %.1f V,"
               " +6 s count %u %.1f %% Vin %.1f V\n", g_sweepEndH, g_sweepEndT, 100 * curveAt(c, g_sweepEndH) / pMax, hMax,
               g_sweepEndV, g_sweepEndH6, 100 * curveAt(c, g_sweepEndH6) / pMax, g_sweepEndV6);
    if (!dutyHist.empty()) {
        double tot = 0;
        for (double x: dutyHist) tot += x;
        std::vector<std::pair<double, int>> top;
        for (int b = 0; b < (int) dutyHist.size(); ++b) if (dutyHist[b] > 0) top.emplace_back(dutyHist[b], b);
        std::sort(top.rbegin(), top.rend());
        printf("== RING %s: time at count (4-count bins):", what);
        for (size_t i = 0; i < top.size() && i < 6; ++i)
            printf(" %d: %.0f%% (static P %.1f%%)", top[i].second * 4 + 2, 100 * top[i].first / tot,
                   100 * curveAt(c, (uint16_t) (top[i].second * 4 + 2)) / pMax);
        printf("\n");
    }
}

#if SCAN_ACTIVE_DEFINED
// integration checks around a running partial peak scan (SIM_ACT=psu|manual|limit on a scan scenario)
struct ItState {
    int act = 0, step = 0;
    double t1 = 0;
    float vMax0 = 0;
    bool done = false, fail = false;
    const char *why = "";
};

static void itFail(ItState &it, const char *why) {
    if (!it.fail) it.fail = true, it.why = why;
}

static void itStep(ItState &it, double t) {
    auto &sc = mppt.scan;
    if (it.act == 1 && it.step >= 1 && g_app.psuMode() && mppt.targetDutyCycle) itFail(it, "PSU mode with a duty fade target");
    switch (it.step) {
        case 0: // wait for a probe
            if (sc.phase != PeakScan::Probe) return;
            it.t1 = t, it.step = 1;
            printf("%9.2f >>> IT action during the probe\n", t);
            if (it.act == 1) {
                if (!mppt.requestPsuSetpoint(g_vconv.getVbat() + 0.3f)) itFail(it, "psu request refused");
            } else if (it.act == 2) {
                (void) mppt.requestPsuManual(converter.getCtrlOnPwmCnt(), -1);
            } else {
                it.vMax0 = mppt.charger.params.Vbat_max;
                mppt.charger.params.Vbat_max = sensors.Vout->ewm.avg.get() - 0.2f;
            }
            return;
        case 1:
            if (t - it.t1 < 0.5) return;
            if (sc.active()) itFail(it, "scan still active 0.5 s after the action");
            if (it.act == 1 && mppt.targetDutyCycle) itFail(it, "PSU mode with a duty fade target");
            if (it.act == 2 && !g_app.manualPwm()) itFail(it, "not in manual mode");
            if (it.act == 3 && mppt.teleSnap().limIdx == 15) itFail(it, "no limiter after the cap drop");
            it.step = 2, it.t1 = t;
            return;
        case 2:
            if (it.act == 1 && (sc.active() || mppt.targetDutyCycle)) itFail(it, "PSU: scan or fade target came back");
            if (t - it.t1 < 5) return;
            if (it.act == 2) (void) mppt.requestPsuOff(); // manual -> MPPT, no sweep
            if (it.act == 3) mppt.charger.params.Vbat_max = it.vMax0;
            it.step = 3, it.t1 = t;
            return;
        case 3:
            // back in MPPT: no scan from the old reference before a new one is taken (5 s) and the period passed
            if (it.act == 2 && sc.active() && t - it.t1 < 6) itFail(it, "stale scan resumed after manual -> MPPT");
            if (t - it.t1 > 10) it.done = true, it.step = 4;
            return;
        default:
            return;
    }
}
#endif

// wx-ovl-*: per-tick maxima of Iout ewm / med3 over limits.Iout_max (the Iout-OC terms) from statsFrom
static float g_ovlEwm = 0, g_ovlMed = 0;
static double g_ovlFrom = 0;
static void ovlTick() {
    if (g_ring) ringTick();
    if (tNow() < g_ovlFrom) return;
    g_ovlEwm = std::max(g_ovlEwm, sensors.Iout->ewm.avg.get() / mppt.limits.Iout_max);
    g_ovlMed = std::max(g_ovlMed, sensors.Iout->med3.get() / mppt.limits.Iout_max);
}

static int runWx(const std::string &name, Wx &wx) {
    if (const char *e = getenv("SIM_T")) wx.T = atof(e);
    if (const char *e = getenv("SIM_TSHIFT")) wx.shift(atof(e));
    g_verbose = getenv("SIM_V") != nullptr;
    const double trEvery = getenv("SIM_TR") ? atof(getenv("SIM_TR")) : wx.T / 60;
    // exact series string by default on the bypass-diode scenarios; SIM_PV_EXACT=0/1 overrides
    g_vconv.setPvExact(getenv("SIM_PV_EXACT") ? atoi(getenv("SIM_PV_EXACT")) != 0 : wx.exact);
    wx.init();
    wx.apply(0);
    // a BMS cell topic is configured, as on a live board: the start path waits for its data
    if (wx.bmsResweep >= 0 || wx.holdAh > 0) mppt.charger.beginMqtt(ConfFile{{"cell_voltages_max_topic", "bms"}});
    // a full a day ago (BMS reference 280 Ah), holiday mode forced on: the deficit puts it at the ceiling
    static ChargerRtc holdRtc{};
    if (wx.holdAh > 0) {
        auto &r = holdRtc;
        r.magic = ChargerRtc::MAGIC, r.fullAgeS = 86400, r.bmsRef = 280.f, r.holiday = 1, r.override_ = 1;
        r.sum = r.checksum(), r.bmsOff = 0, r.offSum = r.offChecksum();
        mppt.charger.attachRtc(&r);
    }
    // HOLDSHADE: before the shade, chunks out of the partial hold, ibat sum / time, charge in, CV-limited time
    double hsOut = 0, hsIb = 0, hsT = 0, hsAhIn = 0, hsCv = 0, hsHoldT = 0;
    float hsIbMax = -1e9f;
    std::vector<double> dutyHist;
    if (g_ring) g_tickHook = ringTick, dutyHist.assign(1024, 0.0), g_ringRecFrom = std::max(0.0, wx.sweepAt);
    printf("# %s: clear-sky MPP %.0f W, Isc %.2f A, Voc %.0f V, %u substring(s), bat %.2f V / %.3f ohm, %.0f s\n",
           name.c_str(), wx.pClear, wx.isc, wx.voc, (unsigned) wx.n, wx.vbat, wx.rbat, wx.T);
    printf("#        t  g(substrings)     | PLANT Vin   Ppv | GMPP V     P  peaks | CTRL state D lim\n");

    enum { OFF, SWEEP, LIMIT, WRONG, TRACK, SCAN, NCAT };
    struct { // == ENERGY: whole-run energies, limiter overshoot (time, max, integral) of plant Vout / Iout
        double t, eG, ePv, eUse, eCc, tVo, vos, tIo, ios, tVoA, vosA, tIoA, iosA; // ...A: from t = 0, as the energy
        float vo, io, voA, ioA;
    } fa{};
    double eG = 0, eUse = 0, ePv = 0, eCc = 0, eOut = 0, eCtl = 0, tCat[NCAT] = {}, loss[NCAT] = {}, tStat = 0;
    float ccK = 1; // this chunk's cap-compliant share of pPv
    struct Span { // vOp..pG: at the largest gap
        double t0, t1, lost;
        float vOp, pOp, vG, pG;
    };
    std::vector<Span> wrong;
    bool inWrong = false;
    float pGLast = 0;
    Peak pk[6];
    float valley[6], key[7] = {-1, -1, -1, -1, -1, -1, -1};
    int nPk = 0, maxPk = 0;
    struct { double t0, n, dv, run, longest, off1, off2, abs, nAll; } vb{wx.statsFrom, 0, 0, 0, 0, 0, 0, 0, 0};
    // scan probes against the plant at the scan start (maxima and probe powers from one plant state); the outcome from
    // where the operating point landed 5 s after the scan ended, on the plant then (PROBE lines)
    struct ProbeRec {
        Peak pk[6];
        float valley[6], vc[6], rel[6], v0, bestV;
        int n, nc, iG, iOp;
        char end;
        double tIdle;
    } pr{};
    bool prAct = false;
    int prN[7] = {}; // ok, hit, miss (placement), miss (noise), wrong, partial, light
    double prErrG = 0, prErrGMax = 0, prRelG = 0;
    int prNG = 0;
    auto basin = [](const ProbeRec &r, float v) {
        int b = 0;
        while (b + 1 < r.n && v > r.valley[b]) ++b;
        return b;
    };
    // tracker steady state: duty and Vin while tracking, slow-mode time, reversals, slow-mode entries
    double dN = 0, dS = 0, dS2 = 0, vS = 0, vS2 = 0, tSlow = 0, lossSlow = 0;
    float slowDvMax = 0; // largest |Vin - Vmpp| / Vmpp in slow mode
    float dMin = 1e9f, dMax = 0, vMin = 1e9f, vMax = 0;
    uint32_t nRev = 0, nSlowIn = 0;
    time_ms lastRev = 0;
    bool wasSlow = false;
    double holdAt = getenv("SIM_HOLD") ? atof(getenv("SIM_HOLD")) : -1; // tracker output x0 from then on
    struct { // SIM_DPN=t: decision noise at a fixed duty from t (== DPNOISE); per mode: periods, dP sums, crossings
        double at = -1, n[2] = {}, s[2] = {}, s2[2] = {}, x[2] = {}, snr = 0, snrHi = 0, nSnr = 0;
        time_ms t = 0;
        float p = NAN;
        int slow = -1, mode = 0;
    } dpn;
    if (const char *e = getenv("SIM_DPN")) dpn.at = atof(e);
    // reverse output current per 20 ms slice (plant truth); time on above the LS min pulse's carry-over ratio
    double iMin = 0, tNeg = 0, qNeg = 0, tAbove = 0, tAboveDcm = 0;
    float mOnMax = 0;
    const unsigned starts0 = g_nStarts;
    struct OvlEp { double t0, t1; float pIn, pMax; };
    std::vector<OvlEp> ovl;
    if (wx.ovl) g_tickHook = ovlTick, g_ovlFrom = wx.statsFrom;
    const float mCrit = 1.f - (float) converter.getRectOnPwmMin() /
                              ((float) converter.pwmMaxDriver() + (float) converter.getDtLhTicks());

#if SCAN_ACTIVE_DEFINED
    ItState it{};
    if (const char *e = getenv("SIM_ACT")) it.act = !strcmp(e, "psu") ? 1 : !strcmp(e, "manual") ? 2 : !strcmp(e, "limit") ? 3 : 0;
#endif
    float ds[4] = {0, 0, 0, 0};
    const bool dstep = name == "wx-dstep" && getenv("SIM_DSTEP") && sscanf(getenv("SIM_DSTEP"), "%f,%f,%f,%f", ds, ds + 1, ds + 2, ds + 3) == 4;
    int dsN = dstep ? 2 * (int) std::lround((ds[1] - ds[0]) / ds[2]) + 1 : 0, dsI = -1;
    double dsT0 = 30, dsAcc[5] = {};
    if (dstep) wx.T = dsT0 + ds[3] * dsN + 1;
    for (double nextTr = 0; tNow() < wx.T;) {
        const double tb = tNow();
        if (dstep && tb >= dsT0) {
            const int i = (int) ((tb - dsT0) / ds[3]);
            if (i != dsI) {
                if (dsI >= 0 && dsAcc[0] > 0)
                    printf("DSTEP %c D=%u/%u Vin=%.2f Ppv=%.3f Pm=%.3f LS=%.0f | pwmMax %u f %u Vo %.3f plant dcm %d iL %.3f iLsOff %.3f lim %u\n", dsI <= dsN / 2 ? 'u' : 'd', mppt.manualTarget.load(),
                           converter.getCtrlOnPwmCnt(), dsAcc[1] / dsAcc[0], dsAcc[2] / dsAcc[0], dsAcc[3] / dsAcc[0], dsAcc[4] / dsAcc[0],
                           g_vconv.getPwm().pwmMax, (unsigned) g_vconv.getPwm().pwmFreq, g_vconv.getVout(), (int) g_vconv.inDcm(), g_vconv.getIL(), g_vconv.getILsOff(), (unsigned) mppt.teleSnap().limIdx);
                dsI = i, std::fill(dsAcc, dsAcc + 5, 0.0);
                const int k = i <= dsN / 2 ? i : dsN - 1 - i;
                if (i < dsN) {
                    const auto d = (uint16_t) std::lround(ds[0] + ds[2] * (float) k);
                    mppt.manualTarget = d;
                    if (getenv("SIM_DSTEP_MPPT")) mppt.speedScale = 0, converter.pwmPerturb((int16_t) (d - converter.getCtrlOnPwmCnt()));
                }
            }
            if (tb - dsT0 - ds[3] * i > ds[3] * 0.5) {
                const float v = g_vconv.getVin();
                dsAcc[0] += 1, dsAcc[1] += v, dsAcc[2] += v * g_vconv.pvCurrent(v),
                    dsAcc[3] += sensors.Vout->ewm.avg.get() * sensors.Iout->ewm.avg.get(), dsAcc[4] += converter.getRectOnPwmCnt();
            }
        }
        wx.apply(tb);
        {
            static double openAt = getenv("SIM_OPEN_AT") ? atof(getenv("SIM_OPEN_AT")) : -1;
            static bool opened = false;
            static float vmx = 0;
            if (openAt >= 0 && tb >= openAt) {
                printf("%9.3f >>> OPEN bat: D=%u Vin=%.2f Vout=%.2f Iout=%.2f mode=%s\n", tb, converter.getCtrlOnPwmCnt(),
                       g_vconv.getVin(), g_vconv.getVout(), g_vconv.getIoutAvg(), modeStr());
                g_vconv.setBat(0, 1e9f), g_vconv.takeVoutMax(), openAt = -1, opened = true;
            } else if (opened) {
                const float m = g_vconv.takeVoutMax();
                if (m > vmx) vmx = m, printf("%9.3f >>> VOUTMAX %.2f\n", tb, vmx);
            }
        }
        if (holdAt >= 0 && tb >= holdAt) mppt.speedScale = 0, holdAt = -1;
        if (dpn.at >= 0 && tb >= dpn.at) { // SIM_DPN: tracker output held, first half fast mode, second half slow
            mppt.speedScale = 0, dpn.mode = tb >= dpn.at + (wx.T - dpn.at) / 2;
            mppt.tracker.setSlowMode(dpn.mode); // the tracker may switch inside a chunk: the period counts as forced
        }
        {
            // SIM_KICK=t,counts[,period]: the duty jumps by counts at t [s] (again every period): an operating point
            // left off the MPP (a sweep landing, a scan's return)
            static float kk[3] = {-1, 0, 0};
            static bool kkOn = getenv("SIM_KICK") && sscanf(getenv("SIM_KICK"), "%f,%f,%f", kk, kk + 1, kk + 2) >= 2;
            if (kkOn && kk[0] >= 0 && tb >= kk[0] && mppt.getState() == MpptControlMode::MPPT) {
                printf("%9.2f >>> kick %+.0f (D=%u Vin=%.2f)\n", tb, kk[1], converter.getCtrlOnPwmCnt(), g_vconv.getVin());
                converter.pwmPerturb((int16_t) kk[1]);
                kk[0] = kk[2] > 0 ? kk[0] + kk[2] : -1;
            }
        }
        {
            // SIM_RIPPLE_DRIFT=dHz,period: the bus ripple frequency swings +-dHz around vbat_ac_freq (off-grid inverter)
            static float rd[3] = {0, 1, -1};
            static bool rdOn = getenv("SIM_RIPPLE_DRIFT") && sscanf(getenv("SIM_RIPPLE_DRIFT"), "%f,%f", rd, rd + 1) == 2;
            if (rdOn) {
                if (rd[2] < 0) rd[2] = g_vconv.getVbatAcFreq();
                g_vconv.setBatRipple(g_vconv.getVbatAcAmp(), rd[2] + rd[0] * std::sin(2 * (float) M_PI * (float) tb / rd[1]),
                                     g_vconv.getVbatAcShape());
            }
        }
        {
            // SIM_DC=ta,duty,tb: console `dc duty` at ta, `mppt` at tb
            static float dc[3] = {-1, 0, -1};
            static bool dcInit = getenv("SIM_DC") && sscanf(getenv("SIM_DC"), "%f,%f,%f", dc, dc + 1, dc + 2) == 3;
            if (dcInit && dc[0] >= 0 && tb >= dc[0]) {
                printf("%9.2f >>> dc %.0f (D=%u Vin=%.2f sweeping=%d)\n", tb, dc[1], converter.getCtrlOnPwmCnt(),
                       g_vconv.getVin(), (int) mppt.isSweeping());
                (void) mppt.requestPsuManual((uint16_t) dc[1], -1), dc[0] = -1;
            } else if (dcInit && dc[0] < 0 && dc[2] >= 0 && tb >= dc[2]) {
                printf("%9.2f >>> mppt (D=%u Vin=%.2f)\n", tb, converter.getCtrlOnPwmCnt(), g_vconv.getVin());
                (void) mppt.requestPsuOff(), dc[2] = -1;
            }
        }
        {
            // SIM_CIN=t,passes,pass_ms,dv: console `cin-probe` at t; SIM_TELE=<file>: the 20 ms telemetry fields
            // (t, Ui, P, pwm_duty) for etc/cin_probe.py fit --csv
            static float ci[4] = {-1, 5, 1000, 6};
            static bool ciOn = getenv("SIM_CIN") && sscanf(getenv("SIM_CIN"), "%f,%f,%f,%f", ci, ci + 1, ci + 2, ci + 3) == 4;
            static FILE *tele = getenv("SIM_TELE") ? ::fopen(getenv("SIM_TELE"), "w") : nullptr;
            if (ciOn && ci[0] >= 0 && tb >= ci[0]) {
                const uint32_t tk = mppt.requestCinProbe((uint8_t) ci[1], (uint16_t) ci[2], ci[3]);
                run(0.005, 0);
                printf("%9.2f >>> cin-probe %s (D=%u Vin=%.2f C_in=%.3g)\n", tb,
                       mppt.getPsuCommandError(tk) == PsuSetpointError::None && mppt.isPsuCommandDone(tk) ? "started" : "refused",
                       converter.getCtrlOnPwmCnt(), g_vconv.getVin(), g_vconv.getCin());
                ci[0] = -1;
            }
            if (tele)
                fprintf(tele, "%.3f %.4f %.4f %u\n", tb, sensors.Vin->med3.get(),
                        mppt.sensorPhysicalI->med3.get() * mppt.sensorPhysicalU->med3.get(), converter.getCtrlOnPwmCnt());
        }
        if (wx.sweepAt >= 0 && tb >= wx.sweepAt) {
            printf("%9.2f >>> sweep requested\n", tb);
            mppt.startSweep();
            wx.sweepAt = -1;
            if (!wx.sweepsAt.empty()) wx.sweepAt = wx.sweepsAt.front(), wx.sweepsAt.erase(wx.sweepsAt.begin());
        }
        if (wx.bmsAt >= 0 && tb >= wx.bmsAt) {
            static double nextI = 0, nextC = 0;
            if (tb >= nextI) {
                // the BMS remaining charge with each ibat frame
                if (wx.holdAh > 0) mppt.charger.batSt.coulombCounter.setBmsCharge(wx.holdAh + (float) wx.ah, wallClockTicks());
                mppt.charger.batSt.updateBatCurrent(g_vconv.getIoutAvg() - wx.iload), nextI = tb + 4;
            }
            if (tb >= nextC) mppt.charger.batSt.setVcellHigh(wx.vcell), nextC = tb + 12;
        }
        const double q0 = g_qOut;
        run(0.02, 0);
        const double dt = tNow() - tb;
        wx.ah += ((g_qOut - q0) - wx.iload * dt) / 3600;
        if (wx.preTo > 0 && tb >= wx.preFrom && tb < wx.preTo && dt > 0) {
            const double ib = (g_qOut - q0) / dt - wx.iload;
            hsT += dt, hsIb += ib * dt, hsAhIn += std::max(0.0, ib) * dt / 3600, hsIbMax = std::max(hsIbMax, (float) ib);
            hsOut += mppt.charger.partialHold() ? 0 : dt;
            hsCv += mppt.getState() == MpptControlMode::CV ? dt : 0;
        }
        if (wx.preTo > 0 && tb >= wx.preFrom && mppt.charger.partialHold()) hsHoldT += dt;
#if SCAN_ACTIVE_DEFINED
        if (it.act) itStep(it, tb);
#endif
        if (const auto &k = mppt.tracker; dpn.at >= 0 && tb >= dpn.at + 5 && k._time != dpn.t) {
            // a new period: dP of consecutive period averages (same mode), crossing of the tracker's own test
            const int m = dpn.mode;
            const float step = m ? 0.5f : 1.f, rel = m ? 0.0015f : 0.015f, last = k._curPower - k.dP; // setSlowMode's
            const float thr = std::fabs(last) > step ? std::min(step, rel * (std::fabs(last) + 5)) : step;
            if (std::isfinite(dpn.p) && dpn.slow == m) {
                const double d = k._curPower - dpn.p;
                dpn.n[m] += 1, dpn.s[m] += d, dpn.s2[m] += d * d, dpn.x[m] += std::fabs(k.dP) >= thr;
            }
            dpn.t = k._time, dpn.p = k._curPower, dpn.slow = m;
        }
        if (dpn.at >= 0 && tb >= dpn.at + 5)
            dpn.nSnr += 1, dpn.snr += adcSampler.getRippleSnr(), dpn.snrHi += adcSampler.getRippleSnr() >= ADC_Sampler::NOTCH_SNR_MIN;
        if (tb >= wx.statsFrom && dt > 0) {
            const double im = (g_qOut - q0) / dt;
            iMin = std::min(iMin, im);
            if (im < -0.05) tNeg += dt;
            if (im < 0) qNeg -= im * dt;
            if (!converter.disabled() && g_vconv.getVin() > 1) {
                const float m = g_vconv.getVout() / g_vconv.getVin();
                mOnMax = std::max(mOnMax, m);
                if (m > mCrit) tAbove += dt, tAboveDcm += converter.inDCM() ? dt : 0;
            }
        }

        const float now[7] = {wx.g[0], wx.g[1], wx.g[2], wx.g[3], wx.g[4], wx.g[5], wx.vocNow};
        if (memcmp(now, key, sizeof key)) nPk = pvPeaks(pk, valley), memcpy(key, now, sizeof key);
        // reference: highest peak a buck can reach (above the output voltage)
        const float vReach = g_vconv.getVout() * 1.05f, vin = g_vconv.getVin();
        int iG = -1, iOp = 0, nReach = 0;
        for (int i = 0; i < nPk; ++i) {
            if (pk[i].v < vReach) continue;
            ++nReach;
            if (iG < 0 || pk[i].p > pk[iG].p) iG = i;
        }
        while (iOp + 1 < nPk && vin > valley[iOp]) ++iOp;
        const float pG = iG < 0 ? 0 : pk[iG].p, pPv = vin * g_vconv.pvCurrent(vin);
        pGLast = pG;
        const bool on = !converter.disabled();
        const bool sweeping = mppt.isSweeping() || (mppt.getState() == MpptControlMode::Sweep && !SCAN_ACTIVE());
        const bool isWrong = on && !sweeping && !SCAN_ACTIVE() && iG >= 0 && iOp != iG && pG > pk[iOp].p * 1.02f;
#if SCAN_ACTIVE_DEFINED
        {
            const auto &s = mppt.scan;
            const bool act = s.active() && !s.ret;
            if (g_scanEnd && pr.n && !pr.end) pr.end = g_scanEnd, pr.bestV = g_scanBestV, pr.tIdle = -1;
            g_scanEnd = 0;
            if (pr.end && !s.active() && pr.tIdle < 0) pr.tIdle = tb;
            // landed: 5 s after the scan went idle, or earlier when a sweep or the next scan starts
            if (pr.end && (pr.end == 'l' || (pr.tIdle >= 0 && tb >= pr.tIdle + 5) || sweeping || (act && !prAct))) {
                const float pOp = pr.pk[pr.iOp].p, g = pr.pk[pr.iG].p / pOp;
                float relG = 0, errG = NAN;
                char buf[400];
                int o = snprintf(buf, sizeof buf, "== PROBE t=%.0f v0 %.1f op %.1fV/%.1fW G %.1fV/%.1fW x%.3f |", tb, pr.v0,
                                 pr.pk[pr.iOp].v, pOp, pr.pk[pr.iG].v, pr.pk[pr.iG].p, g);
                for (int i = 0; i < pr.nc; ++i) {
                    const int b = basin(pr, pr.vc[i]);
                    const float e = pr.vc[i] / pr.pk[b].v - 1;
                    if (b == pr.iG && pr.rel[i] > relG) relG = pr.rel[i], errG = e;
                    o += snprintf(buf + o, sizeof buf - o, " %.1fV@%.1f %+.1f%% x%.3f", pr.vc[i], pr.pk[b].v, 100 * e, pr.rel[i]);
                }
                // the plant now: start basin, landed basin, global
                int b0 = 0;
                while (b0 + 1 < nPk && pr.v0 > valley[b0]) ++b0;
                const int bl = iOp;
                const float gNow = iG < 0 ? 1 : pk[iG].p / pk[bl].p;
                int c;
                const char *cn[] = {"ok", "HIT", "MISS-place", "MISS-noise", "WRONG", "PARTIAL", "light"};
                if (pr.end == 'l') c = 6;
                else if (pr.end == 'm' && bl != b0) c = bl == iG ? 1 : pk[bl].p > pk[b0].p ? 5 : 4;
                else c = gNow <= 1.03f ? 0 : relG > 1.03f ? 3 : 2;
                ++prN[c];
                if (pr.iOp != pr.iG && g > 1.03f && !std::isnan(errG))
                    ++prNG, prErrG += std::fabs(errG), prErrGMax = std::max(prErrGMax, (double) std::fabs(errG)), prRelG += relG / g;
                printf("%s | landed %.1fV, G now %.1fV x%.3f | %s%s\n", buf, vin, iG < 0 ? 0.f : pk[iG].v, gNow, cn[c],
                       pr.iOp != pr.iG && std::isnan(errG) ? " (G not probed)" : "");
                pr.n = 0, pr.end = 0;
            }
            if (act && !prAct && iG >= 0) {
                std::copy_n(pk, 6, pr.pk), std::copy_n(valley, 6, pr.valley), std::copy_n(s.vc, 6, pr.vc);
                pr.n = nPk, pr.nc = s.nc, pr.v0 = s.v0, pr.iG = iG, pr.iOp = basin(pr, s.v0), pr.end = 0;
                for (int i = 0; i < pr.nc; ++i) pr.rel[i] = pr.vc[i] * g_vconv.pvCurrent(pr.vc[i]) / pr.pk[pr.iOp].p;
            }
            prAct = act;
        }
#endif

        if (tb >= nextTr) {
            printf("%9.2f  %.3f %.3f %.3f | %5.1f %6.1f | %5.1f %6.1f  %d(%d) | %-11s %4u %2u%s\n", tNow(), wx.g[0],
                   wx.n > 1 ? *std::min_element(wx.g + 1, wx.g + wx.n) : 0.f,
                   wx.n > 2 ? *std::max_element(wx.g + 1, wx.g + wx.n) : 0.f, vin, pPv, iG < 0 ? 0.f : pk[iG].v, pG, nPk, nReach,
                   modeStr(), converter.getCtrlOnPwmCnt(), (unsigned) mppt.teleSnap().limIdx, isWrong ? "  WRONG PEAK" : "");
            nextTr += trEvery;
        }
        {
            // whole run (from 0, boot sweep and every mode in it) and the limiters' plant overshoot (from statsFrom)
            const float vCap = mppt.charger.Vout_max(), vPk = g_vconv.takeVoutMax();
            const float iLim = std::fmin(mppt.limits.Iout_max, mppt.charger.Iout_max());
            fa.t += dt, fa.eG += pG * dt, fa.ePv += pPv * dt;
            fa.eUse += std::min(pG, std::max(0.f, vCap * (vCap - g_vconv.getVbat()) / g_vconv.getRbat())) * dt;
            // cap-compliant harvest: pPv scaled by the share of the chunk's mean output current the battery takes at the
            // Vout cap ((vCap - vbat) / rbat) and within the Iout limit; current above either earns nothing
            const double im = dt > 0 ? (g_qOut - q0) / dt : 0;
            const float io = (float) im;
            const float iOk = std::fmin(iLim, g_vconv.getRbat() > 0 ? (vCap - g_vconv.getVbat()) / g_vconv.getRbat() : INFINITY);
            ccK = im > iOk && im > 0 ? (float) (std::max(0.f, iOk) / im) : 1.f;
            fa.eCc += pPv * ccK * dt;
            // time counted above a deadband (20 mV; 0.1 A + 2 %): the setpoint itself is held with noise. Vout: the chunk's
            // per-cycle max for the whole chunk (an upper bound of time and integral); Iout: the chunk mean
            if (on && vPk > vCap) {
                const double tv = vPk > vCap + 0.02f ? dt : 0, a = (vPk - vCap) * dt;
                fa.tVoA += tv, fa.voA = std::max(fa.voA, vPk - vCap), fa.vosA += a;
                if (tb >= wx.statsFrom) fa.tVo += tv, fa.vo = std::max(fa.vo, vPk - vCap), fa.vos += a;
            }
            if (on && io > iLim) {
                const double ti = io > iLim * 1.02f + 0.1f ? dt : 0, a = (io - iLim) * dt;
                fa.tIoA += ti, fa.ioA = std::max(fa.ioA, io - iLim), fa.iosA += a;
                if (tb >= wx.statsFrom) fa.tIo += ti, fa.io = std::max(fa.io, io - iLim), fa.ios += a;
            }
        }
        if (tb < wx.statsFrom) continue;
        if (wx.ovl) {
            // IoutCTRL (3) / PowerCTRL (4) episodes, gaps below 1 s merged
            const unsigned li = mppt.teleSnap().limIdx;
            if (on && (li == 3 || li == 4)) {
                if (ovl.empty() || tb - ovl.back().t1 > 1) ovl.push_back({tb, tb, pPv, pPv});
                ovl.back().t1 = tNow(), ovl.back().pMax = std::max(ovl.back().pMax, pPv);
            }
        }
        if (g_ring && on && !sweeping) dutyHist[std::min<size_t>(1023, converter.getCtrlOnPwmCnt() / 4)] += dt;

        maxPk = std::max(maxPk, nReach);
        tStat += dt;
        eG += pG * dt;
        // what the battery takes at the controller's Vout cap
        const float vCap = mppt.charger.Vout_max();
        eUse += std::min(pG, std::max(0.f, vCap * (vCap - g_vconv.getVbat()) / g_vconv.getRbat())) * dt;
        eOut += g_vconv.getVout() * g_vconv.getIoutAvg() * dt;
        ePv += pPv * dt, eCc += pPv * ccK * dt;
        const float pCtl = sensors.Vout->ewm.avg.get() * sensors.Iout->ewm.avg.get();
        if (std::isfinite(pCtl)) eCtl += pCtl * dt;
        const int cat = !on ? OFF : sweeping ? SWEEP : SCAN_ACTIVE() ? SCAN
                        : mppt.teleSnap().limIdx != 15 ? LIMIT : isWrong ? WRONG : TRACK;
        tCat[cat] += dt;
        loss[cat] += (pG - pPv) * dt;
        const auto &trk = mppt.tracker;
        // tracking time in 10 s means: Vin vs the GMPP voltage (VOFF line)
        if (cat == TRACK && iG >= 0) vb.n += dt, vb.dv += (vin - pk[iG].v) * dt, vb.abs += std::fabs(vin - pk[iG].v) * dt, vb.nAll += dt;
        if (tb >= vb.t0 + 10) {
            const double d = vb.n >= 5 ? std::fabs(vb.dv / vb.n) : 0;
            vb.run = d > 2 ? vb.run + (tb - vb.t0) : 0, vb.longest = std::max(vb.longest, vb.run);
            vb.off2 += d > 2 ? tb - vb.t0 : 0, vb.off1 += d > 1 ? tb - vb.t0 : 0;
            vb.t0 = tb, vb.n = vb.dv = 0;
        }
        if (cat == TRACK) {
            const float d = converter.getCtrlOnPwmCnt();
            dN += dt, dS += d * dt, dS2 += d * d * dt, vS += vin * dt, vS2 += vin * vin * dt;
            dMin = std::min(dMin, d), dMax = std::max(dMax, d), vMin = std::min(vMin, vin), vMax = std::max(vMax, vin);
        }
        if (trk.slowMode) {
            tSlow += dt;
            if (cat == TRACK && iG >= 0) lossSlow += (pG - pPv) * dt, slowDvMax = std::max(slowDvMax, std::fabs(vin / pk[iG].v - 1));
        }
        nSlowIn += trk.slowMode && !wasSlow, wasSlow = trk.slowMode;
        nRev += trk._timeLastReverse != lastRev, lastRev = trk._timeLastReverse;
        if (isWrong) {
            if (!inWrong) wrong.push_back({tb, 0, 0, 0, 0, 0, 0});
            auto &w = wrong.back();
            if (w.pOp <= 0 || pG * w.pOp > w.pG * pk[iOp].p) w.vOp = pk[iOp].v, w.pOp = pk[iOp].p, w.vG = pk[iG].v, w.pG = pG;
            wrong.back().t1 = tNow();
            wrong.back().lost += (pG - pPv) * dt;
        }
        inWrong = isWrong;
    }

    std::string trips;
    size_t nTrips = 0;
    {
        std::vector<std::pair<std::string, int>> byName;
        for (auto &t: g_trips) {
            if (t.t < wx.statsFrom) continue;
            ++nTrips;
            auto it = std::find_if(byName.begin(), byName.end(), [&](auto &p) { return p.first == t.who; });
            if (it == byName.end()) byName.emplace_back(t.who, 1);
            else ++it->second;
        }
        for (auto &[who, cnt]: byName) trips += (trips.empty() ? "" : ", ") + who + " x" + std::to_string(cnt);
    }
    size_t nSweeps = 0;
    for (double t: g_sweepT) nSweeps += t >= wx.statsFrom;
    double tWrong = 0;
    for (auto &s: wrong) tWrong += s.t1 - s.t0;
    const double pc = eG > 0 ? 100 / eG : 0;
    const char *hz = getenv("SIM_ADC_HZ");
    printf("\n== %s @%s Hz, %.0f s, up to %d reachable peak(s)\n", name.c_str(), hz ? hz : "450", tStat, maxPk);
    printf("== PLANT TRUTH: PV energy %.2f Wh = %.1f %% of the reachable GMPP (%.2f Wh), %.1f %% of what the battery"
           " takes below the Vout cap (%.2f Wh); lost %% of GMPP while off %.1f / sweep %.1f / limiter %.1f /"
           " wrong peak %.1f / tracking %.1f; on a non-global peak %.1f s, off %.1f s; output energy %.2f Wh\n",
           ePv / 3600, ePv * pc, eG / 3600, eUse > 0 ? 100 * ePv / eUse : 0, eUse / 3600, loss[OFF] * pc, loss[SWEEP] * pc,
           loss[LIMIT] * pc, loss[WRONG] * pc, loss[TRACK] * pc, tWrong, tCat[OFF], eOut / 3600);
    printf("== CONTROLLER: %zu sweeps, limiter active %.1f %% of the time, sweeping %.1f %%, %zu trips [%s],"
           " measured output energy %.2f Wh\n", nSweeps, 100 * tCat[LIMIT] / tStat, 100 * tCat[SWEEP] / tStat, nTrips,
           trips.c_str(), eCtl / 3600);
    // plant truth: harvest, wrong-peak, off; controller: sweeps, limiter, trips
    size_t nScan = 0, nMoved = 0, nLight = 0;
    for (auto &[t, c]: g_scanT) if (t >= wx.statsFrom) ++nScan, nMoved += c == 'm', nLight += c == 'l';
    printf("== SUMMARY %-18s %5s Hz | harvest %5.1f %% of GMPP, %5.1f %% of cap-limited | wrong-peak %6.1f s | off %6.1f s |"
           " sweeps %2zu | limiter %4.1f %% | trips %zu [%s]\n", name.c_str(), hz ? hz : "450", ePv * pc,
           eUse > 0 ? 100 * ePv / eUse : 0, tWrong, tCat[OFF], nSweeps, 100 * tCat[LIMIT] / tStat, nTrips, trips.c_str());
    printf("== SCAN %-18s %zu scans (%zu moved, %zu light changed), scanning %.1f s, lost while scanning %.3f Wh = %.2f %% of"
           " GMPP, %.1f J per scan; wrong-peak loss %.2f %%\n", name.c_str(), nScan, nMoved, nLight, tCat[SCAN],
           loss[SCAN] / 3600, loss[SCAN] * pc, nScan ? loss[SCAN] / (double) nScan : 0.0, loss[WRONG] * pc);
    for (auto &[t, c]: g_scanT) if (t >= wx.statsFrom && nScan <= 40) printf("==   scan at t=%.1f s %c\n", t, c);
    size_t nBegin = 0;
    for (auto &[t, m]: g_scanBegin) if (t >= wx.statsFrom && ++nBegin <= 40) printf("==   scan begin t=%.1f s %s\n", t, m.c_str());
    printf("== PROBES %-18s ok %d hit %d miss-place %d miss-noise %d wrong %d partial %d light %d | probe in the global"
           " basin (op off it, gain > 3 %%): %d, |dV| mean %.1f %% max %.1f %%, read / true gain %.3f\n", name.c_str(), prN[0],
           prN[1], prN[2], prN[3], prN[4], prN[5], prN[6], prNG, prNG ? 100 * prErrG / prNG : 0.0, 100 * prErrGMax,
           prNG ? prRelG / prNG : 0.0);
    printf("== VOFF %-18s tracking Vin (10 s means) off the GMPP: > 1 V %.0f s, > 2 V %.0f s, longest > 2 V %.0f s, "
           "mean |dV| %.2f V, slow entries %u\n",
           name.c_str(), vb.off1, vb.off2, vb.longest, vb.nAll > 0 ? vb.abs / vb.nAll : 0.0, nSlowIn);
    if (mppt.scan.unsaved()) { // learned in this run: the save and the reload
        mppt.scanSave();
        ConfFile tc{"/littlefs/conf/tracker.conf"};
        printf("== SCAN learned %u substrings, tracker.conf pv_substrings=%u\n", mppt.scan.n, tc.getByte("pv_substrings", 0));
    }
    {
        size_t nMp = 0;
        for (auto &t: g_trips) nMp += t.t >= wx.statsFrom && t.who == "minpulse-M";
        printf("== REVERSE %-18s plant Iout 20 ms mean min %.3f A, %.1f s below -0.05 A, %.3f C back | starts %u,"
               " minpulse-M stops %zu | on at plant M > %.3f (1 - t_min/T) %.1f s (%.1f s DCM), max on M %.3f\n",
               name.c_str(), iMin, tNeg, qNeg, g_nStarts - starts0, nMp, mCrit, tAbove, tAboveDcm, mOnMax);
    }
    {
        size_t nLogged = 0;
        for (double t: g_slowDownT) nLogged += t >= wx.statsFrom;
        const double dm = dN > 0 ? dS / dN : 0, vm = dN > 0 ? vS / dN : 0, k = 1000.0 / converter.pwmCtrlMax;
        printf("== TRACKER %-18s tracking %.0f s: duty mean %.0f rms %.1f p-p %.0f counts of %u (%.2f / %.1f permille),"
               " Vin mean %.2f rms %.3f p-p %.2f V | tracking loss %.2f %% | slow %.1f %% of the time, %u entries"
               " (%zu logged, every %.0f s) | %.1f reversals/min | harvest %.2f %% | tracking loss %.0f J, in slow mode"
               " %.0f J, slow-mode Vin up to %.1f %% off the MPP\n", name.c_str(), dN, dm,
               std::sqrt(std::max(0.0, dS2 / std::max(dN, 1e-9) - dm * dm)), dMax - dMin, converter.pwmCtrlMax,
               std::sqrt(std::max(0.0, dS2 / std::max(dN, 1e-9) - dm * dm)) * k, (dMax - dMin) * k, vm,
               std::sqrt(std::max(0.0, vS2 / std::max(dN, 1e-9) - vm * vm)), vMax - vMin, loss[TRACK] * pc,
               100 * tSlow / tStat, nSlowIn, nLogged, nLogged ? tStat / nLogged : 0.0, nRev * 60 / tStat, ePv * pc,
               loss[TRACK], lossSlow, 100 * slowDvMax);
    }
    {
        size_t n = 0;
        for (double t: g_maxResetT) n += t >= wx.statsFrom;
        printf("== MAXRESET %-18s %zu tracker MPP record resets in %.0f s (%.1f per hour)\n", name.c_str(), n, tStat,
               tStat > 0 ? (double) n * 3600 / tStat : 0.0);
    }
    {
        const double c0 = fa.eG > 0 ? 100 / fa.eG : 0;
        printf("== ENERGY %-18s whole %.0f s: harvest %.3f %% of GMPP (%.3f of %.3f Wh), %.3f %% of cap-limited | from %.0f s:"
               " harvest %.3f %% of GMPP, %.3f %% of cap-limited, out %.3f Wh | mode s: off %.1f sweep %.1f scan %.1f limit %.1f"
               " wrong %.1f track %.1f slow %.1f | trips %zu | Vout over cap (> 20 mV) %.2f s max %.3f V %.4f Vs | Iout over limit (> 0.1 A + 2 %%) %.2f s"
               " max %.3f A %.4f As | from 0: trips %zu | Vout over cap %.2f s max %.3f V %.4f Vs | Iout over limit %.2f s"
               " max %.3f A %.4f As | cap-compliant %.3f %% of cap-limited, from %.0f s %.3f %% | trip causes [%s]\n", name.c_str(), fa.t, fa.ePv * c0, fa.ePv / 3600, fa.eG / 3600,
               fa.eUse > 0 ? 100 * fa.ePv / fa.eUse : 0, wx.statsFrom, ePv * pc, eUse > 0 ? 100 * ePv / eUse : 0, eOut / 3600,
               tCat[OFF], tCat[SWEEP], tCat[SCAN], tCat[LIMIT], tCat[WRONG], tCat[TRACK], tSlow, nTrips, fa.tVo, fa.vo,
               fa.vos, fa.tIo, fa.io, fa.ios, g_trips.size(), fa.tVoA, fa.voA, fa.vosA, fa.tIoA, fa.ioA, fa.iosA,
               fa.eUse > 0 ? 100 * fa.eCc / fa.eUse : 0, wx.statsFrom, eUse > 0 ? 100 * eCc / eUse : 0, tripCauses(0).c_str());
    }
    if (dpn.at >= 0) {
        auto sd = [&](int m) { return dpn.n[m] > 1 ? std::sqrt(std::max(0.0, dpn.s2[m] / dpn.n[m] - std::pow(dpn.s[m] / dpn.n[m], 2))) : NAN; };
        printf("== DPNOISE %-18s fast n %.0f sigma_dP0 %.4f W cross %.2f %% | slow n %.0f sigma_dP0 %.4f W cross %.2f %% |"
               " P %.1f W | ripple snr mean %.1f, >= %.0f %.1f %% of the time, notch %.1f Hz\n", name.c_str(), dpn.n[0], sd(0),
               dpn.n[0] ? 100 * dpn.x[0] / dpn.n[0] : 0.0, dpn.n[1], sd(1), dpn.n[1] ? 100 * dpn.x[1] / dpn.n[1] : 0.0, dpn.p,
               dpn.nSnr ? dpn.snr / dpn.nSnr : 0.0, ADC_Sampler::NOTCH_SNR_MIN, dpn.nSnr ? 100 * dpn.snrHi / dpn.nSnr : 0.0,
               adcSampler.notchFreq);
    }
    size_t shown = 0;
    for (auto &s: wrong) {
        if (s.t1 - s.t0 < 2 || ++shown > 12) continue;
        printf("==   wrong peak t=%.1f..%.1f s: on the %.1f V peak (%.1f W) while the %.1f V peak gives %.1f W (up to +%.0f %%),"
               " %.2f Wh lost\n", s.t0, s.t1, s.vOp, s.pOp, s.vG, s.pG, 100 * (s.pG / s.pOp - 1), s.lost / 3600);
    }
    shown = 0;
    for (double t: g_sweepT) if (t >= wx.statsFrom && ++shown <= 12) printf("==   sweep at t=%.1f s\n", t);
    shown = 0;
    for (auto &t: g_trips)
        if (t.t >= wx.statsFrom && ++shown <= 12) printf("==   trip at t=%.1f s [%s] %us\n", t.t, t.who.c_str(), t.sec);
    if (nTrips > 12) printf("==   ... %zu trips total\n", nTrips);
    if (wx.maxCals) {
        // each failure: off for the 4 s backoff, then back on (a sweep on the old zeros); the failures cost ~0.4 %.
        // Harvest is trajectory-sensitive: 97.6 % Mac, 97.5 % vup, 96.5 % pgx93 at 7e70d4cc, and 96.5..98.7 % on
        // one host across unrelated commits. The 95 % floor catches a collapse (restart recalibrating: 0 %; a
        // 0.6 A wrong kept zero: 95.3 %), not losses within that spread
        double offMin = 1e9, offMax = 0;
        for (double tf: g_calFailT) {
            auto on = std::upper_bound(g_onT.begin(), g_onT.end(), tf);
            const double off = on == g_onT.end() ? 1e9 : *on - tf;
            offMin = std::min(offMin, off), offMax = std::max(offMax, off);
        }
        const bool ok = g_calFailT.size() >= 2 && g_calStarts <= wx.maxCals && offMin >= 3.9 && offMax <= 15 &&
                        ePv * pc >= 95;
        printf("== CALFAIL %s: %zu failed calibrations (want >= 2), %u started (want <= %zu), off %.2f..%.2f s after a"
               " failure (want 3.9..15), harvest %.2f %% (want >= 95): %s\n", name.c_str(), g_calFailT.size(),
               g_calStarts, wx.maxCals, offMin, offMax, ePv * pc, ok ? "PASS" : "FAIL");
        if (!ok) return 1;
    }
    if (name == "wx-edge-a" || name == "wx-edge-b") {
        // the load step and the rising edges walked Vin 2..4 V off in slow mode (-a: 70..190 s here before the band)
        const bool ok = vb.off2 < 45;
        printf("== EDGE %s: tracking Vin > 2 V off the GMPP for %.0f s (want < 45): %s\n", name.c_str(), vb.off2,
               ok ? "PASS" : "FAIL");
        if (!ok) return 1;
    }
    if (name == "wx-scan-dark") {
        // scans that time out sit 30 s near 0 W each: before the per-point cap ~8 % of GMPP lost while scanning
        const bool ok = loss[SCAN] * pc < 5 && nScan >= 3;
        printf("== SCANDARK %s: lost while scanning %.2f %% of GMPP (want < 5), %zu scans done (want >= 3), harvest %.1f %%: %s\n",
               name.c_str(), loss[SCAN] * pc, nScan, ePv * pc, ok ? "PASS" : "FAIL");
        if (!ok) return 1;
    }
    if (name == "wx-scan-low") {
        const bool ok = ePv * pc >= 95 && tWrong < 60;
        printf("== SCANLOW %s: harvest %.1f %% (want >= 95), wrong-peak %.1f s (want < 60): %s\n", name.c_str(), ePv * pc,
               tWrong, ok ? "PASS" : "FAIL");
        if (!ok) return 1;
    }
    if (wx.preTo > 0) {
        // after the shade: PV-limited, on the GMPP; before it: the hold follows the load (ibat ~0, no charge pulse)
        const double ibM = hsT > 0 ? hsIb / hsT : NAN, tAll = wx.T - wx.preFrom;
        const bool pre = hsOut == 0 && hsT > 0 && std::fabs(ibM) <= 0.3 && hsAhIn <= 0.02 && hsIbMax <= 3 && hsCv >= 0.5 * hsT;
        // -low: the periodic sweep 600 s apart, so up to ~600 s on the wrong peak
        const bool low = name == "wx-hold-shade-low";
        const double hMin = low ? 75 : 90, wMax = low ? 600 : 120;
        const bool ok = pre && hsHoldT >= tAll - 1 && ePv * pc >= hMin && tWrong < wMax;
        printf("== HOLDSHADE %s: before shade ibat mean %+.2f A (want |.| <= 0.3), charge in %.3f Ah (want <= 0.02), max"
               " %.1f A (want <= 3), CV %.0f %%, out of hold %.0f s; in hold %.0f of %.0f s; after shade harvest %.1f %% of GMPP (want"
               " >= %.0f), wrong-peak %.1f s (want < %.0f), sweeps %zu: %s\n", name.c_str(), ibM, hsAhIn, hsIbMax,
               hsT > 0 ? 100 * hsCv / hsT : 0, hsOut, hsHoldT, tAll, ePv * pc, hMin, tWrong, wMax, g_sweepT.size(),
               ok ? "PASS" : "FAIL");
        if (!ok) return 1;
    }
    if (name.rfind("wx-morning-shade", 0) == 0) {
        const bool ok = ePv * pc >= 95;
        printf("== MORNING %s: harvest %.1f %% of GMPP (want >= 95), wrong-peak %.1f s: %s\n", name.c_str(), ePv * pc, tWrong,
               ok ? "PASS" : "FAIL");
        if (!ok) return 1;
    }
    if (name == "wx-dawn") {
        // no-MPP backoff doubles 30..300 s and the converter stays off for all of it
        unsigned n = 0;
        bool ok = true;
        for (auto &tr: g_trips) {
            if (tr.who != "sweep-no-mpp") continue;
            auto s = std::upper_bound(g_sweepT.begin(), g_sweepT.end(), tr.t);
            ok &= tr.sec == std::min(30u << std::min(n, 4u), 300u) && (s == g_sweepT.end() || *s >= tr.t + tr.sec - 0.1);
            ++n;
        }
        ok &= n >= 2 && n <= 6;
        printf("== NOMPP %s: %u no-MPP backoffs (want 2..6), doubling and held: %s\n", name.c_str(), n, ok ? "PASS" : "FAIL");
        if (!ok) return 1;
    }
    if (wx.bmsResweep >= 0) {
        for (auto &s: g_stops) printf("==   sweep stop t=%.1f s MPP %.1f W at %.1f V\n", s.t, s.p, s.v);
        const SweepStop last = g_stops.empty() ? SweepStop{0, 0, 0} : g_stops.back();
        unsigned noMpp = 0;
        for (auto &tr: g_trips) noMpp += tr.who == "sweep-no-mpp";
        // -high: the sweep that finds the MPP starts within 10 s of the BMS data
        double t0 = 1e9;
        for (double t: g_sweepT) if (!g_stops.empty() && t < g_stops.front().t) t0 = t;
        const bool ok = wx.bmsResweep == 2 ? last.p >= 0.95f * pGLast && t0 < wx.bmsAt + 10
                        : wx.bmsResweep ? g_stops.size() >= 2 && last.p >= 0.95f * pGLast : g_stops.size() == 1;
        printf("== BMSCAP %s: %zu sweep stops (want %s), last MPP %.1f W of GMPP %.1f W, %u no-MPP backoffs, Vout cap"
               " %.2f V at the end: %s\n", name.c_str(), g_stops.size(),
               wx.bmsResweep == 2 ? "its sweep by BMS data + 10 s" : wx.bmsResweep ? ">= 2, last >= 95 %" : "1",
               last.p, pGLast, noMpp, mppt.charger.Vout_max(), ok ? "PASS" : "FAIL");
        if (!ok) return 1;
    }
    if (wx.ovl) {
        size_t nOc = 0, nRise = 0;
        for (auto &t: g_trips) nOc += t.t >= wx.statsFrom && t.who == "Iout-OC";
        const OvlEp *w = nullptr;
        for (auto &e: ovl) {
            nRise += e.pMax > 1.05f * e.pIn;
            if (!w || e.pMax / e.pIn > w->pMax / w->pIn) w = &e;
        }
        for (auto &e: ovl) if (ovl.size() <= 12) printf("==   limiter t=%.1f..%.1f s: PV %.1f W at entry, peak %.1f W\n", e.t0, e.t1, e.pIn, e.pMax);
        printf("== OVL %s: %zu Iout-OC trips, %zu limiter episodes (%zu with PV power rising > 5 %%), max Iout/Iout_max %.2f"
               " (ewm, med3 %.2f; Iout_max %.1f A), PV power at limit entry vs peak during episode %.1f -> %.1f W (worst, t=%.1f s): %s\n",
               name.c_str(), nOc, ovl.size(), nRise, g_ovlEwm, g_ovlMed, mppt.limits.Iout_max, w ? w->pIn : 0.f, w ? w->pMax : 0.f,
               w ? w->t0 : 0.0, nOc ? "FAIL" : "PASS");
        if (nOc) return 1;
    }
    if (!wx.verdict.empty()) {
        const bool ok = g_verdict == wx.verdict && nSweeps == wx.sweeps;
        printf("== VERDICT %s: events %s (want %s), %zu sweeps after %.0f s (want %zu): %s\n", name.c_str(),
               g_verdict.c_str(), wx.verdict.c_str(), nSweeps, wx.statsFrom, wx.sweeps, ok ? "PASS" : "FAIL");
        if (!ok) return 1;
    }
    if (g_ring) {
        g_tickHook = nullptr;
        if (!g_sweepPts.empty()) ringSweepReport();
        ringStaticReport("tracking", dutyHist);
    }
#if SCAN_ACTIVE_DEFINED
    if (it.act) {
        printf("== IT %s: %s%s\n", getenv("SIM_ACT"), it.fail ? "FAIL " : it.done ? "PASS" : "FAIL scan never active",
               it.fail ? it.why : "");
        if (it.fail || !it.done) return 1;
    }
#endif
    return 0;
}

// wx-* scenario table; false = unknown name
static bool wxScenario(const std::string &sc, Wx &wx) {
    // fry-like string: Voc 80 V, peaks near 68 V (all), 57 V and 30 V (substrings bypassed)
    auto fry = [&](float pClear) { wx.voc = 80, wx.k = 0.86f, wx.pClear = pClear; };
    // fry/flat geometry: 2 modules x 3 bypass diodes, local peaks near m/6 of the string's Vmpp
    auto fry6 = [&](float pClear) {
        fry(pClear), wx.n = 6, wx.vd = 0.45f, wx.exact = true;
        if (const char *e = getenv("SIM_K")) wx.k = atof(e);
        if (const char *e = getenv("SIM_W")) sscanf(e, "%f,%f,%f,%f,%f,%f", wx.w, wx.w + 1, wx.w + 2, wx.w + 3, wx.w + 4, wx.w + 5);
        if (const char *e = getenv("SIM_HALF")) wx.half = atof(e);
        if (const char *e = getenv("SIM_G")) // per-substring Isc mismatch factors
            sscanf(e, "%f,%f,%f,%f,%f,%f", wx.gm, wx.gm + 1, wx.gm + 2, wx.gm + 3, wx.gm + 4, wx.gm + 5);
        if (const char *e = getenv("SIM_VOCDRIFT")) sscanf(e, "%f,%lf,%lf", &wx.vocDrift, &wx.driftT, &wx.driftT0);
    };
    if (sc == "wx-cloud" || sc == "wx-cloud-n1") { // -n1: single peak known (pv_substrings=1)
        wx.cloud = kCloud1120, wx.T = 900;
    } else if (sc == "wx-edge-a" || sc == "wx-edge-b") {
        // 12-04 replay after 120 s at its first value (slow mode by then)
        const bool a = sc == "wx-edge-a";
        wx.cloud = a ? kEdge1204a : kEdge1204b, wx.vbatT = a ? kEdge1204aV : kEdge1204bV;
        for (auto *tr: {&wx.cloud, &wx.vbatT}) for (auto &p: *tr) p.first += 120;
        wx.vbat = wx.vbatT.front().second, wx.statsFrom = 120, wx.T = 1800;
    } else if (sc == "wx-edge-ramp") {
        // edges at 12-04 rates from steady light: -20 % in 90 s, back in 90 s, -17 % in 60 s, +23 % in 120 s
        wx.cloud = {{0, .72f}, {300, .72f}, {390, .58f}, {510, .58f}, {600, .72f}, {900, .72f}, {960, .60f},
                    {1200, .60f}, {1320, .74f}};
        wx.vbat = 26.6f, wx.statsFrom = 120, wx.T = 1600;
    } else if (sc == "wx-cloud-cv" || sc == "wx-cloud-cv-ripple") {
        // battery high enough that full sun runs into the Vout cap and every cloud releases it
        wx.cloud = kCloud1120, wx.T = 900, wx.vbat = 28.2f;
    } else if (sc == "wx-shade2" || sc == "wx-shade2-move") {
        // one of 6 substrings at 0.7: 57 V peak 18 % above the 68.8 V peak (fry, mornings); -move: starts unshaded
        fry6(215);
        if (sc == "wx-shade2") wx.sub[5] = {{0, 0.70f}};
        else wx.sub[5] = {{120, 1}, {420, 0.70f}}, wx.T = 2400;
    } else if (sc == "wx-shade3" || sc == "wx-shade3-move") {
        fry6(300);
        if (sc == "wx-shade3") {
            wx.sub[3] = wx.sub[4] = {{0, 0.75f}}, wx.sub[5] = {{0, 0.5f}}; // peaks 34 / 57 / 68.8 V, global = 57 V
        } else {
            // one module shaded 0.3 -> 0.72: global 34 V peak -> 68.8 V peak 50 % above it
            wx.sub[3] = wx.sub[4] = wx.sub[5] = {{120, 0.3f}, {420, 0.72f}}, wx.T = 2400;
        }
    } else if (sc == "wx-shade-gen") {
        // SIM_SHADE=k,s,mode[,k2,s0,tr]: the last k substrings at s, k2 before them at (1 + s) / 2; mode a: shade ramps
        // in over 120..120 + tr s (tr 300; boot sweep unshaded), l: lifts, r: ramps from s0 to s, s: static, u: boot sweep
        // unshaded, steps to s0 at 120 s and to s at 120 + tr s, v: as u, the k2 unshaded until 120 + tr s. SIM_P (300 W)
        fry6(getenv("SIM_P") ? atof(getenv("SIM_P")) : 300.f), wx.T = 1800;
        int k = 2, k2 = 0;
        float sh = 0.6f, s0 = 1, tr = 300;
        char mode = 'a';
        if (const char *e = getenv("SIM_SHADE")) sscanf(e, "%d,%f,%c,%d,%f,%f", &k, &sh, &mode, &k2, &s0, &tr);
        if (mode == 'l') s0 = sh, sh = 1;
        for (int i = 6 - k - k2; i < 6; ++i) {
            const float f = i >= 6 - k ? sh : 0.5f * (1 + sh), f0 = i >= 6 - k ? s0 : 0.5f * (1 + s0);
            wx.sub[i] = mode == 's' ? Track{{0, f}}
                        : mode == 'u' || mode == 'v'
                            ? Track{{120, 1}, {125, mode == 'v' && i < 6 - k ? 1 : f0}, {120 + tr, mode == 'v' && i < 6 - k ? 1 : f0},
                                    {125 + tr, f}}
                                      : Track{{120, f0}, {120 + tr, f}};
        }
    } else if (sc == "wx-shade-rise") {
        // morning shade (fry 2026-11-27 08:12..08:42 UTC): dim and unshaded at the boot sweep (~18 W), then light rises on
        // 4 of 6 substrings while 2 stay shaded; the 4-substring peak (~45 V) grows past the full-string one (~65 V, <= 30 W)
        // to ~3x it. SIM_RISE=g0,gU,gS,t0,t1 (0.03,0.24,0.048,60,1860); pv_substrings=6
        fry6(getenv("SIM_P") ? atof(getenv("SIM_P")) : 600.f), wx.T = 2000;
        float g0 = 0.03f, gU = 0.24f, gS = 0.048f, t0 = 60, t1 = 1860;
        if (const char *e = getenv("SIM_RISE")) sscanf(e, "%f,%f,%f,%f,%f", &g0, &gU, &gS, &t0, &t1);
        for (int i = 0; i < 6; ++i) wx.sub[i] = {{t0, g0}, {t1, i < 4 ? gU : gS}};
    } else if (sc == "wx-morning-shade-a" || sc == "wx-morning-shade-b") {
        // fry clear mornings (-a 2026-12-07 08:20..08:57 UTC, -b 12-08 08:27..08:59): the boot sweep, dim and unshaded,
        // ends at the Vin floor. Diffuse light rises slowly on all 6 substrings, Voc with it; 3 of them brighten to r1 x
        // the others by tr (the tracked plateau climbs to ~65-68 V; field 68-73 V), then beam reaches them from tb0 to tb1: their peak
        // (~34 V, a higher Voc share wb) outgrows the plateau (~27 W) 2.5..3x. Vbat sets the Vin floor (-a 31.6 V,
        // -b 30.9 V; SIM_VBAT). SIM_MORNING=gd0,gd1,gb,tb0,tb1,voc0,voc1,r1,wb,tr (diffuse at 0 and tb1, beam, Voc at 0
        // and tb1); pv_substrings=6
        const bool a = sc == "wx-morning-shade-a";
        fry6(600), wx.vbat = getenv("SIM_VBAT") ? atof(getenv("SIM_VBAT")) : a ? 27.0f : 26.4f;
        if (!getenv("SIM_K")) wx.k = 0.80f;
        float gd0 = a ? 0.0275f : 0.0305f, gd1 = a ? 0.037f : 0.041f, gb = a ? 0.20f : 0.228f, tb0 = a ? 1110 : 830,
              tb1 = a ? 1590 : 1290, voc0 = a ? 73.8f : 73.9f, voc1 = 78.5f, r1 = 1.8f, wb = 0.187f, tr = 500;
        if (const char *e = getenv("SIM_MORNING"))
            sscanf(e, "%f,%f,%f,%f,%f,%f,%f,%f,%f,%f", &gd0, &gd1, &gb, &tb0, &tb1, &voc0, &voc1, &r1, &wb, &tr);
        const auto gd = [&](float t) { return gd0 + (gd1 - gd0) * t / tb1; };
        for (int i = 0; i < 6; ++i) {
            wx.w[i] = i < 3 ? wb : (1 - 3 * wb) / 3;
            wx.sub[i] = i < 3 ? Track{{0, gd0}, {tr, r1 * gd(tr)}, {tb0, r1 * gd(tb0)}, {tb1, gb}} : Track{{0, gd0}, {tb1, gd1}};
        }
        wx.voc = voc0, wx.vocT = {{0, voc0}, {tb1, voc1}};
        wx.statsFrom = 30, wx.T = tb1 + 600;
    } else if (sc == "wx-shade-learn") {
        fry6(215), wx.T = 3400;
        wx.sub[5] = {{0, 0.70f}, {1900, 0.70f}, {1960, 1}, {2000, 1}, {2300, 0.70f}};
    } else if (sc == "wx-shade-walk") {
        // a shadow (0.35) walks across the substrings, about 2.5 of them at a time: the global peak moves
        fry6(400), wx.T = 2400;
        for (int i = 0; i < 6; ++i) {
            const float t0 = 200 + 150.f * (float) i;
            wx.sub[i] = {{t0, 1}, {t0 + 60, 0.35f}, {t0 + 400, 0.35f}, {t0 + 460, 1}};
        }
    } else if (sc == "wx-shade-cloud") {
        // beam shade on one substring under the cloud series: every cloud removes the second peak
        fry6(615);
        wx.cloud = kCloud1120, wx.sub[5] = {{0, 0.664f}}, wx.beamShade = true, wx.T = 900;
    } else if (sc == "wx-dawn" || sc == "wx-dusk") {
        // irradiance through the start threshold, doubling every 350 s (flat 2026-11-14 06:59..07:34 UTC)
        // ln(irradiance): below the start threshold, 500 s up to a 1.8 W MPP, then doubling
        wx.vocLog = 2.6f, wx.T = 2200;
        for (float t = 0; t <= wx.T; t += 10) {
            const float lg = t < 120 ? -17.7f + t / 120 * 5.7f : t < 620 ? -12 + (t - 120) / 500 * 6.2f
                                                                 : -5.8f + (t - 620) / 350 * 0.6931f;
            wx.cloud.emplace_back(sc == "wx-dawn" ? t : (float) wx.T - t, std::exp(lg));
        }
        if (sc == "wx-dusk") std::reverse(wx.cloud.begin(), wx.cloud.end());
    } else if (sc == "wx-dstep") {
        // dusk light held at SIM_GC (default 0.039), manual duty stepped by SIM_DSTEP=d0,d1,step,dwell up and back
        const float g = getenv("SIM_GC") ? atof(getenv("SIM_GC")) : 0.039f;
        wx.vocLog = 2.6f, wx.cloud = {{0, g}}, wx.manual = getenv("SIM_DSTEP_MPPT") ? 0 : 0.3f, wx.vbat = getenv("SIM_VBAT") ? atof(getenv("SIM_VBAT")) : 28;
        wx.T = 1e9;
    } else if (sc == "wx-low" || sc == "wx-mid" || sc == "wx-low-slow" || sc == "wx-calfail") {
        // steady light rising slowly after the boot sweep, with sensor noise: MPP 2 -> 20 W in 30 min (x2 per 9 min),
        // 55 -> 110 W in 10 min (x2 per 10 min, dawn rate) then 10 min level
        const bool low = sc == "wx-low" || sc == "wx-low-slow";
        const float g0 = (low ? 2.5f : 61.f) / wx.pClear, r = low ? 10.f : 2.f, tr = low ? 1800 : 600;
        wx.vocLog = 2.6f, wx.T = low ? 1860 : 1260;
        if (sc == "wx-calfail") wx.T = 2400, wx.maxCals = 3; // boot + 1800 s (+1 spare)
        for (float t = 0; t <= wx.T; t += 10) wx.cloud.emplace_back(t, g0 * std::pow(r, std::clamp(t - 60, 0.f, tr) / tr));
    } else if (sc == "wx-steady-20" || sc == "wx-steady-60") {
        // steady light, MPP 20 / 60 W on fry's string with wx-low's sensor noise, 1 h
        fry(615), wx.vocLog = 2.6f;
        const float p = sc == "wx-steady-20" ? 20.f : 60.f;
        float g = p / wx.pClear;
        for (int i = 0; i < 6; ++i) g = p / wx.pClear * wx.voc / (wx.voc + wx.vocLog * std::log(g));
        wx.cloud = {{0, g}}, wx.vbat = 26.1f, wx.statsFrom = 120, wx.T = 3720;
    } else if (sc.rfind("wx-sun-", 0) == 0 || sc.rfind("wx-ramp-", 0) == 0 || sc.rfind("wx-wob-", 0) == 0 ||
               sc == "wx-dusk-land-fry") {
        // steady sun, MPP SIM_P W; fry: Vin ~64 V at 70 W, flat: ~55 V
        const bool land = sc == "wx-dusk-land-fry";
        const float p = getenv("SIM_P") ? atof(getenv("SIM_P")) : land ? 6 : 70;
        if (sc.compare(sc.size() - 4, 4, "-fry") == 0) fry(615), wx.vocLog = 2.6f;
        if (land) wx.voc = 77;
        if (const char *e = getenv("SIM_VOC")) wx.voc = atof(e);
        if (sc.rfind("wx-ramp-", 0) == 0) wx.ramp = (getenv("SIM_RAMP") ? atof(getenv("SIM_RAMP")) : 2) / 6000;
        if (sc.rfind("wx-wob-", 0) == 0) {
            wx.wobA = 0.005f, wx.wobF = 0.2f;
            if (const char *e = getenv("SIM_WOB")) sscanf(e, "%f,%f", &wx.wobA, &wx.wobF);
        }
        float g = p / wx.pClear;
        for (int i = 0; i < 6; ++i) g = p / wx.pClear * wx.voc / (wx.voc + wx.vocLog * std::log(g));
        wx.cloud = {{0, g}}, wx.vbat = getenv("SIM_VBAT") ? atof(getenv("SIM_VBAT")) : land ? 25.8f : 26.1f, wx.statsFrom = 120, wx.T = 900;
        if (land) wx.sweepAt = wx.statsFrom = 100, wx.T = 200;
        if (const char *e = getenv("SIM_SWEEP_AT")) wx.sweepAt = wx.statsFrom = atof(e); // a requested sweep in the stats
    } else if (sc == "wx-mp-manual") {
        // manual duty 0.8 from a stiff sinking source, Voc 1.25 -> 1.02 x Vbat and back: DCM up through the stop ratio;
        // after the stop the manual restart must wait for the start ratio
        wx.vbat = 28.95f, wx.voc = 1.25f * wx.vbat, wx.T = 1500, wx.k = 0.95f, wx.iscFix = 20, wx.manual = 0.8f;
        wx.vocT = {{120, wx.voc}, {720, 1.02f * wx.vbat}, {780, 1.02f * wx.vbat}, {1380, wx.voc}};
        wx.statsFrom = 60;
    } else if (sc == "wx-mp-ccm") {
        // stiff sinking source into a battery below the cap, Voc 1.3 -> 1.02 x Vbat: MPPT runs in CCM (no floor there)
        // until the duty limit, then the current falls and the converter enters DCM near or above the stop ratio
        wx.vbat = 26.6f, wx.voc = 1.3f * wx.vbat, wx.T = 700, wx.k = 0.95f, wx.iscFix = 20;
        wx.vocT = {{150, wx.voc}, {500, 1.02f * wx.vbat}};
        wx.statsFrom = 60;
    } else if (sc == "wx-mp-ramp" || sc == "wx-mp-psu" || sc == "wx-mp-psu-nosink") {
        // operating point from 1.25 x Vbat down to ~1.02 x and back over 2 x 600 s from 120 s. -ramp: weak PV (k 0.78,
        // Voc 1.6 -> 1.3 x Vbat, 20 W at the start) in DCM near the ratio limit. -psu: stiff source (k 0.95, Isc 20 A,
        // sinks above Voc like a battery bus; Voc 1.25 -> 1.02 x) into a battery at the Vout cap, so the converter runs
        // light in DCM; -nosink: a bench PSU that cannot sink
        const bool pv = sc == "wx-mp-ramp";
        wx.vbat = pv ? 26.6f : 28.95f, wx.voc = (pv ? 1.6f : 1.25f) * wx.vbat, wx.T = 1500;
        if (pv) wx.k = 0.78f, wx.pClear = 20;
        else wx.k = 0.95f, wx.iscFix = 20, wx.noSink = sc == "wx-mp-psu-nosink";
        const float lo = (pv ? 1.3f : 1.02f) * wx.vbat;
        wx.vocT = {{120, wx.voc}, {720, lo}, {780, lo}, {1380, wx.voc}};
        wx.statsFrom = 60;
    } else if (sc == "wx-sweep-fall" || sc == "wx-sweep-rise" || sc == "wx-sweep-fall-n1" || sc == "wx-sweep-rise-n1") {
        // cloud edge (73 % in 10 s) starting 2 s into a sweep, one maximum, no substring count: flagged, one re-sweep
        // (-rise: 5 s after the light holds); -n1: single peak known (pv_substrings=1), P&O carries on, no re-sweep.
        // -rise: the paced ramp ends inside the edge and peaks late at a low Vin (flagged brighter).
        // SIM_EDGE_AT=t moves the edge start (the expected events then do not apply)
        const bool fall = sc.rfind("wx-sweep-fall", 0) == 0, n1 = sc.size() > 3 && sc.compare(sc.size() - 3, 3, "-n1") == 0;
        const float e = getenv("SIM_EDGE_AT") ? atof(getenv("SIM_EDGE_AT")) : 62;
        wx.cloud = {{e, fall ? 1 : 0.27f}, {e + 10, fall ? 0.27f : 1}};
        wx.sweepAt = wx.statsFrom = 60, wx.T = 240;
        wx.verdict = n1 ? "vf" : "vfrv", wx.sweeps = n1 ? 1 : 2;
    } else if (sc == "wx-bms-late" || sc == "wx-bms-none" || sc == "wx-bms-full" || sc == "wx-bms-high") {
        // reboot in sun into a charging pack while the Vout cap sits at vout_max_fallback (26.8 V) until BMS cell data
        // arrives (SIM_BMS_AT, default 20 s): the boot sweep stops at the cap. -late: cells 3.33 V, the data lifts the cap
        // to vout_max; -none: no BMS data; -full: cells above cv_eoc, the cap stays
        const float p = 590;
        float g = p / wx.pClear;
        for (int i = 0; i < 6; ++i) g = p / wx.pClear * wx.voc / (wx.voc + wx.vocLog * std::log(g));
        wx.cloud = {{0, g}}, wx.vbat = sc == "wx-bms-high" ? 27.1f : 26.3f, wx.T = 300;
        if (sc != "wx-bms-none") wx.bmsAt = getenv("SIM_BMS_AT") ? atof(getenv("SIM_BMS_AT")) : 20;
        wx.vcell = sc == "wx-bms-full" ? 3.62f : 3.33f;
        wx.bmsResweep = sc == "wx-bms-late" ? 1 : sc == "wx-bms-high" ? 2 : 0;
    } else if (sc == "wx-sweep-preempt") {
        // wx-sweep-fall, a requested sweep at 90 s pre-empts the re-sweep; a later flagged sweep still gets its re-sweep
        wx.cloud = {{62, 1}, {72, 0.27f}, {150, 0.27f}, {160, 1}, {202, 1}, {212, 0.27f}};
        wx.sweepAt = wx.statsFrom = 60, wx.sweepsAt = {90, 200}, wx.T = 400;
        wx.verdict = "vfrvfrv", wx.sweeps = 4;
    } else if (sc == "wx-sweep-one") {
        // one peak, steady sun: the boot and the 60 s sweep (verified) learn the single peak (pv_substrings=1); a sweep
        // under a falling cloud edge is flagged and starts no re-sweep
        wx.cloud = {{0, 1}, {302, 1}, {312, 0.27f}};
        wx.sweepAt = 60, wx.sweepsAt = {180, 300}, wx.statsFrom = 60, wx.T = 600;
        wx.verdict = "vv1vf", wx.sweeps = 3;
    } else if (sc == "wx-sweep-gust") {
        // falling and rising cloud edges after a flagged sweep: one re-sweep however gusty (flagged too, 10 min cap)
        wx.cloud = {{62, 1}, {72, 0.27f}, {120, 0.27f}, {130, 1}, {137, 1}, {147, 0.27f}};
        wx.sweepAt = wx.statsFrom = 60, wx.T = 400;
        wx.verdict = "vfrf", wx.sweeps = 2;
    } else if (sc == "wx-sweep-learn" || sc == "wx-sweep-learn-off") {
        // two peaks (one substring at 0.7) brightening during the sweep (a dim boot sweep: no verdict, no learning): the
        // return pass probes both and flags the sweep, which does not learn. -off: sweep_verify=0, the distorted sweep
        // learns
        fry6(615), wx.sub[5] = {{0, 0.70f}};
        wx.cloud = {{0, 0.04f}, {40, 0.04f}, {45, 0.3f}, {62, 0.3f}, {90, 1}};
        wx.sweepAt = wx.statsFrom = 60, wx.T = 240;
        const bool off = sc == "wx-sweep-learn-off";
        // -off: the scan trigger (power off its reference while the light still rises) probes, and once more 60 s later
        // -off learns without waiting for the return pass: with the comb's delay between its two probes
        wx.verdict = off ? "pLpss" : "ppf", wx.sweeps = 1;
    } else if (sc.rfind("wx-ovl-", 0) == 0) {
        wx.ovl = true, wx.statsFrom = 5;
        if (sc == "wx-ovl-shade" || sc == "wx-ovl-shade-temp" || sc == "wx-ovl-shade-hold") {
            // wx-shade3-move: the 33 V peak is global at the boot sweep, the shade lifts from 120 s
            fry6(300), wx.T = 900;
            const bool lift = sc == "wx-ovl-shade";
            wx.sub[3] = wx.sub[4] = wx.sub[5] = {{120, 0.3f}, {420, lift ? 0.8f : 0.72f}};
            if (lift) wx.ioutMax = 4.7f;
            else wx.ioutMax = 6.5f, wx.chipT = {{600, 40}, {610, sc == "wx-ovl-shade-temp" ? 88.f : 87.5f}};
        } else if (sc == "wx-ovl-sun" || sc == "wx-ovl-bad" || sc == "wx-ovl-ctl") {
            fry(1500), wx.vocLog = 2.6f, wx.T = 600;
            const float e = getenv("SIM_OVL_EDGE") ? atof(getenv("SIM_OVL_EDGE")) : 2;
            if (sc == "wx-ovl-ctl") wx.chipT = {{300, 40}, {310, 82}}, wx.sweepAt = 450;
            else if (sc == "wx-ovl-sun") wx.cloud = {{0, 0.25f}, {200, 0.25f}, {200 + e, 1}};
            else wx.cloud = {{0, 0.2f}, {200, 0.2f}, {200.003f, 1}}, wx.T = 260;
        } else {
            return false;
        }
        if (const char *e = getenv("SIM_IOUT_MAX")) wx.ioutMax = atof(e);
    } else if (sc == "ring-sweep" || sc == "ring-weak") {
        // field-like string at the board's morning Voc; -sweep: a global sweep at 60 s in ~150-180 W sun
        const bool fry = !strcmp(g_ring->name, "fry");
        wx.voc = fry ? 78 : 70, wx.k = 0.86f, wx.vbat = fry ? 26.8f : 26.3f;
        if (sc == "ring-sweep") wx.pClear = fry ? 150 : 180, wx.sweepAt = wx.statsFrom = 60, wx.T = 150;
        else wx.pClear = 45, wx.statsFrom = 150, wx.T = 900;
    } else if (sc == "wx-sweep-return") {
        // two peaks, the 57 V one 18 % higher (one substring at 0.7); a cloud edge (-35 % in 1 s) after the sweep passed
        // the 68.8 V peak ranks it first on the way down: the return pass finds the 57 V one
        fry6(615), wx.sub[5] = {{0, 0.70f}};
        const float e = getenv("SIM_EDGE_AT") ? atof(getenv("SIM_EDGE_AT")) : 62;
        wx.cloud = {{e, 1}, {e + 1, 0.65f}};
        wx.sweepAt = wx.statsFrom = 60, wx.T = 240;
        wx.verdict = "ppvLppf", wx.sweeps = 1;
    } else if (sc == "wx-sweep-return-low") {
        // fry 2026-11-30 16:26: three substrings in sun, three shaded at different levels; the global peak (3 substrings,
        // ~31.5 V) sits within 1.05 x the Vin floor (Vout 27 V), two weaker maxima above it: the return pass probes
        // the MPP too and lands on it
        fry6(250), wx.voc = 76.4f, wx.k = 0.84f, wx.vbat = 27.0f;
        wx.sub[3] = {{0, 0.30f}}, wx.sub[4] = {{0, 0.25f}}, wx.sub[5] = {{0, 0.20f}};
        wx.sweepAt = wx.statsFrom = 60, wx.T = 240;
        wx.verdict = "ppppvppppv", wx.sweeps = 1; // the boot sweep too; 4 probes: the MPP is one
    } else if (sc == "wx-scan-dark") {
        // fry 2026-12-21..23: three substrings at ~2 %, the peak at ~31 V; the upward probes sit where almost no current
        // flows (Vin bounces, the LS fade flickers in DCM) and never settled: every scan timed out
        fry6(150), wx.voc = 76.4f, wx.k = 0.84f, wx.vbat = 26.7f;
        wx.sub[3] = {{0, 0.02f}}, wx.sub[4] = {{0, 0.02f}}, wx.sub[5] = {{0, 0.02f}};
        wx.statsFrom = 60, wx.T = 1800;
    } else if (sc == "wx-scan-low") {
        // wx-sweep-return-low's shade arriving after the sweep: the global peak (~31.5 V) is within 1.05 x the Vin
        // floor; the scan reaches it as the sweep ran down there
        fry6(250), wx.voc = 76.4f, wx.k = 0.84f, wx.vbat = 27.0f;
        wx.sub[3] = {{180, 1}, {240, 0.30f}}, wx.sub[4] = {{180, 1}, {240, 0.25f}}, wx.sub[5] = {{180, 1}, {240, 0.20f}};
        wx.statsFrom = 300, wx.T = 900;
    } else if (sc == "wx-hold-shade" || sc == "wx-hold-shade-low") {
        // fry 2026-12-12 16:04: holiday partial hold (60 % ceiling) follows a 5 A house load; shade on 3 substrings drops
        // the ~70 V plateau below the load, the GMPP moves to ~31 V. PV-limited in the hold: a scan (plateau above the
        // scan's 50 W floor) must find it; -low: the field's 49 W plateau, below the floor, sweep_interval 600: the
        // periodic sweep (one may run in the sun before the shade) must find it
        const bool low = sc == "wx-hold-shade-low";
        fry6(210), wx.voc = 76.4f, wx.k = 0.84f, wx.vbat = 26.4f, wx.vcell = 3.30f, wx.iload = 5;
        wx.bmsAt = 1, wx.holdAh = 168.2f; // 111.8 Ah below the 280 Ah full: at the 112 Ah ceiling
        const double s0 = getenv("SIM_HS_S0") ? atof(getenv("SIM_HS_S0")) : low ? 900 : 240; // shade onset [s]
        const float sh[3] = {low ? 0.30f : 0.32f, low ? 0.25f : 0.28f, low ? 0.20f : 0.24f};
        for (int i = 0; i < 3; ++i) wx.sub[3 + i] = {{s0, 1}, {s0 + 60, sh[i]}};
        wx.preFrom = 60, wx.preTo = s0, wx.statsFrom = s0 + 60, wx.T = low ? 1800 : 1200;
    } else if (sc == "wx-sweep-shade" || sc == "wx-sweep-scan") {
        // two peaks, the 68.8 V one 10 % higher; a rising cloud edge during the sweep favours the later 57 V one.
        // The edge hides the dip between them: one maximum, no return pass, one re-sweep. -scan: substring count known
        // (pv_substrings=6), the flagged sweep starts a scan
        fry6(615), wx.sub[5] = {{0, 0.91f}};
        wx.cloud = {{62, 0.27f}, {72, 1}};
        wx.sweepAt = wx.statsFrom = 60, wx.T = 660;
        wx.verdict = sc == "wx-sweep-scan" ? "vFs" : "vfrv", wx.sweeps = sc == "wx-sweep-scan" ? 1 : 2;
    } else {
        return false;
    }
    return true;
}

// LS count (fractional) where the plant's coil current at LS turn-off first turns negative as LS grows, HS fixed,
// stiff Vin/Vout; i0: coil current at HS turn-on there. NAN: none below the period.
static double plantZc(float vin, float vout, int hs, double &i0) {
    const uint32_t f = converter.getPwmFrequency();
    const auto at = [&](int ls, double &a) {
        VirtualConverter p = g_vconv;
        p.setPvBlocking(true), p.setBat(vout, 1e-6f), p.setBatRipple(0, 100);
        p.setPwmCount(0, hs), p.setPwmCount(1, ls);
        double s = 0, s0 = 0;
        for (int k = 0; k < 600; ++k) {
            p.setVin(vin), p.setVout(vout);
            const float il = p.getIL();
            p.stepSeconds(1.f / (float) f, f);
            if (k >= 300) s += p.getILsOff(), s0 += il;
        }
        a = s0 / 300;
        return s / 300;
    };
    const double id = (vin / vout - 1) * hs;
    double a, prev = at((int) (0.6 * id), a);
    for (int ls = (int) (0.6 * id) + 1; ls < converter.pwmMaxDriver() - hs - 1; ++ls) {
        const double c = at(ls, a);
        if (prev > 0 && c <= 0) return i0 = a, ls - c / (c - prev);
        prev = c;
    }
    return NAN;
}

// rect-cal force at full power: ramp-down, calibration, ramp back, against the plant. Reports trips,
// the learned offset (no gate delay in the plant: the truth is 0), the ramp and the power after.
static int runRectCal(const std::string &name, const std::string &sc) {
    settle(60);
    printf("# trips during settle: %zu\n", g_trips.size());
    auto &rc = mppt.rectCal;
    const uint16_t hs0 = converter.getCtrlOnPwmCnt();
    const float p0 = sensors.Vout->ewm.avg.get() * sensors.Iout->ewm.avg.get();
    const bool dcm0 = converter.inDCM();
    Probe p = probeStart();
    const float vbat0 = g_vconv.getVbat(), isc0 = g_vconv.getIsc(), voc0 = g_vconv.getVoc();
    if (!rc.requestStart(true)) { printf("requestStart refused\n"); return 1; }
    printf("%9.4f >>> rect-cal force at HS %u, %s, P %.0f W\n", tNow(), hs0, dcm0 ? "DCM" : "CCM", p0);
    double tCal = -1, tEnd = -1;
    float iMin = INFINITY, ilMin = INFINITY, vinMax = 0, iRunMin = INFINITY, ilAfter = INFINITY;
    int stepMax = 0, lsOffMin = 0, nPv = 0;
    double pvSum = 0, poSum = 0;
    uint16_t hsPrev = hs0;
    const uint8_t clamps0 = converter.lsClamps();
    std::mt19937 busRng{7};
    std::uniform_real_distribution<float> busU{0.f, 1.f};
    double busNext = 0;
    float busStep = 0;
    while (tNow() - p.t0 < 60) {
        const double t = tNow() - p.t0;
        if (sc == "rcal-bus") g_vconv.setBat(vbat0 * (1.f + 0.025f * (float) std::min(1.0, t / 30.0)), g_vconv.getRbat());
        if (sc == "rcal-cloud" && t >= 12.0) g_vconv.setPv(isc0 * 0.7f, voc0 * 0.982f, g_vconv.getPvK());
        if (sc.rfind("rcal-low", 0) == 0 && t >= 0.2) g_vconv.setPv(2.f, voc0 * 0.97f, g_vconv.getPvK());
        // bus transients: Vout +0.6 V for 2 ms every 1-3 s, D-only Vout limiter touches far below the 29 V cap
        // as logged on flat 2026-11-15 (ctrl -92, act 26.7, tgt 29); too short to move a window average
        if (sc == "rcal-flat") {
            busStep = t >= busNext ? 0.6f : 0.f;
            while (t >= busNext) busNext += 1.0 + 2.0 * busU(busRng);
            g_vconv.setBat(vbat0 + busStep, g_vconv.getRbat());
        }
        if (sc == "rcal-low-bus") {
            while (t >= busNext) busNext += 2.0 + 4.0 * busU(busRng), busStep = (busU(busRng) - 0.5f) * 0.003f;
            g_vconv.setBat(vbat0 * (1.f + 0.004f * (float) std::sin(6.2832 * t / 23.) + 0.002f * (float) std::sin(6.2832 * t / 7.3)
                                    + busStep), g_vconv.getRbat());
        }
        run(0.0022, 0, &p);
        const auto st = rc.cal.get();
        if (st == RectCal::Run) {
            const uint16_t hs = converter.getCtrlOnPwmCnt();
            stepMax = std::max(stepMax, std::abs((int) hs - (int) hsPrev));
            hsPrev = hs;
            if (hs > rc.cal.hs && converter.manualRect_() && converter.getRectOnPwmCnt() != converter.getRectOnPwmMin())
                ++lsOffMin;
            if (tCal < 0 && hs == rc.cal.hs) tCal = t;
            iRunMin = std::min(iRunMin, g_vconv.getIoutAvg());
            if (hs == rc.cal.hs && converter.manualRect_()) pvSum += g_vconv.getVin(), poSum += g_vconv.getVout(), ++nPv;
        }
        iMin = std::min(iMin, g_vconv.getIoutAvg());
        ilMin = std::min(ilMin, g_vconv.getIL());
        vinMax = std::max(vinMax, g_vconv.getVin());
        if (tEnd < 0 && (st == RectCal::Done || st == RectCal::Fail)) tEnd = t;
        if (tEnd >= 0 && t > tEnd + 3) ilAfter = std::min(ilAfter, g_vconv.getIL());
        if (tEnd >= 0 && t > tEnd + 15) break;
    }
    report(name.c_str(), p);
    const float p1 = sensors.Vout->ewm.avg.get() * sensors.Iout->ewm.avg.get();
    printf("== rect-cal: %s%s%s after %.1f s; cal HS %u reached at +%.2f s (from %u, %s), max HS step %d/sample, "
           "LS off its minimum during the ramp: %d samples, LS clamps %u\n",
           rc.cal.get() == RectCal::Done ? "done" : "failed", rc.cal.get() == RectCal::Fail ? ": " : "",
           rc.cal.get() == RectCal::Fail ? rc.cal.why : "", tEnd, rc.cal.hs, tCal, hs0, dcm0 ? "DCM" : "CCM", stepMax,
           lsOffMin, (unsigned) (uint8_t) (converter.lsClamps() - clamps0));
    printf("== rect-cal: ideal %.0f peak %.0f learned %+d applied %+d ct%s%s (plant timing error 0), %u pts, %u redone, dV %.2f%%, Iout rise "
           "%.1f mA (bound %.1f), offset now %d ct, rect_offset_cal %u\n", rc.cal.ideal, rc.cal.peak, rc.cal.learned,
           rc.cal.applied, rc.cal.clamped ? " (bound)" : "", rc.cal.cut ? " (fit ended at a dip)" : "", rc.cal.n,
           rc.cal.retries, 100 * rc.cal.dv, 1e3f * rc.cal.rise, 1e3f * rc.cal.iLs, rc.offset(), converter.rectOffsetCal());
    if (nPv && rc.cal.hs) {
        const float tr = converter.getPwmTickRate(), vi = (float) (pvSum / nPv), vo = (float) (poSum / nPv);
        double i0 = 0;
        const double zc = plantZc(vi, vo, rc.cal.hs, i0), t = zc - rc.cal.ideal;
        const float zq = [](const auto &c) { if constexpr (requires { c.zc; }) return (float) c.zc; else return NAN; }(rc.cal);
        printf("== truth: plant Vin %.2f Vout %.2f at HS %u: zero crossing %.1f ct, %+.1f ct (%+.0f ns) off ideal %.1f "
               "(plant voltages: %+.1f ct), coil current at HS turn-on %+.3f A; charge zc %+.0f ct; learned %+.0f, applied "
               "%+.0f ct off the truth\n", vi, vo, rc.cal.hs, zc, t, t / tr * 1e9, rc.cal.ideal, zc - (vi / vo - 1) * rc.cal.hs,
               i0, zq - rc.cal.ideal, rc.cal.learned - t, rc.cal.applied - t);
    }
    printf("== rect-cal points (LS - ideal : dI A):");
    for (int i = 0; i < rc.cal.n; ++i) printf(" %.0f:%+.3f", rc.cal.xs[i] - rc.cal.ideal, rc.cal.ys[i]);
    printf("\n");
    printf("== plant: min Iout avg %.2f A (during the run %.2f A), min coil current at cycle end %.3f A (from 3 s after "
           "the run %.3f A), max Vin %.2f V\n", iMin, iRunMin, ilMin, ilAfter, vinMax);
    printf("== after: HS %u (before %u), P %.0f W (before %.0f W), %s, manual LS %d\n", converter.getCtrlOnPwmCnt(), hs0,
           p1, p0, modeStr(), converter.manualRect_());
    printf("\n== log after event (first %zu lines):\n", g_logSince.size());
    for (size_t i = 0; i < g_logSince.size() && i < 60; ++i) printf("   %s\n", g_logSince[i].c_str());
    // a late offset eats the 2 % margin of the LS ratio near D = M: never past LateMaxNs
    const int hi = pwmCountsFromNs(RectCal::LateMaxNs, converter.getPwmTickRate());
    if (rc.offset() > hi || (rc.cal.get() == RectCal::Done && (rc.cal.applied > hi || (rc.cal.clamped && rc.cal.applied < rc.offset())))) {
        printf("FAIL: offset past LateMaxNs applied (%+d ct, active %+d ct)\n", rc.cal.applied, rc.offset());
        return 1;
    }
    return 0;
}

// ring-coil: `measure-coil l0` mirrored from measureCoilTask()/sweepL0() of src/selftest/measure_coil.cpp, to compare
// the old median with the ring fit (mc-flat* run the real task); estimator shared through selftest/coil_fit.h.
static bool simPsuWait(uint32_t ticket) {
    for (int i = 0; i < 1000 && !mppt.isPsuCommandDone(ticket); ++i) run(0.001, 0);
    return mppt.isPsuCommandDone(ticket);
}

static float g_iOfs = 0; // Iout sensor offset [A]
static float ofsHook(uint8_t ch, float x) { return ch == 2 ? x + g_iOfs : x; }

static float med5(float *a) { return coilfit::detail::median(a, 5); }
static float g_mcIpk = 0, g_mcIpkPl = 0; // largest row Ipk of the last simMeasureL0 (L-free DCM estimate; the plant's)

// sweepL0()'s fit: uncorrected (g_mcRes0), then with the on-time offset (g_mcResT, status g_mcSt); returns the one the
// firmware reports (uncorrected unless the offset is applicable)
static coilfit::Result g_mcRes0, g_mcResT;
static int g_mcSt = 1;
static coilfit::Result mcFit(const float *d, const float *vi, const float *vo, const float *io, int n, float fsw, float zsig) {
    g_mcRes0 = coilfit::fit(d, vi, vo, io, n, fsw, zsig);
    g_mcResT = coilfit::fitOnTime(d, vi, vo, io, n, fsw, zsig, g_mcRes0, g_mcSt);
    const auto &a = g_mcRes0, &b = g_mcResT;
    printf("  measure: uncorrected L %.2f uH slope %+.2f %%/A | on-time %+.0f +-%.0f noise +-%.0f syst ns, span %.2f, status %d"
           " | corrected L %.2f uH +-%.1f/%.1f %% slope %+.2f %%/A | ring %.0f kHz %.1f periods\n", a.L * 1e6f, a.k * 100, b.dl * 1e9f, b.dlse * 1e9f,
           b.dlsys * 1e9f, b.dspan, g_mcSt, b.L * 1e6f, b.se * 100, b.sys * 100, b.k * 100, a.f * 1e-3f, a.periods);
    if (coilfit::persistL(a, g_mcSt, b.L) != coilfit::persistL(a, g_mcSt, b.L)) printf("  measure: L not persisted\n");
    return g_mcSt ? a : b;
}
// -ton scenarios: the plant's on-time offset (vconv.conf t_on_ofs) against the estimate; L vs lPlant
static int mcTonCheck(const std::string &sc, float lPlant, const std::function<void(bool, const char *)> &chk) {
    const char *e = getenv("SIM_MC_TON");
    if (!e) return 0;
    const float ton = (float) atof(e), u = std::hypot(g_mcResT.dlse, g_mcResT.dlsys);
    printf("== %s: on-time plant %+.0f ns, fitted %+.0f +-%.0f ns; L uncorrected %+.2f %%, corrected %+.2f %% vs plant\n",
           sc.c_str(), ton * 1e9f, g_mcResT.dl * 1e9f, u * 1e9f, (g_mcRes0.L / lPlant - 1) * 100, (g_mcResT.L / lPlant - 1) * 100);
    chk(g_mcSt == 0, "on-time offset applied");
    chk(std::fabs(g_mcResT.dl - ton) < 2 * u, "on-time offset within 2 sigma of the plant's");
    chk(std::fabs(g_mcResT.L / lPlant - 1) < std::fabs(g_mcRes0.L / lPlant - 1), "corrected L closer to the plant");
    return 0;
}

// readZero(): Iout with the converter off (NAN: still on)
static float simReadZero(uint32_t dwellMs) {
    mppt.setManualTarget(0);
    for (const double dl = tNow() + 10; !converter.disabled() && tNow() < dl;) run(0.01, 0);
    if (!converter.disabled()) return NAN;
    run(dwellMs * 1e-3, 0);
    float c[5];
    for (float &x: c) x = sensors.Iout->ewm.avg.get(), run(0.05, 0);
    return med5(c);
}

static coilfit::Result simMeasureL0(int steps, uint32_t dwellMs, double &secs) {
    const double t0 = tNow();
    coilfit::Result res;
    // SIM_MC_RAMP=1: the entry before the hard stop (a duty ramp-down)
    const bool ramp = getenv("SIM_MC_RAMP") != nullptr;
    // SIM_MC_OLDBF=1: BF closed by the console task between steps on raw Iout (before the RT owned it)
    const bool oldBf = getenv("SIM_MC_OLDBF") != nullptr;
    if (!simPsuWait(mppt.requestPsuManual(0, -1, false, !ramp))) printf("  measure: RT transition timed out\n");
    for (const double dl = tNow() + 10; tNow() < dl && !ramp;) { // let the filters drain
        if (converter.disabled() && fabsf(sensors.Iout->ewm.avg.get()) < 1.f) break;
        run(0.01, 0);
    }
    const float fsw = (float) converter.realizedFreqHz();
    const uint16_t pwmMax = converter.pwmMaxDriver();
    const float iMaxLim = std::min(2.0f, mppt.limits.Iout_max), ipkMax = mppt.limits.Iout_max;
    g_mcIpk = g_mcIpkPl = 0;
    printf("  measure: fsw %.0f Hz pwmMax %u pwmCtrlMax %u\n", fsw, pwmMax, converter.pwmCtrlMax);
    const float vin0 = sensors.Vin->ewm.avg.get(), vout0 = sensors.Vout->ewm.avg.get();
    const uint32_t zDwell = std::max<uint32_t>(dwellMs, 2000);
    int lo, hi, step;
    float z0 = NAN;
    if (coilfit::band(vin0, vout0, pwmMax, converter.pwmCtrlMax, steps, lo, hi, step) && (z0 = simReadZero(zDwell)) == z0) {
        if (!getenv("SIM_MC_BFOPEN") && !oldBf) mppt.mcBfZero.store(z0); // SIM_MC_BFOPEN=1: the sweep with the BF open
        float d[coilfit::kMaxPts], vi[coilfit::kMaxPts], vo[coilfit::kMaxPts], io[coilfit::kMaxPts];
        uint8_t row[coilfit::kMaxPts];
        int n = 0, rows = 0;
        for (int H = lo; H <= hi && n < coilfit::kMaxPts; H += step) {
            if (!(sensors.Vin->ewm.avg.get() > sensors.Vout->ewm.avg.get() + 1.f)) break;
            if (oldBf && sensors.Iout->ewm.avg.get() > 0.1f) mppt.bflow.enable(true);
            mppt.setManualTarget((uint16_t) H);
            const double dl = tNow() + std::max<uint32_t>(dwellMs, 3000) * 1e-3 + H * 4e-3;
            while (converter.getCtrlOnPwmCnt() != H && tNow() < dl) run(0.02, 0);
            run(dwellMs * 1e-3, 0);
            float a[5], b[5], c[5];
            for (int k = 0; k < 5; ++k) {
                a[k] = sensors.Vin->ewm.avg.get(), b[k] = sensors.Vout->ewm.avg.get(), c[k] = sensors.Iout->ewm.avg.get();
                run(0.05, 0);
            }
            if (converter.disabled()) { printf("  measure: converter disabled; aborting\n"); break; }
            const float vin = med5(a), vout = med5(b), iout = med5(c), D = (float) converter.getCtrlOnPwmCnt() / converter.periodCounts();
            const bool dcm = converter.inDCM(), ok = iout > 0.02f && vin > vout;
            if (dcm && ok) d[n] = D, vi[n] = vin, vo[n] = vout, io[n] = iout, row[n] = (uint8_t) rows, ++n;
            ++rows;
            const float ipk = coilfit::ipkDcm(D, vin, vout, iout);
            if (dcm) g_mcIpk = std::max(g_mcIpk, ipk), g_mcIpkPl = std::max(g_mcIpkPl, (g_vconv.getVin() - g_vconv.getVout()) * D / (fsw * g_vconv.getL()));
            if (iout > iMaxLim || !(ipk <= ipkMax) || !dcm) {
                printf("  measure: stop at H %d D %.3f Iout %.2f Ipk %.2f (plant %.2f) %s\n", H, D, iout, ipk,
                       (g_vconv.getVin() - g_vconv.getVout()) * D / (fsw * g_vconv.getL()), dcm ? "DCM" : "CCM");
                break;
            }
        }
        const float z1 = simReadZero(zDwell);
        const float zsig = coilfit::zeroCorrect(io, n, z0, z1 == z1 ? z1 : z0, row, rows);
        printf("  measure: Iout zero %+.3f/%+.3f A\n", z0, z1);
        float iMaxSeen = 0;
        for (int i = 0; i < n; ++i) iMaxSeen = std::max(iMaxSeen, io[i]);
        const float floor = std::max(0.15f, 0.2f * iMaxSeen);
        int nk = 0;
        for (int i = 0; i < n; ++i)
            if (io[i] >= floor) d[nk] = d[i], vi[nk] = vi[i], vo[nk] = vo[i], io[nk] = io[i], ++nk;
        res = mcFit(d, vi, vo, io, nk, fsw, zsig);
    } else printf("  measure: no band or no zero\n");
    // end as the task does: ramp down, wait for the disable, stay in manual PWM at duty 0
    mppt.setManualTarget(0);
    for (double dl = tNow() + 10.0; !converter.disabled() && tNow() < dl;) run(0.01, 0);
    mppt.mcBfZero.store(NAN);
    if (converter.disabled() && mppt.limits.reverse_current_paranoia) mppt.bflow.enable(false);
    secs = tNow() - t0;
    return res;
}

// `measure-coil l0` on a boost (sweepL0()'s boost path): BF on, the Iin zero, a low duty lifts Vout above Vin, then the
// band at the 80 V trip, stopped by the live Vout/Iin; trips (task: Vout 80 V or Iin 8 A, med3; RT: ovset 80 V) stop
// the PWM at once. Rows map onto the buck relations through coilfit::asBuck(). Fills g_mcIpk, g_mcVmax, g_mcImax.
static float g_preImax = 0, g_preIewm = 0; // precharge: plant input current, its ewm reading
static float g_mcVmax = 0, g_mcImax = 0, g_mcIpkPlant = 0, g_mcIpkMean = 0; // g_mcIpkMean: of the fitted rows
static double g_mcPreS = 0; // replica's precharge time
static coilfit::Result simMeasureL0Boost(int steps, uint32_t dwellMs, double &secs, std::string &stop) {
    const double t0 = tNow();
    coilfit::Result res;
    const float ov0 = mppt.getExplicitOvLimit(), hvTrip = std::min(80.f, 0.95f * mppt.limits.Vout_max),
                iTrip = std::min(8.f, mppt.limits.Iin_max);
    mppt.setExplicitOvLimit(fminf(ov0, hvTrip));
    bool tripped = false;
    g_mcIpk = g_mcVmax = g_mcImax = g_mcIpkPlant = 0;
    auto wait = [&](double sec) { // run in 10 ms steps with the task's trip check
        for (const double dl = tNow() + sec; !tripped;) {
            g_mcVmax = std::max(g_mcVmax, g_vconv.takeVoutMax()), g_mcImax = std::max(g_mcImax, g_vconv.getIinAvg());
            if (sensors.Vout->med3.get() > hvTrip || sensors.Iin->med3.get() > iTrip) {
                tripped = true;
                (void) mppt.requestPsuManual(0, -1, false, true);
                printf("  measure: TRIP Vout %.2f Iin %.2f\n", sensors.Vout->med3.get(), sensors.Iin->med3.get());
                break;
            }
            if (mppt.mcBfZero.load() == INFINITY) return false;
            if (tNow() >= dl) return true;
            run(0.01, 0);
        }
        return false;
    };
    if (!simPsuWait(mppt.requestPsuManual(0, -1, false, true))) printf("  measure: RT transition timed out\n");
    for (const double dl = tNow() + 10; tNow() < dl;) {
        if (converter.disabled() && fabsf(sensors.Iin->ewm.avg.get()) < 1.f) break;
        run(0.01, 0);
    }
    const float fsw = (float) converter.realizedFreqHz();
    const uint16_t pwmMax = converter.pwmMaxDriver();
    const float vin0 = sensors.Vin->ewm.avg.get(), vout0 = sensors.Vout->ewm.avg.get();
    int lo, hi, step;
    if (!(vin0 > 5 && vin0 < 0.8f * hvTrip && vout0 < hvTrip - 2) ||
        !coilfit::band(hvTrip, hvTrip - vin0, pwmMax, converter.pwmCtrlMax, steps, lo, hi, step)) {
        stop = "refused";
        mppt.setExplicitOvLimit(ov0);
        return res;
    }
    printf("  measure: boost fsw %.0f Hz pwmMax %u band %d..%d step %d Vin %.2f Vout %.2f\n", fsw, pwmMax, lo, hi, step,
           vin0, vout0);
    mppt.bflow.enable(true);
    // SIM_MC_PRE=old: the fixed probe duty of cb342b34 (one 2 us LS pulse per period) in place of the steps
    const bool preOld = getenv("SIM_MC_PRE") && !strcmp(getenv("SIM_MC_PRE"), "old");
    const int hKick = converter.pwmCtrlMax / 8;
    auto up = [] { return sensors.Vout->ewm.avg.get() > sensors.Vin->ewm.avg.get() - 3; };
    int hPre = 0, kicks = 0;
    const double tPre = tNow();
    g_vconv.takeIinMax(), g_preImax = g_preIewm = 0, g_tickHook = [] {
        g_preImax = std::max(g_preImax, g_vconv.takeIinMax()), g_preIewm = std::max(g_preIewm, sensors.Iin->ewm.avg.get());
    };
    if (preOld) {
        if (!up()) mppt.setManualTarget(hPre = std::max(2, std::min((int) ceilf(2e-6f * fsw * pwmMax), converter.pwmCtrlMax / 8)));
        for (const double dl = tNow() + coilfit::kBoostPreMs * 1e-3; !up() && tNow() < dl && wait(0.02);) {}
    } else { // mirrors sweepL0()
        mppt.mcBfZero.store(-INFINITY);
        for (const double dl = tNow() + coilfit::kBoostPreMs * 1e-3; !up() && !tripped && mppt.bflow.state() && kicks < 3 &&
                                                                     tNow() < dl; ++kicks) {
            mppt.setManualTarget(hPre = hKick);
            for (const double kd = tNow() + 2; !up() && tNow() < kd && wait(0.02);) {}
            if (!up()) {
                mppt.setManualTarget(0);
                for (const double kd = tNow() + 1; !converter.disabled() && tNow() < kd && wait(0.02);) {}
            }
        }
        mppt.setManualTarget(0);
        for (const double kd = tNow() + 1; (!up() || !converter.disabled()) && tNow() < kd && wait(0.02);) {}
        if (float z = -INFINITY; !mppt.mcBfZero.compare_exchange_strong(z, NAN)) tripped = true; // shutdown
    }
    g_tickHook = nullptr;
    g_mcPreS = tNow() - tPre;
    printf("  measure: precharge %s to duty %d (%d steps, %u now): Vout %.2f after %.3f s, plant Iin max %.2f A, Iin ewm max %.2f A\n",
           preOld ? "fixed" : "steps", hPre, kicks, converter.getCtrlOnPwmCnt(), sensors.Vout->ewm.avg.get(), tNow() - tPre,
           g_preImax, g_preIewm);
    if (!up() || tripped || !mppt.bflow.state()) {
        printf("  measure: Vout %.2f did not follow Vin %.2f\n", sensors.Vout->ewm.avg.get(), sensors.Vin->ewm.avg.get());
        stop = "Vout did not follow";
        mppt.setManualTarget(0);
        for (const double dl = tNow() + 10; !converter.disabled() && tNow() < dl;) run(0.01, 0);
        mppt.setExplicitOvLimit(ov0);
        secs = tNow() - t0;
        return res;
    }
    float d[coilfit::kMaxPts], vi[coilfit::kMaxPts], vo[coilfit::kMaxPts], io[coilfit::kMaxPts];
    uint8_t row[coilfit::kMaxPts];
    int n = 0, rows = 0;
    auto zero = [&] {
        mppt.setManualTarget(0);
        for (const double dl = tNow() + 10; !converter.disabled() && tNow() < dl;) run(0.01, 0);
        run(std::max<uint32_t>(dwellMs, 2000) * 1e-3, 0);
        float c[5];
        for (float &x: c) x = sensors.Iin->ewm.avg.get(), run(0.05, 0);
        return med5(c);
    };
    const float z0 = zero();
    mppt.setManualTarget((uint16_t) std::max(2, lo / 3));
    for (const double dl = tNow() + 5; !(sensors.Vout->ewm.avg.get() > sensors.Vin->ewm.avg.get() + 2) && tNow() < dl &&
                                       wait(0.02);) {}
    wait(std::max<uint32_t>(dwellMs, 2000) * 1e-3);
    if (!(sensors.Vout->ewm.avg.get() > sensors.Vin->ewm.avg.get() + 2)) hi = -1, stop = "Vout not above Vin";
    for (int H = lo; H <= hi && n < coilfit::kMaxPts; H += step) {
        const float vin = sensors.Vin->ewm.avg.get(), vout = sensors.Vout->ewm.avg.get();
        if (!(vout > vin + 2)) { stop = "Vout fell to Vin"; break; }
        if ((float) H / pwmMax > 0.9f * (1 - vin / vout)) { stop = "near CCM"; break; }
        mppt.setManualTarget((uint16_t) H);
        for (const double dl = tNow() + std::max<uint32_t>(dwellMs, 3000) * 1e-3 + H * 4e-3;
             converter.getCtrlOnPwmCnt() != H && tNow() < dl && wait(0.02);) {}
        wait(dwellMs * 1e-3);
        float a[5], b[5], c[5];
        for (int k = 0; k < 5; ++k)
            a[k] = sensors.Vin->ewm.avg.get(), b[k] = sensors.Vout->ewm.avg.get(), c[k] = sensors.Iin->ewm.avg.get(), wait(0.05);
        if (tripped || converter.disabled()) { stop = tripped ? "TRIP" : "converter disabled"; break; }
        const float D = (float) converter.getCtrlOnPwmCnt() / converter.periodCounts();
        float bi = med5(a), bo = med5(b);
        const float vout1 = bo, iin = med5(c);
        coilfit::asBuck(bi, bo);
        const bool dcm = converter.inDCM(), ok = iin > 0.02f && bi > bo && bo > 0;
        if (dcm && ok) d[n] = D, vi[n] = bi, vo[n] = bo, io[n] = iin, row[n] = (uint8_t) rows, ++n;
        ++rows;
        const float ipk = coilfit::ipkDcm(D, bi, bo, iin);
        if (dcm) g_mcIpk = std::max(g_mcIpk, ipk), g_mcIpkPlant = std::max(g_mcIpkPlant, g_vconv.getVin() * D / (fsw * g_vconv.getL()));
        if (getenv("SIM_V")) printf("  row H %d D %.3f Vin %.2f Vout %.2f Iin %.3f Ipk %.2f %s\n", H, D, med5(a), vout1, iin, ipk, dcm ? "DCM" : "CCM");
        if (iin > std::min(5.f, 0.75f * iTrip)) { stop = "I"; break; }
        if (!(ipk <= mppt.limits.Iin_max)) { stop = "Ipk"; break; }
        if (!dcm) { stop = "CCM"; break; }
        if (vout1 > hvTrip - 2) { stop = "Vout near the trip"; break; }
    }
    if (stop.empty()) stop = "band end";
    const float z1 = zero();
    const float zsig = coilfit::zeroCorrect(io, n, z0, z1, row, rows);
    float iMaxSeen = 0;
    for (int i = 0; i < n; ++i) iMaxSeen = std::max(iMaxSeen, io[i]);
    const float floor = std::max(0.15f, 0.2f * iMaxSeen);
    int nk = 0;
    for (int i = 0; i < n; ++i)
        if (io[i] >= floor) d[nk] = d[i], vi[nk] = vi[i], vo[nk] = vo[i], io[nk] = io[i], ++nk;
    g_mcIpkMean = 0;
    for (int i = 0; i < nk; ++i) g_mcIpkMean += coilfit::ipkDcm(d[i], vi[i], vo[i], io[i]) / (float) nk;
    res = mcFit(d, vi, vo, io, nk, fsw, zsig);
    if (std::fabs(z1 - z0) > coilfit::kZeroTol) printf("  measure: zero DISTURBED %+.3f/%+.3f\n", z0, z1);
    mppt.setExplicitOvLimit(ov0);
    if (mppt.limits.reverse_current_paranoia) mppt.bflow.enable(false);
    secs = tNow() - t0;
    return res;
}

// mc-boost-dark: `measure-coil l0` at night on fry in boost (battery 26.6 V on the LV input, a dark PV string as a diode
//   on the HV output, HV 6.85 V before the start); -lowf: at 21.5 kHz (the `f=21500` pass, booted at that
//   frequency: no runtime change without MCPWM). SIM_MC_DIODE=i0,vt: the string (5 substrings, knee ~70 V: 7.3e-9,3.7),
//   SIM_MC_L=50e-6 with SIM_CONF=coil.conf:L0=50e-6: that board's coil, SIM_MC_VINOFS=a,b: Vin reads
//   a + b Iin [V, V/A] low. SIM_MC_K: plant DC bias
//   L = L0 (1 - k Ipk) (1/A, default 0.004: a sendust core, inside the on-time fit's slope tolerance; at 0.01 the fit
//   takes the slope for an on-time offset of about -130 ns and L comes out ~4 % low), SIM_MC_L: plant L0 (default 80e-6).
//   -ton: plant LS on-time +100 ns (t_on_ofs), k 0: the estimate vs the plant's offset, corrected vs uncorrected L. Per pass: L vs the plant's L at the fitted
//   rows' mean Ipk within 3 %, the slope vs -k (printed), Vout below 80 V, Iin below 8 A, no protection trip.
// mc-boost-open: the output unloaded (string disconnected): the trip stops it at 80 V.
// mc-boost-virt: the firmware task (not the replica above) with a physical HV shunt and Iin computed from it: refused.
// All start from the night state: C_in and the string at 6.85 V, the battery behind its open backflow switch (in_bf), whose
// gate pump runs only while the converter switches. mc-boost-bfopen: that switch stuck open, the start must abort.
// mc-boost-weakpump: a pump that needs an LS duty above ~8.6 % (in_bf_iq 20 mA, SIM_BF_IQ), as fry on 11-26: the step
//   closes the switch; -old: the fixed 7.8 % probe duty of cb342b34 never does and aborts.
// mc-boost-slowpump: a gate pump with in_bf_tau 14 s (SIM_BF_TAU): over 3 s to conduct; the retried steps close it.
//   The plant has no model of fry's real failure (12-02: a slow ramp leaves the switch barely on, a fast step closes it).
//   L is not checked: the follower still enhances during the sweep and its drop biases L about 3 % low.
static float g_mcVinOfs[2] = {0, 0};
static int runMcBoostVirt(const std::string &name);
static int runMcBoost(const std::string &name) {
    int f = 0;
    auto chk = [&](bool c, const char *w) {
        printf("== %s %s: %s\n", name.c_str(), c ? "ok" : "FAIL", w);
        f += !c;
    };
    const float k = getenv("SIM_MC_K") ? (float) atof(getenv("SIM_MC_K")) : 0.004f;
    g_vconv.setLBias(k);
    const bool open = name == "mc-boost-open";
    if (open) g_vconv.setOutDiode(0, 0);
    if (const char *e = getenv("SIM_MC_DIODE")) {
        float i0 = 0, vt = 0;
        sscanf(e, "%f,%f", &i0, &vt);
        g_vconv.setOutDiode(i0, vt);
    }
    if (const char *e = getenv("SIM_MC_VINOFS")) {
        sscanf(e, "%f,%f", &g_mcVinOfs[0], &g_mcVinOfs[1]);
        g_simSenseHook = [](uint8_t ch, float x) { return ch ? x : x - g_mcVinOfs[0] - g_mcVinOfs[1] * g_vconv.getIinAvg(); };
    }
    g_vconv.setVin(6.85f), g_vconv.setVout(6.85f); // night: C_in and the string at 6.85 V, the backflow switch open
    run(5, 0);
    printf("== %s: plant L0 %.1f uH, k %.1f %%/A, Vin %.2f Vout %.2f, fsw %.0f Hz, %s\n", name.c_str(), g_vconv.getL() * 1e6f,
           k * 100, g_vconv.getVin(), g_vconv.getVout(), converter.realizedFreqHz(), modeStr());
    if (name == "mc-boost-virt") return runMcBoostVirt(name);
    const size_t trips0 = g_trips.size();
    double secs = 0;
    std::string stop;
    const auto r = simMeasureL0Boost(48, 1000, secs, stop);
    for (size_t i = trips0; i < g_trips.size(); ++i) printf("==   t=%.3f [%s] %us\n", g_trips[i].t, g_trips[i].who.c_str(), g_trips[i].sec);
    // the fit's L is at its rows' mean Ipk (L-free, ipkDcm()), where the plant has L0 (1 - k Ipk)
    const float lPlant = g_vconv.getL() * (1 - k * g_mcIpkMean);
    printf("== %s: L %.2f uH vs plant %.2f uH at Ipk %.2f A (%+.2f %%), slope %+.2f +-%.2f %%/A vs %+.2f, %d DCM pts, ring %s,"
           " Ipk up to %.2f A (plant %.2f), Vout max %.2f V, Iin max %.2f A, stop: %s, %.0f s\n", name.c_str(), r.L * 1e6f,
           lPlant * 1e6f, g_mcIpkMean, (r.L / lPlant - 1) * 100, r.k * 100, r.kse * 100, -k * 100, r.n,
           r.f > 0 ? "fit" : "none", g_mcIpk, g_mcIpkPlant, g_mcVmax, g_mcImax, stop.c_str(), secs);
    if (name == "mc-boost-bfopen" || name == "mc-boost-weakpump-old") { // the switch does not conduct: the start aborts
        chk(stop == "Vout did not follow", "aborted at the start");
        chk(g_mcVmax < 26.6f && g_mcImax < 2.f, "Vout below Vin, Iin < 2 A");
        chk(g_trips.size() == trips0, "no protection trip");
        chk(secs < 20, "within 20 s");
    } else if (open) { // nothing loads the output: it climbs at the probe duty until the 80 V trip
        chk(g_trips.size() > trips0 || stop == "TRIP", "tripped");
        chk(g_mcVmax < 80.5f, "Vout < 80.5 V");
    } else {
        chk(std::isfinite(r.L) && r.n >= coilfit::kMinFitPts, "the sweep found its DCM points");
        // slowpump: the follower is still enhancing during the sweep, its drop biases L low (fry boost vs buck?)
        if (name == "mc-boost-slowpump") chk(g_mcPreS > 3 && g_mcPreS < coilfit::kBoostPreMs * 1e-3, "precharge 3 s .. hold");
        else chk(std::fabs(r.L / lPlant - 1) < 0.03f, "L within 3 % of the plant");
        chk(g_mcVmax < 80.f && g_mcImax < 8.f, "Vout < 80 V, Iin < 8 A");
        chk(g_trips.size() == trips0 && stop != "TRIP", "no trip");
        mcTonCheck(name, lPlant, chk);
        if (name == "mc-boost-dark-f20")
            chk(g_mcIpkPlant <= mppt.limits.Iin_max && g_mcIpk <= mppt.limits.Iin_max, "peak coil current within the limit");
    }
    chk(converter.disabled(), "off after the run");
    printf("== SUMMARY %s: %s (%d failures)\n", name.c_str(), f ? "FAILED" : "OK", f);
    return f != 0;
}

// The real measure-coil task (src/selftest/measure_coil.cpp) runs inline; its vTaskDelay() waits run the simulation.
static void mcDelayHook();
static bool g_simInDelay; // the task waits: the simulation runs
static void simDelay(uint32_t ms) {
    if (g_simInDelay) return; // a wait inside the RT/LF path
    mcDelayHook();
    g_simInDelay = true, run(ms * 1e-3, 0), g_simInDelay = false;
}

static struct {
    int inject; // 1 shutdown when the request is published, 2 shutdown mid-ramp, 3 plain disable + duty 0 mid-sweep,
                // 4 the reverse-current tick (fast samples reversed, EWM still forward), 5 shutdown, then the request
                // published again and the BF closed (a core-0 close racing the shutdown), 6 the reverse-current tick
                // during the LS sweep (manual LS pinned), 7 shutdown without backoff mid-ramp, 8 shutdown, then the BF
                // closed from outside (the request stays cancelled), 9 the reverse-current tick between an LS row and
                // the next pin, 10 a shutdown racing the task's cleanup (another thread, paused inside shutdownDcdc),
                // 11 256 reverse ticks in a row from that point (an 8-bit clamp count wraps), 12 a shutdown between
                // the task's next pin and the RT tick after it, 13 as 11, then the clamp count advanced by 2^32 - 256,
                // 14 shutdown after 20 DCM rows (enough for a fit)
    bool injected, reqKept, revBad, lsBad, lsStop, lsMode, pinWait, lsCommitBad, armed;
    int wrapN, wrapSkip; // reverse ticks done, ticks since the 2^32 skip (inject 11)
    uint32_t taskLsWrites; // LS driver writes from the task (outside the RT ticks), inject 12
    uint32_t offTicks, backoffTicks, closedTicks, srTicks, restartTicks, pinTicks, rowsAfter;
    uint16_t lastCtrl, srLsMax; // srLsMax: widest LS count with sync rect on and BF closed
    float srIoMin;               // min plant cycle-mean Iout under that LS window
    double tPub, tInject = -1, tAbort = -1;
    float L = NAN;
    int pts = -1;
    bool disturbed, peakLs, done, refused, persist; // persist: the task logged an L for coil.conf (Lp), else why not
    int dcmRows;
    float Lp = NAN;
    char why[64];
    float ipk, ipkPl; // largest DCM row Ipk (L-free), the plant's
} g_mc;

// protect() and updateManual() on fast samples reversed (EWM still forward), then the end of main.cpp's manual tick
static void mcRevTick(float z) {
    auto &i = *const_cast<Sensor *>(mppt.sensorPhysicalI);
    i.ewm.avg.y[0] = i.ewm.avg.y[1] = z + .4f;
    i.last = i.previous = z - .2f;
    const bool ok = mppt.protect(true), bfP = mppt.bflow.state();
    if (ok) mppt.updateManual();
    const unsigned lsU = converter.getRectOnPwmCnt();
    converter.pwmPerturb(0);
    if (!g_mc.injected)
        printf("== inject: reverse tick at t=%.3f: protect %d, BF after protect %d, after updateManual %d; LS %u, at "
               "the end of the tick %u (min %u), manual LS %d\n", tNow(), (int) ok, (int) bfP, (int) mppt.bflow.state(),
               lsU, converter.getRectOnPwmCnt(), converter.getRectOnPwmMin(), (int) converter.manualRect_());
    g_mc.revBad |= mppt.bflow.state();
    g_mc.lsBad |= converter.manualRect_() || converter.getRectOnPwmCnt() > converter.getRectOnPwmMin() + 1u;
    g_mc.injected = true;
}

static std::atomic<int> g_raceStage{0}; // 1 shutdown thread started, 2 paused in shutdownDcdc, 3 released
static std::thread g_raceThread;
static void raceSeam() {
    if (g_raceStage.load() != 1) return;
    g_raceStage.store(2);
    while (g_raceStage.load() != 3) std::this_thread::yield();
}

// the task's first wait after the injected clamp follows its next pin: that must not have moved LS off the minimum
static void mcStaleShutdown(const char *where) {
    printf("== inject: shutdown %s at t=%.3f (manual LS %d, plant LS %u)\n", where, tNow(), (int) converter.manualRect_(),
           g_vconv.getPwm().pwmRect);
    mppt.shutdownDcdc("inject", 5);
    g_mc.armed = false, g_mc.injected = true, g_mc.tInject = tNow();
}
static void mcLsCommitHook() {
    if (g_simInDelay) return;
    ++g_mc.taskLsWrites;
    if (g_mc.armed) mcStaleShutdown("before the task's LS driver write");
}

static void mcDelayHook() {
    if (g_mc.armed) mcStaleShutdown("after the task's pin, before the next RT tick");
    if (!g_mc.pinWait) return;
    g_mc.pinWait = false;
    g_mc.lsCommitBad = converter.getRectOnPwmCnt() > converter.getRectOnPwmMin() + 1u;
    printf("== task wait after the clamp: LS %u (min %u)\n", converter.getRectOnPwmCnt(), converter.getRectOnPwmMin());
}

static void mcLog(const char *msg) {
    unsigned rH; // a DCM row: H D Vin Vout Iout mode
    float rD, rVi, rVo, rI;
    char rM[4];
    if (sscanf(msg, " %u %f %f %f %f %3s", &rH, &rD, &rVi, &rVo, &rI, rM) == 6 && !strcmp(rM, "DCM"))
        g_mc.ipk = std::max(g_mc.ipk, coilfit::ipkDcm(rD, rVi, rVo, rI)), ++g_mc.dcmRows;
    unsigned row;
    float a, b, c;
    char m[4];
    if (!strncmp(msg, "measure-coil LS:", 16)) g_mc.lsMode = true;
    if (g_mc.lsMode && sscanf(msg, " %u %f %f %f %3s", &row, &a, &b, &c, m) == 5) {
        g_mc.rowsAfter += g_mc.injected;
        if (g_mc.inject == 9 && !g_mc.injected && row >= 780) mcRevTick(mppt.mcBfZero.load()), g_mc.pinWait = true;
        if ((g_mc.inject == 11 || g_mc.inject == 13) && !g_mc.wrapN && row >= 780) g_mc.wrapN = -1;
        if (g_mc.inject == 12 && !g_mc.injected && row >= 780) g_mc.armed = true;
    }
    if (g_mc.inject == 10 && !g_mc.injected && !strncmp(msg, "measure-coil: Iout zero", 23)) {
        printf("== inject: shutdown on another thread, paused inside it, while the task cleans up\n");
        g_mc.injected = true, g_raceStage.store(1), g_simShutdownSeam = raceSeam;
        g_raceThread = std::thread([] { mppt.shutdownDcdc("race", 0); });
        while (g_raceStage.load() != 2) std::this_thread::yield();
    }
    if (!strncmp(msg, "measure-coil: L = ", 18)) {
        g_mc.L = (float) atof(msg + 18) * 1e-6f;
        g_mcSt = !strstr(msg, "on-time corrected");
        if (const char *u = strstr(msg, "uncorrected ")) g_mcRes0.L = (float) atof(u + 12) * 1e-6f;
        g_mcResT.L = g_mc.L;
        if (const char *p = strstr(msg, " DCM pts")) {
            while (p > msg && p[-1] != ' ') --p;
            g_mc.pts = atoi(p);
        }
    }
    float dl, se, sy;
    if (sscanf(msg, "measure-coil: on-time offset %f ns +-%f noise +-%f syst", &dl, &se, &sy) == 3)
        g_mcResT.dl = dl * 1e-9f, g_mcResT.dlse = se * 1e-9f, g_mcResT.dlsys = sy * 1e-9f;
    if (strstr(msg, "DISTURBED")) g_mc.disturbed = true;
    if (!strncmp(msg, "measure-coil: peak LS", 21)) g_mc.peakLs = true;
    if (!strncmp(msg, "measure-coil: done", 18)) {
        g_mc.done = true;
        if (g_raceThread.joinable()) g_raceStage.store(3), g_raceThread.join(), g_simShutdownSeam = nullptr;
    }
    if (strstr(msg, "needs a physical")) g_mc.refused = true;
    if (const char *p = strstr(msg, "-> coil.conf L0=")) g_mc.persist = true, g_mc.Lp = (float) atof(p + 16);
    if (const char *p = strstr(msg, "not for coil.conf: ")) snprintf(g_mc.why, sizeof g_mc.why, "%s", p + 19);
    if (strstr(msg, "aborting") && g_mc.tAbort < 0) g_mc.tAbort = tNow();
    if (strstr(msg, "LS clamped by reverse-current protection")) g_mc.lsStop = true;
}

static void mcTick() {
    ioMinTick();
    const bool bf = mppt.bflow.state(), off = converter.disabled();
    g_mc.offTicks += off && bf, g_mc.backoffTicks += mppt.inBackoff() && bf, g_mc.closedTicks += bf && !off;
    g_mc.srTicks += bf && !off && converter.syncRectEnabled_();
    if (bf && !off && converter.syncRectEnabled_() &&
        converter.getRectOnPwmCnt() > converter.getRectOnPwmMin() + converter.pwmMaxDriver() / 64)
        g_mc.srLsMax = std::max(g_mc.srLsMax, converter.getRectOnPwmCnt()),
        g_mc.srIoMin = std::min(g_mc.srIoMin, g_vconv.getIoutAvg());
    if (!off && converter.inDCM())
        g_mc.ipkPl = std::max(g_mc.ipkPl, (float) ((g_vconv.getVin() - g_vconv.getVout()) * converter.getCtrlOnPwmCnt() /
                                              converter.periodCounts() / (converter.realizedFreqHz() * g_vconv.getL())));
    g_mc.restartTicks += g_mc.tInject >= 0 && !off && !g_mc.done;
    g_mc.pinTicks += g_mc.injected && converter.manualRect_();
    if (g_mc.wrapN && g_mc.wrapN < 256) {
        g_mc.wrapN = std::max(g_mc.wrapN, 0) + 1, mcRevTick(mppt.mcBfZero.load());
        // inject 13: then 2^32 - 256 clamps at once: the count is back at the task's pin, which must stay dropped; 20 ticks
        // later one more, so the task (in its dwell) sees the change
        if (g_mc.wrapN == 256 && g_mc.inject == 13) converter.simSkipClamps(0xffffff00u), g_mc.wrapSkip = 1;
    } else if (g_mc.wrapSkip && ++g_mc.wrapSkip == 21) converter.simSkipClamps(1);
    const uint16_t ctrl = converter.getCtrlOnPwmCnt();
    const bool ramping = ctrl != g_mc.lastCtrl;
    g_mc.lastCtrl = ctrl;
    const float z = mppt.mcBfZero.load();
    if (!std::isfinite(z) || g_mc.injected) return;
    if (g_mc.tPub < 0) g_mc.tPub = tNow();
    const bool mid = bf && !off && tNow() - g_mc.tPub > 10;
    switch (g_mc.inject) {
        case 1:
        case 2:
        case 7:
            if (g_mc.inject != 1 && !(mid && ramping)) return;
            printf("== inject: shutdown at t=%.3f (D %u, BF %d)\n", tNow(), ctrl, (int) bf);
            mppt.shutdownDcdc("inject", g_mc.inject == 7 ? 0 : 5);
            g_mc.reqKept = std::isfinite(mppt.mcBfZero.load());
            g_mc.tInject = tNow();
            break;
        case 3:
            if (!mid) return;
            printf("== inject: disable + duty 0 at t=%.3f (D %u)\n", tNow(), ctrl);
            converter.disable();
            mppt.setManualTarget(0);
            break;
        case 4:
        case 6: {
            if (!mid || (g_mc.inject == 6 && !(converter.manualRect_() && tNow() - g_mc.tPub > 30))) return;
            mcRevTick(z);
            break;
        }
        case 5:
            if (!mid) return;
            printf("== inject: shutdown, late request, stray BF close at t=%.3f (D %u)\n", tNow(), ctrl);
            mppt.shutdownDcdc("inject", 5);
            mppt.mcBfZero.store(z);
            mppt.bflow.enable(true);
            break;
        case 8:
            if (!mid) return;
            printf("== inject: shutdown, stray BF close at t=%.3f (D %u)\n", tNow(), ctrl);
            mppt.shutdownDcdc("inject", 5);
            mppt.bflow.enable(true);
            g_mc.tInject = tNow();
            break;
        case 14:
            if (!mid || g_mc.dcmRows < 20) return;
            printf("== inject: shutdown after %d DCM rows at t=%.3f (D %u)\n", g_mc.dcmRows, tNow(), ctrl);
            mppt.shutdownDcdc("inject", 5);
            g_mc.tInject = tNow();
            break;
        default:
            return;
    }
    g_mc.injected = true;
}

// mc-flat*: the real `measure-coil` task takes over from MPPT at ~150 W in CCM with paranoia on (bf-daily-flat's
//   plant). All: the BF never closed with the converter off or in a backoff, the request cleared at the end, which
//   leaves manual PWM at duty 0 with the converter off; `mppt` resumes tracking.
//   mc-flat, -iofs-p/-n (+-0.5 A Iout offset at the take-over, or SIM_MC_IOFS=<A>): no protection trip, L within 3 %,
//     the reverse-current guard does not toggle the BF.
//   -trip-pub / -trip-ramp: a shutdown when the request is published / mid-ramp cancels it and ends the sweep.
//   -off: a disable (not a shutdown) mid-sweep with the duty target at 0: the RT opens the BF.
//   -trip-stray: a shutdown followed by a late request and a BF close from outside: the RT opens it in the backoff.
//   -latch-race: a shutdown on another thread, paused between its cancel and the BF opening while the task runs its
//     cleanup: the request ends idle, and `dc` and `selftest bflow` work afterwards.
//   -revtick: a tick whose fast samples reverse while the EWM still shows forward current: protect() opens the BF and
//     updateManual() must not close it again.
//   -trip0: a shutdown without backoff mid-ramp (as calibration does).
//   -trip-late: a shutdown after 20 DCM rows: the rows are still fitted and logged, but no L for coil.conf (nor after
//     any other shutdown or disable mid-sweep), refused as aborted.
//   -ring: flat's switch-node ring on (the others run without): the ring fit states its error, and the clean run's
//     uncorrected L goes to coil.conf, within 3 % of the plant.
//   -trip-close: a shutdown, then the BF closed from outside: the RT opens it while the request is cancelled.
//   -trip*: PWM stays off from the shutdown to the end of the task, which stops within 0.2 s.
//   -ls, -ls-trip-pub: `measure-coil ls`; the RT closes BF and sync rect.
//   -ls-revtick: the reverse-current tick during the LS sweep: the clamp drops the pinned LS, which stays at its minimum
//     at the end of the tick, and the sweep stops.
//   -ls-wrap: 256 reverse ticks in a row after an LS row (an 8-bit clamp count would wrap): no pin comes back.
//   -ls-wrap32: the same, then the count advanced to a 32-bit wrap: the pin stays dropped.
//   -ls-stale: a shutdown between the task's next LS pin and the RT tick after it: the task never writes the LS driver,
//     PWM stays off in the plant.
//   -ls-repin: the same tick right after an LS row is logged, before the task pins the next LS: no pin survives the
//     clamp and no further row is measured.
//   suffix -p0: reverse_current_paranoia=0.
//   -virt: Iout computed from Iin: refused before any request.
//   -ramp (SIM_MC_RAMP=1): entered from a `dc 0` ramp-down. Before pwmPerturb() counted the net decrease over the
//     filtered current's lag, that ramp kept the CCM rect window below D = M, the coil current reversed and
//     highD-bflowOpen tripped (field flat 2026-11-24).
//   All: no reverse plant output current under an LS window until the converter first turns off.
static int runMcBoostVirt(const std::string &name) {
    int f = 0;
    auto chk = [&](bool c, const char *w) {
        printf("== %s %s: %s\n", name.c_str(), c ? "ok" : "FAIL", w);
        f += !c;
    };
    const size_t trips0 = g_trips.size();
    g_mc = {};
    g_mc.tPub = -1;
    g_simDelayHook = simDelay, g_simRunTasks = true;
    const bool started = measureCoilStart(false, false, 0, 0);
    g_simDelayHook = nullptr, g_simRunTasks = false;
    chk(started && g_mc.done, "the task ran to its end");
    chk(g_mc.refused && !g_mc.dcmRows && !g_mc.persist, "refused without a physical Iin, no rows");
    chk(g_trips.size() == trips0 && converter.disabled(), "no trip, off");
    printf("== SUMMARY %s: %s (%d failures)\n", name.c_str(), f ? "FAILED" : "OK", f);
    return f != 0;
}

static int runMcFlat(const std::string &sc, const std::string &name) {
    int f = 0;
    auto chk = [&](bool c, const char *w) {
        printf("== %s %s: %s\n", name.c_str(), c ? "ok" : "FAIL", w);
        f += !c;
    };
    const bool ls = sc.rfind("mc-flat-ls", 0) == 0;
    g_mc = {};
    g_mc.tPub = -1;
    g_mc.inject = sc == "mc-flat-trip-pub" || sc == "mc-flat-ls-trip-pub" ? 1 : sc == "mc-flat-trip-ramp" ? 2
                  : sc == "mc-flat-off" ? 3 : sc == "mc-flat-revtick" ? 4 : sc == "mc-flat-trip-stray" ? 5
                  : sc == "mc-flat-ls-revtick" ? 6 : sc == "mc-flat-trip0" ? 7 : sc == "mc-flat-trip-close" ? 8
                  : sc == "mc-flat-ls-repin" ? 9 : sc == "mc-flat-latch-race" ? 10 : sc == "mc-flat-ls-wrap" ? 11
                  : sc == "mc-flat-ls-stale" ? 12 : sc == "mc-flat-ls-wrap32" ? 13 : sc == "mc-flat-trip-late" ? 14 : 0;
    settle(30);
    for (double dl = tNow() + 120; tNow() < dl && !(g_vconv.getVin() * g_vconv.pvCurrent(g_vconv.getVin()) > 140.f);)
        run(0.5, 0);
    const float v = g_vconv.getVin(), p0 = v * g_vconv.pvCurrent(v);
    printf("== %s: PV %.0f W, %s, %s, paranoia %d\n", name.c_str(), p0, converter.inDCM() ? "DCM" : "CCM", modeStr(),
           (int) mppt.limits.reverse_current_paranoia);
    // at 22 kHz flat's coil is still in DCM at full power
    const bool lowf = sc == "mc-flat-lowf" || sc == "mc-flat-f20";
    chk(p0 > 130.f && (lowf || !converter.inDCM()) && !converter.disabled(), lowf ? "MPPT at full power" : "MPPT at full power in CCM");
    const char *e = getenv("SIM_MC_IOFS");
    if (const float o = e ? (float) atof(e) : sc == "mc-flat-iofs-p" ? .5f : sc == "mc-flat-iofs-n" ? -.5f : 0) {
        g_iOfs = o;
        if (!g_simSenseHook) g_simSenseHook = ofsHook;
        printf("== %s: Iout sensor offset %+.2f A\n", name.c_str(), g_iOfs);
    }
    const size_t trips0 = g_trips.size();
    const uint32_t bfLowI0 = g_bfLowI;
    const double tEnter = tNow();
    g_ioMin = g_ioMin0 = 0, g_ioTrack = true;
    if (getenv("SIM_MC_RAMP")) { // the console's entry: `dc 0` ramps down, then measure-coil starts from there
        g_tickHook = ioMinTick;
        if (!simPsuWait(mppt.requestPsuManual(0, -1))) printf("  `dc 0` timed out\n");
        for (const double dl = tNow() + 20; tNow() < dl && !converter.disabled();) run(0.01, 0);
        printf("== %s: `dc 0` ramp-down %s after %.2f s\n", name.c_str(), converter.disabled() ? "off" : "still on",
               tNow() - tEnter);
    }
    g_tickHook = mcTick, g_simDelayHook = simDelay, g_simRunTasks = true, g_simLsCommitHook = mcLsCommitHook;
    const bool started = measureCoilStart(ls, false, 0, 0, 0, sc == "mc-flat-sync");
    g_tickHook = nullptr, g_simDelayHook = nullptr, g_simRunTasks = false, g_simLsCommitHook = nullptr;
    uint16_t plantHi = 0; // plant HS/LS counts with the converter off after the task
    for (int k = 0; k < 100; ++k) {
        run(0.01, 0);
        if (converter.disabled()) plantHi = std::max({plantHi, g_vconv.getPwm().pwmRect, g_vconv.getPwm().pwmCtrl});
    }
    int entryTrips = 0;
    for (size_t i = trips0; i < g_trips.size(); ++i) entryTrips += g_trips[i].t < tEnter + 2;
    for (size_t i = trips0; i < g_trips.size(); ++i) printf("==   t=%.3f [%s] %us\n", g_trips[i].t, g_trips[i].who.c_str(), g_trips[i].sec);
    printf("== %s: L %.2f uH vs plant %.2f uH, %d DCM pts, %.0f s; RT ticks with the BF closed: converter on %u (sync "
           "rect %u), off %u, in backoff %u; %u low-current BF openings; fsw %.0f Hz\n", name.c_str(), g_mc.L * 1e6f,
           g_vconv.getL() * 1e6f, g_mc.pts, tNow() - tEnter, g_mc.closedTicks, g_mc.srTicks, g_mc.offTicks,
           g_mc.backoffTicks, g_bfLowI - bfLowI0, converter.realizedFreqHz());
    chk(started && g_mc.done, "the task ran to its end");
    printf("== %s: until the first converter off: min plant Iout %.3f A with an LS window (HS %u, LS %u), %.3f A any\n",
           name.c_str(), g_ioMin, g_ioMinD, g_ioMinLs, g_ioMin0);
    chk(!entryTrips, "no protection trip at the take-over");
    chk(g_ioMin > -0.05f, "no reverse output current under an LS window at the take-over");
    chk(!g_mc.offTicks, "BF never closed with the converter off");
    chk(!g_mc.backoffTicks, "BF never closed in a backoff");
    chk(std::isnan(mppt.mcBfZero.load()), "request cleared at the end (idle)");
    chk(g_app.manualPwm() && converter.disabled() && !mppt.bflow.state() && mppt.manualTarget.load() == 0,
        "left in manual PWM at duty 0, converter off, BF open");
    if (g_mc.inject) {
        chk(g_mc.injected, "fault injected");
        const int i = g_mc.inject;
        chk(g_trips.size() - trips0 <= (i == 1 || i == 2 || i == 5 || i == 7 || i == 8 || i == 10 || i == 12 || i == 14),
            "the sweep stopped: no protection trip but the injected one");
        if (!ls && (i <= 3 || i == 5 || i == 7 || i == 8 || i == 14))
            chk(!g_mc.persist && (g_mc.L != g_mc.L || strstr(g_mc.why, "aborted")),
                "no L for coil.conf from a sweep a shutdown or disable ended, refused as aborted");
    }
    if (g_mc.inject == 14)
        chk(g_mc.pts >= coilfit::kMinFitPts && strstr(g_mc.why, "aborted"), "the aborted sweep still fitted its rows");
    printf("== %s: coil.conf %s%.2f uH%s%s\n", name.c_str(), g_mc.persist ? "" : "refused (", g_mc.Lp * 1e6f,
           g_mc.persist ? "" : "): ", g_mc.why);
    if (sc == "mc-flat-sync") {
        printf("== %s: sync LS window up to %u counts, min plant Iout under it %.3f A\n", name.c_str(), g_mc.srLsMax, g_mc.srIoMin);
        chk(g_mc.srTicks > 0 && g_mc.srLsMax > 0, "sync rect on and its LS window opened while the BF is closed");
        chk(g_mc.srIoMin > -0.05f, "no reverse output current under the sync LS window");
        chk(!mppt.mcSyncRect.load() && !converter.syncRectEnabled_(), "sync rect off after the run");
        chk(g_trips.size() == trips0, "no protection trip");
        chk(g_mc.persist && fabsf(g_mc.Lp / g_vconv.getL() - 1) < 0.03f, "uncorrected L for coil.conf within 3 %");
    } else if (!ls && mppt.limits.reverse_current_paranoia) chk(!g_mc.srTicks, "l0 without sync (paranoia on): no sync rect");
    if (sc == "mc-flat-ring") // the plant rings: the fit states its error, a clean run is written
        chk(g_mc.persist && fabsf(g_mc.Lp / g_vconv.getL() - 1) < 0.03f, "clean run: uncorrected L for coil.conf within 3 %");
    if (g_mc.inject == 1 || g_mc.inject == 2 || g_mc.inject == 7) chk(!g_mc.reqKept, "the shutdown cancelled the request");
    if (g_mc.inject == 4 || g_mc.inject == 6 || g_mc.inject == 9)
        chk(!g_mc.revBad, "BF stays open after the reverse-current tick");
    if (g_mc.inject == 9) {
        chk(!g_mc.lsBad, "LS clamped at the end of the tick, pin dropped");
        chk(!g_mc.pinTicks, "no LS pin honoured after the clamp");
        chk(!g_mc.lsCommitBad, "the task's stale pin left LS at its minimum");
        chk(!g_mc.rowsAfter, "no LS row measured after the clamp");
        chk(g_mc.lsStop, "the LS sweep stopped on the clamp");
    }
    if (g_mc.inject == 11 || g_mc.inject == 13) {
        printf("== %s: %d reverse ticks: pin honoured on %u ticks, %u rows after\n",
               name.c_str(), g_mc.wrapN, g_mc.pinTicks, g_mc.rowsAfter);
        chk(g_mc.wrapN == 256 && !g_mc.revBad && !g_mc.lsBad, "BF open, LS clamped at the end of every reverse tick");
        chk(!g_mc.pinTicks, "no LS pin honoured after the first clamp");
        chk(!g_mc.rowsAfter && g_mc.lsStop, "the LS sweep stopped on the clamp, no row after it");
    }
    if (g_mc.inject == 12) {
        printf("== %s: %u LS driver writes from the task, plant HS/LS up to %u with the converter off after it\n",
               name.c_str(), g_mc.taskLsWrites, plantHi);
        chk(!g_mc.taskLsWrites, "no LS driver write from the task");
        chk(!plantHi, "PWM off in the plant while the converter is off after the task");
    }
    if (g_mc.inject == 10) {
        chk(!g_raceThread.joinable() && g_raceStage.load() == 3, "the racing shutdown ran to its end");
        run(2, 0);
        chk(std::isnan(mppt.mcBfZero.load()), "request still idle after the racing shutdown");
        simPsuWait(mppt.requestPsuManual(600, -1));
        run(2, 0);
        chk(!converter.disabled() && mppt.manualTarget.load() == 600, "`dc 600` runs after the task");
        simPsuWait(mppt.requestPsuManual(0, -1, false, true));
        for (int k = 0; k < 40 && !converter.disabled(); ++k) run(.1, 0);
        const char *ref = bfTestRefusal();
        if (ref) printf("  selftest bflow refused: %s\n", ref);
        const bool st = !ref && bfTestStart();
        for (int k = 0; st && k < 600 && bfTestBusy(); ++k) run(.1, 0);
        const char vb = st ? bfTestVerdict(0) : '-', vc = st ? bfTestVerdict(1) : '-';
        printf("  selftest bflow: block %c, conduct %c\n", vb ? vb : '-', vc ? vc : '-');
        chk(st && !bfTestBusy() && vb == 'P' && vc == 'P', "`selftest bflow` passes after the task");
    }
    if (g_mc.inject == 6) {
        chk(!g_mc.lsBad, "LS stays clamped at the end of the tick, pin dropped");
        chk(g_mc.lsStop, "the LS sweep stopped on the clamp");
    }
    if (g_mc.tInject >= 0) {
        chk(!g_mc.restartTicks, "PWM stays off from the shutdown to the end of the task");
        chk(g_mc.tAbort >= g_mc.tInject && g_mc.tAbort - g_mc.tInject < .2, "the task stops within 0.2 s");
    }
    if (sc == "mc-flat-virt") chk(g_mc.refused && g_mc.tPub < 0 && !g_mc.closedTicks, "refused without a physical Iout");
    else if (!g_mc.inject) {
        chk(g_trips.size() == trips0, "no protection trip during the sweep");
        chk(g_bfLowI - bfLowI0 <= 4, "BF does not toggle (reverse-current guard against the closure)");
        chk(g_mc.closedTicks > 0, "the RT closed the BF");
        if (ls) {
            chk(g_mc.srTicks > 0, "the RT enabled sync rect with the BF closed");
            chk(g_mc.peakLs, "LS sweep found its peak");
        } else {
            chk(!g_mc.disturbed && fabsf(g_mc.L / g_vconv.getL() - 1) < 0.03f, "L within 3 % of the plant");
            chk(g_mc.pts >= 3, "the sweep found its DCM points");
            mcTonCheck(sc, g_vconv.getL(), chk);
            if (sc == "mc-flat-f20") {
                printf("== %s: plant Ipk up to %.2f A (rows %.2f A), limit %.1f A\n", sc.c_str(), g_mc.ipkPl, g_mc.ipk,
                       mppt.limits.Iout_max);
                chk(g_mc.ipkPl <= mppt.limits.Iout_max && g_mc.ipk <= mppt.limits.Iout_max, "peak coil current within the limit");
            }
        }
    }
    if (!simPsuWait(mppt.requestPsuOff())) printf("  `mppt` timed out\n");
    run(40, 5.0);
    chk(!converter.disabled() && g_app.opMode.load() == OpMode::Mppt, "MPPT running again after `mppt`");
    printf("== SUMMARY %s: %s (%d failures)\n", name.c_str(), f ? "FAILED" : "OK", f);
    return f != 0;
}

// dcd-*: duty decreases against pwmPerturb()'s decrease rule from MPPT in CCM, paranoia on, flat's (51 uH) or fry's
//   (76 uH) plant and sensor filters.
//   dcd-stop-*: manual ramp (pwmMax/512 per sample) to 30 and 60 counts below the zero-current duty Vout/Voc, then hold:
//     no reverse output current, no protection trip, the duty held. dcd-slow-*: the same steps 3 samples apart.
//   dcd-ccm-*: ~350 W deep CCM: 300 s of P&O, then a thermal derate that retreats the power limit from 110 % to 40 % of
//     the PV power over 120 s: the rule never drops the LS to its minimum, no trip.
// sync-off-race: console `sync off` in manual mode, flat's plant. Running: the LS drops to its minimum on the next RT
//   tick. Raced: the RT stops the converter at the console call's LS driver write, if it makes one: the stopped
//   converter's LS stays off (a stale console driver write would restart it on LEDC).
static int runSyncOffRace(const std::string &sc) {
    int f = 0;
    auto chk = [&](bool c, const char *w) {
        printf("== %s %s: %s\n", sc.c_str(), c ? "ok" : "FAIL", w);
        f += !c;
    };
    settle(30);
    // a few A: above the high-current-without-sync-rect trip's threshold the converter stops at `sync off`
    if (!simPsuWait(mppt.requestPsuManual(converter.getCtrlOnPwmCnt(), -1))) printf("  manual: RT transition timed out\n");
    for (int d = converter.getCtrlOnPwmCnt(); d > 100 && sensors.Iout->ewm.avg.get() > 3; d -= 4)
        mppt.setManualTarget((uint16_t) d), run(0.3, 0);
    const uint16_t lsMin = converter.getRectOnPwmMin();
    auto fadeIn = [&] {
        converter.requestSyncRect(true);
        run(3, 0);
        printf("== %s: D %u, LS %u (min %u), Iout %.2f A, %s\n", sc.c_str(), converter.getCtrlOnPwmCnt(),
               converter.getRectOnPwmCnt(), lsMin, g_vconv.getIoutAvg(), modeStr());
        return !converter.disabled() && converter.getRectOnPwmCnt() > lsMin + 8;
    };
    chk(fadeIn(), "running with the LS faded in");
    converter.requestSyncRect(false);
    run(0.01, 0);
    chk(!converter.disabled() && converter.getRectOnPwmCnt() <= lsMin && g_vconv.getPwm().pwmRect <= lsMin,
        "sync off: the LS at its minimum within 10 ms");
    chk(fadeIn(), "sync on again: the LS faded in");
    static bool stopped;
    stopped = false;
    g_simLsCommitHook = [] { if (!stopped) stopped = true, converter.disable(); };
    converter.requestSyncRect(false);
    g_simLsCommitHook = nullptr;
    if (!stopped) converter.disable(); // the RT's stop, after the call
    printf("== %s: stop %s the call; plant HS %u LS %u\n", sc.c_str(), stopped ? "inside" : "after",
           g_vconv.getPwm().pwmCtrl, g_vconv.getPwm().pwmRect);
    chk(!stopped, "the console call writes no LS driver (the stop above could land before such a write)");
    chk(converter.disabled() && !g_vconv.getPwm().pwmCtrl && !g_vconv.getPwm().pwmRect,
        "stopped during the call: both gates stay off");
    mppt.setManualTarget(0);
    printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
    return f != 0;
}

static int runDcd(const std::string &sc) {
    int f = 0;
    auto chk = [&](bool c, const char *w) {
        printf("== %s %s: %s\n", sc.c_str(), c ? "ok" : "FAIL", w);
        f += !c;
    };
    const bool ccm = sc.rfind("dcd-ccm", 0) == 0, slow = sc.rfind("dcd-slow", 0) == 0;
    auto pv = [] { const float v = g_vconv.getVin(); return v * g_vconv.pvCurrent(v); };
    auto atPower = [&](float pMin) {
        for (double dl = tNow() + 150; tNow() < dl && !(pv() > pMin && !converter.inDCM() && !mppt.isSweeping() &&
                                                        g_app.opMode.load() == OpMode::Mppt && !converter.disabled());)
            run(0.5, 0);
        run(5, 0);
        printf("== %s: PV %.0f W, Iout %.2f A, D %u, %s, %s\n", sc.c_str(), pv(), g_vconv.getIoutAvg(),
               converter.getCtrlOnPwmCnt(), converter.inDCM() ? "DCM" : "CCM", modeStr());
        chk(pv() > pMin && !converter.inDCM() && !converter.disabled(), "MPPT at power in CCM");
    };
    settle(30);
    g_tickHook = ioMinTick;
    if (!ccm) {
        for (int off: {30, 60}) {
            atPower(130);
            const uint16_t pwmMax = converter.pwmMaxDriver(), d0 = converter.getCtrlOnPwmCnt();
            const int dz = (int) std::lround(g_vconv.getVout() / g_vconv.getVoc() * pwmMax);
            const auto target = (uint16_t) (dz - off);
            const size_t trips0 = g_trips.size();
            const int ls0 = g_lsMinN;
            g_ioMin = g_ioMin0 = 0, g_ioTrack = true;
            const double t0 = tNow();
            if (slow) { // the same steps 3 samples apart: below the rule's rate (pwmMax/50 per filter lag)
                if (!simPsuWait(mppt.requestPsuManual(d0, -1))) printf("  manual: RT transition timed out\n");
                const double ts = 3.0 / atof(getenv("SIM_ADC_HZ"));
                for (int d = d0; d > target && !converter.disabled() && tNow() < t0 + 5;) {
                    d = std::max<int>(target, d - converter.pwmMaxDriver() / 512);
                    mppt.setManualTarget((uint16_t) d);
                    run(ts, 0);
                }
            } else if (!simPsuWait(mppt.requestPsuManual(target, -1))) printf("  manual: RT transition timed out\n");
            while (converter.getCtrlOnPwmCnt() != target && !converter.disabled() && tNow() < t0 + 5) run(0.001, 0);
            const double tRamp = tNow() - t0;
            run(5, 0);
            printf("== %s: D %u -> %u (zero-current duty %d %+d) in %.0f ms, LS to min %d x, min plant Iout %.3f A with an LS"
                   " window (HS %u, LS %u), %.3f A any, now Vin %.1f V Iout %.2f A %s, %zu trips\n", sc.c_str(), d0, target, dz,
                   -off, tRamp * 1e3, g_lsMinN - ls0, g_ioMin, g_ioMinD, g_ioMinLs, g_ioMin0, g_vconv.getVin(), g_vconv.getIoutAvg(), converter.inDCM() ? "DCM" : "CCM",
                   g_trips.size() - trips0);
            for (size_t i = trips0; i < g_trips.size(); ++i)
                printf("==   t=%.3f [%s] %us\n", g_trips[i].t, g_trips[i].who.c_str(), g_trips[i].sec);
            chk(g_trips.size() == trips0, off == 30 ? "-30: no protection trip" : "-60: no protection trip");
            chk(g_ioMin > -0.05f, off == 30 ? "-30: no reverse output current under an LS window"
                                            : "-60: no reverse output current under an LS window");
            chk(!converter.disabled() && converter.getCtrlOnPwmCnt() == target,
                off == 30 ? "-30: the duty held" : "-60: the duty held");
            g_ioTrack = false;
            if (!simPsuWait(mppt.requestPsuSweep())) printf("  MPPT restore timed out\n");
        }
    } else {
        atPower(250);
        const size_t trips0 = g_trips.size();
        const int ls0 = g_lsMinN;
        const float p0 = pv(), span = mppt.limits.Temp_max - mppt.limits.Temp_derate;
        auto tempFor = [&](float p) { return mppt.limits.Temp_max - span * p / mppt.limits.P_max; };
        g_simChipTemp = tempFor(1.3f * p0); // the chip sensor's EWMA (40 reads, 3 s) settles while P&O runs
        run(300, 0);
        const int lsA = g_lsMinN - ls0;
        const uint16_t dA = converter.getCtrlOnPwmCnt();
        for (int i = 0; i <= 1200; ++i) {
            g_simChipTemp = tempFor(p0 * (1.1f - 0.7f * (float) i / 1200));
            run(0.1, 0);
        }
        run(150, 0);
        const int lsB = g_lsMinN - ls0 - lsA;
        printf("== %s: P&O 300 s: LS to min %d x; limiter retreat %.0f -> %.0f W (chip %.1f -> %.1f C in 120 s), D %u -> %u,"
               " PV %.0f W, LS to min %d x; %zu trips\n", sc.c_str(), lsA, 1.1f * p0, 0.4f * p0, tempFor(1.1f * p0),
               tempFor(0.4f * p0), dA, converter.getCtrlOnPwmCnt(), pv(), lsB, g_trips.size() - trips0);
        chk(lsA == 0, "P&O never drops the LS to its minimum");
        chk(lsB == 0, "the limiter retreat never drops the LS to its minimum");
        chk(pv() < 0.55f * p0, "the limiter retreated");
        chk(g_trips.size() == trips0, "no protection trip");
        g_simChipTemp = 40;
    }
    g_tickHook = nullptr;
    printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
    return f != 0;
}

// dcd-hv-*: a duty cut at a high step-down ratio, Vin ~80 V (95 V Voc) into 26.8 V, from manual duty held in CCM
//   just above the CCM/DCM boundary (Iout < 1.6 x half the coil ripple), paranoia on, fry's or flat's plant and
//   filters. The cut goes 700 counts down (D ~0.34 -> ~0.17, below Vout/Voc), past the filtered current's lag:
//   dcd-hv-step-*: in one pwmPerturb() step (> pwmMax/50: the large-decrease rule)
//   dcd-hv-train-*: by the manual ramp, pwmMax/512 per sample (each step below pwmMax/50, the sum within the lag
//     crosses it: the cumulative rule)
//   Checks: the LS dropped to its minimum, no protection trip, the coil current at LS turn-off stays above -0.2 A
//   (~0.6 us of LS past the zero crossing; without the drop the CCM window pulls -0.5 .. -1.9 A), the cycle-mean
//   output current above -0.05 A, the LS back at its maximum within 2 s, the duty held.
static int runDcdHv(const std::string &sc) {
    int f = 0;
    auto chk = [&](bool c, const char *w) {
        printf("== %s %s: %s\n", sc.c_str(), c ? "ok" : "FAIL", w);
        f += !c;
    };
    const bool train = sc.rfind("dcd-hv-train", 0) == 0;
    settle(30);
    for (double dl = tNow() + 150; tNow() < dl && !(!converter.inDCM() && !mppt.isSweeping() &&
                                                    g_app.opMode.load() == OpMode::Mppt && !converter.disabled());)
        run(0.5, 0);
    run(5, 0);
    const uint16_t pwmMax = converter.pwmMaxDriver(), d0 = converter.getCtrlOnPwmCnt();
    const float vo = g_vconv.getVout(), vi = g_vconv.getVin(),
                iBnd = vo * (1 - vo / vi) / (2 * g_vconv.getL() * converter.realizedFreqHz());
    printf("== %s: Vin %.1f V, Vout %.2f V, Iout %.2f A (CCM boundary %.2f A), D %u, %s, %s\n", sc.c_str(), vi, vo,
           g_vconv.getIoutAvg(), iBnd, d0, converter.inDCM() ? "DCM" : "CCM", modeStr());
    if (!simPsuWait(mppt.requestPsuManual(d0, -1))) printf("  manual: RT transition timed out\n");
    for (double dl = tNow() + 3; tNow() < dl && converter.getRectOnPwmCnt() + 2 < converter.getRectOnPwmMax();) run(0.01, 0);
    run(0.5, 0);
    chk(!converter.inDCM() && !converter.disabled() && g_vconv.getIoutAvg() < 1.6f * iBnd &&
        converter.getRectOnPwmCnt() + 2 >= pwmMax - converter.getCtrlOnPwmCnt() - 1,
        "manual duty in CCM near the boundary, LS at the CCM window");
    const auto d1 = (uint16_t) (converter.getCtrlOnPwmCnt() - 700);
    const size_t trips0 = g_trips.size();
    const int ls0 = g_lsMinN;
    float ilMin, ioMin;
    g_vconv.takeIMin(ilMin, ioMin);
    const double t0 = tNow();
    mppt.setManualTarget(d1);
    if (!train) converter.pwmPerturb((int16_t) (d1 - converter.getCtrlOnPwmCnt()));
    double tFull = -1;
    while (tNow() < t0 + 5) {
        run(0.001, 0);
        if (tFull < 0 && converter.getCtrlOnPwmCnt() == d1 &&
            converter.getRectOnPwmCnt() + 2 >= converter.getRectOnPwmMax())
            tFull = tNow() - t0;
    }
    g_vconv.takeIMin(ilMin, ioMin);
    char tFullS[16] = "never";
    if (tFull >= 0) snprintf(tFullS, sizeof tFullS, "%.0f ms", tFull * 1e3);
    printf("== %s: D %u -> %u (%s; zero-current duty %d at Voc), LS to min %d x, back at its max after %s; coil current"
           " at LS off >= %.2f A, cycle-mean Iout >= %.3f A; now Vin %.1f V Iout %.2f A LS %u/%u %s, %zu trips\n", sc.c_str(),
           d0, d1, train ? "ramp" : "one step", (int) std::lround(vo / g_vconv.getVoc() * pwmMax), g_lsMinN - ls0,
           tFullS, ilMin, ioMin, g_vconv.getVin(), g_vconv.getIoutAvg(), converter.getRectOnPwmCnt(),
           converter.getRectOnPwmMax(), converter.inDCM() ? "DCM" : "CCM", g_trips.size() - trips0);
    for (size_t i = trips0; i < g_trips.size(); ++i)
        printf("==   t=%.3f [%s] %us\n", g_trips[i].t, g_trips[i].who.c_str(), g_trips[i].sec);
    chk(g_lsMinN > ls0, "the LS dropped to its minimum");
    chk(g_trips.size() == trips0, "no protection trip");
    chk(ilMin > -0.2f, "coil current at LS turn-off above -0.2 A");
    chk(ioMin > -0.05f, "no reverse output current");
    chk(tFull >= 0 && tFull < 2, "the LS back at its maximum within 2 s");
    chk(!converter.disabled() && converter.getCtrlOnPwmCnt() == d1, "the duty held");
    printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
    return f != 0;
}

static int runRingCoil(const std::string &name, bool weak) {
    Wx wx;
    const bool fry = !strcmp(g_ring->name, "fry");
    wx.voc = fry ? 78 : 70, wx.k = 0.86f, wx.vbat = fry ? 26.8f : 26.3f, wx.pClear = weak ? 40 : 150;
    wx.init();
    g_verbose = getenv("SIM_V") != nullptr;
    settle(45);
    const float Lt = g_vconv.getL();
    const char *tags[2] = {"old (10 steps, 3 s, median)", "new (48 steps, 1 s, ring fit)"};
    for (int m = 0; m < 2; ++m) {
        double secs = 0;
        const auto r = simMeasureL0(m ? 48 : 10, m ? 1000 : 3000, secs);
        if (!simPsuWait(converter.disabled() ? mppt.requestPsuOff() : mppt.requestPsuSweep()))
            printf("  measure: MPPT restore timed out\n");
        const float L = m ? r.L : r.Lmed;
        printf("== RING coil %s: L %.2f uH = %+.1f %% vs plant %.2f uH (%d DCM pts, %.0f s); fit: ring %.0f kHz"
               " (plant %.0f), ripple +-%.0f %%, %.1f periods, median of points %.2f uH (%+.1f %%)\n", tags[m], L * 1e6f,
               100 * (L / Lt - 1), Lt * 1e6f, r.n, secs, r.f * 1e-3f, g_vconv.getRingF() * 1e-3f, 100 * r.amp, r.periods,
               r.Lmed * 1e6f, 100 * (r.Lmed / Lt - 1));
        // does MPPT come back on its own?
        const double tr = tNow();
        double tOn = -1;
        while (tNow() - tr < 40) {
            run(0.05, 0);
            if (tOn < 0 && !converter.disabled()) tOn = tNow() - tr;
        }
        const float v = g_vconv.getVin();
        printf("== RING coil restore: converter %s (first on after %.1f s), %s, PV %.1f W\n",
               converter.disabled() ? "OFF" : "running", tOn, modeStr(), v * g_vconv.pvCurrent(v));
    }
    printf("== SUMMARY %s: see RING coil lines\n", name.c_str());
    return 0;
}

// ---- self-tests (vconv.conf bflow_model=1: battery-side BF, Vout/Iout sensed at the battery) ----
static int g_vinGlitch = 0;
static float glitchHook(uint8_t ch, float x) { if (ch == 0 && g_vinGlitch > 0) { --g_vinGlitch; return 1.f; } return x; }

static int selftestCheck(const std::string &sc, bool c, const char *what) {
    printf("== %s %s: %s\n", sc.c_str(), c ? "ok" : "FAIL", what);
    return !c;
}

// hs-short: HS shorted while MPPT runs, then stopped: latch (gates off, no clamp without hs_clamp), start block,
//   clear, re-latch, recovery.
// hs-short-clamp: hs_clamp=1 and a recent blocks pass, by day: gates off, the clamp pending.
// hs-short-unidir: hs_clamp=1 with a one-direction Iout sensor: ignored at boot, latches, the clamp never arms.
// hs-short-bfclosed: hs_clamp=1, BF stuck closed: at night battery current flows before the ramp, so it never starts.
// hs-night: hs_clamp=1, latched by day, then night: after 60 s below 9 V the LS ramps for 20 ms and is held; the
//   250 ms tick re-applies the hold; a BF stuck closed under it releases it (clamp unsafe, persisted).
// hs-night-abort: as hs-night, a disable() 5 ms into the ramp stops it with all gates off.
// hs-night-dsp: as hs-night with despike=8: the quiet night Vin steps to Voc in one sample, which the despike passes
//   to the EWM ahead of the median; the start must wait for the median (the Vin limiter's view), no no-MPP backoff.
// hs-cal: short present at boot, a 1 A panel (inside the 5 % zero bound): the boot zero must not hide it.
// hs-dawn: 0.5 A Iout offset, night then Voc rising through Vbat: no latch. hs-dawn-nozero: no night first, so it
//   latches (known limit), but never clamps.
// hs-volt: battery disconnected, HS shorted: Vout follows Vin above the OV limit at ~0 A, latched by voltage.
// hs-run: HS shorted while switching: another protection stops it, the idle check latches.
// hs-unplug: the panel shorted 3 times in 6 min, healthy HS: never latched, running. hs-glitch: 3 single 1 V Vin samples: no latch, running.
// hs-run-lsdead: the LS never turns on (no shoot-through).
// hs-run-nodecl: hs-run without bflow_bat: no idle check and no latch; Vin-Vout blocks the restart.
static int runHsShort(const std::string &sc) {
    int f = 0;
    auto chk = [&](bool c, const char *w) { f += selftestCheck(sc, c, w); };
    auto st = [] { return mppt.hsFaultState(); };
    auto runFor = [&](double sec, double *tLatch) {
        const double t0 = tNow();
        while (tNow() - t0 < sec) {
            run(0.01, 0);
            if (tLatch && *tLatch < 0 && st()) *tLatch = tNow() - t0;
        }
    };
    const bool clampConf = sc == "hs-short-clamp" || sc == "hs-short-bfclosed" || sc == "hs-dawn-nozero" || sc == "hs-short-unidir" ||
                           sc == "hs-volt-clamp" || sc.rfind("hs-night", 0) == 0;
    if (clampConf) mppt.bfRecent = true; // as after a passed `selftest bflow`
    chk(mppt.hsIdleCheck() == (sc.find("-nodecl") == std::string::npos), "idle check per board.conf");
    const bool unidir = sc == "hs-short-unidir";
    if (unidir) {
        chk(!mppt.batIBipolar() && g_clampIgnoredLog, "unidirectional sensor: hs_clamp ignored at boot");
        chk(!mppt.hsClampAllowed(true) && !mppt.hsClampAllowed(false), "clamp never allowed");
    }
    if (sc == "hs-short" || unidir || sc == "hs-short-clamp" || sc == "hs-short-bfclosed" || sc.rfind("hs-night", 0) == 0) {
        const bool night = sc.rfind("hs-night", 0) == 0;
        const float isc = g_vconv.getIsc(), voc = g_vconv.getVoc(), k = g_vconv.getPvK();
        if (clampConf) { // a night first: the clamp needs a learnt zero
            g_vconv.setPv(isc * .02f, .3f * g_vconv.getVbat(), k);
            runFor(5, nullptr);
            g_vconv.setPv(isc, voc, k);
            printf("== %s: zero %.3f A after the night\n", sc.c_str(), mppt.hsZero());
        }
        settle(20);
        chk(!converter.disabled() && !st(), "running, no fault");
        g_vconv.hsShort = true;
        if (sc == "hs-short-bfclosed") g_vconv.bfStuck = 2;
        printf("%9.4f >>> HS short%s, converter stopped\n", tNow(), g_vconv.bfStuck ? " + BF stuck closed" : "");
        stopAndBackoff(5);
        const uint16_t en0 = converter.enableCount();
        double tl = -1;
        runFor(8, &tl);
        traceLine("fault ");
        printf("== %s: latched (%c) after %.2f s, Iout zero %.3f A, plant Vin %.1f V, LS count %u/%u\n", sc.c_str(),
               mppt.hsFaultWhy() ?: '-', tl, mppt.hsZero(), g_vconv.getVin(), g_vconv.getPwm().pwmRect, g_vconv.getPwm().pwmMax);
        chk(tl > 0.5 && tl < 5, "latched 0.5 s off + 3 s hold after the stop");
        chk(converter.disabled() && converter.startInhibited(SynchronousConverter::InhibitHs), "start blocked");
        chk(!mppt.bflow.state(), "BF commanded off");
        // by day the clamp waits for the night (pending), gates off either way
        const uint8_t want = sc == "hs-short" || unidir ? MpptController::HsOff : MpptController::HsPending;
        chk(st() == want && !converter.lsClamped() && g_vconv.getPwm().pwmRect == 0 && g_vconv.getVin() > 20.f,
            want == MpptController::HsOff ? "gates off, no clamp" : "clamp pending: gates off, Vin up");
        if (unidir) {
            g_vconv.setPv(isc * .01f, 6.f, k);
            printf("%9.4f >>> night\n", tNow());
            bool ls = false;
            for (int n = 0; n < 9000; ++n) {
                run(0.01, 0);
                ls |= g_vconv.getPwm().pwmRect != 0 || st() == MpptController::HsRamp || st() == MpptController::HsClamped;
            }
            traceLine("night ");
            chk(!ls && st() == MpptController::HsOff && converter.enableCount() == en0, "90 s of night: no LS ramp or clamp");
        } else if (sc == "hs-short" || sc == "hs-short-clamp") {
            runFor(20, nullptr);
            chk(converter.enableCount() == en0 && st() == want, "no start, still latched after 20 s");
            mppt.hsClear();
            runFor(0.5, nullptr);
            chk(!st() && !converter.lsClamped() && converter.startInhibited(SynchronousConverter::InhibitHs),
                "cleared: clamp off, start still blocked");
            tl = -1;
            runFor(6, &tl);
            chk(st() == want, "re-latched, the short is still there");
            if (want == MpptController::HsPending) {
                mppt.bfRecent = false; // the blocks pass expires
                runFor(.5, nullptr);
                chk(st() == MpptController::HsOff && !converter.lsClamped(), "pending dropped to gates off when no longer armed");
            }
            g_vconv.hsShort = false;
            mppt.hsClear();
            printf("%9.4f >>> short removed, cleared\n", tNow());
            run(30, 5.0);
            chk(!st() && !converter.disabled(), "running again");
        } else if (sc == "hs-short-bfclosed") {
            // night: the plant's panel sinks at its 6 V Voc, so the battery discharges through the closed BF and the
            // shorted HS into it (a real dark panel would rather hold Vin at the battery: pending for good)
            g_vconv.setPv(isc * .01f, 6.f, k);
            printf("%9.4f >>> night\n", tNow());
            bool lsOn = false, ramp = false;
            for (int n = 0; n < 12000; ++n) {
                run(0.01, 0);
                lsOn |= g_vconv.getPwm().pwmRect != 0;
                ramp |= st() == MpptController::HsRamp || st() == MpptController::HsClamped;
            }
            traceLine("night ");
            chk(!lsOn && !ramp, "LS never on, no ramp");
            chk(st() == MpptController::HsOff && mppt.hsClampUnsafe.load() && simStoredUnsafe(),
                "battery current at the arming: gates off, clamp unsafe (persisted)");
            chk(converter.enableCount() == en0, "no start");
        } else {
            runFor(30, nullptr);
            chk(st() == MpptController::HsPending, "still pending by day");
            g_vconv.setPv(isc * .01f, 6.f, k);
            printf("%9.4f >>> night\n", tNow());
            double tLow = -1, tRamp = -1, tHold = -1;
            uint16_t ls0 = 0, lsPrev = 0;
            bool mono = true, hsLow = true, everHeld = false;
            int rampSteps = 0;
            // -ov*: an OV alert lands between hsShortRt and the alert clear (pend: by night before the ramp, ov: 5 ms into
            // the ramp, ovhold: in the hold); -race*: a core-0 disable() inside a ramp step's driver writes (race0: the
            // first pulse, race: 5 ms in)
            static bool s_raceArm, s_raceHit;
            static int s_lsAfterRace;
            static bool s_ovRace;
            s_ovRace = sc == "hs-night-ovrace";
            s_raceArm = sc == "hs-night-race0" || s_ovRace, s_raceHit = false, s_lsAfterRace = -1;
            g_simPwmStopHook = [](int) {
                if (!s_raceArm || mppt.hsFaultState() != MpptController::HsRamp) return;
                s_raceArm = false, s_raceHit = true;
                if (s_ovRace) { // the OV alert ISR inside the first pulse's writes
                    printf("%9.4f >>> OV alert ISR inside a ramp step\n", tNow());
                    g_hwOvTrip = true, converter.isrForceOff();
                    return;
                }
                printf("%9.4f >>> core 0 disable() inside a ramp step\n", tNow());
                converter.disable();
            };
            g_tickHook = [] {
                if (s_raceHit && s_lsAfterRace < 0) s_lsAfterRace = g_vconv.getPwm().pwmRect;
            };
            auto ovAlert = [] {
                printf("%9.4f >>> OV alert after hsShortRt (%u)\n", tNow(), mppt.hsFaultState());
                g_afterHsHook = [] { g_hwOvTrip = true, g_afterHsHook = nullptr; };
            };
            const bool stopLike = sc == "hs-night-abort" || sc == "hs-night-ov" || sc == "hs-night-ovpend" ||
                                  sc == "hs-night-race" || sc == "hs-night-race0";
            const double t0 = tNow();
            while (tNow() - t0 < 100 && st() != MpptController::HsClamped && st() != MpptController::HsOff) {
                run(0.0002, 0);
                const auto &pw = g_vconv.getPwm();
                if (tLow < 0 && sensors.Vin->ewm.avg.get() < 9.f) tLow = tNow();
                if (sc == "hs-night-ovpend" && tLow > 0 && tNow() - tLow > 30 && st() == MpptController::HsPending &&
                    !g_hwOvTrip && !g_afterHsHook && tRamp < 0)
                    ovAlert(), tRamp = 0;
                if (st() == MpptController::HsRamp) {
                    if (tRamp <= 0) tRamp = tNow(), ls0 = pw.pwmRect;
                    if (pw.pwmRect != lsPrev) ++rampSteps;
                    mono &= pw.pwmRect >= lsPrev;
                    hsLow &= pw.pwmCtrl == 0;
                    lsPrev = pw.pwmRect;
                    if (sc == "hs-night-abort" && tNow() - tRamp > .005) {
                        printf("%9.4f >>> a protection disables the converter mid-ramp\n", tNow());
                        mppt.shutdownDcdc("test", 0);
                        run(0.002, 0);
                        break;
                    }
                    if (sc == "hs-night-ov" && tNow() - tRamp > .005 && !g_afterHsHook && !g_hwOvTrip) ovAlert();
                    if (sc == "hs-night-race" && tNow() - tRamp > .005 && !s_raceHit) s_raceArm = true;
                }
                if (tHold < 0 && st() == MpptController::HsClamped) tHold = tNow();
            }
            everHeld = tHold >= 0;
            if (sc == "hs-night-ovhold" && st() == MpptController::HsClamped) {
                run(0.1, 0);
                ovAlert();
                bool reheld = false;
                for (int n = 0; n < 100; ++n) run(0.01, 0), reheld |= n > 1 && (converter.lsClamped() || g_vconv.getPwm().pwmRect);
                traceLine("ov ");
                chk(st() == MpptController::HsOff && !converter.lsClamped() && g_vconv.getPwm().pwmRect == 0 && !reheld,
                    "OV alert in the hold: released, all gates off, not re-applied");
                g_simPwmStopHook = nullptr, g_tickHook = nullptr, g_afterHsHook = nullptr;
                printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
                return f != 0;
            }
            if (sc == "hs-night-ovstall" && st() == MpptController::HsClamped) {
                run(0.1, 0);
                // the alert ISR forces the gates off; before any new sample a hold refresh decided earlier, then
                // the ADC stall watchdog's disable()
                printf("%9.4f >>> OV alert, a stale hold refresh, then an ADC stall's disable()\n", tNow());
                g_hwOvTrip = true, converter.isrForceOff();
                converter.clampLs(true);
                chk(converter.lsClamped() && g_vconv.getPwm().pwmRect == 0, "hold refresh after the alert: LS off, clamp kept");
                converter.disable();
                chk(g_vconv.getPwm().pwmRect == 0, "stall disable() keeps all gates off");
                run(1, 0);
                traceLine("ov ");
                chk(st() == MpptController::HsOff && !converter.lsClamped() && g_vconv.getPwm().pwmRect == 0,
                    "released on the next sample, not re-applied");
                g_simPwmStopHook = nullptr, g_tickHook = nullptr, g_afterHsHook = nullptr;
                printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
                return f != 0;
            }
            if (sc == "hs-night-ovmid" && st() == MpptController::HsClamped) {
                run(0.1, 0);
                // the alert ISR between disable()'s clamp read and its LS write
                static bool s_hit;
                s_hit = false;
                g_simPwmStopHook = [](int) {
                    if (s_hit) return;
                    s_hit = true, g_hwOvTrip = true, converter.isrForceOff();
                };
                printf("%9.4f >>> ADC stall's disable(), the OV alert ISR inside it\n", tNow());
                converter.disable();
                g_simPwmStopHook = nullptr;
                chk(s_hit && g_vconv.getPwm().pwmRect == 0, "the alert inside disable() wins: all gates off");
                run(1, 0);
                chk(st() == MpptController::HsOff && !converter.lsClamped() && g_vconv.getPwm().pwmRect == 0,
                    "released on the next sample, not re-applied");
                g_tickHook = nullptr, g_afterHsHook = nullptr;
                printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
                return f != 0;
            }
            if (sc == "hs-night-ovpend" || sc == "hs-night-race0" || sc == "hs-night-ovrace") {
                run(1, 0);
                traceLine("night ");
                printf("== %s: Vin<9 V at %.1f s, state %u, held %d, LS after the race %d\n", sc.c_str(), tLow - t0, st(),
                       (int) everHeld, s_lsAfterRace);
                if (sc == "hs-night-race0" || sc == "hs-night-ovrace")
                    chk(s_raceHit && s_lsAfterRace == 0, "the first pulse undone at once");
                chk(st() == MpptController::HsOff && !everHeld && !converter.lsClamped() && g_vconv.getPwm().pwmRect == 0,
                    sc == "hs-night-ovpend" ? "OV alert while pending: gates off, never clamped"
                    : sc == "hs-night-ovrace" ? "OV alert during the first pulse: gates off, never clamped"
                                              : "disable() during the first pulse: gates off, never clamped");
                g_simPwmStopHook = nullptr, g_tickHook = nullptr, g_afterHsHook = nullptr;
                printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
                return f != 0;
            }
            g_simPwmStopHook = nullptr, g_tickHook = nullptr, g_afterHsHook = nullptr;
            traceLine("night ");
            printf("== %s: Vin<9 V at %.1f s, ramp at %.3f s (%d steps, LS %u -> %u of %u), hold at %.3f s\n", sc.c_str(),
                   tLow - t0, tRamp - t0, rampSteps, ls0, lsPrev, g_vconv.getPwm().pwmMax, tHold - t0);
            chk(tLow > 0 && tRamp - tLow >= 60 && tRamp - tLow < 61, "ramp starts after 60 s below 9 V");
            chk(ls0 > 0 && ls0 < g_vconv.getPwm().pwmMax / 50, "ramp starts with a short LS pulse");
            chk(mono && hsLow, "LS width rises, HS held low");
            if (stopLike) {
                if (sc == "hs-night-race") chk(s_raceHit && s_lsAfterRace == 0, "the step after the disable undone at once");
                chk(st() == MpptController::HsOff && !everHeld && !converter.lsClamped() && g_vconv.getPwm().pwmRect == 0 &&
                    !mppt.hsClampUnsafe.load(), sc == "hs-night-ov" ? "ramp stopped by the OV alert: gates off"
                                                                    : "ramp stopped by the disable: gates off");
                runFor(5, nullptr);
                chk(st() == MpptController::HsOff && g_vconv.getPwm().pwmRect == 0, "stays off");
            } else {
                chk(tHold - tRamp >= .019 && tHold - tRamp < .03 && rampSteps >= 10, "hold after a 20 ms ramp");
                chk(st() == MpptController::HsClamped && converter.lsClamped() &&
                    g_vconv.getPwm().pwmRect == g_vconv.getPwm().pwmMax && g_vconv.getVin() < 1.f, "LS clamped, Vin collapsed");
                bool ramped = false;
                for (int n = 0; n < 300; ++n) {
                    run(0.01, 0);
                    if (n == 100) converter.disable(); // a force-off elsewhere: the 250 ms tick re-applies the hold
                    ramped |= st() != MpptController::HsClamped;
                }
                chk(!ramped && converter.lsClamped() && g_vconv.getPwm().pwmRect == g_vconv.getPwm().pwmMax,
                    "3 s: the hold is re-applied, no new ramp");
                g_vconv.bfStuck = 2;
                printf("%9.4f >>> BF stuck closed under the hold\n", tNow());
                runFor(2, nullptr);
                traceLine("bf ");
                chk(st() == MpptController::HsOff && !converter.lsClamped() && mppt.hsClampUnsafe.load(),
                    "clamp released on battery current, all gates off, clamp unsafe");
                chk(converter.enableCount() == en0, "no start");
                // reboot right after: the urgent write persisted the state, RAM does not survive
                chk(simStoredUnsafe(), "clamp-unsafe written at once");
                mppt.hsClampUnsafe = false;
                selftestLoad();
                mppt.bfRecent = true; // as if a pass were recent: only the unsafe flag may disarm the clamp
                printf("%9.4f >>> reboot (state reloaded)\n", tNow());
                chk(st() == MpptController::HsOff && mppt.hsFaultWhy() == 'P' && mppt.hsClampUnsafe.load() &&
                    !mppt.hsClampAllowed(true), "latch and clamp-unsafe restored, clamp not allowed");
            }
        }
    } else if (sc == "hs-cal") {
        runFor(15, nullptr);
        traceLine("boot ");
        printf("== %s: Iout zero taken %.3f A (calibrated %d), plant Iout %.2f A\n", sc.c_str(), sensors.Iout->calibrationAvg,
               (int) sensors.Iout->calibrationComplete, g_vconv.getIoutSense());
        chk(st() != 0, "latched");
        chk(converter.enableCount() == 0, "never started");
    } else if (sc == "hs-dawn" || sc == "hs-dawn-nozero") {
        g_simSenseHook = ofsHook;
        g_iOfs = .5f;
        const float isc = g_vconv.getIsc(), k = g_vconv.getPvK(), vb = g_vconv.getVbat();
        const bool night = sc == "hs-dawn";
        const float v0 = night ? .3f * vb : vb - .5f, v1 = 1.3f * vb;
        g_vconv.setPv(isc * .05f, v0, k);
        runFor(night ? 30 : 5, nullptr);
        printf("== %s: zero %.3f A after %s\n", sc.c_str(), mppt.hsZero(), night ? "night" : "5 s");
        double tl = -1;
        for (int i = 0; i <= 240; ++i) {
            const float x = std::min(1.f, i / 240.f);
            g_vconv.setPv(isc * (.05f + .3f * x), v0 + x * (v1 - v0), k);
            runFor(.5, &tl);
            if (i % 40 == 0) traceLine("dawn ");
        }
        printf("== %s: latched %s (after %.1f s)\n", sc.c_str(), st() ? "YES" : "no", tl);
        if (night) chk(!st() && !converter.disabled(), "no latch, running");
        else chk(st() == 2 && !converter.lsClamped(), "latched (known limit), no clamp without a learnt zero");
    } else if (sc == "hs-volt" || sc == "hs-volt-clamp") {
        const bool cl = sc == "hs-volt-clamp";
        settle(20);
        g_vconv.setBat(0, 1e9f);
        g_vconv.hsShort = true;
        printf("%9.4f >>> battery disconnected, HS short\n", tNow());
        stopAndBackoff(5);
        double tl = -1;
        runFor(70, &tl);
        traceLine("fault ");
        chk(tl > 60 && tl < 62, "voltage alone latches after 0.5 s off + 60 s");
        printf("== %s: latched (%c) after %.2f s, Vin %.1f Vout %.1f OV %.1f\n", sc.c_str(), mppt.hsFaultWhy() ?: '-', tl,
               sensors.Vin->ewm.avg.get(), sensors.Vout->ewm.avg.get(), mppt.computeOvThreshold());
        chk(st() == (cl ? MpptController::HsPending : MpptController::HsOff) && mppt.hsFaultWhy() == 'V' &&
            g_vconv.getPwm().pwmRect == 0, cl ? "latched by voltage, gates off, clamp pending" : "latched by voltage");
    } else if (sc == "hs-unplug") {
        // the panel shorted three times (connector pulled into a sinking source): Vout>2Vin each time, healthy HS
        settle(20);
        const float isc = g_vconv.getIsc(), voc = g_vconv.getVoc(), k = g_vconv.getPvK();
        const size_t t0 = g_trips.size();
        for (int n = 0; n < 3; ++n) {
            printf("%9.4f >>> panel unplugged at %.1f W\n", tNow(), sensors.Vout->ewm.avg.get() * sensors.Iout->ewm.avg.get());
            g_vconv.setPv(.001f, .5f, k);
            runFor(1, nullptr);
            g_vconv.setPv(isc, voc, k);
            runFor(120, nullptr);
        }
        printf("== %s trips:", sc.c_str());
        for (size_t q = t0; q < g_trips.size(); ++q) printf(" %s", g_trips[q].who.c_str());
        printf("\n== %s: hs fault %d why %c, start %s\n", sc.c_str(), st(), mppt.hsFaultWhy() ?: '-', mppt.startBlockReason() ?: "free");
        chk(!st(), "healthy HS not latched by 3 panel disconnects");
        chk(!converter.disabled(), "running");
    } else if (sc == "hs-glitch") {
        settle(20);
        g_simSenseHook = glitchHook;
        const size_t t0 = g_trips.size();
        for (int n = 0; n < 3; ++n) {
            printf("%9.4f >>> one Vin sample reads 1 V\n", tNow());
            g_vinGlitch = 1;
            runFor(120, nullptr);
        }
        printf("== %s trips:", sc.c_str());
        for (size_t q = t0; q < g_trips.size(); ++q) printf(" %s", g_trips[q].who.c_str());
        printf("\n== %s: hs fault %d why %c, start %s\n", sc.c_str(), st(), mppt.hsFaultWhy() ?: '-', mppt.startBlockReason() ?: "free");
        chk(!st() && !converter.disabled(), "healthy HS not latched by 3 single-sample Vin glitches, running");
    } else if (sc == "hs-run" || sc == "hs-run-nodecl" || sc == "hs-run-lsdead") {
        settle(20);
        const size_t t0 = g_trips.size();
        const uint16_t en0 = converter.enableCount();
        g_vconv.hsShort = sc == "hs-run-lsdead" ? 2 : 1;
        printf("%9.4f >>> HS short while switching\n", tNow());
        double tOff = -1, tl = -1;
        const double ts = tNow();
        while (tNow() - ts < (sc == "hs-run" ? 10 : 60)) {
            run(0.001, 0);
            if (tOff < 0 && converter.disabled()) tOff = tNow() - ts;
            if (tl < 0 && st()) tl = tNow() - ts;
        }
        traceLine("fault ");
        printf("== %s: off after %.1f ms, latched (%c) after %.2f s, %u starts since, trips:", sc.c_str(), tOff * 1e3,
               mppt.hsFaultWhy() ?: '-', tl, (unsigned) (converter.enableCount() - en0));
        for (size_t k = t0; k < g_trips.size(); ++k) printf(" %s", g_trips[k].who.c_str());
        printf("\n");
        chk(tOff >= 0 && tOff < .2, "stopped within 200 ms");
        // the plant dumps C_in into the battery at the short: an over-current or Vout>2Vin trip comes first
        chk(g_trips.size() > t0, "a protection trip");
        if (sc != "hs-run-nodecl") chk(st() == 2 && mppt.hsFaultWhy() == 'I' && converter.enableCount() == en0, "idle check latched, no restart");
        else chk(!st() && converter.enableCount() == en0 && !strcmp(mppt.startBlockReason() ?: "", "Vin-Vout"),
                 "no idle check: no latch, the shorted HS holds Vin at Vout, so no restart (Vin-Vout)");
    } else {
        printf("unknown scenario %s\n", sc.c_str());
        return 1;
    }
    printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
    return f != 0;
}

// bf-ok, bf-open (stuck open), bf-closed (stuck closed): `selftest bflow` against the plant's BF
// bf-nodecl: refused without board.conf bflow_bat=1
// bf-daily: the daily run starts by itself, passes and is not repeated; bf-daily-fail: BF stuck open, bf-fail
// bf-daily-flat: the daily run takes over from MPPT at ~160 W in CCM (flat 2026-11-21: stiff source, filt_len 20,
//   flat's plant); a duty ramp-down at full power tripped highD-bflowOpen there
//   latched, clear releases it
// bf-uni-ok/-open/-closed: Iout clips at 0 (one-direction amp): the toggle variant runs; -abort: the sun goes
//   mid-toggle (SIM_DROP s after engaging): aborted, reverse current through the on switch stopped within the floor's hold
//   (SIM_G: the PV current factor, Voc kept; SIM_VB: a battery voltage step instead)
// bf-uni-offdrop: BF stuck closed, the sun goes in the first off dwell: the RT y floor stops it, aborted
// bf-uni-cloud: the PV current to 30 % 0.2 s after engaging (a cloud): aborted, never FAIL
// bf-uni-dcm: a 0.5 A panel stays in DCM up to the duty cap: aborted before forced PWM, no reverse current
// bf-uni-slow: lv_i_filt_len=300: the toggle's dwell exceeds 1 s: refused
// bf-uni-soft-ok/-closed: a 1.6 A panel at 100 kHz: the current partly stays while off, Vin rises by Vf / D instead
// bf-uni-stale: no sample for 300 ms (SIM_MUTE s) from the first off command: no fresh reading in time, aborted
// bf-uni-soft-vstep: the Vout reading 0.6 V up (SIM_DV, a sense error, the plant unchanged) in the first off window
//   (from SIM_VAT s): the step in D Vin - Vout is gone, the current stays: aborted
// bf-nobat-ok/-closed: battery removed (divider load only): toggle variant judged on D Vin - Vout per duty bump
// bf-nobat-reconnect: a one-direction sensor, the pack (BMS) reconnects mid-toggle: RT stop, aborted
// bf-nobat-packsense: a pack is there but Vout reads 0 (open divider): the output does not follow, aborted
// bf-nobat-bms: Vout reads 0 but BMS cell data is fresh: refused
// bf-nobat-sawbat: the battery was seen (Vout > 9 V, converter off 2 min) before it went: refused until a reboot
// env: SIM_BFVF the body-diode drop, SIM_BFSTUCK 1/2 the switch stuck open/closed, SIM_UNIDIR a one-direction sensor
// bf-ok-dcm: a 0.5 A panel, bipolar sensor: blocks passes, conducts aborts in DCM at the duty cap
// bf-rec: NVS record decode: a version 2 record converts (tog 0, pass kept), version 3 reads, version 1 drops the pass
// bf-daily-uni: the daily run on a one-direction sensor: toggle pass, verified, clamp not armed
// bf-daily-then-closed: daily pass, then BF stuck closed: blocks FAIL revokes the pass, clamp disarmed
// bf-abort: the daily run loses its sun mid-test: aborted, retried after 30 min, no spin
// bf-flat-ccm: on request from MPPT at ~100 W on flat's plant (flat 2026-11-24): the live point holds CCM by the stay
//   ratio, the conducts ramp leaves DCM only past the live duty. -open: BF stuck open, FAIL after that climb;
//   -grow: the current reading grows 8 A/s during the climb, the RT stops at 5 A, aborted; -vinfall: the PV current to
//   15 % during the climb, aborted on the Vin headroom
static int runBfTest(const std::string &sc) {
    int f = 0;
    auto chk = [&](bool c, const char *w) { f += selftestCheck(sc, c, w); };
    if (sc == "bf-rec") {
        const uint32_t t = (uint32_t) time(nullptr) - 3600;
        uint8_t b[16] = {2, 0, 0, 0, 'P', 'P', 0xa5, 0x5a};
        memcpy(b + 8, &t, 4), memcpy(b + 12, &t, 4);
        simLoadBlob(b, 16);
        selftestLoad();
        chk(simRecTog() == 0 && bfPassAgeS() < 7200 && !mppt.bfFail.load(), "v2: tog 0, pass kept");
        selftestLf((uint32_t) (esp_timer_get_time() / 1000), false);
        chk(simStoredVer() == 3 && simStoredPass() == t, "v2: rewritten as v3");
        b[0] = 3, b[6] = 1;
        simLoadBlob(b, 16);
        selftestLoad();
        chk(simRecTog() == 1 && bfPassAgeS() < 7200, "v3: tog read");
        b[0] = 1, b[2] = 1;
        simLoadBlob(b, 16);
        selftestLoad();
        chk(mppt.bfFail.load() && bfPassAgeS() == UINT32_MAX && simRecTog() == 0, "v1: bf kept, pass dropped");
        mppt.bfFailSet(false);
        const bool bat0 = mppt.bfBat;
        mppt.bfBat = false; // board.conf bflow_bat=0: the test cannot run to clear a stored failure
        simLoadBlob(b, 16);
        selftestLoad();
        selftestLf((uint32_t) (esp_timer_get_time() / 1000), false);
        chk(!mppt.bfFail.load() && !converter.startInhibited(SynchronousConverter::InhibitBf) && !simStoredBf(),
            "bflow_bat=0: stored bf dropped, start free, dropped in the store");
        mppt.bfBat = bat0;
        printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
        return f != 0;
    }
    settle(30);
    // no battery since boot: nothing may have seen the pack yet (the firmware's LF tick would)
    const bool nb = sc.rfind("bf-nobat-", 0) == 0 && sc != "bf-nobat-sawbat";
    if (sc == "bf-nobat-sawbat") { // the pack holds Vout with the converter off
        simPsuWait(mppt.requestPsuManual(0, -1, true, true));
        run(125, 0);
    }
    const char *r = nb ? nullptr : bfTestRefusal();
    printf("== %s: refusal %s\n", sc.c_str(), r ? r : "none");
    if (sc == "bf-nodecl") {
        chk(r && strstr(r, "bflow_bat"), "refused without bflow_bat");
        chk(!bfTestStart(), "not armed");
        printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
        return f != 0;
    }
    auto trace = [] {
        if (getenv("SIM_V") && !converter.disabled())
            printf("%9.4f bf: HS %u LS %u/%u (plant %u/%u) bf %d I %.2f/%.2f Vin %.2f Vout %.2f dcm %d\n", tNow(),
                   converter.getCtrlOnPwmCnt(), converter.getRectOnPwmCnt(), converter.getRectOnPwmMax(),
                   g_vconv.getPwm().pwmRect, g_vconv.getPwm().pwmCtrl, (int) mppt.bflow.state(), sensors.Iout->med3.get(),
                   sensors.Iout->ewm.avg.get(), sensors.Vin->ewm.avg.get(), sensors.Vout->ewm.avg.get(), (int) converter.inDCM());
    };
    static float iMaxBlocks;
    iMaxBlocks = 0;
    auto watch = [] {
        if (mppt.bfTest.mode.load() & MpptController::BfBlocks)
            iMaxBlocks = std::max(iMaxBlocks, sensors.Iout->ewm.avg.get());
    };
    if (sc == "bf-daily-then-closed") {
        static uint32_t lfMs2;
        lfMs2 = 0;
        g_tickHook = [] {
            const uint32_t ms = (uint32_t) (esp_timer_get_time() / 1000);
            if (ms - lfMs2 >= 1000) lfMs2 = ms, selftestLf(ms, false);
        };
        run(200, 20);
        printf("== %s: first run verdicts %c %c recent %d\n", sc.c_str(), bfTestVerdict(0) ?: '-', bfTestVerdict(1) ?: '-',
               (int) mppt.bfRecent.load());
        chk(bfTestVerdict(0) == 'P' && bfTestVerdict(1) == 'P' && mppt.bfRecent.load() && mppt.hsClampAllowed(true),
            "daily pass: clamp armed");
        g_vconv.bfStuck = 2;
        printf("%9.4f >>> BF stuck closed; manual selftest bflow, the next 3 NVS writes fail\n", tNow());
        chk(simStoredPass() && !simStoredBf(), "pass persisted");
        simWriteFail = 3; // blocks F, selftestUrgent, runEnd
        g_tickHook = nullptr; // no selftestLf: only urgent writes
        chk(bfTestStart(), "armed");
        run(120, 20);
        chk(!simWriteFail && !simStoredBf() && simStoredPass(), "the urgent writes tried and failed");
        chk(mppt.bfFail.load() && !mppt.hsClampAllowed(true), "write failed: bf-fail and the disarmed clamp hold in RAM");
        g_tickHook = [] {
            const uint32_t ms = (uint32_t) (esp_timer_get_time() / 1000);
            if (ms - lfMs2 >= 1000) lfMs2 = ms, selftestLf(ms, false);
        };
        run(60, 20);
        chk(simStoredBf() && !simStoredPass(), "retried: bf-fail and the revoked pass persisted");
        printf("== %s: verdicts %c %c, bf-fail %d, recent %d, pass age %u s, clampAllowed(V) %d\n", sc.c_str(),
               bfTestVerdict(0) ?: '-', bfTestVerdict(1) ?: '-', (int) mppt.bfFail.load(), (int) mppt.bfRecent.load(),
               (unsigned) bfPassAgeS(), (int) mppt.hsClampAllowed(true));
        chk(bfTestVerdict(0) == 'F' && !bfTestVerdict(1), "blocks FAIL, conducts phase skipped");
        chk(!mppt.bfRecent.load() && bfPassAgeS() == UINT32_MAX, "a blocks FAIL revokes the verified state");
        mppt.bfRecent = true; // even a stale verified flag must not arm the clamp with bf-fail latched
        chk(!mppt.hsClampAllowed(true), "clamp not allowed");
        g_tickHook = nullptr;
        printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
        return f != 0;
    }
    if (sc.rfind("bf-daily", 0) == 0 || sc == "bf-abort") {
        static int runs;
        static uint32_t lfMs;
        runs = 0, lfMs = 0;
        g_tickHook = [] {
            const uint32_t ms = (uint32_t) (esp_timer_get_time() / 1000);
            const bool b = bfTestBusy();
            if (ms - lfMs >= 1000) lfMs = ms, selftestLf(ms, false);
            if (!b && bfTestBusy()) ++runs;
            if (mppt.bfTest.mode.load() & MpptController::BfBlocks)
                iMaxBlocks = std::max(iMaxBlocks, sensors.Iout->ewm.avg.get());
        };
        if (sc == "bf-abort") {
            const float isc = g_vconv.getIsc(), voc = g_vconv.getVoc();
            // drop the sun once the test has engaged
            while (tNow() < 400 && !(mppt.bfTest.mode.load() & MpptController::BfEngage)) run(0.01, 0);
            g_vconv.setPv(isc * .02f, .9f * g_vconv.getVbat(), g_vconv.getPvK());
            printf("%9.4f >>> sun gone mid-test\n", tNow());
            run(20, 0);
            printf("== %s: verdicts %c %c, runs %d\n", sc.c_str(), bfTestVerdict(0) ?: '-', bfTestVerdict(1) ?: '-', runs);
            chk(runs == 1 && !bfTestBusy() && !mppt.bfFail.load() && (bfTestVerdict(0) == 'A' || bfTestVerdict(1) == 'A'),
                "aborted once, no fail latch");
            g_vconv.setPv(isc, voc, g_vconv.getPvK());
            run(25 * 60, 300);
            chk(runs == 1, "no retry within 25 min");
            run(10 * 60, 300);
            chk(runs == 2, "retried after 30 min");
            chk(bfTestVerdict(0) == 'P' && bfTestVerdict(1) == 'P', "retry passed");
        } else {
            const size_t trips0 = g_trips.size();
            run(sc == "bf-daily" ? 200 : 150, 20);
            printf("== %s: runs %d, verdicts %c %c, bf-fail %d, recent %d, pass age %u s\n", sc.c_str(), runs,
                   bfTestVerdict(0) ?: '-', bfTestVerdict(1) ?: '-', (int) mppt.bfFail.load(), (int) mppt.bfRecent.load(),
                   (unsigned) bfPassAgeS());
            chk(runs == 1 && !bfTestBusy(), "one daily run");
            if (sc == "bf-daily-uni") {
                chk(bfTestVerdict(0) == 'P' && !bfTestVerdict(1) && bfPassAgeS() < 600 && !mppt.bfRecent.load(),
                    "toggle passed, verified, clamp not armed");
                chk(!converter.disabled() && g_app.opMode.load() == OpMode::Mppt, "MPPT running again");
                chk(g_trips.size() == trips0, "no protection trip");
                run(30 * 60, 300);
                chk(runs == 1, "not repeated within 30 min");
            } else if (sc == "bf-daily" || sc == "bf-daily-flat") {
                chk(bfTestVerdict(0) == 'P' && bfTestVerdict(1) == 'P' && mppt.bfRecent.load(), "passed, verified");
                chk(!converter.disabled() && g_app.opMode.load() == OpMode::Mppt, "MPPT running again");
                for (size_t i = trips0; i < g_trips.size(); ++i) printf("==   t=%.3f [%s] %us\n", g_trips[i].t, g_trips[i].who.c_str(), g_trips[i].sec);
                chk(g_trips.size() == trips0, "no protection trip");
                if (sc == "bf-daily") run(30 * 60, 300);
                chk(runs == 1, "not repeated within 30 min");
            } else {
                chk(bfTestVerdict(1) == 'F' && mppt.bfFail.load(), "conducts failed, bf-fail latched");
                const uint16_t en = converter.enableCount();
                run(60, 20);
                chk(converter.disabled() && converter.enableCount() == en &&
                    !strcmp(mppt.startBlockReason() ?: "", "bf-fail"), "start blocked: bf-fail");
                selftestClearBf();
                g_vconv.bfStuck = 0;
                run(30, 10);
                chk(!converter.disabled(), "running after clear");
            }
        }
        g_tickHook = nullptr;
        printf("== %s: blocks phase peak ewm I %.2f A\n", sc.c_str(), iMaxBlocks);
        printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
        return f != 0;
    }
    if (sc.rfind("bf-flat-ccm", 0) == 0) {
        const bool open = sc == "bf-flat-ccm-open", grow = sc == "bf-flat-ccm-grow", vinFall = sc == "bf-flat-ccm-vinfall";
        run(60, 20);
        static uint16_t dLive, dMax;
        static float iSenseMax, iPlantMax, vinMin;
        static bool fell;
        dLive = converter.getCtrlOnPwmCnt(), dMax = 0, iSenseMax = iPlantMax = 0, vinMin = INFINITY, fell = false;
        printf("== %s: live D %u Vin %.2f Vout %.2f Iout %.2f %s\n", sc.c_str(), dLive, sensors.Vin->ewm.avg.get(),
               sensors.Vout->ewm.avg.get(), sensors.Iout->ewm.avg.get(), converter.inDCM() ? "DCM" : "CCM");
        chk(!converter.inDCM() && g_app.opMode.load() == OpMode::Mppt, "live point in CCM");
        g_iOfs = 0;
        if (grow) g_simSenseHook = ofsHook;
        g_tickHook = [] {
            const uint8_t m = mppt.bfTest.mode.load();
            if (!(m & MpptController::BfConducts) || converter.disabled()) return;
            dMax = std::max(dMax, converter.getCtrlOnPwmCnt());
            iSenseMax = std::max(iSenseMax, sensors.Iout->med3.get());
            iPlantMax = std::max(iPlantMax, g_vconv.getIoutSense());
            vinMin = std::min(vinMin, g_vconv.getVin());
        };
        const float isc = g_vconv.getIsc(), voc = g_vconv.getVoc();
        chk(bfTestStart(), "armed");
        const double t0 = tNow();
        double tOver = -1;
        while (bfTestBusy() && tNow() - t0 < 180) {
            run(0.01, 0);
            const bool over = (mppt.bfTest.mode.load() & MpptController::BfConducts) && converter.getCtrlOnPwmCnt() > dLive;
            if (over && tOver < 0) tOver = tNow(), printf("%9.4f >>> conducts search above the live duty %u\n", tNow(), dLive);
            if (grow && tOver >= 0 && !converter.disabled()) g_iOfs += .01f * 8.f; // 8 A/s
            if (vinFall && tOver >= 0 && !fell) fell = true, g_vconv.setPv(isc * .15f, voc, g_vconv.getPvK());
            if (getenv("SIM_V") && (mppt.bfTest.mode.load() & MpptController::BfConducts) && !converter.disabled())
                printf("%9.4f bf: HS %u I %.2f/%.2f Vin %.2f Vout %.2f dcm %d\n", tNow(), converter.getCtrlOnPwmCnt(),
                       sensors.Iout->med3.get(), sensors.Iout->ewm.avg.get(), sensors.Vin->ewm.avg.get(),
                       sensors.Vout->ewm.avg.get(), (int) converter.inDCM());
        }
        g_tickHook = nullptr;
        if (grow) g_simSenseHook = nullptr, g_iOfs = 0;
        if (vinFall) g_vconv.setPv(isc, voc, g_vconv.getPvK());
        run(1.1, 0);
        printf("== %s: done after %.1f s, verdicts %c %c, conducts max D %u (live %u, +%.1f %%), sensed I max %.2f A, plant I max "
               "%.2f A, plant Vin min %.2f V, trips %zu\n", sc.c_str(), tNow() - t0, bfTestVerdict(0) ?: '-',
               bfTestVerdict(1) ?: '-', dMax, dLive, 100.f * ((float) dMax / dLive - 1.f), iSenseMax, iPlantMax, vinMin,
               g_trips.size());
        chk(!bfTestBusy() && !mppt.bfTest.mode.load() && !mppt.bflow.lockOff.load(), "finished, RT state released");
        chk(bfTestVerdict(0) == 'P', "blocks PASS");
        const char want1 = open ? 'F' : grow || vinFall ? 'A' : 'P';
        chk(bfTestVerdict(1) == want1, open ? "conducts FAIL" : want1 == 'A' ? "conducts aborted" : "conducts PASS");
        chk(iPlantMax < 5.5f, "plant forward current below the 6 A trip with margin");
        if (grow) chk(mppt.bfTest.why == 5 && iSenseMax < 5.6f, "the RT stopped the search at the 5 A envelope");
        run(20, 5.0);
        chk(mppt.bfFail.load() == open, open ? "bf-fail latched" : "no bf-fail");
        chk(g_app.opMode.load() == OpMode::Mppt && converter.disabled() == open,
            open ? "MPPT restored, start blocked" : "MPPT restored and running");
        printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
        return f != 0;
    }
    if (sc == "bf-abort-cmd") { // `selftest abort` while the blocks phase is engaged
        chk(bfTestStart(), "armed");
        double t0 = tNow();
        while (tNow() - t0 < 60 && !(mppt.bfTest.mode.load() & MpptController::BfEngage)) run(0.01, 0);
        chk(mppt.bfTest.mode.load() & MpptController::BfEngage, "engaged");
        bfTestAbort();
        printf("%9.4f >>> selftest abort\n", tNow());
        t0 = tNow();
        while (bfTestBusy() && tNow() - t0 < 10) run(0.01, 0);
        printf("== %s: stopped after %.2f s, verdicts %c %c\n", sc.c_str(), tNow() - t0, bfTestVerdict(0) ?: '-',
               bfTestVerdict(1) ?: '-');
        chk(!bfTestBusy() && tNow() - t0 < 5, "stopped within 5 s");
        chk(bfTestVerdict(0) == 'A' && !bfTestVerdict(1) && !mppt.bfFail.load(), "aborted, no verdict, no latch");
        chk(!mppt.bfTest.mode.load() && !mppt.bflow.lockOff.load(), "RT state released");
        g_tickHook = nullptr;
        run(20, 5.0);
        chk(g_app.opMode.load() == OpMode::Mppt && !converter.disabled(), "MPPT restored and running");
        printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
        return f != 0;
    }
    if (sc == "bf-uni-slow") {
        chk(r && strstr(r, "too slow") && !bfTestStart(), "refused: filters too slow");
        printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
        return f != 0;
    }
    if (sc.rfind("bf-uni-", 0) == 0 || sc.rfind("bf-nobat-", 0) == 0) {
        const bool noBat = sc[3] == 'n', ok = sc.size() > 3 && !sc.compare(sc.size() - 3, 3, "-ok"),
                   offDrop = sc == "bf-uni-offdrop", sunDrop = sc == "bf-uni-abort" || sc == "bf-uni-cloud" || offDrop, reconnect = sc == "bf-nobat-reconnect",
                   packSense = sc == "bf-nobat-packsense", stale = sc == "bf-uni-stale", vstep = sc == "bf-uni-soft-vstep",
                   aborts = sunDrop || reconnect || packSense || sc == "bf-uni-dcm" || stale || vstep,
                   uni = !noBat || reconnect || getenv("SIM_UNIDIR");
        chk(mppt.batIBipolar() == !uni, uni ? "sensor unidirectional" : "sensor bipolar");
        static float (*prevHook)(uint8_t, float);
        prevHook = g_simSenseHook;
        if (packSense) { // the pack stays, the Vout divider is open
            chk(simPsuWait(mppt.requestPsuManual(0, -1, true, true)), "stopped");
            g_simSenseHook = [](uint8_t ch, float x) { return ch == 1 ? 0.f : prevHook ? prevHook(ch, x) : x; };
            run(3, 0);
            r = bfTestRefusal();
            printf("== %s: pack %.1f V, Vout reads %.2f V, refusal %s\n", sc.c_str(), g_vconv.getVbat(),
                   sensors.Vout->ewm.avg.get(), r ? r : "none");
        } else if (noBat) { // battery off, both output nodes bled down by the divider
            chk(simPsuWait(mppt.requestPsuManual(0, -1, true, true)), "stopped");
            g_vconv.bfVf = .5f; // body diode at the divider's 0.2 mA
            g_vconv.setBat(0.f, 94e3f);
            run(1, 0);
            g_vconv.setVout(0.f);
            run(3, 0);
            r = bfTestRefusal();
            printf("== %s: no battery, Vout %.2f V, refusal %s\n", sc.c_str(), sensors.Vout->ewm.avg.get(), r ? r : "none");
            if (sc == "bf-nobat-sawbat") {
                printf("== %s: battery seen before it went, refusal %s\n", sc.c_str(), r ? r : "none");
                chk(r && strstr(r, "seen since boot") && !bfTestStart(), "refused: a battery was seen this boot");
                printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
                return f != 0;
            }
            if (sc == "bf-nobat-bms") {
                mppt.charger.batSt.setVcellHigh(3.3f);
                r = bfTestRefusal();
                printf("== %s: BMS data fresh, refusal %s\n", sc.c_str(), r ? r : "none");
                chk(r && strstr(r, "BMS") && !bfTestStart(), "refused: BMS data fresh");
                printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
                return f != 0;
            }
        }
        static float iRevBfOn, vOutMax;
        static double revT0, revS; // reverse current with the switch on: first time, total time
        iRevBfOn = 0, vOutMax = 0, revT0 = -1, revS = 0;
        // the first off window: 1 no samples from the command on, 2 a Vout reading offset after vAt, switch off
        static int dist, offs;
        static bool wasOff;
        static float dVb, vOfs, muteS, vAt;
        static double muteT;
        dist = stale ? 1 : vstep ? 2 : 0, offs = 0, wasOff = false, muteT = 0;
        dVb = getenv("SIM_DV") ? (float) atof(getenv("SIM_DV")) : .6f, vOfs = 0;
        vAt = getenv("SIM_VAT") ? (float) atof(getenv("SIM_VAT")) : 0.f;
        muteS = getenv("SIM_MUTE") ? (float) atof(getenv("SIM_MUTE")) : .3f;
        if (vstep) g_simSenseHook = [](uint8_t ch, float x) { return (prevHook ? prevHook(ch, x) : x) + (ch == 1) * vOfs; };
        g_tickHook = [] {
            static double tPrev = 0;
            const double t = tNow();
            if (dist) {
                const uint8_t m = mppt.bfTest.mode.load();
                const bool eng = (m & MpptController::BfToggle) && (m & MpptController::BfEngage),
                           off = eng && (dist == 1 ? !(m & MpptController::BfOn) : !mppt.bflow.state());
                if (off != wasOff) {
                    if (off && !offs++) muteT = t, g_simAdcMute = dist == 1;
                    if (!off && vOfs != 0) vOfs = 0, printf("%9.4f >>> Vout reading back\n", t);
                    wasOff = off;
                }
                if (dist == 2 && off && offs == 1 && t - muteT >= vAt && vOfs == 0)
                    vOfs = dVb, printf("%9.4f >>> Vout reading %+.2f V\n", t, dVb);
                if (g_simAdcMute && t - muteT >= muteS) g_simAdcMute = false, printf("%9.4f >>> ADC unmute\n", t);
            }
            if (mppt.bfTest.mode.load() && g_vconv.bfConducts()) {
                iRevBfOn = std::min(iRevBfOn, g_vconv.getIoutSense());
                if (g_vconv.getIoutSense() < -.5f) revS += t - tPrev, revT0 = revT0 < 0 ? t : revT0;
                if (getenv("SIM_REV") && g_vconv.getIoutSense() < -.5f)
                    printf("%9.5f rev I %.2f Vs %.2f D %.4f Vin %.2f med3 Vin %.2f Vout %.2f I %.2f dis %d mode %u\n", t,
                           g_vconv.getIoutSense(), g_vconv.getVoutSense(), converter.dutyCtrlEff(), g_vconv.getVin(),
                           sensors.Vin->med3.get(), sensors.Vout->med3.get(), sensors.Iout->med3.get(),
                           (int) converter.disabled(), (unsigned) mppt.bfTest.mode.load());
            }
            tPrev = t;
            vOutMax = std::max(vOutMax, g_vconv.getVout());
        };
        if (getenv("SIM_BFVF")) g_vconv.bfVf = (float) atof(getenv("SIM_BFVF"));
        chk(bfTestStart(), "armed");
        const double t0 = tNow();
        const float isc = g_vconv.getIsc(), voc = g_vconv.getVoc();
        const float vb = g_vconv.getVbat(), rb = g_vconv.getRbat();
        if (sunDrop) { // the sun goes while the switch is toggled
            while (tNow() - t0 < 60 && !(mppt.bfTest.mode.load() & MpptController::BfEngage)) run(0.01, 0);
            const bool cloud = sc == "bf-uni-cloud";
            if (offDrop) // the first off dwell
                while (tNow() - t0 < 60 && (mppt.bfTest.mode.load() & MpptController::BfOn)) run(0.001, 0);
            run(getenv("SIM_DROP") ? atof(getenv("SIM_DROP")) : offDrop ? .02 : cloud ? .2 : .25, 0);
            const char *g = getenv("SIM_G");
            if (getenv("SIM_VB")) g_vconv.setBat(vb + (float) atof(getenv("SIM_VB")), rb);
            else if (g || cloud) g_vconv.setPv(isc * (g ? (float) atof(g) : .3f), voc, g_vconv.getPvK());
            else g_vconv.setPv(isc * .02f, .9f * g_vconv.getVbat(), g_vconv.getPvK());
            printf("%9.4f >>> source change mid-test\n", tNow());
        }
        if (reconnect) { // the pack comes back while the switch is toggled
            while (tNow() - t0 < 60 && bfTestBusy() && !(mppt.bfTest.mode.load() & MpptController::BfOn)) run(0.01, 0);
            run(.3, 0);
            g_vconv.setBat(27.f, .05f);
            printf("%9.4f >>> pack reconnected, Vout %.2f V\n", tNow(), g_vconv.getVout());
        }
        while (bfTestBusy() && tNow() - t0 < 180) {
            run(0.05, 0);
            trace();
        }
        if (sunDrop) g_vconv.setPv(isc, voc, g_vconv.getPvK()), g_vconv.setBat(vb, rb);
        g_tickHook = nullptr, g_simAdcMute = false;
        g_simSenseHook = prevHook;
        run(1.1, 0); // past the UART rate limit
        bfTestPrint();
        printf("== %s: done after %.1f s, verdicts %c %c, trips %zu, plant I min with the BF on %.3f A, Vout max %.2f V\n",
               sc.c_str(), tNow() - t0, bfTestVerdict(0) ?: '-', bfTestVerdict(1) ?: '-', g_trips.size(), iRevBfOn, vOutMax);
        chk(!bfTestBusy(), "finished");
        chk(bfTestVerdict(0) == (aborts ? 'A' : ok ? 'P' : 'F') && !bfTestVerdict(1),
            aborts ? "toggle aborted" : ok ? "toggle PASS" : "toggle FAIL");
        chk(!mppt.bfTest.mode.load() && !mppt.bflow.lockOff.load(), "RT state released");
        printf("== %s: reverse current below -0.5 A with the switch on for %.1f ms (from %.4f)\n", sc.c_str(), revS * 1e3, revT0);
        // a sun loss within one sample reverses at once; the floor must stop it within its hold
        chk(sunDrop || reconnect ? revS < .03 : iRevBfOn > -.3f, "no reverse current through the switch while on");
        const bool good = ok || aborts;
        chk(mppt.bfFail.load() == !good && simStoredBf() == !good, good ? "no bf-fail" : "bf-fail latched and persisted");
        selftestLf((uint32_t) (esp_timer_get_time() / 1000), false);
        chk(ok == (bfPassAgeS() != UINT32_MAX) && !mppt.bfRecent.load(), ok ? "verified, clamp not armed" : "no pass");
        if (!noBat) {
            run(20, 5.0);
            chk(g_app.opMode.load() == OpMode::Mppt && converter.disabled() != good,
                ok ? "MPPT restored and running" : "MPPT restored, start blocked");
        } else chk(g_app.opMode.load() == OpMode::Manual && converter.disabled(), "manual 0 restored");
        printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
        return f != 0;
    }
    chk(bfTestStart(), "armed");
    static auto s_trace = trace;
    static auto s_watch = watch;
    g_tickHook = [] { s_watch(); };
    const double t0 = tNow();
    while (bfTestBusy() && tNow() - t0 < 180) {
        run(0.05, 0);
        s_trace();
    }
    g_tickHook = nullptr;
    printf("== %s: done after %.1f s, verdicts %c %c, trips %zu, blocks phase peak ewm I %.2f A\n", sc.c_str(),
           tNow() - t0, bfTestVerdict(0) ?: '-', bfTestVerdict(1) ?: '-', g_trips.size(), iMaxBlocks);
    // a blocks FAIL skips the conducts phase
    const char want0 = sc == "bf-closed" ? 'F' : 'P',
               want1 = sc == "bf-open" ? 'F' : sc == "bf-closed" ? 0 : sc == "bf-ok-dcm" ? 'A' : 'P';
    chk(!bfTestBusy(), "finished");
    chk(bfTestVerdict(0) == want0, "blocks verdict");
    chk(bfTestVerdict(1) == want1, "conducts verdict");
    chk(!mppt.bfTest.mode.load() && !mppt.bflow.lockOff.load(), "RT state released");
    chk(iMaxBlocks < 5.f, "blocks phase stays clear of the 6 A highI-bflowOpen trip");
    run(20, 5.0);
    const bool ok = sc == "bf-ok" || sc == "bf-ok-dcm";
    chk(mppt.bfFail.load() == !ok, ok ? "no bf-fail" : "bf-fail latched");
    chk(g_app.opMode.load() == OpMode::Mppt && converter.disabled() != ok, ok ? "MPPT restored and running" : "MPPT restored, start blocked");
    printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
    return f != 0;
}

// vout_max=auto: no switching while the pack is unknown; a 26 V pack is detected as 8 cells (cv_eoc 3.6: 28.8 V)
// pack swap while powered: 8 cells charging, pack removed (divider load) at 40 s, a 13.2 V 4-cell pack at 80 s.
// bat-auto-swap: the band exit clears the 8-cell count, no switching until 4 cells are detected, then the
// output never exceeds 4 x 3.6 V x 1.03; bat-swap-explicit (vout_max=29): the count is never touched
static int runBatSwap(const std::string &sc) {
    const bool autoMode = sc == "bat-auto-swap";
    static bool cleared, onCleared;
    static float voutMax4;
    cleared = onCleared = false, voutMax4 = 0;
    g_tickHook = [] {
        if (mppt.charger.params.vbatAuto && !mppt.charger.params.haveVbatMax()) cleared = true;
        if (cleared && !mppt.charger.params.haveVbatMax() && !converter.disabled()) onCleared = true;
        if (mppt.charger.params.n_cells == 4) voutMax4 = std::max(voutMax4, g_vconv.getVout());
    };
    g_vconv.setBat(26.f, 0.05f);
    run(40, 10.0);
    const auto &p = mppt.charger.params;
    int f = 0;
    auto chk = [&](bool ok, const char *what) { printf("== %s %s\n", ok ? "PASS" : "FAIL", what); f += !ok; };
    chk(p.n_cells == 8 && !converter.disabled(), "8 cells, charging");
    cleared = false;
    g_vconv.setBat(0.f, 94e3f);
    printf("%9.4f >>> pack removed\n", tNow());
    run(40, 5.0);
    g_vconv.setBat(13.2f, 0.05f);
    printf("%9.4f >>> 4-cell pack 13.2 V\n", tNow());
    run(60, 5.0);
    if (autoMode) {
        chk(cleared, "8-cell count cleared after the removal");
        chk(!onCleared, "no switching while cleared");
        chk(p.n_cells == 4 && fabsf(p.Vbat_max - 14.4f) < 1e-3f, "re-detected as 4 cells (14.4 V)");
        chk(voutMax4 > 0 && voutMax4 < 4 * 3.6f * 1.03f, "4-cell pack never above 14.83 V");
        printf("== 4-cell plant Vout max %.2f V\n", voutMax4);
    } else {
        chk(!p.vbatAuto && p.n_cells == 8 && p.Vbat_max == 29.f && !cleared, "explicit vout_max untouched");
    }
    traceLine("final ");
    printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
    return f != 0;
}

// persistent Vout-OV: a configured vout_max stays; with vout_max=auto the pack is cleared and Vbat_max only comes
// from the pack detection (never from the old calibration average), and the pack back at 26 V is detected again.
// bat-auto-ov-vset: a `vset` on the 8-cell pack, then a 4-cell pack: its persistent OV (15.5 V) still clears it
static int runOvPersist(const std::string &sc) {
    const bool autoMode = sc != "ov-persist", vsetFirst = sc == "bat-auto-ov-vset";
    static bool foreign, cleared, onCleared;
    static uint16_t en0;
    static double tEn0, tEn1;
    foreign = cleared = onCleared = false, en0 = 0, tEn0 = tEn1 = -1;
    g_tickHook = [] {
        const auto &p = mppt.charger.params;
        if (en0 && p.vbatAuto && !p.haveVbatMax()) cleared = true;
        if (cleared && !p.haveVbatMax() && !converter.disabled()) onCleared = true;
        if (p.haveVbatMax() && !p.vbatMaxExplicit &&
            fabsf(p.Vbat_max - (p.vbatAuto ? p.n_cells * p.cv_eoc : 29.f)) > 1e-3f) foreign = true;
        if (en0 && converter.enableCount() != en0) {
            en0 = converter.enableCount(), tEn1 = tNow();
            if (tEn0 < 0) tEn0 = tEn1;
        }
    };
    auto &p = mppt.charger.params;
    int f = 0;
    auto chk = [&](bool ok, const char *what) { printf("== %s %s\n", ok ? "PASS" : "FAIL", what); f += !ok; };
    g_vconv.setBat(26.f, 0.05f);
    run(40, 10.0);
    chk(p.n_cells == 8 && !converter.disabled(), "8 cells, charging");
    if (vsetFirst) {
        p.Vbat_max = 28.5f, p.vbatMaxExplicit = true; // as `vset 28.5`
        run(10, 10.0);
        g_vconv.setBat(0.f, 94e3f);
        printf("%9.4f >>> pack removed\n", tNow());
        run(40, 10.0);
        g_vconv.setBat(13.2f, 0.05f);
        printf("%9.4f >>> 4-cell pack 13.2 V\n", tNow());
        run(60, 10.0);
        chk(p.n_cells == 4 && !p.vbatMaxExplicit && fabsf(p.Vbat_max - 14.4f) < 1e-3f, "4-cell pack detected, vset gone");
    }
    const float vOv = vsetFirst ? 15.5f : 30.5f, vOk = vsetFirst ? 13.2f : 26.f, vMax = vsetFirst ? 14.4f : 28.8f;
    const uint8_t cells = vsetFirst ? 4 : 8;
    const unsigned persist0 = g_ovPersistN;
    en0 = converter.enableCount();
    // manual duty: restarts after each backoff without a sweep, so the trips are back to back
    g_vconv.setBat(vOv, 0.05f);
    g_app.opMode = OpMode::Manual, mppt.manualTarget = (uint16_t) (converter.pwmMaxDriver() / 2);
    printf("%9.4f >>> pack at %.1f V, manual duty 50 %%\n", tNow(), vOv);
    run(200, 10.0);
    printf("== starts in the OV phase: first %.1f s, last %.1f s, persistent-OV events %u\n", tEn0, tEn1,
           g_ovPersistN - persist0);
    chk(g_ovPersistN > persist0, "persistent OV handled");
    chk(!foreign, autoMode ? "Vbat_max only from the pack detection" : "vout_max=29 kept");
    if (autoMode) {
        chk(cleared, "pack cleared by the persistent OV");
        chk(!onCleared, "no switching while cleared");
        g_vconv.setBat(vOk, 0.05f);
        g_app.opMode = OpMode::Mppt, mppt.manualTarget = 0;
        printf("%9.4f >>> pack back at %.1f V, MPPT\n", tNow(), vOk);
        run(60, 10.0);
        chk(p.n_cells == cells && fabsf(p.Vbat_max - vMax) < 1e-3f && !converter.disabled(), "pack detected again, charging");
    } else {
        chk(tEn0 > 0 && tEn1 - tEn0 > 25, "OV trips recurring for more than 25 s");
        chk(!p.vbatAuto && p.Vbat_max == 29.f, "Vbat_max still 29 V");
    }
    traceLine("final ");
    printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
    return f != 0;
}

// manual-bf-off-p0: a `dc` duty (no measure-coil, mcBfZero NAN) ramped to 0 opens BF once the converter stops, also
// without reverse_current_paranoia (protect() then leaves BF closed on low current).
// ov-after-idle: a single Vout-OV trip after a long idle (converter off) is not a persistent OV.
static int runManualCleanup(const std::string &sc) {
    int f = 0;
    auto chk = [&](bool ok, const char *what) { printf("== %s %s\n", ok ? "PASS" : "FAIL", what); f += !ok; };
    g_vconv.setBat(26.f, 0.05f);
    run(40, 10.0);
    chk(!converter.disabled(), "charging");
    g_app.opMode = OpMode::Manual, mppt.manualTarget = (uint16_t) (converter.pwmMaxDriver() / 3);
    run(10, 10.0);
    if (sc == "manual-bf-off") {
        chk(!converter.disabled() && mppt.bflow.state(), "manual duty, BF closed");
        mppt.manualTarget = 0;
        printf("%9.4f >>> dc 0\n", tNow());
        run(20, 10.0);
        chk(converter.disabled() && !mppt.bflow.state(), "stopped, BF open");
    } else {
        mppt.manualTarget = 0;
        run(60, 10.0);
        chk(converter.disabled(), "idle 60 s");
        const unsigned persist0 = g_ovPersistN;
        const uint16_t en0 = converter.enableCount();
        g_vconv.setBat(30.5f, 0.05f);
        mppt.manualTarget = (uint16_t) (converter.pwmMaxDriver() / 2);
        printf("%9.4f >>> pack at 30.5 V, manual duty 50 %%\n", tNow());
        run(3, 1.0);
        printf("== starts %u, persistent-OV events %u\n", (unsigned) (uint16_t) (converter.enableCount() - en0),
               g_ovPersistN - persist0);
        chk(converter.enableCount() != en0 && converter.disabled(), "started and tripped");
        chk(g_ovPersistN == persist0, "first OV after idle is not persistent");
    }
    traceLine("final ");
    printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
    return f != 0;
}

static int runBatAuto(const std::string &sc) {
    static double tDet, tOnEarly;
    tDet = tOnEarly = -1;
    g_tickHook = [] {
        if (tDet < 0 && mppt.charger.params.haveVbatMax()) tDet = tNow();
        if (tDet < 0 && tOnEarly < 0 && !converter.disabled()) tOnEarly = tNow();
    };
    if (sc == "bat-auto-nobat") g_vconv.setBat(0.f, 94e3f); // output open: the Vout divider (47k + 47k) bleeds C_out
    else if (sc == "bat-auto-gap") g_vconv.setBat(17.f, 0.05f);
    else g_vconv.setBat(26.f, 0.05f); // below the no-BMS float pin 8 x 3.37 V
    run(60, 10.0);
    if (sc != "bat-auto") { // `dc` while pending: manual PWM holds off too
        g_app.opMode = OpMode::Manual;
        mppt.setManualTarget((uint16_t) (0.3f * (float) converter.pwmMaxDriver()));
    }
    run(30, 10.0);
    int f = 0;
    auto chk = [&](bool ok, const char *what) { printf("== %s %s\n", ok ? "PASS" : "FAIL", what); f += !ok; };
    chk(tOnEarly < 0, sc == "bat-auto" ? "no switching before detection" : "no switching, also with a manual duty");
    if (sc == "bat-auto") {
        const auto &p = mppt.charger.params;
        printf("== detected at %.1f s: %u cells, Vbat_max %.2f V, fallback %.2f V\n", tDet, (unsigned) p.n_cells, p.Vbat_max,
               p.Vbat_fallback);
        chk(tDet > 0 && tDet < 30, "detected within 30 s");
        chk(p.n_cells == 8 && fabsf(p.Vbat_max - 28.8f) < 1e-3f && fabsf(p.Vbat_fallback - 26.96f) < 1e-3f, "8 cells");
        chk(!converter.disabled() && sensors.Iout->ewm.avg.get() > 1.f, "MPPT charging after detection");
    } else {
        chk(tDet < 0 && mppt.charger.params.awaitingDetect(), "never detected");
        chk(g_nStarts == 0, "never started");
    }
    traceLine("final ");
    printf("== SUMMARY %s: %s (%d failures)\n", sc.c_str(), f ? "FAILED" : "OK", f);
    return f != 0;
}

// Start refused only by the idle profile's InhibitIdle while Vin rises, with a sweep armed (st=START,1: fry
// 2026-11-18, update() returned before any wake) and without (START,0: the start branch): the RT loop must raise
// the wake, not start, and start once the bit is released.
static int runIdleWake() {
    g_vconv.setPvBlocking(true); // the night's panel would sink the battery through the HS body diode
    settle(20);
    const float isc = g_vconv.getIsc(), voc = g_vconv.getVoc(), k = g_vconv.getPvK();
    int fails = 0;
    auto check = [&](bool c, const char *what, int armed) {
        printf("== idle-wake START,%d %s: %s\n", armed, c ? "ok" : "FAIL", what);
        fails += !c;
    };
    for (int armed = 1; armed >= 0; --armed) {
        stopAndBackoff(1);
        g_vconv.setPv(isc, 0.3f * g_vconv.getVbat(), k);
        g_vconv.setVin(0.3f * g_vconv.getVbat()); // a blocking source keeps C_in charged
        run(10, 0);
        if (armed) mppt.startSweep();
        run(10, 0);
        const char *r = mppt.startBlockReason();
        traceLine("night ");
        check(converter.disabled() && mppt.isSweeping() == (bool) armed && r && !strcmp(r, "Vin-Vout"),
              "disabled, Vin-Vout", armed);
        if (armed) { // a queued sweep waiting for the start is not sweep time
            const uint32_t t0 = (uint32_t) (tNow() * 1000), sw0 = mppt.modeTimeMs()[MpptController::MtSweep];
            mppt.modeTimeLf(t0), mppt.modeTimeLf(t0 + 30000);
            check(mppt.modeTimeMs()[MpptController::MtSweep] == sw0, "no sweep time while queued", armed);
        }
        converter.inhibitStart(true, SynchronousConverter::InhibitIdle);
        converter.takeStartWanted();
        g_vconv.setPv(isc, voc, k);
        run(3, 0);
        traceLine("dawn  ");
        check(mppt.startBlockReason() == MpptController::kIdleBlock, "only the idle bit blocks", armed);
        check(converter.disabled(), "no start while inhibited", armed);
        check(converter.takeStartWanted(), "wake raised", armed);
        const uint16_t en = converter.enableCount();
        converter.inhibitStart(false, SynchronousConverter::InhibitIdle);
        run(6, 0);
        traceLine("start ");
        check(converter.enableCount() != en, "started after release", armed);
    }
    printf("== SUMMARY idle-wake: %s (%d failures)\n", fails ? "FAILED" : "OK", fails);
    return fails != 0;
}

// psu-boost-dark: fry driven backwards at night. topo=boost, the battery (26.6 V, ~1.5 mOhm source) on the LV input,
// the HV output loaded only by its caps (1.2 mF), the Vout divider (207.5 kOhm) and a dark PV string as a diode,
// I = I0 (exp(V / Vt) - 1) with I0 120 uA, Vt = n Ns kT/q = 8.3 V (Ns 120 cells, n ~2.7 lumping the series R):
// 5.5 mA at 32 V, 0.3 A at 65 V, 1.0 A at 75 V, 1.8 A at 80 V. Boots in manual duty 0 (target_duty_cycle=0), then
// `psu` 32, 40, 50, 60, 70, 80 V, SIM_DWELL s each (default 90). Per step: plant and sensed Vout maximum against the
// OV threshold, counted PSU trips, and over the second half of the dwell the mean Vout, battery and string current.
// PASS: no trip, plant Vout within 1 % of the setpoint (a third of the 1.03x OV margin), mean within 1 %.
static int runPsuBoostDark(const std::string &name) {
    g_vconv.setVin(26.6f), g_vconv.setVout(26.0f);
    run(5, 0);
    traceLine("manual ");
    const double dwell = getenv("SIM_DWELL") ? atof(getenv("SIM_DWELL")) : 90;
    int fails = 0;
    for (const float v: {32.f, 40.f, 50.f, 60.f, 70.f, 80.f}) {
        const int trips0 = g_psuTrips;
        if (!simPsuWait(mppt.queuePsuSetpoint(v)) || !(mppt.psuTarget == v)) {
            printf("== STEP %.0f V: request refused\n", v);
            ++fails;
            continue;
        }
        const float ovTh = mppt.computeOvThreshold();
        float vMaxP = 0, vMaxS = 0;
        double sv = 0, si = 0, sd = 0, n = 0;
        uint32_t offTicks = 0;
        g_vconv.takeVoutMax();
        for (const double t0 = tNow(), tEnd = t0 + dwell; tNow() < tEnd;) {
            run(0.002, 0);
            vMaxP = std::max(vMaxP, g_vconv.takeVoutMax());
            vMaxS = std::max(vMaxS, sensors.Vout->last);
            offTicks += converter.disabled();
            if (tNow() - t0 >= dwell / 2)
                sv += g_vconv.getVout(), si += g_vconv.getIinAvg(), sd += g_vconv.outDiodeI(g_vconv.getVout()), ++n;
            if (tNow() - t0 > dwell - 1e-9) break;
        }
        const int trips = g_psuTrips - trips0;
        const float vm = (float) (sv / n);
        const bool ok = trips == 0 && !mppt.isPsuLatched() && vMaxP < 1.01f * v && std::fabs(vm - v) < 0.01f * v &&
                        !converter.disabled();
        printf("== STEP %.0f V: Vout max plant %.2f sensed %.2f (OV %.2f), mean %.2f V, Ibat %.3f A, string %.3f A,"
               " D %u, %d PSU trips%s, off %.1f %% : %s\n", v, vMaxP, vMaxS, ovTh, vm, si / n, sd / n,
               converter.getCtrlOnPwmCnt(), trips, mppt.isPsuLatched() ? " LATCHED" : "", 100.0 * offTicks / (dwell / 0.002),
               ok ? "ok" : "FAIL");
        fails += !ok;
    }
    printf("== SUMMARY %s: %s (%d of 6 steps failed)\n", name.c_str(), fails ? "FAILED" : "OK", fails);
    return fails != 0;
}

// psu-boost-cold: `psu 32` from the night state. The backflow switch between the battery and C_in is open (in_bf),
// C_in and the string sit at 6.85 V, Vin senses the battery. Pass: the ramp never starts below Vin + headroom,
// the output settles at 32 V within 20 s, no PSU trip, no latch
static int runPsuBoostCold(const std::string &name) {
    g_vconv.setVin(6.85f), g_vconv.setVout(6.85f);
    run(5, 0);
    traceLine("manual ");
    const float vset = 32.f, vin = sensors.Vin->ewm.avg.get();
    if (!simPsuWait(mppt.queuePsuSetpoint(vset)) || !(mppt.psuTarget == vset)) {
        printf("== SUMMARY %s: FAILED (request refused)\n", name.c_str());
        return 1;
    }
    float rampMin = INFINITY, vMax = 0, iMax = 0;
    unsigned dMax = 0;
    double tReach = -1, sv = 0, n = 0, tPump = 0;
    g_vconv.takeVoutMax();
    for (const double t0 = tNow(); tNow() - t0 < 30;) {
        run(0.002, 0);
        if (converter.bfPumping()) tPump += 0.002;
        if (!converter.disabled()) rampMin = std::min(rampMin, mppt.getPsuSetpoint()), dMax = std::max(dMax, (unsigned) converter.getCtrlOnPwmCnt());
        vMax = std::max(vMax, g_vconv.takeVoutMax()), iMax = std::max(iMax, g_vconv.getIinAvg());
        if (tReach < 0 && g_vconv.getVout() > 0.99f * vset) tReach = tNow() - t0;
        if (tNow() - t0 >= 20) sv += g_vconv.getVout(), ++n;
    }
    const float vm = (float) (sv / n);
    const bool pumpEnd = converter.bfPumping(); // the string ends above the battery: no pump pulse left
    const bool ok = rampMin >= vin + MpptController::BoostHeadroomV - 0.05f && g_psuTrips == 0 && !mppt.isPsuLatched() &&
                    tReach >= 0 && tReach < 20 && std::fabs(vm - vset) < 0.01f * vset && !pumpEnd;
    printf("== COLD Vin %.2f V: ramp start %.2f V, D max %u, Vout max %.2f, %.2f V at 32 V after %.2f s, mean %.2f V,"
           " Iin max %.1f A, %d PSU trips%s, BF pump %.3f s%s\n", vin, rampMin, dMax, vMax, 0.99f * vset, tReach, vm, iMax,
           g_psuTrips, mppt.isPsuLatched() ? " LATCHED" : "", tPump, pumpEnd ? " STILL ON" : "");
    printf("== SUMMARY %s: %s\n", name.c_str(), ok ? "OK" : "FAILED");
    return !ok;
}

// psu-boost-cold-ho-short: as psu-boost-cold-ho, the HV side shorted (2 mOhm) on the first BF pump tick, before the
// switch closes. Pass: the pump ends within 5 ms and stays off for 1 s, battery current below 1 A
static int runPsuBoostShort(const std::string &name) {
    g_vconv.setVin(6.85f), g_vconv.setVout(6.85f);
    run(5, 0);
    if (!simPsuWait(mppt.queuePsuSetpoint(32.f))) {
        printf("== SUMMARY %s: FAILED (request refused)\n", name.c_str());
        return 1;
    }
    bool on = false;
    for (const double t0 = tNow(); tNow() - t0 < 2 && !(on = converter.bfPumping());) run(0.0005, 0);
    if (!on) {
        printf("== SUMMARY %s: FAILED (pump never started)\n", name.c_str());
        return 1;
    }
    g_vconv.setBat(0, 2e-3f);
    double tOff = -1, tPump = 0;
    float iMax = 0;
    for (const double ts = tNow(); tNow() - ts < 1;) {
        const double t1 = tNow();
        run(0.0005, 0);
        if (converter.bfPumping()) tPump += tNow() - t1;
        else if (tOff < 0) tOff = tNow() - ts;
        iMax = std::max(iMax, std::fabs(g_vconv.getIinAvg()));
    }
    const bool ok = tOff >= 0 && tOff < 0.005 && tPump < 0.005 && iMax < 1.f;
    printf("== SHORT: pump off after %.1f ms, pump on %.1f ms in 1 s, |Iin| max %.2f A, HV %.2f V\n", tOff * 1e3,
           tPump * 1e3, iMax, g_vconv.getVout());
    printf("== SUMMARY %s: %s\n", name.c_str(), ok ? "OK" : "FAILED");
    return !ok;
}

// pvemu-buck: the PV emulator (converter.conf mode=pvemu, Isc 4 A, Voc 38 V, k 0.8) on a buck fed from a stiff
// ~72 V source, a resistor on the output: 40, 15, 8, 5, 40 ohm, SIM_DWELL s each (default 20). The operating point is
// where the load line V = R I crosses the emulated curve. Per step over the second half: plant Vout and Iout means.
// PASS: started within 5 s; Vout within 2 % of Voc of the crossing; the mean point on the curve (within 2 % Voc of
// V(Iout) or 5 % Isc of I(Vout)), its range under 1 % Voc (no limit cycle); at 5 ohm Vout below 0.6 Voc (not held at Voc); plant Iout at most 1.1 Isc over the
// second half and above it for at most 50 ms after a load step; no backoff, PSU trip or latch, converter on
static int runPvemuBuck(const std::string &name) {
    const PvModel &pv = mppt.pvSim.model;
    const double dwell = getenv("SIM_DWELL") ? atof(getenv("SIM_DWELL")) : 20;
    int fails = 0;
    double tOn = -1;
    for (const double t0 = tNow(); tNow() - t0 < 10 && tOn < 0;) {
        run(0.002, 0);
        if (!converter.disabled() && mppt.pvSim.active && g_app.psuMode()) tOn = tNow() - t0;
    }
    traceLine("start ");
    const bool started = tOn >= 0 && tOn < 5;
    printf("== START: %s after %.2f s, pvSim %d, Isc %.2f A, Voc %.2f V, k %.2f, block %s\n", started ? "on" : "NOT on", tOn,
           mppt.pvSim.active, pv.isc, pv.voc, pv.k, mppt.startBlockReason() ? mppt.startBlockReason() : "-");
    fails += !started;
    const float tol = 0.02f * pv.voc;
    float iMaxAll = 0, v5 = NAN;
    for (const float r: {40.f, 15.f, 8.f, 5.f, 40.f}) {
        g_vconv.setBat(0, r);
        float lo = 0, hi = pv.voc; // crossing: r * I(V) = V
        for (int i = 0; i < 60; ++i) {
            const float m = 0.5f * (lo + hi);
            (r * pv.current(m) > m ? lo : hi) = m;
        }
        const float vx = 0.5f * (lo + hi);
        const size_t trips0 = g_trips.size();
        const int psuTrips0 = g_psuTrips;
        double sv = 0, si = 0, n = 0, tOver = 0;
        float iMax = 0, iMaxSs = 0, vLo = INFINITY, vHi = 0;
        uint32_t offTicks = 0;
        const double trace = getenv("SIM_PV_TRACE") ? atof(getenv("SIM_PV_TRACE")) : 0; // trace period [s], 0 off
        for (double t0 = tNow(), tTr = t0; tNow() - t0 < dwell;) {
            run(0.002, 0);
            if (trace > 0 && tNow() >= tTr) {
                printf("  sp %6.2f iF %5.3f lim %u ", mppt.getPsuSetpoint(), mppt.pvSim.iout.get(), (unsigned) mppt.teleSnap().limIdx);
                traceLine();
                tTr += trace;
            }
            const float io = g_vconv.getIoutAvg(), vo = g_vconv.getVout();
            iMax = std::max(iMax, io);
            if (io > 1.1f * pv.isc) tOver += 0.002;
            offTicks += converter.disabled();
            if (tNow() - t0 >= dwell / 2)
                sv += vo, si += io, ++n, iMaxSs = std::max(iMaxSs, io), vLo = std::min(vLo, vo), vHi = std::max(vHi, vo);
        }
        iMaxAll = std::max(iMaxAll, iMax);
        const float vm = (float) (sv / n), im = (float) (si / n), vc = pv.voltage(im);
        if (r == 5.f) v5 = vm;
        const size_t trips = g_trips.size() - trips0;
        const int psuTrips = g_psuTrips - psuTrips0;
        // on the curve: within tolV of V(Iout) on its flat part, or within tolI of I(Vout) on its steep part
        const float ic = pv.current(vm);
        const bool onCurve = std::fabs(vm - vc) < tol || std::fabs(im - ic) < 0.05f * pv.isc;
        const bool ok = std::fabs(vm - vx) < tol && onCurve && vHi - vLo < 0.01f * pv.voc && iMaxSs <= 1.1f * pv.isc && tOver <= 0.05 && trips == 0 && psuTrips == 0 &&
                        !mppt.isPsuLatched() && !converter.disabled() && (r != 5.f || vm < 0.6f * pv.voc);
        printf("== STEP %2.0f ohm: Vout %.2f V (%.2f..%.2f) Iout %.3f A; crossing %.2f V %.3f A; curve V(Iout) %.2f V,"
               " I(Vout) %.3f A; Iout max %.3f A (2nd half %.3f), %.0f ms above 1.1 Isc; setpoint %.2f V, %zu backoffs,"
               " %d PSU trips%s, off %.1f %% : %s\n", r, vm, vLo, vHi, im, vx, vx / r, vc, ic, iMax, iMaxSs, tOver * 1e3,
               mppt.getPsuSetpoint(), trips, psuTrips, mppt.isPsuLatched() ? " LATCHED" : "",
               100.0 * offTicks / (dwell / 0.002), ok ? "ok" : "FAIL");
        fails += !ok;
    }
    printf("== SUMMARY %s: %s (%d failures, Iout max %.3f A of %.3f, Vout at 5 ohm %.2f V)\n", name.c_str(),
           fails ? "FAILED" : "OK", fails, iMaxAll, 1.1f * pv.isc, v5);
    return fails != 0;
}

// ---- top of charge on a shared bus (cv-hold-*) ----
// Vout sensor error [V]: idle, both units converting, converting alone; linear in 0..2 A own and 0..5 A sibling
// current, so no step at a threshold
struct VoutErr {
    float idle = 0, both = 0, alone = 0, cv = 0; // cv: added while the unit's Vout cap limits it
    [[nodiscard]] float at(float own, float other) const {
        const float s = std::clamp(other / 5.f, 0.f, 1.f), w = std::clamp(own / 2.f, 0.f, 1.f);
        return idle + (alone + (both - alone) * s - idle) * w;
    }
};

static struct TopBus {
    LfpPack pack;
    BmsFeed bms;
    VoutErr err[2];
    std::optional<BatteryCharger> u2;
    ChargerRtc rtc2{};
    CoulombCounter::Rtc q2{}; // unit 2's BMS-charge block, kept across its soft resets
    float rBus = 0.02f, pv = 560, tau2 = 0.3f; // cable [Ohm], PV power per unit [W], unit 2 output lag [s]
    float i2 = 0, iload = 0, err1 = 0, vcell = 0, ibat = 0, base = 2; // base: house load [A]
    bool lim2 = false; // unit 2 held by its Vout cap (last step)
    double ah = 0, wh = 0, tTop = 0; // charge and energy into the pack, time with the cell at the top
    float load[4] = {0, 30, 30, 0}; // W, on s, off s, from t
    float rip = 0, ripP = 1.3f; // unit 1's Vout reading: sawtooth p-p [V], period [s]
    float loadW = -1; // >= 0: load [W] set per step instead of load[]
    bool bal = true; // balance run from the start
    double gap[4] = {-1, 0, -1, 0}; // t, len (x2)
    bool gapCellsOnly = false; // the gaps drop the cell frames only, ibat keeps coming
    double mqttS = 10; // unit 2's BMS frames from this long after a reset [s]
    double mqtt1 = 0; // unit 1's BMS frames from this time [s]
    float q0 = 240.f; // BMS remaining charge [Ah] at sim start (seed1; the RTC's bmsRef is 240)
    bool seed1 = false; // unit 1 booted from a soft reset with a kept latch (rtc1/q1), BMS charge fed
    ChargerRtc rtc1{};
    CoulombCounter::Rtc q1{};
    double boot2 = 0, sweep2 = 0, lf2 = 0, last = 0, rtcOff = 1000; // rtcOff: unit 2's RTC clock - sim time [s]
    unsigned boots2 = 0;
    enum { DOWN, WAIT, SWEEP, ON } st2 = DOWN;
} *g_top;

static float (*g_topPrevSense)(uint8_t, float) = nullptr;

static float topSense(uint8_t ch, float x) {
    if (g_topPrevSense) x = g_topPrevSense(ch, x);
    return ch == 1 ? x + g_top->err1 : x;
}

template<class C>
static bool restorePending(const C &c) {
    if constexpr (requires { c.restorePending(); }) return c.restorePending();
    else return false;
}

template<class C>
static bool restoredFull(const C &c) {
    if constexpr (requires { c.restoredFull(); }) return c.restoredFull();
    else return false;
}

template<class C>
static bool staleFull(const C &c) {
    if constexpr (requires { c.staleFull(); }) return c.staleFull();
    else return false;
}

template<class C>
static bool stalePaused(const C &c) {
    if constexpr (requires { c.termCond.stalePaused(); }) return c.termCond.stalePaused();
    else return false;
}

// per RT tick: pack, load, BMS frames to both chargers, unit 2, then the battery the plant sees (Thevenin of the pack,
// unit 2 and the load)
static void topTick() {
    auto &T = *g_top;
    const double t = tNow();
    const float dt = (float) (t - T.last);
    if (dt <= 0) return;
    T.last = t;
    const float R = T.rBus + LfpPack::N * T.pack.r0, vbus = g_vconv.getVout(), i1 = g_vconv.getIoutAvg();
    // the plant's bus ripple (vbat_ac_*) is an EMF in series with R: it is not pack current
    T.ibat = (vbus - (g_vconv.getVbatNow() - g_vconv.getVbat()) - T.pack.emf()) / R;
    T.ah += T.ibat * dt / 3600.f, T.wh += T.ibat * (T.pack.emf() + T.ibat * LfpPack::N * T.pack.r0) * dt / 3600.f;
    T.pack.step(T.ibat, dt);
    T.vcell = T.pack.vcellHigh(T.ibat);
    if (T.vcell >= mppt.charger.params.cv_eoc - mppt.charger.params.cv_hold_band) T.tTop += dt;
    const float *L = T.load;
    const float extraW = T.loadW >= 0 ? T.loadW
                         : L[0] > 0 && t >= L[3] && std::fmod(t - L[3], (double) (L[1] + L[2])) < L[1] ? L[0] : 0.f;
    T.iload = T.base + extraW / vbus;
    bool gap = false;
    for (int k = 0; k < 4; k += 2) gap |= T.gap[k] >= 0 && t >= T.gap[k] && t < T.gap[k] + T.gap[k + 1];
    T.bms.cells = !gap, T.bms.ibatOn = !gap || T.gapCellsOnly;
    T.bms.poll(t, T.ibat, T.vcell);
    if (t >= T.mqtt1) {
        if (T.seed1 && T.bms.dueI)
            mppt.charger.batSt.coulombCounter.setBmsCharge(T.q0 + (float) T.ah, wallClockTicks(), (uint64_t) ((t + 1000) * 1e6), 1.f);
        T.bms.deliver(mppt.charger);
    }
    // unit 2: up BOOT_S after a reset, BMS frames from MQTT_S. Sweeps at boot as MpptController::begin() does (not
    // with a pending restored latch), else starts as loopRTNewData does (pack not full, BMS data decided or the 12 s
    // wait over); ramps to its PV current over SWEEP_S (the sweep), then converts
    constexpr double BOOT_S = 5, SWEEP_S = 5, BMS_WAIT_S = 12;
    const double MQTT_S = T.mqttS;
    auto &c2 = T.u2;
    if (T.st2 == TopBus::DOWN && t >= T.boot2 + BOOT_S) {
        c2.emplace();
        c2->begin(ConfFile{"/littlefs/conf/charger.conf"});
        // the RTC clock runs through the reset; the sim's uptime does not restart, so the RTC gap gets it added
        T.rtcOff += t;
        g_hostRtcUs = (uint64_t) ((t + T.rtcOff) * 1e6);
        c2->attachRtc(&T.rtc2, &T.q2);
        c2->beginMqtt(ConfFile{{"cell_voltages_max_topic", "bms"}});
        if (!T.boots2++ && T.bal) c2->balanceNow();
        T.st2 = restorePending(*c2) || staleFull(*c2) ? TopBus::WAIT : TopBus::SWEEP, T.lf2 = t, T.sweep2 = t;
    }
    if (c2 && t >= T.boot2 + MQTT_S) {
        if (T.bms.dueI) // the BMS remaining charge with each ibat frame
            c2->batSt.coulombCounter.setBmsCharge((T.seed1 ? T.q0 : 240.f) + (float) T.ah, wallClockTicks(),
                                                  (uint64_t) ((t + T.rtcOff) * 1e6), 1.f);
        T.bms.deliver(*c2);
    }
    T.err1 = T.err[0].at(i1, T.i2) + (T.rip > 0 ? T.rip * (float) (std::fmod(t / T.ripP, 1.0) - 0.5) : 0.f);
    const float v2 = vbus + T.err[1].at(T.i2, i1) + (T.lim2 ? T.err[1].cv : 0.f);
    if (T.st2 == TopBus::WAIT) {
        const bool fresh = c2->batSt.haveValidCellVoltage(), full = fullHoldsOff(*c2);
        const bool waiting = c2->hasBmsCellSource() && (!c2->terminationDecided() || !fresh);
        if (!full && (!waiting || t >= T.boot2 + BOOT_S + BMS_WAIT_S)) T.st2 = TopBus::SWEEP, T.sweep2 = t;
    }
    if (T.st2 == TopBus::SWEEP && t >= T.sweep2 + SWEEP_S) T.st2 = TopBus::ON;
    float tgt = 0;
    if (T.st2 >= TopBus::SWEEP) {
        float cap = T.pv / vbus;
        if (T.st2 == TopBus::SWEEP) cap *= (float) ((t - T.sweep2) / SWEEP_S);
        const float hi = std::min(cap, c2->Iout_max());
        tgt = std::clamp(T.i2 + (c2->Vout_max() - v2) / R, 0.f, hi);
        T.lim2 = tgt < hi - 0.1f;
    } else T.lim2 = false;
    T.i2 += (tgt - T.i2) * (1.f - expf(-dt / T.tau2));
    if (c2 && t >= T.lf2) {
        T.lf2 = t + lfPeriod * 1e-6;
        g_hostRtcUs = (uint64_t) ((t + T.rtcOff) * 1e6);
        const bool on2 = T.st2 >= TopBus::SWEEP;
        const bool auth2 = on2 && (c2->partialHold() ? T.i2 > 0.05f : (T.i2 > 0.5f || c2->chargeHold()));
        chargerUpdate(*c2, v2, T.i2, auth2, false, T.st2 == TopBus::SWEEP, on2 ? v2 : NAN);
    }
    // a kept latch back with fresh cells, or stale cells near full: stopped as mppt.update() does, the start gate then holds it
    if (c2 && (restoredFull(*c2) || staleFull(*c2)) && T.st2 >= TopBus::SWEEP) T.st2 = TopBus::WAIT, T.i2 = 0;
    g_vconv.setBat(T.pack.emf() + R * (T.i2 - T.iload), R);
}

static const char *topState(const BatteryCharger *c) {
    if (!c) return "down";
    return stalePaused(*c) ? "paused" : c->balanceRunning() ? "bal" : c->termCond.cvHold() ? "hold" : (bool) c->termCond
           ? "term" : "bulk";
}

// partial hold on the bus (cv-hold-partial-*): fry 2026-12-12 15:00..16:40. Unit 1 alone (flat sat in CV at 0 W),
// charger.conf as on fry (bat_c 245, holiday ceiling 60 % set from the console, recharge_dod 0.15), retained after a
// soft reset 51 h after the last full (BMS ref, no termination), 97.6 Ah since full: the charger enters the partial
// hold through its own logic on the first BMS frames. 8s pack at ~3.29 V per cell, fry's 6-substring string.
//   cv-hold-partial-shade  house load 10 A (~265 W, field 9.9..10.4 A), string 220 W clear; three substrings
//     0.78 -> 0.13 from 1200 s over 360 s: the ~70 V peak falls 170 -> ~30 W, a ~32 V hump stays at ~105 W. Holiday
//     off at 2315 s (the field's hold end, 1115 s after the shade onset), run to 2400 s.
//   cv-hold-partial-sun    house load 4 A, string 600 W: the Vout limiter holds the pack at the hold target
//   cv-hold-partial-steps  house load 2 A + 400 W on 120 s / off 120 s from 300 s, string 400 W: the bus flips
//     between the Vout limiter (PV above the load) and MPPT (PV below), 3000 s
//   cv-hold-partial-pair   two units (220 W PV each, unit 2 reads -0.25 V): after a +0.55 V Vout shift leaves unit 1
//     floored (!voutAuthority, 0 A) while unit 2 covers the 4 A base load, +200 W load steps 300 s on / 300 s off from
//     600 s wake unit 1 onto the bus, 1800 s
//   cv-hold-partial-pair-dyn  load-dependent Vout offset (+0.20 V idle -> 0 V at 2 A on unit 1, -0.25 V on unit 2),
//     0.6 A base load + 220 W from 450..600 s: settles after the load step without hunting, 1500 s
//   cv-hold-partial-pair-buried  same load-dependent Vout offset at steady 9.5 A load (unit 1 must supply ~1.2 A inside
//     its negative-slope [0, 2] A region after waking from a buried pin at 300 s): _wakeIlim holds CC without hunting, 1500 s
//   cv-hold-partial-windup  pack above ceiling (90 Ah since full vs 98 Ah, 0 A target), 4 A load, 600 W clear PV dimmed to
//     45 W at 300..900 s (converter keeps authority while ibat ~ -2.3 A) then back to 600 W: Vout_max stays bounded below
//     26.85 V (instead of winding to 29.00 V) and sun return charges <= 0.15 Ah, 1500 s
//   cv-hold-partial-shade-cap  PV_plateau < P_load < PV_gmpp (750 W string, 5 A load, 3 substrings -> 0.15 at 450..510 s:
//     ~122 W plateau leaves ibat ~ -0.4 A while ~360 W 3-substring GMPP hits Vout_max mid-probe): PeakScan takes the
//     Vout-capped basin without waiting for the 1800 s sweep and returns ibat to 0 A, 1500 s
//   "== PARTIAL" lines: sweeps and scans started in the hold, harvest of the reachable GMPP per window, wrong-peak
//   time, pack current and Vout pin in the hold. SIM_BASE_A SIM_PV_W SIM_T SIM_LOAD SIM_HOLD_END
static int runPartialHold(const std::string &name, const std::string &sc) {
    const bool shade = sc == "cv-hold-partial-shade", shadeCap = sc == "cv-hold-partial-shade-cap",
               sun = sc == "cv-hold-partial-sun",
               steps = sc == "cv-hold-partial-steps", windup = sc == "cv-hold-partial-windup",
               pair = sc == "cv-hold-partial-pair",
               pairDyn = sc == "cv-hold-partial-pair-dyn", pairBuried = sc == "cv-hold-partial-pair-buried",
               twoUnits = pair || pairDyn || pairBuried;
    if (!shade && !shadeCap && !sun && !steps && !windup && !twoUnits) {
        printf("unknown scenario %s\n", sc.c_str());
        return 1;
    }
    static TopBus top;
    g_top = &top;
    auto &T = top;
    topOfCharge(T.pack, -180.f);
    T.bal = false, T.boot2 = twoUnits ? 0 : 1e9, T.seed1 = true;
    T.bms.phaseI = 1.3f, T.bms.phaseC = 5.1f, T.bms.qV = 0.001f;
    T.q0 = 240.f - ((windup || shadeCap) ? 90.0f : 97.6f); // 90 Ah since full: above 98 Ah ceiling -> 0 A target
    double tEnd = shade ? 2400 : steps ? 3000 : pair ? 1800 : (windup || shadeCap || pairDyn || pairBuried) ? 1500 : 2400, holdEnd = shade ? 2315 : -1;
    const double shadeAt = 1200, shadeLen = 360;
    T.base = shade ? 10.f : shadeCap ? 5.f : (sun || windup || pair) ? 4.f : pairDyn ? 0.6f : pairBuried ? 9.5f : 2.f;
    T.pv = (shade || twoUnits) ? 220.f : shadeCap ? 750.f : (sun || windup) ? 600.f : 400.f;
    if (steps) T.load[0] = 400, T.load[1] = 120, T.load[2] = 120, T.load[3] = 300;
    if (pair) T.err[1] = {-0.25f, -0.25f, -0.25f}, T.load[0] = 200, T.load[1] = 300, T.load[2] = 300, T.load[3] = 600;
    if (pairDyn)
        T.err[0] = {0.20f, 0.f, 0.f}, T.err[1] = {-0.25f, -0.25f, -0.25f},
        T.load[0] = 260, T.load[1] = 150, T.load[2] = 2000, T.load[3] = 450;
    if (pairBuried)
        T.err[0] = {0.f, 0.f, 0.f}, T.err[1] = {-0.25f, -0.25f, -0.25f}, T.base = 4.f;
    if (const char *e = getenv("SIM_BASE_A")) T.base = atof(e);
    if (const char *e = getenv("SIM_PV_W")) T.pv = atof(e);
    if (const char *e = getenv("SIM_T")) tEnd = atof(e);
    if (const char *e = getenv("SIM_LOAD")) sscanf(e, "%f,%f,%f,%f", T.load, T.load + 1, T.load + 2, T.load + 3);
    if (const char *e = getenv("SIM_HOLD_END")) holdEnd = atof(e);
    const float R = T.rBus + LfpPack::N * T.pack.r0;
    Wx wx;
    wx.voc = 80, wx.k = 0.86f, wx.pClear = T.pv, wx.n = 6, wx.vd = 0.45f, wx.vbat = T.pack.emf(), wx.rbat = R;
    if (shade)
        for (int i = 3; i < 6; ++i)
            wx.sub[i] = {{0, 0.78f}, {(float) shadeAt, 0.78f}, {(float) (shadeAt + shadeLen), 0.13f}};
    if (windup)
        for (int i = 0; i < 6; ++i)
            wx.sub[i] = {{0, 1.0f}, {295, 1.0f}, {300, 0.075f}, {900, 0.075f}, {905, 1.0f}};
    if (shadeCap)
        for (int i = 3; i < 6; ++i)
            wx.sub[i] = {{0, 1.0f}, {450, 1.0f}, {510, 0.15f}};
    g_vconv.setPvExact(true);
    wx.init();
    wx.apply(0);
    {
        g_hostRtcUs = (uint64_t) ((tNow() + 1000) * 1e6);
        const uint64_t saved = g_hostRtcUs - wallClockUs() - 10'000'000ULL;
        auto &r = T.rtc1;
        r.magic = ChargerRtc::MAGIC, r.fullAgeS = 51 * 3600, r.bmsRef = 240.f, r.override_ = 1, r.sum = r.checksum();
        r.bmsOff = 0, r.offSum = r.offChecksum();
        r.rtcLo = (uint32_t) saved, r.rtcHi = (uint32_t) (saved >> 32), r.termSum = ~r.termChecksum();
        T.q1.ah = T.q0, T.q1.off = 0, T.q1.t = saved, T.q1.sum = T.q1.checksum();
        mppt.charger.attachRtc(&T.rtc1, &T.q1);
        if (twoUnits) T.rtc2 = T.rtc1, T.q2 = T.q1;
    }
    mppt.charger.beginMqtt(ConfFile{{"cell_voltages_max_topic", "bms"}});
    g_topPrevSense = g_simSenseHook, g_simSenseHook = topSense;
    T.last = tNow(), g_tickHook = topTick;
    g_verbose = getenv("SIM_V") != nullptr;
    const double trEvery = getenv("SIM_TR") ? atof(getenv("SIM_TR")) : 60;
    printf("# %s: unit PV %.0f W, base load %.1f A, load %.0f W %.0f/%.0f s from %.0f s, shade %s, holiday off at %.0f s,"
           " %.0f s\n", name.c_str(), T.pv, T.base, T.load[0], T.load[1], T.load[2], T.load[3], shade ? "1200+360 s" : "none",
           holdEnd, tEnd);
    struct Win { double t0, t1, ePv, eG, wrong; } win[3] = {{300, shade ? shadeAt : tEnd}, {shadeAt, holdEnd}, {holdEnd, tEnd}};
    const int nWin = shade ? 3 : 1;
    double holdAt = -1, nextG = 0, ibS = 0, ibN = 0, ahIn = 0, pinPath = 0, tIb1 = 0;
    double pairFloorS = 0, pairFloorN = 0, pairWake1S = 0, pairWake1N = 0, pairWake2S = 0, pairWake2N = 0;
    double dynSettleN = 0, dynSettleS = 0;
    float dynIbMin = 99, dynIbMax = -99;
    int dynAuthFlips = 0;
    bool dynWasAuth = false, dynInit = false;
    // Last load-transition time so the settling window is always after all load pulses
    double lastLoadEdge = windup ? 905. : shadeCap ? 940. : pairBuried ? 450. : 0.;
    if (T.load[0] > 0 && T.load[1] > 0 && T.load[1] + T.load[2] > 0 && tEnd > T.load[3]) {
        const double period = T.load[1] + T.load[2];
        const double k = std::floor((tEnd - 1e-6 - T.load[3]) / period);
        const double onEdge = T.load[3] + k * period, offEdge = onEdge + T.load[1];
        lastLoadEdge = std::max(lastLoadEdge, offEdge < tEnd ? offEdge : onEdge);
    }
    const double settleT0 = std::max(760., lastLoadEdge + 160.);
    float pG = 0, vG = 0, ibMax = -99, ibMin = 99, pinMin = 99, pinMax = 0, pinLast = NAN;
    std::vector<double> sweepT, scanT;
    bool wasSw = false, wasScan = false;
    const size_t trips0 = g_trips.size(), scans0 = g_scanT.size();
    bool shifted300 = false, shifted450 = false;
    for (double nextTr = 0; tNow() < tEnd;) {
        const double tb = tNow();
        // At 300 s shift unit 1's Vout frame +0.55 V above its pin so even the +200 W sag stays above its old pin
        if (pair && !shifted300 && tb >= 300) shifted300 = true, T.err[0] = {0.55f, 0.55f, 0.55f};
        // pairBuried: at 300 s shift unit 1's Vout +0.60 V idle / +0.40 V active (+0.20 V negative slope over 0..2 A!)
        // so unit 1 floors while unit 2 carries 4 A; at 450 s raise steady load to 9.5 A (> unit 2's 8.3 A PV)
        if (pairBuried && !shifted300 && tb >= 300) shifted300 = true, T.err[0] = {0.60f, 0.40f, 0.40f};
        if (pairBuried && !shifted450 && tb >= 450) shifted450 = true, T.base = 9.5f;
        if (holdEnd >= 0 && tb >= holdEnd && tb < holdEnd + 0.02) {
            mppt.charger.setHolidayOverride(2);
            printf("%9.2f >>> holiday off (partial hold %d)\n", tb, (int) mppt.charger.partialHold());
        }
        wx.apply(tb);
        run(0.02, 0);
        const double dt = tNow() - tb;
        if (tb >= nextG) {
            Peak pk[6];
            float valley[6];
            const int n = pvPeaks(pk, valley);
            pG = 0;
            for (int i = 0; i < n; ++i) if (pk[i].p > pG) pG = pk[i].p, vG = pk[i].v;
            nextG = tb + 1;
        }
        const float vin = g_vconv.getVin(), pPv = vin * g_vconv.pvCurrent(vin);
        for (int k = 0; k < nWin; ++k)
            if (tb >= win[k].t0 && tb < win[k].t1)
                win[k].ePv += pPv * dt, win[k].eG += pG * dt, win[k].wrong += std::fabs(vin - vG) > 5 && pPv < 0.9f * pG ? dt : 0;
        const bool ph = mppt.charger.partialHold(), sw = mppt.isSweeping(), scn = SCAN_ACTIVE();
        if (ph && holdAt < 0) holdAt = tb, printf("%9.2f >>> partial hold\n", tb);
        if (ph && sw && !wasSw) sweepT.push_back(tb), printf("%9.2f >>> sweep in the partial hold\n", tb);
        if (ph && scn && !wasScan) scanT.push_back(tb);
        wasSw = sw, wasScan = scn;
        if (ph && tb >= 300) {
            ibS += T.ibat * dt, ibN += dt, ibMax = std::max(ibMax, T.ibat), ibMin = std::min(ibMin, T.ibat);
            ahIn += std::max(0.f, T.ibat) * dt / 3600, tIb1 += T.ibat > 1 ? dt : 0;
            const float pin = mppt.charger.Vout_max();
            pinMin = std::min(pinMin, pin), pinMax = std::max(pinMax, pin);
            if (!std::isnan(pinLast)) pinPath += std::fabs(pin - pinLast);
            pinLast = pin;
            if (pair) {
                const float i1 = g_vconv.getIoutAvg();
                if (tb >= 450 && tb < 590) pairFloorS += i1 * dt, pairFloorN += dt;
                if (tb >= 660 && tb < 890) pairWake1S += i1 * dt, pairWake1N += dt;
                if (tb >= 1260 && tb < 1490) pairWake2S += i1 * dt, pairWake2N += dt;
            }
            if ((windup || shadeCap) && tb >= settleT0) {
                dynSettleN += dt, dynSettleS += T.ibat * dt;
                dynIbMin = std::min(dynIbMin, T.ibat), dynIbMax = std::max(dynIbMax, T.ibat);
                dynInit = true;
            }
            if (pairDyn || pairBuried) {
                const float i1 = g_vconv.getIoutAvg();
                if (pairDyn && tb >= 480 && tb < 590) pairWake1S += i1 * dt, pairWake1N += dt;
                if (pairBuried && tb >= 350 && tb < 445) pairFloorS += i1 * dt, pairFloorN += dt;
                if (pairBuried && tb >= settleT0) pairWake1S += i1 * dt, pairWake1N += dt;
                if (tb >= settleT0) {
                    dynSettleN += dt;
                    dynIbMin = std::min(dynIbMin, T.ibat), dynIbMax = std::max(dynIbMax, T.ibat);
                    const uint16_t minPwm = mppt.converter.getCtrlOnPwmMin() + std::max<uint16_t>(8, mppt.converter.pwmCtrlMax / 256);
                    const bool auth1 = !mppt.converter.disabled() && mppt.converter.getCtrlOnPwmCnt() > minPwm;
                    if (dynInit && auth1 != dynWasAuth) ++dynAuthFlips;
                    dynWasAuth = auth1, dynInit = true;
                }
            }
        }
        if (tb >= nextTr) {
            printf("%8.0f cell %.3f ibat %6.1f bus %6.3f load %4.1f | Vin %5.1f Ppv %6.1f GMPP %5.1f V %6.1f W | out %5.1f A"
                   " Vmax %6.3f %-11s %s\n", tb, T.vcell, T.ibat, g_vconv.getVout(), T.iload, vin, pPv, vG, pG,
                   g_vconv.getIoutAvg(), mppt.charger.Vout_max(), modeStr(), ph ? "partial" : topState(&mppt.charger));
            nextTr += trEvery;
        }
    }
    g_tickHook = nullptr, g_simSenseHook = g_topPrevSense;
    size_t nMoved = 0, nScanV = 0;
    for (size_t i = scans0; i < g_scanT.size(); ++i) ++nScanV, nMoved += g_scanT[i].second == 'm';
    std::string st, ss;
    for (double t: sweepT) st += (st.empty() ? "" : " ") + std::to_string((int) t);
    for (double t: scanT) ss += (ss.empty() ? "" : " ") + std::to_string((int) t);
    printf("\n== PARTIAL %s: hold from %.0f s, %zu sweeps in the hold [%s], %zu scans in the hold [%s], %zu scan verdicts"
           " (%zu moved), trips %zu [%s]\n", name.c_str(), holdAt, sweepT.size(), st.c_str(), scanT.size(), ss.c_str(), nScanV,
           nMoved, g_trips.size() - trips0, tripCauses(trips0).c_str());
    static const char *wn[] = {"before the shade", "shade, in the hold", "after the hold"};
    for (int k = 0; k < nWin; ++k)
        printf("== PARTIAL %s: %.0f..%.0f s (%s): harvest %.1f %% of GMPP (%.2f of %.2f Wh), wrong peak %.0f s\n",
               name.c_str(), win[k].t0, win[k].t1, nWin > 1 ? wn[k] : "from 300 s", win[k].eG > 0 ? 100 * win[k].ePv / win[k].eG : 0.,
               win[k].ePv / 3600, win[k].eG / 3600, win[k].wrong);
    printf("== PARTIAL %s: in the hold from 300 s: ibat mean %.2f A min %.1f max %.1f, %.0f s above 1 A, %.3f Ah charged;"
           " Vout pin %.3f..%.3f V, path %.2f V; end %s, %.2f Ah since full\n", name.c_str(), ibN > 0 ? ibS / ibN : NAN, ibMin,
           ibMax, tIb1, ahIn, pinMin, pinMax, pinPath, mppt.charger.partialHold() ? "partial" : topState(&mppt.charger),
           mppt.charger.batSt.coulombCounter.deficit());
    bool ok = holdAt >= 0 && holdAt < 60;
    std::string why = ok ? "" : "no partial hold within 60 s";
    auto need = [&](bool c, const char *w) { if (!c) ok = false, why += why.empty() ? w : std::string(", ") + w; };
    need(g_trips.size() == trips0, "trips");
    if (sun) need(sweepT.empty() && scanT.empty(), "sweep or scan with the Vout limiter holding");
    if (sun) need(ibN > 0 && std::fabs(ibS / ibN) <= 0.5, "mean pack current off the hold target by > 0.5 A");
    if (shade) need(win[1].eG > 0 && win[1].ePv >= 0.9 * win[1].eG, "shade window harvest < 90 % (stays on the plateau)");
    // the load steps alone charge 1.13 Ah with no sweep or scan in the hold
    // a load step can abort a scan; a flapping gate aborts nearly all (~30 in the hold)
    if (steps) need(!scanT.empty() && scanT.size() - std::min(nScanV, scanT.size()) <= std::max<size_t>(1, scanT.size() / 4),
                    "no scan, or most scans aborted (gate flapping)");
    if (steps) need(ahIn <= 1.25, "more than 1.25 Ah charged in the hold");
    if (windup || shadeCap) {
        const double sMean = dynSettleN > 0 ? dynSettleS / dynSettleN : 99.;
        printf("== PARTIAL %s: settle %.0f..%.0f s (%.0f s): ibat mean %.2f A (%.2f..%.2f A)\n",
               name.c_str(), settleT0, tEnd, dynSettleN, sMean, dynIbMin, dynIbMax);
        need(pinMax <= 26.85f, "authoritative partial-hold pin wound up past 26.85 V");
        if (windup) need(ahIn <= 0.15 && tIb1 <= 75., "excessive sun-return overcharge after 600 s weak-PV discharge");
        if (shadeCap) need(nMoved >= 1 && ahIn <= 0.10, "PeakScan did not take the Vout-capped lower-Vin basin");
        need(dynInit && dynSettleN >= 60. && std::fabs(sMean) <= 0.30 && dynIbMin >= -0.60f && dynIbMax <= 0.35f,
             "did not settle back into the 0 A hold band");
    }
    if (pair) {
        const double iFloor = pairFloorN > 0 ? pairFloorS / pairFloorN : 99.;
        const double iW1 = pairWake1N > 0 ? pairWake1S / pairWake1N : 0.;
        const double iW2 = pairWake2N > 0 ? pairWake2S / pairWake2N : 0.;
        printf("== PARTIAL %s: unit 1 Iout: yielded %.2f A (450..590 s), wake 1 %.2f A (660..890 s), wake 2 %.2f A"
               " (1260..1490 s)\n", name.c_str(), iFloor, iW1, iW2);
        need(iFloor < 0.15, "unit 1 did not yield while unit 2 covered the base load");
        need(iW1 >= 2.0 && iW2 >= 2.0, "floored unit 1 failed to wake onto the bus under load steps");
        need(ibN > 0 && std::fabs(ibS / ibN) <= 0.5, "pair mean pack current off the hold target by > 0.5 A");
    }
    if (pairDyn || pairBuried) {
        const double iW = pairWake1N > 0 ? pairWake1S / pairWake1N : 0.;
        const double iFloor = pairFloorN > 0 ? pairFloorS / pairFloorN : 99.;
        printf("== PARTIAL %s: unit 1 Iout %.2f A%s; settle %.0f..%.0f s (%.0f s): ibat %.2f..%.2f A,"
               " authority flips %d\n", name.c_str(), iW,
               pairBuried ? (" (yielded " + std::to_string(iFloor).substr(0, 4) + " A at 350..445 s)").c_str() : " (480..590 s)",
               settleT0, tEnd, dynSettleN, dynIbMin, dynIbMax, dynAuthFlips);
        need(dynInit && dynSettleN >= 60. && dynIbMin <= dynIbMax, "settling window unevaluable (< 60 s after last load transition)");
        if (pairBuried) need(iFloor < 0.15, "unit 1 did not yield at 350..445 s before 9.5 A load");
        need(iW >= 0.8, "unit 1 did not supply the required load share");
        need(dynAuthFlips == 0 && dynIbMin >= -0.35f && dynIbMax <= 0.35f,
             "load-dependent Vout offset hunted in the settling window");
    }
    printf("== PARTIAL %s: %s%s%s\n", name.c_str(), ok ? "PASS" : "FAIL", ok ? "" : ": ", why.c_str());
    return ok ? 0 : 1;
}

static int runCvHold(const std::string &name, const std::string &sc) {
    if (sc != "cv-hold-pair" && sc != "cv-hold-pair-lag" && sc != "cv-hold-pair-phase0" && sc != "cv-hold-offset" &&
        sc != "cv-hold-gap" && sc != "cv-hold-gap-plain" &&
        sc != "cv-hold-load" && sc != "cv-hold-reboot" && sc != "cv-hold-mask" && sc != "cv-hold-day" &&
        sc != "cv-hold-regap" && sc != "cv-hold-recloud" && sc != "cv-hold-recloud-early" && sc != "cv-hold-reboot-full" &&
        sc != "cv-hold-reboot-late" && sc != "cv-hold-restore-late" && sc != "cv-hold-restore-race" &&
        sc != "cv-hold-ripple" && sc != "cv-hold-ripple-solo" && sc != "cv-hold-dawn-full" &&
        sc != "cv-hold-dawn-full-idle" && sc != "cv-hold-dawn-full-offset" && sc != "cv-hold-stale-full" &&
        sc != "cv-hold-stale-full-offset" && sc != "cv-hold-stale-bulk" && sc != "cv-hold-stale-drain" &&
        sc != "cv-hold-stale-reboot" && sc != "cv-hold-stale-dod" &&
        sc != "cv-hold-stale-sag" && sc != "cv-hold-stale-knee" && sc != "cv-hold-stale-knee-cverr" &&
        sc != "cv-hold-stale-restore") {
        printf("unknown scenario %s\n", sc.c_str());
        return 1;
    }
    static TopBus top;
    g_top = &top;
    auto &T = top;
    topOfCharge(T.pack);
    if (const char *e = getenv("SIM_BASE_A")) T.base = atof(e);
    const float wBase = T.base * 27.f; // the base load at a nominal bus [W]: event loads below keep their ibat
    T.bms.phaseI = 1.3f, T.bms.phaseC = 5.1f, T.bms.qV = 0.001f;
    // cv-hold-pair-lag: the same pair fixture, cell phase 4 s, the BMS ibat frame one frame (4 s) late
    if (sc == "cv-hold-pair-lag") T.bms.phaseC = 4.f, T.bms.lagI = true;
    if (sc == "cv-hold-pair-phase0") T.bms.phaseC = 0.f;
    const bool rip = sc == "cv-hold-ripple" || sc == "cv-hold-ripple-solo", solo = sc == "cv-hold-ripple-solo";
    if (rip) T.rip = 0.8f;
    if (solo) T.boot2 = 1e9;
    if (const char *e = getenv("SIM_RIPPLE")) T.rip = atof(e);
    if (const char *e = getenv("SIM_RIPPLE_P")) T.ripP = atof(e);
    double tEnd = 3600, rebootAt = -1;
    if (sc == "cv-hold-offset") tEnd = 5400, T.err[1] = {0, -0.15f, -0.9f};
    if (sc == "cv-hold-gap") T.gap[0] = 1800, T.gap[1] = 200;
    const bool gapPlain = sc == "cv-hold-gap-plain";
    if (gapPlain) T.bal = false;
    if (sc == "cv-hold-load") T.load[0] = 900, T.load[3] = 1200;
    if (sc == "cv-hold-reboot") rebootAt = 1200;
    const bool full2 = sc == "cv-hold-reboot-full" || sc == "cv-hold-reboot-late";
    if (full2) T.bal = false, T.err[1] = {0, -0.3f, -0.9f}, tEnd = 4000;
    if (sc == "cv-hold-reboot-late") T.mqttS = 25;
    // cv-hold-stale-full: fry/flat 2026-12-06, both terminated, then no BMS frames for 2400 s from 60 s after the latch,
    // house load 8 A, unit 2's Vout reads 0.9 V low alone (flat) and vout_offset_max covers it: the pack must not charge
    const bool staleDrain = sc == "cv-hold-stale-drain", staleDod = sc == "cv-hold-stale-dod",
               staleSag = sc == "cv-hold-stale-sag";
    if (staleDod) T.gapCellsOnly = true, T.err[0] = {1.5f, 0.f, 0.f}; // unit 1 reads 1.5 V high idle: no Vout release
    const bool staleReboot = sc == "cv-hold-stale-reboot", staleRestore = sc == "cv-hold-stale-restore";
    const bool staleTop = sc == "cv-hold-stale-full" || sc == "cv-hold-stale-full-offset" || staleDrain || staleReboot || staleRestore ||
                          staleDod || staleSag;
    int staleRel = 0, staleRehold = 0;
    uint8_t staleSt = 0;
    if (staleTop) T.bal = false, T.err[1] = {0, -0.3f, -0.9f}, tEnd = 1e6,
                  T.base = getenv("SIM_BASE_A") ? T.base : 8.f;
    double staleMax = 0, staleIb = 0, staleN = 0;
    const bool staleBulk = sc == "cv-hold-stale-bulk";
    bool staleOff = false, staleOff2 = false;
    if (staleBulk) {
        topOfCharge(T.pack, -130.f);
        T.bal = false, T.gap[0] = 300, T.gap[1] = 900, tEnd = 1300;
    }
    const bool knee = sc == "cv-hold-stale-knee" || sc == "cv-hold-stale-knee-cverr";
    if (knee) T.gap[0] = 30, T.gap[1] = 1000, tEnd = 1200;
    if (sc == "cv-hold-stale-knee-cverr") T.err[1].cv = -0.8f; // reads 0.8 V low while its Vout cap limits it
    double kneeVmax = 0, kneeIb = 0, kneeN = 0, kneeI[2][2] = {}, kneeIn[2] = {};
    float kneeCell = 0;
    // cv-hold-restore-*: unit 1 (the full controller) soft-reset 10 s ago with a kept latch (full 120 s ago), its boot
    // sweep runs, BMS frames from 25 s: the latch returns while it converts; unit 2 stays down. -race: BMS frames from
    // the start, the latch returns mid-sweep, and an RT update runs inside every shutdown (after the PWM disable, before the
    // backoff), as the other core may
    const bool rest1 = sc == "cv-hold-restore-late" || sc == "cv-hold-restore-race";
    // no house load: a discharging pack starts a full unit (cv-hold-dawn-full)
    if (rest1) T.bal = false, T.err[0] = {0, -0.3f, -0.9f}, T.mqtt1 = 25, T.seed1 = true, T.boot2 = 1e9, tEnd = 900,
               T.base = getenv("SIM_BASE_A") ? T.base : 0.f;
    // cv-hold-dawn-full: fry/flat 2026-12-02, unit 1 kept its latch overnight (restored from RTC, full 2 h ago), the
    // pack below float (~3.33 V), the house load on it; dawn from 300 s (Voc 8 -> 70 V, light to 30 %). It must start
    // and cover the load, pack current ~0. -idle: no load, it stays off (no sweep into the full pack). -offset: the
    // pack just below float (~3.34 V), unit 1's Vout reads 0.9 V low alone (flat): the current limit, not the pin, holds it
    const bool dawn = sc == "cv-hold-dawn-full" || sc == "cv-hold-dawn-full-idle" || sc == "cv-hold-dawn-full-offset";
    if (dawn) {
        topOfCharge(T.pack, sc == "cv-hold-dawn-full-offset" ? -10.f : -50.f);
        if (sc == "cv-hold-dawn-full-offset") T.err[0] = {0, -0.3f, -0.9f};
        T.bal = false, T.seed1 = true, T.boot2 = 1e9, tEnd = 2400;
        if (sc == "cv-hold-dawn-full-idle" && !getenv("SIM_BASE_A")) T.base = 0;
    }
    if (sc == "cv-hold-restore-race") {
        T.mqtt1 = 0, T.bms.phaseC = 0;
        static bool in = false;
        g_simShutdownOffSeam = [] { if (!in) in = true, mppt.update(), in = false; };
    }
    double fullBoot = -1, fullBack = -1, ibatSum = 0, ibatN = 0;
    bool fullHold = false;
    // a load takes the PV current (ibat ~1 A): the line crosses low, far below cv_eoc, but no hold starts; it ends
    if (sc == "cv-hold-mask") tEnd = 2400, T.load[0] = std::max(1080 - wBase, 0.f), T.load[1] = 900, T.load[2] = 1e5f;
    const bool day = sc == "cv-hold-day";
    if (day) { // 70 Ah below the fit's ah 0 (2026-11-23 09:00, ~80 % SoC by the BMS)
        topOfCharge(T.pack, -70.f);
        T.bal = false, T.loadW = 0, tEnd = 16000;
    }
    // re-entries (fry + flat 2026-11-25): the hold left mid-run, then PV well above the hold current. The fit rebuilds
    // the polarization 2-3x slower than the field did after these rests (lfp-pack-test), so: tauP x 0.35, the pack 5 Ah
    // above the fit's ah 0 (hold ~5 A), 700 W per unit; the BMS cell frames at the measured MQTT intervals.
    // regap: no BMS frames for 280 s from 800 s (the stale pause from 980 s); recloud: light to 5 % from 800 s for
    // 300 s, back over 200 s. recloud-early: the cloud at 300 s, the fit's tauP, while the cell still comes down
    // from the entry peak. The entry peak at 2 x 700 W is not checked: 3.535 V with tauP x 0.35, which overstates
    // the build-up from bulk (11-25 replay: +86 mV at the cloud), 3.513 V with the fit's tauP (cv-hold-pair checks
    // the entry at ~2 x 20 A).
    static constexpr float CYC_C[] = {12.5f, 8.8f, 11.4f, 3.9f, 12.1f};
    const bool reEarly = sc == "cv-hold-recloud-early", recloud = reEarly || sc == "cv-hold-recloud";
    const bool re = recloud || sc == "cv-hold-regap";
    double evAt = -1, evLen = 0;
    if (re) {
        topOfCharge(T.pack, 5.f);
        if (!getenv("SIM_PACK_TAU") && !reEarly) T.pack.tauP *= 0.35f;
        T.pv = 700, T.bms.cycC = CYC_C, T.bms.nCyc = 5, tEnd = reEarly ? 3000 : 2400, evAt = reEarly ? 300 : 800;
        if (const char *e = getenv("SIM_RE_AT")) evAt = atof(e);
        if (sc == "cv-hold-regap") T.gap[0] = evAt, T.gap[1] = evLen = 280;
    }
    float rc[3] = {300, 200, .05f}; // cv-hold-recloud: s at the low, s back, light at the low
    if (const char *e = getenv("SIM_RECLOUD")) sscanf(e, "%f,%f,%f", rc, rc + 1, rc + 2);
    if (recloud) evLen = 15 + rc[0];
    if (const char *e = getenv("SIM_PACK_A0")) {
        const float tau = T.pack.tauP;
        topOfCharge(T.pack, atof(e));
        T.pack.tauP = tau;
    }
    if (const char *e = getenv("SIM_T")) tEnd = atof(e);
    if (const char *e = getenv("SIM_PV_W")) T.pv = atof(e);
    if (const char *e = getenv("SIM_LOAD")) sscanf(e, "%f,%f,%f,%f", T.load, T.load + 1, T.load + 2, T.load + 3);
    if (const char *e = getenv("SIM_BMS_GAP")) sscanf(e, "%lf,%lf,%lf,%lf", T.gap, T.gap + 1, T.gap + 2, T.gap + 3);
    if (const char *e = getenv("SIM_REBOOT_AT")) rebootAt = atof(e);
    if (const char *e = getenv("SIM_IBAT_NOISE")) T.bms.noiseI = atof(e);
    static float cellDt[8];
    if (const char *e = getenv("SIM_CELL_DT")) { // s[,s..][@t]: cell frame intervals (cycled) from t (default 0)
        int n = 0;
        for (char *q = (char *) e; n < 8 && *q && *q != '@';) {
            cellDt[n++] = strtof(q, &q);
            if (*q == ',') ++q;
        }
        if (const char *at = strchr(e, '@')) T.bms.tC2 = atof(at + 1);
        T.bms.cycC2 = cellDt, T.bms.nCyc2 = n;
    }
    if (const char *e = getenv("SIM_BMS")) {
        int lag = 0;
        sscanf(e, "%f,%f,%d", &T.bms.phaseI, &T.bms.phaseC, &lag);
        T.bms.lagI = lag;
    }
    for (const char *e = getenv("SIM_VOUT_ERR"); e && *e;) { // u:idle,both,alone[;u:...]
        int u = 0;
        VoutErr v;
        if (sscanf(e, "%d:%f,%f,%f", &u, &v.idle, &v.both, &v.alone) == 4 && (u == 1 || u == 2)) T.err[u - 1] = v;
        e = strchr(e, ';');
        if (e) ++e;
    }
    const float R = T.rBus + LfpPack::N * T.pack.r0;
    Wx wx; // unit 1's PV: fry's string
    wx.voc = 80, wx.k = 0.86f, wx.pClear = T.pv, wx.vbat = T.pack.emf(), wx.rbat = R;
    if (dawn) wx.vocT = {{0, 8}, {300, 8}, {600, 70}}, wx.cloud = {{0, 1e-4f}, {300, 1e-4f}, {1500, 0.3f}};
    wx.init();
    wx.apply(0);
    if (rest1 || dawn) {
        g_hostRtcUs = (uint64_t) ((tNow() + 1000) * 1e6);
        const uint64_t saved = g_hostRtcUs - wallClockUs() - 10'000'000ULL;
        auto &r = T.rtc1;
        r.magic = ChargerRtc::MAGIC, r.fullAgeS = dawn ? 7200 : 120, r.bmsRef = 240.f, r.sum = r.checksum();
        r.bmsOff = 0, r.offSum = r.offChecksum();
        r.rtcLo = (uint32_t) saved, r.rtcHi = (uint32_t) (saved >> 32), r.termSum = r.termChecksum();
        T.q1.ah = 240.f, T.q1.off = 0, T.q1.t = saved, T.q1.sum = T.q1.checksum();
        mppt.charger.attachRtc(&T.rtc1, &T.q1);
    }
    mppt.charger.beginMqtt(ConfFile{{"cell_voltages_max_topic", "bms"}});
    if (T.bal) mppt.charger.balanceNow();
    g_topPrevSense = g_simSenseHook, g_simSenseHook = topSense;
    T.last = tNow(), g_tickHook = topTick;
    g_verbose = getenv("SIM_V") != nullptr;
    const double trEvery = getenv("SIM_TR") ? atof(getenv("SIM_TR")) : 60;
    const auto &P = mppt.charger.params;
    const float eoc = P.cv_eoc, ceil = P.cv_ceiling;
    printf("# %s: %u cells, unit PV %.0f W, R %.0f mOhm, cv_eoc %.3f, ceiling %.3f, %.0f s; Vout error unit 1 %.2f/%.2f/%.2f,"
           " unit 2 %.2f/%.2f/%.2f V; base load %.1f A, load %.0f W %.0f/%.0f s from %.0f s; BMS gaps %.0f+%.0f %.0f+%.0f s;"
           " reboot at %.0f s\n", name.c_str(), (unsigned) P.n_cells, T.pv, R * 1e3f, eoc, ceil, tEnd, T.err[0].idle,
           T.err[0].both, T.err[0].alone, T.err[1].idle, T.err[1].both, T.err[1].alone, T.base, T.load[0], T.load[1],
           T.load[2], T.load[3], T.gap[0], T.gap[1], T.gap[2], T.gap[3], rebootAt);
    double holdAt = -1, gapEnd = T.gap[0] >= 0 ? T.gap[0] + T.gap[1] : -1, resumeAt = -1;
    float peak = 0, entry = 0, lo = 9, hi = 0;
    bool wasTerm[2] = {}, paused[2] = {};
    std::vector<std::string> latches;
    unsigned nCeil = 0;
    double peakAt = -1, overS = 0; // run peak time, time with the cell at or above the ceiling [s]
    unsigned nSweep = 0;
    double lowS = 0;
    bool wasSweep = false;
    float win[50], peak1 = 0;
    unsigned nWin = 0;
    // cv-hold-day: the day's clouds (start, s, light) and loads (start, s, W) until the cell reaches the band
    struct Ev { double t, len; float v; };
    static constexpr Ev clouds[] = {{500, 120, .15f}, {1300, 300, .10f}, {2100, 60, .20f}, {2900, 180, .12f},
                                    {3700, 240, .18f}, {4600, 90, .10f}, {5400, 150, .15f}, {6300, 270, .12f}};
    static constexpr Ev loads[] = {{800, 120, 900}, {1800, 60, 900}, {2400, 300, 900}, {3300, 90, 900},
                                   {4200, 180, 900}, {5000, 60, 900}, {5900, 240, 900}};
    const float pv0 = T.pv, band = eoc - P.cv_hold_band;
    double tGap = -1, tE1 = -1, tE2 = -1, endAt = -1, firstHold = -1;
    bool wasHold[2] = {}, early = false;
    double restAt = -1, onS = 0, restSum = 0, restN = 0, dawnOn = -1, dawnSum = 0, dawnN = 0, dawnTerm = 0, mtNight = 0, mtDark = 0;
    unsigned dawnSweeps = 0;
    double nextMt = 0, gapCv = 0, gapFl = 0; // gap*: mode time (s) booked during unit 1's stale pause
    float dawnPeak = 0;
    float restPeak = -99;
    float peakHold = 0;
    double i1Sum = 0, i2Sum = 0, iN = 0; // unit 1 / 2 output current in the hold from hold + 300 s
    std::vector<std::string> holds;
    float cl[4] = {-1, 0, 1, 15}; // SIM_CLOUD=t,len,light,ramp s: one cloud on both units' PV
    if (const char *e = getenv("SIM_CLOUD")) sscanf(e, "%f,%f,%f,%f", cl, cl + 1, cl + 2, cl + 3);
    if (day || re || cl[0] >= 0) wx.cloud = {{0.f, 1.f}};
    float reMin = 9, rePeak = 0, reIhold = 0;
    double reBand = -1, reMinAt = -1;
    int reN = 0;
    struct { // == CVFILT: unit 1 output energy / charge, its plant Iout over its limit, cell time over cv_eoc (+15 mV)
        double e, q, tIo, ios, tC15, tC;
        float io;
    } cf{};
    const size_t trips0 = g_trips.size();
    for (double nextTr = 0; tNow() < tEnd && (endAt < 0 || tNow() < endAt);) {
        const double tb = tNow();
        if (day) {
            const float aHi = (float) T.pack.ah[0];
            if (tGap < 0 && aHi >= -62.f) {
                tGap = tb, T.gap[2] = tb, T.gap[3] = 200;
                printf("%9.2f >>> BMS gap 200 s (cell %.3f, ah %.1f)\n", tb, T.vcell, aHi);
            }
            if (tE1 < 0 && aHi >= -56.f) { // the field case: cloud + load (ibat ~1 A), unit 2 restarts in it
                tE1 = tb, rebootAt = tb + 30;
                printf("%9.2f >>> cloud 20 %% + 180 W for 300 s, unit 2 restarts at +30 s (cell %.3f, ah %.1f)\n", tb,
                       T.vcell, aHi);
            }
            if (tE1 >= 0 && tE2 < 0 && tb >= tE1 + 300 && T.bms.vcell >= eoc - 0.025f) { // in the approach band
                tE2 = tb, rebootAt = tb;
                printf("%9.2f >>> BMS cell %.3f in the approach band: unit 2 restarts, clear sun from here\n", tb,
                       T.bms.vcell);
            }
            float g = 1, w = 0;
            auto edge = [&](const Ev &e) { // 15 s ramps
                return (float) std::clamp(std::min(tb - e.t, e.t + e.len - tb) / 15.0, 0.0, 1.0);
            };
            if (tE2 < 0) {
                for (auto &c: clouds) g = std::min(g, 1 - (1 - c.v) * edge(c));
                for (auto &l: loads) if (tb >= l.t && tb < l.t + l.len) w = l.v;
            }
            if (tE1 >= 0 && tb < tE1 + 300) g = 1 - 0.8f * edge({tE1, 300, 0}), w = std::max(180 - wBase, 0.f);
            wx.cloud[0].second = g, T.pv = pv0 * g, T.loadW = w;
        }
        if (!day && cl[0] >= 0) {
            const float g = 1 - (1 - cl[2]) * (float) std::clamp(std::min(tb - cl[0], cl[0] + cl[1] - tb) / cl[3], 0.0, 1.0);
            wx.cloud[0].second = g, T.pv = pv0 * g;
        }
        if (recloud) { // 15 s down to rc[2], rc[0] s, rc[1] s back
            const double u = tb - evAt;
            const float g = u < 0 ? 1.f : u < 15 ? 1 - (1 - rc[2]) * (float) (u / 15) : u < 15 + rc[0] ? rc[2]
                            : u < 15 + rc[0] + rc[1] ? rc[2] + (1 - rc[2]) * (float) ((u - 15 - rc[0]) / rc[1]) : 1.f;
            wx.cloud[0].second = g, T.pv = pv0 * g;
        }
        if (re && tb >= evAt) { // after the event: the dip's low, the peak after it, time back at cv_eoc, the hold current
            if (T.vcell < reMin && reBand < 0) reMin = T.vcell, reMinAt = tb;
            if (tb > evAt + evLen) rePeak = std::max(rePeak, T.vcell);
            if (reBand < 0 && tb > evAt + evLen && T.vcell >= eoc - 0.002f) reBand = tb;
            if (tb >= tEnd - 300) reIhold += T.ibat, ++reN;
        }
        if (full2 && fullBoot < 0 && rebootAt < 0 && T.u2 && (bool) mppt.charger.termCond && (bool) T.u2->termCond)
            rebootAt = tb + 120, fullBoot = rebootAt, tEnd = std::min(tEnd, rebootAt + 900);
        if (staleTop && T.gap[0] < 0 && T.u2 &&
            (staleReboot ? mppt.charger.termCond.cvHold() && T.u2->termCond.cvHold()
                         : (bool) mppt.charger.termCond && (bool) T.u2->termCond)) {
            T.gap[0] = tb + 60, T.gap[1] = staleDrain ? 10800 : staleDod || staleSag ? 21600 : 2400, tEnd = T.gap[0] + T.gap[1];
            if (staleReboot) rebootAt = T.gap[0] + 600;
            if (staleRestore) rebootAt = T.gap[0], T.gap[0] += 400, tEnd = T.gap[0] + T.gap[1];
            if (staleSag) { // SIM_SAG=W,on_s,off_s
                T.load[0] = 2000.f, T.load[1] = 2400.f, T.load[2] = 1200.f, T.load[3] = (float) T.gap[0];
                if (const char *e = getenv("SIM_SAG")) sscanf(e, "%f,%f,%f", T.load, T.load + 1, T.load + 2);
            }
        }
        if (staleDrain && T.gap[0] >= 0 && tb >= T.gap[0]) T.base = staleRel ? 8.f : 80.f;
        if (staleTop && T.gap[0] >= 0 && tb >= T.gap[0] + 300) staleMax = std::max(staleMax, (double) T.vcell);
        if ((staleTop || staleBulk) && T.gap[0] >= 0 && tb >= T.gap[0] + (staleBulk ? 200 : 300) && tb < T.gap[0] + T.gap[1])
            staleIb += T.ibat, ++staleN;
        staleOff |= staleFull(mppt.charger) || (T.u2 && staleFull(*T.u2));
        staleOff2 |= T.u2 && T.gap[0] >= 0 && tb >= T.gap[0] && tb < T.gap[0] + T.gap[1] && staleFull(*T.u2);
        if (knee && tb >= T.gap[0] + 60 && tb < T.gap[0] + 170) kneeVmax = std::max(kneeVmax, (double) mppt.charger.Vout_max());
        if (knee && tb >= tEnd - 60) kneeIb += T.ibat, ++kneeN;
        if (knee && tb < T.gap[0] + 170) {
            const int w = tb >= T.gap[0] + 60 ? 1 : tb >= T.gap[0] - 20 && tb < T.gap[0] ? 0 : -1;
            if (w >= 0) kneeI[w][0] += T.ibat - T.i2 + T.iload, kneeI[w][1] += T.i2, ++kneeIn[w];
            if (tb >= T.gap[0]) kneeCell = std::max(kneeCell, T.vcell);
        }
        if (staleDrain || staleDod || staleSag) {
            const uint8_t st = staleFull(mppt.charger) ? 1 : staleSt ? 2 : 0;
            if (staleSt == 1 && st == 2) ++staleRel, printf("%9.2f >>> unit 1 stale-full released, cell %.3f\n", tb, T.vcell);
            if (staleSt == 2 && st == 1) ++staleRehold, printf("%9.2f >>> unit 1 stale-full held off again, cell %.3f\n", tb, T.vcell);
            staleSt = st;
        }
        if (rebootAt >= 0 && tb >= rebootAt) {
            printf("%9.2f >>> unit 2 reboots (cell %.3f, RTC tag %d)\n", tb, T.vcell, (int) T.rtc2.terminated());
            T.u2.reset(), T.st2 = TopBus::DOWN, T.boot2 = tb, T.i2 = 0, wasTerm[1] = wasHold[1] = false, rebootAt = -1;
        }
        wx.apply(tb);
        run(0.02, 0);
        {
            const double dt = tNow() - tb;
            const float io = g_vconv.getIoutAvg(), iLim = std::fmin(mppt.limits.Iout_max, mppt.charger.Iout_max());
            cf.e += g_vconv.getVout() * io * dt, cf.q += io * dt;
            if (!converter.disabled() && io > iLim)
                cf.tIo += io > iLim * 1.02f + 0.1f ? dt : 0, cf.io = std::max(cf.io, io - iLim), cf.ios += (io - iLim) * dt;
            if (T.vcell > eoc + 0.015f) cf.tC15 += dt;
            if (T.vcell > eoc) cf.tC += dt;
        }
        const BatteryCharger *u[2] = {&mppt.charger, T.u2 ? &*T.u2 : nullptr};
        for (int k = 0; k < 2; ++k) {
            if (!u[k]) continue;
            const bool hold = u[k]->termCond.cvHold(), term = (bool) u[k]->termCond;
            const float vh = u[k]->batSt.vcell_high;
            if (hold && !wasHold[k]) {
                const bool low = vh < band;
                early |= low;
                if (firstHold < 0) firstHold = tb;
                char b[96];
                snprintf(b, sizeof b, "unit %d at %.0f s, BMS cell %.3f, ibat %.1f%s", k + 1, tb, vh, T.ibat,
                         low ? " (below the band)" : "");
                holds.emplace_back(b);
                printf("%9.2f >>> hold %s\n", tb, b);
            }
            wasHold[k] = hold;
            if (term && !wasTerm[k] && vh < band && vh < ceil) early = true;
            if (term && !wasTerm[k]) {
                const bool c = u[k]->batSt.vcell_high >= ceil;
                nCeil += c;
                char b[96];
                snprintf(b, sizeof b, "unit %d at %.0f s, BMS cell %.3f%s", k + 1, tb, u[k]->batSt.vcell_high,
                         c ? " (ceiling)" : "");
                latches.emplace_back(b);
                printf("%9.2f >>> latch %s\n", tb, b);
            }
            wasTerm[k] = term;
            if (gapEnd >= 0 && tb >= T.gap[0] && tb < gapEnd + 30) paused[k] |= stalePaused(*u[k]);
        }
        if (gapEnd >= 0 && !dawn && tb >= nextMt) {
            const uint32_t *m = mppt.modeTimeMs();
            const uint32_t cv0 = m[MpptController::MtCv], fl0 = m[MpptController::MtFloat];
            mppt.modeTimeLf((uint32_t) (tb * 1000)), nextMt = tb + 1;
            m = mppt.modeTimeMs();
            if (stalePaused(mppt.charger)) gapCv += (m[MpptController::MtCv] - cv0) * 1e-3, gapFl += (m[MpptController::MtFloat] - fl0) * 1e-3;
        }
        if (full2 && fullBoot >= 0 && tb >= fullBoot) {
            if (fullBack < 0 && u[1] && (bool) u[1]->termCond) fullBack = tb;
            fullHold |= (u[1] && u[1]->termCond.cvHold()) || u[0]->termCond.cvHold();
            ibatSum += T.ibat, ++ibatN;
        }
        if (rest1) {
            if (restAt < 0 && (bool) mppt.charger.termCond) restAt = tb;
            if (restAt >= 0 && tb >= restAt + 5) {
                onS += converter.disabled() ? 0 : 0.02;
                restSum += T.ibat, ++restN, restPeak = std::max(restPeak, T.ibat);
            }
        }
        if (dawn) {
            if (dawnOn < 0 && !converter.disabled()) dawnOn = tb;
            if (tb >= nextMt) {
                uint32_t m0 = 0, m1 = 0;
                for (int i = 0; i < MpptController::MtNum; ++i) m0 += mppt.modeTimeMs()[i];
                mppt.modeTimeLf((uint32_t) (tb * 1000)), nextMt = tb + 1; // loopLF's cadence
                for (int i = 0; i < MpptController::MtNum; ++i) m1 += mppt.modeTimeMs()[i];
                if (converter.disabled() && !mppt.vinStartOk()) mtNight += 1, mtDark += (m1 - m0) * 1e-3;
            }
            onS += converter.disabled() ? 0 : 0.02;
            dawnSweeps += tb >= 300 && mppt.isSweeping() && !wasSweep, dawnPeak = std::max(dawnPeak, T.vcell);
            if (tb >= tEnd - 600) dawnSum += T.ibat, ++dawnN, dawnTerm += (bool) mppt.charger.termCond;
        }
        if (holdAt < 0 && (solo || u[1]) && u[0]->termCond.cvHold() && (solo || u[1]->termCond.cvHold())) holdAt = tb;
        if (gapPlain && holdAt >= 0 && T.gap[0] < 0) T.gap[0] = holdAt + 60, T.gap[1] = 200, gapEnd = T.gap[0] + 200;
        if (holdAt >= 0 && tb >= holdAt + 300) i1Sum += g_vconv.getIoutAvg(), i2Sum += T.i2, ++iN;
        if (firstHold >= 0) peakHold = std::max(peakHold, T.vcell);
        if (day && endAt < 0 && u[1] && (bool) u[0]->termCond && (bool) u[1]->termCond) endAt = tb + 300;
        if (gapEnd >= 0 && resumeAt < 0 && tb >= gapEnd && u[1] && (T.bal ? u[0]->balanceRunning() && u[1]->balanceRunning()
                                                                    : u[0]->termCond.cvHold() && u[1]->termCond.cvHold()))
            resumeAt = tb;
        if (T.vcell > peak) peakAt = tb;
        peak = std::max(peak, T.vcell);
        if (T.vcell >= ceil) overS += 0.02;
        nSweep += mppt.isSweeping() && !wasSweep, wasSweep = mppt.isSweeping();
        if (holdAt >= 0 && tb >= holdAt + 300 && T.vcell < eoc - 0.005f) lowS += 0.02;
        win[nWin++ % 50] = T.vcell; // 1 s of 20 ms steps: the peak held for 1 s
        if (nWin >= 50) peak1 = std::max(peak1, *std::min_element(win, win + 50));
        if (holdAt < 0 || tb < holdAt + 300) entry = peak;
        else lo = std::min(lo, T.vcell), hi = std::max(hi, T.vcell);
        if (tb >= nextTr) {
            printf("%8.0f cell %.3f ibat %6.1f bus %6.3f load %4.1f | 1: %5.1f A lim %5.1f Vmax %6.3f %-6s %-11s | 2: %5.1f A"
                   " lim %5.1f Vmax %6.3f %s\n", tb, T.vcell, T.ibat, g_vconv.getVout(), T.iload, g_vconv.getIoutAvg(),
                   u[0]->Iout_max(), u[0]->Vout_max(), topState(u[0]), modeStr(), T.i2, u[1] ? u[1]->Iout_max() : 0.f,
                   u[1] ? u[1]->Vout_max() : 0.f, topState(u[1]));
            nextTr += trEvery;
        }
    }
    g_tickHook = nullptr, g_simSenseHook = g_topPrevSense;
    std::string ls;
    for (auto &l: latches) ls += (ls.empty() ? "" : "; ") + l;
    printf("\n== CVHOLD %s: both in the hold at %.0f s, cell peak %.3f to hold + 300 s, then %.3f..%.3f, run peak %.3f"
           " (cv_eoc %.3f, ceiling %.3f); %zu latches, %u at the ceiling [%s]\n", name.c_str(), holdAt, entry, lo, hi,
           peak, eoc, ceil, latches.size(), nCeil, ls.c_str());
    printf("== CVHOLD %s: run peak at %.2f s, %.2f s at or above the ceiling, peak held 1 s %.4f, %.2f Ah in\n",
           name.c_str(), peakAt, overS, peak1, T.ah);
    printf("== CVFILT %s: unit 1 out %.3f Wh %.3f Ah, pack %.3f Ah | cell over cv_eoc %.1f s, over cv_eoc + 15 mV %.1f s,"
           " peak %.4f | unit 1 Iout over its limit (> 0.1 A + 2 %%) %.2f s max %.3f A %.4f As | trips %zu [%s]\n", name.c_str(), cf.e / 3600,
           cf.q / 3600, T.ah, cf.tC, cf.tC15, peak, cf.tIo, cf.io, cf.ios, g_trips.size() - trips0, tripCauses(trips0).c_str());
    printf("== CVHOLD %s: %u sweeps, %.2f s with the cell below cv_eoc - 5 mV after the hold + 300 s\n", name.c_str(),
           nSweep, lowS);
    bool ok = true;
    std::string why;
    auto need = [&](bool c, const char *w) { if (!c) ok = false, why += why.empty() ? w : std::string(", ") + w; };
    need(nCeil == 0, "ceiling latch");
    need(peak < ceil, "cell at the ceiling");
    const bool pair = sc == "cv-hold-pair" || sc == "cv-hold-pair-lag" || sc == "cv-hold-pair-phase0" || rip;
    if (rip) {
        const double i1 = iN ? i1Sum / iN : NAN, i2 = iN ? i2Sum / iN : NAN;
        printf("== CVHOLD %s: ripple %.2f V p-p / %.1f s on unit 1's Vout, hold current unit 1 %.2f A, unit 2 %.2f A\n",
               name.c_str(), T.rip, T.ripP, i1, i2);
        if (!solo) need(i1 >= 0.25 * (i1 + i2), "unit 1 < 25 % of the hold current");
    }
    if (pair) {
        need(holdAt >= 0, "no hold");
        need(entry <= eoc + 0.015f, "entry peak > cv_eoc + 15 mV");
        need(lo <= hi, "no steady hold samples");
        need(lo >= eoc - 0.010f && hi <= eoc + 0.010f, "not within +-10 mV");
        need(latches.empty(), "latched");
    }
    if (sc == "cv-hold-load" || sc == "cv-hold-mask") need(holdAt >= 0 && peak <= eoc + 0.015f, "peak > cv_eoc + 15 mV");
    if (re) {
        printf("== CVHOLD %s re-entry: event %.0f+%.0f s, cell low %.3f at %.0f s, peak %.4f after it, back at cv_eoc - 2 mV"
               " %.0f s after the event's end, hold %.1f A over the last 300 s\n", name.c_str(), evAt, evLen, reMin,
               reMinAt, rePeak, reBand < 0 ? -1. : reBand - evAt - evLen, reN ? reIhold / reN : NAN);
        printf("== CVHOLD %s re-entry peak %+.1f mV over cv_eoc, %.1f mV below the ceiling\n", name.c_str(),
               (rePeak - eoc) * 1e3f, (ceil - rePeak) * 1e3f);
        need(holdAt >= 0 && rePeak <= ceil - 0.010f, "re-entry peak > cv_ceiling - 10 mV");
        need(reBand >= 0 && reBand - evAt - evLen <= 1200, "not back at cv_eoc within 1200 s");
    }
    if (sc == "cv-hold-mask") need(holdAt >= T.load[1], "hold entered below the band");
    if (full2) {
        const BatteryCharger *c2 = T.u2 ? &*T.u2 : nullptr;
        const double ib = ibatN ? ibatSum / ibatN : NAN;
        printf("== CVHOLD %s: restart at %.0f s, unit 2 terminated again %.0f s later, hold after it %d, mean ibat %.2f A,"
               " end %s/%s\n", name.c_str(), fullBoot, fullBack < 0 ? -1. : fullBack - fullBoot, (int) fullHold, ib,
               topState(&mppt.charger), topState(c2));
        need(fullBoot >= 0, "no latch on both units");
        need(fullBack >= 0 && fullBack - fullBoot <= 60, "not terminated within 60 s of the restart");
        need(!fullHold, "hold after the restart");
        need(ib <= 0.5, "pack charged after the restart");
        need(c2 && (bool) c2->termCond, "unit 2 not terminated at the end");
    }
    if (staleTop) {
        printf("== CVHOLD %s: BMS gap %.0f..%.0f s, cell max %.3f from gap + 300 s (cv_float %.3f), end %s/%s\n", name.c_str(),
               T.gap[0], T.gap[0] + T.gap[1], staleMax, P.cv_min, topState(&mppt.charger), topState(T.u2 ? &*T.u2 : nullptr));
        need(T.gap[0] >= 0, "no latch on both units");
        if (staleDrain || staleDod || staleSag) need(staleMax <= P.cv_eoc - 0.050f, "cell above cv_eoc - 50 mV without BMS data");
        else need(staleMax <= P.cv_min + 0.010f, "cell above cv_float + 10 mV without BMS data");
        printf("== CVHOLD %s: mean ibat %.2f A from gap + 300 s, releases %d, held off again %d\n", name.c_str(),
               staleN ? staleIb / staleN : NAN, staleRel, staleRehold);
        if (staleDrain || staleSag) need(staleRel >= 1 && staleRehold >= 1, "no idle-Vout release and renewed hold-off");
        if (staleDod) need(staleRel >= 1 && staleRehold >= 1, "no DoD release and renewed hold-off");
        if (staleRestore) need(staleOff2, "unit 2's restored latch released by stale data without a hold-off");
    }
    if (knee) {
        const double ib = kneeN ? kneeIb / kneeN : NAN;
        printf("== CVHOLD %s: unit 1 Vout_max max %.3f V from gap + 60 to + 170 s (Vbat_max %.3f), mean ibat %.2f A over"
               " the last 60 s\n", name.c_str(), kneeVmax, mppt.charger.params.Vbat_max, ib);
        auto m = [&](int w, int u) { return kneeIn[w] ? kneeI[w][u] / kneeIn[w] : NAN; };
        printf("== CVHOLD %s: unit 1/2 current %.1f/%.1f A before the gap, %.1f/%.1f A from gap + 60 to + 170 s, cell max"
               " %.3f V in the gap\n", name.c_str(), m(0, 0), m(0, 1), m(1, 0), m(1, 1), kneeCell);
        need(kneeVmax < mppt.charger.params.Vbat_max - 0.1f, "late cell frame: bulk cap released");
        need(m(1, 1) <= 0.75 * m(0, 1), "late cell frame: unit 2's current not cut");
        need(m(1, 1) >= 1.0, "late cell frame: unit 2 stopped");
        need(ib > 2.0, "no charging after the gap");
    }
    if (staleBulk) {
        const double ib = staleN ? staleIb / staleN : NAN;
        printf("== CVHOLD %s: BMS gap %.0f..%.0f s, mean ibat %.2f A from gap + 200 s, stale-full %d, end %s\n",
               name.c_str(), T.gap[0], T.gap[0] + T.gap[1], ib, (int) staleOff, topState(&mppt.charger));
        need(ib > 2.0, "stopped charging in a bulk BMS gap");
        need(!staleOff, "stale-full hold-off in bulk");
    }
    if (rest1) {
        g_simShutdownOffSeam = nullptr;
        const double ib = restN ? restSum / restN : NAN;
        printf("== CVHOLD %s: unit 1 restored at %.0f s, converter on %.1f s after it (+5 s), mean ibat %.2f A, peak %.1f A,"
               " end %s\n", name.c_str(), restAt, onS, ib, restPeak, topState(&mppt.charger));
        need(restAt >= 0 && restAt <= T.mqtt1 + 15, "unit 1 not restored within 15 s of its BMS data");
        need(onS <= 1, "unit 1 converting after the restore");
        need(ib <= 0.5, "pack charged after the restore");
        need((bool) mppt.charger.termCond, "unit 1 not terminated at the end");
    }
    if (dawn) {
        const double ib = dawnN ? dawnSum / dawnN : NAN;
        printf("== CVHOLD %s: base load %.1f A, unit 1 on at %.0f s (%.0f s on), %u sweeps from dawn, mean ibat %.2f A"
               " over the last 600 s (terminated %.0f %% of it), cell peak %.3f, %.2f Ah into the pack, end %s\n",
               name.c_str(), T.base, dawnOn, onS, dawnSweeps, ib, dawnN ? 100 * dawnTerm / dawnN : 0., dawnPeak, T.ah,
               topState(&mppt.charger));
        const uint32_t *mt = mppt.modeTimeMs();
        double mtSum = 0;
        std::string mts;
        for (int i = 0; i < MpptController::MtNum; ++i) {
            mtSum += mt[i] * 1e-3;
            mts += std::string(" ") + MpptController::modeBucketNames[i] + "=" + std::to_string(mt[i] / 1000);
        }
        printf("== CVHOLD %s: Mode time:%s s\n", name.c_str(), mts.c_str());
        need(mtSum >= 1800, "mode time missed the morning (< 1800 s)");
        printf("== CVHOLD %s: %.0f s off without input, %.0f s of it counted\n", name.c_str(), mtNight, mtDark);
        need(mtNight >= 10 && mtDark == 0, "mode time counted while off without input (a pending sweep at night)");
        if (T.base <= 0) need(mt[MpptController::MtFloat] * 1e-3 >= 0.95 * mtSum, "idle full pack not counted as float");
        const uint32_t ms0 = (uint32_t) (tEnd * 1000);
        mppt.modeTimeBoot(false), mppt.modeTimeLf(ms0 + 20000);
        double mtKept = 0;
        for (int i = 0; i < MpptController::MtNum; ++i) mtKept += mt[i] * 1e-3;
        need(mtKept >= mtSum, "mode time lost across a restart");
        mppt.modeTimeBoot(true);
        const auto modeSumMs = [] {
            const uint32_t *counts = MpptController::modeTimeMs();
            uint32_t sum = 0;
            for (int i = 0; i < MpptController::MtNum; ++i) sum += counts[i];
            return sum;
        };
        need(modeSumMs() == 0, "corrupt RTC copy shown before the first sample");
        const auto wall = std::time(nullptr);
        std::tm midnight = *std::localtime(&wall);
        ++midnight.tm_mday;
        midnight.tm_hour = midnight.tm_min = midnight.tm_sec = 0;
        midnight.tm_isdst = -1;
        const auto boundary = std::mktime(&midnight);
        mppt.modeTimeLf(UINT32_MAX - 499, boundary - 3, true);
        need(modeSumMs() == 0, "mode time kept from a corrupt RTC copy");
        mppt.modeTimeLf(500, boundary - 2, true);
        need(modeSumMs() == 1000, "mode time lost at uptime wrap");
        mppt.modeTimeBoot(false);
        mppt.modeTimeLf(5, boundary - 1, false);
        need(modeSumMs() == 1000, "night restart cleared the same day's mode time");
        mppt.modeTimeLf(1005, boundary, false);
        need(modeSumMs() == 0, "mode time did not reset at midnight without PV");
        SolarNightRtc night{};
        constexpr uint32_t hourMs = 3600000;
        auto nightSample = [&](uint32_t uptime, uint32_t elapsed, bool pv) {
            const SolarNightSample rtc{(uint64_t(elapsed) + 1) * 1000, 1.f, true};
            mppt.modeTimeLf(uptime, 0, pv, rtc, &night);
        };
        nightSample(2005, 0, true);
        nightSample(3005, 1000, false);
        nightSample(3005 + 3 * hourMs, 1000 + 3 * hourMs, false);
        mppt.modeTimeBoot(false);
        nightSample(500, 1500 + 3 * hourMs, false);
        need(modeSumMs() == 1000, "warm boot reset mode time halfway through a clockless night");
        nightSample(3 * hourMs - 1, 999 + 6 * hourMs, false);
        need(modeSumMs() == 1000, "mode time reset before six hours of clockless darkness");
        nightSample(3 * hourMs, 1000 + 6 * hourMs, false);
        need(modeSumMs() == 0, "clockless mode time missed the dark interval before a warm boot");

        // Yesterday's four seconds, then two clockless boots producing at dawn.
        // SNTP arrives at 08:10 and keeps all six seconds observed on the new day.
        const auto morning = boundary + 8 * 3600 + 10 * 60;
        mppt.modeTimeLf(100, boundary - 3600, true);
        mppt.modeTimeLf(4100, boundary - 3596, true);
        need(modeSumMs() == 4000, "dated mode-time setup failed");
        mppt.modeTimeBoot(false);
        mppt.modeTimeLf(100, 0, true);
        mppt.modeTimeLf(3100, 0, true);
        mppt.modeTimeBoot(false);
        mppt.modeTimeLf(100, 0, true);
        mppt.modeTimeLf(2100, 0, true);
        need(modeSumMs() == 9000, "pending mode time did not survive a second warm boot");
        mppt.modeTimeLf(3100, morning, true);
        need(modeSumMs() == 6000, "morning sync kept yesterday's modes or lost pre-sync minutes");
        mppt.modeTimeBoot(false);
        mppt.modeTimeLf(100, 0, true);
        mppt.modeTimeLf(2100, 0, true);
        mppt.modeTimeLf(3100, morning + 60, true);
        need(modeSumMs() == 9000, "same-date sync lost or duplicated pending mode time");
        need(dawnN && dawnTerm == dawnN, "unit 1 not terminated over the last 600 s");
        need(dawnPeak <= P.cv_min + 0.005f, "cell above cv_float + 5 mV");
        if (T.base > 0) {
            need(dawnOn >= 0, "unit 1 never started");
            need(dawnOn < 0 || dawnOn >= 300, "unit 1 on before dawn");
            need(ib >= -0.5 && ib <= 0.5, "pack current not within +-0.5 A");
        } else {
            need(onS <= 1 && dawnSweeps == 0, "unit 1 started into the full pack");
        }
    }
    if (day) {
        std::string hs;
        for (auto &h: holds) hs += (hs.empty() ? "" : "; ") + h;
        const BatteryCharger *u[2] = {&mppt.charger, T.u2 ? &*T.u2 : nullptr};
        bool fin = u[1] != nullptr;
        for (auto *c: u) fin = fin && ((bool) c->termCond || (c->termCond.cvHold() && c->termCond.cvHoldS() <= P.cv_hold_max_s));
        printf("== CVDAY %s: events gap %.0f s, cloud+load %.0f s, band restart %.0f s; first hold %.0f s, cell peak %.4f"
               " after it (run %.4f); %.1f Ah / %.0f Wh into the pack, %.0f s with the cell >= %.3f, end %s/%s at %.0f s;"
               " holds [%s]\n", name.c_str(), tGap, tE1, tE2, firstHold, peakHold, peak, T.ah, T.wh, T.tTop, band,
               topState(u[0]), topState(u[1]), tNow(), hs.c_str());
        need(!early, "hold or latch below cv_eoc - cv_hold_band");
        need(firstHold >= 0, "no hold");
        need(peakHold <= eoc + 0.015f, "peak > cv_eoc + 15 mV after the hold");
        need(fin, "no latch or hold within cv_hold_max_s at the end");
        printf("== CVDAY %s: %s%s%s\n", name.c_str(), ok ? "PASS" : "FAIL", ok ? "" : ": ", why.c_str());
        return ok ? 0 : 1;
    }
    if (gapEnd >= 0 && !staleBulk && !knee) {
        printf("== CVHOLD %s gap %.0f..%.0f s: paused unit 1 %d, unit 2 %d; both running again at %.0f s\n", name.c_str(),
               T.gap[0], gapEnd, (int) paused[0], (int) paused[1], resumeAt);
        need(paused[0] && paused[1], "no stale pause");
        printf("== CVHOLD %s: mode time during unit 1's pause: float %.0f s, cv %.0f s\n", name.c_str(), gapFl, gapCv);
        need(gapFl > 0 && gapCv == 0, "stale pause not booked as float");
        need(resumeAt >= 0 && resumeAt < gapEnd + 60, "no resume within 60 s");
    }
    if (gapPlain) {
        const BatteryCharger *c2 = T.u2 ? &*T.u2 : nullptr;
        const double f1 = mppt.charger.lastFullUs() * 1e-6, f2 = c2 ? c2->lastFullUs() * 1e-6 : 0;
        printf("== CVHOLD %s: marked full at %.0f / %.0f s, end %s/%s\n", name.c_str(), f1, f2, topState(&mppt.charger),
               topState(c2));
        need(f1 > gapEnd && f2 > gapEnd, "no tail latch after the gap");
    }
    printf("== CVHOLD %s: %s%s%s\n", name.c_str(), ok ? "PASS" : "FAIL", ok ? "" : ": ", why.c_str());
    return ok ? 0 : 1;
}

// scan-static: probe placement of PeakScan::update() against the exact plant's maxima, no closed loop. Grid: n = 4..6
// substrings (string Voc 80 V, SIM_STATIC_N: one n), last k at s (k2 before them at (1 + s) / 2), module Vmpp/Voc kp,
// Voc now vs at the sweep (heating); SIM_STATIC_VARS=a,b: only these variants; "land": the maximum moved to / the global;
// every reachable maximum as the operating point; share variants (weight w on vs0, wn if m0 == n, whi if Vin/m0 >
// vs0, probe factor lo). One STATIC line per case and variant: per target maximum the best probe in its basin
// (dV, read / true power), the decision (move to basin / stay) against the truth.
static int scanStatic() {
    struct Var {
        const char *nm;
        float w, wn, whi, lo, hi = -1;
        bool hiVs = false;
        float up = -1; // m > m0 probes at up x m x share
    };
    const Var vars[] = {{"base", .5f, -1, -1, .97f}, {"A", .5f, 1, -1, .97f}, {"A2", .5f, -1, 1, .97f},
                        {"B94", .5f, -1, -1, .94f}, {"B92", .5f, -1, -1, .92f}, {"C75", .75f, -1, -1, .97f},
                        {"A+B94", .5f, 1, -1, .94f}, {"r0", 0, -1, -1, .97f}, {"vs", 1, -1, -1, .97f},
                        {"D1", .5f, -1, -1, .97f, 1, true}, {"D2", .5f, -1, -1, .97f, 1, false},
                        {"D3", .5f, -1, -1, .97f, 1.03f, true}, {"D2+A", .5f, 1, -1, .97f, 1, false},
                        {"D4", .5f, -1, -1, .97f, 1.03f, false}, {"D5", .5f, -1, -1, .97f, 1.06f, false},
                        {"D6", .5f, -1, -1, .97f, -1, false, 1.03f}, {"D7", .5f, -1, -1, .97f, -1, false, 1.0f},
                        {"u0.980", .5f, -1, -1, .97f, -1, false, 0.98f}, {"u0.990", .5f, -1, -1, .97f, -1, false, 0.99f},
                        {"u1.005", .5f, -1, -1, .97f, -1, false, 1.005f}, {"u1.010", .5f, -1, -1, .97f, -1, false, 1.01f}, {"u1.015", .5f, -1, -1, .97f, -1, false, 1.015f},
                        {"u1.020", .5f, -1, -1, .97f, -1, false, 1.02f}, {"u1.040", .5f, -1, -1, .97f, -1, false, 1.04f},
                        {"u1.050", .5f, -1, -1, .97f, -1, false, 1.05f}};
    // SIM_STATIC_VARS=base,D6,...: only these variants (all by default)
    const char *only = getenv("SIM_STATIC_VARS");
    auto wanted = [&](const char *nm) {
        if (!only) return true;
        const size_t l = strlen(nm);
        for (const char *q = only; (q = strstr(q, nm)); q += l)
            if ((q == only || q[-1] == ',') && (q[l] == ',' || !q[l])) return true;
        return false;
    };
    const float vocS = 80, vMin = 1.05f * 1.18f * 26.6f, margin = 0.03f;
    const bool learned = !getenv("SIM_STATIC_KDEF"); // kVmp from an unshaded sweep, else the 0.82 default
    // n substrings in a string of Voc 80 V; SIM_STATIC_N=6: fry6 only
    const int nOnly = getenv("SIM_STATIC_N") ? atoi(getenv("SIM_STATIC_N")) : 0;
    for (int n = 4; n <= 6; ++n)
    for (float kp: {0.80f, 0.86f})
        for (float drift: {0.02f, 0.f, -0.04f, -0.08f, -0.12f})
            for (int k = 1; k <= std::min(4, n - 1); ++k)
                for (int k2 = 0; k2 <= (k <= 3 ? 1 : 0); ++k2)
                    for (float sh = 0.3f; sh < 0.96f; sh += 0.05f) {
                        float g[6] = {1, 1, 1, 1, 1, 1};
                        if (nOnly && n != nOnly) continue;
                        for (int i = 0; i < n; ++i) g[i] = i >= n - k ? sh : i >= n - k - k2 ? 0.5f * (1 + sh) : 1;
                        // the sweep: unshaded, cold (kVmp learned there)
                        const float ones[6] = {1, 1, 1, 1, 1, 1};
                        g_vconv.setPvExact(true);
                        g_vconv.setPv(6.f, vocS, kp), g_vconv.setPvString(n, ones, nullptr, 0.45f);
                        Peak pk[6];
                        float valley[6];
                        int np = pvPeaks(pk, valley);
                        float kVmp = 0.82f;
                        if (learned && np >= 1 && pk[np - 1].v / vocS > 0.74f && pk[np - 1].v / vocS < 0.86f) kVmp = pk[np - 1].v / vocS;
                        g_vconv.setPv(6.f, vocS * (1 + drift), kp), g_vconv.setPvString(n, g, nullptr, 0.45f);
                        np = pvPeaks(pk, valley);
                        auto basin = [&](float v) {
                            int b = 0;
                            while (b + 1 < np && v > valley[b]) ++b;
                            return b;
                        };
                        auto P = [](float v) { return v * g_vconv.pvCurrent(v); };
                        const float iEnv = g_vconv.pvCurrent(vMin);
                        int iG = -1;
                        for (int i = 0; i < np; ++i) if (pk[i].v >= vMin && (iG < 0 || pk[i].p > pk[iG].p)) iG = i;
                        for (int op = 0; op < np; ++op) {
                            if (pk[op].v < vMin) continue;
                            const float vin = pk[op].v, pw = pk[op].p, vs0 = kVmp * vocS / n;
                            const int m0 = std::clamp((int) std::lround(vin / vs0), 1, n);
                            for (auto &V: vars) {
                                if (!wanted(V.nm)) continue;
                                const float x = m0 == n && V.wn >= 0 ? V.wn : vin / m0 > vs0 && V.whi >= 0 ? V.whi : V.w;
                                const float shr = (1 - x) * vin / (float) m0 + x * vs0;
                                float best = 0, bestV = 0;
                                char buf[300];
                                int o = 0;
                                float dvB[6], rdB[6];
                                for (int i = 0; i < 6; ++i) dvB[i] = NAN, rdB[i] = 0;
                                for (int m = 1; m <= n; ++m) {
                                    const float v = m == n && V.hi > 0 ? V.hi * (float) n * (V.hiVs ? vs0 : shr)
                                                    : m > m0 && V.up > 0 ? V.up * (float) m * shr
                                                                         : V.lo * (float) m * shr;
                                    if (m == m0 || v < vMin || v > 0.95f * vocS ||
                                        (m < m0 && (float) m * shr * iEnv < pw * (1 + margin)))
                                        continue;
                                    const int b = basin(v);
                                    const float rd = P(v) / pk[b].p;
                                    if (b != op && rd > rdB[b]) rdB[b] = rd, dvB[b] = v / pk[b].v - 1;
                                    if (P(v) > best) best = P(v), bestV = v;
                                }
                                const float g0 = best / pw;
                                const int to = g0 > 1 + margin ? basin(bestV) : op;
                                const float gT = pk[iG].p / pw;
                                const char *cls = to == op ? (gT > 1 + margin ? (rdB[iG] > 0 ? "MISS" : "MISS-unprobed") : "ok")
                                                           : to == iG ? "HIT" : pk[to].p > pw ? "PARTIAL" : "WRONG";
                                for (int b = 0; b < np; ++b)
                                    if (b != op && pk[b].v >= vMin)
                                        o += snprintf(buf + o, sizeof buf - o, " %.1fV/%.0fW:%s", pk[b].v, pk[b].p,
                                                      std::isnan(dvB[b]) ? "none" : "");
                                (void) buf;
                                printf("STATIC n %d kp %.2f drift %+.2f k %d k2 %d s %.2f op %d/%d %.1fV m0 %d gT %.3f var %-6s"
                                       " sh %.2f | G dV %+.1f%% read %.3f | %s land %.1fV x%.4f", n, kp, drift, k, k2, sh, op,
                                       np, vin, m0, gT, V.nm, shr, op == iG ? 0.f : 100 * dvB[iG], op == iG ? 1.f : rdB[iG],
                                       cls, pk[to].v, pk[to].p / pk[iG].p);
                                for (int b = 0; b < np; ++b)
                                    if (b != op && pk[b].v >= vMin)
                                        printf(" [%.1fV %.0fW %s%+.1f%% x%.3f]", pk[b].v, pk[b].p, b == iG ? "G " : "",
                                               100 * dvB[b], rdB[b]);
                                printf("\n");
                            }
                        }
                    }
    return 0;
}

static int simMain(int argc, char **argv) {
    std::string sc = argc > 1 ? argv[1] : "sanity";
    g_simLogHook = logHook;
    if (sc == "scan-static") return scanStatic();
    if (const char *e = getenv("SIM_SCAN_LOW")) PeakScan::probeLow = (float) atof(e);
    if (const char *e = getenv("SIM_SCAN_UP")) PeakScan::probeHigh = (float) atof(e);
    if (const char *e = getenv("SIM_SCAN_HEAT")) PeakScan::heatCut = (float) atof(e);
    if (const char *e = getenv("SIM_SCAN_RISE")) PeakScan::riseK = (float) atof(e);
    if (const char *f = getenv("SIM_FINE")) sscanf(f, "%lf,%lf", &g_fineT0, &g_fineT1);
    if (const char *f = getenv("SIM_TTRACE")) sscanf(f, "%lf,%lf", &g_trkT0, &g_trkT1);
    // suffix -p0: limits.conf reverse_current_paranoia=0 (Vout-OV threshold 1.5x instead of 1.03x Vbat_max)
    const bool p0 = sc.size() > 3 && sc.compare(sc.size() - 3, 3, "-p0") == 0;
    const std::string name = sc;
    if (p0) sc.resize(sc.size() - 3);
    if (sc == "rcal-flat") setenv("SIM_RING", "flat", 0), setenv("SIM_ADC_HZ", "1470", 0);
    if (sc == "mc-flat-ramp") setenv("SIM_MC_RAMP", "1", 1);
    // -ton: a plant on-time offset (buck HS -100 ns, boost LS +100 ns) on a coil without DC bias
    if (sc == "mc-flat-ton") setenv("SIM_MC_TON", "-100e-9", 0);
    if (sc == "mc-boost-dark-ton") setenv("SIM_MC_TON", "100e-9", 0), setenv("SIM_MC_K", "0", 0);
    // -f20: the sweep of `measure-coil l0 f=20000` on a 48.6 uH coil (fsw L0 0.95 = 0.92 ohm, under pwm-freq's 1 ohm).
    // Booted at 20 kHz (no runtime change without MCPWM), so coil.conf L0 is 52.7 uH, the least the boot check takes;
    // the rows' peak-current stop is L-free.
    if (sc == "mc-flat-f20" || sc == "mc-boost-dark-f20") {
        setenv("SIM_MC_L", "48.6e-6", 0), setenv("SIM_PLANT", "flat:L=48.6e-6", 0);
        std::string c = "coil.conf:L0=52.7e-6,board.conf:pwm_freq=20000";
        if (const char *e = getenv("SIM_CONF")) c = c + "," + e;
        setenv("SIM_CONF", c.c_str(), 1);
    }
    const bool dcd = sc.rfind("dcd-", 0) == 0, dcdFry = dcd && sc.size() > 4 && !sc.compare(sc.size() - 4, 4, "-fry");
    if (dcdFry) setenv("SIM_RING", "fry-off", 0), setenv("SIM_ADC_HZ", "513", 0);
    if (sc == "mc-flat-ring" || sc == "mc-flat-sync") setenv("SIM_RING", "flat", 0);
    const bool flatTake = sc == "bf-daily-flat" || sc.rfind("mc-flat", 0) == 0 || sc.rfind("bf-flat-ccm", 0) == 0 ||
                          (dcd && !dcdFry) || sc == "sync-off-race";
    if (flatTake) setenv("SIM_RING", "flat-off", 0), setenv("SIM_ADC_HZ", "1469", 0);
    if (sc == "rcal-pv") setenv("SIM_RING", "fry", 0);
    if (sc.rfind("wx-", 0) == 0 && sc.size() > 4 && sc.compare(sc.size() - 4, 4, "-fry") == 0)
        setenv("SIM_RING", "fry-off", 0), setenv("SIM_ADC_HZ", "513", 0);
    if (sc.rfind("wx-", 0) == 0 && sc.size() > 5 && sc.compare(sc.size() - 5, 5, "-flat") == 0)
        setenv("SIM_RING", "flat-off", 0), setenv("SIM_ADC_HZ", "1469", 0);
    const bool psuBoost = sc == "psu-boost-dark" || sc.rfind("psu-boost-cold", 0) == 0, mcBoost = sc.rfind("mc-boost-", 0) == 0;
    if (psuBoost || mcBoost) { // fry in boost: MCPWM timing, its ADC rate and filters, INA226 (Vin, Iin) on the LV side, no HV shunt
        std::string c = "converter.conf:topo=boost,tracker.conf:target_duty_cycle=0,coil.conf:L0=80e-6,"
                        "sensor.conf:lv_v_ch=0,sensor.conf:hv_v_ch=1,sensor.conf:lv_i_ch=3,sensor.conf:lv_i_factor=-1,"
                        "sensor.conf:hv_v_filt_len=20,sensor.conf:lv_v_filt_len=20,sensor.conf:lv_i_filt_len=20,"
                        "limits.conf:lv_i_max=32,board.conf:bflow_bat=1";
        if (sc == "mc-boost-dark-lowf") c += ",board.conf:pwm_freq=21500";
        if (sc == "mc-boost-virt") c += ",sensor.conf:lv_i_ch=255,sensor.conf:hv_i_ch=2"; // Iin from Iout
        if (const char *e = getenv("SIM_CONF")) c = c + "," + e;
        setenv("SIM_CONF", c.c_str(), 1);
        setenv("SIM_ADC_HZ", "513", 0);
        if (!getenv("SIM_DRV")) setenv("SIM_DRV", "mcpwm", 1);
    }
    const bool pvemuBuck = sc == "pvemu-buck";
    if (pvemuBuck) {
        std::string c = "converter.conf:mode=pvemu,converter.conf:pvemu_isc=4,converter.conf:pvemu_voc=38,"
                        "converter.conf:pvemu_k=0.8,charger.conf:vout_max=45,charger.conf:vout_max_fallback=45";
        if (const char *e = getenv("SIM_CONF")) c = c + "," + e;
        setenv("SIM_CONF", c.c_str(), 1);
    }
    const bool cvHold = sc.rfind("cv-hold-", 0) == 0;
    if (sc.rfind("wx-", 0) == 0 || cvHold) setenv("SIM_RING", "fry", 0); // tracker scenarios: a field board's plant
    if (cvHold) { // fry/flat's charger, a balance run
        std::string c = "charger.conf:vout_max=29,charger.conf:vout_max_fallback=26.8,charger.conf:cv_eoc=3.5,"
                        "charger.conf:cv_float=3.35,charger.conf:bat_c=280,charger.conf:iout_max=40,"
                        "charger.conf:cv_hold_max_s=5400,charger.conf:balance_interval=30,charger.conf:balance_hold_s=7200";
        if (sc == "cv-hold-regap" || sc.rfind("cv-hold-recloud", 0) == 0) c += ",charger.conf:bat_c=245"; // the 11-25 pack
        if (sc == "cv-hold-reboot-full" || sc == "cv-hold-reboot-late" || sc.rfind("cv-hold-stale-", 0) == 0)
            c += ",charger.conf:cv_hold_max_s=180,charger.conf:balance_interval=0,charger.conf:bat_c=245";
        if (sc == "cv-hold-stale-full") c += ",charger.conf:vout_offset_max=1.0";
        if (sc == "cv-hold-stale-dod") c += ",charger.conf:recharge_dod=0.05";
        if (sc.rfind("cv-hold-partial-", 0) == 0) // fry 2026-12-12: holiday ceiling 60 %, 6 substrings learned
            c += ",charger.conf:bat_c=245,charger.conf:balance_interval=0,charger.conf:recharge_dod=0.15,"
                 "charger.conf:holiday_charge=0.6,charger.conf:holiday_ibat=7,tracker.conf:pv_substrings=6";
        if (const char *e = getenv("SIM_CONF")) c = c + "," + e;
        setenv("SIM_CONF", c.c_str(), 1);
    }
    if (const char *n = getenv("SIM_NOISE"); n && *n) noiseLoad(n);
    if (const char *e = getenv("SIM_INA_US"); e && atof(e) > 0) {
        g_inaM = std::max<size_t>(1, (size_t) std::lround(atof(e) * 1e-6 / kInaSub));
        if (2 * g_inaM + 1 > g_inaRing.size()) g_inaRing.resize(2 * g_inaM + 1);
        g_simInaStep = inaStep, g_simInaSense = inaSense;
        printf("# INA226 aperture %.0f us (Iout/Vout window means, %zu x %.0f us)\n", atof(e), g_inaM, kInaSub * 1e6);
    }
    if (const char *e = getenv("SIM_VOUT_GLITCH")) {
        static float (*prev)(uint8_t, float) = g_simSenseHook;
        static double t0 = 0, ms = 0, per = 0;
        static float dv = 0;
        sscanf(e, "%lf,%f,%lf,%lf", &t0, &dv, &ms, &per);
        g_simSenseHook = [](uint8_t ch, float x) {
            if (prev) x = prev(ch, x);
            double t = (double) g_simUs * 1e-6 - t0;
            if (per > 0 && t > 0) t = std::fmod(t, per);
            return ch == 1 && t >= 0 && t < ms * 1e-3 ? x + dv : x;
        };
    }
    if (const char *e = getenv("SIM_VOUT_SAW")) {
        static float (*prev)(uint8_t, float) = g_simSenseHook;
        static float amp = 0, per = 80, ph = 0;
        sscanf(e, "%f,%f,%f", &amp, &per, &ph);
        g_simSenseHook = [](uint8_t ch, float x) {
            if (prev) x = prev(ch, x);
            if (ch != 1 || converter.disabled()) return x;
            const float u = (float) converter.getCtrlOnPwmCnt() / per + ph;
            return x + amp * (2 * (u - std::floor(u)) - 1);
        };
    }
    if (const char *f = getenv("SIM_PDUMP")) g_pDump = ::fopen(f, "wb");
    g_liveOffset = sc.rfind("rcal", 0) != 0;
    sc = ringBoardFrom(sc);
    std::vector<std::pair<std::string, std::string>> ov;
    if (sc == "b") ov = {{"pv_isc", "1.6"}};
    if (sc == "c") ov = {{"v_bat", "28.7"}};
    if (sc == "d-noise") ov = {{"noise_vout", "0.03"}, {"vbat_ac_amp", "0.26"}, {"vbat_ac_freq", "100"}};
    if (sc.rfind("shade", 0) == 0) {
        ov = {{"pv_isc", "6.5"}, {"pv_voc", "78"}};
        // shade-cv: battery near the Vout cap with inverter ripple, so the Vout limiter touches now and then
        if (sc == "shade-cv") {
            ov.insert(ov.end(), {{"noise_vout", "0.03"}, {"vbat_ac_amp", "0.26"}, {"vbat_ac_freq", "100"}});
        }
    }
    Wx wx;
    const bool isWx = sc.rfind("wx-", 0) == 0 || sc == "ring-sweep" || sc == "ring-weak";
    if (isWx && !wxScenario(sc, wx)) {
        printf("unknown scenario %s\n", sc.c_str());
        return 1;
    }
    if (sc == "wx-low" || sc == "wx-mid" || sc == "wx-low-slow" || sc.rfind("wx-steady-", 0) == 0)
        ov = {{"noise_iout", sc != "wx-mid" ? "0.02" : "0.04"}, {"noise_vout", "0.03"}};
    if (const char *e = getenv("SIM_NOISE_IOUT"); e && sc.rfind("wx-steady-", 0) == 0) ov[0].second = e;
    if (sc == "wx-calfail")
        ov = {{"noise_iout", "0.04"}, {"noise_vout", "0.03"}, {"vbat_ac_amp", "1.3"}, {"vbat_ac_freq", "100"}};
    if (sc == "wx-low-slow") { // filter length 60 on the power sensors (buck_bench, boost_*)
        std::string c = "sensor.conf:lv_i_filt_len=60,sensor.conf:lv_v_filt_len=60";
        if (const char *e = getenv("SIM_CONF")) c = c + "," + e;
        setenv("SIM_CONF", c.c_str(), 1);
    }
    const bool selftest = sc.rfind("hs-", 0) == 0 || sc.rfind("bf-", 0) == 0 || sc.rfind("mc-flat", 0) == 0 || dcd;
    if (selftest) {
        std::string c = sc.size() > 7 && !sc.compare(sc.size() - 7, 7, "-nodecl") ? "" : "board.conf:bflow_bat=1";
        if (sc == "hs-short-clamp" || sc == "hs-short-bfclosed" || sc == "hs-dawn-nozero" || sc == "bf-daily-then-closed" || sc == "hs-short-unidir" ||
            sc == "hs-volt-clamp" || sc.rfind("hs-night", 0) == 0)
            c += ",board.conf:hs_clamp=1";
        if (sc == "hs-night-dsp") c += ",sensor.conf:despike=8";
        if (sc.rfind("dcd-hv-", 0) == 0) c += ",limits.conf:hv_max=110";
        if (flatTake || dcd) // flat's (and fry's) sensor filters
            c += ",sensor.conf:hv_v_filt_len=20,sensor.conf:lv_v_filt_len=20,sensor.conf:lv_i_filt_len=20";
        // the state `measure-coil l0 f=` runs in, near flat's floor (fsw*L0*0.95 > 1 ohm with L0 50 uH)
        if (sc == "mc-flat-lowf") c += ",board.conf:pwm_freq=22000";
        if (sc == "mc-flat-virt") c += ",sensor.conf:lv_i_ch=255,sensor.conf:hv_i_ch=3"; // Iout from Iin
        if (const char *e = getenv("SIM_CONF")) c = c + "," + e;
        if (!c.empty()) setenv("SIM_CONF", c.c_str(), 1);
        ov = {{"bflow_model", "1"}};
        if (sc == "bf-open" || sc == "bf-daily-fail" || sc == "bf-uni-open" || sc == "bf-flat-ccm-open") ov.push_back({"bflow_stuck", "1"});
        if (sc == "bf-closed" || sc == "bf-uni-closed" || sc == "bf-uni-offdrop" || sc == "bf-uni-soft-closed" || sc == "bf-nobat-closed")
            ov.push_back({"bflow_stuck", "2"});
        if (sc.rfind("bf-uni-soft", 0) == 0) ov.push_back({"pv_isc", "1.6"}); // the PV, not the duty, sets the current
        if (sc.rfind("bf-uni-", 0) == 0 || sc == "hs-short-unidir" || sc == "bf-daily-uni" || sc == "bf-nobat-reconnect")
            ov.push_back({"i_unidir", "1"});
        if (sc == "bf-uni-dcm" || sc == "bf-ok-dcm") ov.push_back({"pv_isc", "0.5"});
        if (const char *e = getenv("SIM_BFSTUCK")) ov.push_back({"bflow_stuck", e});
        if (getenv("SIM_UNIDIR")) ov.push_back({"i_unidir", "1"});
        if (sc == "bf-uni-slow") c += ",sensor.conf:lv_i_filt_len=300", setenv("SIM_CONF", c.c_str(), 1);
        // 100 kHz: CCM from ~1 A, so the 1.6 A panel engages (DCM aborts)
        if (sc.rfind("bf-uni-soft", 0) == 0) c += ",board.conf:pwm_freq=100000", setenv("SIM_CONF", c.c_str(), 1);
        // the switch's body diode takes 0.7 V of the drive: a bit more sun for the same live point
        if (sc.rfind("bf-flat-ccm", 0) == 0)
            ov.insert(ov.end(), {{"pv_isc", sc == "bf-flat-ccm-open" ? "1.9" : "1.83"}, {"pv_voc", "69"}, {"pv_k", "0.86"}, {"v_bat", "26.2"}});
        else if (sc.rfind("dcd-hv-", 0) == 0) // ~1.5 x the CCM boundary current at Vin ~80 V
            ov.insert(ov.end(), {{"pv_isc", dcdFry ? "1.7" : "2.1"}, {"pv_voc", "95"}, {"pv_k", "0.84"}, {"v_bat", "26.8"}});
        else if (dcd)
            ov.insert(ov.end(), {{"pv_isc", sc.rfind("dcd-ccm", 0) == 0 ? "6" : "2.8"}, {"pv_voc", dcdFry ? "78" : "62"},
                                 {"pv_k", dcdFry ? "0.86" : "0.95"}, {"v_bat", dcdFry ? "26.8" : "25.6"}});
        else if (flatTake) ov.insert(ov.end(), {{"pv_isc", "2.8"}, {"pv_voc", "62"}, {"pv_k", "0.95"}, {"v_bat", "25.6"}});
        if (sc == "hs-cal") ov.insert(ov.end(), {{"hs_short", "1"}, {"pv_isc", "1.0"}});
        if (sc.rfind("hs-dawn", 0) == 0) ov.push_back({"noise_iout", "0.04"});
    }
    const bool holdShade = sc.rfind("wx-hold-shade", 0) == 0;
    if (sc.rfind("wx-bms-", 0) == 0 || holdShade) {
        std::string c = !holdShade ? "charger.conf:vout_max_fallback=26.8"
                        : sc == "wx-hold-shade-low" ? "charger.conf:holiday_charge=0.6,charger.conf:holiday_ibat=1,tracker.conf:sweep_interval=600"
                                                    : "charger.conf:holiday_charge=0.6,charger.conf:holiday_ibat=1";
        if (const char *e = getenv("SIM_CONF")) c = c + "," + e;
        setenv("SIM_CONF", c.c_str(), 1);
    }
    if (wx.ioutMax > 0) {
        std::string c = "limits.conf:lv_i_max=" + std::to_string(wx.ioutMax);
        if (const char *e = getenv("SIM_CONF")) c = c + "," + e;
        setenv("SIM_CONF", c.c_str(), 1);
    }
    if (sc == "wx-cloud-cv-ripple") ov = {{"noise_vout", "0.03"}, {"vbat_ac_amp", "0.26"}, {"vbat_ac_freq", "100"}};
    if (sc == "cv-hold-partial-shade-cap") ov = {{"noise_vout", "0.01"}};
    const bool rcal = sc.rfind("rcal", 0) == 0;
    if (rcal) ov = {{"noise_iout", "0.01"}, {"noise_vout", "0.005"}, {"noise_vin", "0.05"}};
    if (sc == "rcal-flat") ov.insert(ov.end(), {{"pv_isc", "7.5"}, {"pv_voc", "66"}, {"v_bat", "26.7"}});
    if (sc == "rcal-ov") setenv("SIM_CONF", "limits.conf:hv_max=77.5", 1);
    if (sc == "rcal-sun") setenv("SIM_CONF", "coil.conf:L0=80e-6", 1);
    const bool n1 = sc.size() > 3 && sc.compare(sc.size() - 3, 3, "-n1") == 0;
    const bool six = sc == "wx-sweep-scan" || sc == "wx-shade-rise" || sc == "wx-scan-low" || sc == "wx-scan-dark" || sc.rfind("wx-hold-shade", 0) == 0 ||
                     sc.rfind("wx-morning-shade", 0) == 0;
    if (sc == "wx-sweep-learn-off" || six || n1) {
        std::string c = six ? "tracker.conf:pv_substrings=6"
                        : n1                  ? "tracker.conf:pv_substrings=1"
                                              : "tracker.conf:sweep_verify=0";
        if (const char *e = getenv("SIM_CONF")) c = c + "," + e;
        setenv("SIM_CONF", c.c_str(), 1);
    }
    if (const char *n = getenv("SIM_NOISE_IOUT"); rcal && n) ov[0].second = n;
    if (psuBoost)
        ov = {{"pv_isc", "200"}, {"pv_voc", "26.6"}, {"pv_k", "0.95"}, {"v_bat", "0"}, {"r_bat", "207.5e3"}, {"plant_c_in", "470e-6"},
              {"plant_c_out", "1.2e-3"}, {"out_d_i0", "1.2e-4"}, {"out_d_vt", "8.3"}};
    if (sc.rfind("psu-boost-cold", 0) == 0) {
        ov.push_back({"in_bf", "1"});
        if (sc.rfind("psu-boost-cold-ho", 0) == 0) ov.push_back({"in_bf_ho", "1"});
        if (const char *e = getenv("SIM_BFSTUCK"); e && *e) ov.push_back({"bflow_stuck", e});
    }
    if (pvemuBuck) ov = {{"pv_isc", "200"}, {"pv_voc", "72"}, {"pv_k", "0.95"}, {"v_bat", "0"}, {"r_bat", "40"}};
    if (mcBoost) // battery 26.6 V as a stiff source, Vout divider 207.5 kOhm, dark string I = 23 nA (exp(V / 4.45 V) - 1): fit to
        // the 6-substring string measured at night, 0.18 / 0.39 / 0.97 / 1.5 A at 70 / 74 / 78 / 80 V
        ov = {{"pv_isc", "200"}, {"pv_voc", "26.6"}, {"pv_k", "0.95"}, {"v_bat", "0"}, {"r_bat", "207.5e3"}, {"plant_c_in", "470e-6"},
              {"plant_c_out", "1.2e-3"}, {"out_d_i0", "2.3e-8"}, {"out_d_vt", "4.45"}, {"noise_iin", "0.02"}, {"noise_vin", "0.02"},
              {"noise_vout", "0.05"}, {"in_bf", "1"}, {"bflow_stuck", sc == "mc-boost-bfopen" ? "1" : "0"}};
    if (sc.rfind("mc-boost-weakpump", 0) == 0) ov.push_back({"in_bf_iq", getenv("SIM_BF_IQ") ? getenv("SIM_BF_IQ") : "20e-3"});
    if (sc == "mc-boost-weakpump-old") setenv("SIM_MC_PRE", "old", 1);
    if (sc == "mc-boost-slowpump") ov.push_back({"in_bf_tau", getenv("SIM_BF_TAU") ? getenv("SIM_BF_TAU") : "14"});
    g_batAuto = sc.rfind("bat-auto", 0) == 0;
    if (const char *e = getenv("SIM_MC_TON")) ov.push_back({"t_on_ofs", e});
    boot(ov, p0);
    if (mcBoost && getenv("SIM_MC_L")) g_vconv.setPassives(g_vconv.getCin(), g_vconv.getCout(), (float) atof(getenv("SIM_MC_L")));
    if (rcal) g_vconv.setDiodeVf(0.7f);
    if (sc == "rcal-sun" && !g_ring) g_vconv.setRing(5e-9f, 40.f);
    if (sc == "rcal-sun") g_vconv.setPv(5.6f, 79.6f, 0.78f);
    if (sc == "rcal-pv") {
        float isc = 5.6f, voc = 79.6f, k = 0.78f;
        if (const char *e = getenv("SIM_PV")) sscanf(e, "%f,%f,%f", &isc, &voc, &k);
        g_vconv.setPv(isc, voc, k);
    }
    if (g_ring) {
        g_vconv.setPassives(g_vconv.getCin(), g_vconv.getCout(), g_ring->lPlant);
        printf("# board plant %s: coil.conf L0 %.0f uH, plant L %.0f uH, ring %s (%.0f kHz at %.0f V, Q %.1f, node C %.2f nF),"
               " Vf %.2f V, dead %.0f ns, R %.0f/%.0f mOhm, t_sw %.0f ns\n", g_ring->name, g_ring->l0Conf * 1e6f,
               g_ring->lPlant * 1e6f, g_ringOn ? (g_ringDamped ? "damped" : "on") : "OFF", g_ring->ringF * 1e-3f, g_ring->ringV,
               g_ring->ringQ, g_ring->ringC() * 1e9f, g_ring->vf, g_ring->tDead * 1e9f, g_ring->rHs * 1e3f, g_ring->rLs * 1e3f,
               g_ring->tSw * 1e9f);
    }
    if (sc == "ring-coil" || sc == "ring-coil-weak") return runRingCoil(name, sc == "ring-coil-weak");
    if (isWx) return runWx(name, wx);
    if (psuBoost)
        return sc == "psu-boost-cold-ho-short" ? runPsuBoostShort(name)
               : sc.rfind("psu-boost-cold", 0) == 0 ? runPsuBoostCold(name) : runPsuBoostDark(name);
    if (pvemuBuck) return runPvemuBuck(name);
    if (mcBoost) return runMcBoost(name);
    if (cvHold) return sc.rfind("cv-hold-partial-", 0) == 0 ? runPartialHold(name, sc) : runCvHold(name, sc);
    if (sc.rfind("shade", 0) == 0) g_vconv.setPvShade(0.68f);

    if (sc == "sanity") {
        Probe p = probeStart();
        g_eventT = -1;
        run(90, 1.0, &p);
        printf("\n== sanity: %zu trips in 90 s\n", g_trips.size());
        for (auto &t: g_trips) printf("==   t=%.3f [%s] %us\n", t.t, t.who.c_str(), t.sec);
        traceLine("final ");
        return 0;
    }

    if (sc == "fan-hot-ntc") {
        // #66: a fitted NTC reading implausible (stale) with a hot die must still turn the fan on. The old
        // fan input (the power-cap temp) is NaN for a fitted-NaN NTC, so the fan would hold its level.
        static float ntcV = 0.f; // 0 V -> -273 C -> implausible -> NaN, stale after BAD_READS
        mppt.ntc.setValueRef(ntcV);
        mppt.fan.init(ConfFile{{"fan_pwm", "5"}}); // this scenario only: fan pin 5
        g_simChipTemp = 80.f;
        run(10, 1.0); // the NTC goes stale, the die EWMA settles above the fan threshold
        const float die = mppt.ucTemp.lastFresh();
        const bool pre = mppt.ntc.fitted() && !mppt.ntc.fresh() && std::isfinite(die) && die > 49.5f &&
                         mppt.startBlockReason() != nullptr;
        // now that the invalid state is established, force the fan off so a legacy pre-failure level cannot
        // leave it high: only the next LF tick (hot die alone) may turn it on
        mppt.fan.fanSet(0.f);
        run(4, 1.0);
        const bool fanOn = simPinState[5] == HIGH;
        printf("\n== fan-hot-ntc: pre(ntc fitted %d stale %d, die %.1f C, blocked %d) fan %s\n",
               (int) mppt.ntc.fitted(), (int) !mppt.ntc.fresh(), die, (int) (mppt.startBlockReason() != nullptr),
               fanOn ? "ON" : "off");
        return (pre && fanOn) ? 0 : 1;
    }

    if (sc == "idle-wake") return runIdleWake();
    if (sc == "bat-auto-swap" || sc == "bat-swap-explicit") return runBatSwap(sc);
    if (sc == "ov-persist" || sc == "bat-auto-ov" || sc == "bat-auto-ov-vset") return runOvPersist(sc);
    if (sc == "manual-bf-off" || sc == "ov-after-idle") return runManualCleanup(sc);
    if (sc.rfind("bat-auto", 0) == 0) return runBatAuto(sc);
    if (sc.rfind("hs-", 0) == 0) return runHsShort(sc);
    if (sc.rfind("bf-", 0) == 0) return runBfTest(sc);
    if (sc.rfind("mc-flat", 0) == 0) return runMcFlat(sc, name);
    if (sc.rfind("dcd-hv-", 0) == 0) return runDcdHv(sc);
    if (dcd) return runDcd(sc);
    if (sc == "sync-off-race") return runSyncOffRace(sc);
    settle(sc == "d-noise" ? 60 : 60);
    size_t settleTrips = g_trips.size();
    printf("# trips during settle: %zu\n", settleTrips);

    if (sc == "a" || sc == "b" || sc == "c" || sc == "e" || sc == "e-bleed") {
        const bool e = sc[0] == 'e';
        Probe p = probeStart();
        // e-bleed: open battery but a 1 kOhm residual output load (hypothetical divider/aux drain)
        g_vconv.setBat(0, sc == "e-bleed" ? 1e3f : 1e9f);
        printf("%9.4f >>> vconv bat open (r=%g)\n", tNow(), g_vconv.getRbat());
        if (const char *ph = getenv("SIM_PHASE_US")) g_vconv.stepSeconds(atof(ph) * 1e-6f, 39000);
        run(e ? 120 : 6, e ? 2.0 : 0.5, &p, 25);
        report(name.c_str(), p);
        if (e) {
            Probe q = probeStart();
            g_vconv.setBat(27.f, 0.05f);
            printf("%9.4f >>> vconv bat reconnect 27 V / 0.05 ohm\n", tNow());
            run(60, 2.0, &q, 0);
            report("e-reconnect", q);
            // the battery's return ends the no-MPP backoff: back on within seconds, no trip
            auto on = std::upper_bound(g_onT.begin(), g_onT.end(), q.t0);
            const double dOn = on == g_onT.end() ? 1e9 : *on - q.t0;
            const bool ok = dOn <= 5 && q.nOn > 0 && g_trips.size() == q.tripIdx0;
            printf("== RECONNECT %s: on %.1f s after the reconnect (want <= 5), %u on-ticks, %zu trips: %s\n", name.c_str(),
                   dOn, q.nOn, g_trips.size() - q.tripIdx0, ok ? "PASS" : "FAIL");
            if (!ok) return 1;
            traceLine("final ");
        }
    } else if (sc == "d-cloud" || sc == "d-cloud-ramp") {
        Probe p = probeStart();
        if (sc == "d-cloud") {
            g_vconv.setPv(3.f, g_vconv.getVoc(), g_vconv.getPvK());
            printf("%9.4f >>> Isc 13 -> 3 A step\n", tNow());
        } else {
            g_rampT0 = tNow(), g_rampSec = 1.0, g_rampFrom = g_vconv.getIsc(), g_rampTo = 3.0;
            printf("%9.4f >>> Isc 13 -> 3 A linear over 1 s\n", tNow());
        }
        run(60, 1.0, &p, 20);
        report(name.c_str(), p);
    } else if (sc.rfind("d-bus", 0) == 0) {
        float dv = std::stof(sc.substr(5)) / 10.f;
        Probe p = probeStart();
        g_vconv.setBat(g_vconv.getVbat() + dv, g_vconv.getRbat());
        printf("%9.4f >>> Vbat +%.1f V -> %.2f V\n", tNow(), dv, g_vconv.getVbat());
        run(30, 1.0, &p, 25);
        report(name.c_str(), p);
    } else if (sc.rfind("shade", 0) == 0) {
        // two-peak curve; report where the tracker sits and the power against the higher peak
        float pk[2] = {0, 0}, vk[2] = {0, 0};
        for (float v = 5; v < g_vconv.getVoc(); v += 0.1f) {
            int k = v > g_vconv.getVoc() * 0.6f;
            if (v * g_vconv.pvCurrent(v) > pk[k]) pk[k] = v * g_vconv.pvCurrent(v), vk[k] = v;
        }
        printf("== peaks: %.0f W at %.1f V, %.0f W at %.1f V\n", pk[0], vk[0], pk[1], vk[1]);
        const double T = getenv("SIM_T") ? atof(getenv("SIM_T")) : 600;
        double eW = 0, tLow = 0, t0 = tNow(), tLeft = -1;
        uint32_t nLim = 0, n = 0;
        g_verbose = getenv("SIM_V") != nullptr;
        for (double tEnd = tNow() + T, nextTr = tNow(); tNow() < tEnd;) {
            double tb = tNow();
            run(0.02, 0);
            double dt = tNow() - tb;
            eW += g_vconv.getVin() * g_vconv.pvCurrent(g_vconv.getVin()) * dt;
            if (g_vconv.getVin() < g_vconv.getVoc() * 0.6f) { tLow += dt; if (tLeft < 0) tLeft = tNow() - t0; }
            ++n; if (mppt.teleSnap().limIdx != 15) ++nLim;
            if (tNow() >= nextTr) { traceLine(); nextTr += T / 40; }
        }
        float best = std::max(pk[0], pk[1]);
        printf("\n== %s: mean PV power %.1f W = %.1f %% of the higher peak; %.0f s of %.0f s on the low-voltage side"
               " (first at +%.0f s); limiter active in %.1f %% of 20 ms slices; %zu trips\n", name.c_str(), eW / T,
               100 * eW / T / best, tLow, T, tLeft, 100.0 * nLim / n, g_trips.size());
        return 0;
    } else if (sc == "d-noise") {
        Probe p = probeStart();
        run(300, 10.0, &p);
        report(name.c_str(), p);
    } else if (rcal) {
        return runRectCal(name, sc);
    } else {
        printf("unknown scenario %s\n", sc.c_str());
        return 1;
    }

    printf("\n== log after event (first %zu lines):\n", g_logSince.size());
    for (size_t i = 0; i < g_logSince.size() && i < 60; ++i) printf("   %s\n", g_logSince[i].c_str());
    return 0;
}

int main(int argc, char **argv) {
    g_simRtAlloc.now = tNow;
    if (const char *e = getenv("SIM_NOALLOC")) g_noAllocAfter = atof(e);
    int rc = simMain(argc, argv);
    auto &a = g_simRtAlloc;
    printf("== rt-alloc: %llu allocs, %llu frees in the RT iteration (%s)", (unsigned long long) a.allocs,
           (unsigned long long) a.frees, a.mallocHooked ? "new/delete + malloc zone" : "new/delete only");
    if (g_noAllocAfter >= 0)
        printf("; after %.0f s: %llu allocs, %llu frees, %d sites", g_noAllocAfter, (unsigned long long) a.armedAllocs,
               (unsigned long long) a.armedFrees, a.nSites);
    printf("\n");
    fflush(stdout);
    if (g_noAllocAfter >= 0 && (a.armedAllocs || a.armedFrees)) return rc ? rc : 3;
    return rc;
}
