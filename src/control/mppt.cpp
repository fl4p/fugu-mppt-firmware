#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

#include "mppt.h"

#include "app_state.h"        // g_app.maxLoopLag (peak RT-loop lag for telemetry)
#include "adc/noise_fp.h"
#include "tele/telemetry.h"   // makeTelePoint / TelePoint (text or binary wire, build-time)
#ifdef CONFIG_FUGU_WITH_BLE_TELE
#include "tele/tele_ble.h"    // teleBleStreaming gate
#endif
#include "tele/tele_mqtt.h"
#include <esp_heap_caps.h>
#include <esp_attr.h>
#include <ctime>
#include "sys/idle_profile.h"


constexpr auto withDebugFields = false;

uint32_t g_teleMinPointUs = kTeleMinPointUs; // idle profile, `pwr tele`
const char MpptController::kIdleBlock[] = "idle profile";

// Controller output -> duty slew rate [normalized duty per second]. The loop gain of a controller
// is Kp * this, so keep it named rather than as a literal buried in the update path.
// updateCV() additionally applies a low-duty gate factor on top (see there).
static constexpr float kCtrlSlewLimit = 25.f * 2.f / 2000.f; // limiter path, update()
static constexpr float kVOutSlowS = 20.f; // [s] output voltage time constant of the tracker power

// Gain loading lives in pd_control.h (pdLoadGains) so it is reachable from the unit tests.

/**
 * - Energy counter
 * - voltage and current control
 * - calls mpp tracker
 */
void MpptController::update() {
    //auto nowMs = wallClockMs();
    auto &nowUs = wallClockUs();
    // 0 on the first update after a reset: suppresses the D component instead of dividing by it
    const float dtCtrl = lastUs ? (float) (nowUs - lastUs) * 1e-6f : 0.f;

    // a sweep that ends other than through _stopSweep (trip, abort, restart) is dropped here
    if (!_sweeping || sampler.isCalibrating()) outZ.reset();

    // a latch kept across the reset returned after the start (late BMS data), or BMS cells stale near full:
    // stop on this core, also a start since
    if (!g_app.psuMode() && (charger.restoredFull() || charger.staleFull()) && (!converter.disabled() || _sweeping)) {
        shutdownDcdc(charger.staleFull() ? "stale-full" : "term-restored", 4);
        return;
    }

    if (converter.disabled() && startBlockReasonRt()) {
        bflow.enable(false);
        ctrlState.mode = MpptControlMode::None;
        return;
    }

    auto I_phys_smooth = (sensorPhysicalI->ewm.avg.get());
    auto V_phys_smooth = (sensorPhysicalU->ewm.avg.get());
    //auto Vout(sensors.Vout->ewm.avg.get());
    float power_smooth = I_phys_smooth * V_phys_smooth;
    // P&O and scans compare power at nearby duties, on the output bus (a battery or a load whose voltage rises with
    // the current) the most current is the most power: I x slow V. A Vout reading without RC is off by a sawtooth
    // over the duty (flat: +-0.5 V, 80 counts), a fake maximum per tooth in I x V. A sweep and its landing compare
    // with the sweep's I x V: V follows at once there
    float power = power_smooth;
    if (sensorPhysicalU == sensors.Vout) {
        const float a = _sweeping || _svPhase ? 1.f : std::min(dtCtrl * (1.f / kVOutSlowS), 1.f);
        _vOutSlow = _vOutSlow > 0 ? _vOutSlow + (V_phys_smooth - _vOutSlow) * a : V_phys_smooth;
        power = I_phys_smooth * _vOutSlow;
    }

    //avgIin.add(adcSampler.last.s.chIin);
    //avgVin.add(adcSampler.last.s.chVin);
    //float smoothPower = avgIin.get() * avgVin.get();

    meter.add(sensors.Iout->med3.get() * sensors.Vout->med3.get(), power_smooth,
              sensors.Vin->ewm.avg.get(), sensors.Vout->ewm.avg.get(), nowUs);
    rtcount("mppt.update.meterAdd");


    // Chip temp stands in only for an unfitted NTC; a fitted one reading NaN keeps the 25% derate.
    // (The fan is ticked from the LF loop so it also runs while manual/idle/off.)
    const float ntcFresh = ntc.lastFresh();
    float ntcTemp = !ntc.fitted() ? ucTemp.lastFresh()
                    : std::isnan(ntcFresh) ? ntcFresh : fmaxf(ntcFresh, ucTemp.lastFresh());

    float powerLimit = limits.P_max;
    if (ntcTemp > limits.Temp_derate) {
        auto powerScale = (limits.Temp_max - ntcTemp) / (limits.Temp_max - limits.Temp_derate);
        assert(powerScale < 1);
        if (powerScale < 0) powerScale = 0;
        powerLimit = limits.P_max * powerScale;
    } else if (isnan(ntcTemp)) {
        powerLimit = limits.P_max * .25f;
    }

    //float powerLimit = std::min(thermalPowerLimit(ntcTemp), limits.P_max);

    // charge current. PV-sim: the curve's current (pvAdvanceSetpoint), at most the emulated Isc
    float Iout_max = g_app.psuMode()
                         ? (pvSim.active ? min(limits.Iout_max, pvSim.iLim)
                                         : limits.Iout_max)
                         : min(limits.Iout_max, charger.Iout_max());

    // periodic sweep / scan
    // Skip while the battery is full / output-voltage-limited (CV): there's no MPP to find,
    // and ramping duty from 0 would just dump a charge pulse into a full pack (recharge-after-full).
    // Also wait out any pending backoff — a scheduled re-sweep firing into an active trip
    // timer would stall under the same livelock that startCondition() guards against.
    // A limiter's touch (D term on a reading jump, under 250 ms, not past its limit) is no CV hold.
    const bool limTouch = ctrlState._limiting && !ctrlState._limReal && (uint32_t) (nowUs / 1000) - _limitSinceMs <= 250;
    // a charge hold can be PV-limited (shade below the load): a partial hold sweeps, any hold scans, 60 s after the
    // last limit other than a touch (a holding limiter hands back to MPPT between its takeovers)
    if (ctrlState._limiting && !limTouch) _limitFreeMs = (uint32_t) (nowUs / 1000);
    const bool cvHeld = ctrlState.mode == MpptControlMode::CV && !limTouch;
    const bool limFree = (uint32_t) (nowUs / 1000) - _limitFreeMs >= 60000;
    bool batteryFull = charger.sweepHold() || cvHeld || (charger.partialHold() && !limFree);
    // the sweep start runs from flash: let a flash op finish first
    // P&O cannot see the MPP in low light (power steps below its thresholds) and drifts toward Vout:
    // re-sweep once power has doubled since a low-power sweep's MPP (< 5 % of p_max)
    // from the last attempt: a failing calibration must not re-sweep right away
    const auto sinceSweepUs = nowUs - sampler.getCalibrationStartUs();
    const uint32_t nowMs = (uint32_t) (nowUs / 1000);
    const bool grew = maxPowerPoint.power >= sweepMinPower() && maxPowerPoint.power < 25 * sweepMinPower() &&
                      power_smooth > 2 * maxPowerPoint.power && sinceSweepUs > 120 * 1000000;
    if (_capV > 0) capResweep(nowMs);
    bool retry = _resweepAt && (int32_t) (nowMs - _resweepAt) >= 0;
    // landed brighter than the MPP: re-sweep once the light holds (input current up < 3 % in 5 s), 60 s at the latest
    if (retry && _svFlag == 2 && _svLand > maxPowerPoint.power && nowMs - _retryAt < 55000) {
        const float i = power_smooth / sensors.Vin->ewm.avg.get();
        if (i > 1.03f * _svI) _svI = i, _resweepAt = (nowMs + 5000) | 1, retry = false;
    }
    if (!g_app.psuMode() && !_sweeping && !batteryFull && !inBackoff() && !flashOpActive() &&
        (grew || retry || sinceSweepUs > (time_us) sweepInterval * 1000000)) {
        ESP_LOGI("mppt", "%s sweep & sensor calibration", grew ? "power-doubled" : retry ? "retry" : "periodic");
        g_app.maxLoopLag = 0; // restart the lag window so telemetry tracks per-sweep peak, not all-time
        if (retry) _resweepAt = 0;
        startSweep();
        rtcount("mppt.update.startSweep");
        return;
    }


    constexpr auto CV = MpptControlMode::CV, CC = MpptControlMode::CC, CP = MpptControlMode::CP;

    if (g_app.psuMode() && pvSim.active)
        pvAdvanceSetpoint(sensors.Iout->med3.get(), converter.boost() ? sensors.Vin->ewm.avg.get() : NAN,
                          sensors.Vout->med3.get(), dtCtrl);
    else if (g_app.psuMode())
        psuAdvanceSetpoint(dtCtrl);

    // Vin floor at the LS min pulse ratio; its D term must not see the setpoint step when the floor comes or goes
    if (minPulseFloor != converter.minPulseExposed()) minPulseFloor = !minPulseFloor, VinController.reset();

    std::array<CVP, 5> controlValues{
        CVP{
            CV, VinController, {
                sensors.Vin->med3.get(),
                vinFloor(minPulseFloor)
            }
        },
        CVP{
            CV, VoutController, {
                _sweeping ? sensors.Vout->ewm.avg.get() : sensors.Vout->med3.get(),
                g_app.psuMode() ? psuVsetpoint : charger.Vout_max()
            }
        }, // todo last or med3
        CVP{
            CC, IinController,
            {_sweeping ? sensors.Iin->ewm.avg.get() : sensors.Iin->med3.get(), limits.Iin_max}
        },
        CVP{
            CC, IoutCurrentController,
            // Scale both currents by a fixed reference so the ampere-error gain stays constant.
            {(_sweeping ? sensors.Iout->ewm.avg.get() : sensors.Iout->med3.get()) / IoutCtrlRefA,
             Iout_max / IoutCtrlRefA}
        },
        CVP{CP, powerController, {power_smooth, powerLimit}},
        //CVP{CC, LoadRegulationCTRL, {sensors.Iout->last, Iout_max * 1.5f}},
    };

    // TODO sum negative values

    CVP *limitingControl = nullptr;
    float limitingControlValue = std::numeric_limits<float>::infinity(), outerCv = limitingControlValue;
    float powerCv = limitingControlValue;

    bool past = false;
    for (auto &c: controlValues) {
        auto cv = c.crtl.update(c.actual, c.target, dtCtrl);
        past |= (c.crtl.Kp != 0 ? c.crtl.Kp : c.crtl.Kd) * c.crtl._prevE < 0; // past its limit, D aside

        if (!std::isfinite(cv) && !converter.disabled() && converter.getDutyCycle() > 0.01f) {
            RT_COLD(
            ESP_LOGW("mppt", "Control value %f not finite act=%.3f tgt=%.3f idx=%i", cv, c.actual, c.target,
                     int(&c -controlValues.begin()));
            shutdownDcdc("ctrl-nan");
            );
            cv = -1;
        }

        if (&c == &controlValues.back()) powerCv = std::fmin(cv, powerCv);
        else if (&c != controlValues.data() && cv < outerCv) outerCv = cv;
        if (cv < limitingControlValue) {
            limitingControlValue = cv;
            limitingControl = &c;
        }
    }

    //auto limitingControl = std::min_element(controlValues.begin(), controlValues.end(),
    //                                        [](const CVP &a, const CVP &b) { return a.second < b.second; });

    MpptControlMode controlMode = MpptControlMode::None;
    float controlValue = 0, capCv = limitingControlValue;
    bool slowEntry = false;

    // A limiter that only touches (D-term on a ripple crest) must not steer the tracker: resetting its
    // direction on every touch and an upward step on every release walked the duty up through the MPP.
    // After a touch the following loops give back what the touch took and the tracker carries on.
    const bool limSustained = ctrlState._limiting && nowMs - _limitSinceMs > 250;
    ctrlState._limPast = past;
    bool keepTracker = false;

    if (limitingControlValue < 0) {
        // limit condition
        controlMode = limitingControl->mode;
        controlValue = limitingControlValue;

        if (!ctrlState._limiting) _limitSinceMs = nowMs, _limitPert = 0, ctrlState._limReal = false;
        // past the limit (P term): the duty stays taken and the tracker restarts, as for a long limit
        if (limitingControl->crtl.Kp * limitingControl->crtl._prevE < 0 || g_app.psuMode())
            ctrlState._limReal = true, _limitPert = 0;
        keepTracker = !limSustained && !ctrlState._limReal;
        ctrlState._limiting = true;
        auto limIdx = (int) (limitingControl - controlValues.begin());
        ctrlState.limIdx = limIdx;
        limIdxSampled.add(limIdx);
    } else {
        // no limit condition
        if (ctrlState._limiting) {
            // recover from limit condition
            ctrlState._limiting = false;
            ctrlState.limIdx = 15;
            if (limSustained || ctrlState._limReal) {
                controlMode = MpptControlMode::MPPT;
                controlValue = limitingControlValue;
                _limitPert = 0;
            }
        }
    }

    if (rectCalHold(nowUs)) {
        lastUs = nowUs;
        return;
    }

    // bounce at pwm boundary
    if (converter.getCtrlOnPwmCnt() == converter.pwmCtrlMax) {
        controlMode = MpptControlMode::CV;
        controlValue = -1;
    } else if (converter.getCtrlOnPwmCnt() == converter.pwmCtrlMin && !_sweeping) {
        controlMode = MpptControlMode::CV;
        controlValue = 1;
    }

    // THIS CAN FAIL:
    // assert((controlMode == MpptControlMode::None) == (controlValue == 0));

    rtcount("mppt.update.control");

    if (_sweeping && !sampler.isCalibrating()) {
        if (converter.disabled()) {
            // second gate on the trip timer (shutdownDcdc() already ends the sweep): re-enabling
            // inside a backoff is what turns a repeating protection trip into a log flood
            if (inBackoff()) return;
            scan.onSweep(sensors.Vin->ewm.avg.get(), nowMs);
            converter.pwmPerturb(1);
            _paceV = sensors.Vin->ewm.avg.get(), _paceVo = sensors.Vout->ewm.avg.get();
            _paceD = converter.getCtrlOnPwmCnt(), _pace = 1, _paceS = 0, _paceCap = 0, _paceT = (uint32_t) nowUs;
            // the filters lag the ramp: it moves at most 1/64 of the duty range per filter delay
            _lagF = sweepFiltDelay();
            _paceMax = std::clamp(1 / (64 * sweepSpeed * kCtrlSlewLimit * _lagF), 1.f, sweepPace);
        }

        if (controlMode == MpptControlMode::None) {
            controlMode = MpptControlMode::Sweep;
            // sweep_speed scales both the per-tick cap and the limit-tracking gain,
            // so it actually controls speed near P/I/V limits, not just far from them.
            // The Vin floor does not slow it: crossing the floor ends the sweep. The pace speed-up leaves the
            // limit-tracking terms as they are, except the power limiter's (slow everywhere), up to half its limit.
            // past the MPP the power falls as the duty rises: the power limiter's approach brake is off there
            // (as at 0 W, the pace speed-up aside) while P < 0.9 P_mpp and P_mpp < 0.9 of the limit; a rising
            // second peak re-arms it
            const bool descending = power_smooth < .9f * maxPowerPoint.power && maxPowerPoint.power < .9f * powerLimit;
            const float k = sweepSpeed * (0.25f / 5.0f), pp = powerCv, ppd = descending ? std::max(pp, 20.f) : pp;
            const float pace = 1 + (_pace - 1) * std::clamp(pp * (2 * 0.25f / 5.0f) - 1, 0.f, 1.f);
            controlValue = std::min(std::min(sweepSpeed, ppd * k) * pace, outerCv * k);
            capCv = std::min(outerCv, ppd * pace);
            sweepPaceUpdate(power_smooth);

            // capture MPP during sweep, this will be our target afterward, without the input caps' discharge (the
            // Vin EWM is as delayed as the power). Ignore sub-sweepMinPower() samples so a marginal-light sweep can't
            // "peak" at a near-max-duty phantom (dawn cold-start) and strand the converter there.
            const float pPv = power_smooth - _paceCap;
            scan.sweepSample(sensors.Vin->ewm.avg.get(), pPv);
            if (pPv > maxPowerPoint.power && pPv >= sweepMinPower()) {
                maxPowerPoint.power = pPv;
                maxPowerPoint.dutyCycle = converter.getCtrlOnPwmCnt();
                maxPowerPoint.voltage = sensors.Vin->ewm.avg.get();
                maxPowerPoint.slope = _paceS;
            }

            sweepPlot.add(sensors.Vin->ewm.avg.get(), converter.getDutyCycle(), pPv, limits.Vin_max);

            // ascending ramp only: the move back to the MPP runs after _stopSweep
            if (!converter.disabled() && !converter.boost() && !g_app.psuMode() && !sensors.Iout->isVirtual &&
                bflow.state())
                outZ.add(sensors.Vout->med3.get(), sensors.Iout->med3.get(), (uint32_t) nowUs);
            rtcount("mppt.update.sweeping");
        } else {
            // the limiter only when one is active this tick (the smallest response is always set)
            CVP *lim = limitingControlValue < 0 ? limitingControl : nullptr;
            _stopSweep(controlMode, lim ? int(lim - controlValues.begin()) : -1, lim);
            rtcount("mppt.update.stopSweep");
            if (converter.disabled()) { // no-MPP backoff
                ctrlState.mode = MpptControlMode::None;
                return;
            }
        }
    } else if (_svPhase == 3) {
        // return pass: steered like a scan; a limiter ends it unevaluated, as it stops a fade (CV only while it
        // lowers the duty: the sweep ends at a limit)
        const uint16_t d = converter.getCtrlOnPwmCnt();
        float t = NAN;
        if (controlMode == MpptControlMode::None || controlMode == MpptControlMode::MPPT || controlMode == CV)
            t = scan.update(nowMs, sensors.Vin->med3.get(), sensors.Vin->ewm.avg.get(), power, d, 0, 0,
                            [this] { return powerSettleMs(); }, converter.lsFading() && !converter.forcedPwm_());
        if (controlMode != MpptControlMode::None && controlMode != MpptControlMode::MPPT && !(t < (float) d))
            t = NAN, scan.abort(), scan.ended = 0;
        if (!std::isnan(t)) {
            controlMode = MpptControlMode::Sweep;
            controlValue = constrain(t - (float) d, -(float) (converter.pwmCounts() / 64) - 1,
                                     (float) (converter.pwmCounts() / 128) + 1);
        } else if (scan.ended == 6) {
            scan.ended = 0, _svPhase = 0;
            tracker.resetDirection(false, sensors.Vin->ewm.avg.get()), tracker.resume(scan.rLand);
            const float dl = scan.rLand / scan.rBest - 1, dm = scan.rLand / maxPowerPoint.power - 1;
            ESP_LOGI("mppt", "sweep return: landed %.1f V %.1f W, best probe %.1f W", sensors.Vin->ewm.avg.get(),
                     scan.rLand, scan.rBest);
            // the probes ranked the maxima afresh; a scan only if the light changed during the return pass too.
            // dm: two losses within sweep_verify each (probe, landing) can add up beyond it
            if (_svLandTrim & 2) {
                float d = std::fabs(dl) > std::fabs(scan.rDev) ? dl : scan.rDev;
                if (std::fabs(dm) > std::fabs(d)) d = dm;
                sweepJudge(scan.rLand, d, std::fabs(dl) > sweepVerify);
            }
        } else {
            if (scan.ended == 4) targetDutyCycle = scan.d0;
            scan.ended = 0;
            sweepVerdict(nowMs, 0, false);
        }
    } else if (_svPhase == 5) {
        // cin probe: a limiter's touch only pauses it, anything else ends it with a fade back
        if (converter.disabled()) _svPhase = 0, UART_LOG_ASYNC("cin: ended, converter off");
        else if (controlMode == MpptControlMode::None || controlMode == MpptControlMode::MPPT)
            controlMode = MpptControlMode::Sweep, controlValue = cinStep(nowMs);
        else if (!keepTracker) {
            UART_LOG_ASYNC("cin: stopped by %s", MpptState2String[(int) controlMode]);
            targetDutyCycle = _cin.d0, _svPhase = 4;
        }
    } else if (targetDutyCycle) {
        if (controlMode == MpptControlMode::None or controlMode == MpptControlMode::MPPT or
            (controlMode == MpptControlMode::CV && converter.getCtrlOnPwmCnt() > targetDutyCycle)) {
            controlMode = MpptControlMode::Sweep;
            controlValue = (float) constrain(targetDutyCycle - converter.getCtrlOnPwmCnt(),
                                             -(converter.pwmCounts() / 64) - 1,
                                             converter.pwmCounts() / 128 + 1);
            // back to a scan's start point: the tracker carries on there, as after a completed scan
            keepTracker = keepTracker || _svPhase == 4;
            if (std::fabs(controlValue) <= 1) {
                ESP_LOGI("mppt", "Reached target duty cycle %hu", targetDutyCycle);
                targetDutyCycle = 0;
                if (_svPhase == 1) _svPhase = 2, _svT = nowMs;
                else if (_svPhase == 4) _svPhase = 0, tracker.resume(power);
            }
        } else {
            ESP_LOGI("mppt", "PWM fade to %i stopped at controlMode %s", (int) targetDutyCycle,
                     MpptState2String[(int) controlMode]);
            targetDutyCycle = 0;
            if (_svPhase == 1) sweepVerdict(nowMs, 0, false);
            else if (_svPhase == 4) _svPhase = 0;
        }
    }
    // landing assessment holds the duty; a limiter taking over ends it unevaluated, a touch (D term, released within
    // 250 ms) restarts the settle time. It also waits for the LS fade-in (at most 8 s): flat's readings stayed ~1.3 V
    // low while it stalled 1/64 short, and the fade's reading jump touched its Vout limiter (2026-12-02). 10 s at most.
    if (_svPhase == 2) {
        const uint32_t held = nowMs - _svT, t0 = (int32_t) (_limitSinceMs - _svT) > 0 ? _limitSinceMs : _svT;
        if ((ctrlState._limiting && (ctrlState._limReal || nowMs - _limitSinceMs > 250)) || held > 10000)
            sweepVerdict(nowMs, 0, false);
        else if (!ctrlState._limiting && nowMs - t0 > std::clamp(powerSettleMs(), 1500.f, 3000.f) &&
                 (!converter.lsShort() || held > 8000))
            sweepVerdict(nowMs, power_smooth, !batteryFull && !converter.disabled() && !g_app.psuMode());
    }


    float currentThreshold = limits.reverse_current_paranoia
                                 ? (bflow.state() ? 0.05f : 0.2f)
                                 : (bflow.state() ? 0.0f : 0.1f); // hysteresis; // hysteresis
    float I_phys_smooth_min = I_phys_smooth; //std::min(I_phys_smooth, sensorPhysicalI->med3.get());
    bool aboveThres = (I_phys_smooth_min > currentThreshold
                       || (I_phys_smooth_min > 0.05 && converter.getDutyCycle() > 0.3f)
    );

    if (controlMode == MpptControlMode::None && !_sweeping && !targetDutyCycle && !_svPhase && !g_app.psuMode() &&
        !cvHeld && !charger.staleFull() && (limFree || !charger.chargeHold()) && !converter.disabled() &&
        !converter.boost()) {
        const uint16_t d = converter.getCtrlOnPwmCnt();
        // 5 % above the Vin floor, less where the last sweep ran (its end Vin / Vout)
        const float vf = vinFloor(true), vMin = std::max(vf, std::min(1.05f * vf, _sweepVr * sensors.Vout->ewm.avg.get()));
        const float t = scan.update(nowMs, sensors.Vin->med3.get(), sensors.Vin->ewm.avg.get(), power, d, vMin,
                                    flashOpActive() ? std::numeric_limits<float>::max() : 25 * sweepMinPower(), // a start runs from flash
                                    [this] { return powerSettleMs(); },
                                    converter.lsFading() && !converter.forcedPwm_());
        if (!std::isnan(t)) {
            // the tracker pauses; back at the start point it carries on, on another peak it restarts
            controlMode = MpptControlMode::Sweep, keepTracker = true;
            controlValue = constrain(t - (float) d, -(float) (converter.pwmCounts() / 64) - 1,
                                     (float) (converter.pwmCounts() / 128) + 1);
        } else if (scan.ended) {
            if (scan.ended == 1 || scan.ended == 3) tracker.resume(scan.pRef);
            else if (scan.ended == 4) targetDutyCycle = scan.d0, _svPhase = 4; // timed out: back to the start point
            // moved: probed below a peak, or a near probe (down: on the way down)
            else tracker.resetDirection(scan.rb == 1, sensors.Vin->ewm.avg.get()), tracker.maxPowerPoint.power = 0;
            scan.ended = 0;
        }
    } else if (scan.active() && !_sweeping && _svPhase != 3) {
        // a limiter's touch (D term, released within 250 ms) pauses the scan; a Vout cap hit on a candidate already
        // above p0 * (1 + margin) stays there; anything else ends it and fades back to d0
        if (ctrlState._limiting && keepTracker) scan.pause(nowMs);
        else if (ctrlState._limiting && ctrlState.limIdx == 1 &&
                 scan.takeAtLimit(power, sensors.Vin->ewm.avg.get())) {
            scan.ended = 0;
            tracker.resetDirection(false, sensors.Vin->ewm.avg.get()), tracker.maxPowerPoint.power = 0;
        } else {
            scan.abort();
            if (!targetDutyCycle && !g_app.psuMode()) targetDutyCycle = scan.d0, _svPhase = 4;
        }
    }

    if (controlMode == MpptControlMode::None) {
        if (g_app.psuMode()) {
            controlMode = MpptControlMode::CV;
            controlValue = limitingControlValue;
        } else if (_svPhase == 2) {
            controlMode = MpptControlMode::MPPT;
            controlValue = 0;
        } else {
            controlMode = MpptControlMode::MPPT;
            const bool slow = tracker.slowMode;
            controlValue = tracker.update(power, converter.getCtrlOnPwmCnt(), sensors.Vin->ewm.avg.get(),
                                          [this] { return powerSettleMs(); });
            controlValue *= speedScale;
            slowEntry = tracker.slowMode && !slow;
        }
    } else if (!keepTracker) {
        // tracker.resetTracker(power_smooth, controlValue > 0);
        tracker.resetDirection(controlValue > 0, sensors.Vin->ewm.avg.get());
    }
    {
        // noise fingerprint: slow P&O, or a sustained limiter in a charge/CV hold; never a sweep, scan, landing or fade
        uint8_t st = 0;
        if (!_sweeping && !_svPhase && !targetDutyCycle && !scan.active() && !sampler.isCalibrating() &&
            !g_app.psuMode()) {
            if (controlMode == MpptControlMode::MPPT && !ctrlState._limiting && tracker.slowMode) st = 1;
            else if (limSustained && (cvHeld || charger.chargeHold())) st = 2;
        }
        decNoise.tick(st, power, converter.getCtrlOnPwmCnt(), sampler.filtVer(), nowMs);
    }
    rtcount("mppt.update.tracker");

    // always cap control value
    // TODO instead of capping, use fade-to-target. the tracker might return big jumps
    controlValue = std::min(controlValue, capCv);
    ctrlState.mode = controlMode;
    cntrlValue = controlValue;


    if (lastUs) {
        // normalize the control value to pwmMax and scale it with update rate to fix buck slope rate
        auto fp = controlValue * kCtrlSlewLimit * (float) converter.pwmCtrlMax * dtCtrl;
        if (!_sweeping && converter.getCtrlOnPwmCnt() < converter.pwmCtrlMin * 2) {
            // slow-down control loop for low duty cycles (low-load condition)
            // TODO does this makes sense? the aim here is to stabilize Vout in low/no-load condition
            // can also slow-down the VoutCNTRL
            //fp *= 0.2f;
        }

        // constrain the buck step, this will slow down control for lower loop rates:
        // this causes very slow load response time, but works well when battery is connected
        const float fpMax = 16.0f * (float) converter.pwmCtrlMax / 2000.f;
        if (ctrlState._limiting) {
            if (!ctrlState._limReal)
                _limitPert += std::max(fp, (float) converter.getCtrlOnPwmMin() - (float) converter.getCtrlOnPwmCnt());
        } else if (_limitPert < 0) {
            // no faster than the limiters allow
            float back = std::min(-_limitPert, std::min(fpMax, limitingControlValue * kCtrlSlewLimit *
                                                                   (float) converter.pwmCtrlMax * dtCtrl));
            fp += back;
            _limitPert += back;
        }
        fp = constrain(fp, -(float) converter.getCtrlOnPwmCnt(), fpMax);
        // Same hold as updateManual(): while the forced-PWM gate is counting, the duty must stand
        // still or it outruns both the hold and the EWMA voltages the gate is judging it against.
        // Upward only - a limiter or the tracker must always be able to back off.
        if (fp > 0 && converter.forcedPwmGateArming()) fp = 0;
        const uint16_t d0 = converter.getCtrlOnPwmCnt();
        // the landing hold and a scan hold the duty with no limiter: the LS fades in fully (a limiter's equilibrium
        // keeps the 1/64 margin, which the CV hold depends on)
        converter.pwmPerturbFractional(fp, (_svPhase == 2 || scan.active()) &&
                                               (controlMode == MpptControlMode::MPPT || controlMode == MpptControlMode::Sweep));
        if (slowEntry)
            ESP_LOGI("mppt", "Slow mode, duty %hu -> %hu (%+.2f, MPP duty %hu, P=%.2f)", d0, converter.getCtrlOnPwmCnt(),
                     fp, tracker.maxPowerPoint.dutyCycle, tracker._curPower);

        if (ctrlState._limiting and controlValue < -80 and fp < -0.01 and
            converter.getCtrlOnPwmCnt() > converter.getCtrlOnPwmMin()) {
            UART_LOG_ASYNC(
                "Limiting! ctrl %.2f => pert %.2f (to %hu) mode=%s idx=%i (act=%.3f tgt=%.3f)",
                controlValue, fp, converter.getCtrlOnPwmCnt(),
                MpptState2String[(int) controlMode], ctrlState.limIdx, limitingControl->actual,
                limitingControl->target);

            if (controlMode == MpptControlMode::CC)
                UART_LOG_ASYNC("Iout_max=%.2f powerLimit=%.2f", Iout_max, powerLimit);
        }
        rtcount("mppt.update.pwm");
    }
    lastUs = nowUs;

    // a shutdown in this tick (ctrl-nan, no-MPP) ends update() calls, so nothing would clear these again
    if (active()) {
        if (converter.syncRectEnabled_() != aboveThres)
            UART_LOG_ASYNC("Current %s threshold %.2f (pwm=%hu)", aboveThres ? "above" : "below", I_phys_smooth_min,
                           converter.getCtrlOnPwmCnt());
        bflow.enable((aboveThres || converter.boost() || g_app.psuMode()) && !(sensorPhysicalI->ewm.avg.get() < -0.05f && limits.reverse_current_paranoia));
        converter.enableSyncRect(aboveThres);
        bfPumpUpdate();
    }

    rtcount("mppt.update.en");

    if (ledPinSimple != 255) {
        bool ledState = (I_phys_smooth > 0.2f && controlMode == MpptControlMode::MPPT && controlValue > 0);
        digitalWrite(ledPinSimple, ledState);
        rtcount("mppt.update.led");
    }
}

void MpptController::pvAdvanceSetpoint(float iout, float vin, float vout, float dt) {
    if (std::isfinite(iout)) pvSim.iout.add(std::max(iout, 0.f));
    const float iF = pvSim.iout.get(), isc = pvSim.model.isc * pvSim.shade.iscScale();
    float vTgt = std::isfinite(iF) ? pvSim.shade.voltage(pvSim.model, iF) : pvSim.model.voc;
    const float ceil_ = std::min(pvSim.model.voc, limits.Vout_max);
    // Current-source side (|dV/dI| > V/I, steeper than the load line): the voltage loop limit-cycles there, so
    // Iout follows I(Vout) (linearised at iF) and the CV setpoint stays clear above Vout. At Isc (V = 0, s = 0)
    // the setpoint heads to 0: that cuts the duty faster than the Iout limiter after a load step.
    pvSim.iLim = isc;
    if (std::isfinite(iF) && iF > 0.02f * isc && std::isfinite(vout)) {
        const float d = 0.01f * isc, s = (vTgt - pvSim.shade.voltage(pvSim.model, iF + d)) / d;
        if (s * iF > vTgt) {
            pvSim.iLim = std::clamp(iF + (vTgt - vout) / s, 0.f, isc);
            vTgt = std::max(vTgt, vout + 0.05f * pvSim.model.voc);
        }
    }
    // Boost floor: below Vin the topology can't regulate — truncate the curve. If Vin has
    // risen into the headroom of Voc the feasible interval is empty; hold the ceiling and
    // let the Voc-pinned feasibility latch own that fault.
    if (std::isfinite(vin)) vTgt = std::max(vTgt, vin + BoostHeadroomV);
    vTgt = std::min(vTgt, ceil_);
    // dt is stale-prone (early returns don't refresh lastUs); an unclamped step would both
    // jump the curve and kick the Vout PD's derivative.
    dt = std::min(dt > 0 ? dt : 6e-4f, 0.01f);
    const float dv = pvSim.slewVps * dt;
    psuVsetpoint += constrain(vTgt - psuVsetpoint, -dv, dv);
    publishedPsuSetpoint.store(psuVsetpoint, std::memory_order_release);
}

void MpptController::updateManual() {
    lastUs = wallClockUs();
    ctrlState.mode = MpptControlMode::None;
    converter.setBfPump(false); // manual duty (incl. measure-coil) drives BF itself

    const int16_t rampStep = std::max(1, (int) std::lround((float) converter.pwmMaxDriver() / 512.f));

    const bool hold = inBackoff() || charger.wireTripped() || awaitingPack() ||
                      (converter.disabled() && tempStartBlock());
    if (hold && !converter.disabled()) converter.disable();
    const float mcZ = mcBfZero.load(std::memory_order_acquire);
    if (!converter.boost()) { // boost: the task closes BF (battery feeds the coil)
        if (converter.disabled()) {
            if (bflow.state()) bflow.enable(false);
        } else if (!bflow.state() && mcZ == mcZ) {
            // lower bound of protect()'s reverse-current filter: fails whenever that opened BF (and when cancelled)
            const auto &s = *sensorPhysicalI;
            if (fminf(s.ewm.avg.get(), std::min(s.last, s.previous)) - mcZ > 0.1f) {
                bflow.enable(true);
                if (bflow.state() && mcSyncRect.load(std::memory_order_relaxed)) converter.enableSyncRect(true, true);
            }
        }
    }
    if (hold) return;

    if (bfTest.mode.load(std::memory_order_relaxed)) bfTestRt();
    // measure-coil boost precharge: off at once when Vout reaches the battery (the ramp-down is slower than Vout rises)
    if (mcZ == -INFINITY && sensors.Vout->med3.get() > sensors.Vin->ewm.avg.get() - 3.f) { // also blocks a restart
        manualTarget.store(0, std::memory_order_relaxed);
        if (!converter.disabled()) converter.disable();
        return;
    }
    const uint16_t target = mcZ == INFINITY ? 0 : manualTarget.load(std::memory_order_relaxed);
    if (target == 0) {
        if (!converter.disabled()) {
            if (converter.getCtrlOnPwmCnt() <= converter.pwmCtrlMin) {
                converter.disable();
                if (!converter.boost()) bflow.enable(false);
            } else
                converter.pwmPerturb(-rampStep);
        }
    } else {
        if (converter.disabled()) {
            if (bfTest.mode.load(std::memory_order_relaxed) & BfStop) return;
            if (minPulseStartBlocked(sensors.Vout->ewm.avg.get())) return;
            if (!limits.reverse_current_paranoia) {
                converter.enableSyncRect(true);
                bflow.enable(true);
            }
        }
        int16_t step = constrain((int32_t)target - (int32_t)converter.getCtrlOnPwmCnt(), -rampStep, rampStep);
        // Hold the duty while the forced-PWM gate counts out its hold - upward only, a retreat is
        // never blocked. The gate compares an instantaneous duty against EWMA-filtered voltages; if
        // the duty kept climbing through the wait (rampStep counts per ADC sample) it would both
        // outrun those filters and pile on current that the still-diode-emulating LS carries in its
        // body diode.
        if (step > 0 && converter.forcedPwmGateArming()) return;
        if (step) converter.pwmPerturb(step);
    }
}


void MpptController::begin(const ConfFile &trackerConf, const ConfFile &boardConf, const ConfFile &converterConf,
                           const Limits &limits_, const TeleConf &tele_) {
    limits = limits_;
    tele = tele_;
    bfBat = boardConf.getByte("bflow_bat", 0);
    hsClampConf = boardConf.getByte("hs_clamp", 0);

    pdLoadGains(converterConf, VinController, "vin");
    pdLoadGains(converterConf, VoutController, "vout");
    pdLoadGains(converterConf, IinController, "iin");
    pdLoadGains(converterConf, IoutCurrentController, "iout");
    pdLoadGains(converterConf, powerController, "power");

    // tracker.conf::target_duty_cycle boots into manual PWM at that fixed duty (0-1 of
    // pwmMaxDriver). An EXPLICIT 0 boots into manual PWM at duty 0 -- converter off, as after
    // `dc 0` -- so a bench board stays still on power-up; only an ABSENT key boots into MPPT.
    // (Before, 0 read as "unset" and the board swept on every power-up.)
    const float frac = trackerConf.getFloat("target_duty_cycle", NAN);
    const bool fixedDuty = std::isfinite(frac) && frac >= 0.0f && frac <= 1.0f;
    targetPwmCnt = fixedDuty ? (uint16_t) std::round(frac * (float) converter.pwmMaxDriver()) : 0;
    const bool bootManualZero = fixedDuty && !targetPwmCnt;
    if (!fixedDuty && !std::isnan(frac))
        ESP_LOGE("mppt", "tracker.conf::target_duty_cycle=%.3f outside [0,1], ignored (MPPT)", frac);

    if (targetPwmCnt) {
        g_app.opMode = OpMode::Manual;
        manualTarget.store(std::min(targetPwmCnt, converter.pwmCtrlMax),
                           std::memory_order_relaxed);
        ESP_LOGW("mppt", "target duty cycle PWM=%hu, manual mode (fixed duty), pwmMaxDriver=%u",
                 targetPwmCnt, (unsigned) converter.pwmMaxDriver());
    } else if (bootManualZero) {
        g_app.opMode = OpMode::Manual;
        manualTarget.store(0, std::memory_order_relaxed);
        ESP_LOGW("mppt", "target_duty_cycle=0: manual mode at duty 0 (converter off, no sweep)");
    }

    // renamed PV emulator keys: an old key alone fails setup, naming its replacement
    for (auto [o, n]: {std::pair{"pv_isc", "pvemu_isc"}, {"pv_voc", "pvemu_voc"}, {"pv_k", "pvemu_k"},
                       {"pv_slew", "pvemu_slew"}, {"pv_shade", "pvemu_shade"},
                       {"pv_iout_span", "pvemu_iout_span"}}) {
        if (!converterConf.has(o)) continue;
        if (!converterConf.has(n)) g_app.setupFail("converter.conf: %s was renamed to %s", o, n);
        else ESP_LOGW("mppt", "converter.conf: %s ignored, %s is set; remove %s", o, n, o);
    }
    auto mode = converterConf.getString("mode", "");
    bool psuBootQueued = false;
    if ((targetPwmCnt || bootManualZero) && (mode == "psu" || mode == "pvemu")) {
        ESP_LOGE("mppt", "tracker.conf::target_duty_cycle overrides converter.conf mode=%s",
                 mode.c_str());
    } else if (mode == "pv") {
        g_app.setupFail("converter.conf: mode=pv was renamed to mode=pvemu");
#if CONFIG_FUGU_WITH_PSU
    } else if (mode == "psu") {
        float vout = converterConf.getFloat("psu_vout", 0.0f);
        if (!requestPsuSetpoint(vout, true)) {
            ESP_LOGE("mppt", "PSU mode but psu_vout invalid (%.2f), disabling", vout);
            g_app.setupFail("converter.conf psu_vout invalid");
        } else {
            ESP_LOGI("mppt", "PSU mode %.2fV queued until fresh telemetry", vout);
            psuBootQueued = true;
        }
    } else if (mode == "pvemu") {
        pvSim.slewVps = std::max(10.f, converterConf.getFloat("pvemu_slew", 200.0f));
        pvSim.iout.updateSpan(std::max(1.0f, converterConf.getFloat("pvemu_iout_span", 16.0f)));
        float isc = converterConf.getFloat("pvemu_isc", 0.0f);
        float voc = converterConf.getFloat("pvemu_voc", 0.0f);
        float k = converterConf.getFloat("pvemu_k", 0.8f);
        PvShade sh;
        if (!sh.parse(converterConf.getString("pvemu_shade", "").c_str())) {
            ESP_LOGE("mppt", "converter.conf pvemu_shade invalid, disabling");
            g_app.setupFail("converter.conf pvemu_shade invalid");
        } else if (!queuePvCurve(isc, voc, k, true, true, sh)) {
            ESP_LOGE("mppt", "PV mode but curve invalid (Isc=%.2f Voc=%.2f k=%.2f), disabling",
                     isc, voc, k);
            g_app.setupFail("converter.conf pv curve invalid");
        } else {
            ESP_LOGI("mppt", "PV-sim Isc=%.2fA Voc=%.2fV k=%.2f queued until fresh telemetry",
                     isc, voc, k);
            psuBootQueued = true;
        }
#else
    } else if (mode == "psu" || mode == "pvemu") {
        ESP_LOGE("mppt", "converter.conf mode=%s needs CONFIG_FUGU_WITH_PSU, disabling", mode.c_str());
        g_app.setupFail("converter.conf mode=%s needs CONFIG_FUGU_WITH_PSU", mode.c_str());
#endif
    } else if (!mode.empty() && mode != "mppt" && !targetPwmCnt && !bootManualZero) {
        ESP_LOGE("mppt", "Unknown converter.conf mode '%s', disabling", mode.c_str());
        g_app.setupFail("converter.conf mode '%s' unknown", mode.c_str());
    }

    psuSlewDownVps = std::max(0.1f, converterConf.getFloat("psu_slew_down", 2.0f));
    psuSlewUpVps = std::max(0.f, converterConf.getFloat("psu_slew_up", converter.boost() ? 5.0f : 0.f));
    cIn = converterConf.getFloat("c_in", 1e-3f);
    if (!(cIn >= 0 && cIn <= 20e-3f)) {
        ESP_LOGE("mppt", "converter.conf::c_in %g F invalid (0..0.02), using 1e-3", (double) cIn);
        cIn = 1e-3f;
    }
    sweepSpeed = std::max(0.1f, trackerConf.getFloat("sweep_speed", 4.0f));
    sweepVerify = std::max(0.f, trackerConf.getFloat("sweep_verify", 0.1f));
    sweepPace = std::clamp(trackerConf.getFloat("sweep_pace", 4.0f), 1.f, 8.f);
    sweepInterval = (uint16_t) std::clamp(trackerConf.getLong("sweep_interval", 1800), 60L, 65535L);
    scan.n = scan.saved = std::min<uint8_t>(6, trackerConf.getByte("pv_substrings", 0)); // learned, 0 = learn again
    scan.interval = (uint16_t) std::clamp(trackerConf.getLong("scan_interval", 300), 0L, 65535L);
    scan.trigger = trackerConf.getByte("scan_trigger", 1);
    scan.nearDv = (uint8_t) std::clamp(std::lround(10 * trackerConf.getFloat("scan_near_v", 2.f)), 0L, 255L);

    if (tele.influxdbHost) {
        ESP_LOGI("main", "Influxdb telemetry to host %s", tele.influxdbHost.toString().c_str());
        // sampler.onNewSample = dcdcDataChanged;  // runs on the RT sampler task — would cross
        // tasks into teleBleEnqueue (single-task invariant, see tele_ble.cpp) if re-enabled
    }


    ledPinSimple = boardConf.getByte("led_simple", 255);
    if (ledPinSimple != 255) {
        pinMode(ledPinSimple, OUTPUT);
        digitalWrite(ledPinSimple, false);
    }

    fan.init(boardConf);

    bflow.init(boardConf);
    // a boost's output follows Vin with no pack; a backflow switch may sit between the Vout sense and the pack
    assert_throw(!charger.params.vbatAuto || (!converter.boost() && (!bflow || bfBat)),
                 "vout_max=auto needs a buck with Vout sensed at the pack: no backflow switch, or bflow_bat=1");
    if ((bfBat || hsClampConf) && !hsIdleCheck())
        ESP_LOGW("mppt", "board.conf bflow_bat/hs_clamp ignored: needs a backflow switch, a buck and Iout sensed");
    else if (hsClampConf && !batIBipolar())
        ESP_LOGW("mppt", "board.conf hs_clamp ignored: the Iout sensor cannot read reverse current");
    lvPgood.init(boardConf);
    meter.load();
    if (targetPwmCnt) {
        if (!limits.reverse_current_paranoia) {
            converter.enableSyncRect(true);
            bflow.enable(true);
        }
    } else if (bootManualZero) {
        // Nothing switches, so this is the zero-current calibration the sweep would have run.
        // Sync rect and back-flow stay off until a `dc N` / `sync` asks for them.
        sampler.startCalibration();
    } else if (psuBootQueued || g_app.psuMode()) {
        // At boot the queued Enable/EnablePv hasn't been applied by the RT consumer yet, so
        // psuMode() alone is false here — without psuBootQueued this would fall into the
        // sweep (and only calibrate as its side effect).
        sampler.startCalibration();
        ESP_LOGI("mppt", "PSU mode: calibration started, converter arm deferred to RT loop");
    } else if (charger.restorePending() || charger.staleFull()) {
        // the start waits for the BMS (loopRTNewData): a restored latch or stale-full hold-off then holds it off
        sampler.startCalibration();
        ESP_LOGI("mppt", "%s kept across the reset: boot sweep deferred",
                 charger.staleFull() ? "stale-full hold-off" : "termination");
    } else {
        startSweep();
    }
}

void MpptController::telemetry() {
#if defined(CONFIG_FUGU_WITH_NETW) || defined(CONFIG_FUGU_WITH_BLE_TELE)
#ifdef CONFIG_FUGU_WITH_NETW
    bool netReady = WiFi.isConnected() && tele.influxdbHost && timeSynced;
#else
    constexpr bool netReady = false;
#endif
#ifdef CONFIG_FUGU_WITH_BLE_TELE
    bool bleReady = teleBleStreaming();
#else
    constexpr bool bleReady = false;
#endif
    if ((!netReady && !bleReady && !teleMqttActive()) || sampler.halted)
        return;

    if (wallClockUs() - _lastPointWrite < g_teleMinPointUs) {
        return;
    }

    auto I_phys_smooth = (sensorPhysicalI->ewm.avg.get());
    auto V_phys_smooth = (sensorPhysicalU->ewm.avg.get());
    //auto Vout(sensors.Vout->ewm.avg.get());
    float power_smooth = I_phys_smooth * V_phys_smooth;
    float power = sensorPhysicalI->med3.get() * sensorPhysicalU->med3.get();


    auto point = makeTelePoint("mppt");
    point.addTag("device", getHostname().c_str());
    point.addField("I", sensorPhysicalI->med3.get(), 3);
    point.addField("Ui", sensors.Vin->med3.get(), 2);
    point.addField("Uo", sensors.Vout->med3.get(), 2);
    //point.addField("U", V_phys_smooth, 2);
    point.addField("P", power, 2);
    if (withDebugFields)
        point.addField("P_smooth", power_smooth, 2);
    //point.addField("U_out", Vout, 2);

    point.addField("E", meter.energyWh(), 1);
    point.addField("E_today", meter.dailyEnergyMeter.today.energyYield, 1);

    const bool all = teleSparse();
    if (all || (_teleNumPoints % 20) == 0) {
        point.addField("pwm_dir_f", cntrlValue, 2);
        point.addField("mppt_state", int(ctrlState.mode));
        point.addField("P_max_today", meter.dailyEnergyMeter.today.pinMax, 1);
        const uint32_t nowS = (uint32_t) (wallClockUs() / 1000000);
        float ro = outZ.get(nowS);
        if (std::isfinite(ro))
            point.addField("Ro", ro * 1e3f, 2); // mΩ
        const float rc = charger.wire.own(nowS), rb = charger.wire.shared(nowS);
        if (std::isfinite(rc)) {
            point.addField("Rc", rc * 1e3f, 2); // mΩ
            point.addField("Rb", rb * 1e3f, 2);
        }
#if CONFIG_FUGU_WITH_WIRE_GUARD
        const auto &wg = charger.wireGuard;
        if (wg.conf.mode) {
            point.addField("wf", (int) wg.wf());
            const float pw = wg.pw();
            if (std::isfinite(pw)) point.addField("Pw", pw, 2);
        }
#endif
        if (const uint8_t hs = hsFault.load(std::memory_order_relaxed)) point.addField("hs_short", (int) hs);
        if (bfFail.load(std::memory_order_relaxed)) point.addField("bf_fail", 1);
    }

    if (all || (_teleNumPoints % 40) == 0) {
        point.addField("mcu_temp", ucTemp.lastFresh(), 1); // TODO to frequent
        point.addField("ntc_temp", ntc.lastFresh(), 1); // TODO to frequent
        if (vddPin && std::isfinite(*vddPin)) point.addField("vdd", *vddPin, 3);
        point.addField("lag", (int) g_app.maxLoopLag); // peak RT-loop lag (µs), resets on reset-lag
        point.addField("rect_off", rectCal.offset()); // counts
        point.addField("heap", (int) heap_caps_get_free_size(MALLOC_CAP_DEFAULT));
        point.addField("heap_min", (int) heap_caps_get_minimum_free_size(MALLOC_CAP_DEFAULT));
        const auto &bs = charger.batSt;
        if (bs.haveValidCellVoltage()) point.addField("vcell", bs.vcell_high, 3);
        if (bs.vcell_high > 0) point.addField("bms_age", (int) coarseTicksToSec(bs.cellAgeTicks()));
        if (const float ib = bs.ibatSmoothed(); std::isfinite(ib) && charger.ibatRecent()) point.addField("ibat", ib, 2);
        point.addField("chg", (int) charger.state());
        point.addField("bal", charger.balanceDue() ? (int) charger.balanceInBandS() : 0);
        point.addField("ah_full", bs.coulombCounter.deficit(), 1);
    }

    point.addField("pwm_duty", converter.getCtrlOnPwmCnt());
    if (g_app.psuMode() && (all || (_teleNumPoints % 10) == 0))
        point.addField("Vset", getPsuSetpoint(), 2); // moving in PV-sim, constant in plain PSU
    if (!converter.disabled() && (all || (_teleNumPoints % 10) == 0)) {
        point.addField("pwm_ls_duty", converter.getRectOnPwmCnt());
        point.addField("pwm_ls_max", converter.getRectOnPwmMax());
        point.addField("pwm_dcm", converter.inDCM());
    }


    if (ctrlState.mode == MpptControlMode::MPPT) {
        if (withDebugFields) {
            auto dP = tracker.dP;
            point.addField("P_filt", tracker._curPower, 2);
            point.addField("P_prev", tracker._lastPower, 2);
            point.addField("dP", dP, 2);

            //point.addField("P_filt", tracker.pwmPowerTable[buck.getBuckDutyCycle()].get(), 1);
            //point.addField("P_filt", tracker._powerBuf.getMean(), 1);
            if (std::abs(dP) < tracker.minPowerStep) {
                point.addField("dP_thres", 0.0f, 2);
            } else {
                point.addField("dP_thres", dP, 2);
            }
        }
    }

    if (!limIdxSampled.empty()) {
        point.addField("cv_lim_idx", limIdxSampled.pop());
    }

    // noise fingerprint: the last kept window with its id, at the 20th-point cadence (any producer, any interval)
    if (noiseFp.kept && (all || (_teleNumPoints % 20) == 0)) {
        point.addField("fp_id", (int) noiseFp.kept);
        point.addField("fp_age", (int) NoiseFp::ageS((uint32_t) wallClockMs(), noiseFp.tMs));
        char k[16];
        uint8_t i = 0;
        for (auto *x: sampler.realSensors) {
            if (i >= NoiseFp::MaxS) break;
            const auto &c = noiseFp.ch[i++];
            if (x->params.unit == 'C' || std::isnan(c.resid)) continue;
            snprintf(k, sizeof k, "nz_%s", x->params.teleName);
            point.addField(k, c.resid, 5);
            if (!NoiseFp::spikesValid(*x)) continue;
            snprintf(k, sizeof k, "sp_%s", x->params.teleName);
            point.addField(k, (int) c.spikes);
        }
        static const char *const dk[2][2] = {{"dp0_s", "dpx_s"}, {"dp0_h", "dpx_h"}};
        for (uint8_t m = 0; m < 2; ++m) {
            const auto &d = noiseFp.dec[m];
            if (d.tMs != noiseFp.tMs) continue;
            point.addField(dk[m][0], d.sd, 3);
            point.addField(dk[m][1], d.xr, 3);
        }
        if (sampler.rippleDet.configured()) {
            point.addField("r_hz", sampler.rippleLastHz_[0], 2);
            point.addField("r_st", (int) sampler.rippleHeld_);
            if (std::isfinite(sampler.rippleDet.h21())) point.addField("r_h21", sampler.rippleDet.h21(), 3);
        }
    }

    point.setTimeMs();

    telemetryAddPoint(point, 80);
    _lastPointWrite = wallClockUs();
    _teleNumPoints++;
#endif
}

extern SynchronousConverter converter;
extern MpptController mppt;

void MpptController::hsShortRt(uint32_t nowMs) {
    if (hsClearReq.exchange(false, std::memory_order_acq_rel)) hsClearRt(); // also a latch restored on any topology
    if (unlikely(g_hwOvTrip)) { // main.cpp keeps the alert while the clamp is pending, ramping or held
        if (const uint8_t f = hsFault.load(std::memory_order_relaxed); f && f != HsOff)
            hsGatesOffRt("OV alert");
    }
    if (converter.boost()) return;
    auto &g = hsGuard;
    if (unlikely(bfTest.mode.load(std::memory_order_relaxed) && !g_app.manualPwm())) RT_COLD(
        // the mode changed under the self-test: drop its exemptions and pinned LS
        bfTest.mode.store(0);
        converter.setManualRect(-1);
        bflow.lockOff.fetch_and((uint8_t) ~BackflowDriver::LockSelftest);
    );

    const bool idle = hsIdleCheck();
    if (idle) {
        const Sensor &s = *sensorPhysicalI;
        const auto &cc = s.params.calibrationConstraints;
        const float ofs = cc.calibrateOffset && s.calibrationComplete ? s.calibrationAvg : 0.f;
        const float iMin = std::max(.3f, .2f * cc.maxAbsValue), iRaw = s.ewm.avg.get() + ofs;
        if (g.update(nowMs, converter.disabled(), sensors.Vin->ewm.avg.get(), sensors.Vout->ewm.avg.get(), iRaw, iMin,
                     std::max(2.f * iMin, 2.f * cc.maxAbsValue), g_app.psuMode() ? NAN : computeOvThreshold(),
                     !bflow.state()))
            hsLatchRt(nowMs, g.current(iRaw), g.byVoltage ? 'V' : 'I');
        const uint8_t f = hsFault.load(std::memory_order_relaxed);
        const float i = g.current(s.med3.get() + ofs);
        if (f == HsClamped || f == HsRamp) {
            // the clamp parks the switch node at ground: battery current through it means a conducting BF
            if (std::isfinite(i)) hsRise = i >= -.5f && i <= std::max(hsI0, 0.f) + .5f ? 0 : hsRise + 1; // NaN holds
            if (hsRise >= 2) RT_COLD(
                converter.clampLs(false);
                bflow.enable(false);
                hsFault.store(HsOff);
                hsClampUnsafe.store(true); // persisted by core 0, until a fresh blocks pass
                ESP_LOGE("hs-short", "I %.2f A under the LS %s (%.2f A before): released, all gates off", i,
                         f == HsRamp ? "ramp" : "clamp", hsI0);
            );
            else if (f == HsRamp) hsRampRt(nowMs);
            else if (nowMs - hsClampMs >= 250) {
                hsClampMs = nowMs;
                if (hsClampAllowed(hsWhy.load(std::memory_order_relaxed) == 'V')) converter.clampLs(true); // after a force-off elsewhere
                else hsGatesOffRt("clamp no longer armed");
            }
        } else if (f == HsPending) hsPendingRt(nowMs, i);
    }
    const bool inh = idle ? g.blocks() : g.latched;
    if (inh != converter.startInhibited(SynchronousConverter::InhibitHs))
        converter.inhibitStart(inh, SynchronousConverter::InhibitHs);
}

__attribute__((cold, noinline)) void MpptController::hsClearRt() {
    auto &g = hsGuard;
    if (converter.lsClamped() || hsFault.load(std::memory_order_relaxed) == HsRamp) converter.clampLs(false);
    bflow.lockOff.fetch_and((uint8_t) ~BackflowDriver::LockHsShort);
    g.latched = g.suspect = g.clean = false, g.needCheck = true;
    hsWhy.store(0);
    if (converter.boost()) converter.inhibitStart(false, SynchronousConverter::InhibitHs); // nothing else syncs it
    hsFault.store(0);
    ESP_LOGW("hs-short", "cleared%s", hsIdleCheck() ? ", start blocked until checked again" : "");
}

// The clamp is only safe for the LS at night: by day the input caps dump through the shorted HS and the LS.
__attribute__((cold, noinline)) void MpptController::hsLatchRt(uint32_t nowMs, float i, char why) {
    hsGuard.latched = true;
    bflow.lockOff.fetch_or(BackflowDriver::LockHsShort);
    bflow.enable(false);
    converter.inhibitStart(true, SynchronousConverter::InhibitHs);
    const bool clamp = hsClampAllowed(why == 'V');
    hsI0 = i, hsClampMs = nowMs, hsRise = 0, hsArm.low = false;
    hsWhy.store(why);
    hsFault.store(clamp ? HsPending : HsOff);
    converter.disable();
    ESP_LOGE("hs-short", "HS short (%c): %.2f A, Vin %.2f Vout %.2f; start blocked, all gates off%s", why, i,
             sensors.Vin->ewm.avg.get(), sensors.Vout->ewm.avg.get(), clamp ? ", clamp pending Vin<9V" : "");
}

__attribute__((cold, noinline)) void MpptController::hsGatesOffRt(const char *why) {
    converter.clampLs(false);
    hsFault.store(HsOff);
    ESP_LOGW("hs-short", "%s: all gates off", why);
}

// RT, each sample while the clamp is pending: arms on Vin below VinMax for HoldMs, re-checks the arming every 250 ms
void MpptController::hsPendingRt(uint32_t nowMs, float i) {
    const bool low = hsArm.update(nowMs, sensors.Vin->ewm.avg.get());
    if (!low && nowMs - hsClampMs < 250) return;
    hsClampMs = nowMs;
    if (!hsClampAllowed(hsWhy.load(std::memory_order_relaxed) == 'V')) return hsGatesOffRt("clamp no longer armed");
    if (!low || std::isnan(i)) return;
    RT_COLD(
        if (i < -.5f) { // battery current into the short: the BF conducts, a clamp would short the battery
            hsClampUnsafe.store(true);
            ESP_LOGE("hs-short", "I %.2f A before the LS ramp: no clamp", i);
            return hsGatesOffRt("BF conducts");
        }
        hsI0 = i, hsRise = 0;
        hsRampUs = (uint32_t) wallClockUs(), hsRampPos = 0;
        hsFault.store(HsRamp);
        hsRampCnt = converter.lsClamps(); // before the pulse: a disable() during it ends the ramp
        if (!converter.lsPulse((uint32_t) std::ceil(HsClampArm::StartNs * 1e-9f * converter.getPwmTickRate()))
            || converter.lsClamps() != hsRampCnt)
            return hsGatesOffRt("LS ramp refused");
        ESP_LOGW("hs-short", "Vin %.2f V below %.0f V for %lu s: LS ramp", sensors.Vin->ewm.avg.get(),
                 HsClampArm::VinMax, (unsigned long) (HsClampArm::HoldMs / 1000));
    );
}

// RT, each sample of the LS ramp: a disable() (a protection) or an OV alert ends it with all gates off
void MpptController::hsRampRt(uint32_t nowMs) {
    if (converter.lsClamps() != hsRampCnt || g_hwOvTrip || !hsClampAllowed(hsWhy.load(std::memory_order_relaxed) == 'V'))
        return hsGatesOffRt("LS ramp stopped");
    // a stalled loop must not skip the ramp: one step advances it by at most StepMaxUs
    const auto now = (uint32_t) wallClockUs();
    hsRampPos += std::min(now - hsRampUs, HsClampArm::StepMaxUs), hsRampUs = now;
    if (hsRampPos < HsClampArm::RampUs) {
        const float rate = converter.getPwmTickRate();
        // a disable() (core 0) or an OV force-off between the check above and the step: undo the step
        if (!converter.lsPulse(HsClampArm::rampTicks(hsRampPos, (uint32_t) std::ceil(HsClampArm::StartNs * 1e-9f * rate),
                                                     converter.pwmMaxDriver())) ||
            converter.lsClamps() != hsRampCnt)
            hsGatesOffRt("LS ramp stopped");
        return;
    }
    RT_COLD(
        hsClampMs = nowMs;
        hsFault.store(HsClamped);
        converter.clampLs(true);
        ESP_LOGW("hs-short", "LS clamped on");
    );
}

// RT, manual mode, each new sample
void MpptController::bfTestRt() {
    const uint8_t m = bfTest.mode.load(std::memory_order_acquire);
    if (converter.disabled()) return;
    if (m & BfStop) return bfTestStopRt();
    if (m & BfToggle) return bfToggleRt(m);
    if (m & BfConducts) bflow.enable(true);
    const float i = sensorPhysicalI->med3.get();
    if (!(m & BfEngage)) {
        if ((m & BfConducts) && !(i <= bfTest.iMax)) RT_COLD( // the CCM search's envelope; NaN stops too
            bfTest.why = std::isnan(i) ? 0 : 5, bfTest.i = i;
            bfTestStopRt();
        );
        return;
    }
    converter.setManualRect(0x7fff); // complementary LS, follows the HS count
    if (i < bfTest.iMin) bfTest.iMin = i;
    if (!(i >= ((m & BfBlocks) ? -.3f : -.5f))) { // NaN stops without a record
        if (!std::isnan(i)) {
            bfTest.i = i, bfTest.vin = sensors.Vin->med3.get(), bfTest.vout = sensors.Vout->med3.get();
            bfTest.d = converter.dutyCtrlEff();
            bfTest.tripped.store(true, std::memory_order_release);
        }
        bfTestStopRt();
    }
}

// the toggle variant's switch and its guards; the current sensor may not see reverse current
void MpptController::bfToggleRt(uint8_t m) {
    const bool on = m & BfOn;
    if (on != bflow.state()) {
        bflow.enable(on);
        bfTest.floorHold = bfTest.holdN, bfTest.iSeen = (uint8_t) sensorPhysicalI->numSamples;
    }
    if (!(m & BfEngage)) {
        if (!(m & BfNoBat)) return;
        converter.setManualRect(0); // LS at its minimum: an asynchronous buck, no reverse path
    } else converter.setManualRect(0x7fff);
    const float i = sensorPhysicalI->med3.get(), d = converter.dutyCtrlEff(),
                y = d * sensors.Vin->med3.get() - sensors.Vout->med3.get();
    uint8_t why = 0;
    if (m & BfNoBat) { // raw samples, two in a row
        const auto &vi = *sensors.Vin, &vo = *sensors.Vout;
        why = !(i >= -.5f && i <= .5f) ? 3
              : (m & BfEngage) && on && !(d * vi.last - vo.last >= -1.f) && !(d * vi.previous - vo.previous >= -1.f) ? 2
              : !(vi.last <= bfTest.vinMax) && !(vi.previous <= bfTest.vinMax) ? 4 : 0;
        // the output follows: forced PWM before the diode mode pumps it further (the switch is off)
        if (!why && !(m & BfEngage) && vo.last >= bfTest.vProof && vo.previous >= bfTest.vProof)
            bfTest.mode.fetch_or(BfEngage, std::memory_order_relaxed);
    } else if (!(m & BfFloor)) return;
    else if (!(y >= -.3f)) why = 2;
    else if (on) {
        if (const auto n = (uint8_t) sensorPhysicalI->numSamples; n != bfTest.iSeen && bfTest.floorHold)
            bfTest.iSeen = n, --bfTest.floorHold;
        if (!bfTest.floorHold && !(i >= bfTest.iFloor)) why = 1;
    }
    if (!why) return;
    RT_COLD(
        bfTest.why = why, bfTest.i = i, bfTest.d = y;
        bfTest.tripped.store(true, std::memory_order_release);
        bfTestStopRt();
    );
}

void MpptController::bfTestStopRt() {
    bfTest.mode.fetch_or(BfStop);
    converter.disable();
    setManualTarget(0);
    converter.setManualRect(-1);
    bflow.enable(false);
}

// One rewrite of coil.conf (littlefs keeps the old file until close), under the admitted persist lock.
bool rectCalPersist(int counts, uint8_t cal) {
    char ns[16], cs[4];
    snprintf(ns, sizeof(ns), "%.0f", rectOffsetNsFromCounts(counts, converter.getPwmTickRate()));
    snprintf(cs, sizeof(cs), "%u", cal);
    ConfFile conf{"/littlefs/conf/coil.conf"};
    const bool ok = conf.update({{"rect_offset_ns", ns}, {"rect_offset_drv", converter.drvName()},
                                 {"rect_offset_cal", cs}}, "rect_offset"); // legacy count key
    if (!ok) ESP_LOGW("rectcal", "coil.conf write failed, retrying");
    return ok;
}

// RT: a sweep whose landing power misses its MPP saw the light change; it does not learn. One maximum and no substring
// count: one re-sweep per 10 min. !ok: not evaluable (limiter, fade stopped), no verdict
// First the landing trim: Vin lags the ramp (C_in V^2 / 2P, ~0.3 s in dim light), so the captured duty
// lies past the MPP, the captured Vin (filtered like the power) does not. Half a step on the sweep's Vin slope onto it.
__attribute__((cold, noinline)) void MpptController::sweepVerdict(uint32_t nowMs, float p, bool ok) {
    _svPhase = 0;
    const float v = sensors.Vin->ewm.avg.get(), dv = v - maxPowerPoint.voltage;
    const float mpp = maxPowerPoint.power, d = mpp > 0 ? p / mpp - 1 : 0;
    if (ok) ESP_LOGI("mppt", "sweep landed %.1f V %.1f W, MPP %.1f V %.1f W", v, p, maxPowerPoint.voltage, mpp);
    // a verdict sweep is bright: its lag is short, a landing off by more than sweep_verify is the light
    if (ok && (_svLandTrim & 1) && !(_svLandTrim & 2 && std::fabs(d) > sweepVerify) && maxPowerPoint.slope > 0 &&
        std::fabs(dv) > 0.03f * maxPowerPoint.voltage) {
        const float d0 = converter.getCtrlOnPwmCnt(), m = (float) (converter.pwmCtrlMax / 64);
        targetDutyCycle = (uint16_t) std::clamp(d0 + std::clamp(dv / (2 * maxPowerPoint.slope), -m, m),
                                                (float) converter.pwmCtrlMin + 1, (float) converter.pwmCtrlMax - 1);
        _svLandTrim &= ~1, _svPhase = 1;
        ESP_LOGI("mppt", "sweep landing trim %.0f -> %hu", d0, targetDutyCycle);
        return;
    }
    // P&O starts afresh, towards the captured Vin
    if (ok) tracker.resetDirection(v > maxPowerPoint.voltage, v), tracker.resume(p);
    if (!(_svLandTrim & 2)) return;
    if (!ok) { // not evaluable: treated as clean, the maxima still teach
        scan.release();
        ESP_LOGI("mppt", "sweep not verified (limiter)");
        return;
    }
    sweepJudge(p, d, true);
    if (_svFlag == 2 && scan.nc <= 1 && !scan.n) _svI = p / v, scheduleResweep(nowMs, d > 0 ? 5000 : 60000);
}

// RT: a sweep cut by the Vout cap held without BMS cell data sweeps again once the data lifts the cap
// RT: from free tracking only; Vin turns at v0 -+ dv (inside the Vin floor and the sweep's Voc)
__attribute__((cold, noinline)) bool MpptController::cinStart(const PsuReq &r) {
    if (g_app.opMode != OpMode::Mppt || g_app.psuMode() || _sweeping || _svPhase || targetDutyCycle ||
        scan.active() || ctrlState.mode != MpptControlMode::MPPT || ctrlState._limiting || converter.disabled() ||
        converter.boost() || sampler.isCalibrating() || rectCal.cal.running() || !r.duty || !(r.k >= 200) || !(r.v > 0))
        return false;
    const float v0 = sensors.Vin->ewm.avg.get(), vf = 1.05f * vinFloor(true);
    _cin.vHi = std::isfinite(scan.voc) && scan.voc > v0 ? std::min(v0 + r.v, v0 + 0.8f * (scan.voc - v0)) : v0 + r.v;
    _cin.vLo = std::max(v0 - r.v, vf);
    if (!(_cin.vHi > v0 + 0.5f && _cin.vLo < v0 - 0.5f)) return false;
    _cin.d0 = converter.getCtrlOnPwmCnt();
    _cin.passMs = (uint16_t) std::min(r.k, 60000.f);
    _cin.rate = 0.1f * converter.pwmCtrlMax * 1000.f / _cin.passMs;
    _cin.n = (uint8_t) std::min<uint16_t>(r.duty, 60) + 1, _cin.mid = true;
    _cin.t = wallClockMs();
    _svPhase = 5;
    ESP_LOGI("mppt", "cin: probe %u passes of %u ms, Vin %.2f..%.2f V from %.2f V, duty %u", r.duty, _cin.passMs,
             _cin.vLo, _cin.vHi, v0, _cin.d0);
    return true;
}

// RT: control value for the probe's duty slope; turns at the Vin bounds, scales the slope toward passMs per pass
__attribute__((cold, noinline)) float MpptController::cinStep(uint32_t nowMs) {
    const float v = sensors.Vin->med3.get();
    const uint32_t dt = nowMs - _cin.t;
    if (dt > 8u * _cin.passMs) {
        UART_LOG_ASYNC("cin: no turn in %lu ms at %.2f V", (unsigned long) dt, v);
        targetDutyCycle = _cin.d0, _svPhase = 4;
        return 0;
    }
    if (_cin.rate > 0 ? v <= _cin.vLo : v >= _cin.vHi) {
        _cin.t = nowMs;
        if (!--_cin.n) {
            UART_LOG_ASYNC("cin: done, last pass %lu ms", (unsigned long) dt);
            targetDutyCycle = _cin.d0, _svPhase = 4;
            return 0;
        }
        const float k = _cin.mid ? 1.f : std::clamp((float) dt / (float) _cin.passMs, 0.5f, 2.f);
        _cin.mid = false, _cin.rate = -_cin.rate * k;
        UART_LOG_ASYNC("cin: turn at %.2f V after %lu ms, %.0f counts/s", v, (unsigned long) dt, _cin.rate);
    }
    return _cin.rate / (kCtrlSlewLimit * (float) converter.pwmCtrlMax);
}

__attribute__((cold, noinline)) void MpptController::capNote(float cap) {
    _capV = !g_app.psuMode() && !charger.batSt.haveValidCellVoltage() ? cap : 0;
}

__attribute__((cold, noinline)) void MpptController::capResweep(uint32_t nowMs) {
    if (!charger.terminationDecided() || !charger.batSt.haveValidCellVoltage()) return;
    if (!charger.chargeHold() && charger.Vout_max() > _capV + 0.2f) {
        ESP_LOGI("mppt", "sweep cap %.2f V lifted to %.2f V", _capV, charger.Vout_max());
        scheduleResweep(nowMs, 3000);
    }
    _capV = 0;
}

__attribute__((cold, noinline)) void MpptController::scheduleResweep(uint32_t nowMs, uint32_t inMs) {
    if (_retryAt && nowMs - _retryAt < 600000) {
        ESP_LOGI("mppt", "re-sweep capped (one per 10 min)");
        return;
    }
    _retryAt = nowMs | 1, _resweepAt = (nowMs + inMs) | 1;
    ESP_LOGI("mppt", "re-sweep in %u s", (unsigned) (inMs / 1000));
}

void MpptController::batDetectLf() {
    auto &p = charger.params;
    if (!p.vbatAuto) return;
    static PackDetect pd;
    static time_us logUs = 0;
    static const char *logWhy = nullptr;
    if (redetectReq.load()) { // persistent Vout-OV (core 1)
        pd = {};
        p.clearCells();
        charger.releaseVoutPinning("persistent OV");
        logWhy = nullptr;
        redetectReq.store(false); // after clearCells(): awaitingDetect() holds the start gate now
        return;
    }
    if (p.haveVbatMax()) {
        const float v = sensors.Vout->ewm.avg.get();
        if (!pd.left(v, converter.disabled(), p.n_cells, p.cv_eoc)) return;
        ESP_LOGW("charger", "pack left the %u-cell band (Vout %.2f V, %s), detecting again", (unsigned) p.n_cells, v,
                 pd.why);
        p.clearCells();
        charger.releaseVoutPinning("pack change");
        logWhy = nullptr;
        return;
    }
    const auto &bs = charger.batSt;
    const bool bms = bs.haveValidCellVoltage();
    const uint32_t now = (uint32_t) wallClockUs(), fresh = BatteryState::VCELL_EXPIRATION_TIME_SEC * 1000000u;
    const float v = sensors.Vout->ewm.avg.get();
    uint8_t n = 0;
    if (charger.hasBmsCellSource() && !bms && wallClockUs() < 30000000) pd.why = "waiting for BMS";
    else
        n = pd.step(v, sensors.Vin->ewm.avg.get(), converter.disabled(), p.cv_eoc, limits.Vout_max,
                    bms ? bs.vcell_high : NAN, bms && now - bs.vpack_t < fresh ? bs.vpack : NAN,
                    bms && now - bs.cell_delta_t < fresh ? bs.cell_delta : NAN);
    if (n) {
        p.setCells(n);
        ESP_LOGI("charger", "pack detected: %u cells at %.2f V -> vout_max %.2f V, fallback %.2f V%s", (unsigned) n, v,
                 p.Vbat_max, p.Vbat_fallback, bms ? ", BMS agrees" : "");
        return;
    }
    const time_us t = wallClockUs();
    if (!logWhy || t - logUs > 60000000 || (pd.why != logWhy && t - logUs > 15000000)) {
        logWhy = pd.why, logUs = t;
        ESP_LOGW("charger", "vout_max=auto: no pack yet (Vout %.2f V): %s", v, pd.why);
    }
}

// RT, off in a no-MPP backoff: a battery coming back (Vout outside the battery band, then 1..2 s inside it again) ends
// the backoff and restarts its doubling. A battery present all along (dawn) never leaves the band. After a sweep the
// Vout cap cut, the cap rising above it and Vout sweeps at once: the start path's BMS wait would end on its timeout.
__attribute__((cold, noinline)) void MpptController::noMppBatCheck() {
    if (!inBackoff()) return;
    const float v = sensors.Vout->ewm.avg.get();
    if (_capV > 0 && !g_app.psuMode() && charger.Vout_max() > std::max(_capV, v) + 0.2f) {
        ESP_LOGI("mppt", "Vout cap %.2f V lifted to %.2f V, no-MPP backoff cleared", _capV, charger.Vout_max());
        clearBackoff();
        startSweep();
        return;
    }
    if (!charger.params.haveVbatMax()) return;
    const bool tick = (wallClockUs() >> 20) & 1, flip = tick != _noMpp.tick;
    _noMpp.tick = tick;
    if (v < charger.params.n_cells * 2.5f || v > charger.params.Vbat_max * 1.03f) {
        _noMpp.open = true, _noMpp.inBand = 0;
        return;
    }
    if (!_noMpp.open || !flip || ++_noMpp.inBand < 2) return;
    _noMpp = {};
    clearBackoff();
    ESP_LOGI("mppt", "battery back (Vout %.1f V), no-MPP backoff cleared", v);
}

// RT: d, the landing or the worst return-pass probe against the down-pass, beyond sweep_verify flags the sweep. A sky
// change can hide the dips between maxima from the sweep: with a known substring count a scan probes them (rescan).
__attribute__((cold, noinline)) void MpptController::sweepJudge(float p, float d, bool rescan) {
    _svLand = p, _svFlag = std::fabs(d) > sweepVerify ? 2 : 1;
    if (_svFlag == 1) scan.release(true);
    else scan.drop(), scan.force = rescan && scan.n > 1 && scan.voc > 0;
    ESP_LOGI("mppt", "sweep %s: landed %.0f W, off by %+.0f %%%s", _svFlag == 1 ? "verified" : "flagged", p, 100 * d,
             scan.force ? ", scan now" : "");
}

// core 0: learn from the last sweep; save a grown count once a flash write is safe
void MpptController::scanLf(bool flashSafe) {
    scan.learn();
    if (flashSafe) scanSave();
}

// core 0: one tracker.conf rewrite when the learned count grew; a value set by hand since then is kept
void MpptController::scanSave() {
    if (!scan.unsaved()) return;
    ConfFile conf{"/littlefs/conf/tracker.conf"};
    if (conf.getByte("pv_substrings", 0) != scan.saved) {
        scan.saved = scan.n;
        return;
    }
    char v[4];
    snprintf(v, sizeof v, "%u", scan.n);
    if (conf.update({{"pv_substrings", v}})) scan.saved = scan.n;
    else ESP_LOGW("mppt", "tracker.conf write failed, retrying");
}

// The prefix through sum is the original RTC layout. undatedMs tracks the part
// of each displayed total earned while awaiting a clock sync after a dated sample.
struct ModeRtc {
    uint32_t magic, dayS, ms[MpptController::MtNum], sum;
    uint32_t undatedMs[MpptController::MtNum];
};
static RTC_NOINIT_ATTR ModeRtc s_mode;
static constexpr uint32_t kModeMagic = 0x4d540000u | sizeof(ModeRtc);
static constexpr uint32_t kModeMagicV1 = 0x4d540000u | offsetof(ModeRtc, undatedMs);

static uint32_t modeSum(const ModeRtc &r) {
    uint32_t h = r.magic ^ r.dayS;
    for (const uint32_t v: r.ms) h = h * 0x01000193u ^ v;
    if (r.magic == kModeMagic)
        for (const uint32_t v: r.undatedMs) h = h * 0x01000193u ^ v;
    return h;
}

static bool modeValid(const ModeRtc &r) {
    return (r.magic == kModeMagic || r.magic == kModeMagicV1) && r.sum == modeSum(r);
}

const uint32_t *MpptController::modeTimeMs() {
    static constexpr uint32_t zero[MtNum]{};
    return modeValid(s_mode) ? s_mode.ms : zero;
}
#ifdef FUGU_HOST_SIM
void MpptController::modeTimeBoot(bool rtcLost) {
    _modeStarted = false;
    _modeDay = {};
    if (rtcLost) s_mode.sum ^= 1;
}
#endif

std::optional<bool> MpptController::solarInput() const {
    if (!sensors.Vin) return std::nullopt;
    const float vin = sensors.Vin->ewm.avg.get();
    if (!std::isfinite(vin)) return std::nullopt;
    const bool running = !converter.disabled() && g_app.opMode.load() == OpMode::Mppt;
    if (converter.boost()) {
        if (!std::isfinite(limits.Vin_min)) return std::nullopt;
        return running || vin > limits.Vin_min;
    }
    if (!sensors.Vout) return std::nullopt;
    const float vout = sensors.Vout->ewm.avg.get(), median = sensors.Vin->med3.get();
    if (!std::isfinite(vout) || !std::isfinite(median)) return std::nullopt;
    return running || std::min(vin, median) > vout + 1;
}

void MpptController::modeTimeLf(uint32_t nowMs, std::time_t now, std::optional<bool> pv,
                                SolarNightSample rtc, SolarNightRtc *night) {
    auto &r = s_mode;
    const uint32_t dt = _modeStarted ? nowMs - _modeLastMs : 0;
    _modeLastMs = nowMs;
    if (!_modeStarted) {
        if (!modeValid(r)) r = {};
        else if (r.magic == kModeMagicV1) std::fill_n(r.undatedMs, MtNum, 0u);
        r.magic = kModeMagic;
        _modeDay.stamp = r.dayS;
        if (night) _modeDay.restoreNight(*night, rtc, nowMs);
        _modeStarted = true;
    }
    const bool dated = SolarDayClock::hasWallTime(now);
    const bool rolled = _modeDay.update(now, nowMs, pv);
    if (rolled) {
        if (dated) std::copy_n(r.undatedMs, MtNum, r.ms); // sync found a later day: keep only new minutes
        else std::fill_n(r.ms, MtNum, 0u);              // six clockless dark hours finished the whole day
    }
    if (dated || rolled) std::fill_n(r.undatedMs, MtNum, 0u);
    r.dayS = static_cast<uint32_t>(_modeDay.stamp);
    if ((!rolled || (dated && _modeWasUndated)) && pv.value_or(false) && dt <= 60000 &&
        !g_app.manualPwm() && !g_app.psuMode()) {
        const uint8_t chg = charger.termCond.stalePaused() ? 5 : charger.state(); // a stale pause holds float
        ModeBucket b;
        if (converter.disabled()) b = chg == 5 ? MtFloat : noMppBackoff() ? MtLow : MtOff;
        else if (_sweeping) b = MtSweep;
        else if (!ctrlState._limiting) b = chg == 5 ? MtFloat : MtMppt;
        else switch (ctrlState.limIdx) {
            case 0: b = MtLow; break;
            case 1: b = chg == 5 ? MtFloat : MtCv; break;
            case 3: b = chg == 5 ? MtFloat : chg && chg < 4 ? MtCv : MtIlim; break;
            case 4: b = MtDerate; break;
            default: b = MtIlim;
        }
        r.ms[b] += dt;
        if (!dated && SolarDayClock::hasWallTime(r.dayS)) r.undatedMs[b] += dt;
    }
    _modeWasUndated = !dated;
    r.sum = modeSum(r);
    if (night) _modeDay.saveNight(*night, rtc, nowMs);
}

void MpptController::rectCalLf() {
    if (!sensorPhysicalI) return;
    const auto nowS = (uint32_t) (wallClockUs() / 1000000);
    rectCal.lf(converter, nowS, sensorPhysicalI->ewm.avg.get() * sensorPhysicalU->ewm.avg.get(),
               sensors.Vin->ewm.avg.get() / sensors.Vout->ewm.avg.get());
    const auto t0 = (uint32_t) wallClockUs();
    const bool was = rectCal.unsaved();
    rectCal.saveNow(converter, nowS, [] { vTaskDelay(pdMS_TO_TICKS(2)); });
    if (was && !rectCal.unsaved())
        ESP_LOGI("rectcal", "save took %lu us", (unsigned long) ((uint32_t) wallClockUs() - t0));
}

void MpptController::shutdownDcdc(const char *who, uint32_t backoffSec) {
    if (!strstr(who, "Vout-OV")) ovPersistSinceMs = 0;
    _limitPert = 0;
    lvPgood.release();
    for (float z = mcBfZero.load(std::memory_order_relaxed);
         z == z && z != INFINITY && !mcBfZero.compare_exchange_weak(z, INFINITY, std::memory_order_relaxed);) {}
#ifdef FUGU_HOST_SIM
    if (g_simShutdownSeam) g_simShutdownSeam();
#endif
    bflow.enable(false);
    converter.disable();
#ifdef FUGU_HOST_SIM
    if (g_simShutdownOffSeam) g_simShutdownOffSeam();
#endif
    if (backoffSec) {
        _noMpp.armed = false;
        // PSU fast-retry: only for transient faults (Vout-OV, supply-UV). Other faults
        // (sensor-fail, revI, highI) keep their normal backoff even in PSU mode.
        // stopAndBackoff caller is maintenance, not a fault — don't count it.
        bool psuFastRetry = g_app.psuMode() && backoffSec <= 5
            && strcmp(who, "stopAndBackoff") != 0
            && (strstr(who, "Vout-OV") || strstr(who, "supply-UV"));
        if (psuFastRetry) {
            auto nowMs = wallClockMs();
            if (nowMs - psuTripWindowStart > 60000) {
                psuTripWindowStart = nowMs;
                psuTripCount.store(0, std::memory_order_relaxed);
            }
            const uint8_t tripCount = psuTripCount.fetch_add(1, std::memory_order_relaxed) + 1;
            if (tripCount > 8) {
                psuLatched = true;
                _backoffUntilUs = wallClockUs() + 30000000ULL;
                _backoffArmedSec = 30;
                ESP_LOGE("mppt", "PSU latch [%s] (%u trips)", who, tripCount);
            } else if (tripCount > 4) {
                psuEscalated = true;
                if (!inBackoff() || backoffSec > _backoffArmedSec) {
                    _backoffUntilUs = wallClockUs() + static_cast<time_us>(backoffSec) * 1000000ULL;
                    _backoffArmedSec = backoffSec;
                    ESP_LOGW("mppt", "PSU escalated backoff %lus [%s] (trip %u)",
                             (unsigned long) backoffSec, who, tripCount);
                }
            } else {
                _backoffUntilUs = wallClockUs() + 100000ULL;
                _backoffArmedSec = 0;
                ESP_LOGW("mppt", "PSU fast retry [%s] (trip %u)", who, tripCount);
            }
        } else {
            if (!inBackoff() || backoffSec > _backoffArmedSec) {
                _backoffUntilUs = wallClockUs() + static_cast<time_us>(backoffSec) * 1000000ULL;
                _backoffArmedSec = backoffSec;
                _noMpp.armed = !strcmp(who, "sweep-no-mpp");
                if (!_noMpp.armed)
                    ESP_LOGW("mppt", "backoff %lus [%s]%s", (unsigned long) backoffSec, who,
                             _sweeping ? " mid-sweep" : "");
                else
                    ESP_LOGI("mppt", "backoff %lus [%s]", (unsigned long) backoffSec, who);
            }
        }
        _sweeping = false;
    }
}

const char *MpptController::startBlockReason() const {
    if (psuLatched) return "psu-latch";
    if (converter.startInhibited(SynchronousConverter::InhibitBoot)) return "restart";
    if (converter.startInhibited(SynchronousConverter::InhibitHs)) return hsFault.load() ? "hs-short" : "hs-check";
    if (converter.startInhibited(SynchronousConverter::InhibitBf)) return "bf-fail";
    if (converter.startInhibited(SynchronousConverter::InhibitOv)) return "ov-unarmed";
    if (converter.startInhibited(SynchronousConverter::InhibitCal)) return "conf-save";
    if (g_app.psuMode()) {
        const auto feasibility = currentPsuFeasibility();
        if (feasibility == PsuSetpointError::BoostBelowInput)
            return "psu-boost-setpoint";
        if (feasibility == PsuSetpointError::OvLimitConflict)
            return "psu-ov-conflict";
    }
    if (awaitingPack()) return "bat-detect";
    if (inBackoff()) return "backoff";
    if (charger.wireTripped()) return "wire-trip";
    if (const char *t = tempStartBlock()) return t;
    if (!g_app.psuMode() && !vinStartOk()) return "Vin-Vout";
    if (minPulseStartBlocked(std::max(sensors.Vout->ewm.avg.get(), g_app.psuMode() ? psuVsetpoint : 0.f)))
        return "minpulse-M";
    if (g_app.psuMode() && sensors.Vout && sensors.Vout->last > computeOvThreshold() * 0.98f)
        return "Vout-still-OV";
    if (boardPowerSupplyUnderVoltage(true)) return "supply-UV";
    if (sampler.isCalibrating()) return "calibrating";
    if (filtersEmpty()) return "filters-empty";
    if (converter.startInhibited(SynchronousConverter::InhibitIdle)) return kIdleBlock; // last: the only blocker
    return nullptr;
}

bool MpptController::protectLf(bool ignoreUV) {
    //auto nowMs = loopWallClockMs();

    // power supply under-voltage shutdown
    if (boardPowerSupplyUnderVoltage() and not ignoreUV) {
        if (!converter.disabled())
            ESP_LOGW("mppt", "Supply under-voltage! Vin %.1f and Vout %.1f < 10", sensors.Vin->last,
                 sensors.Vout->last);
        shutdownDcdc("supply-UV");
        rt_defer([](void *m, float, float) { ((MpptController *) m)->meter.commit(); }, this);
        return false;
    }

    if (awaitingPack()) { // batDetectLf() measures with the converter off
        shutdownDcdc("bat-detect");
        return false;
    }

    // detect battery voltage
    // TODO move this to charger ?
    if (!g_app.psuMode() && !charger.params.vbatAuto && !charger.params.haveVbatMax()) {
        auto vout = sensors.Vout->calibrationAvg;
        float detectedVout_max = detectMaxBatteryVoltage(vout);
        if (std::isnan(detectedVout_max)) {
            ESP_LOGW("mppt", "Unable to detect battery voltage Vout=%.2fV", vout);
            converter.disable();
            rt_defer([](void *s, float, float) { ((ADC_Sampler *) s)->startCalibration(); }, &sampler);
            return false;
        } else {
            ESP_LOGI("mppt", "Detected max battery voltage %.2fV (from Vout=%.2fV)", detectedVout_max, vout);
            charger.params.Vbat_max = min(limits.Vout_max, detectedVout_max);
        }
    }

    static bool staleLogged = false;
    if (unlikely(tempStale())) {
        RT_COLD(
        if (!staleLogged) ESP_LOGE("mppt", "temperature stale (ntc=%d mcu=%d), shutdown",
                                   (int) ntc.fresh(), (int) ucTemp.fresh());
        staleLogged = true;
        shutdownDcdc("temp-stale", 5);
        );
        return false;
    }
    staleLogged = false;

    if (unlikely(ntc.last() > limits.Temp_max || ucTemp.last() > limits.Temp_max)) {
        RT_COLD(
        ESP_LOGE("mppt", "Temp %.1f (or mcu %.1f) > %.1f°C, shutdown", ntc.last(), ucTemp.last(), limits.Temp_max);
        shutdownDcdc("temp", 5);
        );
        return false;
    }

    if (unlikely(charger.wireTripped())) {
        RT_COLD(
        ESP_LOGE("mppt", "wire fault trip, shutdown (wire-reset to clear)");
        shutdownDcdc("wire-trip", 5);
        );
        return false;
    }

    return true;
}

bool MpptController::protect(bool ignoreUV) {
    auto nowMs = wallClockMs();

    if (unlikely(g_hwOvTrip)) {
        g_hwOvTrip = false;
        RT_COLD(
        ESP_LOGE("mppt", "INA226 bus OV alert, Vin %.2f Vout %.2f", sensors.Vin->last, sensors.Vout->last);
        shutdownDcdc("hw-OV");
        );
        return false;
    }

    if (g_app.psuMode()) {
        const auto feasibility = currentPsuFeasibility();
        if (feasibility == PsuSetpointError::BoostBelowInput
            || feasibility == PsuSetpointError::OvLimitConflict) {
            RT_COLD(
            if (!psuLatched.exchange(true, std::memory_order_relaxed)) {
                ESP_LOGE("mppt", "active PSU setpoint %.2f V became infeasible (Vin %.2f V, OV %.2f V)",
                         psuVsetpoint, sensors.Vin ? sensors.Vin->ewm.avg.get() : NAN,
                         getExplicitOvLimit());
                shutdownDcdc("psu-setpoint-infeasible", 30);
            }
            );
            return false;
        }
    }

    // input over-voltage
    if (sensors.Vin->last > limits.Vin_max) {
        // input over-voltage
        RT_COLD(
        ESP_LOGW("mppt", "Vin %.1f > %.1f!", sensors.Vin->last, limits.Vin_max);
        shutdownDcdc("Vin-OV");
        );
        return false;
    }

    if (bmsCutoff()) {
        RT_COLD(
        ESP_LOGE("mppt", "BMS cut-off? Iout %.2f (avg %.2f) Vout %.2f (avg %.2f) Vin %.2f (avg %.2f)",
                 sensors.Iout->med3.get(), sensors.Iout->ewm.avg.get(),
                 sensors.Vout->med3.get(), sensors.Vout->ewm.avg.get(),
                 sensors.Vin->med3.get(), sensors.Vin->ewm.avg.get());
        shutdownDcdc("BMS-cutoff", 30);
        );
        return false;
    }

    // output over-voltage
    // An explicit `ovset` overrides the derived threshold (issue #59). Without it the threshold
    // is derived from Vbat_max × a factor (1.03 with reverse_current_paranoia, 1.5 without).
    // Until the battery is identified, the hard configured ceiling is the only threshold we
    // have. Deriving one from an unusable Vbat_max instead would yield ~0 and trip OV on any
    // output voltage — and protectLf()'s re-detect never runs, because a trip returns before it.
    // Release the downward-retarget hold once Vout is inside the new band (same 2 % margin
    // as startBlockReason), or when PSU mode is gone.
    if (std::isfinite(psuOvHoldBase)
        && (!g_app.psuMode() || !std::isfinite(psuVsetpoint)
            || sensors.Vout->last < 0.98f * psuVsetpoint
                                    * (limits.reverse_current_paranoia ? 1.03f : 1.5f)))
        psuOvHoldBase = NAN;
    auto ovTh = computeOvThreshold();
    //if (adcSampler.med3.s.chVout.get() > ovTh) {
    if (sensors.Vout->last > ovTh) {
        RT_COLD(
        //  && sensors.Vout->previous > ovTh * 0.9f
        bool wasDisabled = converter.disabled();
        shutdownDcdc("Vout-OV");

        auto vout = std::max(sensors.Vout->last, sensors.Vout->previous);

        if (!wasDisabled)
            ESP_LOGW("mppt", "Vout %.1fV (prev=%.1fV,ewma=%.1fV,std=%.4f,D=%hu) > %.1fV + 5pct!",
                 sensors.Vout->last, sensors.Vout->previous,
                 sensors.Vout->ewm.avg.get(), sensors.Vout->ewm.std.get(), converter.getCtrlOnPwmCnt(),
                 ovTh
        );


        if (!g_app.psuMode()) {
            if (!ovPersistSinceMs) ovPersistSinceMs = nowMs ? nowMs : 1;
            if (nowMs - ovPersistSinceMs > 20000) {
                // Persistent OV: only a detected pack (vout_max=auto) is detected again. A configured
                // vout_max or a `vset` stays: clearing it widens the OV threshold to the board ceiling (#59).
                auto &p = charger.params;
                if (p.vbatAuto && !p.vbatMaxExplicit) {
                    ESP_LOGW("mppt", "Vout OV persists, detecting the pack again");
                    redetectReq.store(true); // batDetectLf() clears the pack on core 0
                    sampler.startCalibration();
                } else {
                    ESP_LOGE("mppt", "Vout OV persists %.1fs, keeping Vbat_max=%.2fV (%s)",
                             (float) (nowMs - ovPersistSinceMs) / 1000.f, p.Vbat_max,
                             p.vbatMaxExplicit ? "vset" : "charger.conf");
                }
                ovPersistSinceMs = nowMs ? nowMs : 1;
            }
        } else {
            ovPersistSinceMs = 0;
        }

        rt_defer([](void *l, float v, float th) {
            ((LCD *) l)->displayMessageF("OV shutdown!\nVout=%.1fV max=%.1fV", 10000, v, th);
        }, &lcd, vout, ovTh);
        );

        return false;
    }


    // input over current
    if (sensors.Iin->last > limits.Iin_max * 1.3f && !converter.disabled()) {
        RT_COLD(
        shutdownDcdc("Iin-OC");
        ESP_LOGW("mppt", "Iin %.1f >1.3x lim (Iout=%.1f Vin=%.2f), shutdown",
                 sensors.Iin->last,
                 sensors.Iout->last, sensors.Vin->last);
        );
        return false;
    }

    // output over current
    if ((sensors.Iout->last > limits.Iout_max * 1.5f
         or sensors.Iout->med3.get() > limits.Iout_max * 1.25f
         or sensors.Iout->ewm.avg.get() > limits.Iout_max * 1.15f
        ) and not converter.disabled()) {
        RT_COLD(
        shutdownDcdc("Iout-OC", 30);
        ESP_LOGW("mppt", "Iout %.2f (med %.2f avg %.2f) >lim %.2f, shutdown", sensors.Iout->last,
                 sensors.Iout->med3.get(), sensors.Iout->ewm.avg.get(), limits.Iout_max);
        );
        return false;
    }

    const bool bfT = bfTest.mode.load(std::memory_order_relaxed); // the self-test drives reverse current itself
    if (sensorPhysicalI->last < -1 && sensorPhysicalI->previous < -1 && !converter.forcedPwm_() && !bfT) {
        RT_COLD(
        if (sensors.Iout->ewm.avg.get() > 10) {
            //buck.halfDutyCycle();
            shutdownDcdc("revI-highAvg");
            ESP_LOGE("MPPT", "Reverse I %.2fA, noise? high avg, shutdown", sensorPhysicalI->last);
        } else {
            if (bflow.state() || converter.getRectOnPwmCnt() > converter.getRectOnPwmMin())
                ESP_LOGE("MPPT", "Reverse I %.2fA, noise? disable BFC+LS FET (pwm=%hu)",
                     sensorPhysicalI->last, converter.getCtrlOnPwmCnt());
            bflow.enable(false); // reverse current
            converter.syncRectMinDuty();
        }
        );
    }

    if (sensorPhysicalI->ewm.avg.get() < -1 /*&& !converter.forcedPwm_()*/) {
        RT_COLD(
        if (!converter.disabled())
            ESP_LOGE("MPPT", "Reverse avg current %.1f A, shutdown!", sensorPhysicalI->ewm.avg.get());
        shutdownDcdc("revI-ewm");
        );
        return false;
    }

    if (!converter.boost()) {
        if (sensors.Vout->ewm.avg.get() > (sensors.Vin->ewm.avg.get() + 1.0f) * 1.25f) {
            RT_COLD(
            if (!converter.disabled())
                ESP_LOGE("MPPT", "Vout %.1f > Vin %.1f, shutdown duty=%i", sensors.Vout->ewm.avg.get(),
                     sensors.Vin->ewm.avg.get(), (int) converter.getCtrlOnPwmCnt());
            shutdownDcdc("Vout>Vin-avg");
            );
            return false;
        }
        if (sensors.Vout->last > (sensors.Vin->last + .5f) * 2) {
            RT_COLD(
            ESP_LOGE("MPPT", "Vout %.1f > 2x Vin %.1f, shutdown", sensors.Vout->last, sensors.Vin->last);
            shutdownDcdc("Vout>2Vin");
            );
            return false;
        }

        // try to prevent voltage boost and disable low side for low currents
        auto currentFilt = fminf(sensorPhysicalI->ewm.avg.get(),
                                 std::max(sensorPhysicalI->last, sensorPhysicalI->previous));
        if (const float z = mcBfZero.load(std::memory_order_relaxed); std::isfinite(z)) currentFilt -= z;
        if (currentFilt < -0.05f && limits.reverse_current_paranoia && !bfT) {
            RT_COLD(
            if (converter.getRectOnPwmCnt() > converter.getRectOnPwmMax() / 2 &&
                converter.getRectOnPwmCnt() > (converter.pwmRectMin + converter.pwmCtrlMax / 20)) {
                ESP_LOGW("MPPT", "Low I, set LS min duty (ewm(%s)=%.2f, max=%.2f)",
                         sensorPhysicalI->params.teleName,
                         sensorPhysicalI->ewm.avg.get(),
                         std::max(sensorPhysicalI->last, sensorPhysicalI->previous));
            }
            if (bflow.state())
                ESP_LOGW("MPPT", "Low current %.2f, disable backflow", currentFilt);
            if (converter.getRectOnPwmCnt() > converter.getRectOnPwmMin())
                ESP_LOGW("MPPT", "Low current %.2f, disable sync rect", currentFilt);
            converter.syncRectMinDuty();
            bflow.enable(false); // low current
            );
        }
    } else {
        // TODO Vin
    }

    if (sensors.Iout->ewm.avg.get() > limits.Ishort and sensors.Vout->ewm.avg.get() < 1) {
        RT_COLD(
        if (!converter.disabled())
            ESP_LOGE("MPPT", "Output short circuit detected! (V=%.2f, I= %.1fA)",
                 sensors.Vout->ewm.avg.get(), sensors.Iout->ewm.avg.get());
        shutdownDcdc("short", 30);
        );
        return false;
    }

    // if bflow switch is powered by HS gate drive, need a min duty cycle
    // TODO lift this, bflow switch will be powered from bootstrap cap and not gate drive signal
    constexpr auto BflowMinDutyCycle = 0.1f;
    if (bflow && (!bflow.state() || converter.getDutyCycle() < BflowMinDutyCycle)) {
        if (sensorPhysicalI->ewm.avg.get() > 6) {
            RT_COLD(
            if (!converter.disabled())
                ESP_LOGE("MPPT", "High-current through open backflow switch!");
            shutdownDcdc("highI-bflowOpen");
            );
            return false;
        }

        // in case the current sensor is wrong: a DCM duty bounds the current by itself
        constexpr float BflowOpenMaxDcmCurrent = 1.f; // A
        float iDcm = NAN;
        const float vi = sensors.Vin->ewm.avg.get(), vo = sensors.Vout->ewm.avg.get();
        if (!bfT && converter.getDutyCycle() > 0.33f &&
            !((iDcm = converter.dcmCurrent(vi, vo)) < BflowOpenMaxDcmCurrent)) {
            // a sweep at the ratio limit with <0.05 A has no more power to find: end it, not a fault.
            // Vin can't really sit below Vout here; the 5% margin covers Vin sensor error at PV collapse
            if (_sweeping && std::isnan(iDcm) && !converter.boost() && !converter.forcedPwm_() && vo > 1.f &&
                vi > 0.95f * vo && sensorPhysicalI->ewm.avg.get() < 0.05f && sensorPhysicalI->last < 0.05f) {
                RT_COLD(
                ESP_LOGI("mppt", "Sweep at D=%.2f with open backflow switch, ending it", converter.getDutyCycle());
                _stopSweep(MpptControlMode::Sweep, -1, nullptr);
                );
                if (converter.disabled()) { // no-MPP backoff
                    ctrlState.mode = MpptControlMode::None;
                    return false;
                }
                // MPP committed: drop to it and keep protecting; returning false would stopAndBackoff()
                converter.pwmPerturb((int16_t) ((int) targetDutyCycle - (int) converter.getCtrlOnPwmCnt()));
            } else {
                RT_COLD(
                if (!converter.disabled())
                    ESP_LOGE("MPPT", "High duty cycle with open backflow switch! (Idcm=%.2f Vin=%.2f Vout=%.2f)", iDcm, vi, vo);
                shutdownDcdc("highD-bflowOpen");
                );
                return false;
            }
        }
    }

    if (!converter.syncRectEnabled_()) {
        if (sensorPhysicalI->ewm.avg.get() > 6) {
            RT_COLD(
            if (!converter.disabled())
                ESP_LOGE("MPPT", "High current without sync rectification!");
            shutdownDcdc("highI-noSyncRect");
            );
            return false;
        }
    }

    // TODO move this to control loop
    //float vOut = fmaxf(sensors.Vout->med3.get(), sensors.Vout->ewm.avg.get());
    //float vIn = fminf(sensors.Vin->med3.get(), sensors.Vin->ewm.avg.get());
    float vOut = sensors.Vout->ewm.avg.get();
    float vIn = sensors.Vin->ewm.avg.get();
    // TODO smoothing!
    // protect() runs on every loop pass, but vIn/vOut only move when the sampler produces new
    // data - the forced-PWM gate measures its hold in voltage samples, so tell it which is which.
    const uint32_t voutSamples = sensors.Vout->numSamples;
    const bool freshV = (voutSamples != lastVoutSamples);
    lastVoutSamples = voutSamples;

    // buck DCM: the LS min pulse pumps the output back into the input above minPulseRatioMax(false). update() holds
    // Vin above the start ratio; a source it cannot move (stiff) shows as reverse current there. DCM entered above
    // the stop ratio (from CCM, stiff source) pumps at once: no debounce
    {
        const bool exposed = converter.minPulseExposed();
        const bool overStop = exposed && !(vOut < vIn * converter.minPulseRatioMax(false));
        if (overStop && !minPulseWasExposed)
            minPulseCnt = MinPulseDebounce;
        else if (freshV)
            minPulseCnt = overStop || (exposed && sensorPhysicalI->ewm.avg.get() < -0.05f &&
                                       !(vOut < vIn * converter.minPulseRatioMax(true)))
                              ? (uint8_t) (minPulseCnt + 1) : 0;
        minPulseWasExposed = exposed;
    }
    if (minPulseCnt >= MinPulseDebounce) {
        minPulseCnt = 0;
        RT_COLD(
        ESP_LOGW("mppt", "Vout %.2f / Vin %.2f (I %.2f) at the LS min pulse ratio limit, shutdown", vOut, vIn,
                 sensorPhysicalI->ewm.avg.get());
        shutdownDcdc("minpulse-M");
        );
        return false;
    }
    const Sensor *il = converter.boost() ? sensors.Iin : sensors.Iout;
    if (const auto n = (uint8_t) (il->numSamples - ilSamples)) {
        ilSamples += n;
        // mean delay of ewm.avg in samples: 2-pass EWMA span-1, median 2 (despike passes through), comb L/2
        converter.decayDrop(n, il->ewm.span() - 1 + (Sensor::despikeK > 0 ? 0 : 2) +
                               (il->comb ? (uint32_t) (il->comb->length() * .5f) : 0));
    }
    auto vr = converter.updateSyncRectMaxDuty(vIn, vOut, il->ewm.avg.get(), freshV);

    auto iOutSmall = sensorPhysicalI->ewm.avg.get() < (limits.Iout_max * 0.01f);

    if (iOutSmall && converter.getCtrlOnPwmCnt() > converter.pwmRectMin * 2 and
        // Requested, not gated: a board that asks for forced PWM does so because its current
        // sensor is unusable, and iOutSmall is then permanently true. Judging it by the strict
        // branch while the bring-up gate is still armed trips this mid-ramp - the more so as
        // getDutyCycle() normalizes to pwmCtrlMax, ~8.5% short of a period on a buck.
        (converter.forcedPwmRequested()
             ? (vOut < 1 or (converter.getDutyCycle() * 0.5f) > vr)
             : (converter.getDutyCycle() * 0.8f) > vr)
        and limits.reverse_current_paranoia
        and !(g_app.psuMode() && vOut > 0.5f * psuVsetpoint && vOut < psuVsetpoint)) {
        RT_COLD(
        if (!converter.disabled())
            ESP_LOGE("MPPT",
                 "Buck D=%d%% but Vout(%.2f,vr=%.2f) Iout(%.2f,last=%.2f) low! sensor/HB fail",
                 100 * converter.getCtrlOnPwmCnt() / converter.pwmCtrlMax, vOut, vr,
                 sensors.Iout->ewm.avg.get(),
                 sensors.Iout->last
        );

        shutdownDcdc("Vr-sensor-fail");
        );
        return false;
    }

    // A boost passes Vin through to Vout once its input conducts, so Vout well below Vin means the input path is
    // open (backflow switch off). Duty then converts nothing, and an input that closes at high duty ramps the coil
    // current every period. Vr-sensor-fail cannot see this: M reads MaxBoostRatio below Vin.
    if (converter.boost() && iOutSmall && converter.getCtrlOnPwmCnt() > converter.pwmCtrlMax / 4
        && vOut < sensors.Vin->ewm.avg.get() - 2.f) {
        if (!boostOpenSinceMs) boostOpenSinceMs = nowMs | 1;
        else if (nowMs - boostOpenSinceMs > 1000) {
            boostOpenSinceMs = 0;
            RT_COLD(
            ESP_LOGE("MPPT", "Boost D=%d%% but Vout %.2f < Vin %.2f at I %.2f: input open, shutdown",
                     100 * converter.getCtrlOnPwmCnt() / converter.pwmCtrlMax, vOut, sensors.Vin->ewm.avg.get(),
                     sensorPhysicalI->ewm.avg.get());
            shutdownDcdc("boost-no-input", 10);
            );
            return false;
        }
    } else boostOpenSinceMs = 0;

    ovPersistSinceMs = 0;
    lastTimeProtectPassed = nowMs;

    return true;
}

void MpptController::startSweep() {
    if (_svPhase == 5) UART_LOG_ASYNC("cin: ended by sweep");
    _sweeping = true;
    if (_resweepAt) _retryAt = _resweepAt = 0; // pre-empted: it never ran, so it doesn't count to the cap
    _svPhase = _svFlag = 0;
    _capV = 0;

    converter.disable();
    ctrlState._limiting = false;
    ctrlState.limIdx = 15;
    _limitPert = 0;
    targetDutyCycle = 0;

    VinController.reset();
    VoutController.reset();
    IinController.reset();
    IoutCurrentController.reset();
    //LoadRegulationCTRL.reset();

    ESP_LOGI("mppt", "Start sweep");


    maxPowerPoint = {};

    // after a failed calibration sweep once on the old zeros: a persistent failure must not block every start
    if (sampler.takeCalibFailure()) ESP_LOGW("mppt", "Last calibration failed, sweep on the old zeros");
    else sampler.startCalibration();

    sweepPlot.restart();
    rt_defer([](void *c, float, float) {
        auto m = (MpptController *) c;
        m->sweepPlot.begin();
        rtcount_en = false;
        vTaskDelay(10);
        m->meter.commit(); // not real-time safe
        m->lcd.periodicInit(); // not real-time safe
        rtcount_en = true;
    }, this);
}

void MpptController::setPsuSetpoint(float v) {
    if (!std::isfinite(v) || v <= 0 || v > limits.Vout_max) return;
    float hold = g_app.psuMode() ? psuVsetpoint : NAN;
    const float vout = sensors.Vout ? sensors.Vout->last : NAN;
    if (std::isfinite(vout) && !(vout <= hold)) hold = vout;
    psuOvHoldBase = (std::isfinite(hold) && hold > v) ? hold : NAN;
    VoutController.reset();
    psuTarget = v;
    // slew down only from an active plain-PSU setpoint, up from Vout; PV-sim owns its own slew
    if (!(g_app.psuMode() && !pvSim.active && v < psuVsetpoint)) {
        const float r = psuRampStart(vout);
        psuVsetpoint = !pvSim.active && psuSlewUpVps > 0 && r < v ? r : v;
    }
    publishedPsuSetpoint.store(psuVsetpoint, std::memory_order_release);
}

void MpptController::applyPendingPsuCommandSlow(bool freshTelemetry) {
    const uint32_t seq = psuReq.enter();
    if (seq & 1u) return;
    const uint32_t word = psuCmd.peek();
    if (word == 0) return;
    const auto command = static_cast<PsuCommand>(ReqSlot<8>::payload(word));
    const uint32_t ticket = ReqSlot<8>::tag(word);
    // An Enable needs the current Vin for boost feasibility. Off/manual/sweep remain
    // available during ADC loss, but stale telemetry must never be used to energize.
    const bool pvCmd = command == PsuCommand::EnablePv;
    if ((command == PsuCommand::Enable || pvCmd) && !freshTelemetry) return;
    const PsuReq r = psuReq.get();
    if (!psuReq.still(seq) || !psuCmd.clear(word)) return;
    const float requested = r.v, pvIsc = r.isc, pvK = r.k;
    const bool pvRebase = r.rebase, bootRequest = r.boot;
    const uint16_t manualDuty = r.duty;
    const int manualRect = r.rect;
    if (command == PsuCommand::CinProbe) {
        completePsuCommand(ticket, cinStart(r) ? PsuSetpointError::None : PsuSetpointError::OutOfRange);
        return;
    }

    if (command != PsuCommand::Enable && !pvCmd) {
        if (_svPhase == 5) ESP_LOGI("mppt", "cin: ended by mode change");
        abortSweep();
        if (!r.keepBackoff) clearBackoff();
        converter.setManualRect(-1);
        rectCal.drop();
        psuVsetpoint = NAN;
        psuTarget = NAN;
        psuOvHoldBase = NAN;
        publishedPsuSetpoint.store(NAN, std::memory_order_release);
        pvDeactivateRt();
        psuResetTripState();
        if (!r.keepBackoff) releaseCvFloorLatch("psu off"); // it clears the backoff too
        lastPsuRequestError.store(PsuSetpointError::None, std::memory_order_relaxed);
        if (command == PsuCommand::DisableManual) {
            if (r.stop && !manualDuty) shutdownDcdc("stop", 0);
            setManualTarget(manualDuty);
            converter.setManualRect(manualRect);
            if (manualDuty != 0 && !limits.reverse_current_paranoia) {
                converter.enableSyncRect(true);
                bflow.enable(true);
            }
            g_app.opMode = OpMode::Manual;
            ESP_LOGI("mppt", "PSU off, manual PWM mode");
        } else if (command == PsuCommand::StartSweep) {
            g_app.opMode = OpMode::Mppt;
            clearBootTarget();
            startSweep();
            ESP_LOGI("mppt", "PSU off, sweep started");
        } else if (command == PsuCommand::ShortLowSide) {
            setManualTarget(0);
            g_app.opMode = OpMode::Manual;
            converter.shortLs();
            ESP_LOGI("mppt", "PSU off, low side shorted for diagnostic");
        } else {
            g_app.opMode = OpMode::Mppt;
            clearBootTarget();
            tracker.restart(sensors.Vin ? sensors.Vin->ewm.avg.get() : NAN);
            ESP_LOGI("mppt", "PSU off, MPPT mode");
        }
        completePsuCommand(ticket, PsuSetpointError::None);
        return;
    }

#if CONFIG_FUGU_WITH_PSU
    const float vin = sensors.Vin ? sensors.Vin->ewm.avg.get() : NAN;
    // For a PV curve the no-load operating point IS Voc, so Voc carries the feasibility check.
    auto error = validatePsuSetpoint(requested, limits.Vout_max, converter.boost(), vin,
                                     getExplicitOvLimit());
    if (pvCmd && error == PsuSetpointError::None && !validPvParams(pvIsc, requested, pvK))
        error = PsuSetpointError::OutOfRange;
    lastPsuRequestError.store(error, std::memory_order_relaxed);
    if (error != PsuSetpointError::None) {
        const char *why = error == PsuSetpointError::TelemetryUnavailable
                          ? "fresh Vin telemetry unavailable"
                          : error == PsuSetpointError::BoostBelowInput
                          ? "boost setpoint must exceed Vin by 0.5 V"
                          : error == PsuSetpointError::OvLimitConflict
                            ? "setpoint conflicts with explicit OV threshold"
                            : "setpoint out of range";
        ESP_LOGE("mppt", "PSU request %.2f V rejected: %s (Vin %.2f V, OV %.2f V)",
                 requested, why, vin, getExplicitOvLimit());
        if (bootRequest)
            g_app.setupFail("PSU boot setpoint: %s", why);
        completePsuCommand(ticket, error);
        return;
    }
    if (pvCmd && pvK * requested < vin + 2)
        ESP_LOGW("mppt", "PV MPP %.1f V is below the boost floor (Vin %.1f V) — knee not emulatable",
                 pvK * requested, vin);
    if (pvCmd && pvSim.active) {
        // In-place curve update: keep the current setpoint (the slew limiter walks it to
        // the new curve), no controller reset — a jump to Voc under load is the excursion
        // the limiter exists to prevent. Only a deliberate full `pv <isc> <voc>` re-issue
        // (rebase set) is the unlatch escape hatch, like `psu <v>`; a `pv scale` or a
        // save/restore must not silently cancel a fault backoff or the trip history.
        if (pvRebase) {
            psuResetTripState();
            clearBackoff();
        }
        pvSim.model.set(pvIsc, requested, pvK);
        pvSim.shade = r.shade;
        if (pvRebase) pvBaseIsc.store(pvIsc, std::memory_order_relaxed);
        publishPvState(true, pvIsc, requested, pvK, r.shade);
        ESP_LOGI("mppt", "PV curve update, Isc=%.2fA Voc=%.2fV k=%.2f", pvIsc, requested, pvK);
        completePsuCommand(ticket, PsuSetpointError::None);
        return;
    }
    abortSweep();
    clearBackoff();
    converter.setManualRect(-1);
    rectCal.drop();
    psuResetTripState();
    if (pvCmd) {
        pvSim.model.set(pvIsc, requested, pvK);
        pvSim.shade = r.shade;
        pvSim.iout.reset();
        pvSim.iLim = pvIsc * r.shade.iscScale();
        pvSim.active = true;
        if (pvRebase) pvBaseIsc.store(pvIsc, std::memory_order_relaxed);
        publishPvState(true, pvIsc, requested, pvK, r.shade);
        setPsuSetpoint(requested);
        g_app.opMode = OpMode::Psu;
        ESP_LOGI("mppt", "PV-sim mode, Isc=%.2fA Voc=%.2fV k=%.2f", pvIsc, requested, pvK);
    } else {
        pvDeactivateRt(); // a plain `psu <V>` while PV is active reverts to fixed CV
        setPsuSetpoint(requested);
        g_app.opMode = OpMode::Psu;
        ESP_LOGI("mppt", "PSU mode, vset=%.2fV", requested);
    }
    completePsuCommand(ticket, PsuSetpointError::None);
#else
    (void) requested; (void) pvIsc; (void) pvK; (void) pvRebase; (void) bootRequest;
    completePsuCommand(ticket, PsuSetpointError::OutOfRange);
#endif
}

PsuSetpointError MpptController::currentPsuFeasibility() const {
    const float vin = sensors.Vin ? sensors.Vin->ewm.avg.get() : NAN;
    // PV-sim: judge feasibility at the curve top (Voc), not the moving setpoint — the
    // per-tick Vin-floor clamp keeps the moving value feasible by construction, so the
    // infeasibility latch fires only when Vin rises to within the headroom of Voc.
    const float v = pvSim.active ? pvSim.model.voc : std::fmax(psuVsetpoint, psuTarget); // a ramp: its target
    return validatePsuSetpoint(v, limits.Vout_max, converter.boost(), vin,
                               getExplicitOvLimit());
}

float MpptController::computeOvThreshold() const {
    const float ovLimit = getExplicitOvLimit();
    if (std::isfinite(ovLimit) && ovLimit > 0)
        return std::min(ovLimit, limits.Vout_max);
    // PV-sim: pin the OV band to Voc so it doesn't follow the moving setpoint down the curve.
    float psuBase = pvSim.active ? pvSim.model.voc : psuVsetpoint;
    if (!pvSim.active && psuOvHoldBase > psuBase) psuBase = psuOvHoldBase;
    if (!pvSim.active && psuTarget > psuBase) psuBase = psuTarget; // an upward ramp: the commanded setpoint
    if (g_app.psuMode() && std::isfinite(psuBase))
        return std::min(psuBase * (limits.reverse_current_paranoia ? 1.03f : 1.5f), limits.Vout_max);
    if (charger.params.haveVbatMax())
        return std::min(charger.params.Vbat_max * (limits.reverse_current_paranoia ? 1.03f : 1.5f),
                        limits.Vout_max);
    return limits.Vout_max;
}

void MpptController::_stopSweep(MpptControlMode controlMode, int limIdx, CVP *limCtrl) {
    _sweeping = false;

    if (maxPowerPoint.power < sweepMinPower()) {
        // Marginal light: no real MPP found. Don't commit a phantom target (would strand the
        // converter at near-max duty). Drop the target and back off, 30 s doubling per repeat up to 300 s;
        // the converter then resumes via normal MPPT / the next periodic re-sweep once there's real power.
        targetDutyCycle = 0;
        // cut by the Vout cap before any power: the cap lifting ends the backoff (noMppBatCheck)
        _capV = limIdx == 1 ? limCtrl->target : 0;
        const uint32_t sec = std::min(30u << _noMpp.n, 300u);
        if (_noMpp.n < 4) ++_noMpp.n;
        ESP_LOGI("mppt", "Stop sweep: no MPP (best %.2fW < %.1fW), backing off %lus", maxPowerPoint.power,
                 sweepMinPower(), (unsigned long) sec);
        shutdownDcdc("sweep-no-mpp", sec);
        return;
    }

    _noMpp = {};
    _capV = 0;
    _sweepVr = sensors.Vin->ewm.avg.get() / sensors.Vout->ewm.avg.get();
    if (controlMode == MpptControlMode::CV && limIdx == 1) capNote(limCtrl->target);
    targetDutyCycle = maxPowerPoint.dutyCycle;
    // dim: the MPP is the largest of noisy samples, biased high; such a sweep teaches nothing either
    const bool verify = sweepVerify > 0 && maxPowerPoint.power >= 25 * sweepMinPower();
    _svPhase = 1, _svLandTrim = 1 | verify << 1;
    scan.onSweepMpp(maxPowerPoint.voltage, maxPowerPoint.power, 25 * sweepMinPower(), verify);
    // two or more maxima: the way back probes them (a bright buck sweep only)
    if (!converter.boost() && maxPowerPoint.power >= 25 * sweepMinPower() &&
        scan.startReturn(maxPowerPoint.voltage, maxPowerPoint.power, maxPowerPoint.dutyCycle, (uint32_t) wallClockMs()))
        targetDutyCycle = 0, _svPhase = 3;

    auto z = outZ.finish((uint32_t) (wallClockUs() / 1000000));
    if (z.n)
        ESP_LOGI("mppt", "Ro fit %s: %.2f+-%.2f mOhm res %.0f mV span %.1f A n %hu", z.ok ? "ok" : "rejected",
                 z.r * 1e3f, z.se * 1e3f, z.res * 1e3f, z.span, z.n);

    ESP_LOGI("mppt",
             "Stop sweep %.2fs mode=%s (lim=%i tgt=%.2f act=%.2f) PWM=%hu MPP=(%.1fW,%hu,%.1fV)",
             (wallClockUs() - sampler.getCalibrationStartUs()) * 1e-6f,
             MpptState2String[(uint8_t) controlMode], limIdx,
             limCtrl ? limCtrl->target : NAN, limCtrl ? limCtrl->actual : NAN,
             converter.getCtrlOnPwmCnt(), maxPowerPoint.power, maxPowerPoint.dutyCycle, maxPowerPoint.voltage
    );

    sweepPlot.handOver();
    rt_defer([](void *c, float p, float v) {
        auto m = (MpptController *) c;
        // TODO replace displayMessageF with a general message callback call
        m->lcd.displayMessageF("MPP Scan done\n%.1fW @ %.1fV", 6000, p, v);
        m->sweepPlot.plot(p, v);
    }, this, maxPowerPoint.power, maxPowerPoint.voltage);
}
