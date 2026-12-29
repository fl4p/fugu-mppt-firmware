#pragma once

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif


#include <cstdint>
#include <cmath>
#include <cstdio>
#include <algorithm>
#include <atomic>
#include <stdexcept>


// Gate-driver back-ends: exactly one is compiled in (Kconfig choice FUGU_GATE_DRIVER). MCPWM,
// or a "legacy" LEDC-style driver (LEDC on real hardware, the VConv simulation plant, or Mock).
// The drv*() helpers keep the dispatch in one place; the unused arm is #if'd out.
#ifndef MOCK

#include <Arduino.h>
//#include "pinconfig.h"
#if CONFIG_FUGU_WITH_VCONV
#include "pwm/vconv.h"
using LegacyPwm = PWM_VConv;
#define HAVE_LEGACY 1
#elif CONFIG_FUGU_GATE_LEDC
#include "pwm/ledc.h"
using LegacyPwm = PWM_ESP32_ledc;
#define HAVE_LEGACY 1
#endif
#if CONFIG_FUGU_WITH_MCPWM
#include "pwm/mcpwm.h"
#define HAVE_MCPWM 1
#if CONFIG_FUGU_WITH_WSYNC
#include <driver/pulse_cnt.h>
#include "pwm/wsync_usb.h"
#if CONFIG_SOC_USB_SERIAL_JTAG_SUPPORTED
#include <driver/usb_serial_jtag.h>
#endif
#endif
#endif

#else // MOCK

#include "esp_attr.h"
#include "pwm/mock.h"
using LegacyPwm = PWM_Mock;
#define HAVE_LEGACY 1

#endif

#if !defined(HAVE_MCPWM) && !defined(HAVE_LEGACY)
#error "no gate driver compiled: pick one in Kconfig FUGU_GATE_DRIVER (or MOCK)"
#endif

#include "conf/conf.h"
#include "pwm/enable_pin.h"
#include "util.h"
#include "console/logging.h"
#include "pwm/mcpwm_timing.h"   // rectOffset{Counts,Ns} helpers (no hardware deps)
#include "lib/mailbox.h"

/**
 * Synchronous buck or boost converter
 */
#ifdef FUGU_HOST_SIM
inline void (*g_simLsCommitHook)() = nullptr; // host sim: before an LS driver write
#endif

class SynchronousConverter {
    static constexpr uint8_t pwmCh_Ctrl = 0; // Ctrl FET; buck: IN, HI (HS signal)
    static constexpr uint8_t pwmCh_Rect = 1; // Rect FET; buck: EN or LO, depending on `pwmEnLogic`

    /**
     * instead of the %µi-curve we simply use a constant drop factor
     * this appears to be sufficient for CCM/DCM decision
     * notice that the more accurate we model coil current, the higher the efficiency in DCM and near-DCM condition
     */
    static constexpr float InductivityDcBias = 0.95f;

    // --- diode-emulation tuning (see website/docs/internals/diode-emulation.md) ---
    // DCM is entered when half the ripple exceeds the dc current (ΔI/2 > Io, i.e. ir > 2·Io).
    // Hysteresis: once in DCM, stay there until ir drops below 1.8·Io to avoid mode chatter.
    static constexpr float DcmEnterRippleRatio = 2.0f;
    static constexpr float DcmExitRippleRatio = 1.8f;
    // Below this dc current the converter is treated as DCM regardless of the ripple comparison.
    static constexpr float DcmForceCurrent = 0.1f; // A
    // In DCM, fully disable sync rectification below these: the body diode handles the small
    // discharge and this avoids reverse current at near-zero load / output.
    static constexpr float SyncRectOffCurrent = 0.01f; // A
    static constexpr float SyncRectOffVoltage = 1.0f; // V
    // Minimum side voltage for the M=vl/vh (buck) / vh/vl (boost) ratio to be trustworthy.
    static constexpr float MinRatioVoltage = 0.1f; // V
    // Per-sensor worst-case voltage error used for every Vl/Vh ratio decision.
    static constexpr float VoltageMaxErr = 0.01f;
    // M clamp: floor keeps rectCtrlRatio() finite (no div-by-zero); UnityRatioMargin keeps M off
    // 1.0 so rectCtrlRatio() stays finite and positive on both sides.
    static constexpr float MinVoltageRatio = 1e-2f;
    static constexpr float MaxBoostRatio = 10.f;
    static constexpr float UnityRatioMargin = 1e-2f;
    // DCM: late LS conduction whose drain through the HS body diode must end before the next HS. The larger of the WCE
    // ratio margin's time near D = M (a reading error that size again) and the ring current's crossing shift at HS
    // turn-on, sqrt(L*C_node) = 1/(2 pi f_ring): 0.68 us at the lowest measured board ring, 233 kHz.
    static constexpr float LateDrainBudget = 1.f - (1.f - VoltageMaxErr) / (1.f + VoltageMaxErr); // of the period
    static constexpr float LateDrainMinNs = 700.f;
    // Buck LS min pulse ratio limit (minPulseRatioMax): start and Vin floor this far in M below the stop ratio
    static constexpr float MinPulseRatioHyst = 0.02f;


#if HAVE_MCPWM
    MCPWM_SyncLeg mcpwmDrv;
    MCPWM_FaultBrake faultBrake;
#endif
#if HAVE_LEGACY
    LegacyPwm legacyDrv;
#endif
#if defined(HAVE_MCPWM) && defined(HAVE_LEGACY)
#error "gate drivers are exclusive (Kconfig choice FUGU_GATE_DRIVER)"
#elif defined(HAVE_MCPWM)
    static constexpr bool useMcpwm = true;
#else
    static constexpr bool useMcpwm = false;
#endif
    uint16_t driverPwmMax = 0; // pwmMax of the active driver, cached after drvInit()
    const char *driverName = "?";

    bool pwmEnLogic = false; // whether the driver has a IN/SD input logic (instead of HI/LO)
    EnablePin gateEnable;
    bool dcmHysteresis = false;
    bool syncRectEnabled = false;

    uint16_t pwmCtrl = 0; // buck: HS
    uint16_t pwmRect = 0; // buck: LS
    uint16_t pwmRectMax = 0;
    int32_t manualRect = -1; // >=0: hold LS at this count (bench) while lsClampCount == manualRectGen, -1: auto
    uint32_t manualRectGen = 0;
    float pwmRectRatioDCM = 0; // t_onRect/t_onCtrl when in DCM
    float rectDitherErr = 0; // carried LS-count rounding remainder (DCM error-feedback dither)
    int16_t rectOnOffset = 0; // DCM LS-count dead-time/gate-delay offset (counts; >0 = LS off later, toward zero crossing)
    uint8_t rectCalLevel = 1; // coil.conf rect_offset_cal on the active driver: 0 uncalibrated, 1 measured, 2 bound
    std::atomic<uint32_t> lsClampCount{0}; // bumped by syncRectMinDuty() and disable() (also core 0), which drop manualRect
    std::atomic<uint16_t> enables{0};      // bumped by each start in pwmPerturb()
    std::atomic<uint8_t> startInhibit{0}; // owner bits; pwmPerturb() does not start the converter
    std::atomic<bool> startWanted{false};
    std::atomic<bool> lsClamp{false};
    std::atomic<bool> ovOff{false}; // set by isrForceOff(): no LS drive until the next start

    bool syncRectOffHyst = false; // latched: sync rect disabled by low current, needs 4x to re-arm
    float outInVoltageRatio = 0; // M
    float directionFloatBuffer = 0.0f; // fractional perturbation buffer
    uint16_t dropAcc = 0; // net recent pwmCtrl decrease in 1/8 counts, leaks over the filtered current's lag (RT only)

    bool isBoost = false;
    // Requested forced-PWM mode (converter.conf::forced_pwm, `sync forced`). What actually reaches
    // the diode-emulation logic is forcedPwm_() - see the bring-up gate below. Atomic because it is
    // published from core 0 (console) and read on core 1 by the protections.
    std::atomic<bool> forcedPwm{false};

    // Forced-PWM bring-up gate. Forced PWM makes the rect switch complementary, so the DC coil
    // current is (D*Vin - Vout)/R_loop with R_loop only the DCR+Rds: while the commanded duty is
    // still below the voltage ratio the converter pumps current BACKWARDS, out of the output node
    // and into the input - a buck boosting into its source. Against a stiff output (a supply, a
    // battery, the input node of a power-loop rig) that is hundreds of amps, so a duty ramp from 0
    // in forced PWM is destructive. The gate holds forced PWM off until the commanded duty has
    // risen past the measured ratio (i.e. until the converter is in CCM and conducting forward),
    // and drops it again on the way down.
    bool fpwmGate = true; // converter.conf::fpwm_gate, 0 disables (engage forced PWM immediately)
    float fpwmGateMargin = 0.01f; // duty margin above the ratio required to engage
    // Consecutive passing samples before engaging. Sized against the VOLTAGE FILTER, not against
    // noise: protect() feeds the gate EWMA averages (Vin/Vout _filt_len, 60 by default) while the
    // duty it compares them to is instantaneous. On a sustained ramp that lag is a steady-state
    // error, not a transient - a bus sagging under the rising load reports Vin too high, which
    // understates the zero-current duty and would engage early, into reverse current. The hold is
    // only a defence against it because MpptController::updateManual() FREEZES the ramp while the
    // gate is arming (forcedPwmGateArming()), so the filters actually catch up during the wait.
    uint16_t fpwmGateHold = 192; // converter.conf::fpwm_gate_hold
    // The gate state lives on the RT core. Other cores only post a request, payload: immediate. Two
    // producers (the console, and disable() which is reachable from core 0 via startSweep); the
    // latest post wins.
    ReqSlot<1> fpwmReq;
    std::atomic<bool> fpwmEngaged{false}; // gate output, RT-written, read from both cores
    std::atomic<bool> fpwmUngated{false}; // `sync forced!` override in effect
    std::atomic<uint16_t> fpwmGateCnt{0}; // RT-written; read from core 0 by forcedPwmGateArming()
    // Consecutive FRESH voltage samples with pwmCtrl unchanged. Atomic because the console reads it
    // through forcedPwmGateArming()/forcedPwmEngageDuty() on core 0.
    std::atomic<uint16_t> fpwmStillCnt{0};
    uint16_t fpwmLastCtrl = 0; // RT only
    // Thresholds, RT-written, read from core 0 to print them - atomic so that is not a data race.
    std::atomic<float> fpwmEngageDuty{NAN}; // engage at/above this while the duty is still moving
    std::atomic<float> fpwmConvergeDuty{NAN}; // engage at/above this once the duty has stopped
    std::atomic<float> fpwmDropDuty{NAN}; // disengage below this

    float fL = NAN; // fsw * L
    float coilL0 = 0; // retained from coil.conf so logConfig() can re-emit the config line
    uint16_t rectRefreshTicks = 0; // bootstrap-refresh pulse in timer ticks; pwmRectMin minus dead-time
    uint16_t bfPumpTicks = 0; // boost: rect (HS) pulse while sync rect is off, board.conf bf_pump; 0 = off
    bool bfPump = false;
    uint16_t lateDrainTicks = 0; // LateDrainMinNs in timer ticks

    // Runtime dead-time change (console `dt`), posted from core 0 and applied on the RT core so
    // pwmMax and the gate comparators never move under the control path. Payload [21:11] hl,
    // [10:0] lh, so the pair is coherent; 11 bits each suffice, both are producer-clamped to
    // periodTicks/32 <= 2047. Idle once the RT core has applied and acked it.
    //
    // Latest value, not a queue: a second post overwrites an unapplied request. That is safe with
    // ONE producer: every console transport (UART, USB-CDC, telnet, MQTT, BLE) dispatches on core 0
    // through handleCommand(), and `dt` waits for the ack. A post issued after the CLI's 1 s ack
    // timeout gave up silently replaces the older request.
    ReqSlot<22> dtReq;
    static constexpr uint32_t kDtTickMask = 0x7ffu;   // 11 bits, >= 65535/32

    // Runtime switching-frequency change (console `pwm-freq`), same contract as the dead-time
    // above: ONE core-0 producer, applied on the RT core so periodTicks/pwmMax and the gate
    // comparators never move under the control path. Payload [19:0]: the requested frequency in Hz
    // — the producer bounds it under 500 kHz, so it fits.
    //
    // The NOMINAL Hz is what travels, not the period: pwmFrequency and fL (the ripple basis, and so
    // the CCM/DCM decision) are written from it, and the period is a pure function of it at a fixed
    // prescaler. Carrying the period and the Hz in separate words would let a second request posted
    // after the CLI's 1 s ack timeout give up pair request N's period with request N+1's Hz.
    ReqSlot<20> freqReq;
    // The request being applied, held between applyPendingPwmFreqRt() and ackPendingPwmFreqRt().
    // RT-core only, so a plain word. 0 = nothing part-applied.
    uint32_t freqApplying = 0;
    static constexpr uint32_t kFreqHzMask = 0xfffffu;   // 20 bits, >= 500000

    // ---- gate-driver dispatch ----------------------------------------------------------------
    // One place per distinct driver operation; only the compiled driver's arm exists and
    // useMcpwm is a constant. MCPWM commits both comparators on TEZ (glitch-free,
    // order-independent); the LEDC path keeps its two-write ordering dance.
    __attribute__((cold)) void drvInit(uint8_t pinCtrl, uint8_t pinRect, const ConfFile &boardConf,
                 const std::string &syncRole, float syncPhaseNs) {
#if !CONFIG_FUGU_WITH_WSYNC
        (void) syncRole; (void) syncPhaseNs;
#endif
#if HAVE_MCPWM
        if (useMcpwm) {
            // bestTiming picks the max period_ticks the hw can give at pwmFrequency; rect_offset is
            // stored as ns and converted to counts later, so it survives the resolution change.
            uint32_t resolutionHz = bestTiming(pwmFrequency).resolution_hz;
            // InEn drivers do dead-time in the gate-driver chip, so the MCPWM dt submodule stays off.
            // One value per transition: hl (ctrl-off -> rect-on) is the hardware RED, lh (rect-off ->
            // ctrl-on at the wrap) is the pwmMax reservation. Both default to the common key.
            // The common key is validated ONCE here, so a bad per-edge key can fall back to a value
            // already known to be sane rather than to zero.
            const float dtCommonRaw = boardConf.getFloat("pwm_deadtime_ns", 0.f);
            const bool commonOk = std::isfinite(dtCommonRaw) && dtCommonRaw >= 0.f && dtCommonRaw <= 1e6f;
            if (!commonOk)
                throw std::runtime_error("board.conf: pwm_deadtime_ns out of range");
            const float dtCommonNs = dtCommonRaw;
            // Same ceiling the runtime `dt` command enforces; a dead-band worth more than a
            // thirty-second of the period is a misconfiguration, not a tuning choice. A wired-sync
            // follower runs a period shortened by wsyncLeadTicks, and the runtime guard measures
            // against THAT period -- take the shorter one here too, or a value accepted at boot can
            // be one count above what `dt` will re-accept later.
            uint32_t ceilPeriod = bestTiming(pwmFrequency).period_ticks;
#if CONFIG_FUGU_WITH_WSYNC
            if (ceilPeriod > MCPWM_SyncLeg::wsyncLeadTicks) ceilPeriod -= MCPWM_SyncLeg::wsyncLeadTicks;
#endif
            const uint32_t dtCeil = ceilPeriod / 32;
            // `hlEdge`: the realized gap is one tick short (the HS generator carries the 1-tick FED
            // that claims the dead-time path), so 1 tick is not a small gap but none at all. The lh
            // band is periodTicks - cmpLS and carries no such fixed offset.
            auto parseDt = [&](const char *key, bool hlEdge) -> uint32_t {
                const float raw = boardConf.getFloat(key, dtCommonNs);
                // Bound before the conversion: NaN or an absurd value would make lround UB, and a
                // tick count above the period underflows pwmMax = periodTicks - lh to ~65000, which
                // destroys every duty calculation downstream. 1 ms is already many periods.
                //
                // Falling back to 0 here would fail OPEN: on a HiLi board `hl=0` bypasses the
                // dead-time module entirely, so one typo'd key would boot the half-bridge with HS
                // going low and LS going high on the same comparator event. Fall back to the
                // validated common value instead -- an explicit 0 stays legal, a malformed value
                // does not silently become one.
                const bool ok = (raw >= 0.f && raw <= 1e6f);
                const float ns = ok ? raw : dtCommonNs;
                if (!ok)
                    ESP_LOGE("converter", "%s=%.1f is out of range, falling back to pwm_deadtime_ns=%.1f",
                             key, raw, dtCommonNs);
                if (pwmEnLogic) return 0u;
                auto ticks = (uint32_t) std::lround(ns * 1e-9f * (float) resolutionHz);
                if (ticks > dtCeil) {
                    ESP_LOGE("converter", "%s=%.1f is %u ticks, clamping to %u", key,
                             ns, (unsigned) ticks, (unsigned) dtCeil);
                    ticks = dtCeil;
                }
                if (hlEdge && ticks == 1) {
                    ticks = 2;
                    ESP_LOGW("converter", "%s rounds to 1 tick (= no gap), using 2", key);
                } else if (ticks == 0 && ns > 0.f) {
                    // Asked for a dead-time, quantized away to nothing. Silence here would leave the
                    // module bypassed for good, and `dt` refuses to arm it at runtime.
                    ESP_LOGW("converter", "%s=%.1f is under one tick, no dead-band", key, ns);
                }
                // Not an `else`: the 1 -> 2 bump above lands at a 1-tick realized gap, which is
                // exactly the case most in need of this warning.
                if (ticks > 0) {
                    const float gapNs = (float) (ticks - (hlEdge ? 1u : 0u)) * 1e9f / (float) resolutionHz;
                    if (gapNs < 50.f)
                        ESP_LOGW("converter", "%s=%.1f gives only %.0f ns realized gap, below the "
                                 "%.0f ns the runtime `dt` command would accept", key, ns, gapNs, 50.f);
                }
                return ticks;
            };
            const uint32_t dtHlTicks = parseDt("pwm_deadtime_hl_ns", true);
            const uint32_t dtLhTicks = parseDt("pwm_deadtime_lh_ns", false);
            bool syncFollower = false;
            uint8_t faultPin = boardConf.getByte("pwm_fault_pin", 255);
#if CONFIG_FUGU_WITH_WSYNC
            // Role is decided BEFORE mcpwmDrv.init(): syncFollower is not a late detail, it
            // configures the leg (2-tick lead, and period/dead-time/comparator updates on sync).
            std::string role = syncRole;
            syncFollower = role == "follower";
            uint8_t syncPin = 255;
            if (role != "none") {
                syncPin = boardConf.getByte("pwm_sync_pin", 255);
                // Every pin/role guard runs while USB is still alive: a throw after the pad is
                // handed over would strand a header-less board with no console at all.
                assert_throw(syncPin != 255, "pwm_sync_pin missing in board.conf");
                assert_throw(syncFollower ? GPIO_IS_VALID_GPIO(syncPin) : GPIO_IS_VALID_OUTPUT_GPIO(syncPin),
                             "pwm_sync_pin invalid");
                assert_throw(syncPin != pinCtrl && syncPin != pinRect && syncPin != gateEnable.gpio
                             && syncPin != faultPin, "pwm_sync_pin collides");
            }
#if CONFIG_SOC_USB_SERIAL_JTAG_SUPPORTED
            // Sync on a USB pad (boards with no GPIO header): the pad serves the USB-Serial-JTAG
            // PHY or the GPIO matrix, never both, so pick here and fall back to USB -- the
            // recoverable state -- unless a leader is positively qualified. A leader has nothing
            // to qualify (it drives the line), it only yields the pad to an active host.
            if (wsyncPinIsUsb(syncPin)) {
                // `wsync arm` overrides only the host pre-check, never the qualification below:
                // arming a follower with no leader is the hazard this whole path exists to avoid.
                if (!wsyncArmRequest && usb_serial_jtag_is_connected()) {
                    // SOF activity, i.e. a host is really there. Never take the pad from it.
                    wsyncMode = WsyncMode::usb_host_active;
                } else if (!syncFollower) {
                    wsyncUsbPadEnable(false);
                    wsyncMode = WsyncMode::leader;
                } else {
                    if (wsyncArmRequest)
                        ESP_LOGI("converter", "%s", "wsync arm: probing the pad despite USB");
                    wsyncUsbPadEnable(false);
                    auto pr = wsyncQualifyLine(syncPin, (float) pwmFrequency);
                    ESP_LOGI("converter", "wsync usb-pin probe: %d edges, %.2f kHz, %s",
                             pr.edges, pr.rateHz * 1e-3f, pr.qualified ? "qualified" : "rejected");
                    if (pr.qualified) {
                        wsyncMode = WsyncMode::armed_follower;
                    } else {
                        wsyncUsbPadEnable(true);
                        wsyncMode = pr.edges ? WsyncMode::probe_bad_rate : WsyncMode::probe_no_edges;
                    }
                }
                if (wsyncMode != WsyncMode::armed_follower && wsyncMode != WsyncMode::leader) {
                    // Downgrade so the sync block below self-skips: wsyncFollower stays false,
                    // bsync is free to run, and `wsync` reports why via wsyncMode.
                    role = "none";
                    syncFollower = false;
                    ESP_LOGW("converter", "wired sync disabled, %s", wsyncModeStr(wsyncMode));
                }
            } else if (role != "none") {
                wsyncMode = syncFollower ? WsyncMode::armed_follower : WsyncMode::leader;
            }
#else
            if (role != "none") wsyncMode = syncFollower ? WsyncMode::armed_follower : WsyncMode::leader;
#endif
#endif
            mcpwmDrv.init(0, pwmFrequency, pinCtrl, pinRect, dtHlTicks, dtLhTicks, pwmEnLogic, 0,
                          syncFollower);
            if (faultPin != 255) {
                faultBrake.initGpio(0, faultPin, boardConf.getByte("pwm_fault_active_high", 0));
                faultBrake.bindLeg(mcpwmDrv.oper(), mcpwmDrv.genHS(), mcpwmDrv.genLS());
            }
#if CONFIG_FUGU_WITH_WSYNC
            // Wired inter-chip clock sync, armed before start() so the timer never free-runs with
            // the sync half-configured. Leader: TEZ-locked pulse on pwm_sync_pin, wired_phase_deg
            // shifts the pulse (= follower period start) for interleaving. Follower: pulse edge
            // = period boundary, no shift.
            // syncPin and its guards were validated above, before the USB pad decision.
            if (role != "none") {
                float tickHz = (float) mcpwmDrv.resolutionHz;
                // pad edge counter for both roles (`wsync` cmd): follower = wire delivery check,
                // leader = self-check of its own pulse. Runs BEFORE the role init: enabling the
                // pad's input/output here routes the matrix to plain GPIO, and initSyncOut must
                // claim the output matrix LAST or the pulse never reaches the pad.
                pcnt_unit_config_t upc = {}; // IDF 6 added clk_src (0 = default)
                upc.low_limit = -32768;
                upc.high_limit = wsyncCountMax;
                // accumulate across the 16-bit wrap: the hw counter resets to 0 at high_limit,
                // so without this a noise-multiplied edge rate (>3.4x nominal at 39 kHz) wraps
                // and reads back as a plausible healthy rate. The accumulator is maintained in
                // the limit-event ISR, which needs the high limit registered as a watch point;
                // pcnt_unit_clear_count() resets it along with the counter.
                upc.flags.accum_count = 1;
                ESP_ERROR_CHECK(pcnt_new_unit(&upc, &wsyncPcnt_));
                ESP_ERROR_CHECK(pcnt_unit_add_watch_point(wsyncPcnt_, wsyncCountMax));
                pcnt_chan_config_t cpc = {.edge_gpio_num = syncPin, .level_gpio_num = -1, .flags = {}};
                cpc.flags.virt_level_io_level = 1;
                pcnt_channel_handle_t pch;
                ESP_ERROR_CHECK(pcnt_new_channel(wsyncPcnt_, &cpc, &pch));
                ESP_ERROR_CHECK(pcnt_channel_set_edge_action(pch, PCNT_CHANNEL_EDGE_ACTION_INCREASE,
                                                             PCNT_CHANNEL_EDGE_ACTION_HOLD));
                // level input unused: KEEP on both levels, else the (virtual) level line gates counting
                ESP_ERROR_CHECK(pcnt_channel_set_level_action(pch, PCNT_CHANNEL_LEVEL_ACTION_KEEP,
                                                              PCNT_CHANNEL_LEVEL_ACTION_KEEP));
                ESP_ERROR_CHECK(pcnt_unit_enable(wsyncPcnt_));
                ESP_ERROR_CHECK(pcnt_unit_clear_count(wsyncPcnt_));
                ESP_ERROR_CHECK(pcnt_unit_start(wsyncPcnt_));
                if (!syncFollower)
                    ESP_ERROR_CHECK(gpio_set_direction((gpio_num_t) syncPin, GPIO_MODE_INPUT_OUTPUT));
                if (syncFollower) {
                    // follower reload is fixed at count 0 (see initSyncIn); phase shifts live on the leader
                    if (syncPhaseNs != 0)
                        ESP_LOGW("converter", "%s", "wired_phase_* is leader-only, ignored on follower");
                    // armed here, before start(): both gates are still idle, so the one
                    // unavoidable arbitrary-phase jump (first lock) happens with nothing switching
                    mcpwmDrv.initSyncFilter(syncPin);
                    mcpwmDrv.initSyncIn(syncPin, pwmEnLogic);
                    wsyncFollower = true;
                } else {
                    int32_t ph = (int32_t) (std::lround(syncPhaseNs * 1e-9f * tickHz) % mcpwmDrv.periodTicks);
                    if (ph < 0) ph += mcpwmDrv.periodTicks;
                    // ~1 us pulse: long vs gate edges and scope-friendly, short vs the receiver
                    // RC bias droop (~8 us)
                    auto pulseTicks = (uint16_t) std::max(1l, std::lround(1e-6f * tickHz));
                    mcpwmDrv.initSyncOut(syncPin, pulseTicks, (uint16_t) ph);
                    ESP_LOGI("converter", "wired sync leader pulse offset %ld ticks", (long) ph);
                }
                ESP_LOGI("converter", "wired sync %s pin=%u", role.c_str(), syncPin);
            }
#endif
            mcpwmDrv.start();
            // Boot latched-low (consistent with disabled(), pwmCtrl==0); first protected
            // pwmPerturb(+) clears it. Without this, InEn boards would switch early.
            mcpwmDrv.forceShutdown();
            driverPwmMax = mcpwmDrv.pwmMax;
            driverName = mcpwmDrv.name;
            return;
        }
#endif
#if HAVE_LEGACY
        legacyDrv.init_pwm(pwmCh_Ctrl, pinCtrl, pwmFrequency);
        legacyDrv.init_pwm(pwmCh_Rect, pinRect, pwmFrequency);
        driverPwmMax = legacyDrv.pwmMax;
        driverName = legacyDrv.name;
#endif
    }

    // Per-tick HS+LS commit. `enabling`: converter just left the disabled state. `largerDecrease`
    // / `direction`: LEDC two-write ordering hints (ignored by MCPWM).
    void drvCommit(bool enabling, bool largerDecrease, int direction) {
#if HAVE_MCPWM
        if (useMcpwm) {
            mcpwmDrv.setHsOff(pwmCtrl);
            mcpwmDrv.setLsOff(pwmCtrl + pwmRect);
#if CONFIG_FUGU_WITH_PWR_KNOBS
            if (enabling && mcpwmDrv.timerOff() && mcpwmDrv.timerResume() != ESP_OK) return; // `pwr pwm 0`
#endif
            if (enabling) mcpwmDrv.clearForce(); // release the boot/disable force latch
            (void) largerDecrease; (void) direction;
            return;
        }
#endif
#if HAVE_LEGACY
        if (largerDecrease) {
            if (pwmEnLogic) {
                legacyDrv.update_pwm(pwmCh_Rect, 0);
                legacyDrv.update_pwm(pwmCh_Ctrl, pwmCtrl);
                legacyDrv.update_pwm(pwmCh_Rect, pwmCtrl + pwmRect);
            } else {
                if (gateEnable.gpio != 255) gateEnable.set(false);
                else legacyDrv.update_pwm(pwmCh_Rect, 0);
                legacyDrv.update_pwm(pwmCh_Ctrl, pwmCtrl);
                legacyDrv.update_pwm(pwmCh_Rect, pwmCtrl, pwmRect);
                gateEnable.set(true);
            }
        } else if (direction < 0) {
            // update EN/LS before IN/HS on a decrease
            if (pwmEnLogic) legacyDrv.update_pwm(pwmCh_Rect, pwmCtrl + pwmRect);
            else legacyDrv.update_pwm(pwmCh_Rect, pwmCtrl, pwmRect);
            legacyDrv.update_pwm(pwmCh_Ctrl, pwmCtrl);
        } else {
            // update IN/HS before EN/LS on an increase
            legacyDrv.update_pwm(pwmCh_Ctrl, pwmCtrl);
            if (pwmEnLogic) legacyDrv.update_pwm(pwmCh_Rect, pwmCtrl + pwmRect);
            else legacyDrv.update_pwm(pwmCh_Rect, pwmCtrl, pwmRect);
        }
        (void) enabling;
#endif
    }

    // Commit only the LS off-count (instant clamp when an LS limit decreases).
    void drvCommitLsOff(uint16_t ctrl, uint16_t rect) {
#ifdef FUGU_HOST_SIM
        if (g_simLsCommitHook) g_simLsCommitHook();
#endif
        if (lsClamp.load(std::memory_order_relaxed)) return;
#if HAVE_MCPWM
        if (useMcpwm) { mcpwmDrv.setLsOff(ctrl + rect); return; }
#endif
#if HAVE_LEGACY
        if (pwmEnLogic) legacyDrv.update_pwm(pwmCh_Rect, ctrl + rect);
        else legacyDrv.update_pwm(pwmCh_Rect, ctrl, rect);
#endif
    }

public:
    // Gates low from ISR context (register writes only); state is left to disable(). Until the next start,
    // disable() and lsPulse() keep the LS off, also when they were mid-way (they re-check after their writes).
    void IRAM_ATTR isrForceOff() {
        ovOff.store(true, std::memory_order_seq_cst);
#if HAVE_MCPWM
        if (useMcpwm) mcpwmDrv.forceShutdown();
#endif
    }

private:

    // Force both gates low / park duty at 0.
    void drvShutdown() {
#if HAVE_MCPWM
        if (useMcpwm) {
            mcpwmDrv.forceShutdown();
            // Park comparators at 0 too: when later un-forced, the latched pre-disable duty
            // cannot resume for one period before pwmPerturb rewrites them.
            mcpwmDrv.setHsOff(0);
            mcpwmDrv.setLsOff(0);
            return;
        }
#endif
#if HAVE_LEGACY
        legacyDrv.stop(pwmCh_Ctrl, 0);
        legacyDrv.stop(pwmCh_Rect, 0);
#endif
    }

    // Hold the low-side switch on and the high-side off; MCPWM latches it until the next enable
    void drvShortLs() {
#if HAVE_MCPWM
        if (useMcpwm) {
#if CONFIG_FUGU_WITH_PWR_KNOBS
            if (mcpwmDrv.timerOff()) mcpwmDrv.timerResume(); // `pwr pwm 0`: a stopped timer may not apply the force
#endif
            mcpwmDrv.forceLevels(boost(), !boost());
            return;
        }
#endif
#if HAVE_LEGACY
        {
            auto pwmChLS = boost() ? pwmCh_Ctrl : pwmCh_Rect;
            auto pwmChHS = !boost() ? pwmCh_Ctrl : pwmCh_Rect;
            legacyDrv.stop(pwmChLS, 1);
            legacyDrv.stop(pwmChHS, 0);
        }
#endif
    }

    [[nodiscard]] uint16_t drvDtHlTicks() const {
#if HAVE_MCPWM
        if (useMcpwm) return mcpwmDrv.getDtHlTicks();
#endif
        return 0;
    }

    [[nodiscard]] uint16_t drvDtLhTicks() const {
#if HAVE_MCPWM
        if (useMcpwm) return mcpwmDrv.getDtLhTicks();
#endif
        return 0;
    }

    // Dead-time tick rate. 0 means the active driver has no dead-time submodule (LEDC/mock),
    // which is also the "cannot convert ns<->ticks" answer — callers must treat it as unsupported
    // rather than silently dividing by it.
    [[nodiscard]] uint32_t drvDtResolutionHz() const {
#if HAVE_MCPWM
        if (useMcpwm) return mcpwmDrv.resolutionHz;
#endif
        return 0;
    }

    // Timer period in ticks, the ceiling a dead-time must stay below. 0 = no MCPWM leg.
    [[nodiscard]] uint16_t drvPeriodTicks() const {
#if HAVE_MCPWM
        if (useMcpwm) return mcpwmDrv.periodTicks;
#endif
        return 0;
    }

public:
    SynchronousConverter() = default;

    SynchronousConverter(const SynchronousConverter &) = delete;

    SynchronousConverter &operator=(SynchronousConverter const &) = delete;


    [[nodiscard]] bool boost() const { return isBoost; }

    // The effective mode: what the diode-emulation logic and the reverse-current protections see.
    [[nodiscard]] bool forcedPwm_() const {
        return forcedPwm.load(std::memory_order_relaxed)
               && (!fpwmGate || fpwmEngaged.load(std::memory_order_relaxed));
    }

    // The requested mode (what the console/config asked for), independent of the bring-up gate.
    // Use this where the question is "is this board configured to run without diode emulation",
    // e.g. because its current sensor cannot be trusted - not "is the LS complementary right now".
    [[nodiscard]] bool forcedPwmRequested() const { return forcedPwm.load(std::memory_order_relaxed); }

    // False when this converter is not gated at all: fpwm_gate=0, or an `sync forced!` override.
    [[nodiscard]] bool forcedPwmGateEnabled() const {
        return fpwmGate && !fpwmUngated.load(std::memory_order_relaxed);
    }

    [[nodiscard]] bool forcedPwmGated() const {
        return forcedPwmRequested() && fpwmGate && !forcedPwm_();
    }

    // True while the gate has a passing duty and is counting out its hold: the duty must stay put
    // until it decides, or the ramp outruns both the hold and the voltage filters behind it.
    // `!disabled()` is not cosmetic: main.cpp skips protect() - and with it the whole gate - while
    // the converter is off, so a counter left standing by a protection trip would otherwise freeze
    // the restart ramp forever, with nothing left running to clear it.
    [[nodiscard]] bool forcedPwmGateArming() const {
        return !disabled() && forcedPwmGated() && fpwmGateCnt.load(std::memory_order_relaxed) > 0;
    }

    [[nodiscard]] bool forcedPwmSettled() const {
        return fpwmStillCnt.load(std::memory_order_relaxed) >= fpwmGateHold;
    }

    // Duty the gate needs to see before it engages forced PWM, for the situation it is actually in:
    // a settled converter is judged against the converge floor, a moving one against the forward
    // threshold. NAN until the ratio is measurable.
    [[nodiscard]] float forcedPwmEngageDuty() const {
        return (forcedPwmSettled() ? fpwmConvergeDuty : fpwmEngageDuty).load(std::memory_order_relaxed);
    }

    // Core 0 (console). Publishes the request only - the gate's latch and counter belong to the RT
    // core, which picks the change up on its next update. `immediate` skips the bring-up gate: only
    // safe when the operating point is already known to be forward-conducting (or the output cannot
    // sink, e.g. an open output on the bench).
    void forcedPwm_(bool forced, bool immediate = false) {
        forcedPwm.store(forced, std::memory_order_relaxed);
        fpwmReq.post(forced && immediate);
    }

    [[nodiscard]] bool syncRectEnabled_() const { return syncRectEnabled; }
    // sync rect on, the LS more than T/64 below its target: fading in (after a drop to pwmRectMin, or at start)
    [[nodiscard]] bool lsFading() const { return syncRectEnabled && pwmRect + (driverPwmMax >> 6) < pwmRectMax; }
    // the LS below its target where the fade, not a manual count, sets it (forced PWM: always)
    [[nodiscard]] bool lsShort() const {
        return pwmRect < pwmRectMax && (forcedPwm_() || (syncRectEnabled && !manualRect_()));
    }

    [[nodiscard]] const uint16_t &pwmMaxDriver() const { return driverPwmMax; };
    [[nodiscard]] float getCoilL() const { return coilL0 * InductivityDcBias; } // the model's L (H)

#if HAVE_MCPWM
    // Raw leg access for the beacon-sync servo (period trim + live count); null when LEDC active.
    MCPWM_SyncLeg *mcpwmLeg() { return useMcpwm ? &mcpwmDrv : nullptr; }
#endif
    // true when this converter is a wired-sync follower (sync.conf wired_role=follower): the wire owns
    // the period, so period-trimming servos (bsync) must not run.
    bool wsyncFollower = false;
    // true while the beacon-sync servo is running: it caches the nominal period at start and dithers
    // the period register at 1 kHz, so nothing else may change the period under it. Owned by
    // BeaconSyncService (set in onStart, cleared in onStop) — the guard lives with the producer so a
    // caller other than the console cannot miss it.
    //
    // Atomic only to keep the read/write well-defined. It is NOT an airtight claim protocol: the
    // guard is a check followed by a separate claim, so a genuine second producer would need a CAS
    // on shared ownership state, not merely this being atomic. Today every console transport and
    // the service lifecycle dispatch through the one core-0 network task, which is what actually
    // serialises them.
    std::atomic<bool> bsyncOwnsPeriod{false};
#if CONFIG_FUGU_WITH_WSYNC
    pcnt_unit_handle_t wsyncPcnt_ = nullptr;
    // Why wired sync ended up in the state it did. Without this, `wsync` cannot tell a USB-pad
    // fallback from a configured wired_role=none -- both simply have no edge counter.
    WsyncMode wsyncMode = WsyncMode::configured_none;
    // Set by setup() from the `wsync arm` NVS one-shot, before init(). Skips the USB host
    // pre-check for this boot only; the line still has to qualify. Owned by main.cpp so the
    // flag is consumed (cleared + committed) before anything here touches the pad.
    bool wsyncArmRequest = false;
#endif
    // A wired-sync edge counter exists (wired_role != none on a WSYNC build). Separate from the
    // count itself: a count is a valid non-negative number, so it cannot double as a sentinel.
    [[nodiscard]] bool wsyncHasCounter() const {
#if CONFIG_FUGU_WITH_WSYNC
        return wsyncPcnt_ != nullptr;
#else
        return false;
#endif
    }

    // Sync-pin edge count, sampled between wsyncClear() and here. The 16-bit hw counter wraps
    // at wsyncCountMax, but the unit accumulates the overflow (see drvInit), so the returned
    // count is the true edge count and an over-rate reads high, not plausibly low.
    static constexpr int wsyncCountMax = 32767;

    void wsyncClear() {
#if CONFIG_FUGU_WITH_WSYNC
        if (wsyncPcnt_) pcnt_unit_clear_count(wsyncPcnt_);
#endif
    }

    [[nodiscard]] int wsyncCount() const {
        int c = 0;
#if CONFIG_FUGU_WITH_WSYNC
        if (wsyncPcnt_) pcnt_unit_get_count(wsyncPcnt_, &c);
#endif
        return c;
    }

    [[nodiscard]] uint16_t getDtHlTicks() const { return drvDtHlTicks(); }

    [[nodiscard]] uint16_t getDtLhTicks() const { return drvDtLhTicks(); }

    // The active driver can retune its dead-time at runtime. False is NOT "dead-time is 0" — it is
    // "there is no dead-time module to read or set", which callers must report as such.
    [[nodiscard]] bool hasDeadTime() const { return drvDtResolutionHz() != 0 && !pwmEnLogic; }

    // Configured HS->LS dead-time. The realized gap is one tick less: the HS generator carries a
    // 1-tick delay from claiming its dead-time path (see MCPWM_SyncLeg::setDeadTimeTicks).
    [[nodiscard]] float getDeadTimeHlNs() const {
        const uint32_t hz = drvDtResolutionHz();
        return hz ? (float) drvDtHlTicks() * 1e9f / (float) hz : 0.f;
    }

    // Configured LS->HS dead-time, carved out of pwmMax at the period wrap. No fixed hardware
    // offset like the hl edge; the realized band is one tick WIDER (>= lh+1), because every caller
    // caps cmpLS at pwmMax-1.
    [[nodiscard]] float getDeadTimeLhNs() const {
        const uint32_t hz = drvDtResolutionHz();
        return hz ? (float) drvDtLhTicks() * 1e9f / (float) hz : 0.f;
    }

    // Tick count a given ns request would quantize to, 0 if there is no dead-time module. Lets the
    // console compare like with like: 199 ns against a 200 ns setting is the SAME 32 ticks, so it
    // is not a decrease and must not be gated as one.
    [[nodiscard]] uint16_t deadTimeTicksFor(float ns) const {
        const uint32_t hz = drvDtResolutionHz();
        if (!hz || !(ns >= 0.f && ns <= 1e6f)) return 0;
        return (uint16_t) std::min<long>(std::lround(ns * 1e-9f * (float) hz), 65535);
    }

    // Console (core 0): queue a dead-time change, applied by the RT loop within one control tick
    // (poll deadTimeIdle()). Returns nullptr when queued, else a static reason. hlTicks/lhTicks
    // report the quantized values. RAM only -- board.conf::pwm_deadtime_{hl,lh}_ns still own the
    // boot values.
    const char *requestDeadTimeNs(float hlNs, float lhNs, uint16_t &hlTicks, uint16_t &lhTicks) {
        const uint32_t hz = drvDtResolutionHz();
        const uint16_t period = drvPeriodTicks();
        if (!hz || !period) return "needs the MCPWM gate driver build";
        if (pwmEnLogic) return "InEn gate driver has its own dead-time (HiLi boards only)";
        // Arming a bypassed module puts both gates on the HS waveform between the two register
        // writes -- see MCPWM_SyncLeg::setDeadTimeTicks. Only retuning is safe.
        if (!drvDtHlTicks())
            return "module bypassed at boot; set board.conf pwm_deadtime_hl_ns and reboot";
        // Bound before lround: converting an out-of-range float to long is UB. 1 ms is already
        // dozens of periods, so nothing legitimate is lost.
        if (!(hlNs >= 0.f && hlNs <= 1e6f) || !(lhNs >= 0.f && lhNs <= 1e6f))
            return "expected dead-time in ns"; // also rejects NaN
        const long hl = std::lround(hlNs * 1e-9f * (float) hz);
        const long lh = std::lround(lhNs * 1e-9f * (float) hz);
        // Physical floor, not just the arithmetic one. The gap has to outlast the MOSFET turn-off
        // plus the gate driver's channel-to-channel skew; at 160 MHz the 2-tick minimum the driver
        // enforces is 6.25 ns realized, which shoots through on real silicon. kMinGapNs is
        // deliberately well below any dead-time we ship (200 ns) -- it exists to stop a typo, not
        // to express a tuned value. hl realizes one tick SHORT (the path-1 FED claim); lh realizes
        // one tick WIDE (cmpLS is capped at pwmMax-1), so its floor needs no correction and is
        // conservative by a tick.
        constexpr float kMinGapNs = 50.f;
        const long gapMin = (long) std::ceil(kMinGapNs * 1e-9f * (float) hz);
        if (hl < std::max(2L, gapMin + 1))
            return "hl below the minimum safe gap (realized gap must exceed FET turn-off)";
        if (lh < std::max(1L, gapMin))
            return "lh below the minimum safe gap (realized gap must exceed FET turn-off)";
        // Two ceilings. lh is reserved out of pwmMax, so it eats commandable duty; hl delays the LS
        // turn-on, so pwmRectMin grows with it (rectRefreshTicks + hl) and eats more. Both together
        // must stay a small part of the period.
        if (hl > period / 32 || lh > period / 32) return "above 1/32 of the switching period";
        if (!isBoost && (long) rectRefreshTicks + hl > period / 4)
            return "would leave too little duty range next to the LS minimum";
        hlTicks = (uint16_t) hl;
        lhTicks = (uint16_t) lh;
        dtReq.post(((uint32_t) hlTicks << 11) | lhTicks);
        return nullptr;
    }

    [[nodiscard]] bool deadTimeIdle() const { return dtReq.idle(); }

    // RT-CORE ONLY. Applies a queued dead-time change, pulling the live comparators inside the new
    // envelope. The clamp is split around the driver write -- widening before, capping after; see
    // the ordering note below. A driver call that fails after the widening leaves the LS span a
    // little wide for the dead-time still in force, which is harmless (more rectifier conduction,
    // still inside the unchanged pwmMax) and cannot happen for a request that passed the producer.
    void applyPendingDeadTimeRt() {
        if (dtReq.peek()) applyPendingDeadTimeSlow();
    }

    __attribute__((noinline, cold)) void applyPendingDeadTimeSlow() {
        const uint32_t req = dtReq.peek();
        if (!req) return;
        const auto hl = (uint16_t) ((req >> 11) & kDtTickMask);
        const auto lh = (uint16_t) (req & kDtTickMask);
#if HAVE_MCPWM
        // Mirror the producer's ceiling, not just the driver's: newMax below 2 would make the
        // std::clamp() below run with hi < lo, which is UB.
        if (useMcpwm && hl >= 2 && hl <= mcpwmDrv.periodTicks / 32
            && lh >= 1 && lh <= mcpwmDrv.periodTicks / 32) {
            // rectOnOffset and rectRefreshTicks are counts of TIMER ticks, whose duration is set by
            // resolutionHz and does not move with the dead-time — they stay put. pwmRectMin does
            // follow, because it reserves the HS->LS dead-time on top of the refresh pulse (init()).
            const auto newMax = (uint16_t) (mcpwmDrv.periodTicks - lh);
            const auto newRectMin = isBoost ? (uint16_t) 0 : (uint16_t) (rectRefreshTicks + hl);
            // -1 because cmpLS must stay below the period (see computePwmRectMax): at
            // pwmCtrl == newCtrlMax the widest legal LS span is newMax - newCtrlMax - 1, and that
            // has to be newRectMin, not one short of it.
            const auto newCtrlMax = (uint16_t) std::clamp<int32_t>(
                isBoost ? (int32_t) ((float) newMax * 0.9f)
                        : (int32_t) newMax - (int32_t) newRectMin - 1,
                1, (int32_t) newMax - 1);
            // Both bands can tighten the envelope, independently: lh lowers the pwmMax ceiling, hl
            // raises the LS floor (it delays LS turn-on, so a span legal at the old dead-time now
            // realizes hl fewer ticks of conduction -- 353 counts at hl 32->128 realizes 225, well
            // below the measured 300-count bootstrap-refresh floor).
            const bool tightens = newMax < driverPwmMax || newRectMin > pwmRectMin;
            // Order matters, and it is not the same for the two directions. Both the delay
            // registers and the comparators latch on TEZ, so if no period boundary falls between
            // the two writes the change is atomic; if one does, a single period runs the new
            // dead-time against the old comparators.
            //
            // That transient is shoot-through-safe either way -- the LS->HS band is
            // periodTicks - cmpLS and touches no delay register, so the old cmpLS <= periodTicks -
            // oldLh - 1 keeps at least the OLD band -- but it is NOT bootstrap-safe when hl grows:
            // an LS span sitting at the old floor realizes rectRefreshTicks - (newHl - oldHl) for
            // that period. So widen the LS span BEFORE arming the longer delay. Capping (lh
            // growing) stays after the driver write: a shorter span is safe against the old
            // dead-time, and doing it late keeps a rejected driver call from stepping duty down
            // against a ceiling that never moved.
            if (tightens && newRectMin > pwmRectMin) {
                // Clamp against whichever pwmMax is in force in BOTH periods, so the pre-write
                // comparators are legal before and after the latch. pwmCtrl is pulled down first
                // with the same conservative ceiling, which guarantees newRectMin <= rectCap.
                const auto safeMax = std::min(driverPwmMax, newMax);
                const auto safeCtrlMax = (uint16_t) std::clamp<int32_t>(
                    isBoost ? (int32_t) ((float) safeMax * 0.9f)
                            : (int32_t) safeMax - (int32_t) newRectMin - 1,
                    1, (int32_t) safeMax - 1);
                pwmCtrl = std::min(pwmCtrl, safeCtrlMax);
                const auto rectCap = (uint16_t) (safeMax - pwmCtrl - 1);
                pwmRect = (uint16_t) std::clamp<int32_t>(pwmRect, newRectMin, rectCap);
                pwmRectMax = (uint16_t) std::clamp<int32_t>(pwmRectMax, newRectMin, rectCap);
                mcpwmDrv.setHsOff(pwmCtrl);
                mcpwmDrv.setLsOff(pwmCtrl + pwmRect);
            }
            esp_err_t err = mcpwmDrv.setDeadTimeTicks(hl, lh);
            if (err == ESP_OK) {
                if (tightens) {
                    // Re-run against the final limits. When only the floor rose this is a no-op
                    // (the pre-write clamp already used them); when the ceiling dropped it is the
                    // cap that had to wait for the driver write to land.
                    pwmCtrl = std::min(pwmCtrl, newCtrlMax);
                    const auto rectCap = (uint16_t) (newMax - pwmCtrl - 1);
                    pwmRect = (uint16_t) std::clamp<int32_t>(pwmRect, newRectMin, rectCap);
                    pwmRectMax = (uint16_t) std::clamp<int32_t>(pwmRectMax, newRectMin, rectCap);
                    mcpwmDrv.setHsOff(pwmCtrl);
                    mcpwmDrv.setLsOff(pwmCtrl + pwmRect);
                }
                driverPwmMax = mcpwmDrv.pwmMax;
                pwmRectMin = newRectMin;
                pwmCtrlMax = newCtrlMax;
                ESP_LOGI("converter", "dead-time hl=%u ct (%.0f ns) lh=%u ct (%.0f ns), "
                         "pwmMax=%u minLS=%u maxHS=%u",
                         (unsigned) hl, getDeadTimeHlNs(), (unsigned) lh, getDeadTimeLhNs(),
                         (unsigned) driverPwmMax, (unsigned) pwmRectMin, (unsigned) pwmCtrlMax);
            } else {
                ESP_LOGE("converter", "dead-time hl=%u lh=%u ct rejected: %s",
                         (unsigned) hl, (unsigned) lh, esp_err_to_name(err));
            }
        }
#endif
        dtReq.clear(req);
    }

    // True timer period in ticks (0 on drivers without one) and the tick rate it counts at.
    [[nodiscard]] uint16_t getPeriodTicks() const { return drvPeriodTicks(); }

    [[nodiscard]] uint32_t getPwmResolutionHz() const { return drvDtResolutionHz(); }

    // Realized switching frequency. Not the requested one: bestTiming() rounds the period to whole
    // ticks, and its own actual_freq is resolution/ticks in uint32 integer division, which truncates
    // (4103 ticks reports 38995 where the true value is 38995.86). This is the only honest source.
    [[nodiscard]] double realizedFreqHz() const {
        const uint32_t res = drvDtResolutionHz();
        const uint16_t p = drvPeriodTicks();
        return (res && p) ? (double) res / (double) p : (double) pwmFrequency;
    }

    // Console (core 0): queue a switching-frequency change, applied by the RT loop within one
    // control tick (poll pwmFreqIdle()). Returns nullptr when queued, else a static reason.
    // `ticks` reports the resulting timer period. RAM only — board.conf::pwm_freq still owns the
    // boot value, so a power cycle returns to a known frequency. fLMin: floor of fsw*L0*0.95 (ohm).
    const char *requestPwmFrequency(uint32_t hz, uint16_t &ticks, float fLMin = 1.f) {
        const uint32_t res = drvDtResolutionHz();
        const uint16_t period = drvPeriodTicks();
        if (!res || !period) return "needs the MCPWM gate driver build";
        // Serialise against a change still in flight. The CLI's 1 s timeout deliberately leaves the
        // old request queued, so a retry lands here: refusing it keeps one transaction in the
        // mailbox at a time, and stops this validation reading periodTicks (a plain uint16_t owned
        // by the RT core) while core 1 is writing it.
        if (!pwmFreqIdle()) return "a frequency change is still being applied";
#if CONFIG_FUGU_WITH_WSYNC
        // The leader's pulse comparators are absolute ticks written once in initSyncOut(), and a
        // follower's period is baked wsyncLeadTicks short in init(); neither has a re-arm path, and
        // the pad qualifier assumes both ends run the same pwm_freq.
        if (wsyncMode == WsyncMode::leader || wsyncMode == WsyncMode::armed_follower)
            return "wired sync owns the period (sync.conf::wired_role)";
#endif
        if (!(hz > 5000u && hz < 500000u)) return "expected 5..500 kHz";
        // The prescaler is fixed when the timer is created and setPeriod() writes the period
        // register only, so the resolution cannot follow. bestTiming keeps the prescaler at 1 across
        // the whole 5..500 kHz range on a 160 MHz source, so this never fires today — it guards the
        // day the source clock or the range changes, because a resolution change would silently
        // rescale rect_offset_ns, boot_refresh_ns and every dead-time tick count.
        if (bestTiming(hz).resolution_hz != res) return "would need a different timer prescaler";
        // Same layer as the wsync refusal above, and for the same reason: bsync caches nomPeriod_ at
        // start and dithers this very register at 1 kHz, so it would drive the period straight back.
        // The flag is owned by the service, so a second (non-CLI) producer cannot miss the guard.
        if (bsyncOwnsPeriod) return "bsync owns the period (svc off bsync first)";
        const long t = std::lround((double) res / (double) hz);
        if (t < 16 || t > 65535) return "period out of range for the timer";
        // Ripple guard, the runtime twin of the boot assert. It REFUSES rather than throwing: an
        // out-of-range pwm_freq in the config keeps the board from booting at all, which looks
        // exactly like a bad flash.
        const float fLnew = (float) hz * coilL0 * InductivityDcBias;
        if (!(fLnew > fLMin && fLnew < 20.f)) return "fsw*L0 out of range for this coil (coil.conf::L0)";
        // Both dead-bands are fixed tick counts, so a shorter period is what makes them too large.
        // Same ceilings the `dt` command enforces, measured against the NEW period.
        const long hl = drvDtHlTicks(), lh = drvDtLhTicks();
        if (hl > t / 32 || lh > t / 32) return "dead-time would exceed 1/32 of the new period";
        if (!isBoost && (long) rectRefreshTicks + hl > t / 4)
            return "would leave too little duty range next to the LS minimum";
        ticks = (uint16_t) t;
        freqReq.post(hz);
        return nullptr;
    }

    [[nodiscard]] bool pwmFreqIdle() const { return freqReq.idle(); }

    // RT-CORE ONLY. Applies a queued frequency change and returns the count-domain scale that was
    // applied, 0 when nothing changed — duty targets held outside this class (MpptController's
    // manualTarget and its two captured MPPs) are raw counts and must be rescaled by it.
    //
    // This does NOT acknowledge the request: the caller must rescale the counts it owns and then
    // call ackPendingPwmFreqRt(). The console treats the ack as completion and returns, so an ack
    // published here would let the next queued command (`+N`, `dc`) write a target in NEW-period
    // counts that this transaction has not finished with — and the outer rescale would then
    // multiply that fresh value by the ratio a second time.
    float applyPendingPwmFreqRt() {
        if (!freqReq.peek()) return 0.f;
        return applyPendingPwmFreqSlow();
    }

    __attribute__((noinline, cold)) float applyPendingPwmFreqSlow() {
        const uint32_t req = freqReq.peek();
        if (!req) return 0.f;
        // Latched before any early-out below, so a refused request is still acknowledged and the
        // console gets an answer instead of timing out.
        freqApplying = req;
        float scale = 0.f;
#if HAVE_MCPWM
        const uint32_t hz = req & kFreqHzMask;
        const uint16_t oldTicks = useMcpwm ? mcpwmDrv.periodTicks : 0;
        // Derived here rather than carried, so the period and the Hz can never come from different
        // requests. Same inputs and same rounding as the producer, at a prescaler that cannot move.
        const long t = (useMcpwm && hz) ? std::lround((double) mcpwmDrv.resolutionHz / (double) hz) : 0;
        const auto newTicks = (uint16_t) t;
        const long hl = mcpwmDrv.getDtHlTicks(), lh = mcpwmDrv.getDtLhTicks();
        // Mirror the producer's ceilings, exactly as applyPendingDeadTimeRt() mirrors its own: they
        // are what makes newMax >= 2 and pwmRectMin <= rectCap, and a std::clamp() with hi < lo is
        // UB. The RT core must not depend on a producer it cannot see.
        if (useMcpwm && oldTicks && t >= 16 && t <= 65535
            && hl <= t / 32 && lh <= t / 32
            && (isBoost || (long) rectRefreshTicks + hl <= t / 4)) {
            const auto newMax = (uint16_t) (newTicks - (uint16_t) lh);
            // pwmRectMin does NOT scale: it is rectRefreshTicks + hl, both fixed times at a tick
            // whose duration the prescaler pins. So a rising frequency eats duty range at the top —
            // the clamp below is what the console reports back.
            const auto newCtrlMax = (uint16_t) std::clamp<int32_t>(
                isBoost ? (int32_t) ((float) newMax * 0.9f)
                        : (int32_t) newMax - (int32_t) pwmRectMin - 1,
                1, (int32_t) newMax - 1);
            const float r = (float) newTicks / (float) oldTicks;
            auto scaled = [r](int32_t v) { return (int32_t) std::lround((float) v * r); };
            // Scale the commanded counts so the DUTY RATIO survives, then clamp into the new
            // envelope. A disabled converter stays disabled: pwmCtrl == 0 is the "off" state, not a
            // duty to preserve, and pwmRectMin would otherwise lift the LS span off zero.
            const bool off = (pwmCtrl == 0);
            const auto newCtrl = off ? (uint16_t) 0
                                     : (uint16_t) std::clamp<int32_t>(scaled(pwmCtrl), 1, newCtrlMax);
            const auto rectCap = (uint16_t) (newMax - newCtrl - 1);
            // Backstop, not arithmetic: the ceilings above make rectCap >= pwmRectMin. std::clamp
            // with hi < lo is UB, and this runs on the RT core on a value that came via a mailbox.
            const auto rectLo = std::min(pwmRectMin, rectCap);
            const auto newRect = off ? (uint16_t) 0
                                     : (uint16_t) std::clamp<int32_t>(scaled(pwmRect), rectLo, rectCap);
            const auto newLsOff = off ? (uint16_t) 0 : (uint16_t) (newCtrl + newRect);

            // ORDER, twice over. The period register and both comparators latch on TEZ, so with no
            // period boundary between the writes the change is atomic; a TEZ falling between any two
            // of them publishes a MIXED pair, and both mixes have to be safe.
            //
            // (a) period vs comparators. Shrink: comparators first — a comparator left above a
            //     newly shortened period never fires and leaves LS high for a whole cycle (see
            //     setPeriod()). Grow: period first. IDF enforces this for us as it happens
            //     (mcpwm_comparator_set_compare_value rejects cmp > peak_ticks, and set_period
            //     updates peak immediately), but the reason stands on its own.
            //
            // (b) cmpHS vs cmpLS, which is the one that bites. In HiLi the LS generator has NO TEZ
            //     action (mcpwm.h: HIGH at cmpHS, LOW at cmpLS), so LS holds its level across the
            //     wrap. A latched pair with cmpLS < cmpHS therefore runs: cmpLS passes as a no-op,
            //     cmpHS drives LS HIGH, and at TEZ HS goes HIGH on top of it — BOTH FETS ON for most
            //     of a period. Rescaling moves cmpHS by hundreds of counts, so the mixed pair really
            //     can invert (75->39 kHz at duty 0.61: cmpHS 2464 against a stale cmpLS 2100).
            //     Write whichever comparator keeps the mixed pair ordered: LS first when HS widens,
            //     HS first when HS narrows. Both mixes then satisfy cmpLS >= cmpHS.
            auto commitPair = [&](uint16_t hs, uint16_t ls, uint16_t hsNow) {
                if (hs >= hsNow) { mcpwmDrv.setLsOff(ls); mcpwmDrv.setHsOff(hs); }
                else             { mcpwmDrv.setHsOff(hs); mcpwmDrv.setLsOff(ls); }
            };
            const bool shrink = newTicks < oldTicks;
            if (shrink) commitPair(newCtrl, newLsOff, pwmCtrl);
            esp_err_t err = mcpwmDrv.setPeriod(newTicks);
            if (err == ESP_OK) {
                if (!shrink) commitPair(newCtrl, newLsOff, pwmCtrl);
                pwmCtrl = newCtrl;
                pwmRect = newRect;
                pwmRectMax = (uint16_t) std::clamp<int32_t>(scaled(pwmRectMax), rectLo, rectCap);
                if (manualRect >= 0)
                    manualRect = std::clamp<int32_t>(scaled(manualRect), rectLo, rectCap);
                driverPwmMax = mcpwmDrv.pwmMax;
                pwmCtrlMax = newCtrlMax;
                scale = r;
                // float, not the double realizedFreqHz(): this runs on the RT core.
                ESP_LOGI("converter", "pwm period %u ct, pwmMax=%u maxHS=%u hs_off=%u ls_off=%u",
                         (unsigned) newTicks, (unsigned) driverPwmMax,
                         (unsigned) pwmCtrlMax, (unsigned) pwmCtrl, (unsigned) (pwmCtrl + pwmRect));
            } else {
                // Only reachable if the driver rejects what the producer already validated. On the
                // shrink path the comparators were narrowed already, so put them back — same
                // ordering rule, since restoring pwmCtrl WIDENS cmpHS again.
                if (shrink)
                    commitPair(pwmCtrl, pwmCtrl ? (uint16_t) (pwmCtrl + pwmRect) : (uint16_t) 0, newCtrl);
                ESP_LOGE("converter", "pwm period %u ct rejected: %s",
                         (unsigned) newTicks, esp_err_to_name(err));
            }
            // Nominal frequency and the ripple basis. Deliberately NOT gated on the period having
            // moved: two nearby requests can round to the same tick count (39000 and 39100 are both
            // 4103 ct) and the CLI reports that as success, so an early-out there would leave fL —
            // the CCM/DCM decision input — on the old frequency behind a success reply.
            if (err == ESP_OK) {
                pwmFrequency = hz;
                fL = (float) hz * coilL0 * InductivityDcBias;
            }
        }
#endif
        return scale;
    }

    // RT-CORE ONLY. Publishes completion of the transaction applyPendingPwmFreqRt() started. Call
    // it only after every count-domain value the caller owns has been rescaled.
    void ackPendingPwmFreqRt() {
        if (!freqApplying) return;
        freqReq.clear(freqApplying);
        freqApplying = 0;
    }

    [[nodiscard]] bool isEnLogic() const { return pwmEnLogic; }

    [[nodiscard]] uint32_t getPwmFrequency() const { return pwmFrequency; }

    uint16_t pwmCtrlMax{}, pwmRectMin{}, pwmCtrlMin{};
    uint32_t pwmFrequency{};

    [[nodiscard]] bool disabled() const { return pwmCtrl == 0; }

    [[nodiscard]] float getDutyCycle() const { return (float) pwmCtrl / (float) pwmCtrlMax; }

    [[nodiscard]] uint16_t getCtrlOnPwmCnt() const { return pwmCtrl; }

    [[nodiscard]] uint16_t getCtrlOnPwmMin() const { return pwmCtrlMin; }

    [[nodiscard]] uint16_t getRectOnPwmCnt() const { return pwmRect; }

    [[nodiscard]] uint16_t getLowSideOnPwmCnt() const { return isBoost ? pwmCtrl : pwmRect; }

    [[nodiscard]] uint16_t getLowSideMinPwmCnt() const { return isBoost ? 0 : pwmRectMin; }

    [[nodiscard]] uint16_t getRectOnPwmMax() const { return pwmRectMax; }

    [[nodiscard]] uint16_t getRectOnPwmMin() const { return pwmRectMin; }

    // Boost rect floor while sync rect is off: the BF gate pump pulse, inside the complementary span less T/32
    [[nodiscard]] uint16_t rectFloor() const {
        if (!bfPump) return pwmRectMin;
        const int room = (int) driverPwmMax - (int) pwmCtrl - 1 - (driverPwmMax >> 5);
        return (uint16_t) std::clamp<int>(bfPumpTicks, 0, std::max(room, 0));
    }

    // Boost on a board whose BF gate is charged from the HS driver output: without HS pulses that gate only reaches
    // the switch-node peak. RT only; takes effect at the next pwmPerturb(), an off commits at once.
    void setBfPump(bool on) {
        on = on && isBoost && bfPumpTicks;
        if (on == bfPump) return;
        bfPump = on;
        UART_LOG("BF pump %s", on ? "on" : "off");
        if (!on && !syncRectEnabled && pwmRect > pwmRectMin && !disabled()) {
            pwmRect = pwmRectMin;
            drvCommitLsOff(pwmCtrl, pwmRect);
        }
    }
    [[nodiscard]] bool bfPumping() const { return bfPump; }

    // Buck: the LS min pulse (pwmRectMin, commanded) leaves reverse current that drains through the HS body diode in
    // M/(1-M) of its excess; above M = 1 - pwmRectMin/T it no longer drains within the period T, carries over and grows
    // (the converter boosts from the output into the input). Highest Vout/Vin reading for running: that limit times the
    // worst-case factor of two 1 % readings, less T/32 for reading errors beyond that (Vout can read 1.1-1.7 % low while
    // switching; the ring at HS turn-on adds only ~0.002); for a start or the Vin floor less MinPulseRatioHyst.
    [[nodiscard]] __attribute__((always_inline)) float minPulseRatioMax(bool start) const {
        constexpr float wcef = (1.f - VoltageMaxErr) / (1.f + VoltageMaxErr);
        const float T = (float) driverPwmMax + (float) drvDtLhTicks();
        return wcef * (31.f / 32.f - (float) pwmRectMin / T) - (start ? MinPulseRatioHyst : 0.f);
    }

    // the LS min pulse is issued without a forward current to cover it (buck DCM, diode emulation)
    [[nodiscard]] __attribute__((always_inline)) bool minPulseExposed() const {
        return !isBoost && dcmHysteresis && !forcedPwm_();
    }

    [[nodiscard]] int16_t getRectOnOffset() const { return rectOnOffset; }

    void setRectOnOffset(int o) { rectOnOffset = (int16_t) o; } // DCM LS dead-time offset, counts

    [[nodiscard]] const char *drvName() const { return driverName; }
    [[nodiscard]] bool rectOffsetNeedsCal() const { return !rectCalLevel; }
    void setRectOffsetNeedsCal(bool v) { rectCalLevel = !v; }
    [[nodiscard]] uint8_t rectOffsetCal() const { return rectCalLevel; }
    void setRectOffsetCal(uint8_t v) { rectCalLevel = v; }
    [[nodiscard]] uint32_t lsClamps() const { return lsClampCount.load(std::memory_order_relaxed); }
#ifdef FUGU_HOST_SIM
    void simSkipClamps(uint32_t n) { lsClampCount.fetch_add(n, std::memory_order_relaxed); } // n clamps elsewhere
#endif
    [[nodiscard]] uint16_t enableCount() const { return enables.load(std::memory_order_acquire); }
    // owners of startInhibit: rect-cal save and `pwr pwm` share InhibitCal, the idle profile holds InhibitIdle,
    // a restart InhibitBoot, an unarmed INA226 OV alert InhibitOv
    static constexpr uint8_t InhibitCal = 1, InhibitIdle = 2, InhibitHs = 4, InhibitBf = 8, InhibitBoot = 16,
            InhibitOv = 32;
    [[nodiscard]] bool startInhibited(uint8_t who = 0xff) const {
        return startInhibit.load(std::memory_order_acquire) & who;
    }
    void inhibitStart(bool v, uint8_t who = InhibitCal) {
        if (v) startInhibit.fetch_or(who, std::memory_order_seq_cst);
        else startInhibit.fetch_and((uint8_t) ~who, std::memory_order_seq_cst);
    }
    // a start was refused by InhibitIdle since the last call
    void wantStart() { startWanted.store(true, std::memory_order_relaxed); }
    bool takeStartWanted() { return startWanted.exchange(false, std::memory_order_relaxed); }
    [[nodiscard]] bool startWantedPending() const { return startWanted.load(std::memory_order_relaxed); }

    // Comparator counts per second = fsw * the full timer period. Used to convert the physical
    // rect_offset_ns / boot_refresh_ns <-> counts independent of driver resolution. It is the FULL
    // period, not pwmMax: the dead-time is carved out of pwmMax but does not change how long a tick
    // lasts, so a plain fsw*pwmMax would re-read a fixed count as a different time after a runtime
    // dead-time change. The lh ticks are 0 on drivers without a dead-time module, so this is
    // unchanged there.
    // Duration of one duty count, as a rate. On MCPWM this is the peripheral resolution itself:
    // deriving it as pwmFrequency * periodTicks is 106 ppm off (the realized fsw is not the nominal
    // one) and is wrong by 0.05 % on a wsync follower, whose period is shortened while its clock is
    // not. Either way it must not move with the dead-time, or rect_offset_ns and boot_refresh_ns
    // would silently rescale on a runtime `dt`.
    [[nodiscard]] float getPwmTickRate() const {
#if CONFIG_FUGU_WITH_VCONV
        const uint32_t hz = legacyDrv.resolutionHz;
#else
        const uint32_t hz = drvDtResolutionHz();
#endif
        return hz ? (float) hz : (float) pwmFrequency * (float) (driverPwmMax + drvDtLhTicks());
    }

    // Emitted from init() (boot serial) and re-fired once MQTT is up (so it lands in the MQTT/telnet
    // log too — init() runs during setup(), before those sinks exist).
    void logConfig() const {
        ESP_LOGI("converter", "Coil L0=%.1f µH rect_offset=%.0f ns (%d ct, %s)",
                 coilL0 * 1e6f, rectOffsetNsFromCounts(rectOnOffset, getPwmTickRate()), rectOnOffset,
                 !rectCalLevel ? "uncalibrated" : rectCalLevel == 2 ? "bound" : driverName);
    }

    [[nodiscard]] float voltageRatio() const { return outInVoltageRatio; } // M

    // DCM late-conduction budget whose drain must end before the next HS, in counts
    [[nodiscard]] float lateDrainCounts() const {
        return std::max((float) driverPwmMax * LateDrainBudget, (float) lateDrainTicks);
    }

    [[nodiscard]] bool manualRect_() const { return manualRect >= 0 && manualRectGen == lsClamps(); }

    // Bench: pin the low-side on-count to `ls`, held against the auto diode-emulation logic
    // (lets you sweep LS timing by hand). `ls<0` restores automatic control. Clamped to
    // [pwmRectMin, complementary max]. NOTE: exceeding the natural zero-crossing draws reverse
    // current - same envelope as forced PWM; protections stay active. gen: lsClamps() when the caller decided on
    // the pin; an LS clamp or a stop since then (or later) voids it.
    // the pin; an LS clamp or a stop since then (or later) voids it. RT core: applied at once.
    void setManualRect(int ls) {
        setManualRect(ls, lsClamps());
        if (!manualRect_()) return;
        pwmRect = (uint16_t) manualRect;
        drvCommitLsOff(pwmCtrl, pwmRect);
    }
    // any core: the RT's next pwmPerturb() applies it
    void setManualRect(int ls, uint32_t gen) {
        if (ls < 0) {
            manualRect = -1;
            return;
        }
        // -1: cmpLS == pwmMax would land on the timer-wrap, never firing the turn-off event;
        // LS would stay HIGH the whole period.
        manualRectGen = gen;
        manualRect = constrain(ls, (int) pwmRectMin, (int) (driverPwmMax - pwmCtrl - 1));
    }

    __attribute__((cold)) void init(const ConfFile &converterConf, const ConfFile &boardConf, const ConfFile &coilConf) {
        auto topo = converterConf.getString("topo", "buck");
        assert_throw(topo == "buck" or topo == "boost", "");
        isBoost = topo == "boost";
        forcedPwm = converterConf.getByte("forced_pwm", 0);
        fpwmGate = converterConf.getByte("fpwm_gate", 1);
        fpwmGateMargin = converterConf.getFloat("fpwm_gate_margin", 0.01f);
        if (!(fpwmGateMargin >= 0.f && fpwmGateMargin < 0.5f)) fpwmGateMargin = 0.01f;
        fpwmGateHold = (uint16_t) std::clamp(converterConf.getLong("fpwm_gate_hold", 192), 1L, 65535L);
        fpwmEngaged.store(false, std::memory_order_relaxed);
        fpwmGateCnt = 0;

        if (forcedPwm)
            ESP_LOGW("converter", "forced_pwm (gate %s, margin %.3f, hold %hu)",
                     fpwmGate ? "on" : "OFF", fpwmGateMargin, fpwmGateHold);


        coilL0 = coilConf.getFloat("L0");
        const float L0 = coilL0;
        // rectOnOffset is derived from coil.conf::rect_offset_ns after the driver is up (needs pwmMax
        // for the ns->counts conversion); see the end of init().

        pwmFrequency = boardConf.getLong("pwm_freq"); //39000; //  converter switching frequency
        assert_throw(pwmFrequency > 5e3 && pwmFrequency < 5e5, "");

        fL = (float) pwmFrequency * L0 * InductivityDcBias; // for ripple current computation
        assert_throw(fL < 20, "pwmFreq*L0 out-of-range");
        assert_throw(fL > 1, "pwmFreq*L0 out-of-range");
        // Lo: https://www.ti.com/lit/ds/symlink/lm5163.pdf#page=18

        auto drvInpLogic = boardConf.getString("pwm_driver_logic"); // driver input logic "in,en", "hi,li" and en
        uint8_t pinCtrl, pinRect;


        gateEnable = EnablePin::hili(boardConf);
        if (drvInpLogic == "InEn") {
            // e.g. Infineon ir2814

            pwmEnLogic = true;
            auto pnCtrl = isBoost ? "pwm_en" : "pwm_in";
            auto pnRect = isBoost ? "pwm_in" : "pwm_en";

            pinCtrl = boardConf.getByte(pnCtrl);
            pinRect = boardConf.getByte(pnRect);
            if (pinCtrl == 255 || pinRect == 255)
                throw std::runtime_error(std::string("board.conf: ") + (pinCtrl == 255 ? pnCtrl : pnRect) + " not set");
            assert_throw(pinCtrl != pinRect, "");

            if (!boardConf.getByte("skip_assert", 0)) {
                // ti, infineon gate drivers: in pins pulled low, EN/SD pins pulled high
                assertPinState(pinCtrl, false, pnCtrl, true);
                assertPinState(pinRect, false, pnRect, true);
            }
        } else if (drvInpLogic == "HiLi") {
            // e.g. TI UCC21330x with optional DIS pin (SD pin)
            auto pnCtrl = isBoost ? "pwm_li" : "pwm_hi";
            auto pnRect = isBoost ? "pwm_hi" : "pwm_li";

            pinCtrl = boardConf.getByte(pnCtrl);
            pinRect = boardConf.getByte(pnRect);
            if (pinCtrl == 255 || pinRect == 255)
                throw std::runtime_error(std::string("board.conf: ") + (pinCtrl == 255 ? pnCtrl : pnRect) + " not set");
            assert_throw(pinCtrl != pinRect, "");
            assert_throw(pinCtrl != gateEnable.gpio, "");
            assert_throw(pinRect != gateEnable.gpio, "");

            if (!boardConf.getByte("skip_assert", 0)) {
                assertPinState(pinCtrl, false, pnCtrl, false);
                assertPinState(pinRect, false, pnRect, false);
                if (gateEnable.gpio != 255) assertPinState(gateEnable.gpio, !gateEnable.activeHigh,
                    boardConf.has("pwm_enable_pin") ? "pwm_enable_pin" : "pwm_sd", false);
            }
        } else {
            throw std::runtime_error("unrecognized pwm_driver_logic " + drvInpLogic);
        }

        // wired + beacon sync settings moved to sync.conf: an old key fails setup unless sync.conf
        // holds the same value (between the two migration steps), then it only warns
        ConfFile syncConf{"/littlefs/conf/sync.conf", true};
        auto moved = [&syncConf](const ConfFile &from, const char *fn, const std::string &o, const char *n) {
            if (!from.has(o)) return;
            if (!syncConf.has(n) || syncConf.getString(n) != from.getString(o))
                throw std::runtime_error(std::string(fn) + ": " + o + " was moved to sync.conf " + n);
            ESP_LOGW("converter", "%s: %s is a leftover copy (del-config)", fn, o.c_str());
        };
        static const char *const movedSync[][2] = {
            {"sync_role", "wired_role"}, {"sync_phase_deg", "wired_phase_deg"}, {"sync_phase_ns", "wired_phase_ns"}};
        for (auto &m: movedSync) moved(converterConf, "converter.conf", m[0], m[1]);
        {
            ConfFile bsyncConf{"/littlefs/conf/bsync.conf", true};
            for (auto &k: bsyncConf.keys()) moved(bsyncConf, "bsync.conf", k, k.c_str());
        }
        std::string syncRole = "none";
        float syncPhaseNs = 0;
#if CONFIG_FUGU_WITH_WSYNC
        syncRole = syncConf.getString("wired_role", "none");
        if (syncRole != "none" && syncRole != "leader" && syncRole != "follower")
            throw std::runtime_error("unrecognized wired_role " + syncRole);
        assert_throw(syncRole == "none" || useMcpwm, "wired_role needs the MCPWM gate driver build");
        // phase as an angle (frequency-independent, 180 = interleave), plus an additive ns trim
        // for wire + receiver propagation delay, which is a time and does not scale with pwm_freq
        float periodNs = 1e9f / (float) pwmFrequency;
        float syncPhaseDeg = syncConf.getFloat("wired_phase_deg", 0.f);
        float trimNs = syncConf.getFloat("wired_phase_ns", 0.f);
        // one turn only: periodNs comes from the nominal pwm_freq, not the realized
        // resolutionHz/periodTicks (~100 ppm apart), and that error compounds past 360 deg
        assert_throw(std::abs(syncPhaseDeg) <= 360.f, "wired_phase_deg out of range");
        assert_throw(std::abs(trimNs) <= periodNs, "wired_phase_ns out of range");
        syncPhaseNs = syncPhaseDeg * (periodNs / 360.f) + trimNs;
#else
        if (syncConf.getString("wired_role", "none") != "none")
            ESP_LOGW("converter", "%s", "wired_role set but firmware built without FUGU_WITH_WSYNC");
#endif

        // rect_offset is stored as a time (rect_offset_ns) and converted to counts below, so it
        // survives the LEDC<->MCPWM resolution change without re-measuring.
        gateEnable.initDisabled();
        drvInit(pinCtrl, pinRect, boardConf, syncRole, syncPhaseNs);
        ESP_LOGI("converter", "gate driver: %s (pwmMax=%u)", driverName, (unsigned) driverPwmMax);
        if (!converterConf.getString("pwm_driver", "").empty()) // obsolete: build-time choice now
            ESP_LOGW("converter", "converter.conf::pwm_driver=%s ignored, gate driver is %s",
                     converterConf.getString("pwm_driver", "").c_str(), driverName);

        // Minimum LS on-time refreshing the HS gate-driver bootstrap cap when the switch node is
        // not otherwise pulled low (high duty, or DCM/zero coil current). Fixed time, not a duty
        // fraction: the recharge need is set by HS gate charge, independent of fsw. During normal
        // conversion the LS body diode refreshes the cap, so this only binds in those corners.
        // 2000 ns. NOT the 500 ns this shipped with, and not the ~1500 ns that merely restores
        // the hardcoded MinDutyCycleLS = 0.06 it replaced -- 6% is ~244 counts here and that is
        // BELOW the measured floor.
        //
        // MEASURED on fbuck 2026-08-11, buck output open, Vin 40.9 V. Out of `reset` the
        // converter comes up at DCM(H|L|Lm)=1506|80|80, i.e. the LS on-time pinned at this
        // minimum. With no load the LS body diode never conducts, so this refresh is the ONLY
        // thing recharging the HS bootstrap cap (see the comment above). Starved, the high-side
        // gate drive does not fail cleanly -- it fires in BURSTS, so the switch node shows a
        // clean hard turn-off but no fast turn-on for most cycles. Fab established LS >= 300
        // counts as the safe lower bound on this board; 2000 ns gives 320 counts at 39.3 kHz on
        // the 4069-count driver, keeping margin above it.
        //
        // Being a time rather than a count, this stays correct across the LEDC<->MCPWM
        // resolution change; the 300-count floor is board- and fsw-specific, the 2 us is not.
        //
        // pwmRectMin is a COMMANDED span (cmpLS - cmpHS) while the refresh is the REALIZED pulse,
        // hardware dead-time delays the LS turn-on by the HS->LS value — so that is reserved on
        // top of the refresh, not taken out of it. Without that the realized pulse is hl ticks short
        // (286 counts at 200 ns on fbuck — under the 300-count floor above).
        const float bootRefreshNs = boardConf.getFloat("boot_refresh_ns", 2000.f);
        if (!(std::isfinite(bootRefreshNs) && bootRefreshNs >= 0.f && bootRefreshNs <= 1e6f))
            throw std::runtime_error("board.conf: boot_refresh_ns out of range");
        const float bootRefreshTicks = std::ceil(bootRefreshNs * 1e-9f * getPwmTickRate());
        if (!(std::isfinite(bootRefreshTicks) && bootRefreshTicks >= 0.f && bootRefreshTicks <= 65535.f))
            throw std::runtime_error("board.conf: boot_refresh_ns out of range");
        rectRefreshTicks = isBoost ? 0 : (uint16_t) bootRefreshTicks;
        lateDrainTicks = (uint16_t) std::ceil(LateDrainMinNs * 1e-9f * getPwmTickRate());
        const uint32_t rectMinCalc = isBoost ? 0u : (uint32_t) rectRefreshTicks + drvDtHlTicks();
        if (rectMinCalc > 65535u) throw std::runtime_error("board.conf: boot_refresh_ns/dead-time out of range");
        pwmRectMin = (uint16_t) rectMinCalc;
        const float bfPump = boardConf.getFloat("bf_pump", 0.2f);
        if (!std::isfinite(bfPump)) throw std::runtime_error("board.conf: bf_pump must be finite");
        bfPumpTicks = isBoost ? (uint16_t) (std::clamp(bfPump, 0.f, .3f) * driverPwmMax) : 0;
        // Boost: cap max duty at 90% so the LS FET always turns off to release inductor energy
        // -1: cmpLS must stay under the period, so the widest LS span at max duty is
        // driverPwmMax - pwmCtrlMax - 1 and that must still reach pwmRectMin
        pwmCtrlMin = 1; //isBoost ? 0 : 0;
        if (isBoost) {
            if (driverPwmMax < 3u) throw std::runtime_error("board.conf: PWM period too small");
            pwmCtrlMax = (uint16_t)(driverPwmMax * 0.9f);
        } else {
            if ((uint32_t) driverPwmMax <= rectMinCalc + 1u)
                throw std::runtime_error("board.conf: boot_refresh_ns/dead-time leave no PWM duty range");
            pwmCtrlMax = (uint16_t)(driverPwmMax - pwmRectMin - 1);
        }
        if (pwmCtrlMax <= pwmCtrlMin)
            throw std::runtime_error("board.conf: PWM duty range is empty");
        // note that mosfets have different Vg(th) and switching times worst case is Vi/o=80/12
        // ^ set pwmMinHS a bit lower than pwmMinLS (might cause no-load output over-voltage otherwise)

        ESP_LOGI("converter", "drv=%s f=%lu boost=%d pwmMax=%hu minLS=%hu minHS=%hu maxHS=%hu",
                 driverName, pwmFrequency, isBoost, driverPwmMax, pwmRectMin, pwmCtrlMin, pwmCtrlMax);

        // rect_offset_ns is an empirical net timing correction of the LS window (edge delays, dead
        // time, sensing error); convert to counts the same way boot_refresh_ns is handled (ns ->
        // counts via the tick rate), so the calibration is invariant to PWM resolution and fsw.
        // Default 0 (no offset) when unset.
        const float offNs = coilConf.getFloat("rect_offset_ns", 0.f);
        const std::string offDrv = coilConf.getString("rect_offset_drv", "");
        const bool drvOk = rectOffsetDriverMatches(offDrv.c_str(), driverName);
        if (!drvOk && offNs != 0.f)
            ESP_LOGW("converter", "rect_offset_ns=%.0f was measured on driver '%s', not %s: using 0, needs rect-cal",
                     offNs, offDrv.c_str(), driverName);
        const uint8_t lv = coilConf.getByte("rect_offset_cal", 1);
        // in counts: a saved value is the ns of whole counts, which can exceed the limit's ns at another tick rate
        const int offCt = rectOffsetCountsFromNs(offNs, getPwmTickRate()),
                  hiCt = rectOffsetCountsFromNs(RectOffsetLateMaxNs, getPwmTickRate());
        const bool late = offCt > hiCt;
        if (drvOk && late) ESP_LOGW("converter", "rect_offset_ns=%.0f: bound at %.0f", offNs, RectOffsetLateMaxNs);
        rectCalLevel = drvOk ? (lv == 2 || late ? 2 : lv ? 1 : 0) : 0;
        rectOnOffset = drvOk ? (int16_t) std::min(offCt, hiCt) : 0;
        logConfig();
    }

    // `advanceDither` owns the error-feedback integrator. This runs twice per sample -- once from
    // updateSyncRectMaxDuty() to clamp pwmRect, once from pwmPerturb() at the new duty -- but only
    // pwmPerturb()'s result survives the tick. Stepping rectDitherErr on both carried a remainder
    // out of a decision that was discarded, so the committed sequence no longer time-averages to
    // the ideal turn-off, which is the integrator's whole purpose. The clamp path passes false and
    // reads the quantized value without moving it; a half-tick is immaterial to a max().
    void computePwmRectMax(bool advanceDither = true) {
        // update pwmRectMax for DCM or DCM case
        if (dcmHysteresis) {
            // DCM: the LS turn-off count is the fractional ideal pwmCtrl*ratio quantized to whole
            // PWM ticks. Plain round() stair-steps it, so as duty sweeps the turn-off lands a tick
            // before/after the inductor zero crossing, modulating delivered charge (the duty-pinned
            // SR reverse-current oscillation). First-order error feedback carries the rounding
            // remainder forward so the time-average turn-off tracks the ideal and the beat averages
            // out. Same conservative target (convRatioWCE), so no extra reverse-current bias.
            // rectOnOffset compensates a fixed dead-time/gate-delay between the commanded LS count
            // and the true zero crossing (measure_coil.py --ls-sweep). >0 turns LS off later,
            // recovering body-diode loss but eating reverse-current margin; default 0 = unchanged.
            const float base = (float) pwmCtrl * pwmRectRatioDCM;
            float ideal = base + (float) rectOnOffset;
            // A late offset leaves reverse current that drains through the ctrl body diode in off/ratio. Near D = M a
            // reading error eats the ratio margin: keep LS off T/32 plus that drain before the next HS (else forced CCM,
            // reverse current), and none where the drain exceeds 4x the offset (ratio < 0.25, buck M > 0.8)
            const float r = pwmRectRatioDCM, comp = (float) (driverPwmMax - pwmCtrl - 1);
            if (rectOnOffset > 0)
                ideal = r < 0.25f ? base
                                  : std::min(ideal, std::max(base, comp - (float) (driverPwmMax >> 5) - (float) rectOnOffset / r));
            // The window itself: a ratio reading error past the WCE margin, or the ring current at HS turn-on, puts the
            // zero crossing before LS off. Leave the drain (late/ratio) of the late-conduction budget before the next
            // HS, else the reverse current carries over and near D = M the mean current turns negative. Binds for
            // D/M_WCE > 1 - late/(T*ratio); the divide runs only there.
            const float late = lateDrainCounts();
            if (r > 0 && r * (comp - ideal) < late) ideal = comp - late / r;
            float v = ideal + rectDitherErr;
            long ls = std::lround(v);
            if (advanceDither) rectDitherErr = v - (float) ls;
            pwmRectMax = (uint16_t) std::max<long>(0, ls);
        } else {
            // CCM
            pwmRectMax = driverPwmMax - pwmCtrl - 1;   // -1: keep cmpLS < period (timer-wrap)
        }
        pwmRectMax = std::min<uint16_t>(std::max(pwmRectMin, pwmRectMax), driverPwmMax - pwmCtrl - 1);
    }

    void pwmPerturb(int16_t direction) {
        if (unlikely(disabled() && lsClamp.load(std::memory_order_relaxed))) return;
        bool enabling = unlikely(disabled() and direction > 0);
        if (enabling) {
            if (const uint8_t inh = startInhibit.load(std::memory_order_seq_cst)) {
                if (inh & InhibitIdle) wantStart();
                return;
            }
            enables.fetch_add(1, std::memory_order_acq_rel);
            ovOff.store(false, std::memory_order_seq_cst);
            UART_LOG("Converter enabled");
            gateEnable.set(true);
        }

        const int32_t ctrl0 = pwmCtrl, thr = driverPwmMax / 50;
        pwmCtrl = constrain(pwmCtrl + direction, pwmCtrlMin, pwmCtrlMax);
        if (direction < 0) fpwmRecheckAfterStep();
        dropAcc = enabling ? 0 : (uint16_t) std::clamp<int32_t>(dropAcc + (ctrl0 - pwmCtrl) * 8, 0, 0xffff);

        bool largerDecrease = (-direction > thr);

        // update pwmRect block
        if (manualRect_()) {
            // bench: hold LS at the requested count (clamped to the complementary max)
            pwmRect = (uint16_t) constrain(manualRect, (int) pwmRectMin,
                                           (int) (driverPwmMax - pwmCtrl - 1));
        } else {
            if (largerDecrease && !forcedPwm_())
                // assume DCM as it will always give equal or less pwmRectMax
                dcmHysteresis = true;

            computePwmRectMax();

            // computeDCM() sees the filtered current, which lags: decreases adding up within that lag drop the LS
            // too. The DCM flag stays computeDCM()'s: forced, protect() takes it for an exposed LS min pulse at high M
            if (!forcedPwm_() && (largerDecrease || dropAcc > thr * 8)) {
                dropAcc = 0;
                // we don't know if we end up in CCM/DCM, so set rect duty cycle to min
                // let the converter and sensors converge
                if (pwmRect > pwmRectMin + (driverPwmMax / 64))
                    UART_LOG("Set pwmLS %hu -> pwmRectMin=%hu\n", pwmRect, pwmRectMin);
                pwmRect = rectFloor();
            } else {
                if (!bfPump && pwmRect - pwmRectMax > (driverPwmMax / 16)) {
                    // report if rect duty cycle is significantly above upper limit
                    UART_LOG("Set pwmLS %hu -> pwmMaxLS=%hu\n", pwmRect, pwmRectMax);
                }

                // "fade-in" the low-side duty cycle
                // start slowly, then quickly step towards pwmRectMax
                auto step = 1 + ((pwmRect > pwmRectMin + (driverPwmMax / 64)) ? (pwmRectMax - pwmRect) / 64 : 0);
                pwmRect = syncRectEnabled
                              ? constrain(pwmRect + step, pwmRectMin, pwmRectMax)
                              : rectFloor();
            }
        }


        drvCommit(enabling, largerDecrease, direction);
    }

    // n new samples of the current computeDCM() judges; its filter delays it by `lag` samples (mean)
    void decayDrop(uint32_t n, uint32_t lag) {
        dropAcc = n >= lag ? 0 : (uint16_t) (dropAcc - dropAcc * n / lag);
    }


    /**
     * Perturb by a fractional step.
     * Instantly perturbs the integer part and accumulates the remainder in a buffer
     *
     * @param directionFloat
     * @param fadeAll the zero-step fade runs to the LS limit, not only while it is more than T/64 below (a hold)
     */
    __attribute__((always_inline)) void pwmPerturbFractional(float directionFloat, bool fadeAll = false) {
        if (!(std::abs(directionFloat) <= driverPwmMax)) {
            ESP_LOGE("buck", "perturbation out of range %f", directionFloat);
            //return;
            throw std::out_of_range("pwmPerturbFractional");
        }
        //assert(std::abs(directionFloat) <= driverPwmMax);

        directionFloat += directionFloatBuffer;
        directionFloatBuffer = 0;
        auto directionInt = (int16_t) (directionFloat);
        if (directionInt != 0)
            pwmPerturb(directionInt);
        else if (pwmRect < pwmRectMax && (forcedPwm_() || lsFading() || (fadeAll && lsShort())))
            // The LS fade lives in pwmPerturb(), and this is the one caller that can stop reaching
            // it: a controller sitting at equilibrium truncates to a zero integer step forever.
            // Manual PWM has main.cpp's per-tick pwmPerturb(0) for this; the automatic modes would
            // otherwise engage forced PWM, or stop after a decrease dropped the LS to its minimum, and
            // leave the current in the body diode. Zero step, so pwmCtrl does not move. fadeAll: to the
            // end, a hold that stops 1/64 short leaves the body diode conducting there (flat's landing hold).
            pwmPerturb(0);
        directionFloatBuffer += directionFloat - (float) directionInt;
    }


    void disable() {
        lsClampCount.fetch_add(1, std::memory_order_relaxed);
        manualRect = -1;
        const bool clamp = lsClamp.load(std::memory_order_seq_cst) && !ovOff.load(std::memory_order_seq_cst);
        gateEnable.set(clamp);
        if (clamp) drvShortLs();
        else drvShutdown();
        if (clamp && ovOff.load(std::memory_order_seq_cst)) gateEnable.set(false), drvShutdown();

        if (pwmCtrl > pwmCtrlMin)
            UART_LOG("PWM disabled (duty cycle was %d)\n", (int) pwmCtrl);

        pwmCtrl = 0;
        pwmRect = 0;
        syncRectEnabled = false;
        bfPump = false;
        // A restart ramps from 0 again and must re-earn forced PWM - including an `sync forced!`
        // override. disable() is reachable from core 0 (startSweep), so go through the request slot
        // rather than the RT-owned state.
        fpwmEngaged.store(false, std::memory_order_relaxed);
        fpwmReq.post(0);
    }

    // Disabled, and held there with the LS on (true) or all gates off (false). Only a disabled
    // converter takes the clamp: pwmPerturb() refuses to start while it is set.
    void clampLs(bool on) {
        lsClamp.store(on, std::memory_order_seq_cst);
        disable();
    }
    [[nodiscard]] bool lsClamped() const { return lsClamp.load(std::memory_order_relaxed); }

    // Disabled buck without the clamp: HS held low, LS on for `ticks` (realized) each period, capped
    // below the period. Ends with disable(). False if not disabled or the clamp is held.
    bool lsPulse(uint32_t ticks) {
        if (isBoost || !disabled() || lsClamp.load(std::memory_order_relaxed) || ovOff.load(std::memory_order_seq_cst))
            return false;
        gateEnable.set(true);
        const uint32_t top = driverPwmMax - 1u;
#if HAVE_MCPWM
        if (useMcpwm) {
#if CONFIG_FUGU_WITH_PWR_KNOBS
            if (mcpwmDrv.timerOff()) mcpwmDrv.timerResume();
#endif
            // HiLi: the LS rises at cmpHS + hl (hardware RED); InEn: EN rises at the wrap, hl is 0
            const uint32_t a = pwmEnLogic ? 0 : 1;
            mcpwmDrv.setHsOff((uint16_t) a);
            mcpwmDrv.setLsOff((uint16_t) std::min(a + mcpwmDrv.getDtHlTicks() + ticks, top));
            mcpwmDrv.forceHsLow();
            return lsPulseKept();
        }
#endif
#if HAVE_LEGACY
        legacyDrv.stop(pwmCh_Ctrl, 0);
        if (pwmEnLogic) legacyDrv.update_pwm(pwmCh_Rect, std::min(ticks, top));
        else legacyDrv.update_pwm(pwmCh_Rect, 0, std::min(ticks, top));
#endif
        return lsPulseKept();
    }

    bool lsPulseKept() { // an OV force-off during lsPulse()'s writes wins
        if (!ovOff.load(std::memory_order_seq_cst)) return true;
        gateEnable.set(false), drvShutdown();
        return false;
    }


    /**
     * Buck average coil current implied by the duty and the side voltages, assuming DCM:
     * I = D² · vh · (vh - vl) / (2 · fsw·L · vl). NAN for a boost, unusable voltages, or D not below
     * 0.9·M, M = vl/vh (at D >= M the current is set by loop resistance, not by D; the 10% covers
     * ratio error and gate delay). Over-estimates with diode drops in the current path.
     */
    [[nodiscard]] float dcmCurrent(float vh, float vl) const {
        if (isBoost || !(vl > MinRatioVoltage && vh > vl)) return NAN;
        const float d = dutyCtrlEff();
        if (!(d < 0.9f * vl / vh)) return NAN;
        return d * d * vh * (vh - vl) / (2.f * fL * vl);
    }

    [[nodiscard]] inline float rippleCurrent(float hv, float lv) const {
        // this does not consider dc bias, just a constant 0.95 inductivity factor
        return lv / fL * (1.0f - lv / hv);
    }

    /**
     *
     * @param vh higher-voltage side (buck: Vin)
     * @param vl lower-voltage side (buck: Vout)
     * @param il inductor dc current
     */
    [[nodiscard]] bool computeDCM(float vh, float vl, float il) {
        auto ir = rippleCurrent(vh, vl);
        auto dcm = ir > il * (dcmHysteresis ? DcmExitRippleRatio : DcmEnterRippleRatio)
                   || il < DcmForceCurrent;
        if (forcedPwm_()) dcm = false;
        if (dcm != dcmHysteresis) {
            dcmHysteresis = dcm;
            UART_LOG("converter: %s -> %s (M=%.2f, I=%.2f, ∆I/2=%.2f, pwm=%hu)",
                     dcm ? "CCM" : "DCM", dcm ? "DCM" : "CCM",
                     isBoost ? (vh / vl) : (vl / vh), il, ir * .5f, pwmCtrl);
        }
        return dcm;
    }

    /*!
      * @brief  Compute t_rect/t_ctrl ratio for DCM
      *
      * Used in DCM to limit t_on for the rect switch to prevent reverse coil current (forced PWM).
      * For the buck converter it is t_onLS/t_onHS. (HS=Ctrl)
      * For the boost converter t_onHS/t_onLS. (LS=Ctrl)
      * See doc/Diode Emulation.rst.
      *
      * @param m converter voltage ratio
      * @return pwmRect/pwmCtrl ratio
      */
    [[nodiscard]] float rectCtrlRatio(float m) const {
        return isBoost ? (1.f / (m - 1.f)) : (1.f / m - 1.f);
    }

    [[nodiscard]] bool inDCM() const {
        return dcmHysteresis;
    }

    /**
     * Compute low-side switch duty cycle to emulate a diode for synchronous buck (sensor-less)
     * Prevents reverse current through the LS switch, which would lead to voltage boost and reverse current
     * and can eventually destroy the LS switch.
     * High-voltages at the input can destroy anything connected (including the board itself!)
     *
     * The function does some error estimation and decides whether we are in DCM or CCM mode and limits the LS duty cycle accordingly.
     * See https://www.ti.com/seclit/ug/slyu036/slyu036.pdf#page=19 for more info about sync buck modes and timings
     *
     * by Fabian S. (fl4p) https://github.com/fl4p/fugu-mppt-firmware/
     *
     * @param pwmCtrl Duty cycle of the ctrl switch (buck:HS, boost:LS)
     * @param pwmMax The maximum duty cycle value
     * @param voltageRatio Vout/Vin ratio, D (the greater, the safer but less efficient)
     * @return
     */
    void computeSyncRectRatio(float vh, float vl, float il) {
        // computation of t_onCtrl and t_onRect ratio is quite error sensitive
        // e.g. at VR=0.64 a -5% error causes a 13% deviation of pwmMaxLs !
        // so we do some proper error computation here
        constexpr float voltageMaxErr = VoltageMaxErr; // inc -> safer, less efficient

        // WCEF = worst case error factor
        // compute the worst case error (Vout estimated too low, Vin too high => VR estimated too low)
        // this is true for buck and boost
        constexpr float voltageRatioWCEF = (1.f - voltageMaxErr) / (1.f + voltageMaxErr); // < 1.0


        float convRatioWCE =
        (isBoost
             ? ((vh > vl && vl > MinRatioVoltage) ? constrain(vh / vl, MinVoltageRatio, MaxBoostRatio) : MaxBoostRatio) // boost
             : ((vh > vl && vh > MinRatioVoltage) ? constrain(vl / vh, MinVoltageRatio, 1.f - UnityRatioMargin) : 1.0f) //buck
        ) / voltageRatioWCEF;

        // the WCEF division can push M past its physical bound (buck: <1, boost: >1),
        // which would make rectCtrlRatio() negative; clamp back
        convRatioWCE = isBoost ? std::max(convRatioWCE, 1.f + UnityRatioMargin)
                               : std::min(convRatioWCE, 1.f - UnityRatioMargin);

        outInVoltageRatio = convRatioWCE;

        if (computeDCM(vh, vl, il)) {
            // Hysteresis on the off-current test. Without it a current reading that sits ON the
            // threshold - a dead or common-mode-defeated sensor hovering at 0.00/0.01 A, which is
            // the normal case on a power-loop board - flaps the LS between OFF and the full DCM
            // freewheel window every few seconds. That window is t_on*(1/M-1), the CCM freewheel
            // time, so at genuinely zero DC current it holds the LS on long past the zero crossing
            // and builds Vout*t/L of REVERSE current before the next sample clamps it back.
            // <= on the un-latched test: a dead or quantized sensor pinned at exactly
            // SyncRectOffCurrent would never enter the latch under a strict <, and the sawtooth
            // this hysteresis exists to stop would come back after every cold start.
            if (syncRectOffHyst ? (il < SyncRectOffCurrent * 4.f || vl < SyncRectOffVoltage)
                                : (il <= SyncRectOffCurrent || vl < SyncRectOffVoltage)) {
                syncRectOffHyst = true;
                if (pwmRectRatioDCM > 0.2f && pwmRect > pwmRectMin)
                    ESP_LOGI("converter", "Disable sync rect, low I(%.2f)/V(%.2f) pwm=%hu|%hu", il,
                         vl, pwmCtrl, pwmRect);
                pwmRectRatioDCM = 0.0f;
            } else {
                syncRectOffHyst = false;
                pwmRectRatioDCM = rectCtrlRatio(convRatioWCE);
                //if(dcmHysteresis)pwmRectRatioDCM = min(pwmRectRatioDCM, 1.5f); // TODO
            }
        }
    }
    
    /**
     * Effective duty cycle of the ctrl switch: the fraction of the period the coil sees the full
     * input voltage. Neither dead-band is taken out of it (see below); the one-tick FED on the ctrl
     * generator makes the realized on-time one tick LONGER than the commanded count, so this
     * expression underestimates the duty by ~0.02 % - the safe direction for the gate below, which
     * must not think the converter drives harder than it does.
     */
    [[nodiscard]] float dutyCtrlEff() const {
        // Denominator is the full timer period, NOT driverPwmMax: the LS->HS dead-band is reserved
        // in software by pwmMax = periodTicks - dtLh (mcpwm.h), so driverPwmMax is already short of
        // a period. Numerator is the raw count: neither dead-band comes out of the ctrl switch -
        // it is genHS_ in both topologies, HIGH at TEZ and LOW at cmpHS, while dtHl delays the RECT
        // rising edge and dtLh is the reserved wrap band. (The 1-tick FED that claims the DT path
        // makes the realized on-time one tick longer; ignoring it understates the duty, which is
        // the safe direction for the gate.)
        const float period = periodCounts();
        if (!(period > 0.f)) return 0.f;
        return (float) pwmCtrl / period;
    }
    [[nodiscard]] float periodCounts() const { return (float) driverPwmMax + (float) drvDtLhTicks(); }

    /**
     * Bring-up gate for forced PWM (see fpwmGate). Zero DC coil current sits at D = M for the buck
     * and D = 1 - 1/M for the boost, M being the ratio of the two side voltages. Below that duty a
     * complementary rect switch pulls current out of the low side and pushes it into the high side;
     * the only thing limiting it is the loop resistance (DCR + Rds, milliohms), so against a stiff
     * output "a bit below" is already hundreds of amps. Engage forced PWM only above that duty,
     * plus the worst-case ratio error and a configured margin, and drop it again below.
     *
     * @param vh higher-voltage side (buck: Vin)
     * @param vl lower-voltage side (buck: Vout)
     */
    void updateForcedPwmGate(float vh, float vl, bool freshV) {
        // vh > vl is not pedantry: with it the ratio is a real conversion ratio and dZero lands in
        // (0,1). Without it - a boost whose output cap still sits at Vin through the HS body diode,
        // or a mis-scaled Vout sensor - r > 1 makes the boost's dZero NEGATIVE and every duty looks
        // like it passes, which is precisely the state the gate exists to refuse. Same guard
        // computeSyncRectRatio() carries one call later.
        const bool ratioOk = (vh > MinRatioVoltage) && (vl > MinRatioVoltage) && (vh > vl);
        if (ratioOk) {
            // Worst case on a ratio of two independently measured voltages, the same per-sensor
            // error the diode emulation assumes (voltageMaxErr in computeSyncRectRatio - keep the
            // two in step). Note the error term is r*kErr for BOTH topologies: for the buck
            // dZero == r, but for the boost dZero = 1-r and its absolute error is still r*kErr,
            // not dZero*kErr (which would be too small by r/(1-r)).
            // Exact worst case on a ratio of two independently measured voltages, the SAME model
            // computeSyncRectRatio() uses (voltageMaxErr / voltageRatioWCEF) - keep the two in step.
            constexpr float kErr = (1.f + VoltageMaxErr) / (1.f - VoltageMaxErr) - 1.f;
            const float r = vl / vh;
            const float dZero = isBoost ? (1.f - r) : r; // duty at zero DC coil current
            const float err = r * kErr;
            // Three thresholds, because there are two different ways to deserve forced PWM.
            //
            // WHILE THE DUTY IS STILL MOVING the only safe test is "provably forward":
            // dZero+err+margin. A ramp that has not reached its operating point yet may be climbing
            // toward a stiff output, and engaging below dZero there is the destructive case.
            //
            // ONCE THE DUTY HAS STOPPED MOVING the situation is different: the converter has
            // settled, and a settled converter with no load sits at D == dZero BY DEFINITION (that
            // is what zero current means). Refusing forced PWM there would refuse it exactly where
            // it is both harmless and wanted - a bench converter parked at the ratio is steerable
            // only in forced PWM, since diode emulation cannot pull the output down. So a settled
            // duty engages from dZero-err: converged onto the ratio from below, not ramping at it.
            const float converge = std::max(0.f, dZero - err);
            fpwmEngageDuty.store(std::max(0.f, dZero + err + fpwmGateMargin), std::memory_order_relaxed);
            fpwmConvergeDuty.store(converge, std::memory_order_relaxed);
            // Disengage a margin below the converge floor, so steering by single counts does not
            // chatter the gate while a ramp away from the operating point still drops it promptly.
            fpwmDropDuty.store(std::max(0.f, converge - fpwmGateMargin), std::memory_order_relaxed);
        } else {
            fpwmEngageDuty.store(NAN, std::memory_order_relaxed);
            fpwmConvergeDuty.store(NAN, std::memory_order_relaxed);
            fpwmDropDuty.store(NAN, std::memory_order_relaxed);
        }

        // Duty-still tracking. pwmPerturb(0) runs every RT tick in manual PWM (main.cpp) without
        // moving pwmCtrl, so "still" here means the operating point, not the absence of calls.
        // Counted in FRESH Vin/Vout samples only: protect() runs on every loop pass, not only on
        // new data, so counting calls would let a stale EWMA pair be mistaken for a settled one and
        // would break the whole point of the hold, which is to let those filters catch up.
        if (pwmCtrl != fpwmLastCtrl) {
            fpwmLastCtrl = pwmCtrl;
            fpwmStillCnt.store(0, std::memory_order_relaxed);
        } else if (freshV) {
            const uint16_t n = fpwmStillCnt.load(std::memory_order_relaxed);
            if (n < 0xffff) fpwmStillCnt.store((uint16_t) (n + 1), std::memory_order_relaxed);
        }

        // Consume a request (core 0 console, or disable() from either core)
        if (const uint32_t req = fpwmReq.peek()) {
            fpwmReq.clear(req);
            fpwmGateCnt.store(0, std::memory_order_relaxed);
            const bool ungated = forcedPwmRequested() && ReqSlot<1>::payload(req);
            fpwmUngated.store(ungated, std::memory_order_relaxed);
            fpwmEngaged.store(ungated, std::memory_order_relaxed);
        }

        // fpwmUngated: an explicit `sync forced!` stays engaged. Evaluating it would drop it again
        // on the very next sample, which is the opposite of what the operator asked for.
        if (!forcedPwmRequested() || !fpwmGate || fpwmUngated.load(std::memory_order_relaxed)) return;
        const bool was = fpwmEngaged.load(std::memory_order_relaxed);
        const float d = dutyCtrlEff();

        // NAN thresholds compare false, so !ratioOk is handled explicitly: no ratio, no engagement.
        if (!ratioOk || pwmCtrl <= pwmCtrlMin || d < fpwmDropDuty.load(std::memory_order_relaxed)) {
            fpwmGateCnt.store(0, std::memory_order_relaxed);
            fpwmEngaged.store(false, std::memory_order_relaxed);
            if (was)
                UART_LOG("Forced PWM disengaged: D=%.3f < %.3f (%.2f/%.2f V)", d,
                         fpwmDropDuty.load(std::memory_order_relaxed), vl, vh);
            return;
        }
        if (was) return;

        // Settled means settled for the whole hold, which is also what lets the EWMA voltages catch
        // up with the duty they are being compared against.
        const bool settled = fpwmStillCnt.load(std::memory_order_relaxed) >= fpwmGateHold;
        if (d < (settled ? fpwmConvergeDuty.load(std::memory_order_relaxed)
                         : fpwmEngageDuty.load(std::memory_order_relaxed))) {
            fpwmGateCnt.store(0, std::memory_order_relaxed);
            return;
        }
        if (!freshV) return; // same reason as fpwmStillCnt: hold is measured in voltage samples
        const uint16_t cnt = (uint16_t) (fpwmGateCnt.load(std::memory_order_relaxed) + 1);
        fpwmGateCnt.store(cnt, std::memory_order_relaxed);
        if (cnt < fpwmGateHold) return;
        fpwmEngaged.store(true, std::memory_order_relaxed);
        UART_LOG("Forced PWM engaged %s: D=%.3f >= %.3f (%.2f/%.2f V, pwm=%hu)",
                 settled ? "settled" : "forward", d,
                 (settled ? fpwmConvergeDuty : fpwmEngageDuty).load(std::memory_order_relaxed),
                 vl, vh, pwmCtrl);
    }

    // Re-test the drop threshold against a duty that is ABOUT TO BE COMMITTED. The gate itself runs
    // once per sample in protect(), before the control update picks the new duty, so a single step
    // (and the control loop may step all the way down to zero in one go) would otherwise be
    // committed with a complementary rect window that the new duty no longer justifies - one full
    // control interval of reverse current. Called from pwmPerturb() after pwmCtrl moves and before
    // the rect window is recomputed.
    void fpwmRecheckAfterStep() {
        if (!fpwmGate || fpwmUngated.load(std::memory_order_relaxed)) return;
        if (!fpwmEngaged.load(std::memory_order_relaxed)) return;
        const float d = dutyCtrlEff();
        const float drop = fpwmDropDuty.load(std::memory_order_relaxed);
        if (d >= drop) return; // NAN: no ratio, so no basis to stay engaged either
        fpwmEngaged.store(false, std::memory_order_relaxed);
        fpwmGateCnt.store(0, std::memory_order_relaxed);
        // Clearing the latch is not enough to clamp the rect switch. While forced PWM was engaged
        // computeDCM() held dcmHysteresis false, and an ordinary -1/-8 step is not a largerDecrease,
        // so the computePwmRectMax() that runs next in this very pwmPerturb() would still hand back
        // the CCM complementary window and commit it - one more control interval at full reverse
        // current, which is exactly what this recheck exists to prevent. Put the converter back into
        // the DCM state the sensorless path assumes: with the ratio zeroed, computePwmRectMax()
        // yields pwmRectMin and the fade below clamps pwmRect to it in the same call.
        dcmHysteresis = true;
        pwmRectRatioDCM = 0.0f;
        UART_LOG("Forced PWM disengaged on step: D=%.3f < %.3f", d, drop);
    }

    const float &updateSyncRectMaxDuty(float vin, float vout, float il, bool freshV = true) {
        auto &vh(isBoost ? vout : vin);
        auto &vl(isBoost ? vin : vout);

        updateForcedPwmGate(vh, vl, freshV);
        computeSyncRectRatio(vh, vl, il);
        if (manualRect_()) return outInVoltageRatio; // bench: hold manual LS, skip clamp
        computePwmRectMax(false); // clamp only -- pwmPerturb() owns the dither step this sample

        // a BF pump pulse runs only below the LV side, where the HS cannot carry reverse current
        const uint16_t hi = bfPump && !syncRectEnabled ? std::max(pwmRectMax, rectFloor()) : pwmRectMax;
        if (pwmRect > hi) {
            if (pwmRect - hi > (driverPwmMax / 40)) {
                UART_LOG("Set pwmLS %hu -> pwmMaxLS=%hu (VR=%.3f)", pwmRect, hi, outInVoltageRatio);
            }
            pwmRect = hi;
            drvCommitLsOff(pwmCtrl, pwmRect); // instantly commit if limit decreases
        }

        return outInVoltageRatio;
    }


    /**
     * Permanently set enable/disable low-side switch
     * @param enable
     */
    void enableSyncRect(bool enable, bool overwriteFPWM = false) {
        // Requested, not gated: while the gate is still armed the LS window is bounded by diode
        // emulation anyway, and letting a low-current auto-mode tick switch sync rect OFF here
        // would leave the fade-in inert after the gate finally engages.
        if (forcedPwmRequested() && !overwriteFPWM) enable = true;
        if (enable != syncRectEnabled) {
            UART_LOG("Sync rect %s", enable ? "enabled" : "disabled");
        }
        syncRectEnabled = enable;
        if (!enable)
            syncRectMinDuty(true);
    }

    // Core-0 (console) form: only the request; the RT's next pwmPerturb() moves the LS (manual mode runs one per tick).
    // A driver write from here could land after the RT stopped the converter and, on LEDC, restart the LS output.
    void requestSyncRect(bool enable) {
        forcedPwm_(false);
        if (enable != syncRectEnabled) UART_LOG("Sync rect %s", enable ? "enabled" : "disabled");
        syncRectEnabled = enable;
        if (!enable) lsClampCount.fetch_add(1, std::memory_order_relaxed); // voids a manual LS hold
    }

    /**
     * Set rect sync duty cycle to minimum (buck: disable power conduction, just keep the bootstrapping powered for HS drive)
     * Notice that this is only needed if no inductor is connected to the half-bridge, as the inductor will push the
     * switch node voltage until LS diode conducts.
     * Boost converter has a min duty cycle of 0 (HS)
     */
    // keepPump: a boost BF gate pump pulse (rectFloor()) stays; reverse-current responses drop it too
    void syncRectMinDuty(bool keepPump = false) {
        lsClampCount.fetch_add(1, std::memory_order_relaxed);
        manualRect = -1;
        if (!keepPump) setBfPump(false);
        const uint16_t lo = rectFloor();
        if (pwmRect > lo) {
            if (pwmRect > lo + lo / 2) {
                ESP_LOGW("dcdc", "set sync-rect PWM to minimum %hu -> %hu (vRatio=%.3f, pwmMaxLS=%hu)", pwmRect,
                         lo, outInVoltageRatio, pwmRectMax);
            }
            pwmRect = lo;
            drvCommitLsOff(pwmCtrl, pwmRect);
        }
    }

    void shortLs() {
        disable();
        drvShortLs();
        gateEnable.set(true);
    }

    [[nodiscard]] const uint16_t &pwmCounts()  const { return driverPwmMax; }
};
