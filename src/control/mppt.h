#pragma once

#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif


#include <atomic>
#include <cmath>

#include "freertos/FreeRTOS.h"

#include "adc/sampling.h"

#include "tele/telemetry.h"
#include "util.h"

#include "adc/temperature.h"
#include "cooling.h"

#include "converter/buck.h"
#include "pwm/backflow.h"
#include "pwm/lv_pgood.h"
#include "charge/battery.h"
#include "viz/lcd.h"
#include "tracker.h"
#include "peak_scan.h"
#include "solar_day.h"
#include "pd_control.h"
#include "conf/store.h"
#include "metering.h"
#include "charge/charger.h"
#include "lib/plot.h"
#include "lib/mailbox.h"
#include "app_state.h"
#include "math/pv_model.h"
#include "converter/conv_side.h"
#include "out_impedance.h"
#include "converter/rect_cal.h"
#include "selftest/hs_short.h"

bool rectCalPersist(int counts, uint8_t cal); // coil.conf, core 0
#if CONFIG_FUGU_WITH_WIRE_GUARD
void wireGuardConf(const ConfFile &c, WireGuardConf &w); // limits.conf wire_*, throws on bad values
#else
void wireGuardConf(const ConfFile &c); // throws on wire_protect=2
#endif

struct Limits {
    const float Vin_max{};
    const float Vin_min{};

    const float Vout_max{};

    const float Iin_max{}, Ishort{};
    const float Iout_max{};

    const float P_max{};

    const float Temp_max{};

    const float Temp_derate{};

    const bool reverse_current_paranoia{};


    // The per-side hardware ratings are named by side (hv_max/lv_max, hv_i_max/lv_i_max) and mapped
    // to roles by topo (conv_side.h). The old role names throw.
    Limits(const ConfFile &limits, bool boost)
        : Vin_max((rejectLimitRoleKeys(limits, boost), readMappedLimit(limits, "vin_max", boost))),
          Vin_min(limits.getFloat("vin_min")),
          Vout_max(readMappedLimit(limits, "vout_max", boost)),
          Iin_max(readMappedLimit(limits, "iin_max", boost)),
          Ishort(limits.getFloat("iout_short")),
          Iout_max(readMappedLimit(limits, "iout_max", boost)),
          P_max(limits.getFloat("p_max")), Temp_max(limits.getFloat("temp_max", 90.0f)),
          Temp_derate(limits.getFloat("temp_derate")),
          reverse_current_paranoia(limits.getByte("reverse_current_paranoia", 1) != 0) {
        auto chk = [](bool ok, const char *m) {
            if (!ok) throw std::runtime_error(std::string("limits.conf: ") + m);
        };
        chk(std::isfinite(Vin_max) && std::isfinite(Vin_min) && Vin_max > Vin_min,
            boost ? "lv_max (Vin max) must exceed vin_min" : "hv_max (Vin max) must exceed vin_min");
        chk(std::isfinite(Vout_max) && Vout_max > 0.f, "vout_max must be positive finite");
        chk(std::isfinite(Iin_max) && Iin_max > 0.f, "iin_max must be positive finite");
        chk(std::isfinite(Iout_max) && Iout_max > 0.f, "iout_max must be positive finite");
        chk(std::isfinite(Ishort) && Ishort > 0.f, "iout_short must be positive finite");
        chk(std::isfinite(P_max) && P_max > 0.f, "p_max must be positive finite");
        chk(Vin_max * Iin_max > P_max && Vin_max * Iin_max < P_max * 4,
            boost ? "lv_max * lv_i_max (Vin max * Iin max) must lie between p_max and 4 * p_max"
                  : "hv_max * hv_i_max (Vin max * Iin max) must lie between p_max and 4 * p_max");
        chk(std::isfinite(Temp_derate) && std::isfinite(Temp_max) && Temp_derate < Temp_max,
            "temp_derate must be below temp_max");
        chk(std::isfinite(Temp_max) && 20 < Temp_max && Temp_max < 120,
            "temp_max must lie between 20 and 120");
    }

    explicit Limits(const ConfFile &limits) : Limits(limits, readTopoIsBoost("limits.conf")) {}

    Limits() = default;

    Limits(const Limits &lim) = default;

    Limits &operator=(const Limits &right) {
        if (this == &right) return *this;
        this->~Limits();
        new(this) Limits(right);
        return *this;
    }

    //Limits &operator=(const Limits& other) = default;
};


struct TeleConf {
    IPAddress influxdbHost;

    TeleConf() : influxdbHost(0UL) {
    }

    TeleConf(const ConfFile &teleConf) {
        auto host = teleConf.getString("influxdb_host", "");
        influxdbHost = host.empty() ? IPAddress(0UL) : IPAddress(host.c_str());
    }
};

enum class MpptControlMode : uint8_t {
    None = 0,
    CV,
    CC, // = 2
    CP,
    MPPT, // 4
    Sweep,
    Max,
};

enum class PsuSetpointError : uint8_t {
    None = 0,
    OutOfRange,
    TelemetryUnavailable,
    BoostBelowInput,
    OvLimitConflict,
};

enum class PsuCommand : uint8_t {
    None = 0, Enable, DisableMppt, DisableManual, StartSweep, ShortLowSide, EnablePv, CinProbe
};

struct PsuReq {
    float v = NAN, isc = NAN, k = NAN; // v: PSU setpoint or PV Voc
    int32_t rect = -1;
    uint16_t duty = 0;
    bool rebase = false, boot = false, keepBackoff = false; // keep: backoff and CV-floor latch survive a mode change
    bool stop = false; // manual duty 0: PWM off at once, no ramp
    PvShade shade{};
};

struct PvCurve {
    float isc, voc, k;
    bool active;
    PvShade shade;
};


// inline + const char* => single copy in flash .rodata, no per-TU std::string array or global ctor
inline constexpr std::array<const char *, (size_t) MpptControlMode::Max> MpptState2String{
    "N/A",
    "CV",
    "CC",
    "CP",
    "MPPT",
    "SWEEP"
};


template<typename T_NUM, T_NUM max = std::numeric_limits<T_NUM>::max()>
struct MinSampler {
    T_NUM min{max};

    void add(const T_NUM &v) { if (v < min) min = v; }

    void reset() { min = max; }

    bool empty() const { return min == max; }

    const T_NUM &get() const {
        return min;
    }

    T_NUM pop() {
        auto r = get();
        reset();
        return r;
    }
};

/**
 * Implements
 * - Protection of DCDC converter
 * - Voltage and current control loop
 * - MPP global scan
 * - Telemetry
 */
#ifdef FUGU_HOST_SIM
inline void (*g_simShutdownSeam)() = nullptr; // host sim: the task acting inside a shutdown
inline void (*g_simShutdownOffSeam)() = nullptr; // host sim: the same, after the PWM disable
#endif

class MpptController {
    ADC_Sampler &sampler;

public:
    SynchronousConverter &converter;
    LCD &lcd;

private:
    float cntrlValue = 0.0f;

    struct {
        MpptControlMode mode: 3 = MpptControlMode::None;
        bool _limiting: 1 = false; // control limited (no MPPT)
        bool _limReal: 1 = false; // the current limit condition went past its limit
        bool _limPast: 1 = false; // any limiter past its limit this update (rect-cal)
        uint8_t limIdx: 4 = 15;
    } ctrlState;

public:
    //MinSampler<MpptControlMode, MpptControlMode::Max> ctrlModeSampled{};
    MinSampler<uint8_t, 15> limIdxSampled{};
    uint16_t targetDutyCycle = 0; // one-shot ramp target from sweep/MPP (cleared on arrival)
    // Written by console/self-test tasks and consumed by the RT loop. The target itself is the
    // mailbox; PWM hardware remains RT-owned.
    std::atomic<uint16_t> manualTarget{0};
    uint32_t lastVoutSamples = 0; // RT only, edge-detects fresh Vout data for the forced-PWM gate
    uint8_t minPulseCnt = 0; // RT only, fresh Vout samples in a row above the LS min pulse ratio
    bool minPulseFloor = false; // RT only, update() holds Vin above the LS min pulse ratio
    bool minPulseWasExposed = false; // RT only, protect()'s previous minPulseExposed()
    uint8_t ilSamples = 0; // RT only, edge-detects fresh samples of the current the converter's DCM test uses

private:
    bool _sweeping = false; // global scan
    uint32_t _limitSinceMs = 0; // start of the current limit condition
    uint32_t _limitFreeMs = 0; // last tick with a limit other than a touch
    float _limitPert = 0; // duty counts the current limit condition has taken
    float _vOutSlow = NAN; // [V] Vout EWM (kVOutSlowS), follows at once while sweeping


    struct {
        float power = 0;
        float voltage = 0; // Vin EWM, as delayed as the power
        float slope = 0;   // [V/count] Vin fall per duty count there
        uint16_t dutyCycle = 0;
    } maxPowerPoint; // MPP during sweep
    float _sweepVr = NAN; // Vin/Vout at the end of the last sweep with an MPP (its lowest point)

    // sweep verdict, RT: landed power vs the sweep MPP once settled
    uint8_t _svPhase = 0; // 1 landing, 2 settling, 3 return pass, 4 back to a scan's start point, 5 cin probe
    struct {
        float vLo, vHi, rate; // [V] turn points, [counts/s] signed duty slope
        uint32_t t;           // [ms] last turn
        uint16_t passMs, d0;  // target pass time, duty to return to
        uint8_t n: 7;         // legs left
        bool mid: 1;          // first leg, from the start point
    } _cin{};
    uint8_t _svLandTrim = 0; // 1: landing trim pending, 2: verdict
    uint8_t _svFlag = 0;  // 0 none, 1 clean, 2 light changed
    struct {
        uint8_t n: 3 = 0; // consecutive no-MPP sweeps, up to 4
        bool armed: 1 = false; // the running backoff is theirs
        bool open: 1 = false; // Vout outside the battery band during it
        uint8_t inBand: 2 = 0; // ~1 s ticks back in the band
        bool tick: 1 = false;
    } _noMpp;
    float _svLand = 0, _svI = 0; // landed power, input current then
    float _capV = 0; // [V] Vout cap that ended the last sweep while BMS cell data was missing or at no power, 0 none
    uint32_t _svT = 0, _resweepAt = 0, _retryAt = 0; // [ms] settle start, scheduled re-sweep, scheduling of the last one that ran
    void sweepVerdict(uint32_t nowMs, float p, bool ok);
    void scheduleResweep(uint32_t nowMs, uint32_t inMs);
    void capNote(float cap);
    void capResweep(uint32_t nowMs);
    void noMppBatCheck();
    void sweepJudge(float p, float d, bool rescan);
    bool cinStart(const PsuReq &r);
    float cinStep(uint32_t nowMs);

    // A sweep only commits its captured MPP as the operating target above this power. In marginal
    // light (e.g. a dawn cold-start sweep) the "peak" is just noise at near-max duty; committing it
    // strands the converter there until it's driven to the opposite rail. Below it: no target, fall
    // back to normal MPPT / the next periodic re-sweep. MPPT still harvests sub-threshold light.
    static constexpr float SweepMinPowerFrac = 0.002f; // of p_max: 2 W at 1 kW
    static constexpr uint8_t MinPulseDebounce = 4; // fresh Vout samples
    [[nodiscard]] float sweepMinPower() const { return limits.P_max * SweepMinPowerFrac; }

    Plot sweepPlot{};

    time_ms lastTimeProtectPassed = 0;
    time_ms ovPersistSinceMs = 0;
    time_ms boostOpenSinceMs = 0; // boost switching with Vout below Vin: since when (|1), 0 = not now
    time_us _lastPointWrite = 0;
    time_us _backoffUntilUs = 0;
    uint32_t _backoffArmedSec = 0; // length of the running backoff, so a repeat can't extend it
    time_ms psuTripWindowStart = 0;
    std::atomic<uint8_t> psuTripCount{0};
    // PSU/PV mailbox. The command word's tag is the request ticket, its payload the PsuCommand, so
    // a later request cannot make an earlier RT completion wake it. The payload is posted in the
    // same seqlock window as the command, so the RT core never pairs one with another's payload.
    SeqLock<PsuReq> psuReq; // read only along with a posted command
    ReqSlot<8> psuCmd;
    // More than one non-RT producer can wait concurrently. A single "last completed" ticket
    // loses A when B completes before A is scheduled. Keep a bounded result slot per ticket;
    // there are currently at most two producers (console and measure-coil), with ample margin.
    static constexpr size_t PsuResultSlots = 8;
    std::array<std::atomic<uint32_t>, PsuResultSlots> completedPsuResults{};
    portMUX_TYPE psuMailboxMux = portMUX_INITIALIZER_UNLOCKED;
    std::atomic<PsuSetpointError> lastPsuRequestError{PsuSetpointError::None};
    std::atomic<float> publishedPsuSetpoint{NAN};
    // Runtime console setting: both CLI and RT protection read it, so it cannot live in the
    // otherwise single-core charger params object as an ordinary float.
    std::atomic<float> explicitOvLimit{NAN};
    // Published PV curve for non-RT readers (status/OTA/measure-coil); RT is the only writer.
    SeqLock<PvCurve> pvPub{{NAN, NAN, NAN, false, {}}};
    std::atomic<float> pvBaseIsc{NAN}; // last full `pv` Isc, reference for `pv scale`
    unsigned short _teleNumPoints = 0;

    const VIinVout<const Sensor *> &sensors;

    uint32_t postPsuCommand(PsuCommand command, const PsuReq &req = {}) {
        // Producers can be separate tasks on NON_RT_CORE (console, OTA and measure-coil).
        // A plain atomic spin lock can deadlock if a higher-priority producer preempts its
        // owner on that same core. The IDF port mux disables local preemption while owned;
        // the RT consumer never takes it and only observes the seqlock.
        portENTER_CRITICAL(&psuMailboxMux);
        psuReq.begin();
        psuReq.put(req);
        const uint32_t w = psuCmd.post(static_cast<uint8_t>(command));
        psuReq.end();
        portEXIT_CRITICAL(&psuMailboxMux);
        return ReqSlot<8>::tag(w);
    }

    void completePsuCommand(uint32_t ticket, PsuSetpointError error) {
        completedPsuResults[ticket % PsuResultSlots].store(
            (ticket << 8) | static_cast<uint8_t>(error), std::memory_order_release);
    }

    void publishPvState(bool active, float isc, float voc, float k, const PvShade &sh = {}) {
        pvPub.write({isc, voc, k, active, sh});
    }

    void pvDeactivateRt() {
        if (!pvSim.active) return;
        pvSim.active = false;
        publishPvState(false, NAN, NAN, NAN);
    }


    // Gains below are the defaults; converter.conf::ctrl_<name>_{kp,kd,td} override them (begin()).
    // They are not the whole loop gain: update() scales the result into a duty slew rate
    // by a further per-path constant (see kCtrlSlewLimit in mppt.cpp).
    PD_Control VinController{-100, -200, true}; // Vin under-voltage
    PD_Control VoutController{1500, /*100**/ 12 * 1000, true}; // Vout over-voltage  TODO 8k, 10k prevents full sweep
    PD_Control IinController{100, 200, true}; // Iin over-current
    // Fixed control-gain reference [A], independent of the battery's current limit.
    // With normalize=false and both currents scaled by it, gains match the old law at a settled 40 A target.
    static constexpr float IoutCtrlRefA = 40.f;
    PD_Control_SmoothSetpoint IoutCurrentController{200, 400, 200, false}; // Iout over-current, fixed 40 A ref
    PD_Control_SmoothSetpoint powerController{20, 5, 200}; // over-power // TODO PID?
    //PD_Control LoadRegulationCTRL{5, -200, true}; //

public:
    const Sensor *sensorPhysicalI{nullptr};
    const Sensor *sensorPhysicalU{nullptr};
    Tracker tracker{};
    DecisionNoise decNoise{};
    PeakScan scan{};

private:
    uint8_t ledPinSimple = 255;

    uint16_t targetPwmCnt = 0; // config-derived boot duty; cleared on mppt/sweep to allow tracking

    float sweepSpeed = 4.0f; // global-sweep speed (tracker.conf::sweep_speed)
    float sweepPace = 4.0f;  // tracker.conf::sweep_pace, largest sweep speed-up where Vin moves slowly, 1 = off
    float _paceV = 0, _paceVo = 0, _pace = 1, _paceMax = 1, _paceS = 0; // Vin, Vout at the pace anchor, speed-up, bound, Vin fall/count
    float _paceCap = 0, _lagF = 0; // [W] input caps' discharge cIn * Vin * -dVin/dt over the last pace window; [s] filter delay
    uint16_t _paceD = 0;         // duty at the pace anchor
    uint32_t _paceT = 0;         // [us] time at the pace anchor
    float cIn = 1e-3f;           // [F] converter.conf::c_in, input capacitance (sweep slow-down)
    float sweepVerify = 0.1f; // tracker.conf::sweep_verify, 0 = off
    uint16_t sweepInterval = 1800; // tracker.conf::sweep_interval [s]

public:
    Limits limits{};
    TeleConf tele{};
    BatteryCharger charger;
    BackflowDriver bflow{};
    LvPgood lvPgood{};
    SolarEnergyMeter meter{};
    OutputImpedance outZ{};
    TempSensorGPIO_NTC ntc;
    const float *vddPin = nullptr;
    Esp32TempSensor ucTemp;
    Fan fan{};

    float speedScale = 1;

    explicit MpptController(ADC_Sampler &dcdcPwr, const VIinVout<const Sensor *> &sensors,
                            SynchronousConverter &converter, LCD &lcd)
        : sampler(dcdcPwr), converter(converter), lcd(lcd), sensors{sensors},
          charger{} {
    }

    void initSensors(const ConfFile &boardConf) {
        assert_throw(sensors.Vout, "");
        assert_throw(sensors.Iout, "");

        if (sensors.Iout->isVirtual) {
            ESP_LOGI("mppt", "Iout sensor is virtual, using Iin");
            sensorPhysicalI = sensors.Iin;
            sensorPhysicalU = sensors.Vin;
        } else {
            // use Iout by default
            sensorPhysicalI = sensors.Iout;
            sensorPhysicalU = sensors.Vout;
        }
        if (sensorPhysicalI->isVirtual) throw std::runtime_error("no physical I sensor");
        if (sensorPhysicalU->isVirtual) throw std::runtime_error("no physical U sensor");

        ntc.begin(boardConf);
        ucTemp.begin();
        ucTemp.read();
    }

    __attribute__((cold)) void begin(const ConfFile &trackerConf, const ConfFile &boardConf, const ConfFile &converterConf,
               const Limits &limits_, const TeleConf &tele_);

    [[nodiscard]] MpptControlMode getState() const { return ctrlState.mode; }

    // [s] the larger mean delay of the Vin and power filters: median-5 (2 samples), a 2-pass EWM (span - 1)
    // and the ripple comb (L/2)
    [[nodiscard]] float sweepFiltDelay() const {
        auto d = [](const Sensor *s) {
            float fs = s->isVirtual ? 0 : static_cast<const PhysicalSensor *>(s)->notchFs;
            float k = (float) (s->ewm.span() + 1);
            if (s->comb) k += .5f * s->comb->length();
            return fs > 0 ? k / fs : 1.f;
        };
        return std::max(d(sensors.Vin), std::max(d(sensorPhysicalI), d(sensorPhysicalU)));
    }

    // 99 % step settling: 2-pass EWMA 6.64 tau (tau ~ span/2 samples) + median-of-5 delay + the comb's full window
    [[nodiscard]] static float settleMs(const Sensor *s) {
        if (s->isVirtual) return 0;
        float fs = static_cast<const PhysicalSensor *>(s)->notchFs;
        float k = 3320.f * (float) s->ewm.span() + 2000.f;
        if (s->comb) k += 1000.f * (s->comb->length() + 1.f);
        return fs > 0 ? k / fs : 1000.f;
    }

    // the same in samples of s
    [[nodiscard]] static float settleN(const Sensor *s) {
        if (s->isVirtual) return 0;
        float k = 3.32f * (float) s->ewm.span() + 2.f;
        if (s->comb) k += s->comb->length() + 1.f;
        return k;
    }

    [[nodiscard]] float powerSettleMs() const { return std::max(settleMs(sensorPhysicalI), settleMs(sensorPhysicalU)); }

    struct TeleSnap {
        float Ui, Uo, I, P, mcuTemp, ntcTemp;
        uint16_t duty;
        uint8_t mode, limIdx;
    };

    TeleSnap teleSnap() {
        float i = sensorPhysicalI->med3.get();
        return {.Ui = sensors.Vin->med3.get(), .Uo = sensors.Vout->med3.get(), .I = i,
                .P = i * sensorPhysicalU->med3.get(), .mcuTemp = ucTemp.lastFresh(), .ntcTemp = ntc.lastFresh(),
                .duty = (uint16_t) converter.getCtrlOnPwmCnt(),
                .mode = (uint8_t) ctrlState.mode, .limIdx = ctrlState.limIdx};
    }
    [[nodiscard]] bool active() const { return _sweeping or sampler.isCalibrating() or !converter.disabled(); }
    [[nodiscard]] bool isSweeping() const { return _sweeping; }
    [[nodiscard]] bool isProbing() const { return _sweeping || _svPhase != 0 || targetDutyCycle != 0 || scan.active(); }
    [[nodiscard]] const Plot &sweepCurve() const { return sweepPlot; }
    [[nodiscard]] const auto &sweepMpp() const { return maxPowerPoint; }
    [[nodiscard]] uint8_t sweepFlag() const { return _svFlag; }
    [[nodiscard]] float sweepLand() const { return _svLand; }

    // Default backoff blocks startCondition() so MPPT doesn't re-poke pwmPerturb()
    // every tick after a protection trip — otherwise OV/OC violations spam the log
    // and toggle the converter at sample rate (see Vin-OV regression with Voc>Vin_max).
    // Callers that want immediate-recovery semantics (calibration done, user `dc 0`)
    // must pass 0 explicitly. `who` tags the trip path in the backoff log so a
    // stuck post-sweep state names the responsible protect.
    void shutdownDcdc(const char *who, uint32_t backoffSec = 5);

    // Manual override (console `sweep`): drop any pending backoff so the user's
    // intent isn't silently absorbed by a stale trip timer.
    void clearBackoff() {
        _backoffUntilUs = 0;
        _backoffArmedSec = 0;
    }

    // Discard a running scan without committing its MPP. active() stays true while _sweeping is
    // set, so a scan the user overrides (manual PWM) would otherwise keep the state machine in
    // sweep mode until the next `mppt`.
    void abortSweep() {
        _sweeping = false;
        maxPowerPoint = {};
        targetDutyCycle = 0;
        _svPhase = 0;
        scan.reset(wallClockMs());
    }

    // RT, sweeping, per pwmCtrlMax/128 counts or Voc/256 of Vin: speed-up 1.._paceMax where Vin moved less than Voc
    // per pwmCtrlMax counts (the knee past the MPP is steeper and keeps 1); 1 at most while Vout moves by 1/256 of
    // itself (no battery: the ramp charges the output caps, which reads as power). Slow-down to 1/32 where the input
    // caps' discharge cIn * Vin * |dVin/dt|, which reads as power too, exceeds 5 % of the power p.
    __attribute__((always_inline)) void sweepPaceUpdate(float p) {
        const uint16_t d = converter.getCtrlOnPwmCnt();
        const float v = sensors.Vin->ewm.avg.get(), dv = _paceV - v;
        if (d < _paceD + converter.pwmCtrlMax / 128 + 1 && std::fabs(dv) * 256 < scan.voc) return;
        const auto t = (uint32_t) wallClockUs();
        const float vo = sensors.Vout->ewm.avg.get(), cap = cIn * v * std::max(0.f, dv) * 1e6f / (float) std::max<uint32_t>(t - _paceT, 1000);
        float pace = _paceMax;
        if (d > _paceD) {
            const float num = scan.voc * (float) (d - _paceD), den = std::fabs(dv) * (float) converter.pwmCtrlMax;
            _paceS = dv / (float) (d - _paceD);
            if (den * pace > num) pace = std::max(1.f, num / den);
        }
        if (std::fabs(vo - _paceVo) * 256 > vo) pace = std::min(1.f, pace);
        if (p >= sweepMinPower() && cap * 20 > p) pace = std::min(pace, std::max(1 / 32.f, _pace * p / (20 * cap)));
        _pace = pace, _paceCap = cap, _paceV = v, _paceVo = vo, _paceD = d, _paceT = t;
    }

    // Vin lower limit; minPulse: also above the LS min pulse ratio (buck DCM start ratio)
    [[nodiscard]] __attribute__((always_inline)) float vinFloor(bool minPulse) const {
        return minPulse && !converter.boost()
                   ? std::max(limits.Vin_min, sensors.Vout->ewm.avg.get() / converter.minPulseRatioMax(true))
                   : limits.Vin_min;
    }

    // Break a CV-floor lockup in place (no reboot): release the charger's Vout pinning and reset the
    // Vout controller + limit/target state so normal MPPT can climb again. Returns true if the
    // charger pin actually moved (i.e. there was a latch to clear).
    bool releaseCvFloorLatch(const char *why) {
        bool changed = charger.releaseVoutPinning(why);
        VoutController.reset();
        ctrlState._limiting = false;
        _limitPert = 0;
        ctrlState.limIdx = 15;
        if (ctrlState.mode == MpptControlMode::CV) ctrlState.mode = MpptControlMode::None;
        targetDutyCycle = 0;
        if (_svPhase == 4) _svPhase = 0;
        clearBackoff();
        return changed;
    }

    [[nodiscard]] bool inBackoff() const { return wallClockUs() < _backoffUntilUs; }
    [[nodiscard]] bool noMppBackoff() const { return _noMpp.armed && inBackoff(); }
    // Vout cap that cut the last sweep into a still-active no-MPP backoff, 0 if none.
    [[nodiscard]] float noMppVoutCap() const { return noMppBackoff() ? _capV : 0.f; }

    [[nodiscard]] float boardPowerSupplyVoltage() const {
        constexpr auto diodeFwdVoltage = 0.3f;
        return std::max(sensors.Vin->last, sensors.Vout->last) - diodeFwdVoltage;
    }

    [[nodiscard]] bool boardPowerSupplyUnderVoltage(bool start = false) const {
        if (isnan(sensors.Vin->last) || isnan(sensors.Vout->last))
            return false;
        return boardPowerSupplyVoltage() < (start ? 9.5f : 9.f);
    }

    // Buck start gates: the lower of the EWM and the median, as update() holds Vin with the median and the despike lets
    // the EWM lead it on a step
    [[nodiscard]] float vinStart() const { return std::fmin(sensors.Vin->ewm.avg.get(), sensors.Vin->med3.get()); }
    // Vin-Vout start gate: buck input above the output, boost input below it
    [[nodiscard]] bool vinStartOk() const {
        return converter.boost() ? sensors.Vin->ewm.avg.get() < sensors.Vout->ewm.avg.get() + 1
                                 : vinStart() > sensors.Vout->ewm.avg.get() + 1;
    }

    // buck: a start at output vOut would run the LS min pulse above the start ratio
    [[nodiscard]] bool minPulseStartBlocked(float vOut) const {
        return !converter.boost() && !(vOut < vinStart() * converter.minPulseRatioMax(true));
    }

    // A fitted sensor without a valid reading; an unfitted one never counts as stale.
    [[nodiscard]] bool tempStale() const {
        return (ntc.fitted() && !ntc.fresh()) || (ucTemp.fitted() && !ucTemp.fresh());
    }

    // Core 0, every loop pass: re-reads a stale fitted sensor every 100 ms instead of every lfPeriod, so
    // a fresh sensor (e.g. the NTC once the sampler has data) unblocks the start without delay.
    void tempPollStale(time_us nowUs) {
        static time_us lastUs = 0;
        if (nowUs - lastUs < 100000) return;
        lastUs = nowUs;
        if (ntc.fitted() && !ntc.fresh()) ntc.read(false);
        if (ucTemp.fitted() && !ucTemp.fresh()) ucTemp.read(false);
    }

    // Fan tick, run from the LF loop so it also covers manual and idle/off states. The die sensor always
    // stands in, so a hot die is cooled even when a fitted NTC is invalid.
    void updateFan() {
        const float power = (sensorPhysicalI && sensorPhysicalU)
                                ? sensorPhysicalI->ewm.avg.get() * sensorPhysicalU->ewm.avg.get()
                                : 0.f;
        fan.fanUpdateTemp(fmaxf(ntc.lastFresh(), ucTemp.lastFresh()), power);
    }

    // Temperature start gate, 3 °C below the trip level
    [[nodiscard]] const char *tempStartBlock() const {
        if (tempStale()) return "temp-stale";
        if (ntc.last() > limits.Temp_max - 3 || !(ucTemp.last() < limits.Temp_max - 3)) return "temp";
        return nullptr;
    }

    // A reset filter (calibration end, ADC restart) reads NaN until its median window refills
    [[nodiscard]] bool filtersEmpty() const {
        for (const Sensor *s: {sensors.Vin, sensors.Vout, sensors.Iin, sensors.Iout})
            if (!std::isfinite(s->med3.get()) || !std::isfinite(s->ewm.avg.get())) return true;
        return false;
    }

    // First startCondition() clause currently blocking a start, or nullptr if clear.
    // Single source of truth for startCondition(); also logged while idle in START.
    [[nodiscard]] __attribute__((noinline)) const char *startBlockReason() const; // no split part: rt_iram*.lf maps it whole

    static const char kIdleBlock[]; // one object: callers compare the pointer across translation units

    [[nodiscard]] bool startCondition() const { return startBlockReason() == nullptr; }

    // core 0, every lfPeriod: vout_max=auto pack detection until it succeeds
    void batDetectLf();
    [[nodiscard]] bool awaitingPack() const { return charger.params.awaitingDetect() || redetectReq.load(); }

    // RT start gates: startBlockReason(); a start refused only by the idle profile asks it to leave
    const char *startBlockReasonRt() {
        if (_noMpp.armed) noMppBatCheck();
        const char *r = startBlockReason();
        if (r == kIdleBlock) converter.wantStart();
        return r;
    }

    bool protectLf(bool ignoreUV);

    bool protect(bool ignoreUV);


    /**
     * Start a global MPPT scan.
     */
    void startSweep();

    // Called from the console task (core 0). Stores the target only; the RT loop
    // ramps pwmCtrl on core 1 — keeps all PWM writes on one core so a concurrent
    // disable() can't race an in-flight ledc_update_duty (LEDC has no force-low latch).
    void setManualTarget(uint16_t duty) {
        if (duty > converter.pwmCtrlMax) duty = converter.pwmCtrlMax;
        manualTarget = duty;
    }

    // Drop the config-derived boot duty cap so update() resumes normal MPPT tracking.
    void clearBootTarget() { targetPwmCnt = 0; }

    // RT-CORE ONLY. Applies a queued `pwm-freq` change and carries the duty state that lives HERE
    // through it. manualTarget, the boot duty cap, the one-shot ramp target and the tracker's
    // captured MPP are all raw PWM counts: rescaling only the converter would leave the very next
    // control tick ramping back toward a count that no longer means the same duty — on a bench in
    // manual PWM that undoes the frequency change's operating point within milliseconds.
    void applyPendingPwmFreqRt() {
        const float r = converter.applyPendingPwmFreqRt();
        if (!(r > 0.f)) {
            converter.ackPendingPwmFreqRt();
            return;
        }
        RT_COLD(
        const uint16_t hi = converter.pwmCtrlMax;
        auto rescale = [r, hi](uint16_t v) {
            return (uint16_t) std::min<int32_t>(std::lround((float) v * r), hi);
        };
        manualTarget.store(rescale(manualTarget.load(std::memory_order_relaxed)),
                           std::memory_order_relaxed);
        targetPwmCnt = rescale(targetPwmCnt);
        targetDutyCycle = rescale(targetDutyCycle);
        // Rescaled, not cleared: the operating point is preserved across the change, so a captured
        // MPP is still the same physical point — only its count changed. Clearing it would send a
        // sweep-driven fade to duty 0. There are TWO captures and both are raw counts: the tracker's
        // (P&O) and this class's own sweep capture, which _stopSweep() commits as targetDutyCycle.
        tracker.maxPowerPoint.dutyCycle = rescale(tracker.maxPowerPoint.dutyCycle);
        maxPowerPoint.dutyCycle = rescale(maxPowerPoint.dutyCycle);
        _cin.d0 = rescale(_cin.d0), _cin.rate *= r;
        // Last: the console returns as soon as this lands, and the next command it dispatches must
        // find every count already in the new period's scale.
        converter.ackPendingPwmFreqRt();
        );
    }

    // One-shot automatic ramp target (consumed by update() sweep/MPP fade path).
    void setAutoRampTarget(uint16_t duty) {
        if (duty > converter.pwmCtrlMax) duty = converter.pwmCtrlMax;
        targetDutyCycle = duty;
    }

    float psuVsetpoint = NAN; // PSU CV setpoint (V); NAN = not commanded
    // OV base held over a downward PSU retarget: the old setpoint (or the measured Vout, if
    // higher) until Vout has come down into the new band. Without it `psu 20` from 49 V
    // derives a 30 V threshold at once and trips Vout-OV on the converter's own output.
    float psuOvHoldBase = NAN;
    // Downward PSU retarget slews psuVsetpoint toward psuTarget at psuSlewDownVps
    // (converter.conf::psu_slew_down). A step lets the CV loop pull the output down as fast as
    // forced PWM allows, and a boost returns that charge to its INPUT: fboost, unloaded, 49 -> 20 V
    // pumped its 10 V bench-supply rail to 19.8 V and latched psu-setpoint-infeasible (2026-10-09).
    // Upward: psuSlewUpVps (psu_slew_up, 0 = immediate), from the measured Vout. An unloaded output is
    // an integrator the converter cannot discharge: on a step the duty winds up while the caps charge
    // and the energy in flight overshoots (boost 32 -> 40 V into 1.2 mF: 41.2 V, the 1.03x OV trip).
    float psuTarget = NAN;
    float psuSlewDownVps = 2.0f, psuSlewUpVps = 0;
    std::atomic<bool> psuEscalated{false};
    std::atomic<bool> psuLatched{false};

    HsShortGuard hsGuard{};
    HsClampArm hsArm{};
    std::atomic<uint8_t> hsFault{0};
    std::atomic<char> hsWhy{0};
    std::atomic<bool> hsClearReq{false};
    std::atomic<bool> redetectReq{false}; // vout_max=auto: core 1 asks batDetectLf() to clear the pack
    float hsI0 = 0;
    uint32_t hsClampMs = 0, hsRampUs = 0, hsRampPos = 0; // ramp: last step, position (µs)
    uint8_t hsRise = 0;
    uint32_t hsRampCnt = 0;
    std::atomic<bool> hsClampUnsafe{false}; // a clamp met battery current: disarmed until a fresh blocks pass (persisted)
    void hsLatchRt(uint32_t nowMs, float i, char why);
    void hsClearRt();
    void hsPendingRt(uint32_t nowMs, float i);
    void hsRampRt(uint32_t nowMs);
    void hsGatesOffRt(const char *why);
    void bfTestRt();
    // Boost: pump the BF gate with HS pulses while sync rect is off, only with the HV side between a short (< 3 V,
    // also on the last two samples: the ewm lags a collapse) and the LV side - 1 V
    void bfPumpUpdate() {
        const Sensor &h = *sensors.Vout;
        const float vh = h.ewm.avg.get();
        converter.setBfPump(converter.boost() && bflow.state() && !converter.syncRectEnabled_() && vh > 3.f &&
                            h.last > 3.f && h.previous > 3.f && vh < sensors.Vin->ewm.avg.get() - 1.f);
    }
    void bfToggleRt(uint8_t m);
    void bfTestStopRt();

    // PV-sim (solar-array-simulator): the output follows the panel curve V = f(Iout).
    // RT-owned; while active, psuVsetpoint is advanced along the curve each tick
    // (pvAdvanceSetpoint) instead of being a constant. slewVps/iout span are boot-config
    // (begin(), before the RT loop runs).
    struct {
        bool active = false;
        PvModel model{};
        PvShade shade{};
        float slewVps = 200.f;
        EWMA<float> iout{16};
        float iLim = INFINITY; // Iout limit from the curve
    } pvSim;

    void setPsuSetpoint(float v);
    // Upward ramp start: Vout, in a boost not below Vin + headroom (it cannot regulate under its input)
    [[nodiscard]] float psuRampStart(float vout) const {
        return converter.boost() && sensors.Vin ? std::fmax(vout, sensors.Vin->ewm.avg.get() + BoostHeadroomV) : vout;
    }

    // RT-only, plain PSU: advance psuVsetpoint one tick toward psuTarget.
    __attribute__((always_inline)) void psuAdvanceSetpoint(float dt) {
        if (!(psuVsetpoint != psuTarget) || !std::isfinite(psuTarget)) return;
        dt = std::min(dt > 0 ? dt : 6e-4f, 0.01f); // same stale-dt clamp as pvAdvanceSetpoint
        psuVsetpoint = psuVsetpoint > psuTarget ? std::max(psuTarget, psuVsetpoint - psuSlewDownVps * dt)
                                                : std::min(psuTarget, psuVsetpoint + psuSlewUpVps * dt);
        publishedPsuSetpoint.store(psuVsetpoint, std::memory_order_release);
    }

    // RT, PSU cold start: backflow switch on, the upward ramp restarts from Vout (a trip or backoff left it lower)
    void psuArm() {
        bflow.enable(true);
        const float v = psuRampStart(sensors.Vout->med3.get());
        if (!pvSim.active && psuSlewUpVps > 0 && v < psuVsetpoint) {
            psuVsetpoint = v;
            publishedPsuSetpoint.store(v, std::memory_order_release);
            VoutController.reset();
        }
        converter.pwmPerturb(1);
    }

    // Shared boost headroom: setpoint feasibility gate and the PV-sim curve floor.
    static constexpr float BoostHeadroomV = 0.5f;

    static PsuSetpointError validatePsuSetpoint(float requested, float voutMax, bool boost,
                                                float vin, float explicitOvLimit) {
        if (!std::isfinite(requested) || requested <= 0 || requested > voutMax)
            return PsuSetpointError::OutOfRange;
        // An explicit OV threshold is a hard protection setting, not a second CV target. Leave
        // the same 2% approach margin startBlockReason() uses so the requested operating point
        // cannot be inside the trip band by construction.
        if (std::isfinite(explicitOvLimit) && explicitOvLimit > 0
            && requested >= 0.98f * explicitOvLimit)
            return PsuSetpointError::OvLimitConflict;
        // A boost can regulate only ABOVE its input. Unknown Vin is not evidence that the
        // setpoint is feasible; entry waits for a fresh sample and rejects an unusable one.
        if (boost && !std::isfinite(vin))
            return PsuSetpointError::TelemetryUnavailable;
        if (boost && requested <= vin + BoostHeadroomV)
            return PsuSetpointError::BoostBelowInput;
        return PsuSetpointError::None;
    }

    [[nodiscard]] uint32_t queuePsuSetpoint(float v, bool bootRequest = false) {
        const auto precheck = validatePsuSetpoint(v, limits.Vout_max, false, NAN,
                                                  getExplicitOvLimit());
        if (precheck != PsuSetpointError::None) {
            lastPsuRequestError.store(precheck, std::memory_order_relaxed);
            return 0;
        }
        PsuReq r;
        r.v = v;
        r.boot = bootRequest;
        return postPsuCommand(PsuCommand::Enable, r);
    }

    [[nodiscard]] bool requestPsuSetpoint(float v, bool bootRequest = false) {
        return queuePsuSetpoint(v, bootRequest) != 0;
    }

    // The alpha family degenerates below k=0.5 (solver floors, ~linear curve) and k→1 is
    // pathological, hence the narrower range than vconv's model.
    [[nodiscard]] static bool validPvParams(float isc, float voc, float k) {
        return std::isfinite(isc) && isc > 0 && std::isfinite(voc) && voc > 0
               && std::isfinite(k) && k >= 0.5f && k <= 0.95f;
    }

    // rebase=false (`pv scale`) keeps pvBaseIsc as the reference for later scales.
    [[nodiscard]] uint32_t queuePvCurve(float isc, float voc, float k,
                                        bool bootRequest = false, bool rebase = true,
                                        const PvShade &shade = {}) {
        if (!validPvParams(isc, voc, k)) {
            lastPsuRequestError.store(PsuSetpointError::OutOfRange, std::memory_order_relaxed);
            return 0;
        }
        const auto precheck = validatePsuSetpoint(voc, limits.Vout_max, false, NAN,
                                                  getExplicitOvLimit());
        if (precheck != PsuSetpointError::None) {
            lastPsuRequestError.store(precheck, std::memory_order_relaxed);
            return 0;
        }
        PsuReq r;
        r.v = voc;
        r.isc = isc;
        r.k = k;
        // The base is committed by the RT consumer on success — a producer-side store would
        // survive an RT-side rejection and corrupt a later `pv scale`.
        r.rebase = rebase;
        r.boot = bootRequest;
        r.shade = shade;
        return postPsuCommand(PsuCommand::EnablePv, r);
    }

    // Coherent read of the published curve. Returns active; outputs are NAN when never set.
    // Callers are non-RT tasks (console/OTA/measure-coil). Bounded retry with a yield: an odd
    // seq can persist for a whole interrupt on the RT core, so spin briefly, then sleep-retry;
    // the final fallback (possibly-mixed read) only fires if RT died mid-publish — better than
    // wedging the caller forever.
    bool getPvCurve(float &isc, float &voc, float &k, PvShade *shade = nullptr) const {
        PvCurve c;
        bool ok = false;
        for (int tries = 0; tries < 64 && !ok; ++tries) {
            if (tries >= 8) vTaskDelay(1);
            ok = pvPub.tryRead(c);
        }
        if (!ok) c = pvPub.get();
        isc = c.isc;
        voc = c.voc;
        k = c.k;
        if (shade) *shade = c.shade;
        return c.active;
    }

    [[nodiscard]] bool isPvActive() const { return pvPub.get().active; }
    [[nodiscard]] float getPvBaseIsc() const {
        return pvBaseIsc.load(std::memory_order_relaxed);
    }

    [[nodiscard]] uint32_t requestPsuOff(bool keepBackoff = false) {
        PsuReq r;
        r.keepBackoff = keepBackoff;
        return postPsuCommand(PsuCommand::DisableMppt, r);
    }

    [[nodiscard]] uint32_t requestPsuManual(uint16_t duty, int manualRect, bool keepBackoff = false, bool stop = false) {
        PsuReq r;
        r.duty = duty;
        r.rect = manualRect;
        r.keepBackoff = keepBackoff;
        r.stop = stop;
        return postPsuCommand(PsuCommand::DisableManual, r);
    }

    [[nodiscard]] uint32_t requestPsuSweep() { return postPsuCommand(PsuCommand::StartSweep); }

    // input-capacitance probe: Vin ramps +-dv around the operating point, passes of passMs each
    [[nodiscard]] uint32_t requestCinProbe(uint8_t passes, uint16_t passMs, float dv) {
        PsuReq r;
        r.duty = passes, r.k = passMs, r.v = dv;
        return postPsuCommand(PsuCommand::CinProbe, r);
    }

    [[nodiscard]] uint32_t requestPsuShortLowSide() { return postPsuCommand(PsuCommand::ShortLowSide); }

    [[nodiscard]] bool hasPendingPsuCommand() const { return !psuCmd.idle(); }
    [[nodiscard]] bool isPsuCommandDone(uint32_t ticket) const {
        if (ticket == 0) return false;
        return (completedPsuResults[ticket % PsuResultSlots].load(std::memory_order_acquire) >> 8)
               == ticket;
    }
    [[nodiscard]] PsuSetpointError getPsuCommandError(uint32_t ticket) const {
        if (ticket == 0) return lastPsuRequestError.load(std::memory_order_relaxed);
        const uint32_t result =
            completedPsuResults[ticket % PsuResultSlots].load(std::memory_order_acquire);
        return (result >> 8) == ticket
               ? static_cast<PsuSetpointError>(result & 0xffu)
               : PsuSetpointError::None;
    }
    bool cancelPsuCommand(uint32_t ticket) {
        const uint32_t w = psuCmd.peek();
        return w && ReqSlot<8>::tag(w) == ticket && psuCmd.clear(w);
    }
    [[nodiscard]] float getPsuSetpoint() const {
        return publishedPsuSetpoint.load(std::memory_order_acquire);
    }
    [[nodiscard]] float getExplicitOvLimit() const {
        return explicitOvLimit.load(std::memory_order_acquire);
    }
    void setExplicitOvLimit(float v) {
        explicitOvLimit.store(v, std::memory_order_release);
    }
    [[nodiscard]] float getRequestedPsuSetpoint() const {
        const auto command = static_cast<PsuCommand>(ReqSlot<8>::payload(psuCmd.peek()));
        if (command == PsuCommand::Enable || command == PsuCommand::EnablePv)
            return psuReq.get().v;
        // PV-sim active: the commanded top of the curve, not the moving setpoint — `ovset`
        // validates against this, and an OV limit inside (moving-Vset, Voc) would latch.
        const PvCurve c = pvPub.get();
        if (c.active) return c.voc;
        return std::fmax(getPsuSetpoint(), psuTarget); // an upward ramp: its target
    }
    [[nodiscard]] uint16_t getManualTarget() const {
        return manualTarget.load(std::memory_order_relaxed);
    }

    // RT-CORE ONLY. Console code posts a mailbox command; this is the single writer for the
    // controller resets, trip counters, sweep/backoff state and PSU setpoint transition.
    void applyPendingPsuCommandRt(bool freshTelemetry = true) {
        if (psuCmd.peek()) applyPendingPsuCommandSlow(freshTelemetry);
    }

    __attribute__((noinline, cold)) void applyPendingPsuCommandSlow(bool freshTelemetry);

    // RT-only, PV-sim active: advance psuVsetpoint one tick along the curve.
    // No controller reset (a per-tick reset would kill the Vout PD's derivative).
    void pvAdvanceSetpoint(float iout, float vin, float vout, float dt); // vin: floor vin + BoostHeadroomV, NAN = none

    [[nodiscard]] PsuSetpointError getLastPsuRequestError() const {
        return lastPsuRequestError.load(std::memory_order_relaxed);
    }

    [[nodiscard]] PsuSetpointError currentPsuFeasibility() const;

    void psuResetTripState() {
        psuTripCount.store(0, std::memory_order_relaxed);
        psuTripWindowStart = 0;
        psuEscalated = false;
        psuLatched = false;
    }

    [[nodiscard]] uint8_t getPsuTripCount() const {
        return psuTripCount.load(std::memory_order_relaxed);
    }
    [[nodiscard]] bool isPsuEscalated() const {
        return psuEscalated.load(std::memory_order_relaxed);
    }
    [[nodiscard]] bool isPsuLatched() const {
        return psuLatched.load(std::memory_order_relaxed);
    }

    [[nodiscard]] bool bmsCutoff() const {
        if (converter.disabled() || converter.boost() || g_app.psuMode() || !charger.params.haveVbatMax())
            return false;
        return bmsCutoffSignature(sensors.Iout->med3.get(), sensors.Iout->ewm.avg.get(),
                                  std::max(1.f, limits.Iout_max * 0.05f),
                                  sensors.Vout->med3.get(), sensors.Vout->ewm.avg.get(),
                                  charger.params.Vbat_max * 0.02f,
                                  sensors.Vin->med3.get(), sensors.Vin->ewm.avg.get());
    }

    [[nodiscard]] float computeOvThreshold() const;

    struct CVP {
        MpptControlMode mode;
        PD_Control &crtl;

        struct {
            float actual, target;
        };
    };


    /**
     * Stops MPPT scan and set duty cycle to captured MPP
     * @param controlMode
     */
    void _stopSweep(MpptControlMode controlMode, int limIdx, CVP *limCtrl);

    void telemetry();

    // HS-short checks (selftest/hs_short.h): RT, once per new sample
    void hsShortRt(uint32_t nowMs);
    void hsClear() { hsClearReq.store(true, std::memory_order_release); }
    // latched: LS clamped on, all gates off, gates off until Vin stays low (clamp pending), LS width ramp
    static constexpr uint8_t HsClamped = 1, HsOff = 2, HsPending = 3, HsRamp = 4;
    // 0 none, else one of the latched states above
    [[nodiscard]] uint8_t hsFaultState() const { return hsFault.load(std::memory_order_relaxed); }
    // pending: how long Vin has been below HsClampArm::VinMax (RT-written, approximate from core 0)
    [[nodiscard]] uint32_t hsPendingHeldMs(uint32_t nowMs) const { return hsArm.heldMs(nowMs); }
    // I idle current, V idle voltage, P restored at boot
    [[nodiscard]] char hsFaultWhy() const { return hsWhy.load(std::memory_order_relaxed); }
    [[nodiscard]] float hsZero() const { return hsGuard.zero; }
    // before the RT task: a latch persisted across the reboot, gates off
    void hsRestore() {
        hsGuard.latched = true;
        hsWhy = 'P';
        hsFault = 2;
        bflow.lockOff.fetch_or(BackflowDriver::LockHsShort);
        converter.inhibitStart(true, SynchronousConverter::InhibitHs);
    }

    // board.conf: bflow_bat=1 declares a backflow switch between the converter output and the battery with the
    // current sensor on the battery side (idle HS check, `selftest bflow`); hs_clamp=1 opts into the LS clamp
    bool bfBat = false, hsClampConf = false;
    [[nodiscard]] bool hsIdleCheck() const { return bfBat && bflow && !converter.boost() && sensorPhysicalI == sensors.Iout; }
    // the physical current sensor reads below -1 A: a signed ADC, or (rising transform) raw 0 maps below -1 A
    // after the learnt zero. A falling transform's floor depends on the ADC's full scale: counted unidirectional
    [[nodiscard]] bool batIBipolar() const {
        const auto *s = static_cast<const PhysicalSensor *>(sensorPhysicalI);
        if (s->adc->bipolar(s->params.adcCh)) return true;
        const float ofs = s->params.calibrationConstraints.calibrateOffset && std::isfinite(s->calibrationAvg)
                              ? s->calibrationAvg : 0.f;
        return s->params.transform.factor > 0 && s->params.transform.apply(0.f) - ofs < -1.f;
    }
    std::atomic<bool> bfRecent{false}; // blocks phase of `selftest bflow` passed within 36 h (written by core 0)
    std::atomic<bool> bfFail{false};   // latched `selftest bflow` failure
    void bfFailSet(bool on) {
        bfFail.store(on);
        converter.inhibitStart(on, SynchronousConverter::InhibitBf);
    }
    // byVoltage: the latch did not judge a current, so an unlearnt zero does not matter
    [[nodiscard]] bool hsClampAllowed(bool byVoltage) const {
        return hsClampConf && hsIdleCheck() && batIBipolar() && !g_app.psuMode() &&
               !hsClampUnsafe.load(std::memory_order_relaxed) &&
               !bfFail.load(std::memory_order_relaxed) &&
               (byVoltage || std::isfinite(hsGuard.zero)) && bfRecent.load(std::memory_order_relaxed);
    }
    [[nodiscard]] bool limiting() const { return ctrlState._limiting; }

    // `selftest bflow` RT side (selftest/bflow_test.cpp)
    // toggle variant: BfToggle the RT owns the switch, BfOn wanted on; BfFloor trip below iFloor with the switch on,
    // and on D Vin < Vout - 0.3 V; BfNoBat: the LS at its minimum until Vout reaches vProof, then BfEngage; trip on
    // |I| > 0.5 A, Vin > vinMax or (switch on, engaged) D Vin < Vout - 1 V
    static constexpr uint8_t BfBlocks = 1, BfConducts = 2, BfEngage = 4, BfStop = 8, BfFloor = 16, BfToggle = 32,
                             BfOn = 64, BfNoBat = 128;
    struct {
        std::atomic<uint8_t> mode{0};
        std::atomic<bool> tripped{false};
        float iMin = INFINITY, i = NAN, vin = NAN, vout = NAN, d = NAN; // trip record
        float iFloor = 0, vinMax = 0, vProof = 0; // vProof: no battery, Vout that proves it follows the duty
        float iMax = INFINITY; // conducts, before BfEngage: stop above this forward current
        uint8_t floorHold = 0, holdN = 0, iSeen = 0; // fresh current samples before iFloor applies after a turn-on
        uint8_t why = 0; // toggle trip: 1 floor, 2 D Vin below Vout, 3 no-battery current, 4 Vin rose; 5 above iMax
    } bfTest;
    // measure-coil: Iout zero (set only with sensorPhysicalI == Iout), NAN: off, INFINITY: cancelled by a shutdown
    // (manual duty 0 until the task ends); the RT closes BF on forward current (with sync rect if mcSyncRect),
    // opens it with the converter off; -INFINITY: boost precharge (a shutdown cancels it), the RT keeps the converter
    // off while Vout > Vin - 3
    std::atomic<float> mcBfZero{NAN};
    std::atomic<bool> mcSyncRect{false};

    time_us lastUs = 0;

    void update(); // normal update
    void updateManual(); // manual mode

    // rect_offset self-calibration and backstop (rect_cal.h)
    RectCalCtl<SynchronousConverter> rectCal{};

    RectCalIn rectCalIn(uint32_t nowUs) const {
        return {nowUs, sensors.Vin->last, sensors.Vout->last, sensors.Iout->last, sensors.Vin->ewm.avg.get(),
                sensors.Vout->ewm.avg.get(), sensors.Iout->ewm.avg.get(), sensorPhysicalI->ewm.avg.get(),
                fminf(sensorPhysicalI->ewm.avg.get(), std::max(sensorPhysicalI->last, sensorPhysicalI->previous)),
                g_app.opMode.load() == OpMode::Mppt && !sampler.isCalibrating(), _sweeping || scan.active() || _svPhase == 5, bflow.state(),
                ctrlState._limPast || (ctrlState._limiting && ctrlState._limReal), !sensors.Iout->isVirtual, limits.Vin_max};
    }

    // RT, once per new sample, before protect()
    void rectCalRt() {
        if (!sensorPhysicalI) return;
        if (const uint16_t hs = rectCal.rt(converter, rectCalIn((uint32_t) wallClockUs()))) setAutoRampTarget(hs);
    }

    void rectCalLf(); // core 0
    void scanLf(bool flashSafe); // core 0
    // Core 0: count time per mode in the current solar day, retained across a restart in RTC memory.
    enum ModeBucket : uint8_t { MtOff, MtSweep, MtMppt, MtLow, MtIlim, MtDerate, MtCv, MtFloat, MtNum };
    static constexpr const char *modeBucketNames[MtNum]{"off", "sweep", "mppt", "low", "ilim", "derate", "cv", "float"};
    [[nodiscard]] std::optional<bool> solarInput() const;
    void modeTimeLf(uint32_t nowMs, std::time_t now, std::optional<bool> pv,
                    SolarNightSample rtc = {}, SolarNightRtc *night = nullptr);

    [[nodiscard]] static const uint32_t *modeTimeMs();
#ifdef FUGU_HOST_SIM
    void modeTimeLf(uint32_t nowMs) { modeTimeLf(nowMs, std::time(nullptr), solarInput()); }
    void modeTimeBoot(bool rtcLost); // host sim: a restart, with or without the RTC copy
#endif
    void scanSave();             // core 0, flash write safe

private:
    SolarDayClock _modeDay;
    uint32_t _modeLastMs = 0;
    bool _modeStarted = false;
    bool _modeWasUndated = false;

    // RT: in update() after protect() and the limiters; true while the run holds HS/LS.
    __attribute__((always_inline)) bool rectCalHold(const time_us &nowUs) {
        if (!sensorPhysicalI || !rectCal.cal.running()) return false;
        uint16_t hs;
        const bool held = rectCal.hold(converter, rectCalIn((uint32_t) nowUs), hs);
        if (hs) setAutoRampTarget(hs);
        return held;
    }
};
