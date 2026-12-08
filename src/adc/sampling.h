#pragma once

//#include <utility>
#include <utility>
#include <vector>
#include <string>
#include <functional>
#include <cassert>
#include <atomic>

#include <esp_log.h>
#include <esp_attr.h> // IRAM_ATTR

#include "adc.h"
#include "math/statmath.h"
#include "util.h"
#include "rt/rt.h"

#include "tele/scope.h"
#include "math/notch.h"
#include "math/noise.h"
#include "math/ripple_freq.h"
#include "math/ripple_comb.h"


struct LinearTransform {
    float factor;
    float midpoint;

    inline float apply(float x) const { return (x - midpoint) * factor; }

    inline float apply_inverse(float y) const { return (y / factor) + midpoint; }

    //const static LinearTransform Identity;
};

struct CalibrationConstraints {
    float maxAbsValue;
    float maxStddev;

    bool calibrateOffset;
};

/*struct _SensorCalibrationState {
    std::vector<float> acc{};
    std::vector<uint32_t> num {};
};*/

struct SensorParams {
    const uint8_t adcCh;
    const LinearTransform transform;
    //uint16_t ewmaSpan;
    CalibrationConstraints calibrationConstraints;
    const char *teleName; // a literal: flash pointers survive RT-core logs during flash ops
    char unit;
    /**
     * Whether to capture each ADC conversion. Can produce a lot of networking data
     */
    bool rawTelemetry;
    //uint16_t filtLen;
};

struct Sensor {
    const SensorParams params;

    float last = NAN, lastRaw = NAN;
    float previous = NAN;
    uint32_t numSamples = 0;
    NotchFilter *notchFilter = nullptr; // filter 50/60 Hz inverter noise
    RippleComb<24> *comb = nullptr; // one-ripple-period moving average after the notch (ripple_filter comb|both)
    RunningMedian5<float> med3{}; // filter burst noise
    AdaptiveNoiseFilter anf{};
    inline static bool anfEnabled = false; // diagnostics-only; kept out of the RT path unless `anf on`
    // Decision-based ("glitch-safe") median: the unconditional median-of-5 rejects sparse glitches
    // but UNDER-READS a current that draws dense periodic pulses (a cheap inverter), discarding real
    // charge -> ~5% low power. When despikeK > 0 the sample passes through unchanged unless it is an
    // extreme outlier (|v-median| > despikeK * running mean-deviation and > 4 quantization steps; a
    // channel quiet since reset has mean-deviation 0, there the 4 steps alone decide), so
    // the recurring load pulses reach the mean (unbiased) while genuine impulse glitches are still
    // clipped. See conf `despike`.
    inline static float despikeK = 0;               // outlier threshold in robust-scale units; 0 = off
    float despikeScale = 0;                         // EWM of |v-median| after notch/comb: robust scale, residual noise
    float despikeStep = 0;                          // smallest nonzero sample step (quantization), 0 = unknown
    uint32_t despikeTrips = 0, despikeWarnBase = 0; // clips since boot, at the WARN window start
    EWM<false, float> ewm; // filter residual noise

    // median, despike and EWM of the signal before the comb, read by the limiters (experiment, ADC_Sampler::configureSplit)
    struct PreCombTap {
        RunningMedian5<float> med3{};
        EWM<false, float> ewm;
        float scale = 0;
        explicit PreCombTap(const EWM<false, float> &e) : ewm{e} { ewm.reset(); }
        void reset() { med3.reset(), scale = 0, ewm.reset(); }
        void add(float v, float step, uint32_t n) {
            const float m = med3.next(v), dev = fabsf(v - m);
            if (despikeK <= 0.f) v = m;
            else if ((scale > 0.f || n >= 5) && dev > despikeK * scale && dev > 4.f * step) {
                v = m;
                if (scale == 0.f) scale = 1e-30f;
            }
            scale = scale > 0.f ? scale + 0.095f * (dev - scale) : dev;
            ewm.add(v);
        }
    };
    PreCombTap *preComb = nullptr;
    [[nodiscard]] const RunningMedian5<float> &limMed3() const { return preComb ? preComb->med3 : med3; }
    [[nodiscard]] const EWM<false, float> &limEwm() const { return preComb ? preComb->ewm : ewm; }

    MeanAccumulator calibBuffer{}; // for offset calibration
    float calibSq = 0, calibPrevMean = 0, calibPrevSd = 0, calibQ = 0; // zero settle check, offset sensors
    float calibD2 = 0; // sum of squared successive differences over the calibration samples
    uint16_t calibN = 0;

    float calibrationAvg; // stores the mean value from calibBuffer; offset sensor: NAN = no zero yet
    bool calibrationComplete = false;
    uint8_t calibBlocks = 0, zeroMiss = 0; // zeroMiss: consecutive calibrations whose zero did not settle

    const bool isVirtual;

    /*
    Sensor(SensorParams params, uint32_t ewmSpan)
            : params(std::move(params)), ewm{ewmSpan}, isVirtual(false) {
        anf.begin(ewmSpan, 0.2f);
    } */


    Sensor(const Sensor &other) = delete; // no-copy
    Sensor &operator=(const Sensor &) = delete; // no-copy

    void reset(bool resetCalibration = false) {
        last = NAN;
        previous = NAN;
        numSamples = 0;
        med3.reset();
        despikeScale = 0;
        ewm.reset();
        if (preComb) preComb->reset();
        if (resetCalibration) {
            // an offset sensor keeps its zero (not applied until calibrated) as the fallback
            if (calibrationAvg != 0 && !params.calibrationConstraints.calibrateOffset) {
                ESP_LOGI("sensor", "%s reset calibration", params.teleName);
                calibrationAvg = 0;
            }
            calibBuffer.clear();
            calibSq = calibPrevMean = calibPrevSd = calibQ = calibD2 = 0;
            calibN = 0;
            calibBlocks = 0;
            calibrationComplete = false;
        }
    }

    void add_sample(float x) {
        // IRAM_ATTR
        auto v = params.transform.apply(x);

        //if( !isfinite(v)) {
        //    ESP_LOGW("s", "not-finite sensor val %f (name=%s, x=%f) ", v, params.teleName, x);
        //}

        if (params.calibrationConstraints.calibrateOffset && calibrationComplete) {
            //ESP_LOGI("sensor", "%s %.4f offset=%.4f std=%.4f n=%u", params.teleName, v, calibrationAvg,
            //         ewm.std.get(), numSamples);
            v -= calibrationAvg;
        }

        const float dRaw = fabsf(x - lastRaw);
        previous = last;
        last = v;
        lastRaw = x;

        if (notchFilter) {
            if (!numSamples) notchFilter->seed(last);
            notchFilter->filter(&last, &v, 1);
        }
        if (preComb) preComb->add(v, despikeStep, numSamples);
        if (comb) {
            if (!numSamples) comb->seed(v);
            v = comb->filter(v);
        }
        float m = med3.next(v); // always feed the median window so it tracks the signal
        const float dev = fabsf(v - m);
        if (despikeK > 0.f && params.unit != 'C') { // the NTC is slow and finely averaged: plain median
            // scale 0 with a full window = quiet channel, treated as scale -> 0+: the 4-step floor alone
            // decides. The step is learned from passed samples only, so a glitch can't raise its own floor
            if ((despikeScale > 0.f || numSamples >= 5) && dev > despikeK * despikeScale && dev > 4.f * despikeStep) {
                v = m; // extreme outlier (glitch) -> clip; recurring load pulses pass through
                ++despikeTrips;
                if (despikeScale == 0.f) despikeScale = 1e-30f; // EWM from 0, not seeded by the glitch
            } else if (dRaw > 0.f) {
                float d = dRaw * fabsf(params.transform.factor);
                if (d < despikeStep || despikeStep == 0.f) despikeStep = d;
            }
        } else {
            v = m; // legacy: unconditional median
        }
        // after the decision so an outlier can't lift its own threshold; kept with despike off (noise fingerprint)
        despikeScale = (despikeScale > 0.f) ? (despikeScale + 0.095f * (dev - despikeScale)) : dev;
        ewm.add(v);
        if (anfEnabled) anf.add(v);

        ++numSamples;

        //ESP_LOGD("s", "Sensor %s: add sample %.5f #%d (ewm avg %.5f)", teleName, last, numSamples, ewm.avg.get());
    }

protected:
    Sensor(SensorParams params, uint32_t ewmSpan, bool isVirtual)
        : params(std::move(params)), ewm{ewmSpan},
          calibrationAvg(this->params.calibrationConstraints.calibrateOffset ? NAN : 0.f), isVirtual{isVirtual} {
        anf.begin(ewmSpan, 0.2f);
    }

    //virtual ~Sensor() = default;  // make class polymorphic (to enable dynamic_cast)
};

struct PhysicalSensor : public Sensor {
    AsyncADC<float> *adc{nullptr};

    explicit PhysicalSensor(AsyncADC<float> *adc, const SensorParams &params, uint32_t ewmSpan)
        : Sensor(params, ewmSpan, false),
          adc(adc) {
    }

    float notchFs = 0; // sample rate this sensor's notch was tuned for
    float fsChkPrev = 0; // counted rate of the last window, 0 = none
    uint32_t fsChkN = 0; // numSamples at the window start
    bool notchOn = true;
    NotchFilter notchStore{}; // notchFilter points here once tuned (no heap on the RT core)

    // Tunes (or enables) the notch and the comb to f0Hz. The notch is skipped when f0 is above this
    // sensor's Nyquist (a notch can't be placed there); the caller scales f0 by each sensor's own fs.
    void retuneNotch(float f0Hz, float Q, float amp) {
        if (notchFs <= 0 || f0Hz <= 0) return;
        float fNorm = f0Hz / notchFs;
        if (comb) {
            comb->tune(1.f / fNorm);
            if (!RippleComb<24>::fits(1.f / fNorm)) notchOn = true; // a corrected fs can push L out of range
        }
        if (!notchOn || fNorm >= 0.45f) return;
        notchStore.tune(fNorm, amp, Q); // preserves filter state -> glitch-free retune
        notchFilter = &notchStore;
    }

    // mode: bit 0 notch, bit 1 comb (allocated by configureNotch). The comb needs its whole period L = fs/f in
    // [2, 22] samples for every f in [fLo, fHi]; where it does not fit, the sensor gets the notch instead.
    void createNotchFilter(float fs, float f0Hz, float Q, float amp, uint8_t mode, float fLo, float fHi) {
        notchFs = fs;
        const bool c = comb && RippleComb<24>::fits(fs / fLo) && RippleComb<24>::fits(fs / fHi);
        if (!c) delete comb, comb = nullptr; // one free in begin() (RT task startup, fs known only here), never in the loop
        notchOn = (mode & 1) || !c;
        retuneNotch(f0Hz, Q, amp);
        ESP_LOGI("sampling", "%s %s%s fs=%.1fHz f0=%.1fHz Q=%.0f", params.teleName, notchOn ? "notch" : "",
                 c ? "comb" : "", fs, f0Hz, Q);
    }
};

struct VirtualSensor : public Sensor {
    std::function<float()> func;

    explicit VirtualSensor(std::function<float()> func, uint32_t ewmSpan, const char *teleName, char unit)
        : Sensor({255, {1, 0}, {}, teleName, unit, false}, ewmSpan, true),
          func(std::move(func)) {
    }
};

template<typename T>
struct VIinVout {
    T Vin{}, Vout{}, Iin{}, Iout{};

    VIinVout(const VIinVout &) = delete;

    VIinVout(const VIinVout &&) = delete;

    VIinVout(T vin, T vout, T iin, T iout) : Vin{vin}, Vout{vout}, Iin{iin}, Iout{iout} {
    }
};


/**
 *
 * Implements asynchronous interleaved sampling of multiple sensors. Each sensor uses an ADC channel.
 *
 * Implement
 * - ADC channel abstraction (for Vin, Vout, Iin)
 * - Channel cycling
 * - Zero current calibration
 * - Exponentially weighted moving average (EWMA) filtering
 */
class ADC_Sampler {
public:
    bool ignoreCalibrationConstraints = false; // for testing

    //typedef Sensor Sensor;
    //using Sensor = Sensor;

private:
    struct AdcState {
        AsyncADC<float> *adc{nullptr};
        std::array<Sensor *, 8> sensorByCh{};
        std::vector<Sensor *> cycleSensors{}; // distinct sensors, only if readMode==MuxedRoundRobin
        std::vector<uint8_t> cycleOrder{};    // poll order into cycleSensors (Vout interleaved)
        uint8_t cycleSensorsPos = 0;          // position in cycleOrder
    };

    // Other cores only publish requests here. update() owns every sensor/filter mutation.
    enum class CalibrationState : uint32_t { Idle, StartRequested, Active, CancelRequested, Cancelling };
    std::atomic<CalibrationState> calibrationState_{CalibrationState::Idle};
    uint8_t calibrating_ = 0; // remaining sensors; RT task only
    bool zeroLoaded_ = false; // current flowed at the stop (sticky while active and kZeroWaitUs after it)
    bool calibFailed_ = false; // the last calibration failed; cleared by the next start or takeCalibFailure()
    std::atomic<bool> forceCalibFail_{false}; // test: fail the next calibration once
    time_us timeLastCalibration = 0, calibStartUs_ = 0, zeroLoadUs_ = 0;
    // last sample of a sensor still calibrating; the stall limits are derived from the sample rates in begin()
    time_us calibProgressUs_ = 0, calibGapUs_ = 1000000, calibMaxUs_ = 10000000;

    __attribute__((always_inline)) void applyCalibrationCommandRt() {
        auto state = calibrationState_.load(std::memory_order_acquire);
        if (state == CalibrationState::StartRequested) {
            if (!calibrationState_.compare_exchange_strong(
                    state, CalibrationState::Active, std::memory_order_acq_rel))
                return;

            const time_us now = wallClockUs();
            bool loaded = false;
            for (auto &ch: realSensors) // NaN: boot
                loaded |= ch->params.calibrationConstraints.calibrateOffset &&
                        fabsf(ch->ewm.avg.get()) > ch->params.calibrationConstraints.maxAbsValue;
            if (loaded) zeroLoadUs_ = now;
            // a restart refills the EWM from the tail, so keep the loaded state of the stop
            zeroLoaded_ = loaded || (zeroLoaded_ && (calibrating_ || now - zeroLoadUs_ < kZeroWaitUs));
            calibrating_ = realSensors.size();
            calibFailed_ = false;
            calibStartUs_ = calibProgressUs_ = now;
            bumpFiltVer();
            for (auto &ch: sensors) {
                ch->reset(true);
                if (!ch->isVirtual)
                    static_cast<PhysicalSensor *>(ch)->adc->reset(ch->params.adcCh);
            }
        } else if (state == CalibrationState::CancelRequested) {
            if (!calibrationState_.compare_exchange_strong(
                    state, CalibrationState::Cancelling, std::memory_order_acq_rel))
                return;

            ESP_LOGI("mppt", "Cancel calibration");
            calibrating_ = 0;
            bumpFiltVer();
            for (auto &ch: sensors) ch->reset(false);
            keepOffsetsRt();

            state = CalibrationState::Cancelling;
            calibrationState_.compare_exchange_strong(
                state, CalibrationState::Idle, std::memory_order_release, std::memory_order_relaxed);
        }
    }

    enum class AdcCmd : uint32_t { None, Reset, Restart };
    std::atomic<AdcCmd> adcCmd_{AdcCmd::None};

    void primeRt(AdcState &s) {
        if (s.adc->readMode() == AdcReadMode::MuxedRoundRobin) {
            s.cycleSensorsPos = 0;
            s.adc->startReading(s.cycleSensors[s.cycleOrder[0]]->params.adcCh);
        } else if (s.adc->readMode() != AdcReadMode::StreamedCallback) {
            _readNext(s);
        }
    }

    // an offset sensor left uncalibrated goes back to its previous zero
    __attribute__((always_inline)) void keepOffsetsRt() {
        for (auto &ch: realSensors)
            if (ch->params.calibrationConstraints.calibrateOffset && !std::isnan(ch->calibrationAvg))
                ch->calibrationComplete = true;
    }

    void failCalibrationRt() {
        bumpFiltVer();
        keepOffsetsRt();
        calibFailed_ = true;
        calibrating_ = 0;
        auto state = CalibrationState::Active;
        calibrationState_.compare_exchange_strong(
            state, CalibrationState::Idle, std::memory_order_release, std::memory_order_relaxed);
    }

public:
    volatile bool halted = false;


    std::function<void(const ADC_Sampler &sampler, const Sensor &)> onNewSample = nullptr;

    std::vector<AdcState> adcStates{};
    std::vector<Sensor *> sensors{}; // physical + virtual sensors
    std::vector<Sensor *> realSensors{}; // physical sensors from all ADCs
    std::vector<VirtualSensor *> virtualSensors{};

    // --- inverter-ripple notch auto-tuning -------------------------------------------------
    // The 2x-line ripple an inverter draws onto the DC bus corrupts the MPPT power estimate.
    // A detector watches the strongest-ripple channel (Vout) and retunes every sensor's notch
    // to the tone it finds, instead of assuming a fixed mains frequency. Runs entirely on the
    // RT core (detector fed + notches retuned here), so the biquad coeffs are never written
    // concurrently with filter().
    bool notchAdaptive = true;
    float notchFreq = 100.0f;          // active/fixed notch frequency [Hz]
    float notchQ = 20.0f, notchAmp = 0.177828f; // NotchFilter::gainAmp(-15 dB)
    uint8_t rippleMode = 1; // bit 0 notch, bit 1 comb (sensor.conf ripple_filter)
    static constexpr float NOTCH_SNR_MIN = 15.0f; // min peak/mean ratio to trust an estimate
    static constexpr float RIPPLE_F_LO = 80.f, RIPPLE_F_HI = 140.f; // detector band [Hz]
    RippleFreqDetector<61> rippleDet{};
    const Sensor *rippleSrc = nullptr; // channel fed to the detector (Vout)
    float rippleSnr = 0;
    float rippleLastHz_[2] = {}; // the two previous blocks' estimates if they passed NOTCH_SNR_MIN, else 0
    bool rippleSteered_ = false; // notchFreq came from the detector, i.e. in units of the source's notchFs
    uint8_t notchRetunePos_ = 0xff; // next sensor to retune, past the end = none pending
    uint16_t rippleHeld_ = 0; // consecutive detector blocks with a held tone (SNR and 1 Hz)
    uint32_t ripplePollMs_ = 0; // last detector block, 0 = none
    // bumped on a filter (re)configure, retune or filter-state reset (calibration, ADC restart); setup and RT task write
    std::atomic<uint32_t> filtVer_{0};
    void bumpFiltVer() { filtVer_.store(filtVer_.load(std::memory_order_relaxed) + 1, std::memory_order_relaxed); }
    [[nodiscard]] uint32_t filtVer() const { return filtVer_.load(std::memory_order_relaxed); }

    // ripple_filter value -> mode bits, 0 = unknown
    static uint8_t rippleModeFrom(const std::string &s) { return s == "notch" ? 1 : s == "comb" ? 2 : s == "both" ? 3 : 0; }

    // call after the sensors are added
    void configureNotch(bool adaptive, float freqHz, float Q, float gain, uint8_t mode) {
        bumpFiltVer();
        rippleMode = mode;
        if (mode & 2)
            for (auto s: realSensors)
                if (!s->comb) s->comb = new RippleComb<24>{};
        notchAdaptive = adaptive;
        notchFreq = freqHz;
        notchQ = Q;
        if (!(gain <= 0.f)) {
            ESP_LOGW("sampler", "notch_depth %.1f dB > 0 would amplify, using -15", gain);
            gain = -15.f;
        }
        notchAmp = NotchFilter::gainAmp(gain);
    }

    void setRippleSource(const Sensor *s) { rippleSrc = s; }

    // limiters read the signal before the comb (Sensor::limMed3/limEwm); call after configureNotch
    void configureSplit() {
        for (auto s: realSensors)
            if (s->comb && !s->preComb && s->params.unit != 'C') s->preComb = new Sensor::PreCombTap{s->ewm};
    }

    // Glitch-safe (decision-based) median. k<=0 keeps the legacy unconditional median-of-5; k>0
    // enables it with that outlier threshold (in running-mean-deviation units, ~8 is sensible).
    void configureDespike(float k) { Sensor::despikeK = (k > 0.f) ? k : 0.f, bumpFiltVer(); }

    // Rate-limited WARN so the console always shows when the de-spiker is clipping outliers, without
    // flooding the RT path. Called once per update(); warns when a window's clips exceed 0.5 % of
    // the physical samples taken in it.
    uint32_t despikeWarnDiv_ = 0, despikeWinN_ = 0;
    void despikeWarnTick() {
        if (Sensor::despikeK <= 0.f || ++despikeWarnDiv_ < 2048) return;
        despikeWarnDiv_ = 0;
        uint32_t total = 0, worst = 0;
        const Sensor *worstS = nullptr;
        for (auto s: realSensors) {
            const uint32_t w = s->despikeTrips - s->despikeWarnBase;
            total += w;
            if (w > worst) { worst = w; worstS = s; }
            s->despikeWarnBase = s->despikeTrips;
        }
        if (total * 200 > despikeWinN_)
            ESP_LOGW("sampling", "despike clipped %u of %u sample(s) (k=%.1f, mostly %s)",
                     total, despikeWinN_, Sensor::despikeK, worstS ? worstS->params.teleName : "?");
        despikeWinN_ = 0;
    }

    [[nodiscard]] float getNotchFreq() const { return notchFreq; }
    [[nodiscard]] float getRippleSnr() const { return rippleSnr; }



    AdcState &getAdcState(AsyncADC<float> *adc) {
        for (auto &s: adcStates)
            if (s.adc == adc)
                return s;
        return adcStates.emplace_back(AdcState{.adc = adc});
    }

    /**
     * Add a sensor with a given transform, a max expected value for ADC ranging and a name used for telemetry
     *
     * @param adcChannel ADC channel to read samples from
     * @param transform Transform applied to the samples
     * @param maxY Max expected value of the transformed sample (used to program the ADC PGA)
     */
    const Sensor *addSensor(AsyncADC<float> *adc, SensorParams params, float maxY, uint32_t ewmSpan) {
        assert(adc != nullptr);
        auto maxX = params.transform.apply_inverse(params.transform.factor < 0 ? -maxY : maxY);
        ESP_LOGI("sampler", "%s ADC ch %u maxY=%.4f, maxX=%.4f", params.teleName, params.adcCh, maxY, maxX);
        adc->setMaxExpectedVoltage(params.adcCh, maxX);

        auto &sensorByCh(getAdcState(adc).sensorByCh);

        if (adc->readMode() == AdcReadMode::StreamedCallback)
            assert_throw(sensorByCh[params.adcCh] == nullptr, "duplicate sensor adc channel");

        auto sensorPtr = new PhysicalSensor{adc, params, ewmSpan};

        // todo scope:  adc->getSamplingRate() needs to be called after adc->setMaxExpectedVoltage()
        if (scope)
            scope->addChannel(adc, sensorPtr->params.adcCh, 'u', 12, sensorPtr->params.teleName);

        sensors.push_back(sensorPtr);
        realSensors.push_back(sensorPtr);
        if (!sensorByCh[sensorPtr->params.adcCh])
            sensorByCh[sensorPtr->params.adcCh] = sensorPtr;
        if (adc->readMode() == AdcReadMode::MuxedRoundRobin)
            getAdcState(adc).cycleSensors.push_back(sensorPtr);

        return sensorPtr;
    }

    const Sensor *addVirtualSensor(std::function<float()> func, uint32_t ewmaSpan, const char *teleName, char unit) {
        virtualSensors.push_back(new VirtualSensor{std::move(func), ewmaSpan, teleName, unit});
        sensors.push_back(virtualSensors.back());
        return sensors.back();
    }

    void _readNext(AdcState &state) {
        auto r = std::find_if(state.sensorByCh.begin(), state.sensorByCh.end(), [](Sensor *s) { return !!s; });
        assert(r != state.sensorByCh.end());
        state.adc->startReading((*r)->params.adcCh);
    }

    // Vout (added last, the OV-protection input) is interleaved between the other channels so its
    // refresh latency on a muxed ADC drops from N polls to 2 -> order [0,V,1,V,...]. Doubles Vout's
    // sample rate and halves the others'; effectiveSampleRate() compensates the notch tuning.
    static void buildCycleOrder(AdcState &s) {
        auto &order = s.cycleOrder;
        order.clear();
        uint8_t n = (uint8_t) s.cycleSensors.size();
        if (n > 2) {
            uint8_t vout = n - 1;
            for (uint8_t i = 0; i < vout; ++i) {
                order.push_back(i);
                order.push_back(vout);
            }
        } else {
            for (uint8_t i = 0; i < n; ++i) order.push_back(i);
        }
    }

    // getSamplingRate() reports the uniform per-channel rate (base/N). A muxed ADC with an
    // interleaved Vout samples each sensor at a different duty, so scale by N*appearances/pollLen.
    float effectiveSampleRate(PhysicalSensor *ps, bool nominal = false) {
        float fs = nominal ? ps->adc->nominalSamplingRate(ps->params.adcCh) : ps->adc->getSamplingRate(ps->params.adcCh);
        auto &s = getAdcState(ps->adc);
        if (!s.cycleOrder.empty()) {
            uint8_t app = 0;
            for (auto o: s.cycleOrder) if (s.cycleSensors[o] == ps) ++app;
            fs = fs * (float) s.cycleSensors.size() * (float) app / (float) s.cycleOrder.size();
        }
        return fs;
    }


    /**
     * user must call this from the same task that perform ADC reading (calls hasData & getSample)
     */
    void begin() {
        assert_throw(!adcStates.empty(), "adc null");
        assert_throw(!realSensors.empty(), "");

        for (auto &s: adcStates) {
            s.adc->start();
            if (s.adc->readMode() == AdcReadMode::MuxedRoundRobin) {
                assert_throw(!s.cycleSensors.empty(), "no sensors to cycle");
                buildCycleOrder(s);
            }
            primeRt(s);
        }


        for (auto &s: sensors) {
            if (s->isVirtual) continue;
            auto ps = (PhysicalSensor *) s;
            ps->createNotchFilter(effectiveSampleRate(ps), notchFreq, notchQ, notchAmp, rippleMode,
                                  notchAdaptive ? RIPPLE_F_LO : notchFreq, notchAdaptive ? RIPPLE_F_HI : notchFreq);
        }

        // a calibration needs about kCalibSamples per sensor plus the zero settle time; allow twice that,
        // and 20 sample periods between samples of a sensor
        float fsMin = INFINITY;
        for (auto *ch: realSensors) fsMin = std::min(fsMin, effectiveSampleRate((PhysicalSensor *) ch, true));
        if (fsMin > 0.1f && std::isfinite(fsMin)) {
            calibGapUs_ = std::max<time_us>(1000000, (time_us) (20e6f / fsMin));
            calibMaxUs_ = std::clamp<time_us>(2 * ((time_us) (kCalibSamples * 1e6f / fsMin) + kZeroWaitUs +
                                                   kZeroSettleUs), kCalibMinUs, kCalibAbsMaxUs);
        } else {
            calibGapUs_ = 5000000, calibMaxUs_ = kCalibAbsMaxUs;
        }

        if (notchAdaptive && rippleSrc) configureRippleDet(effectiveSampleRate((PhysicalSensor *) rippleSrc));
        bumpFiltVer();
    }

    void configureRippleDet(float fs) {
        // scan 80..140 Hz (50/60 Hz inverters -> 100/120 Hz, plus off-grid drift); ~0.75 s window
        uint16_t blockN = (uint16_t) std::min(std::max(fs * 0.75f, 128.f), 1500.f);
        rippleDet.configure(fs, RIPPLE_F_LO, RIPPLE_F_HI, blockN);
        rippleLastHz_[0] = rippleLastHz_[1] = 0;
        ESP_LOGI("sampling", "ripple notch auto-tune on %s fs=%.0fHz block=%u", rippleSrc->params.teleName, fs, blockN);
    }

    // Notch, comb and detector are tuned in samples from the rate the ADC reported at begin(), which can
    // be off (a boot-time INA226 measurement once read 1689 vs 1473 SPS). Counts each sensor's samples
    // over 10 s windows; two windows within 0.5 % of each other and > 2 % off notchFs retune it.
    static constexpr time_us FS_CHK_WIN_US = 10000000;
    time_us fsChkUs_ = 0; // window start, 0 = restart
    uint16_t fsChkDiv_ = 0;

    void fsCheckTick() {
        if (++fsChkDiv_ < 256) return;
        fsChkDiv_ = 0;
        const time_us now = wallClockUs();
        if (fsChkUs_ && now - fsChkUs_ < FS_CHK_WIN_US) return;
        if (flashOpActive()) return; // logs and cosf run from flash; the window just gets longer
        RT_COLD(fsCheckWindow(now););
    }

    void fsCheckWindow(time_us now) {
        const bool valid = fsChkUs_ && !isCalibrating() && calibStartUs_ < fsChkUs_;
        const float dt = (float) (now - fsChkUs_) * 1e-6f;
        bool retune = false;
        for (auto s: realSensors) {
            auto ps = (PhysicalSensor *) s;
            const float fs = valid && ps->numSamples >= ps->fsChkN ? (float) (ps->numSamples - ps->fsChkN) / dt : 0.f;
            if (fs > 0.f && ps->notchFs > 0.f && ps->fsChkPrev > 0.f && fabsf(fs / ps->fsChkPrev - 1.f) < 0.005f &&
                fabsf(fs / ps->notchFs - 1.f) > 0.02f) {
                ESP_LOGW("sampling", "%s fs %.1f -> %.1fHz (counted)", ps->params.teleName, ps->notchFs, fs);
                if (ps == rippleSrc && notchAdaptive && rippleDet.configured()) {
                    if (rippleSteered_) notchFreq *= fs / ps->notchFs; // labelled with the old fs
                    configureRippleDet(fs);
                }
                ps->notchFs = fs;
                retune = true;
            }
            ps->fsChkPrev = fs;
            ps->fsChkN = ps->numSamples;
        }
        if (retune) notchRetunePos_ = 0, bumpFiltVer();
        fsChkUs_ = now;
    }

    void startCalibration() {
        auto previous = calibrationState_.exchange(CalibrationState::StartRequested, std::memory_order_acq_rel);
        if (previous == CalibrationState::Idle)
            ESP_LOGI("mppt", "Start calibration");
    }

    void cancelCalibration() {
        auto state = calibrationState_.load(std::memory_order_acquire);
        while (state != CalibrationState::Idle && state != CalibrationState::CancelRequested &&
               state != CalibrationState::Cancelling) {
            if (calibrationState_.compare_exchange_weak(
                    state, CalibrationState::CancelRequested, std::memory_order_acq_rel))
                return;
        }
    }

    enum class UpdateRet : uint8_t {
        NoNewData = 0,
        NewData,
        Calibrating,
        CalibFailure,
        AdcError,
    };

    static constexpr uint16_t kZeroBlock = 50;
    static constexpr time_us kZeroWaitUs = 400000, kZeroSettleUs = 1200000;
    static constexpr time_us kCalibMinUs = 10000000, kCalibAbsMaxUs = 120000000; // calibMaxUs_ bounds
    static constexpr uint16_t kCalibSamples = 201; // 100 to fill the filters, then 101 (an offset zero: 150+)
    static constexpr uint8_t kZeroMissMax = 3; // then the noise checks are dropped, the mean check stays

    // one call site for the log macro (it expands per level); f: 1 taken, 2 mean, 4 noise, 8 ratio failed, 16 kept
    __attribute__((noinline)) static void logZeroRt(const Sensor &s, unsigned f, const float *v) {
        ESP_LOGW("sampler", "Sensor %s zero %s #%u:%s%s%s dm=%.4f tol=%.4f sd=%.4f/%.4f max=%.4f step=%.4f, %s %.4f",
                 s.params.teleName, f & 1 ? "taken w/o noise check" : "not settled", s.zeroMiss,
                 f & 2 ? " mean" : "", f & 4 ? " noise" : "", f & 8 ? " ratio" : "", v[0], v[1], v[2], v[3], v[4],
                 v[5], f & 16 ? "keeping" : "taking", v[6]);
    }

    // white-noise stddev from n successive differences (von Neumann): E[d^2] = 2 sd^2. n = 0 gives NaN
    static float calibNoiseSd(float d2, uint16_t n) { return sqrtf(d2 / (2.f * n)); }

    // NaN fails
    static bool calibNoiseOk(float sd, float maxSd) { return sd <= maxSd; }

    UpdateRet handleSensorCalib(Sensor &sensor) {
        if (calibrationState_.load(std::memory_order_acquire) == CalibrationState::Active &&
            !sensor.calibrationComplete && sensor.numSamples >= 100) {
            auto &constrains{sensor.params.calibrationConstraints};
            sensor.calibBuffer.add(sensor.last);
            const float d = sensor.last - sensor.previous;
            if (std::isfinite(d) && sensor.calibN < UINT16_MAX) {
                sensor.calibD2 += d * d;
                ++sensor.calibN;
            }
            float avg;
            bool keep = false, waived = false; // waived: noise checks dropped after kZeroMissMax
            if (constrains.calibrateOffset) {
                // a load-dependent tail follows the stop: after load wait kZeroWaitUs, then take the zero once
                // a block agrees in mean and noise with all blocks before it; else keep the old zero
                const time_us now = wallClockUs(), dt = now - calibStartUs_;
                const float ad = fabsf(d); // smallest step: ADC resolution
                if (ad > 0 && (sensor.calibQ == 0 || ad < sensor.calibQ)) sensor.calibQ = ad;
                if (zeroLoaded_ && now - zeroLoadUs_ < kZeroWaitUs) {
                    sensor.calibBuffer.clear();
                    sensor.calibD2 = 0;
                    sensor.calibN = 0;
                    return UpdateRet::NoNewData;
                }
                sensor.calibSq += sensor.last * sensor.last;
                if (sensor.calibBuffer.num < kZeroBlock) return UpdateRet::NoNewData;
                const float m = sensor.calibBuffer.getMean(), pm = sensor.calibPrevMean, psd = sensor.calibPrevSd;
                // overflowed squares (inf - inf = NaN without FMA) must fail the noise check, not read as 0
                const float var = sensor.calibSq / kZeroBlock - m * m,
                        sd = var > 0.f ? sqrtf(var) : var <= 0.f ? 0.f : INFINITY;
                const uint8_t j = sensor.calibBlocks;
                sensor.calibBuffer.clear();
                sensor.calibSq = 0;
                // a block sd below the ADC step reads 0 or a few steps, so the noise ratio floors at one step
                const float sdMax = constrains.maxAbsValue * .05f, f = fmaxf(constrains.maxAbsValue * .001f, sensor.calibQ),
                        tol = fmaxf(constrains.maxAbsValue * (1.f / 400),
                                    2.5f * sqrtf((sd * sd + psd * psd / (float) j) / kZeroBlock));
                const bool meanOk = fabsf(m - pm) <= tol, sdOk = sd <= sdMax,
                        ratioOk = sd <= 1.5f * psd + f && psd <= 1.5f * sd + f,
                        lax = sensor.zeroMiss >= kZeroMissMax;
                const bool settled = j > zeroLoaded_ && (ignoreCalibrationConstraints ||
                        (meanOk && ((sdOk && ratioOk) || (lax && dt >= kZeroSettleUs))));
                if (!settled && (!j || dt < kZeroSettleUs) && j < 255) {
                    sensor.calibPrevMean = (pm * j + m) / (j + 1);
                    sensor.calibPrevSd = sqrtf((psd * psd * j + sd * sd) / (j + 1));
                    ++sensor.calibBlocks;
                    return UpdateRet::NoNewData;
                }
                waived = settled && !ignoreCalibrationConstraints && !(sdOk && ratioOk); // lax path
                keep = !settled && !std::isnan(sensor.calibrationAvg);
                avg = keep ? sensor.calibrationAvg : settled ? (pm * j + m) / (j + 1) : m;
                if (!settled || waived) {
                    if (!settled && sensor.zeroMiss < 255) ++sensor.zeroMiss;
                    const float v[] = {m - pm, tol, sd, psd, sdMax, sensor.calibQ, avg};
                    logZeroRt(sensor, settled | !meanOk << 1 | !sdOk << 2 | !ratioOk << 3 | keep << 4, v);
                }
                if (settled) sensor.zeroMiss = 0;
            } else {
                if (sensor.calibBuffer.num <= 100) return UpdateRet::NoNewData;
                avg = sensor.calibBuffer.pop();
            }

            {
                auto std = sensor.ewm.std.get();

                if (!keep && forceCalibFail_.exchange(false, std::memory_order_relaxed)) {
                    ESP_LOGE("sampler", "Calibration failed, %s forced (test)", sensor.params.teleName);
                    failCalibrationRt();
                    return UpdateRet::CalibFailure;
                }

                if (!keep && !ignoreCalibrationConstraints && (!std::isfinite(avg) or std::fabs(avg) > constrains.maxAbsValue)) {
                    ESP_LOGE("sampler", "Calibration failed, %s abs value %.6f > %.6f (last=%.6f, stdn=%.6f)",
                             sensor.params.teleName, std::fabs(avg), constrains.maxAbsValue, sensor.last, std);
                    failCalibrationRt();
                    //startCalibration();
                    return UpdateRet::CalibFailure;
                }

                const float sd = calibNoiseSd(sensor.calibD2, sensor.calibN);
                if (!keep && !waived && !ignoreCalibrationConstraints && !calibNoiseOk(sd, constrains.maxStddev)) {
                    ESP_LOGE("sampler", "Calibration failed, %s stddev %.6f > %.6f (last=%.6f, avg=%.6f)",
                             sensor.params.teleName, sd, constrains.maxStddev, sensor.last, avg);
                    ESP_LOGW("sampler", "%s last=%.6f med3=%.6f avg=%.6f num=%lu", sensor.params.teleName,
                             sensor.last,
                             sensor.med3.get(), sensor.ewm.avg.get(), sensor.numSamples);
                    failCalibrationRt();
                    //startCalibration();
                    return UpdateRet::CalibFailure;
                }

                // TODO peak2peak

                sensor.calibrationAvg = avg;
                sensor.reset(false);
                sensor.calibrationComplete = true;

                ESP_LOGI("sampler", "Sensor %s calibration: avg=%.4f std=%.6f", sensor.params.teleName, avg,
                         sd);

                if (constrains.calibrateOffset && !keep)
                    ESP_LOGI("sampler", "Sensor %s offset-calibrated: %.6f", sensor.params.teleName, avg);

                --calibrating_;

                assert(calibrating_ < realSensors.size());

                if (calibrating_ == 0) {
                    auto state = CalibrationState::Active;
                    if (calibrationState_.compare_exchange_strong(
                            state, CalibrationState::Idle, std::memory_order_release, std::memory_order_relaxed)) {
                        ESP_LOGI("sampler", "Calibration done!");
                        timeLastCalibration = wallClockUs();
                        bumpFiltVer();
                    }
                    return UpdateRet::Calibrating;
                }
            }
        }

        return UpdateRet::NoNewData;
    }

    UpdateRet _addSensorSample(Sensor *sensor, float v) {
        if (unlikely(!std::isfinite(v)))
            return UpdateRet::CalibFailure;

        sensor->add_sample(v);
        if (calibrating_ && !sensor->calibrationComplete) calibProgressUs_ = wallClockUs();
        despikeWinN_ += sensor->params.unit != 'C';
        rtcount("adc.update.addSample");

        if (notchAdaptive && sensor == rippleSrc && rippleDet.configured()) {
            rippleDet.push(sensor->last); // pre-notch value -> full ripple; Goertzel ignores DC
            rtcount("adc.update.rippleDetect");
        }

        if (onNewSample) {
            onNewSample(*this, *sensor);
            rtcount("adc.update.onNewSample");
        }

        auto calibRes = handleSensorCalib(*sensor);
        rtcount("adc.update.handleSensorCalib");
        return calibRes;
    }


    UpdateRet _updateAdc(AdcState &state) {
        auto adc = state.adc;

        auto hd = adc->hasData();
        rtcount("adc.update.hasData");

        auto readMode = adc->readMode();
        UpdateRet calibRes = UpdateRet::NoNewData;

        if (readMode == AdcReadMode::StreamedCallback) {
            // Drain read() BEFORE the isGood() no-sample watchdog: read() is the only place the
            // watchdog refreshes (lastDataUs_) and the only DMA drain, so gating it on isGood()
            // self-latches a dead-ADC state that can never clear. Drain first (a live DMA
            // self-clears), then report AdcError when still stale (a truly dead DMA -> backoff +
            // resetPeripherals), independent of hd so the safety halt is preserved.
            if (hd) {
                // one-pointer capture: fits std::function's local buffer, no heap alloc per read
                struct { ADC_Sampler *s; AdcState *st; UpdateRet *r; } cx{this, &state, &calibRes};
                adc->read([c = &cx](uint8_t ch, float v) {
                    auto cr = c->s->_addSensorSample(c->st->sensorByCh[ch], v);
                    if (cr > *c->r) *c->r = cr;
                });
                rtcount("adc.update.read");
            }
            if (!adc->isGood())
                return UpdateRet::AdcError;
            if (!hd)
                return UpdateRet::NoNewData;
        } else {
            if (!adc->isGood())
                return UpdateRet::AdcError;
            if (!hd)
                return UpdateRet::NoNewData;

            if (readMode == AdcReadMode::SnapshotAllChannels) {
                for (int i = 0; i < state.sensorByCh.size(); ++i) {
                    auto sensor = state.sensorByCh[i];
                    if (!sensor) continue;
                    adc->startReading(i);
                    rtcount("adc.update.startReading");

                    auto x = adc->getSample();
                    rtcount("adc.update.getSample");

                    auto cr = _addSensorSample(sensor, x);
                    if (cr > calibRes) calibRes = cr;
                }
            } else {
                //using namespace std::string_literals;
                //assert_throw(false, "cycle readMode"s + "not implemented");

                auto &order = state.cycleOrder;
                const auto sensor(state.cycleSensors[order[state.cycleSensorsPos]]);

                auto x = adc->getSample();
                rtcount("adc.update.getSample");
                state.cycleSensorsPos = (state.cycleSensorsPos + 1) % order.size();
                state.adc->startReading(state.cycleSensors[order[state.cycleSensorsPos]]->params.adcCh);
                rtcount("adc.update.startReading");
                calibRes = _addSensorSample(sensor, x);
            }
        }

        if (calibRes != UpdateRet::NoNewData)
            return calibRes;

        /*if(calibrationState) {
            calibrationState->acc[cycleCh] += sensor.last;
            ++calibrationState->num[cycleCh];
        }*/


        return isCalibrating() ? UpdateRet::Calibrating : UpdateRet::NewData;
    }

    UpdateRet update() {
        UpdateRet res = UpdateRet::NoNewData;

        if (unlikely(halted)) {
            const time_us now = wallClockUs(); // a halt does not count as calibration time
            if (calibrating_) calibStartUs_ += now - calibProgressUs_;
            calibProgressUs_ = now;
            fsChkUs_ = 0;
            vTaskDelay(10);
            return res;
        }

        applyCalibrationCommandRt();

        bool updateVirtual = false;
        for (auto &state: adcStates) {
            auto r = _updateAdc(state);
            if (r > res) res = r;
            // virtuals update once per complete channel set: non-muxed ADCs read every channel
            // each poll; a muxed ADC completes its set when the round-robin wraps to 0.
            if (state.adc->readMode() != AdcReadMode::MuxedRoundRobin || state.cycleSensorsPos == 0)
                updateVirtual = true;
        }

        // update virtual sensors
        // TODO virtual sensor calibration?
        if (!isCalibrating() && updateVirtual) {
            for (auto &sn: virtualSensors) {
                sn->add_sample(sn->func());
                rtcount("adc.update.AddSampleVirtual");
            }
        }

        if (notchRetunePos_ < realSensors.size()) {
            // one sensor per sample: retuning all at once took about 0.45 ms
            if (!flashOpActive()) {
                ((PhysicalSensor *) realSensors[notchRetunePos_++])->retuneNotch(notchFreq, notchQ, notchAmp);
                rtcount("adc.update.retuneNotch");
            }
        } else if (notchAdaptive && rippleDet.configured()) {
            float hz, snr;
            if (rippleDet.poll(hz, snr)) {
                rtcount("adc.update.ripplePoll");
                rippleSnr = snr;
                // a tone holds its frequency from block to block, a noise peak does not
                const bool held = fabsf(hz - rippleLastHz_[0]) <= 1.f && fabsf(hz - rippleLastHz_[1]) <= 1.f;
                rippleHeld_ = snr >= NOTCH_SNR_MIN && held ? rippleHeld_ + (rippleHeld_ < UINT16_MAX) : 0;
                const uint32_t pollMs = (uint32_t) wallClockMs();
                ripplePollMs_ = pollMs ? pollMs : 1;
                rippleLastHz_[1] = rippleLastHz_[0];
                rippleLastHz_[0] = snr >= NOTCH_SNR_MIN ? hz : 0.f;
                if (snr >= NOTCH_SNR_MIN && held) {
                    // slew toward the estimate so a single noisy block can't yank the notch
                    float target = notchFreq + 0.5f * (hz - notchFreq);
                    if (fabsf(target - notchFreq) > 0.3f && !flashOpActive()) { // else the next block retunes
                        notchFreq = target;
                        rippleSteered_ = true;
                        notchRetunePos_ = 0;
                        bumpFiltVer();
                        ESP_LOGI("sampling", "ripple notch -> %.1fHz (snr=%.0f)", notchFreq, snr);
                    }
                }
            }
        }

        despikeWarnTick();
        fsCheckTick();

        return res;
    }


    [[nodiscard]] bool isCalibrating() const {
        return calibrationState_.load(std::memory_order_acquire) != CalibrationState::Idle;
    }

    [[nodiscard]] time_us getTimeLastCalibrationUs() const { return timeLastCalibration; }
    // last calibration start, failed or not; RT task only
    [[nodiscard]] time_us getCalibrationStartUs() const { return calibStartUs_; }
    // Active calibration without progress: no sample of a sensor still calibrating for calibGapUs_, or
    // running longer than calibMaxUs_. RT task only
    [[nodiscard]] bool calibrationStuckRt(time_us now) const {
        return calibrationState_.load(std::memory_order_relaxed) == CalibrationState::Active &&
               ((now > calibProgressUs_ && now - calibProgressUs_ > calibGapUs_) ||
                (now > calibStartUs_ && now - calibStartUs_ > calibMaxUs_));
    }
    // RT task only
    bool takeCalibFailure() {
        const bool f = calibFailed_;
        calibFailed_ = false;
        return f;
    }
    // Any core
    void forceCalibFailure() { forceCalibFail_.store(true, std::memory_order_relaxed); }


    // Any core. restart additionally clears the sensor filters (not the calibration).
    void requestAdcReset(bool restart) {
        auto want = restart ? AdcCmd::Restart : AdcCmd::Reset;
        auto cur = adcCmd_.load(std::memory_order_relaxed);
        while (cur < want && !adcCmd_.compare_exchange_weak(cur, want, std::memory_order_release)) {}
    }

    [[nodiscard]] bool adcResetPending() const { return adcCmd_.load(std::memory_order_relaxed) != AdcCmd::None; }

    void dropAdcReset() { adcCmd_.store(AdcCmd::None, std::memory_order_relaxed); }

    // RT task only, converter must be stopped
    bool applyAdcResetRt() {
        auto cmd = adcCmd_.exchange(AdcCmd::None, std::memory_order_acquire);
        if (cmd == AdcCmd::None) return true;
        ESP_LOGW("sampling", "ADC %s", cmd == AdcCmd::Restart ? "restart" : "reset");
        bool ok;
        try {
            // let an in-flight muxed conversion finish, else it lands on the re-primed channel/gain
            for (auto &s: adcStates)
                if (s.adc->readMode() == AdcReadMode::MuxedRoundRobin) s.adc->hasData();
            ok = resetPeripherals();
            for (auto &s: adcStates) primeRt(s);
        } catch (const std::exception &e) {
            ESP_LOGE("sampling", "ADC reset failed: %s", e.what());
            ok = false;
        }
        if (cmd == AdcCmd::Restart) {
            bumpFiltVer();
            for (auto &s: sensors) s->reset(false);
        }
        return ok;
    }

    bool resetPeripherals() {
        bool ok = true;
        for (auto &s: adcStates) {
            ok = s.adc->resetPeripherals() and ok;
        }
        return ok;
    }
};
