#pragma once

#include <atomic>

#include "math/statmath.h"
#include "util.h"

struct MPP {
    float power = 0;
    time_ms timestamp = 0;
    uint16_t dutyCycle = 0;
    float vin = 0;
};


/**
 * Implement local MPP tracking perturb / observe.
 * If it doesn't find a new MPP for some time, it'll switch into slow mode.
 * Slow mode uses a lower update frequency, smaller power thresholds and a slower perturbation speed
 */
struct Tracker {
    static constexpr float VinAgainstBand = 0.01f; // of Vin, see update()
    static constexpr time_ms HandBackMs = 3000;
    static constexpr float SlowStep = 0.5f, SlowStepRel = 0.0015f, SlowHz = 2; // slow-mode threshold [W], [1], rate

    // a dP past the slow-mode threshold (the decision in update()), at previous period power p
    static bool slowCross(float dP, float p) {
        const float a = std::abs(dP);
        return a >= SlowStep || (std::abs(p) > SlowStep && a / (std::abs(p) + 5.0f) > SlowStepRel);
    }
    static constexpr float VinSlowBand = 0.02f; // of Vin, see update()
    static constexpr float VinSlowBandMinP = 100 * SlowStep; // [W]: below, the slow limit cycle swings past the band

    float minPowerStep = 1.0f;
    float minPowerStepRel = 1.0f;
    float frequency = 20;

    bool _direction = false; //true => increase duty cycle/decrease solar voltage
    time_ms _time = 0;
    time_ms _timeLastReverse = 0;
    time_ms _timeSettle = 0; // settle window start: reversal or limiter hand-back
    time_ms _timeTakeover = 0; // limiter hand-back

    float _curPower = 0.0;
    float _lastPower = 0.0;
    float _lastVin = 0.0;

    MeanAccumulator _powerBuf{};
    MeanAccumulator _vinBuf{};

    MPP maxPowerPoint;

    float dP = NAN;

    bool slowMode = false;

    void resetTracker(float power, bool direction) {
        _direction = direction;
        _time = wallClockMs();
        _lastPower = power;
        maxPowerPoint.power = 0;
        maxPowerPoint.vin = 0;
    }

    void setSlowMode(bool slow) {
        slowMode = slow;
        frequency = slow ? SlowHz : 30;
        minPowerStep = slow ? SlowStep : 1.0f;
        minPowerStepRel = slow ? SlowStepRel : 0.015f;
    }

    // limiter hand-back: starts the settle window and a new averaging period at vin, fast mode; slow mode waits
    // for a reversal and 30 s. A limiter that takes over again within a period would otherwise keep it open
    void resetDirection(bool direction, float vin) {
        _direction = direction;
        _time = wallClockMs();
        _timeSettle = _timeTakeover = _time;
        if (!std::isnan(vin)) _lastVin = vin;
        setSlowMode(false);
        _powerBuf.clear(), _vinBuf.clear();
    }

    // start afresh at vin (NaN: unknown), e.g. after manual control froze the state
    void restart(float vin) {
        resetDirection(false, vin);
        if (std::isnan(vin)) _lastVin = 0;
        maxPowerPoint.power = 0;
    }

    // continue after a pause that returned to the same operating point, power settled at `power`
    void resume(float power) {
        _time = wallClockMs();
        _powerBuf.clear(), _vinBuf.clear();
        _lastPower = power;
    }

    // settleMs(): step settling time [ms] of the filter on powerSample, called once per tracker period.
    // Returns the control value; on slow-mode entry the distance [counts] to the MPP duty.
    template<class SettleMs>
    __attribute__((always_inline)) float update(float powerSample, uint16_t dutyCycle, float vin, SettleMs settleMs) {
        auto now = wallClockMs();

        _powerBuf.add(powerSample);
        _vinBuf.add(vin);

        if ((float) (now - _time) > (1000.f / frequency)) {
            _time = now;
            auto power = _powerBuf.pop();
            auto vin = _vinBuf.pop();

            _curPower = power;
            dP = power - _lastPower;

            if (power < 1) {
                _direction = true; // pump more power
            } else {
                auto absDp = std::abs(dP);
                bool rev = false;

                // after a reversal the filtered power still shows the old direction and the input cap's
                // charge/discharge, which lags the duty by ~C*V/(2.5*I) in low light: the reference follows the
                // power until the filter has settled and Vin is back at the reversal point, at most 1 s (past that,
                // Vin more than 1 % against still holds a reversal, below). Not in slow mode: a window there can only
                // end at a 500 ms decision, so it skips a whole period and doubles the leg. The slew is 25x slower,
                // so the input-cap current it causes stays below the power threshold
                // Vin against the way we steer since the last reversal (> 0: not back yet). 3 s after a hand-back, a
                // power drop with Vin more than 1 % against, or a 5 % Vin move against, comes from the plant, not from
                // our step, and does not reverse: near D = M a DCM plant can drop Vin by several volts at an unchanged
                // duty (ring current at HS turn-on), and reversing on that steered further down, to a flat P(D) far
                // below the MPP. The band keeps reversals on light changes; the 3 s skip the overshoot of the fade
                // or limiter step before the hand-back, which is no reference
                const float against = _lastVin > 0 ? (_direction ? vin - _lastVin : _lastVin - vin) : 0;
                const bool plant = now - _timeTakeover > HandBackMs && against > 0;
                auto since = now - _timeSettle;
                if (!slowMode && since < 1000 && ((float) since < settleMs() || against > 0)) {
                    _lastPower = power;
                } else if (absDp >= minPowerStep
                           or (abs(_lastPower) > minPowerStep and absDp / (abs(_lastPower) + 5.0f) > minPowerStepRel)) {
                    _lastPower = power;
                    if (dP < 0 && !(plant && against > VinAgainstBand * _lastVin)) rev = true;
                }

                // cloud recovery
                // when vin changed 5% since last reversal, reverse.
                // we might be tracking on a light intensity transient
                // and end up at a voltage far away from MPP
                // 5 % of the higher end, so down and up legs are equal (5 % of each start ratchets down)
                if (!plant && abs(vin - _lastVin) > 0.05f * std::max(vin, _lastVin)) {
                    rev = true;
                }

                if (rev) {
                    _direction = !_direction;
                    _timeLastReverse = _timeSettle = now;
                    _lastVin = vin;
                }
            }

            // MPP record: invalid after 5 min, below 85 % once 30 s old, or in slow mode above VinSlowBandMinP with Vin
            // off m.vin by more than the band. In slow mode m.vin follows Vin (tau 30 s), so the limit cycle stays inside; a battery
            // step or a walk in changing light leaves it, and fast mode runs until 30 s without a new MPP. Evaluated
            // before the slow-mode entry, which waits on the same 30 s
            auto &m = maxPowerPoint;
            if (m.power > 0 && (now - m.timestamp > 1000 * 60 * 5 ||
                                (power < m.power * 0.85f && now - m.timestamp > 1000 * 30) ||
                                (slowMode && m.vin > 0 && power > VinSlowBandMinP && std::abs(vin - m.vin) > VinSlowBand * m.vin))) {
                ESP_LOGI("mppt", "Reset maxPower %.2f (P=%.2f)", m.power, power);
                m.power = 0;
            } else if (slowMode && std::isfinite(vin)) m.vin = m.vin > 0 ? m.vin + (vin - m.vin) * (1 / (30.f * SlowHz)) : vin;
            bool newMax = power > m.power * 1.005f;
            if (newMax) m = {power, now, dutyCycle, vin};

            // slow mode: no new MPP for 30 s, a reversal since the last takeover and 30 s after it. Ends on a new
            // MPP (also after a reset) or 45 s without a reversal
            bool slow = power > (slowMode ? 0.5f : 2.f) && !newMax && _timeLastReverse > _timeTakeover &&
                        now - _timeLastReverse < 1000 * 45;
            if (!slowMode) slow = slow && now - m.timestamp > 1000 * 30 && now - _timeTakeover > 1000 * 30;
            bool enter = slow && !slowMode;
            setSlowMode(slow);
            // the MPP duty is a reference where a poor or non-linear output current measurement misleads the slow
            // P&O: the caller applies the distance like a control value, i.e. a fraction of it
            // m.vin is from the last new MPP, before a fast-mode walk or the previous episode: reseeded after the
            // entry step
            if (enter) return m.vin = 0, (float) m.dutyCycle - (float) dutyCycle;
        }

        float speed = slowMode ? .02f : .5f;
        return _direction ? speed : -speed;
    }
};

/**
 * Decision-noise probe: means of the tracker's power signal over slow-mode periods, and the dP between two periods at
 * a held duty (|change| <= DutyTol counts). Mode 1 = slow P&O, 2 = CV/charge hold; mode 0, a mode or filter-version
 * change, or a tick gap restarts it. RT task: tick(); other core: read entries [tail, head()) of the ring.
 */
struct DecisionNoise {
    static constexpr uint8_t N = 16;
    static constexpr uint16_t DutyTol = 2;
    struct Pair { float dP, p; };   // dP [W], previous period mean [W]
    Pair ring[N]{};
    uint8_t mode[N]{};
    std::atomic<uint32_t> head_{0};

    float sum_ = 0, prev_ = NAN;
    uint16_t n_ = 0, d0_ = 0, dPrev_ = 0;
    uint8_t st_ = 0;
    uint32_t t0_ = 0, tLast_ = 0, ver_ = 0;

    [[nodiscard]] uint32_t head() const { return head_.load(std::memory_order_acquire); }

    // outlined to keep MpptController::update small; IRAM via main/rt_iram_extra.lf
    __attribute__((noinline)) void tick(uint8_t st, float p, uint16_t duty, uint32_t ver, uint32_t nowMs) {
        const bool gap = nowMs - tLast_ > 100;
        tLast_ = nowMs;
        if (st != st_ || ver != ver_ || gap || !std::isfinite(p)) {
            st_ = st, ver_ = ver, sum_ = 0, n_ = 0, prev_ = NAN, t0_ = nowMs, d0_ = duty;
            return;
        }
        if (!st) return;
        sum_ += p, ++n_;
        if ((float) (nowMs - t0_) <= 1000.f / Tracker::SlowHz) return;
        const float avg = sum_ / n_;
        if (!std::isnan(prev_) && (duty > dPrev_ ? duty - dPrev_ : dPrev_ - duty) <= DutyTol) {
            const uint32_t h = head_.load(std::memory_order_relaxed);
            ring[h % N] = {avg - prev_, prev_};
            mode[h % N] = st;
            head_.store(h + 1, std::memory_order_release);
        }
        prev_ = avg, dPrev_ = d0_, d0_ = duty, sum_ = 0, n_ = 0, t0_ = nowMs;
    }
};
