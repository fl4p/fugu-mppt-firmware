#pragma once

#include <cmath>
#include <cstdint>

/**
 * Streaming multi-bin Goertzel scan that locates the dominant ripple tone (e.g. the 2x-line
 * ripple an inverter draws onto the DC bus) within a fixed frequency band, so a notch filter
 * can be auto-tuned to it instead of assuming a fixed mains frequency.
 *
 * push(x) is called per sample on the RT core (a handful of FLOPs per bin); every blockN samples
 * a block estimate becomes ready (poll()). DC and slow drift are removed by a one-pole high-pass
 * before the Goertzel banks so a large DC offset (Vout ~ tens of volts) does not leak into the
 * band and swamp a small ripple. Confidence is reported as the peak-to-mean magnitude ratio so
 * the caller can ignore the estimate when no real tone is present.
 */
template<int NBINS = 61>
class RippleFreqDetector {
    // NBINS band bins, then two bins at f1 and 2*f1 of the previous block's estimate (harmonic ratio)
    float coef_[NBINS + 2];      // 2*cos(2*pi*f_k/fs)
    float q1_[NBINS + 2], q2_[NBINS + 2];
    float fLo_ = 0, fStep_ = 0, fs_ = 0;
    float dc_ = NAN;             // one-pole DC estimate (high-pass)
    uint16_t blockN_ = 512, pos_ = 0;
    float hz_ = NAN, snr_ = 0;
    float hzH_ = 0, h21_ = NAN;  // f1 of the harmonic bins (0 = none: 2*f1 above fs/2 or a band-edge peak), |X(2f1)|/|X(f1)|
    bool ready_ = false;

public:
    [[nodiscard]] bool configured() const { return fStep_ > 0; }

    // amplitude ratio 2nd/1st harmonic of the last block, NaN when 2f >= fs/2, the peak is a band-edge bin (f not
    // interpolated) or f moved > 0.2 Hz since the block before
    [[nodiscard]] float h21() const { return h21_; }

    // fs: sample rate of the fed channel [Hz]; band [fLo,fHi] scanned across NBINS bins.
    void configure(float fs, float fLo, float fHi, uint16_t blockN) {
        fLo_ = fLo;
        fStep_ = (fHi - fLo) / (NBINS - 1);
        fs_ = fs;
        blockN_ = blockN;
        hzH_ = 0, h21_ = NAN;
        q1_[NBINS] = q2_[NBINS] = q1_[NBINS + 1] = q2_[NBINS + 1] = coef_[NBINS] = coef_[NBINS + 1] = 0;
        for (int k = 0; k < NBINS; ++k) {
            float f = fLo + fStep_ * k;
            coef_[k] = 2.0f * cosf(2.0f * (float) M_PI * f / fs);
            q1_[k] = q2_[k] = 0;
        }
        pos_ = 0;
        dc_ = NAN;
        ready_ = false;
    }

    __attribute__((always_inline)) void push(float x) {
        // one-pole DC removal (~0.1 Hz corner) so the band sees only ripple
        if (std::isnan(dc_)) dc_ = x;
        else dc_ += 0.001f * (x - dc_);
        const float s = x - dc_;

        for (int k = 0; k < NBINS + 2; ++k) {
            float q0 = coef_[k] * q1_[k] - q2_[k] + s;
            q2_[k] = q1_[k];
            q1_[k] = q0;
        }
        if (++pos_ >= blockN_) finalize();
    }

    bool poll(float &hz, float &snr) {
        if (!ready_) return false;
        ready_ = false;
        hz = hz_;
        snr = snr_;
        return true;
    }

private:
    // inlined into push(): an outlined copy lands in flash, off the RT core's IRAM
    __attribute__((always_inline)) void finalize() {
        float mags[NBINS + 2];
        float best = 0, sum = 0;
        int bi = 0;
        for (int k = 0; k < NBINS + 2; ++k) {
            float m = q1_[k] * q1_[k] + q2_[k] * q2_[k] - coef_[k] * q1_[k] * q2_[k];
            if (m < 0) m = 0;
            mags[k] = m;
            q1_[k] = q2_[k] = 0;
            if (k >= NBINS) continue;
            sum += m;
            if (m > best) { best = m; bi = k; }
        }
        pos_ = 0;

        float meanOther = (sum - best) / (NBINS - 1) + 1e-12f;
        snr_ = best / meanOther;

        // parabolic interpolation on amplitude (sqrt of power) for sub-bin resolution
        float delta = 0;
        if (bi > 0 && bi < NBINS - 1) {
            float a = sqrtf(mags[bi - 1]), b = sqrtf(mags[bi]), c = sqrtf(mags[bi + 1]);
            float den = a - 2 * b + c;
            if (den != 0) {
                delta = 0.5f * (a - c) / den;
                if (delta > 1) delta = 1; else if (delta < -1) delta = -1;
            }
        }
        hz_ = fLo_ + fStep_ * (bi + delta);
        const bool edge = bi == 0 || bi == NBINS - 1;
        h21_ = !edge && hzH_ > 0 && fabsf(hz_ - hzH_) <= 0.2f && mags[NBINS] > 0 ? sqrtf(mags[NBINS + 1] / mags[NBINS]) : NAN;
        // next block: f1 = hz_, cos rotated from the peak bin by delta bins (small angle, no cosf on the RT core)
        hzH_ = !edge && 4 * hz_ < fs_ ? hz_ : 0;
        if (hzH_ > 0) {
            const float c = 0.5f * coef_[bi], sn = sqrtf(fmaxf(1 - c * c, 0)), x = 2 * (float) M_PI * delta * fStep_ / fs_;
            const float c1 = c * (1 - 0.5f * x * x) - sn * x;
            coef_[NBINS] = 2 * c1;
            coef_[NBINS + 1] = 4 * c1 * c1 - 2;
        }
        ready_ = true;
    }
};
