#include "adc_esp32_cont.h"

#include <algorithm>
#include <cmath>
#include <driver/gpio.h>

#include "tele/scope.h"
#include "console/logging.h"

// vdd_ch history in RTC memory, read back after a reset that keeps RTC RAM (BROWNOUT, SW, WDT).
// Values are pin mV: the lowest conversion of each averaging block, and of each second.
#define VDD_MAGIC (0x7DD0A500u ^ sizeof(VddRtc))
struct VddRtc {
    uint32_t magic, upMs, minUpMs;
    uint16_t raw, avgMv, minMv, secMin; // raw: lowest code of the running block
    uint16_t blk[32], sec[16];
    uint8_t bPos, sPos, pad[2];
};
static VddRtc s_vdd __attribute__((section(".rtc_vdd"))); // pinned slot, main/rtc_pin.ld
static VddRtc s_vddPrev;
static bool s_vddOn;

static void vddBegin() {
    if (s_vddOn) return;
    s_vddOn = true;
    if (s_vdd.magic == VDD_MAGIC) s_vddPrev = s_vdd;
    memset(&s_vdd, 0xff, sizeof(s_vdd));
    s_vdd.bPos = s_vdd.sPos = 0;
    s_vdd.upMs = s_vdd.minUpMs = 0;
    s_vdd.magic = VDD_MAGIC;
}

static IRAM_ATTR void vddRec(uint32_t upMs, uint16_t avgMv, uint16_t minMv) {
    auto &r = s_vdd;
    r.bPos = (r.bPos + 1) & 31;
    r.blk[r.bPos] = minMv;
    r.avgMv = avgMv;
    if (minMv < r.minMv) r.minMv = minMv, r.minUpMs = upMs;
    if (upMs / 1000 != r.upMs / 1000 && r.secMin != 0xffff) {
        r.sPos = (r.sPos + 1) & 15;
        r.sec[r.sPos] = r.secMin;
        r.secMin = 0xffff;
    }
    if (minMv < r.secMin) r.secMin = minMv;
    r.upMs = upMs;
}

static void vddPrintRec(const char *what, const VddRtc &r, bool rings) {
    if (r.avgMv == 0xffff) {
        UART_LOG("vdd %s: no samples", what);
        return;
    }
    UART_LOG("vdd %s: avg %u mV at %lu.%03lu s, min %u mV at %lu.%03lu s", what, r.avgMv,
             (unsigned long) (r.upMs / 1000), (unsigned long) (r.upMs % 1000), r.minMv,
             (unsigned long) (r.minUpMs / 1000), (unsigned long) (r.minUpMs % 1000));
    if (!rings) return;
    char b[200];
    for (int k = 0; k < 2; ++k) {
        const int n = k ? 16 : 32, pos = k ? r.sPos : r.bPos;
        const uint16_t *v = k ? r.sec : r.blk;
        int o = snprintf(b, sizeof(b), "vdd %s %s mins:", what, k ? "second" : "block");
        for (int i = 1; i <= n && o < (int) sizeof(b); ++i) {
            const uint16_t x = v[(pos + i) % n];
            if (x != 0xffff) o += snprintf(b + o, sizeof(b) - o, " %u", x);
        }
        UART_LOG("%s", b);
    }
}

void vddRtcPrint() {
    if (!s_vddOn) { // ADC never started (setup failed): the record is still the previous boot's
        if (s_vdd.magic == VDD_MAGIC) vddPrintRec("prev boot", s_vdd, true);
        return;
    }
    if (s_vddPrev.magic == VDD_MAGIC) vddPrintRec("prev boot", s_vddPrev, true);
    else UART_LOG("vdd prev boot: no record (power-on, or vdd_ch off or setup failed then)");
    vddPrintRec("now", s_vdd, false);
}


#if CONFIG_IDF_TARGET_ESP32 || CONFIG_IDF_TARGET_ESP32S2
#define EXAMPLE_ADC_OUTPUT_TYPE             ADC_DIGI_OUTPUT_FORMAT_TYPE1
#define EXAMPLE_ADC_GET_CHANNEL(p_data)     ((p_data)->type1.channel)
#define EXAMPLE_ADC_GET_DATA(p_data)        ((p_data)->type1.data)
#else
#define EXAMPLE_ADC_OUTPUT_TYPE             ADC_DIGI_OUTPUT_FORMAT_TYPE2
#define EXAMPLE_ADC_GET_CHANNEL(p_data)     ((p_data)->type2.channel)
#define EXAMPLE_ADC_GET_DATA(p_data)        ((p_data)->type2.data)
#endif


static bool IRAM_ATTR
s_conv_done_cb(adc_continuous_handle_t handle, const adc_continuous_evt_data_t *edata, void *user_data) {
#if !CONFIG_ADC_CONTINUOUS_ISR_IRAM_SAFE
#error "please enable CONFIG_ADC_CONTINUOUS_ISR_IRAM_SAFE for optimal performance"
#endif

    return ((ADC_ESP32_Cont *) user_data)->convDoneCallback();
}


void ADC_ESP32_Cont::start() {
    good_ = true;
    lastDataUs_ = esp_timer_get_time(); // grace period before the no-sample watchdog can trip
    adc_continuous_handle_cfg_t adc_config = {
        .max_store_buf_size = ADC1_READ_LEN * 2,
        .conv_frame_size = ADC1_READ_LEN / 2, // use half read len to drain buffer while data exists
        // the driver will trigger the interrupt once <conv_frame_size> bytes are available. if we miss
        // one interrupt, and we only read <conv_frame_size> bytes per notification, one frame will always
        // stay in the ring buffer (<max_store_buf_size> bytes), adding unnecessary latency
        // NOTE: conv_frame_size (= the DMA EOF granularity) is the lever that sets DMA stall headroom —
        // see ADC1_READ_LEN in adc_esp32_cont.h. max_store_buf_size only sizes the software pool.

        .flags = {.flush_pool = false}, // TODO
    };
    ESP_ERROR_CHECK_THROW(adc_continuous_new_handle(&adc_config, &handle));


    adc_digi_pattern_config_t adc_pattern[SOC_ADC_PATT_LEN_MAX] = {};

    uint32_t patLen = 0, chNum = 0, slowNum = 0;
    // Normalize all channels to maxAtten (IDF requires uniform attenuation per ADC unit)
    if (maxAtten > ADC_ATTEN_DB_0 && calByAtten[maxAtten] == nullptr) {
#if ADC_CALI_SCHEME_CURVE_FITTING_SUPPORTED
        adc_cali_curve_fitting_config_t conf{
            .unit_id = ADC_UNIT_1, .chan = ADC_CHANNEL_0, .atten = maxAtten, .bitwidth = ADC_BITWIDTH_12,
        };
        ESP_ERROR_CHECK(adc_cali_create_scheme_curve_fitting(&conf, &calByAtten[maxAtten]));
#else
        adc_cali_line_fitting_config_t cali_config = {
            .unit_id = ADC_UNIT_1, .atten = maxAtten, .bitwidth = ADC_BITWIDTH_DEFAULT, .default_vref = 0,
        };
        ESP_ERROR_CHECK(adc_cali_create_scheme_line_fitting(&cali_config, &calByAtten[maxAtten]));
#endif
    }
    for (auto ch = 0; ch <= adc_channel_t::ADC_CHANNEL_9; ++ch)
        if (attenByCh[ch] != (adc_atten_t) -1) {
            attenByCh[ch] = maxAtten;
            assert(patLen < SOC_ADC_PATT_LEN_MAX);
            adc_pattern[patLen].atten = maxAtten;
            adc_pattern[patLen].channel = ch;
            adc_pattern[patLen].unit = ADC_UNIT_1;
            adc_pattern[patLen].bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;
            ESP_LOGI("adc_esp32", "pattern[%lu] = {.atten=%d, .channel=%d}", patLen, attenByCh[ch], ch);
            ++patLen;
            //if(scope)scope->addChannel(ch, 'u', 12, "");
            if (isSlowCh(ch)) ++slowNum;
            ++chNum;
        }

    // duplicate pattern for HF channels (without slow channels) for increased BW
    const bool dup = slowNum > 0 && (patLen + (chNum - slowNum)) <= SOC_ADC_PATT_LEN_MAX;
    if (dup) {
        ESP_LOGI("adc_esp32", "Duplicate pattern without slow channels");
        for (auto ch = 0; ch <= adc_channel_t::ADC_CHANNEL_9; ++ch)
            if (attenByCh[ch] != (adc_atten_t) -1 && !isSlowCh(ch)) {
                assert(patLen < SOC_ADC_PATT_LEN_MAX);
                adc_pattern[patLen].atten = maxAtten;
                adc_pattern[patLen].channel = ch;
                adc_pattern[patLen].unit = ADC_UNIT_1;
                adc_pattern[patLen].bit_width = SOC_ADC_DIGI_MAX_BITWIDTH;
                ESP_LOGI("adc_esp32", "pattern[%lu] = {.atten=%d, .channel=%d}", patLen, maxAtten, ch);
                ++patLen;
            }
    } else if (slowNum > 0) {
        ESP_LOGI("adc_esp32", "Slow channel present but pattern table too small to duplicate");
    }

    assert_throw(patLen > 0, "");

    buildMvTable();
#if !CONFIG_IDF_TARGET_ESP32S3
    inlCorr_ = false; // the INL table is ESP32-S3 data
#endif
    if (maxAtten != ADC_ATTEN_DB_12) inlCorr_ = false; // fitted at 12 dB only
    ESP_LOGI("adc_esp32", "INL correction %s", inlCorr_ ? "on" : "off");

    ESP_LOGI("adc_esp32", "ADC1 SR=%lu Hz, nCh=%lu, avg=%u, pattern=%lu => %.0f sps/ch", sr, chNum, avgNum, patLen,
             (float) sr / (float) (avgNum * patLen) * (dup ? 2.0f : 1.0f));

    // Note about sample freq:
    // this is the frequency the adc reads samples of any channel
    // if we sample 3 channels in a continuous pattern, the effective sampling rate per channel will be 1/3.
    adc_continuous_config_t dig_cfg = {
        .pattern_num = patLen,
        .adc_pattern = adc_pattern,
        .sample_freq_hz = sr, // sps= /numCh/averaging
        .conv_mode = ADC_CONV_SINGLE_UNIT_1,
        .format = EXAMPLE_ADC_OUTPUT_TYPE,
    };
    ESP_ERROR_CHECK_THROW(adc_continuous_config(handle, &dig_cfg));

    if (vddCh != 255) {
        int io = -1;
        ESP_ERROR_CHECK_THROW(adc_continuous_channel_to_io(ADC_UNIT_1, (adc_channel_t) vddCh, &io));
        ESP_ERROR_CHECK_THROW(gpio_set_pull_mode((gpio_num_t) io, GPIO_PULLUP_PULLDOWN));
        ESP_LOGI("adc_esp32", "vdd_ch=%u (GPIO%d) internal pull-up+pull-down enabled", vddCh, io);
        vddBegin();
    }

    notification.subscribe();

    adc_continuous_evt_cbs_t cbs = {
        .on_conv_done = s_conv_done_cb,
        .on_pool_ovf = nullptr,
    };
    ESP_ERROR_CHECK_THROW(adc_continuous_register_event_callbacks(handle, &cbs, this));
    ESP_ERROR_CHECK_THROW(adc_continuous_start(handle));
}

void ADC_ESP32_Cont::deinit() {
    if (!handle) return;
    adc_continuous_stop(handle);
    adc_continuous_deinit(handle);
    handle = nullptr;
    if (vddCh != 255) {
        int io = -1;
        if (adc_continuous_channel_to_io(ADC_UNIT_1, (adc_channel_t) vddCh, &io) == ESP_OK)
            gpio_set_pull_mode((gpio_num_t) io, GPIO_FLOATING);
    }
}

void ADC_ESP32_Cont::buildMvTable() {
    if (knotAtten_ == maxAtten) return; // resetPeripherals() re-enters start(); the table only depends on atten
    auto cal = calByAtten[maxAtten];
    assert_throw(cal != nullptr, "adc cali missing");
    // Each knot is a least-squares line through the 64 integer conversions around it, evaluated at
    // the knot. The second-step curve is smooth over 64 codes; IDF's own integer math stays in (about
    // -1.2 mV, near constant, which a board's offset absorbs), only our raw-average floor is gone.
    for (int k = 0; k < kKnots; ++k) {
        const int c = k << kKnotShift;
        const int lo = std::max(0, c - 32), hi = std::min(4095, c + 31);
        double sx = 0, sy = 0, sxx = 0, sxy = 0;
        const int n = hi - lo + 1;
        for (int r = lo; r <= hi; ++r) {
            int mv = 0;
            adc_cali_raw_to_voltage(cal, r, &mv);
            const double x = r - c;
            sx += x, sy += mv, sxx += x * x, sxy += x * mv;
        }
        const double b = (n * sxy - sx * sy) / (n * sxx - sx * sx);
        mvKnot_[k] = (float) ((sy - b * sx) / n);
    }
    knotAtten_ = maxAtten;
}

float ADC_ESP32_Cont::rawToMv(float raw) const {
    const float f = raw * (1.f / (1 << kKnotShift));
    const int k = std::min((int) f, kKnots - 2);
    return mvKnot_[k] + (f - (float) k) * (mvKnot_[k + 1] - mvKnot_[k]);
}

// Universal ESP32-S3 ADC1 INL at 12 dB, in pin mV, added to the IDF curve-fitting output. Fitted
// jointly on two boards (fboost, fmetal: ch3, 200k/7.5k dividers) against an INA228 traced to an
// HP3458A, 412 rungs 16.5..73.4 V, 2026-10-09/10; data, fit and plots in Fugu2
// doc/"ESP32 ADC Calibration.md". Legendre P2..P5 only, so inside the fitted 570..2658 mV it carries no gain or
// offset of its own: a board's gain/offset goes in sensor.conf <ch>_gain/<ch>_offset. With
// another board's curve and a 2-point gain/offset, ~100 -> ~40 mV rms input-referred.
// Outside the fitted range nothing was measured: the edge value tapers to 0 over kTaper.
float ADC_ESP32_Cont::inlDelta(float mv) {
    constexpr float kMid = 1614.f, kHalf = 1044.f, kTaper = 0.25f; // kTaper in x: 261 mV
    constexpr float c[] = {-1.857867f, -15.291911f, 13.835471f, 34.598457f, -13.769783f, -12.756713f};
    float x = (mv - kMid) * (1.f / kHalf), w = 1.f;
    if (x < -1.f || x > 1.f) {
        w = 1.f - (fabsf(x) - 1.f) * (1.f / kTaper);
        if (w <= 0.f) return 0.f;
        x = x < 0.f ? -1.f : 1.f;
    }
    float y = c[5];
    for (int i = 4; i >= 0; --i) y = y * x + c[i];
    return y * w;
}

uint32_t ADC_ESP32_Cont::read(SampleCallback &&newSampleCallback) {
    uint32_t ret_num = 0;
    // don't wait here, as we already do in haveData(), we dont want to block other ADCs
    esp_err_t ret = adc_continuous_read(handle, result, ADC1_READ_LEN, &ret_num, 0);

    if (ret == ESP_OK) {
        if (ret_num) lastDataUs_ = esp_timer_get_time();
        //ESP_LOGI("TASK", "ret is %x, ret_num is %"PRIu32" bytes", ret, ret_num);
        for (int i = 0; i < ret_num; i += SOC_ADC_DIGI_RESULT_BYTES) {
            auto *p = (adc_digi_output_data_t *) &result[i];
            uint32_t chan_num = EXAMPLE_ADC_GET_CHANNEL(p);
            uint32_t data = EXAMPLE_ADC_GET_DATA(p);
            // Check the ch number validation, the data is invalid if the channel num exceed the maximum channel
            if (chan_num < SOC_ADC_CHANNEL_NUM(ADC_UNIT_1)) {
                //if (scope)scope->addSample12(this, chan_num, data);

                avgBuf[chan_num].num++;
                avgBuf[chan_num].agg += data;
                if (chan_num == vddCh && data < s_vdd.raw) s_vdd.raw = data;

                if (avgBuf[chan_num].num == avgNum) {
                    const float raw = (float) avgBuf[chan_num].agg / (float) avgBuf[chan_num].num;
                    if (scope)scope->addSample12(this, chan_num, avgBuf[chan_num].agg / avgBuf[chan_num].num);
                    float mv = rawToMv(raw);
                    if (inlCorr_) mv += inlDelta(mv);
                    if (chan_num == vddCh) {
                        float m = rawToMv((float) s_vdd.raw);
                        if (inlCorr_) m += inlDelta(m);
                        vddRec((uint32_t) (lastDataUs_ / 1000), (uint16_t) mv, (uint16_t) m);
                        s_vdd.raw = 0xffff;
                    }
                    newSampleCallback(chan_num, mv * 1e-3f);
                    avgBuf[chan_num].num = 0;
                    avgBuf[chan_num].agg = 0;
                }
            } else {
                ESP_LOGW("adc_esp32", "Invalid data [%s_%" PRIu32 "_%" PRIx32 "]", "ADC1", chan_num, data);
            }
        }
    } else if (ret == ESP_ERR_TIMEOUT) {
        //We try to read `EXAMPLE_READ_LEN` until API returns timeout, which means there's no available data
        //ESP_LOGW("adc_esp32", "Read timeout.");
        //vTaskDelay(100);
    } else {
        // unexpected driver error: never throw from the RT loop. Flag unhealthy so the sampler
        // treats it as AdcError via isGood(); start() clears the flag on recovery.
        if (good_) ESP_LOGE("adc_esp32", "adc_continuous_read error 0x%x", ret);
        good_ = false;
    }

    return ret_num;
}
