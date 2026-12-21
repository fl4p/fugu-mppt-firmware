#ifdef ESP_PLATFORM
#include "sdkconfig.h"
#endif

#include "sensor_setup.h"

#include <Arduino.h>
#include <esp_heap_caps.h>

#include <cmath>
#include <string>
#include <unordered_map>

#include "adc.h"
#if CONFIG_FUGU_WITH_ADS
#include "ads.h"
#endif
#include "adc_esp32_cont.h"
#include "mock.h"
#if CONFIG_FUGU_WITH_INA226
#include "ina226.h"
#endif
#include "sampling.h"
#if CONFIG_FUGU_WITH_VCONV
#include "adc/vconv.h"
#include "sim/vconv.h"
#endif
#include "control/mppt.h"
#include "conf/conf.h"
#include "converter/conv_side.h"
#include "../util.h"

// Globals owned by main.cpp.
extern ADC_Sampler adcSampler;
extern VIinVout<const Sensor *> sensors;
extern MpptController mppt;

#include "../app_state.h"
#if CONFIG_FUGU_WITH_PWR_KNOBS
#include "sys/pwr_knobs.h"
#endif

static AsyncADC<float> *createAdcInstance(const std::string &adcName, const ConfFile &boardConf,
                                          const ConfFile &sensConf, const std::string &chnDebug) {
    AsyncADC<float> *adc = nullptr;
    if (false) {
#if CONFIG_FUGU_WITH_ADS
    } else if (adcName == "ads1115" or adcName == "ads1015") {
        adc = new ADC_ADS(adcName == "ads1115");
#endif
#if CONFIG_FUGU_WITH_INA226
    } else if (adcName == "ina226") {
        adc = new ADC_INA226(sensConf);
#endif
    } else if (adcName == "esp32adc1") {
        // assert_throw(ntc_ch== 255, "adc1 conflicts ntc impl TODO fix");
        adc = new ADC_ESP32_Cont(sensConf);
        ((ADC_ESP32_Cont *) adc)->setNtcCh(sensConf.getByte("ntc_ch", 255));
        ((ADC_ESP32_Cont *) adc)->setVddCh(sensConf.getByte("vdd_ch", 255));
    } else if (adcName == "fake") {
        adc = new ADC_Fake();
#if CONFIG_FUGU_WITH_PWR_KNOBS
        g_pwrFakeAdc = (ADC_Fake *) adc;
#endif
#if CONFIG_FUGU_WITH_VCONV
    } else if (adcName == "vconv") {
        adc = new ADC_VConv();
#endif
    } else {
        throw std::runtime_error("unknown or disabled (Kconfig) ADC '" + adcName + "'" + " " + chnDebug);
    }

    // the ADC's DMA/alert interrupts must live on the RT core: core 0 stalls on cache misses during a flash erase
    bool ok = false;
    try {
        runOnCore(RT_CORE, [&] { ok = adc->init(boardConf); });
    } catch (...) {
        delete adc;
        throw;
    }
    if (!ok) {
        delete adc;
        throw std::runtime_error("failed to initialize ADC " + adcName);
    }

    return adc;
}

#if CONFIG_FUGU_WITH_VCONV
static void configureVirtualConverter() {
    ConfFile vc{"/littlefs/conf/vconv.conf"};
    if (!vc) {
        ESP_LOGW("vconv", "no vconv.conf found, using defaults");
    }
    float isc = vc.f("pv_isc", 8.0f);
    float voc = vc.f("pv_voc", 40.0f);
    float k   = vc.f("pv_k", 0.8f);
    g_vconv.setPv(isc, voc, k);
    auto &sun = g_vconv.sun();
    sun.night = vc.f("sun_night_s", -1.0f);
    sun.peak = vc.f("sun_peak", 1.0f);
    sun.rate = vc.f("cloud_rate", 0.0f);
    sun.depth = vc.f("cloud_depth", 0.7f);
    sun.len = vc.f("cloud_len_s", 20.0f);
    sun.edge = vc.f("cloud_edge_s", 3.0f);
    sun.reset((uint32_t) vc.getLong("sun_seed", 1));
    sun.setDay(vc.f("sun_day_s", 0.0f));

    const float vBat = vc.f("v_bat", 28.0f);
    const float rBat = vc.f("r_bat", 0.05f);
    g_vconv.setBat(vBat, rBat);
    g_vconv.setBatRipple(vc.f("vbat_ac_amp", 0.0f), vc.f("vbat_ac_freq", 100.0f),
                         (int) vc.getByte("vbat_ac_shape", 0));

    ConfFile coil{"/littlefs/conf/coil.conf"};
    float L0 = coil.f("L0", 50e-6f);
    g_vconv.setPassives(vc.f("plant_c_in", 470e-6f), vc.f("plant_c_out", 470e-6f), L0);
    g_vconv.setRing(vc.f("ring_c", 0.0f), vc.f("ring_q", 20.0f));
    g_vconv.setRingNode(vc.f("ring_v", 0.0f), vc.f("ring_cexp", 0.6f), vc.f("ring_ct", 1.0f));
    g_vconv.setDiodeVf(vc.f("diode_vf", 0.0f));
    g_vconv.setOutDiode(vc.f("out_d_i0", 0.0f), vc.f("out_d_vt", 1.0f));
    g_vconv.setSwitching(vc.f("t_dead", 0.0f), vc.f("t_hs_ext", 0.0f), vc.f("r_hs", 0.0f), vc.f("r_ls", 0.0f),
                         vc.f("t_sw", 0.0f));
    g_vconv.setOnTimeOfs(vc.f("t_on_ofs", 0.0f));
    g_vconv.setPwmClk((uint32_t) vc.getLong("pwm_clk", 0));
    // renamed vconv.conf keys: an old key alone fails setup, naming its replacement
    for (auto [o, n]: {std::pair{"bf_model", "bflow_model"}, {"bf_stuck", "bflow_stuck"},
                       {"isc", "pv_isc"}, {"voc", "pv_voc"},
                       {"c_in", "plant_c_in"}, {"c_out", "plant_c_out"}}) {
        if (!vc.has(o)) continue;
        if (!vc.has(n)) throw std::runtime_error(std::string("vconv.conf: ") + o + " was renamed to " + n);
        ESP_LOGW("vconv", "vconv.conf: %s ignored, %s is set; remove %s", o, n, o);
    }
    g_vconv.bfModel = vc.getByte("bflow_model", 0);
    g_vconv.bfStuck = vc.getByte("bflow_stuck", 0);
    g_vconv.inBf = vc.getByte("in_bf", 0);
    g_vconv.inBfTau = vc.f("in_bf_tau", 5e-3f);
    g_vconv.inBfIq = vc.f("in_bf_iq", 0);
    g_vconv.inBfHo = vc.getByte("in_bf_ho", 0);
    g_vconv.hsShort = vc.getByte("hs_short", 0);
    g_vconv.iUnidir = vc.getByte("i_unidir", 0);

    // Topology comes from converter.conf, not vconv.conf: the plant must match whatever buck.h was
    // told, or the Ctrl/Rect gate roles and the sim disagree. We run before converter.init(), so we
    // cannot ask the converter — reject an unrecognised value the same way it does rather than
    // silently modelling a buck while the firmware drives a boost.
    const bool boost = readTopoIsBoost("the vconv model");
    g_vconv.setBoost(boost);

    // Seed cap voltages near steady-state so the model doesn't start in the
    // sub-MinRatioVoltage relaxation branch. In boost V_out sits ABOVE V_in, so seeding it
    // at v_bat with V_in at voc/2 would start the model below its own passthrough floor.
    g_vconv.setVin(voc * 0.5f);
    g_vconv.setVout((boost && vBat < voc * 0.5f) ? voc * 0.5f : vBat);

    ESP_LOGI("vconv", "%s PV Isc=%.2fA Voc=%.2fV k=%.2f  Bat=%.2fV/%.3fΩ  L0=%.1fµH",
             boost ? "boost" : "buck", isc, voc, k, vBat, rBat, L0 * 1e6f);
}
#endif

void setupSensors(const ConfFile &boardConf, const Limits &lim) {
    setWallClockUs(esp_timer_get_time());
    heap_caps_check_integrity_all(true);

#if CONFIG_FUGU_WITH_VCONV
    configureVirtualConverter();
#endif

    /// compute voltage factor for a resistor divider network with 2 parallel R_low (Rh+(Rl+Ra))
    auto adcVDiv = [](float Rh, float Rl, float Ra) {
        auto rl = 1 / (1 / Rl + 1 / Ra);
        return LinearTransform{(Rh + rl) / rl, 0.f};
    };

#if CONFIG_FUGU_WITH_VCONV
    // a separate sim sensor map keeps a real board's sensor.conf untouched
    const bool simConf = (bool) ConfFile{"/littlefs/conf/sensor.vconv.conf"};
    ConfFile sensConf{simConf ? "/littlefs/conf/sensor.vconv.conf" : "/littlefs/conf/sensor.conf"};
#else
    ConfFile sensConf{"/littlefs/conf/sensor.conf"};
#endif

    if (!sensConf) {
        throw std::runtime_error("no sensor conf");
    }

    struct p {
        SensorParams params;
        AsyncADC<float> *adc;
        uint16_t filtLen;
    };
    std::unordered_map<std::string, p> params;

    auto defAdcName = sensConf.getString("adc", "");
    const bool boost = readTopoIsBoost("sensor.conf");
    rejectSensorRoleKeys(sensConf, boost);
    // ina22x_* was renamed to ina226_* (the part number used elsewhere: ADC_INA226, adc=ina226)
    for (auto k: {"alert", "addr", "resistor", "conv_time_us", "ov"}) {
        const std::string o = std::string("ina22x_") + k, n = std::string("ina226_") + k;
        if (!boardConf.has(o) && !sensConf.has(o)) continue;
        if (!boardConf.has(n) && !sensConf.has(n))
            throw std::runtime_error("ina22x_* was renamed to ina226_*: " + o + " is no longer read, use " + n);
        ESP_LOGW("sensor", "%s ignored, %s is set; remove %s", o.c_str(), n.c_str(), o.c_str());
    }
    // board.conf: adc_fake_freq was renamed to adc_freq, shared by both mock backends
    if (boardConf.has("adc_fake_freq")) {
        if (!boardConf.has("adc_freq"))
            throw std::runtime_error("board.conf: adc_fake_freq was renamed to adc_freq");
        ESP_LOGW("sensor", "board.conf adc_fake_freq ignored, adc_freq is set; remove adc_fake_freq");
    }
    for (auto k: {"ina226_resistor", "ina226_conv_time_us", "ina226_ov"})
        if (boardConf.has(k)) {
            // a leftover copy is fine while sensor.conf holds the same value
            if (!sensConf.has(k) || boardConf.getFloat(k, 0) != sensConf.getFloat(k, 0))
                throw std::runtime_error(std::string("board.conf ") + k + " is no longer read, move it to sensor.conf");
            ESP_LOGW("sensor", "board.conf %s is no longer read (same value in sensor.conf), remove it", k);
        }
    std::unordered_map<std::string, AsyncADC<float> *> adcs{};
    float busOv = sensConf.getFloat("ina226_ov", 0); // consumed by the ina226 bus channel
    for (auto chn_: {"ntc", "vin", "iin", "iout", "vout",}) {
        auto chn = std::string(chn_);
        const auto key = sensorKeyPrefix(chn, boost); // hv_v, lv_v, hv_i, lv_i by topo
        auto chNum = sensConf.getByte(key + '_' + "ch", 255);
        auto an = sensConf.getString(key + '_' + "adc", defAdcName);

        if (chNum != 255 && adcs.find(an) == adcs.end()) {
            adcs[an] = createAdcInstance(an, boardConf, sensConf, chn);
        }
        auto adc = chNum != 255 ? adcs[an] : nullptr;

        LinearTransform lt{1.f, 0.f};

        if (chNum != 255) {
            if (chn[0] == 'v') {
                lt = adcVDiv(
                    sensConf.f(key + '_' + "rh"),
                    sensConf.getFloat(key + '_' + "rl"),
                    adc->getInputImpedance(chNum)
                );
                // per-board calibration on top of the divider: V = gain * V_div + offset
                const float gain = sensConf.f(key + '_' + "gain", 1.f);
                const float offset = sensConf.f(key + '_' + "offset", 0.f);
                if (!(gain > 0.5f && gain < 2.f))
                    throw std::runtime_error("sensor.conf: " + key + "_gain out of range (0.5, 2)");
                if (!(std::isfinite(offset) && fabsf(offset) < 10.f))
                    throw std::runtime_error("sensor.conf: " + key + "_offset out of range (-10, 10) V");
                lt.factor *= gain;
                lt.midpoint -= offset / lt.factor;
#if CONFIG_FUGU_WITH_INA226
                if (an == "ina226" && chNum == ADC_INA226::ChVBus && busOv != 0) {
                    ((ADC_INA226 *) adc)->setBusOvLimit(lt.apply_inverse(busOv));
#ifndef HAVE_MCPWM
                    ESP_LOGW("main", "ina226_ov: gate driver is not MCPWM, the alert ISR cannot force the gates off");
#endif
                    busOv = 0;
                }
#endif
            } else if (chn[0] == 'i') {
                lt = {
                    sensConf.f(key + '_' + "factor", 1.f),
                    sensConf.f(key + '_' + "midpoint", 0.f)
                };
                lt.factor = sensorCurrentFactor(lt.factor, boost); // boost negates
            }
        }

        auto constexpr DEFAULT_FILT_LEN = 10;
        auto filtLen = (uint16_t) sensConf.getLong(key + '_' + "filt_len", DEFAULT_FILT_LEN);

        params.emplace(chn, p{
                           .params = SensorParams{
                               .adcCh = chNum,
                               .transform = lt,
                               .calibrationConstraints = {},
                               .teleName = chn_,
                               .unit = ' ',
                               .rawTelemetry = false,
                           },
                           .adc = adc,
                           .filtLen = filtLen,
                       });

        //ESP_LOGI("main", "Initialized ADC %s (V/I)(i/o)_ch = (%i %i %i %i) , exp.LoopRate=%hu", adcName.c_str(), Vin_ch,
        //         Iin_ch,
        //         Vout_ch, Iout_ch, loopRateMin);
    }

    assert_throw(busOv == 0, "ina226_ov needs an ina226 bus voltage channel");
    if (params.find("iin")->second.params.adcCh == 255 && params.find("iout")->second.params.adcCh == 255)
        throw std::runtime_error("sensor.conf: no current channel, set hv_i_ch or lv_i_ch");
    params.find("vin")->second.params.calibrationConstraints = {lim.Vin_max, 1.8f, false};
    params.find("vin")->second.params.unit = 'V';
    params.find("vin")->second.params.rawTelemetry = true;
    sensors.Vin = adcSampler.addSensor(params.find("vin")->second.adc,
                                       params.find("vin")->second.params,
                                       lim.Vin_max,
                                       params.find("vin")->second.filtLen); // filtLen = 60


    {
        auto &iin(params.find("iin")->second);

        if (iin.params.adcCh != 255) {
            iin.params.calibrationConstraints = {lim.Iin_max * 0.05f, .1f, true};
            iin.params.unit = 'A';
            sensors.Iin = adcSampler.addSensor(
                iin.adc,
                iin.params,
                lim.Iin_max,
                iin.filtLen);
        } else {
            sensors.Iin = adcSampler.addVirtualSensor(
                [&]() {
                    // Sensor.reset() leaves last=NaN until the first post-reset sample arrives
                    // (calibration phase, ADC reInit, etc.). |NaN|<x is false, so without this
                    // guard the division below would propagate NaN into power/MPPT.
                    if (!std::isfinite(sensors.Iout->last) || !std::isfinite(sensors.Vin->last) ||
                        !std::isfinite(sensors.Vout->last))
                        return 0.f;
                    if (std::abs(sensors.Iout->last) < .01f or sensors.Vin->last < 0.1f)
                        return 0.f;
                    return sensors.Iout->last * sensors.Vout->last / sensors.Vin->last / VIRTUAL_SENSOR_EFF;
                },
                iin.filtLen,
                iin.params.teleName,
                iin.params.unit);
        }
    }


    {
        auto &iout(params.find("iout")->second);

        if (iout.params.adcCh != 255) {
            iout.params.calibrationConstraints = {lim.Iout_max * 0.05f, .1f, true};
            iout.params.unit = 'A';
            iout.params.rawTelemetry = true;
            sensors.Iout = adcSampler.addSensor(
                iout.adc,
                iout.params,
                lim.Iout_max,
                iout.filtLen);
        } else {
            sensors.Iout = adcSampler.addVirtualSensor(
                [&]() {
                    if (!std::isfinite(sensors.Iin->last) || !std::isfinite(sensors.Vin->last) ||
                        !std::isfinite(sensors.Vout->last))
                        return 0.f;
                    if (std::abs(sensors.Iin->last) < .05f or sensors.Vout->last < 0.1f)
                        return 0.f;
                    return sensors.Iin->last * sensors.Vin->last / sensors.Vout->last * VIRTUAL_SENSOR_EFF;
                },
                iout.filtLen,
                iout.params.teleName,
                iout.params.unit
            );
        }
    }

    {
        auto &ntc(params.find("ntc")->second);
        if (ntc.params.adcCh != 255) {
            ntc.params.calibrationConstraints = {2.8f, .1f, false};
            ntc.params.unit = 'C';
            auto sense = adcSampler.addSensor(ntc.adc, ntc.params, 2.8f, 50);
            mppt.ntc.setValueRef(sense->ewm.avg.get());
        }
    }

    {
        const uint8_t vddCh = sensConf.getByte("vdd_ch", 255);
        if (vddCh != 255) {
            assert_throw(vddCh <= ADC_CHANNEL_9, "sensor.conf: vdd_ch out of range (0..9)");
            if (adcs.find("esp32adc1") == adcs.end())
                adcs["esp32adc1"] = createAdcInstance("esp32adc1", boardConf, sensConf, "vdd");
            SensorParams sp{
                .adcCh = vddCh,
                .transform = {1.f, 0.f},
                .calibrationConstraints = {2.8f, 0.5f, false},
                .teleName = "vdd",
                .unit = 'V',
                .rawTelemetry = false,
            };
            auto sense = adcSampler.addSensor(adcs["esp32adc1"], sp, 2.8f, 50);
            mppt.vddPin = &sense->ewm.avg.get();
        }
    }


    {
        // notice that Vout should be the last sensor for lowest latency
        auto &vout(params.find("vout")->second);
        vout.params.calibrationConstraints = {lim.Vout_max, .7f, false};
        vout.params.unit = 'V';
        sensors.Vout = adcSampler.addSensor(vout.adc, vout.params, lim.Vout_max, vout.filtLen); // 60
    }

    // Inverter-ripple filter: adaptive auto-tunes to the measured 2x-line tone on Vout; with
    // notch_adaptive=0 it stays fixed at notch_freq (100 Hz = 50 Hz mains by default).
    const std::string rf = sensConf.getString("ripple_filter", "both");
    uint8_t rippleMode = ADC_Sampler::rippleModeFrom(rf);
    if (!rippleMode) {
        ESP_LOGW("sensor", "ripple_filter=%s unknown (notch|comb|both), using both", rf.c_str());
        rippleMode = 3;
    }
    adcSampler.configureNotch(
        sensConf.getByte("notch_adaptive", 1) != 0,
        sensConf.f("notch_freq", 100.f),
        sensConf.f("notch_q", 20.f),
        sensConf.f("notch_depth", -15.f), rippleMode);
    adcSampler.setRippleSource(sensors.Vout);

    // Glitch-safe median: pass dense load pulses through (unbiased current) but still clip impulse
    // glitches. despike = outlier threshold (0 = off -> legacy unconditional median; ~8 to enable).
    adcSampler.configureDespike(sensConf.f("despike", 0.f));

    adcSampler.ignoreCalibrationConstraints = sensConf.getByte("ignore_calibration_constraints", 0);
    if (adcSampler.ignoreCalibrationConstraints)
        ESP_LOGW("main", "Skipping ADC range and noise checks.");
    heap_caps_check_integrity_all(true);
}

void setLoopRateMin() {
    auto vo = sensors.Vout;
    if (vo && !vo->isVirtual)
        g_app.loopRateMin = (uint16_t) std::min(
            adcSampler.effectiveSampleRate((PhysicalSensor *) vo, true) * 0.5f, 65535.f);
    ESP_LOGI("sensor", "loop-rate watchdog %hu Hz", g_app.loopRateMin);
}
