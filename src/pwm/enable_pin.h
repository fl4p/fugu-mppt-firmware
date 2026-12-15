#pragma once

#include <cstdint>
#include <stdexcept>
#include <string>
#include <string_view>
#include "conf/conf.h"
#ifdef ESP_PLATFORM
#include <driver/gpio.h>
#include "esp_private/esp_gpio_reserve.h"
#endif

struct EnablePin {
    uint8_t gpio = 255;
    bool activeHigh = false;

    static EnablePin configured(long pin, const std::string &level, const char *name) {
        if (pin < 0 || pin >= 255
#ifdef ESP_PLATFORM
            || pin >= SOC_GPIO_PIN_COUNT || !GPIO_IS_VALID_OUTPUT_GPIO(pin) || esp_gpio_is_reserved(BIT64(pin))
#endif
        ) throw std::runtime_error(std::string(name) + ": invalid output GPIO");
        if (level != "high" && level != "low")
            throw std::runtime_error(std::string(name) + ": enable level must be high or low");
        return {static_cast<uint8_t>(pin), level == "high"};
    }

    static EnablePin hili(const ConfFile &boardConf) {
        const bool present = boardConf.has("pwm_enable_pin") || boardConf.has("pwm_enable_level");
        if (boardConf.getString("pwm_driver_logic", "") != "HiLi") {
            if (present) throw std::runtime_error("pwm_enable_pin and pwm_enable_level require HiLi");
            return {};
        }
        const long sd = boardConf.getLong("pwm_sd", 255);
        if (!present) return sd == 255 ? EnablePin{} : configured(sd, "low", "pwm_sd");
        if (sd != 255) throw std::runtime_error("board.conf: conflicting HiLi control pins");
        return configured(boardConf.getLong("pwm_enable_pin"), boardConf.getString("pwm_enable_level"), "pwm_enable_pin");
    }

    static EnablePin backflow(const ConfFile &boardConf) {
        const bool present = boardConf.has("bflow_enable_pin") || boardConf.has("bflow_enable_level");
#if CONFIG_FUGU_WITH_VCONV
        if (!present) return {}; // older simulator profiles ignore physical switch pins
#endif
        const long en = boardConf.getLong("bflow_en", 0), sd = boardConf.getLong("bflow_sd", 0);
        if (present) {
            if (en || sd) throw std::runtime_error("board.conf: conflicting backflow control pins");
            return configured(boardConf.getLong("bflow_enable_pin"), boardConf.getString("bflow_enable_level"), "bflow_enable_pin");
        }
        if (en && sd) throw std::runtime_error("board.conf: set bflow_en or bflow_sd, not both");
        return en || sd ? configured(en ? en : sd, en ? "high" : "low", "backflow") : EnablePin{};
    }

    void set(bool enabled) const {
        if (gpio == 255) return;
#ifdef ESP_PLATFORM
        gpio_set_level(static_cast<gpio_num_t>(gpio), enabled == activeHigh);
#else
        digitalWrite(gpio, enabled == activeHigh);
#endif
    }

    void initDisabled() const {
        if (gpio == 255) return;
#ifdef ESP_PLATFORM
        // Preload the output latch before connecting it to the pad.
        gpio_config_t cfg{};
        cfg.pin_bit_mask = BIT64(gpio);
        cfg.mode = GPIO_MODE_OUTPUT;
        if (gpio_set_level(static_cast<gpio_num_t>(gpio), !activeHigh) != ESP_OK || gpio_config(&cfg) != ESP_OK)
            throw std::runtime_error("enable pin: GPIO output setup failed");
#else
        pinMode(gpio, OUTPUT);
        set(false);
#endif
    }
};

// Check new assignments before any board peripheral can drive an enable input.
inline void checkEnablePinRoles(const ConfFile &board) {
    (void)EnablePin::hili(board);
    (void)EnablePin::backflow(board);
    for (auto key : {"pwm_enable_pin", "bflow_enable_pin"}) {
        if (!board.has(key)) continue;
        const long pin = board.getLong(key);
        auto distinct = [&](const char *other) {
            if (!board.has(other)) return;
            const long assigned = board.getLong(other);
            if (assigned < 0 || assigned > 255)
                throw std::runtime_error(std::string(other) + ": invalid GPIO");
            if (pin == assigned)
                throw std::runtime_error(std::string(key) + " shares GPIO with " + other);
        };
        for (auto other : {"i2c_sda", "i2c_scl", "ina226_alert", "ads_alert", "fan_pwm", "led_WS2812",
                           "led_simple", "lv_pgood", "pwm_fault_pin", "pwm_sync_pin"}) distinct(other);
        if (board.getString("pwm_driver_logic", "") == "InEn") {
            distinct("pwm_in"); distinct("pwm_en");
        } else {
            distinct("pwm_hi"); distinct("pwm_li"); distinct("pwm_sd");
        }
        if (std::string_view(key) == "pwm_enable_pin") {
            distinct("bflow_enable_pin");
            if (pin != 0) { distinct("bflow_en"); distinct("bflow_sd"); }
        }
    }
}
