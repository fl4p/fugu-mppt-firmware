#pragma once

#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>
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
        // A canonical pair supersedes both generations of legacy keys.
        if (!present) {
            for (auto k : {"en", "sd"}) {
                const std::string o = std::string("panel_") + k, n = std::string("bflow_") + k;
                if (boardConf.has(o) && !boardConf.has(n))
                    throw std::runtime_error("board.conf: " + o + " was renamed to " + n);
            }
        }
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
    struct AssignedPin {
        long pin;
        const char *key;
    };
    std::vector<AssignedPin> pins;
    auto add = [&](const char *key) {
        if (!board.has(key)) return;
        const long pin = board.getLong(key);
        if (pin < 0 || pin > 255)
            throw std::runtime_error(std::string(key) + ": invalid GPIO");
        if (pin == 255) return;
        if ((!strcmp(key, "bflow_en") || !strcmp(key, "bflow_sd"))
            && !board.has("bflow_enable_pin") && !board.has("bflow_enable_level") && pin == 0)
            return;
        for (const auto &prior : pins)
            if (prior.pin == pin)
                throw std::runtime_error(std::string(key) + " shares GPIO with " + prior.key);
        pins.push_back({pin, key});
    };
    for (auto key : {"pwm_hi", "pwm_li", "pwm_in", "pwm_en", "pwm_sd", "pwm_enable_pin",
                     "bflow_en", "bflow_sd", "bflow_enable_pin",
                     "i2c_sda", "i2c_scl", "ina226_alert", "ads_alert", "fan_pwm", "led_WS2812",
                     "led_simple", "lv_pgood", "pwm_fault_pin", "pwm_sync_pin"})
        add(key);
}

// Snapshot the physical enable assignments at boot. Editing board.conf does not
// release a live GPIO; UART restarts must keep using the same snapshot.
struct EnableGpios {
    long gate;
    long backflow;

    static EnableGpios fromBoard(const ConfFile &board) {
        long gate = EnablePin::hili(board).gpio;
        if (board.getString("pwm_driver_logic", "") == "InEn")
            gate = board.getByte("pwm_en");
        return {gate, EnablePin::backflow(board).gpio};
    }

    void checkUart(long tx, long rx) const {
        for (long gpio : {gate, backflow})
            if (gpio >= 0 && gpio < 255 && (gpio == tx || gpio == rx))
                throw std::runtime_error("extport: " + std::string(gpio == tx ? "tx_pin" : "rx_pin") +
                                         " shares enable GPIO " + std::to_string(gpio));
    }

    static void checkConfiguredUart(const ConfFile &board, const ConfFile &ext) {
        if (ext.getByte("enabled", 0) && ext.getString("mode", "off") == "vedirect") {
            if (!board) throw std::runtime_error("extport: board GPIO assignments unavailable");
            const long tx = ext.getLong("tx_pin", -1), rx = ext.getLong("rx_pin", -1);
            fromBoard(board).checkUart(tx, rx);
            for (auto key : {"pwm_hi", "pwm_li", "pwm_in", "pwm_en", "pwm_sd", "pwm_enable_pin",
                             "pwm_fault_pin", "pwm_sync_pin", "lv_pgood"}) {
                if (!board.has(key)) continue;
                const long pin = board.getLong(key, 255);
                if (pin == tx || pin == rx)
                    throw std::runtime_error(std::string("extport: ") + (pin == tx ? "tx_pin" : "rx_pin") +
                                             " shares GPIO " + std::to_string(pin) + " with " + key);
            }
        }
    }
};
