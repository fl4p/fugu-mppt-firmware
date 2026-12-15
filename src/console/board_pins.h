#pragma once

#include "pwm/enable_pin.h"

using BoardPinEdits = std::vector<std::pair<std::string, std::string>>;

// Keep the order stable. The compact wire format uses one CSV field per key.
inline constexpr std::pair<const char *, const char *> boardPinKeys[] = {
    {"logic","pwm_driver_logic"}, {"hi","pwm_hi"}, {"li","pwm_li"}, {"in","pwm_in"},
    {"en","pwm_en"}, {"sd","pwm_sd"}, {"gate","pwm_enable_pin"}, {"gate_on","pwm_enable_level"},
    {"bf_en","bflow_en"}, {"bf_sd","bflow_sd"}, {"bf","bflow_enable_pin"}, {"bf_on","bflow_enable_level"},
    {"sda","i2c_sda"}, {"scl","i2c_scl"}, {"ina","ina226_alert"}, {"ads","ads_alert"},
    {"fan","fan_pwm"}, {"rgb","led_WS2812"}, {"led","led_simple"}, {"pg","lv_pgood"},
    {"fault","pwm_fault_pin"}, {"sync","pwm_sync_pin"}, {"panel_en","panel_en"}, {"panel_sd","panel_sd"}
};

inline void updateBoardPin(ConfFile &board, BoardPinEdits &edits, const std::string &key, const std::string &val) {
    if (val.find_first_of("#=\r\n") != std::string::npos || val.size() > 16)
        throw std::runtime_error("invalid pin value");
    for (const auto &prior : edits)
        if (prior.first == key) throw std::runtime_error("duplicate pin edit");
    if (val.empty()) board.erase(key);
    else {
        board.set(key, val);
        if (key == "pwm_driver_logic") {
            if (val != "HiLi" && val != "InEn") throw std::runtime_error("invalid driver logic");
        } else if (key != "pwm_enable_level" && key != "bflow_enable_level") {
            char *end = nullptr;
            errno = 0;
            const long gpio = ConfFile::strtol_2_8_10_16(val.c_str(), &end);
            if (errno || *end || gpio < 0 || gpio > 255 || val == "0x" || val == "0b")
                throw std::runtime_error(key + ": invalid GPIO");
        }
    }
    edits.emplace_back(key, val);
}

inline void applyBoardPinEdit(ConfFile &board, BoardPinEdits &edits, const std::string &arg) {
    if (arg.starts_with("@")) {
        // A dash preserves the current value and an empty field deletes it.
        size_t start = 1;
        for (size_t i = 0; i < std::size(boardPinKeys); ++i) {
            auto end = arg.find(',', start);
            if ((end == std::string::npos) != (i + 1 == std::size(boardPinKeys)))
                throw std::runtime_error("incomplete or oversized compact pin list");
            auto value = arg.substr(start, end - start);
            if (value != "-") updateBoardPin(board, edits, boardPinKeys[i].second, value);
            if (end != std::string::npos) start = end + 1;
        }
        return;
    }
    const auto eq = arg.find('=');
    const auto name = arg.substr(0, eq);
    for (const auto &[alias, key] : boardPinKeys) {
        if (alias == name && eq != std::string::npos)
            return updateBoardPin(board, edits, key, arg.substr(eq + 1));
    }
    throw std::runtime_error("expected a known pin name=value");
}

inline void saveBoardPins(ConfFile &board, const BoardPinEdits &edits, const ConfFile &ext) {
    checkEnablePinRoles(board);
    EnableGpios::checkConfiguredUart(board, ext);
    if (!board.patch(edits)) throw std::runtime_error("could not replace board.conf");
}
