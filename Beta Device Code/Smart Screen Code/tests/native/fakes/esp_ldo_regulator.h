// esp_ldo_regulator.h
// Native test fake of the ESP32-P4's on-chip LDO regulators (LDO_VO1 to LDO_VO4). fake::ldo.channels holds each
// channel acquired and its voltage. As in the real driver, a fixed channel can be shared at the same voltage, but not at
// another, and an adjustable one (the SD card's, sd_pwr_ctrl_by_on_chip_ldo.h) not at all. On this board LDO_VO3 powers
// the MIPI DSI PHY and LDO_VO4 the microSD card, which esp_lcd_mipi_dsi.h and esp_vfs_fat.h check
#pragma once

#include <stdint.h>
#include <map>
#include "esp_err.h"
#include "fake_idf.h"

struct fake_ldo_channel {
    int chan_id;
};
typedef fake_ldo_channel* esp_ldo_channel_handle_t;

typedef struct {
    int chan_id;
    int voltage_mv;
    struct ldo_extra_flags {
        uint32_t adjustable : 1;
        uint32_t owned_by_hw : 1;
        uint32_t bypass : 1;
    } flags;
} esp_ldo_channel_config_t;

namespace fake {

constexpr int LDO_ADJUSTABLE = -1;  // fake::ldo.channels' voltage for an adjustable channel, set by its owner

struct Ldo {
    std::map<int, int> channels;  // acquired: channel -> voltage in mV, or LDO_ADJUSTABLE
    fake_ldo_channel handles[5] = {{0}, {1}, {2}, {3}, {4}};
};
inline Ldo ldo;

// Acquire channel at voltage_mv (or LDO_ADJUSTABLE), as the real driver allows
inline esp_err_t ldo_acquire(int channel, int voltage_mv, esp_ldo_channel_handle_t* handle) {
    if (channel < 1 || channel > 4) {
        return ESP_ERR_INVALID_ARG;
    }
    const auto acquired = ldo.channels.find(channel);
    if (acquired != ldo.channels.end() && (acquired->second != voltage_mv || voltage_mv == LDO_ADJUSTABLE)) {
        return ESP_ERR_INVALID_STATE;  // in use at another voltage, or by an owner that adjusts it
    }
    ldo.channels[channel] = voltage_mv;
    *handle = &ldo.handles[channel];
    return ESP_OK;
}

// The voltage on a channel in mV, 0 if it isn't acquired
inline int ldo_mv(int channel) {
    const auto acquired = ldo.channels.find(channel);
    return acquired == ldo.channels.end() ? 0 : acquired->second;
}

}  // namespace fake

inline esp_err_t esp_ldo_acquire_channel(const esp_ldo_channel_config_t* config, esp_ldo_channel_handle_t* ret_chan) {
    const esp_err_t error = fake::idf_call("esp_ldo_acquire_channel");
    if (error != ESP_OK) {
        return error;
    }
    if (config->voltage_mv < 500 || config->voltage_mv > 2700) {
        return ESP_ERR_INVALID_ARG;
    }
    return fake::ldo_acquire(config->chan_id, config->flags.adjustable ? fake::LDO_ADJUSTABLE : config->voltage_mv,
                             ret_chan);
}
