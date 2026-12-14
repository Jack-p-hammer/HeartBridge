// sd_pwr_ctrl_by_on_chip_ldo.h
// Native test fake of the SD card's power control from an on-chip LDO: it acquires the channel as adjustable
// (esp_ldo_regulator.h), and the SDMMC driver sets its voltage when it mounts the card (esp_vfs_fat.h)
#pragma once

#include "esp_ldo_regulator.h"

typedef struct {
    int ldo_chan_id;
} sd_pwr_ctrl_ldo_config_t;

typedef esp_ldo_channel_handle_t sd_pwr_ctrl_handle_t;

inline esp_err_t sd_pwr_ctrl_new_on_chip_ldo(const sd_pwr_ctrl_ldo_config_t* configs, sd_pwr_ctrl_handle_t* ret_drv) {
    const esp_err_t error = fake::idf_call("sd_pwr_ctrl_new_on_chip_ldo");
    if (error != ESP_OK) {
        return error;
    }
    return fake::ldo_acquire(configs->ldo_chan_id, fake::LDO_ADJUSTABLE, ret_drv);
}
