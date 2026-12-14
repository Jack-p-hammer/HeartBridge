// esp_vfs_fat.h
// Native test fake of mounting the microSD card's FAT file system. It records what it was given (fake::sdmmc) and
// mounts the fake card (fake_sd.h) as this board's wiring allows: the card is on SDMMC slot 0, powered from LDO_VO4,
// with four data lines. Anything else and the card never answers (ESP_ERR_TIMEOUT), as on the board. Without a card
// that's also ESP_ERR_TIMEOUT. A card that isn't FAT fails (ESP_FAIL), unless format_if_mount_failed, which erases it.
// max_files limits the files fake_sd.h opens at once
#pragma once

#include <stddef.h>
#include <string.h>
#include <string>
#include "driver/sdmmc_host.h"
#include "fake_idf.h"
#include "fake_sd.h"

typedef struct {
    bool format_if_mount_failed;
    int max_files;
    size_t allocation_unit_size;
    bool disk_status_check_enable;
    bool use_one_fat;
} esp_vfs_fat_mount_config_t;
typedef esp_vfs_fat_mount_config_t esp_vfs_fat_sdmmc_mount_config_t;

namespace fake {

constexpr int SD_POWER_LDO = 4;  // on this board, LDO_VO4 powers the card

struct Sdmmc {
    bool card_present = true;
    bool card_is_fat = true;
    bool card_erased = false;  // formatted by the mount, so its files are gone
    bool mounted = false;
    std::string base_path;
    sdmmc_host_t host = {};
    sdmmc_slot_config_t slot = {};
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {};
    sdmmc_card_t card = {{"SD32G"}, {62333952, 512}};  // a 32 GB card: 30436 MB
};
inline Sdmmc sdmmc;

}  // namespace fake

inline esp_err_t esp_vfs_fat_sdmmc_mount(const char* base_path, const sdmmc_host_t* host_config,
                                         const void* slot_config, const esp_vfs_fat_mount_config_t* mount_config,
                                         sdmmc_card_t** out_card) {
    const esp_err_t error = fake::idf_call("esp_vfs_fat_sdmmc_mount");
    if (error != ESP_OK) {
        return error;
    }
    fake::sdmmc.base_path = base_path;
    fake::sdmmc.host = *host_config;
    fake::sdmmc.slot = *static_cast<const sdmmc_slot_config_t*>(slot_config);
    fake::sdmmc.mount_config = *mount_config;
    if (fake::sdmmc.mounted || mount_config->max_files < 1) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint8_t width = fake::sdmmc.slot.width;
    const bool powered = host_config->pwr_ctrl_handle == &fake::ldo.handles[fake::SD_POWER_LDO] &&
                         fake::ldo.channels.count(fake::SD_POWER_LDO) == 1;
    if (!fake::sdmmc.card_present || host_config->slot != SDMMC_HOST_SLOT_0 || !powered ||
        (width != 1 && width != 4 && width != SDMMC_SLOT_WIDTH_DEFAULT)) {
        return ESP_ERR_TIMEOUT;
    }
    if (!fake::sdmmc.card_is_fat) {
        if (!mount_config->format_if_mount_failed) {
            return ESP_FAIL;
        }
        fake::sdmmc.card_erased = true;
        fake::sdmmc.card_is_fat = true;
    }
    fake::sdmmc.mounted = true;
    fake::sd.mounted = strcmp(base_path, "/sdcard") == 0;  // fake_sd.h opens /sdcard/... only
    fake::sd.max_files = mount_config->max_files;
    *out_card = &fake::sdmmc.card;
    return ESP_OK;
}
