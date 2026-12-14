// board.cpp
// As in Waveshare's board support package (esp32_p4_wifi6_touch_lcd_7b.c), without LVGL, touch or USB
#include "board.h"

#include "driver/ledc.h"
#include "driver/sdmmc_host.h"
#include "esp_lcd_ek79007.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_lcd_panel_ops.h"
#include "esp_ldo_regulator.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"

namespace board {
namespace {

const char* const TAG = "board";

constexpr int SD_POWER_LDO_CHANNEL = 4;  // the on-chip LDO that powers the microSD card
constexpr int SD_MAX_OPEN_FILES = 4;  // a prompt and an image are open at once at most
constexpr int DSI_PHY_LDO_CHANNEL = 3;  // LDO_VO3 powers VDD_MIPI_DPHY
constexpr int DSI_PHY_LDO_MV = 2500;
constexpr int DSI_LANES = 2;
constexpr int DSI_LANE_MBPS = 1000;
constexpr ledc_channel_t BACKLIGHT_CHANNEL = LEDC_CHANNEL_1;
constexpr ledc_timer_t BACKLIGHT_TIMER = LEDC_TIMER_1;
constexpr uint32_t BACKLIGHT_PWM_HZ = 5000;
constexpr uint32_t BACKLIGHT_FULL_DUTY = 1023;  // 10-bit PWM

}  // namespace


esp_err_t mount_sd_card() {
    sdmmc_host_t host = SDMMC_HOST_DEFAULT();
    host.slot = SDMMC_HOST_SLOT_0;
    host.max_freq_khz = SDMMC_FREQ_HIGHSPEED;
    sd_pwr_ctrl_ldo_config_t ldo_config = {};
    ldo_config.ldo_chan_id = SD_POWER_LDO_CHANNEL;
    sd_pwr_ctrl_handle_t power = nullptr;
    esp_err_t error = sd_pwr_ctrl_new_on_chip_ldo(&ldo_config, &power);
    if (error != ESP_OK) {
        return error;
    }
    host.pwr_ctrl_handle = power;

    sdmmc_slot_config_t slot = SDMMC_SLOT_CONFIG_DEFAULT();  // slot 0 uses its IO MUX pins
    slot.width = 4;
    esp_vfs_fat_sdmmc_mount_config_t mount_config = {};
    mount_config.format_if_mount_failed = false;
    mount_config.max_files = SD_MAX_OPEN_FILES;
    mount_config.allocation_unit_size = 64 * 1024;
    sdmmc_card_t* card = nullptr;
    error = esp_vfs_fat_sdmmc_mount(SD_MOUNT_POINT, &host, &slot, &mount_config, &card);
    if (error == ESP_OK) {
        ESP_LOGI(TAG, "SD card mounted: %s, %llu MB", card->cid.name,
                 static_cast<unsigned long long>(card->csd.capacity) * card->csd.sector_size / (1024 * 1024));
    }
    return error;
}


esp_err_t init_lcd(esp_lcd_panel_handle_t* panel) {
    // Backlight PWM, off until set_backlight()
    ledc_timer_config_t timer = {};
    timer.speed_mode = LEDC_LOW_SPEED_MODE;
    timer.duty_resolution = LEDC_TIMER_10_BIT;
    timer.timer_num = BACKLIGHT_TIMER;
    timer.freq_hz = BACKLIGHT_PWM_HZ;
    timer.clk_cfg = LEDC_AUTO_CLK;
    ledc_channel_config_t channel = {};
    channel.gpio_num = LCD_BACKLIGHT_PIN;
    channel.speed_mode = LEDC_LOW_SPEED_MODE;
    channel.channel = BACKLIGHT_CHANNEL;
    channel.timer_sel = BACKLIGHT_TIMER;
    channel.duty = 0;
    channel.flags.output_invert = 1;
    esp_err_t error = ledc_timer_config(&timer);
    if (error == ESP_OK) {
        error = ledc_channel_config(&channel);
    }
    if (error != ESP_OK) {
        return error;
    }

    // Power the DSI PHY, then the DSI bus
    esp_ldo_channel_handle_t phy_power = nullptr;
    esp_ldo_channel_config_t ldo_config = {};
    ldo_config.chan_id = DSI_PHY_LDO_CHANNEL;
    ldo_config.voltage_mv = DSI_PHY_LDO_MV;
    error = esp_ldo_acquire_channel(&ldo_config, &phy_power);
    if (error != ESP_OK) {
        return error;
    }
    esp_lcd_dsi_bus_handle_t bus = nullptr;
    esp_lcd_dsi_bus_config_t bus_config = {};
    bus_config.bus_id = 0;
    bus_config.num_data_lanes = DSI_LANES;
    bus_config.lane_bit_rate_mbps = DSI_LANE_MBPS;
    error = esp_lcd_new_dsi_bus(&bus_config, &bus);
    if (error != ESP_OK) {
        return error;
    }

    // The panel: commands over DBI, pixels over DPI from one frame buffer in PSRAM
    esp_lcd_panel_io_handle_t io = nullptr;
    esp_lcd_dbi_io_config_t dbi_config = {};
    dbi_config.virtual_channel = 0;
    dbi_config.lcd_cmd_bits = 8;
    dbi_config.lcd_param_bits = 8;
    error = esp_lcd_new_panel_io_dbi(bus, &dbi_config, &io);
    if (error != ESP_OK) {
        return error;
    }
    // Espressif's timing macro names only some fields and leaves the rest zero, which -Wextra flags
#pragma GCC diagnostic push
#pragma GCC diagnostic ignored "-Wmissing-field-initializers"
    esp_lcd_dpi_panel_config_t dpi_config = EK79007_1024_600_PANEL_60HZ_CONFIG_CF(LCD_COLOR_FMT_RGB565);
#pragma GCC diagnostic pop
    dpi_config.num_fbs = 1;
    ek79007_vendor_config_t vendor_config = {};
    vendor_config.mipi_config.dsi_bus = bus;
    vendor_config.mipi_config.dpi_config = &dpi_config;
    esp_lcd_panel_dev_config_t panel_config = {};
    panel_config.reset_gpio_num = LCD_RESET_PIN;
    panel_config.rgb_ele_order = LCD_RGB_ELEMENT_ORDER_RGB;
    panel_config.bits_per_pixel = 16;
    panel_config.vendor_config = &vendor_config;
    error = esp_lcd_new_panel_ek79007(io, &panel_config, panel);
    if (error == ESP_OK) {
        error = esp_lcd_panel_reset(*panel);
    }
    if (error == ESP_OK) {
        error = esp_lcd_panel_init(*panel);
    }
    // The picture is upside down as the screen is mounted, so the panel scans the frame turned 180 degrees: both scan
    // directions reversed from the EK79007 driver's default (MADCTL 0x01, SHLR set and UPDN clear). That turns
    // everything drawn, images and text alike. After init, which sets MADCTL back to the default
    if (error == ESP_OK) {
        error = esp_lcd_panel_mirror(*panel, false, true);
    }
    return error;
}


esp_err_t set_backlight(int percent) {
    percent = percent < 0 ? 0 : (percent > 100 ? 100 : percent);
    esp_err_t error = ledc_set_duty(LEDC_LOW_SPEED_MODE, BACKLIGHT_CHANNEL, BACKLIGHT_FULL_DUTY * percent / 100);
    if (error == ESP_OK) {
        error = ledc_update_duty(LEDC_LOW_SPEED_MODE, BACKLIGHT_CHANNEL);
    }
    return error;
}


esp_err_t init_i2c(i2c_master_bus_handle_t* bus) {
    i2c_master_bus_config_t config = {};
    config.clk_source = I2C_CLK_SRC_DEFAULT;
    config.i2c_port = I2C_PORT;
    config.sda_io_num = I2C_SDA_PIN;
    config.scl_io_num = I2C_SCL_PIN;
    config.glitch_ignore_cnt = 7;
    config.flags.enable_internal_pullup = true;
    return i2c_new_master_bus(&config, bus);
}

}  // namespace board
