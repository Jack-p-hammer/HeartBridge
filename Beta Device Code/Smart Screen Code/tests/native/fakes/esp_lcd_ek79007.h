// esp_lcd_ek79007.h
// Native test fake of Espressif's EK79007 panel driver (espressif/esp_lcd_ek79007 2.0.2, which isn't in the repo: the
// ESP-IDF build downloads it). Its 1024 x 600 timing macro is copied as it is. esp_lcd_new_panel_ek79007() checks what
// the real one does (the DSI bus and DPI settings given, a colour depth it can set, 1 to 3 frame buffers) and keeps
// the panel's settings in fake::panel. Reset and init are recorded: the panel is initialized by an init after a reset.
// Mirroring (the controller's scan directions, MADCTL's SHLR and UPDN bits) is kept too: it needs an initialized
// panel, and a reset puts it back to the driver's default (MADCTL 0x01: mirror_x set, mirror_y clear)
#pragma once

#include <stdint.h>
#include "driver/gpio.h"
#include "esp_lcd_mipi_dsi.h"
#include "fake_idf.h"

typedef struct {
    lcd_rgb_element_order_t rgb_ele_order;
    lcd_rgb_data_endian_t data_endian;
    uint32_t bits_per_pixel;
    gpio_num_t reset_gpio_num;
    void* vendor_config;
    struct {
        uint32_t reset_active_high : 1;
    } flags;
} esp_lcd_panel_dev_config_t;

typedef struct {
    int cmd;
    const void* data;
    size_t data_bytes;
    unsigned int delay_ms;
} ek79007_lcd_init_cmd_t;

typedef struct {
    const ek79007_lcd_init_cmd_t* init_cmds;
    uint16_t init_cmds_size;
    struct {
        esp_lcd_dsi_bus_handle_t dsi_bus;
        const esp_lcd_dpi_panel_config_t* dpi_config;
        uint8_t lane_num;
    } mipi_config;
} ek79007_vendor_config_t;

#define EK79007_1024_600_PANEL_60HZ_CONFIG_CF(color_format) \
    {                                                       \
        .virtual_channel = 0,                               \
        .dpi_clk_src = MIPI_DSI_DPI_CLK_SRC_DEFAULT,        \
        .dpi_clock_freq_mhz = 52,                           \
        .in_color_format = color_format,                    \
        .num_fbs = 1,                                       \
        .video_timing = {                                   \
            .h_size = 1024,                                 \
            .v_size = 600,                                  \
            .hsync_pulse_width = 10,                        \
            .hsync_back_porch = 160,                        \
            .hsync_front_porch = 160,                       \
            .vsync_pulse_width = 1,                         \
            .vsync_back_porch = 23,                         \
            .vsync_front_porch = 12,                        \
        },                                                  \
    }

namespace fake {

struct Panel {
    bool made = false;
    esp_lcd_panel_dev_config_t config = {};  // vendor_config is not kept: see dpi and lane_num
    esp_lcd_dpi_panel_config_t dpi = {};
    uint8_t lane_num = 0;
    int resets = 0;
    bool initialized = false;  // init() after a reset: it shows the frame buffer
    bool mirror_x = true;       // MADCTL's SHLR bit, as the driver starts it
    bool mirror_y = false;      // its UPDN bit
};
inline Panel panel;

}  // namespace fake

inline esp_err_t esp_lcd_new_panel_ek79007(const esp_lcd_panel_io_handle_t io,
                                           const esp_lcd_panel_dev_config_t* panel_dev_config,
                                           esp_lcd_panel_handle_t* ret_panel) {
    const esp_err_t error = fake::idf_call("esp_lcd_new_panel_ek79007");
    if (error != ESP_OK) {
        return error;
    }
    const auto* vendor = static_cast<const ek79007_vendor_config_t*>(panel_dev_config->vendor_config);
    if (io != &fake::lcd.io || !fake::lcd.io_made || vendor == nullptr || vendor->mipi_config.dpi_config == nullptr ||
        vendor->mipi_config.dsi_bus != &fake::lcd.bus || !fake::lcd.bus_made) {
        return ESP_ERR_INVALID_ARG;
    }
    const uint32_t bits = panel_dev_config->bits_per_pixel;
    if (bits != 16 && bits != 18 && bits != 24) {
        return ESP_ERR_NOT_SUPPORTED;
    }
    const esp_lcd_dpi_panel_config_t& dpi = *vendor->mipi_config.dpi_config;
    if (dpi.num_fbs < 1 || dpi.num_fbs > 3 || dpi.dpi_clock_freq_mhz <= 0) {
        return ESP_ERR_INVALID_ARG;
    }
    fake::panel.made = true;
    fake::panel.config = *panel_dev_config;
    fake::panel.config.vendor_config = nullptr;
    fake::panel.dpi = dpi;
    fake::panel.lane_num = vendor->mipi_config.lane_num == 0 ? 2 : vendor->mipi_config.lane_num;
    fake::lcd.num_fbs = dpi.num_fbs;
    *ret_panel = &fake::lcd.panel;
    return ESP_OK;
}

inline esp_err_t esp_lcd_panel_reset(esp_lcd_panel_handle_t panel) {
    const esp_err_t error = fake::idf_call("esp_lcd_panel_reset");
    if (error != ESP_OK) {
        return error;
    }
    if (panel != &fake::lcd.panel || !fake::panel.made) {
        return ESP_ERR_INVALID_ARG;
    }
    fake::panel.resets++;
    fake::panel.initialized = false;
    fake::panel.mirror_x = true;
    fake::panel.mirror_y = false;
    return ESP_OK;
}

inline esp_err_t esp_lcd_panel_init(esp_lcd_panel_handle_t panel) {
    const esp_err_t error = fake::idf_call("esp_lcd_panel_init");
    if (error != ESP_OK) {
        return error;
    }
    if (panel != &fake::lcd.panel || !fake::panel.made) {
        return ESP_ERR_INVALID_ARG;
    }
    fake::panel.initialized = fake::panel.resets > 0;
    return ESP_OK;
}

inline esp_err_t esp_lcd_panel_mirror(esp_lcd_panel_handle_t panel, bool mirror_x, bool mirror_y) {
    const esp_err_t error = fake::idf_call("esp_lcd_panel_mirror");
    if (error != ESP_OK) {
        return error;
    }
    if (panel != &fake::lcd.panel || !fake::panel.made) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!fake::panel.initialized) {
        return ESP_ERR_INVALID_STATE;  // the real one sends MADCTL to the panel, which the next init sets back
    }
    fake::panel.mirror_x = mirror_x;
    fake::panel.mirror_y = mirror_y;
    return ESP_OK;
}
