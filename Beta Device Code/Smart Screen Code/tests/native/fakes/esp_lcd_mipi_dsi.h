// esp_lcd_mipi_dsi.h
// Native test fake of the MIPI-DSI bus, its command (DBI) IO and the DPI panel's frame buffer: fake::lcd.frame, RGB565,
// 1024 x 600, which the panel scans out. The firmware draws straight into it, then flushes it from the cache
// (esp_cache.h): only flushed pixels reach the screen (fake::lcd.shown).
// The bus is checked against the ESP32-P4's D-PHY (2 data lanes, up to 1.5 Gbps each) and this board's wiring: the PHY is
// powered from LDO_VO3, and needs 2.5 V, or its PLL never locks (ESP_ERR_TIMEOUT)
#pragma once

#include <stdint.h>
#include <vector>
#include "esp_err.h"
#include "esp_ldo_regulator.h"
#include "esp_lcd_types.h"
#include "fake_idf.h"

typedef enum { MIPI_DSI_PHY_PLLREF_CLK_SRC_DEFAULT = 0 } mipi_dsi_phy_pllref_clock_source_t;
typedef enum { MIPI_DSI_DPI_CLK_SRC_DEFAULT = 0 } mipi_dsi_dpi_clock_source_t;
typedef enum { MIPI_DSI_VIDEO_BURST_TYPE_NON_BURST_SYNC_PULSES = 0 } mipi_dsi_video_burst_type_t;

struct fake_dsi_bus {};
typedef fake_dsi_bus* esp_lcd_dsi_bus_handle_t;

typedef struct {
    int bus_id;
    uint8_t num_data_lanes;
    mipi_dsi_phy_pllref_clock_source_t phy_clk_src;
    float lane_bit_rate_mbps;
    struct {
        uint32_t clock_lane_force_hs : 1;
    } flags;
} esp_lcd_dsi_bus_config_t;

typedef struct {
    uint8_t virtual_channel;
    int lcd_cmd_bits;
    int lcd_param_bits;
} esp_lcd_dbi_io_config_t;

typedef struct {
    uint8_t virtual_channel;
    mipi_dsi_dpi_clock_source_t dpi_clk_src;
    float dpi_clock_freq_mhz;
    lcd_color_format_t in_color_format;
    lcd_color_format_t out_color_format;
    uint8_t num_fbs;
    mipi_dsi_video_burst_type_t video_burst_type;
    esp_lcd_video_timing_t video_timing;
    struct {
        uint32_t use_dma2d : 1;
        uint32_t disable_lp : 1;
        uint32_t disable_frame_ack : 1;
    } flags;
} esp_lcd_dpi_panel_config_t;

namespace fake {

constexpr int LCD_WIDTH = 1024;
constexpr int LCD_HEIGHT = 600;
constexpr int DSI_PHY_LDO = 3;  // on this board, LDO_VO3 powers VDD_MIPI_DPHY
constexpr int DSI_PHY_MV = 2500;
constexpr int DSI_MAX_LANES = 2;  // the ESP32-P4's D-PHY
constexpr float DSI_MAX_LANE_MBPS = 1500;

struct Lcd {
    fake_dsi_bus bus;
    bool bus_made = false;
    esp_lcd_dsi_bus_config_t bus_config = {};
    fake_lcd_panel_io io;
    bool io_made = false;
    esp_lcd_dbi_io_config_t io_config = {};
    fake_lcd_panel panel;
    uint8_t num_fbs = 1;  // the panel's frame buffers: 1 unless the real EK79007 panel is made with others
    std::vector<uint16_t> frame = std::vector<uint16_t>(static_cast<size_t>(LCD_WIDTH) * LCD_HEIGHT, 0);
    // What the panel shows: the frame as of each pixel's last flush
    std::vector<uint16_t> shown = std::vector<uint16_t>(static_cast<size_t>(LCD_WIDTH) * LCD_HEIGHT, 0);
    esp_err_t frame_buffer_error = ESP_OK;
};
inline Lcd lcd;

}  // namespace fake

inline esp_err_t esp_lcd_new_dsi_bus(const esp_lcd_dsi_bus_config_t* bus_config, esp_lcd_dsi_bus_handle_t* ret_bus) {
    const esp_err_t error = fake::idf_call("esp_lcd_new_dsi_bus");
    if (error != ESP_OK) {
        return error;
    }
    if (bus_config->bus_id != 0 || bus_config->num_data_lanes > fake::DSI_MAX_LANES ||
        bus_config->lane_bit_rate_mbps <= 0 || bus_config->lane_bit_rate_mbps > fake::DSI_MAX_LANE_MBPS) {
        return ESP_ERR_INVALID_ARG;
    }
    if (fake::lcd.bus_made) {
        return ESP_ERR_NOT_FOUND;  // the only DSI controller is taken
    }
    if (fake::ldo_mv(fake::DSI_PHY_LDO) != fake::DSI_PHY_MV) {
        return ESP_ERR_TIMEOUT;
    }
    fake::lcd.bus_made = true;
    fake::lcd.bus_config = *bus_config;
    *ret_bus = &fake::lcd.bus;
    return ESP_OK;
}

inline esp_err_t esp_lcd_new_panel_io_dbi(esp_lcd_dsi_bus_handle_t bus, const esp_lcd_dbi_io_config_t* io_config,
                                          esp_lcd_panel_io_handle_t* ret_io) {
    const esp_err_t error = fake::idf_call("esp_lcd_new_panel_io_dbi");
    if (error != ESP_OK) {
        return error;
    }
    if (bus != &fake::lcd.bus || !fake::lcd.bus_made || io_config->virtual_channel > 3) {
        return ESP_ERR_INVALID_ARG;
    }
    fake::lcd.io_made = true;
    fake::lcd.io_config = *io_config;
    *ret_io = &fake::lcd.io;
    return ESP_OK;
}

inline esp_err_t esp_lcd_dpi_panel_get_frame_buffer(esp_lcd_panel_handle_t dpi_panel, uint32_t fb_num, void** fb0,
                                                    ...) {
    if (dpi_panel != &fake::lcd.panel || fb_num < 1 || fb_num > fake::lcd.num_fbs) {
        return ESP_ERR_INVALID_ARG;
    }
    if (fake::lcd.frame_buffer_error != ESP_OK) {
        return fake::lcd.frame_buffer_error;
    }
    *fb0 = fake::lcd.frame.data();
    return ESP_OK;
}
