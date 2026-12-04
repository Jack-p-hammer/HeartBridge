// board.h
// The Waveshare ESP32-P4-WIFI6-Touch-LCD-7B's pins, and bringing up its SD card, LCD and I2C bus. Pins and settings are
// from Waveshare's board support package for this board (waveshare/esp32_p4_wifi6_touch_lcd_7b 3.0.2, Apache-2.0).
// That package isn't used itself: it builds LVGL, whose compile flags break on this project's path (it has spaces).
#pragma once

#include "driver/gpio.h"
#include "driver/i2c_master.h"
#include "esp_err.h"
#include "esp_lcd_types.h"

namespace board {

// LCD: EK79007, 1024x600, MIPI-DSI 2 lanes
constexpr int LCD_WIDTH = 1024;
constexpr int LCD_HEIGHT = 600;
constexpr gpio_num_t LCD_BACKLIGHT_PIN = GPIO_NUM_32;  // PWM, active low
constexpr gpio_num_t LCD_RESET_PIN = GPIO_NUM_33;

// I2C, to the ES8311 audio codec
constexpr i2c_port_t I2C_PORT = I2C_NUM_1;
constexpr gpio_num_t I2C_SCL_PIN = GPIO_NUM_8;
constexpr gpio_num_t I2C_SDA_PIN = GPIO_NUM_7;

// I2S, to the ES8311
constexpr gpio_num_t I2S_MCLK_PIN = GPIO_NUM_13;
constexpr gpio_num_t I2S_BCLK_PIN = GPIO_NUM_12;
constexpr gpio_num_t I2S_WS_PIN = GPIO_NUM_10;
constexpr gpio_num_t I2S_DOUT_PIN = GPIO_NUM_9;
constexpr gpio_num_t POWER_AMP_PIN = GPIO_NUM_53;  // NS4150B enable, active high

// microSD, SDMMC slot 0 (its IO MUX pins: CLK 43, CMD 44, D0-D3 39-42), 4-bit
constexpr char SD_MOUNT_POINT[] = "/sdcard";

// Mount the microSD card's FAT file system at SD_MOUNT_POINT. Returns ESP_OK, or the error (e.g. no card)
esp_err_t mount_sd_card();

// Start the LCD: power the DSI PHY, start the EK79007 with one frame buffer, and set up the backlight PWM (left off).
// panel gets the panel's handle. Returns ESP_OK, or the error
esp_err_t init_lcd(esp_lcd_panel_handle_t* panel);

// Set the backlight, 0 to 100 percent. Returns ESP_OK, or the error
esp_err_t set_backlight(int percent);

// Start the I2C bus. bus gets its handle. Returns ESP_OK, or the error
esp_err_t init_i2c(i2c_master_bus_handle_t* bus);

}  // namespace board
