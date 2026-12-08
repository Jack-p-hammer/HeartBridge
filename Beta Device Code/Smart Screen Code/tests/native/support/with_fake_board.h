// with_fake_board.h
// board.cpp's functions, faked, for the suites that test the modules on top of it (display, audio, bus): each records
// its call and returns what fake::board (fake_board.h) says, so a test can fail any part of the board in one line. The
// real board.h is used, so its pins and the screen's size are the real ones. Mounting the card is what lets fake_sd.h
// open files. The real board.cpp has its own suite (with_board.h, test_00_board)
#pragma once

#include <string>
#include "board.h"
#include "driver/i2c_master.h"
#include "esp_lcd_mipi_dsi.h"
#include "fake_board.h"
#include "fake_sd.h"

namespace board {

esp_err_t mount_sd_card() {
    fake::board.calls.push_back("mount_sd_card");
    fake::sd.mounted = fake::board.sd_error == ESP_OK;
    return fake::board.sd_error;
}

esp_err_t init_lcd(esp_lcd_panel_handle_t* panel) {
    fake::board.calls.push_back("init_lcd");
    if (fake::board.lcd_error != ESP_OK) {
        return fake::board.lcd_error;
    }
    *panel = &fake::lcd.panel;
    return ESP_OK;
}

esp_err_t set_backlight(int percent) {
    fake::board.calls.push_back("set_backlight(" + std::to_string(percent) + ")");
    if (fake::board.backlight_error != ESP_OK) {
        return fake::board.backlight_error;
    }
    fake::board.backlight_percent = percent;
    return ESP_OK;
}

esp_err_t init_i2c(i2c_master_bus_handle_t* bus) {
    fake::board.calls.push_back("init_i2c");
    if (fake::board.i2c_error != ESP_OK) {
        return fake::board.i2c_error;
    }
    *bus = &fake::i2c.bus;
    return ESP_OK;
}

}  // namespace board
