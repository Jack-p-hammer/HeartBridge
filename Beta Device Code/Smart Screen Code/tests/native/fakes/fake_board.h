// fake_board.h
// The state of board.cpp's faked functions (support/with_fake_board.h), here so reset_fakes() can reset it. The suites
// that test the real board.cpp (support/with_board.h) don't use it
#pragma once

#include <string>
#include <vector>
#include "esp_err.h"

namespace fake {

struct Board {
    std::vector<std::string> calls;  // e.g. "mount_sd_card", "set_backlight(100)"
    esp_err_t sd_error = ESP_OK;
    esp_err_t lcd_error = ESP_OK;
    esp_err_t backlight_error = ESP_OK;
    esp_err_t i2c_error = ESP_OK;
    int backlight_percent = 0;  // off until set_backlight(), as init_lcd() leaves it
};
inline Board board;

}  // namespace fake
