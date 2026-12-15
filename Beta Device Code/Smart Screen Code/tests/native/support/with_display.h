// with_display.h
// The real display.cpp, on the fake LCD, cache and JPEG decoder, with its files on the fake SD card (fake_sd.h).
// reset_display() puts it back the way it is at power-up, before display::init(), freeing its buffers
#pragma once

#include "native_test.h"

#define fopen fake_sd_fopen
#define fread fake_sd_fread
#define fclose fake_sd_fclose
#include "display.cpp"
#undef fopen
#undef fread
#undef fclose

inline void reset_display() {
    free(display::_jpeg_file);
    free(display::_background);
    free(display::_decoded);
    display::_ready = false;
    display::_panel = nullptr;
    display::_frame = nullptr;
    display::_background = nullptr;
    display::_decoded = nullptr;
    display::_background_bytes = 0;
    display::_jpeg = nullptr;
    display::_jpeg_file = nullptr;
    display::_jpeg_file_capacity = 0;
    display::_timer = {};
    display::_voltage = {};
    display::_error_code = {};
    display::_error_state = {};
}

// Where the screen's pixel (x, y), as the user sees it, is in the frame buffer. The screen is mounted upside down, and
// the panel scans the frame buffer as it is (it ignores the EK79007's scan direction bits), so the user's top-left
// pixel is the frame buffer's last
inline size_t screen_index(int x, int y) {
    return static_cast<size_t>(fake::LCD_HEIGHT - 1 - y) * fake::LCD_WIDTH + (fake::LCD_WIDTH - 1 - x);
}

// The screen's pixel at (x, y), as the user sees it (only what's been flushed from the cache)
inline uint16_t shown(int x, int y) {
    return fake::lcd.shown[screen_index(x, y)];
}

// Whether every pixel shown is what the frame buffer holds: nothing drawn was left unflushed
inline bool everything_flushed() {
    return fake::lcd.shown == fake::lcd.frame;
}

// Whether the screen shows this image (the fake decoder's pixels for these file bytes), scaled from width x height
inline bool screen_shows_image(const std::vector<uint8_t>& bytes, uint32_t width = fake::LCD_WIDTH,
                               uint32_t height = fake::LCD_HEIGHT) {
    const uint32_t seed = fake::jpeg_seed(bytes.data(), bytes.size());
    for (int y = 0; y < fake::LCD_HEIGHT; y++) {
        const uint32_t source_y = static_cast<uint32_t>(y) * height / fake::LCD_HEIGHT;
        for (int x = 0; x < fake::LCD_WIDTH; x++) {
            const uint32_t source_x = static_cast<uint32_t>(x) * width / fake::LCD_WIDTH;
            if (shown(x, y) != fake::jpeg_pixel(seed, source_x, source_y)) {
                return false;
            }
        }
    }
    return true;
}

inline bool screen_is(uint16_t color) {
    for (uint16_t pixel : fake::lcd.shown) {
        if (pixel != color) {
            return false;
        }
    }
    return true;
}
