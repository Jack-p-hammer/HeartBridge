// esp_lcd_types.h
// Native test fake of ESP-IDF's LCD handles and types. The panel is made by board::init_lcd(): the real one
// (esp_lcd_ek79007.h) or the faked one in with_fake_board.h, which both give fake::lcd.panel
#pragma once

#include <stdint.h>

struct fake_lcd_panel {};
typedef fake_lcd_panel* esp_lcd_panel_handle_t;
struct fake_lcd_panel_io {};
typedef fake_lcd_panel_io* esp_lcd_panel_io_handle_t;

typedef enum { LCD_RGB_ELEMENT_ORDER_RGB = 0, LCD_RGB_ELEMENT_ORDER_BGR } lcd_rgb_element_order_t;
typedef enum { LCD_RGB_DATA_ENDIAN_BIG = 0, LCD_RGB_DATA_ENDIAN_LITTLE } lcd_rgb_data_endian_t;
typedef enum { LCD_COLOR_FMT_RGB565 = 1, LCD_COLOR_FMT_RGB666, LCD_COLOR_FMT_RGB888 } lcd_color_format_t;

typedef struct {
    uint32_t h_size;
    uint32_t v_size;
    uint32_t hsync_pulse_width;
    uint32_t hsync_back_porch;
    uint32_t hsync_front_porch;
    uint32_t vsync_pulse_width;
    uint32_t vsync_back_porch;
    uint32_t vsync_front_porch;
} esp_lcd_video_timing_t;
