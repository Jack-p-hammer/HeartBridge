// test_00_board
// Tier 0 (the module on the fake drivers): board.cpp, the board's bring-up, on fakes of the ESP-IDF calls it makes,
// which model this board's wiring: the microSD card on SDMMC slot 0 powered from LDO_VO4, the MIPI DSI PHY powered from
// LDO_VO3 at 2.5 V, the backlight lit while its PWM pin is low. Covers mounting the card, starting the LCD, the
// backlight and the I2C bus, each step failing, and that the pins and settings are those of Waveshare's board support
// package for this board (waveshare/esp32_p4_wifi6_touch_lcd_7b 3.0.2)
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include <algorithm>

#include "with_board.h"

namespace {

// How brightly the backlight is lit, 0 to 1: the time its pin is low
float backlight() {
    return static_cast<float>(fake::pin_low_fraction(board::LCD_BACKLIGHT_PIN));
}

void assert_calls(const std::vector<std::string>& expected) {
    std::string expected_text;
    for (const std::string& call : expected) {
        expected_text += call + " ";
    }
    std::string actual_text;
    for (const std::string& call : fake::idf.calls) {
        actual_text += call + " ";
    }
    TEST_ASSERT_EQUAL_STRING(expected_text.c_str(), actual_text.c_str());
}

const std::vector<std::string> SD_CALLS = {"sd_pwr_ctrl_new_on_chip_ldo", "esp_vfs_fat_sdmmc_mount"};
const std::vector<std::string> LCD_CALLS = {"ledc_timer_config",         "ledc_channel_config",
                                            "esp_ldo_acquire_channel",   "esp_lcd_new_dsi_bus",
                                            "esp_lcd_new_panel_io_dbi",  "esp_lcd_new_panel_ek79007",
                                            "esp_lcd_panel_reset",       "esp_lcd_panel_init"};

esp_lcd_panel_handle_t init_lcd() {
    esp_lcd_panel_handle_t panel = nullptr;
    TEST_ASSERT_EQUAL(ESP_OK, board::init_lcd(&panel));
    return panel;
}

}  // namespace

void setUp() {
    reset_fakes();
    fake::sd.mounted = false;  // until board::mount_sd_card()
}

void tearDown() {
}

// --- The pins ---

void test_the_pins_are_the_board_support_packages() {
    // esp32_p4_wifi6_touch_lcd_7b.h: BSP_LCD_BACKLIGHT, BSP_LCD_RST, BSP_I2C_SCL/SDA, BSP_I2S_*, BSP_POWER_AMP_IO, and
    // CONFIG_BSP_I2C_NUM's default
    TEST_ASSERT_EQUAL(32, board::LCD_BACKLIGHT_PIN);
    TEST_ASSERT_EQUAL(33, board::LCD_RESET_PIN);
    TEST_ASSERT_EQUAL(1, board::I2C_PORT);
    TEST_ASSERT_EQUAL(8, board::I2C_SCL_PIN);
    TEST_ASSERT_EQUAL(7, board::I2C_SDA_PIN);
    TEST_ASSERT_EQUAL(13, board::I2S_MCLK_PIN);
    TEST_ASSERT_EQUAL(12, board::I2S_BCLK_PIN);
    TEST_ASSERT_EQUAL(10, board::I2S_WS_PIN);
    TEST_ASSERT_EQUAL(9, board::I2S_DOUT_PIN);
    TEST_ASSERT_EQUAL(53, board::POWER_AMP_PIN);
    TEST_ASSERT_EQUAL(1024, board::LCD_WIDTH);
    TEST_ASSERT_EQUAL(600, board::LCD_HEIGHT);
    TEST_ASSERT_EQUAL_STRING("/sdcard", board::SD_MOUNT_POINT);
}

// --- mount_sd_card() ---

void test_mount_powers_the_card_from_ldo_vo4_then_mounts_it_4_bit_on_slot_0_at_40_mhz() {
    TEST_ASSERT_EQUAL(ESP_OK, board::mount_sd_card());
    assert_calls(SD_CALLS);
    TEST_ASSERT_EQUAL(fake::LDO_ADJUSTABLE, fake::ldo_mv(4));
    TEST_ASSERT_EQUAL_PTR(&fake::ldo.handles[4], fake::sdmmc.host.pwr_ctrl_handle);
    TEST_ASSERT_EQUAL(SDMMC_HOST_SLOT_0, fake::sdmmc.host.slot);  // the default is slot 1
    TEST_ASSERT_EQUAL(SDMMC_FREQ_HIGHSPEED, fake::sdmmc.host.max_freq_khz);
    TEST_ASSERT_TRUE(fake::sdmmc.host.flags & SDMMC_HOST_FLAG_4BIT);
    // Slot 0's IO MUX pins, which are the BSP's BSP_SD_* pins
    TEST_ASSERT_EQUAL(43, fake::sdmmc.slot.clk);
    TEST_ASSERT_EQUAL(44, fake::sdmmc.slot.cmd);
    TEST_ASSERT_EQUAL(39, fake::sdmmc.slot.d0);
    TEST_ASSERT_EQUAL(40, fake::sdmmc.slot.d1);
    TEST_ASSERT_EQUAL(41, fake::sdmmc.slot.d2);
    TEST_ASSERT_EQUAL(42, fake::sdmmc.slot.d3);
    TEST_ASSERT_EQUAL(4, fake::sdmmc.slot.width);
    TEST_ASSERT_EQUAL(GPIO_NUM_NC, fake::sdmmc.slot.cd);
    TEST_ASSERT_EQUAL(GPIO_NUM_NC, fake::sdmmc.slot.wp);
    TEST_ASSERT_EQUAL_STRING("/sdcard", fake::sdmmc.base_path.c_str());
    TEST_ASSERT_EQUAL(64 * 1024, fake::sdmmc.mount_config.allocation_unit_size);
    TEST_ASSERT_TRUE(fake::sd.mounted);
    TEST_ASSERT_EQUAL(1, count_logs('I', "board: SD card mounted: SD32G, 30436 MB"));
}

void test_mount_allows_a_prompt_and_an_image_open_at_once() {
    TEST_ASSERT_EQUAL(ESP_OK, board::mount_sd_card());
    TEST_ASSERT_EQUAL(4, fake::sdmmc.mount_config.max_files);  // the BSP's 5 isn't needed
    sd_write("audio/a.wav", {1});
    sd_write("images/a.jpg", {1});
    FILE* prompt = fake_sd_fopen("/sdcard/audio/a.wav", "rb");
    FILE* image = fake_sd_fopen("/sdcard/images/a.jpg", "rb");
    TEST_ASSERT_NOT_NULL(prompt);
    TEST_ASSERT_NOT_NULL(image);
    fake_sd_fclose(prompt);
    fake_sd_fclose(image);
}

void test_mount_never_formats_a_card_it_cant_read() {
    fake::sdmmc.card_is_fat = false;  // e.g. exFAT, or corrupted
    TEST_ASSERT_EQUAL(ESP_FAIL, board::mount_sd_card());
    TEST_ASSERT_FALSE(fake::sdmmc.mount_config.format_if_mount_failed);
    TEST_ASSERT_FALSE(fake::sdmmc.card_erased);
    TEST_ASSERT_FALSE(fake::sd.mounted);
    TEST_ASSERT_EQUAL(0, count_logs('I', "SD card mounted"));
}

void test_mount_without_a_card_returns_the_error() {
    fake::sdmmc.card_present = false;
    TEST_ASSERT_EQUAL(ESP_ERR_TIMEOUT, board::mount_sd_card());
    TEST_ASSERT_FALSE(fake::sd.mounted);
}

void test_mount_returns_either_steps_error_and_stops_there() {
    for (size_t step = 0; step < SD_CALLS.size(); step++) {
        setUp();
        fake::idf.errors[SD_CALLS[step]] = ESP_ERR_NO_MEM;
        TEST_ASSERT_EQUAL_MESSAGE(ESP_ERR_NO_MEM, board::mount_sd_card(), SD_CALLS[step].c_str());
        assert_calls(std::vector<std::string>(SD_CALLS.begin(), SD_CALLS.begin() + step + 1));
        TEST_ASSERT_FALSE(fake::sd.mounted);
    }
}

// --- init_lcd() ---

void test_init_lcd_starts_the_backlight_pwm_then_the_dsi_phy_bus_and_panel() {
    const esp_lcd_panel_handle_t panel = init_lcd();
    assert_calls(LCD_CALLS);
    TEST_ASSERT_EQUAL_PTR(&fake::lcd.panel, panel);
    TEST_ASSERT_EQUAL(1, fake::panel.resets);
    TEST_ASSERT_TRUE(fake::panel.initialized);  // init after the reset
    // display.cpp then draws into the panel's frame buffer
    void* frame = nullptr;
    TEST_ASSERT_EQUAL(ESP_OK, esp_lcd_dpi_panel_get_frame_buffer(panel, 1, &frame));
    TEST_ASSERT_EQUAL_PTR(fake::lcd.frame.data(), frame);
}

void test_the_backlight_is_a_5_khz_10_bit_pwm_and_left_off() {
    init_lcd();
    const ledc_timer_config_t& timer = fake::ledc.timers[LEDC_TIMER_1];
    TEST_ASSERT_TRUE(fake::ledc.timer_configured[LEDC_TIMER_1]);
    TEST_ASSERT_EQUAL(5000, timer.freq_hz);
    TEST_ASSERT_EQUAL(LEDC_TIMER_10_BIT, timer.duty_resolution);
    TEST_ASSERT_EQUAL(LEDC_AUTO_CLK, timer.clk_cfg);
    const ledc_channel_config_t& channel = fake::ledc.channels[LEDC_CHANNEL_1];
    TEST_ASSERT_TRUE(fake::ledc.channel_configured[LEDC_CHANNEL_1]);
    TEST_ASSERT_EQUAL(32, channel.gpio_num);
    TEST_ASSERT_EQUAL(LEDC_TIMER_1, channel.timer_sel);
    TEST_ASSERT_TRUE(channel.flags.output_invert);  // the backlight is lit while its pin is low
    TEST_ASSERT_EQUAL_FLOAT(0.0f, backlight());     // off, so nothing shows before the first frame
}

void test_the_dsi_phy_gets_2_5_v_from_ldo_vo3_and_the_bus_2_lanes_at_1_gbps() {
    init_lcd();
    TEST_ASSERT_EQUAL(2500, fake::ldo_mv(3));
    TEST_ASSERT_EQUAL(0, fake::lcd.bus_config.bus_id);
    TEST_ASSERT_EQUAL(2, fake::lcd.bus_config.num_data_lanes);
    TEST_ASSERT_EQUAL_FLOAT(1000, fake::lcd.bus_config.lane_bit_rate_mbps);
    // Commands to the panel: 8-bit commands and parameters on virtual channel 0
    TEST_ASSERT_EQUAL(0, fake::lcd.io_config.virtual_channel);
    TEST_ASSERT_EQUAL(8, fake::lcd.io_config.lcd_cmd_bits);
    TEST_ASSERT_EQUAL(8, fake::lcd.io_config.lcd_param_bits);
}

void test_the_panel_is_1024x600_rgb565_with_the_one_frame_buffer_display_draws_into() {
    init_lcd();
    const esp_lcd_dpi_panel_config_t& dpi = fake::panel.dpi;
    TEST_ASSERT_EQUAL(board::LCD_WIDTH, dpi.video_timing.h_size);
    TEST_ASSERT_EQUAL(board::LCD_HEIGHT, dpi.video_timing.v_size);
    // display.cpp's frame is RGB565 (uint16_t a pixel), and the panel is told 16 bits a pixel to match
    TEST_ASSERT_EQUAL(LCD_COLOR_FMT_RGB565, dpi.in_color_format);
    TEST_ASSERT_EQUAL(16, fake::panel.config.bits_per_pixel);
    TEST_ASSERT_EQUAL(LCD_RGB_ELEMENT_ORDER_RGB, fake::panel.config.rgb_ele_order);
    TEST_ASSERT_EQUAL(1, dpi.num_fbs);  // display.cpp asks for frame buffer 1 of 1 (the BSP makes 3, for LVGL)
    TEST_ASSERT_EQUAL(33, fake::panel.config.reset_gpio_num);
    TEST_ASSERT_EQUAL(2, fake::panel.lane_num);
}

// The screen is mounted upside down, but the panel ignores the EK79007's scan direction bits (MADCTL), so they're
// left at the driver's default (0x01) and display.cpp turns the picture itself
void test_the_panel_keeps_the_drivers_scan_directions() {
    init_lcd();
    TEST_ASSERT_TRUE(fake::panel.initialized);
    TEST_ASSERT_TRUE(fake::panel.mirror_x);
    TEST_ASSERT_FALSE(fake::panel.mirror_y);
    TEST_ASSERT_TRUE(std::find(fake::idf.calls.begin(), fake::idf.calls.end(), "esp_lcd_panel_mirror") ==
                     fake::idf.calls.end());
}

void test_the_panels_timing_is_60_hz_and_fits_the_dsi_lanes() {
    init_lcd();
    const esp_lcd_dpi_panel_config_t& dpi = fake::panel.dpi;
    const esp_lcd_video_timing_t& t = dpi.video_timing;
    const double line = t.h_size + t.hsync_pulse_width + t.hsync_back_porch + t.hsync_front_porch;
    const double frame = t.v_size + t.vsync_pulse_width + t.vsync_back_porch + t.vsync_front_porch;
    const double hz = dpi.dpi_clock_freq_mhz * 1e6 / (line * frame);
    TEST_ASSERT_TRUE_MESSAGE(hz > 59 && hz < 62, "frame rate");
    // The lanes carry every pixel, even at 24 bits each
    TEST_ASSERT_TRUE(dpi.dpi_clock_freq_mhz * 24 < fake::lcd.bus_config.num_data_lanes *
                                                       fake::lcd.bus_config.lane_bit_rate_mbps);
}

void test_the_sd_card_and_the_dsi_phy_each_have_their_own_ldo() {
    TEST_ASSERT_EQUAL(ESP_OK, board::mount_sd_card());
    init_lcd();
    TEST_ASSERT_EQUAL(2, fake::ldo.channels.size());
}

void test_init_lcd_returns_any_steps_error_and_stops_there() {
    for (size_t step = 0; step < LCD_CALLS.size(); step++) {
        setUp();
        fake::idf.errors[LCD_CALLS[step]] = ESP_ERR_NO_MEM;
        esp_lcd_panel_handle_t panel = nullptr;
        TEST_ASSERT_EQUAL_MESSAGE(ESP_ERR_NO_MEM, board::init_lcd(&panel), LCD_CALLS[step].c_str());
        assert_calls(std::vector<std::string>(LCD_CALLS.begin(), LCD_CALLS.begin() + step + 1));
        TEST_ASSERT_FALSE(fake::panel.initialized);
    }
}

// --- set_backlight() ---

void test_set_backlight_lights_it_in_proportion_as_the_bsp_does() {
    init_lcd();
    const int cases[] = {100, 50, 25, 1, 0};
    for (int percent : cases) {
        TEST_ASSERT_EQUAL(ESP_OK, board::set_backlight(percent));
        TEST_ASSERT_EQUAL(1023u * percent / 100, fake::ledc.duty[LEDC_CHANNEL_1]);  // the BSP's 100% = 1023
        TEST_ASSERT_FLOAT_WITHIN(0.002f, percent / 100.0f, backlight());
    }
}

void test_set_backlight_clamps_to_0_and_100_percent() {
    init_lcd();
    TEST_ASSERT_EQUAL(ESP_OK, board::set_backlight(150));
    TEST_ASSERT_EQUAL(1023, fake::ledc.duty[LEDC_CHANNEL_1]);
    TEST_ASSERT_EQUAL(ESP_OK, board::set_backlight(-10));
    TEST_ASSERT_EQUAL(0, fake::ledc.duty[LEDC_CHANNEL_1]);
}

void test_set_backlight_before_init_lcd_fails() {
    TEST_ASSERT_EQUAL(ESP_ERR_INVALID_STATE, board::set_backlight(100));
}

void test_set_backlight_returns_either_steps_error_and_leaves_the_backlight() {
    const char* const steps[] = {"ledc_set_duty", "ledc_update_duty"};
    for (const char* step : steps) {
        setUp();
        init_lcd();
        fake::idf.calls.clear();
        fake::idf.errors[step] = ESP_FAIL;
        TEST_ASSERT_EQUAL_MESSAGE(ESP_FAIL, board::set_backlight(100), step);
        TEST_ASSERT_EQUAL_STRING(step, fake::idf.calls.back().c_str());
        TEST_ASSERT_EQUAL_FLOAT(0.0f, backlight());
    }
}

// --- init_i2c() ---

void test_init_i2c_starts_i2c1_on_gpio7_and_8_with_pullups() {
    i2c_master_bus_handle_t bus = nullptr;
    TEST_ASSERT_EQUAL(ESP_OK, board::init_i2c(&bus));
    TEST_ASSERT_EQUAL_PTR(&fake::i2c.bus, bus);
    TEST_ASSERT_EQUAL(I2C_NUM_1, fake::i2c.config.i2c_port);
    TEST_ASSERT_EQUAL(7, fake::i2c.config.sda_io_num);
    TEST_ASSERT_EQUAL(8, fake::i2c.config.scl_io_num);
    TEST_ASSERT_EQUAL(I2C_CLK_SRC_DEFAULT, fake::i2c.config.clk_source);
    TEST_ASSERT_EQUAL(7, fake::i2c.config.glitch_ignore_cnt);
    TEST_ASSERT_TRUE(fake::i2c.config.flags.enable_internal_pullup);
}

void test_init_i2c_returns_the_error() {
    fake::idf.errors["i2c_new_master_bus"] = ESP_ERR_NO_MEM;
    i2c_master_bus_handle_t bus = nullptr;
    TEST_ASSERT_EQUAL(ESP_ERR_NO_MEM, board::init_i2c(&bus));
    TEST_ASSERT_NULL(bus);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_pins_are_the_board_support_packages);
    RUN_TEST(test_mount_powers_the_card_from_ldo_vo4_then_mounts_it_4_bit_on_slot_0_at_40_mhz);
    RUN_TEST(test_mount_allows_a_prompt_and_an_image_open_at_once);
    RUN_TEST(test_mount_never_formats_a_card_it_cant_read);
    RUN_TEST(test_mount_without_a_card_returns_the_error);
    RUN_TEST(test_mount_returns_either_steps_error_and_stops_there);
    RUN_TEST(test_init_lcd_starts_the_backlight_pwm_then_the_dsi_phy_bus_and_panel);
    RUN_TEST(test_the_backlight_is_a_5_khz_10_bit_pwm_and_left_off);
    RUN_TEST(test_the_dsi_phy_gets_2_5_v_from_ldo_vo3_and_the_bus_2_lanes_at_1_gbps);
    RUN_TEST(test_the_panel_is_1024x600_rgb565_with_the_one_frame_buffer_display_draws_into);
    RUN_TEST(test_the_panel_keeps_the_drivers_scan_directions);
    RUN_TEST(test_the_panels_timing_is_60_hz_and_fits_the_dsi_lanes);
    RUN_TEST(test_the_sd_card_and_the_dsi_phy_each_have_their_own_ldo);
    RUN_TEST(test_init_lcd_returns_any_steps_error_and_stops_there);
    RUN_TEST(test_set_backlight_lights_it_in_proportion_as_the_bsp_does);
    RUN_TEST(test_set_backlight_clamps_to_0_and_100_percent);
    RUN_TEST(test_set_backlight_before_init_lcd_fails);
    RUN_TEST(test_set_backlight_returns_either_steps_error_and_leaves_the_backlight);
    RUN_TEST(test_init_i2c_starts_i2c1_on_gpio7_and_8_with_pullups);
    RUN_TEST(test_init_i2c_returns_the_error);
    return UNITY_END();
}
