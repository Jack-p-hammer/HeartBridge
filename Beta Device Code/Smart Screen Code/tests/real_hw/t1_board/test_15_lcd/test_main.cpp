// test_15_lcd
// The 7" LCD and its backlight, as board::init_lcd() starts them (EK79007 over two MIPI-DSI lanes, one RGB565 frame
// buffer in PSRAM, the backlight's PWM on GPIO32): full-screen colours the operator checks for dead or stuck pixels,
// swapped colours and stripes, a one-pixel border that shows the picture lines up with the panel's edges, and the
// backlight dimming and turning off. Images are test_16_images'.
//
// Needs: the screen board with its LCD, its "USB to UART" USB-C to this computer, and someone looking at the screen. No
// SD card, RS485 or speaker
//
#include <unity.h>

#include <stdint.h>
#include "bench.h"
#include "board.h"
#include "esp_cache.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

namespace {

constexpr int WIDTH = board::LCD_WIDTH;
constexpr int HEIGHT = board::LCD_HEIGHT;
constexpr uint32_t PROMPT_TIMEOUT_MS = 120000;
constexpr uint16_t BLACK = 0x0000;  // RGB565
constexpr uint16_t WHITE = 0xFFFF;
constexpr uint16_t RED = 0xF800;
constexpr uint16_t GREEN = 0x07E0;
constexpr uint16_t BLUE = 0x001F;

esp_lcd_panel_handle_t _panel = nullptr;
uint16_t* _frame = nullptr;


// Fill the screen with one colour. Returns how long the fill and the cache write-back took, in milliseconds
double _fill(uint16_t color) {
    const int64_t start = esp_timer_get_time();
    for (int i = 0; i < WIDTH * HEIGHT; i++) {
        _frame[i] = color;
    }
    TEST_ASSERT_EQUAL(ESP_OK, esp_cache_msync(_frame, static_cast<size_t>(WIDTH) * HEIGHT * sizeof(uint16_t),
                                              ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED));
    return (esp_timer_get_time() - start) / 1000.0;
}


void _ask(const char* id, const char* question) {
    bool yes = false;
    if (!bench::prompt_yes_no(id, question, PROMPT_TIMEOUT_MS, yes)) {
        TEST_IGNORE_MESSAGE("no operator to answer");
    }
    TEST_ASSERT_TRUE_MESSAGE(yes, question);
}


void _need_lcd() {
    if (_frame == nullptr) {
        TEST_IGNORE_MESSAGE("the LCD didn't start");
    }
}

}  // namespace


void setUp() {}
void tearDown() {}


void test_lcd_starts() {
    const int64_t start = esp_timer_get_time();
    TEST_ASSERT_EQUAL(ESP_OK, board::init_lcd(&_panel));
    bench::metric("init_ms", (esp_timer_get_time() - start) / 1000.0, "ms");
    void* frame = nullptr;
    TEST_ASSERT_EQUAL(ESP_OK, esp_lcd_dpi_panel_get_frame_buffer(_panel, 1, &frame));
    _frame = static_cast<uint16_t*>(frame);
    bench::metric("fill_ms", _fill(BLACK), "ms");
    TEST_ASSERT_EQUAL(ESP_OK, board::set_backlight(100));
}


void test_red() {
    _need_lcd();
    _fill(RED);
    _ask("red", "Is the whole screen solid RED (not blue), with no dark or bright dots, lines or flicker?");
}


void test_green() {
    _need_lcd();
    _fill(GREEN);
    _ask("green", "Is the whole screen solid GREEN, with no dark or bright dots or lines?");
}


void test_blue() {
    _need_lcd();
    _fill(BLUE);
    _ask("blue", "Is the whole screen solid BLUE (not red), with no dark or bright dots or lines?");
}


void test_white() {
    _need_lcd();
    _fill(WHITE);
    _ask("white", "Is the whole screen evenly WHITE, with no dark dots, lines or dim patches?");
}


void test_black() {
    _need_lcd();
    _fill(BLACK);
    _ask("black", "Is the whole screen BLACK, with no lit dots or lines (the backlight's glow is fine)?");
}


// White on the outermost row and column: a picture shifted by a pixel loses one edge
void test_border() {
    _need_lcd();
    for (int i = 0; i < WIDTH * HEIGHT; i++) {
        const int x = i % WIDTH;
        const int y = i / WIDTH;
        _frame[i] = (x == 0 || y == 0 || x == WIDTH - 1 || y == HEIGHT - 1) ? WHITE : BLACK;
    }
    TEST_ASSERT_EQUAL(ESP_OK, esp_cache_msync(_frame, static_cast<size_t>(WIDTH) * HEIGHT * sizeof(uint16_t),
                                              ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED));
    _ask("border", "Is there a thin white line along ALL FOUR edges of the screen, none missing or doubled?");
}


void test_backlight_dims_and_turns_off() {
    _need_lcd();
    _fill(WHITE);
    TEST_ASSERT_EQUAL(ESP_OK, board::set_backlight(100));
    vTaskDelay(pdMS_TO_TICKS(1500));
    TEST_ASSERT_EQUAL(ESP_OK, board::set_backlight(20));
    vTaskDelay(pdMS_TO_TICKS(1500));
    TEST_ASSERT_EQUAL(ESP_OK, board::set_backlight(0));
    _ask("backlight", "Did the white screen go from bright, to dim, to dark (backlight off) over 3 seconds?");
    TEST_ASSERT_EQUAL(ESP_OK, board::set_backlight(100));
}


extern "C" void app_main(void) {
    bench::begin("test_15_lcd");
    UNITY_BEGIN();
    RUN_TEST(test_lcd_starts);
    RUN_TEST(test_red);
    RUN_TEST(test_green);
    RUN_TEST(test_blue);
    RUN_TEST(test_white);
    RUN_TEST(test_black);
    RUN_TEST(test_border);
    RUN_TEST(test_backlight_dims_and_turns_off);
    UNITY_END();
    bench::end();
}
