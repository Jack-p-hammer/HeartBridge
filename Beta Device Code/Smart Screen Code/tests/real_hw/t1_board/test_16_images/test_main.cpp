// test_16_images
// Every image on the SD card decodes and draws the way the firmware draws it (display::init(), then
// display::show_image(), through the hardware JPEG decoder), fast enough for the main board, which waits 500 ms for an
// IMG reply; the operator checks they look right. Then the CPR timer, the battery voltage and an error code drawn over
// them, and a missing image reporting NOFILE. The card's images are this screen's side's (test_11_sd_files checks which).
//
// Needs: the screen board with its LCD and its SD card in, its "USB to UART" USB-C to this computer, and someone
// looking at the screen. No RS485 or speaker
//
#include <unity.h>

#include <dirent.h>
#include <string.h>
#include "bench.h"
#include "board.h"
#include "display.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "status.h"

namespace {

constexpr char IMAGES[] = "/sdcard/images";
constexpr char TIMER_IMAGE[] = "StartUp.jpg";
constexpr uint32_t TIMER_SEC = 3725;  // 1:02:05
constexpr float BATTERY_V = 24.3f;
constexpr char ERROR_IMAGE[] = "abort.jpg";
constexpr char ERROR_CODE[] = "SCREEN_AUDIO_FAILED";  // the longest name and state
constexpr char ERROR_STATE[] = "UNFOLD_CUT_CLOTHES";
constexpr uint32_t SHOW_EACH_MS = 1500;
constexpr uint32_t PROMPT_TIMEOUT_MS = 120000;

bool _ready = false;


void _ask(const char* id, const char* question) {
    bool yes = false;
    if (!bench::prompt_yes_no(id, question, PROMPT_TIMEOUT_MS, yes)) {
        TEST_IGNORE_MESSAGE("no operator to answer");
    }
    TEST_ASSERT_TRUE_MESSAGE(yes, question);
}


void _need_display() {
    if (!_ready) {
        TEST_IGNORE_MESSAGE("no card or no display");
    }
}

}  // namespace


void setUp() {}
void tearDown() {}


void test_card_and_display_start() {
    TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, board::mount_sd_card(), "no card: see test_10_sd_card");
    const int64_t start = esp_timer_get_time();
    const Status status = display::init();
    bench::metric("display_init_ms", (esp_timer_get_time() - start) / 1000.0, "ms");
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(Status::OK), static_cast<int>(status),
                              "display::init() failed: see the log, and test_15_lcd");
    _ready = true;
}


void test_every_image_draws() {
    _need_display();
    DIR* folder = opendir(IMAGES);
    TEST_ASSERT_NOT_NULL(folder);
    int shown = 0;
    int64_t slowest_us = 0;
    for (dirent* entry = readdir(folder); entry != nullptr; entry = readdir(folder)) {
        if (entry->d_type != DT_REG) {
            continue;
        }
        const int64_t start = esp_timer_get_time();
        const Status status = display::show_image(entry->d_name);
        const int64_t took = esp_timer_get_time() - start;
        slowest_us = took > slowest_us ? took : slowest_us;
        bench::info("%s: %.0f ms", entry->d_name, took / 1000.0);
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(Status::OK), static_cast<int>(status), entry->d_name);
        shown++;
        vTaskDelay(pdMS_TO_TICKS(SHOW_EACH_MS));
    }
    closedir(folder);
    bench::metric("images_shown", shown, "files");
    bench::metric("slowest_show_ms", slowest_us / 1000.0, "ms");
    TEST_ASSERT_GREATER_THAN_MESSAGE(0, shown, "images/ is empty");
    _ask("images", "Did every image fill the screen, the right way up, with natural colours and no stripes, tearing or "
                   "garbled blocks?");
}


void test_timer_draws_over_an_image() {
    _need_display();
    TEST_ASSERT_EQUAL(static_cast<int>(Status::OK), static_cast<int>(display::show_image(TIMER_IMAGE)));
    TEST_ASSERT_EQUAL(static_cast<int>(Status::OK), static_cast<int>(display::draw_timer(TIMER_SEC)));
    _ask("timer", "Does the bottom-right corner show 1:02:05 in black, over the start-up image?");
}


void test_voltage_draws_on_black() {
    _need_display();
    const float volts = BATTERY_V;
    TEST_ASSERT_EQUAL(static_cast<int>(Status::OK), static_cast<int>(display::clear()));
    TEST_ASSERT_EQUAL(static_cast<int>(Status::OK), static_cast<int>(display::draw_voltage(&volts)));
    _ask("voltage", "Does the middle of the black screen say \"Battery: 24.3 V\" in white?");
}


void test_error_code_draws_over_the_abort_image() {
    _need_display();
    TEST_ASSERT_EQUAL(static_cast<int>(Status::OK), static_cast<int>(display::show_image(ERROR_IMAGE)));
    TEST_ASSERT_EQUAL(static_cast<int>(Status::OK), static_cast<int>(display::draw_error_code(ERROR_CODE, ERROR_STATE)));
    _ask("error_code", "Does the DEVICE ERROR image say SCREEN_AUDIO_FAILED, and under it \"in "
                       "UNFOLD_CUT_CLOTHES\", in black, centered under \"DEVICE ERROR\" and clear of both it and the "
                       "drawing?");
}


void test_missing_image_is_nofile() {
    _need_display();
    // By name: <dirent.h> brings in <sys/param.h>, whose NOFILE macro hides Status::NOFILE here
    TEST_ASSERT_EQUAL_STRING("NOFILE", status_reason(display::show_image("no_such_image.jpg")));
}


extern "C" void app_main(void) {
    bench::begin("test_16_images");
    UNITY_BEGIN();
    RUN_TEST(test_card_and_display_start);
    RUN_TEST(test_every_image_draws);
    RUN_TEST(test_timer_draws_over_an_image);
    RUN_TEST(test_voltage_draws_on_black);
    RUN_TEST(test_error_code_draws_over_the_abort_image);
    RUN_TEST(test_missing_image_is_nofile);
    UNITY_END();
    bench::end();
}
