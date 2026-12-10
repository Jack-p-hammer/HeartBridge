// test_21_rs485
// The screen as the main board sees it, over RS485: this test runs the firmware's own start-up and loop (main.cpp's:
// SD card, display, audio, bus, then bus::update() and audio::update() each millisecond) and prints BENCH,RS485_WAIT.
// run_bench.py then plays the main board's part through a USB-RS485 adapter, with scripts/screen_test.py's selftest:
// every command (PING, IMG of each image, TMR, CLR, VLT, AUD of each prompt, AUDSTOP), the errors (NOFILE, BADCMD), the
// frames to ignore (bad checksum, the other screen's address), a repeated SEQ, and every reply within the 500 ms the
// main board waits. run_bench.py records that verdict, then sends a byte to end the loop here. This test checks the
// loop never stalls for long. The screen builds as address 1 here ([env:real_hw]).
//
// The link with the real main board, both screens on the bus, is the main board's test_23_screens.
//
// Needs: a USB-RS485 adapter's A, B and GND to the screen's RS485 connector (A to A, B to B), in place of the main
// board, the SD card in, the "USB to UART" USB-C to this computer, and the speaker if you want to hear the prompts
//
#include <unity.h>

#include "audio.h"
#include "bench.h"
#include "board.h"
#include "bus.h"
#include "display.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "status.h"

namespace {

constexpr char DONE_BYTE = 'G';                 // run_bench.py's RS485_DONE_BYTE
constexpr int64_t MAX_WAIT_US = 300LL * 1000 * 1000;  // run_bench.py's selftest takes about a minute
constexpr int64_t PROGRESS_US = 10LL * 1000 * 1000;   // an INFO line this often, so run_bench.py knows it's alive

bool _ready = false;

}  // namespace


void setUp() {}
void tearDown() {}


// As main.cpp starts, but every part must start here
void test_firmware_starts() {
    TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, board::mount_sd_card(), "no card: see test_10_sd_card");
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(Status::OK), static_cast<int>(display::init()), "see test_16_images");
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(Status::OK), static_cast<int>(audio::init()), "see test_13_codec");
    TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, bus::init(), "see test_17_rs485_echo");
    _ready = true;
}


void test_loop_serves_the_selftest() {
    if (!_ready) {
        TEST_IGNORE_MESSAGE("the firmware didn't start");
    }
    bench::announce("RS485_WAIT");
    const int64_t start = esp_timer_get_time();
    int64_t last_progress = start;
    int64_t slowest_pass_us = 0;
    uint32_t passes = 0;
    bool done = false;
    while (!done && esp_timer_get_time() - start < MAX_WAIT_US) {
        const int64_t before = esp_timer_get_time();
        bus::update();
        audio::update();
        const int64_t took = esp_timer_get_time() - before;
        slowest_pass_us = took > slowest_pass_us ? took : slowest_pass_us;
        passes++;
        done = bench::host_sent(DONE_BYTE);
        if (esp_timer_get_time() - last_progress > PROGRESS_US) {
            last_progress = esp_timer_get_time();
            bench::info("loop running, %lu passes", static_cast<unsigned long>(passes));
        }
        vTaskDelay(1);
    }
    audio::stop();
    bench::metric("slowest_pass_ms", slowest_pass_us / 1000.0, "ms");
    TEST_ASSERT_TRUE_MESSAGE(done, "run_bench.py never said its selftest was over");
}


extern "C" void app_main(void) {
    bench::begin("test_21_rs485");
    UNITY_BEGIN();
    RUN_TEST(test_firmware_starts);
    RUN_TEST(test_loop_serves_the_selftest);
    UNITY_END();
    bench::end();
}
