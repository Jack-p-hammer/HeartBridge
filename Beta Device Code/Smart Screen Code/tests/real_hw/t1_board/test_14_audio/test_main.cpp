// test_14_audio
// Every prompt on the SD card plays through to its end the way the firmware plays it (audio::play(), then
// audio::update() once a millisecond, as main.cpp's loop does), without needing a speaker: each opens and reports a
// length, and audio::update() never holds the loop up for long, since the loop also answers the main board. A missing
// prompt reports NOFILE. Whether it sounds right is test_20_speaker's.
//
// Needs: the screen board with its SD card in, its "USB to UART" USB-C to this computer. No RS485 or speaker
//
#include <unity.h>

#include <dirent.h>
#include <stdio.h>
#include "audio.h"
#include "bench.h"
#include "board.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "status.h"

namespace {

constexpr char AUDIO[] = "/sdcard/audio";
constexpr uint32_t MAX_PLAY_MS = 20000;  // stop a prompt after this long, whatever it says its length is

bool _ready = false;

}  // namespace


void setUp() {}
void tearDown() {}


void test_card_and_audio_start() {
    TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, board::mount_sd_card(), "no card: see test_10_sd_card");
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(Status::OK), static_cast<int>(audio::init()),
                              "audio didn't start: see test_13_codec");
    _ready = true;
}


void test_every_prompt_plays_to_its_end() {
    if (!_ready) {
        TEST_IGNORE_MESSAGE("no card or no audio");
    }
    DIR* folder = opendir(AUDIO);
    TEST_ASSERT_NOT_NULL(folder);
    int played = 0;
    int64_t slowest_update_us = 0;
    int64_t slowest_start_us = 0;
    for (dirent* entry = readdir(folder); entry != nullptr; entry = readdir(folder)) {
        if (entry->d_type != DT_REG) {
            continue;
        }
        uint32_t length_ms = 0;
        const int64_t start = esp_timer_get_time();
        const Status status = audio::play(entry->d_name, 0, &length_ms);
        const int64_t started_us = esp_timer_get_time() - start;
        slowest_start_us = started_us > slowest_start_us ? started_us : slowest_start_us;
        bench::info("%s: %lu ms", entry->d_name, static_cast<unsigned long>(length_ms));
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(Status::OK), static_cast<int>(status), entry->d_name);
        TEST_ASSERT_GREATER_THAN_MESSAGE(0, length_ms, entry->d_name);

        // The loop, for one play
        const uint32_t play_ms = length_ms < MAX_PLAY_MS ? length_ms : MAX_PLAY_MS;
        const int64_t until = esp_timer_get_time() + static_cast<int64_t>(play_ms) * 1000;
        while (esp_timer_get_time() < until) {
            const int64_t before = esp_timer_get_time();
            audio::update();
            const int64_t took = esp_timer_get_time() - before;
            slowest_update_us = took > slowest_update_us ? took : slowest_update_us;
            vTaskDelay(1);
        }
        audio::stop();
        played++;
    }
    closedir(folder);
    bench::metric("prompts_played", played, "files");
    bench::metric("slowest_start_ms", slowest_start_us / 1000.0, "ms");
    bench::metric("slowest_update_us", slowest_update_us, "us");
    TEST_ASSERT_GREATER_THAN_MESSAGE(0, played, "audio/ is empty");
}


void test_missing_prompt_is_nofile() {
    if (!_ready) {
        TEST_IGNORE_MESSAGE("no card or no audio");
    }
    uint32_t length_ms = 0;
    // By name: <dirent.h> brings in <sys/param.h>, whose NOFILE macro hides Status::NOFILE here
    TEST_ASSERT_EQUAL_STRING("NOFILE", status_reason(audio::play("no_such_prompt.wav", 0, &length_ms)));
}


extern "C" void app_main(void) {
    bench::begin("test_14_audio");
    UNITY_BEGIN();
    RUN_TEST(test_card_and_audio_start);
    RUN_TEST(test_every_prompt_plays_to_its_end);
    RUN_TEST(test_missing_prompt_is_nofile);
    UNITY_END();
    bench::end();
}
