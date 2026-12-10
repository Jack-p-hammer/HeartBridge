// test_20_speaker
// The speaker, through the NS4150B amplifier: the operator listens to every prompt on the SD card, played as the
// firmware plays them (audio::play(), audio::update() each millisecond), then to one prompt looping with its gap, then
// to the silence once it's stopped (no hiss or hum from the idle amplifier).
//
// Needs: the speaker on the board's SPK connector, the SD card in, the "USB to UART" USB-C to this computer, and
// someone listening. No RS485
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
constexpr char LOOP_PROMPT[] = "compressions.wav";
constexpr uint32_t LOOP_GAP_MS = 1000;
constexpr int LOOP_PLAYS = 2;
constexpr uint32_t GAP_BETWEEN_PROMPTS_MS = 700;
constexpr uint32_t PROMPT_TIMEOUT_MS = 120000;

bool _ready = false;


void _ask(const char* id, const char* question) {
    bool yes = false;
    if (!bench::prompt_yes_no(id, question, PROMPT_TIMEOUT_MS, yes)) {
        TEST_IGNORE_MESSAGE("no operator to answer");
    }
    TEST_ASSERT_TRUE_MESSAGE(yes, question);
}


// The main loop's audio part, for ms
void _run_audio(uint32_t ms) {
    const int64_t until = esp_timer_get_time() + static_cast<int64_t>(ms) * 1000;
    while (esp_timer_get_time() < until) {
        audio::update();
        vTaskDelay(1);
    }
}


void _need_audio() {
    if (!_ready) {
        TEST_IGNORE_MESSAGE("no card or no audio");
    }
}

}  // namespace


void setUp() {}
void tearDown() {}


void test_card_and_audio_start() {
    TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, board::mount_sd_card(), "no card: see test_10_sd_card");
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(Status::OK), static_cast<int>(audio::init()),
                              "audio didn't start: see test_13_codec");
    _ready = true;
}


void test_every_prompt_sounds_right() {
    _need_audio();
    DIR* folder = opendir(AUDIO);
    TEST_ASSERT_NOT_NULL(folder);
    int played = 0;
    for (dirent* entry = readdir(folder); entry != nullptr; entry = readdir(folder)) {
        if (entry->d_type != DT_REG) {
            continue;
        }
        uint32_t length_ms = 0;
        TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(Status::OK),
                                  static_cast<int>(audio::play(entry->d_name, 0, &length_ms)), entry->d_name);
        bench::info("playing %s (%lu ms)", entry->d_name, static_cast<unsigned long>(length_ms));
        _run_audio(length_ms);
        audio::stop();
        _run_audio(GAP_BETWEEN_PROMPTS_MS);
        played++;
    }
    closedir(folder);
    TEST_ASSERT_GREATER_THAN_MESSAGE(0, played, "audio/ is empty");
    char question[160];
    snprintf(question, sizeof(question), "Did you hear all %d prompts clearly, loud enough, with no crackle, buzz or "
                                         "distortion?", played);
    _ask("prompts", question);
}


void test_prompt_loops_with_its_gap() {
    _need_audio();
    uint32_t length_ms = 0;
    TEST_ASSERT_EQUAL(static_cast<int>(Status::OK), static_cast<int>(audio::play(LOOP_PROMPT, LOOP_GAP_MS,
                                                                                    &length_ms)));
    bench::info("playing %s %d times, %lu ms apart", LOOP_PROMPT, LOOP_PLAYS, static_cast<unsigned long>(LOOP_GAP_MS));
    _run_audio(LOOP_PLAYS * (length_ms + LOOP_GAP_MS));
    audio::stop();
    _ask("loop", "Did you hear the compressions prompt twice, with a one-second pause between, cleanly cut at the end?");
}


void test_stopped_is_silent() {
    _need_audio();
    audio::stop();
    _run_audio(500);
    _ask("silence", "Put your ear to the speaker: is it silent now, with no hiss, hum or clicking?");
}


extern "C" void app_main(void) {
    bench::begin("test_20_speaker");
    UNITY_BEGIN();
    RUN_TEST(test_card_and_audio_start);
    RUN_TEST(test_every_prompt_sounds_right);
    RUN_TEST(test_prompt_loops_with_its_gap);
    RUN_TEST(test_stopped_is_silent);
    UNITY_END();
    bench::end();
}
