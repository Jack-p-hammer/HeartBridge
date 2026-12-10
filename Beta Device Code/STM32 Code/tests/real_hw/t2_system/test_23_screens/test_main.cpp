// test_23_screens
// Tier 2: both smart screens over RS485, through HMI.cpp and screens.cpp (see ../../../SCREEN_PROTOCOL.md). Each
// screen on its own (its SD card holds its side's files, it draws and plays them, its RS485 answers) is tested by the
// screens' own tests (Smart Screen Code/tests/real_hw/); this test is the link and the pair:
// - HMI::init_HMI() finds both screens (their pings answered)
// - every image in HMI.h's IMAGE_LIST is on both screens' SD cards and draws (an IMG to each, answered OK). The two
//   cards hold different images under the same names: the screen facing the buttons has the button side's
// - every audio prompt in AUDIO_PROMPT_LIST is on both cards and plays, and both cards' copies are the same length
// - a missing image comes back as ERROR_UNKNOWN_IMAGE, the screens' two-way error path
// - the operator looks and listens: an image and a prompt on both screens, each screen showing its own side's version
//   of an image that differs by side (the compressions image; the start-up image is the same on both), and the CPR timer
//   and the battery voltage on both
//
// Needs: both smart screens on the two RS485 ports, powered from the screens' two USB-C power ports, each with its
// address set (1 and 2) and its SD card loaded with its side's images/ and audio/ (checked with the screens'
// test_11_sd_files). A screen that's only just been powered needs a few seconds to boot.
#include <Arduino.h>
#include <unity.h>

#include "HMI.h"
#include "bench.h"
#include "screens.h"

namespace {

constexpr uint32_t PROMPT_TIMEOUT_MS = 120000;
// Long enough for any command to both screens to finish or fail: screens.cpp's 500 ms reply timeout, 3 attempts, per
// screen. Successful commands take a fraction of that
constexpr uint32_t COMMAND_WAIT_MS = 2 * 3 * 500 + 200;

const char* const IMAGE_FILES[] = {
#define X(name, file) file,
    IMAGE_LIST(X)
#undef X
};
constexpr int IMAGE_COUNT = sizeof(IMAGE_FILES) / sizeof(IMAGE_FILES[0]);

const char* const AUDIO_FILES[] = {
#define X(name, file) file,
    AUDIO_PROMPT_LIST(X)
#undef X
};
constexpr int AUDIO_COUNT = sizeof(AUDIO_FILES) / sizeof(AUDIO_FILES[0]);

bool _started = false;

// Service the link for duration_ms. Returns the first error the screens reported meanwhile
ErrorCode _pump(uint32_t duration_ms) {
    ErrorCode first = ErrorCode::NORMAL_OPERATION;
    const uint32_t start_ms = millis();
    while (millis() - start_ms < duration_ms) {
        HMI::update();
        const ErrorCode error = HMI::check_screens();
        if (first == ErrorCode::NORMAL_OPERATION) {
            first = error;
        }
    }
    return first;
}

bool _ask(const char* id, const char* question) {
    bool answer = false;
    if (!bench::prompt_yes_no(id, question, PROMPT_TIMEOUT_MS, answer)) {
        TEST_IGNORE_MESSAGE("nobody answered (run it with run_bench.py)");
    }
    return answer;
}

void _require_screens() {
    if (!_started) {
        TEST_IGNORE_MESSAGE("the screens didn't answer, see test_both_screens_answer");
    }
}

}  // namespace


void test_both_screens_answer() {
    const uint32_t start_ms = millis();
    const ErrorCode error = HMI::init_HMI();
    bench::metric("ping_ms", millis() - start_ms, "ms");
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, error, "a screen didn't answer its pings (the console log "
                              "says which): its power, address, RS485 port, or the RS485 wiring (A to A, B to B)");
    _started = true;
}


void test_every_image_draws() {
    _require_screens();
    int ok = 0;
    for (int i = 0; i < IMAGE_COUNT; i++) {
        TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::set_image(static_cast<HMI::Image>(i)));
        const ErrorCode error = _pump(COMMAND_WAIT_MS);
        if (error == ErrorCode::NORMAL_OPERATION) {
            ok++;
        }
        // A line per image, also to keep run_bench.py from taking the ~3 s waits for a hung board
        bench::info("images/%s: %s", IMAGE_FILES[i], error == ErrorCode::NORMAL_OPERATION ? "OK" : error_name(error));
    }
    bench::metric("images_ok", ok, "count");
    TEST_ASSERT_EQUAL_INT_MESSAGE(IMAGE_COUNT, ok, "images missing or not drawn (see the INFO lines and the console "
                                                   "log for which screen)");
}


void test_every_audio_prompt_plays() {
    _require_screens();
    int ok = 0;
    int length_mismatches = 0;
    uint32_t slowest_reply_ms = 0;
    for (int i = 0; i < AUDIO_COUNT; i++) {
        const uint32_t sent_ms = millis();
        TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::set_audio(static_cast<HMI::AudioPrompt>(i), 0.0f));
        ErrorCode error = ErrorCode::NORMAL_OPERATION;
        while (millis() - sent_ms < COMMAND_WAIT_MS && error == ErrorCode::NORMAL_OPERATION &&
               !(screens::get_audio_reply(0).replied && screens::get_audio_reply(1).replied)) {
            error = _pump(1);
        }
        const screens::AudioReply first = screens::get_audio_reply(0);
        const screens::AudioReply second = screens::get_audio_reply(1);
        if (error != ErrorCode::NORMAL_OPERATION || !first.replied || !second.replied) {
            bench::info("audio/%s: %s", AUDIO_FILES[i],
                        error != ErrorCode::NORMAL_OPERATION ? error_name(error) : "no OK from both screens");
            continue;
        }
        ok++;
        slowest_reply_ms = max(slowest_reply_ms, max(first.reply_ms, second.reply_ms) - sent_ms);
        bench::info("audio/%s: %lu ms on screen 1, %lu ms on screen 2", AUDIO_FILES[i],
                    (unsigned long)first.length_ms, (unsigned long)second.length_ms);
        if (first.length_ms != second.length_ms) {
            length_mismatches++;
        }
    }
    HMI::stop_audio();
    _pump(COMMAND_WAIT_MS);
    bench::metric("audio_prompts_ok", ok, "count");
    bench::metric("audio_length_mismatches", length_mismatches, "count");
    bench::metric("slowest_audio_reply_ms", slowest_reply_ms, "ms");
    TEST_ASSERT_EQUAL_INT_MESSAGE(AUDIO_COUNT, ok, "audio prompts missing or not played (see the INFO lines)");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, length_mismatches, "the two SD cards have different audio files");
}


// The screens' two-way error path: an image no SD card has
void test_missing_image_reported() {
    _require_screens();
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION,
                      screens::send_to_all(screens::CommandKind::IMG, "IMG,no_such_image.jpg"));
    const ErrorCode error = _pump(COMMAND_WAIT_MS);
    bench::metric("missing_image_reported", error == ErrorCode::ERROR_UNKNOWN_IMAGE ? 1 : 0, "bit");
    TEST_ASSERT_EQUAL_STRING_MESSAGE(error_name(ErrorCode::ERROR_UNKNOWN_IMAGE), error_name(error),
                                     "a missing image isn't reported as ERROR_UNKNOWN_IMAGE");
}


void test_operator_sees_and_hears() {
    _require_screens();
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::set_image_audio(HMI::Image::STARTUP, HMI::AudioPrompt::STARTUP));
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, _pump(COMMAND_WAIT_MS));
    const bool image = _ask("startup_image", "Do BOTH screens show the start-up image, filling the screen?");
    const bool audio = _ask("startup_audio", "Are BOTH screens playing the start-up prompt, clearly?");

    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::set_image(HMI::Image::COMPRESSION));
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, _pump(COMMAND_WAIT_MS));
    const bool sides = _ask("sides", "The two screens' compressions images differ: does the screen facing the buttons "
                                     "show the button side's version, and the other screen the other side's?");

    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::draw_timer(3725));
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, _pump(COMMAND_WAIT_MS));
    const bool timer = _ask("timer", "Do both screens show 1:02:05 in the bottom right corner, over the image?");

    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::stop_audio());
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::clear_screen());
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::draw_voltage(24.3f));
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, _pump(COMMAND_WAIT_MS));
    const bool voltage = _ask("voltage", "Has the audio stopped, and are both screens black with \"Battery: 24.3 V\" in "
                                         "the middle?");
    HMI::clear_screen();
    _pump(COMMAND_WAIT_MS);

    bench::metric("image_ok", image ? 1 : 0, "bit");
    bench::metric("audio_ok", audio ? 1 : 0, "bit");
    bench::metric("sides_ok", sides ? 1 : 0, "bit");
    bench::metric("timer_ok", timer ? 1 : 0, "bit");
    bench::metric("voltage_ok", voltage ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(image, "the start-up image didn't look right");
    TEST_ASSERT_TRUE_MESSAGE(audio, "the start-up prompt didn't sound right");
    TEST_ASSERT_TRUE_MESSAGE(sides, "a screen shows the other side's images: swap the SD cards (the screens' "
                                    "test_11_sd_files says which side a card is for)");
    TEST_ASSERT_TRUE_MESSAGE(timer, "the CPR timer didn't look right");
    TEST_ASSERT_TRUE_MESSAGE(voltage, "the battery voltage screen didn't look right, or the audio didn't stop");
}


void setup() {
    bench::begin("test_23_screens");
    UNITY_BEGIN();
    RUN_TEST(test_both_screens_answer);
    RUN_TEST(test_every_image_draws);
    RUN_TEST(test_every_audio_prompt_plays);
    RUN_TEST(test_missing_image_reported);
    RUN_TEST(test_operator_sees_and_hears);
    UNITY_END();
    bench::end();
}


void loop() {}
