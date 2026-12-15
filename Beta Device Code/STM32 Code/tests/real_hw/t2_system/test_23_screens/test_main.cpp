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
// With run_bench.py --screen 1 or 2 (which builds with -D BENCH_SCREEN=<n>, see screens::use_only()), it's that screen
// alone: the same checks on it, less the pair's (both cards' prompts the same length). For checking one screen's link
// and SD card when the other can't answer yet. The other stays plugged in: each screen carries one of the bus's two
// terminators.
//
// Needs: both smart screens on the two RS485 ports, powered from the screens' two USB-C power ports, each with its
// address set (1 and 2) and its SD card loaded with its side's images/ and audio/ (checked with the screens'
// test_11_sd_files). A screen that's only just been powered needs a few seconds to boot. With --screen, still both
// screens plugged in: each carries one of the bus's two terminators.
#include <Arduino.h>
#include <unity.h>

#include "HMI.h"
#include "bench.h"
#include "screens.h"

#if defined(BENCH_SCREEN) && BENCH_SCREEN != 1 && BENCH_SCREEN != 2
#error "BENCH_SCREEN (run_bench.py --screen) must be 1 or 2"
#endif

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

// Whether both screens are in use, not the one run_bench.py --screen picked
bool _both() {
    return screens::count_in_use() == screens::SCREEN_COUNT;
}

// The address of the first screen in use: the only one, when not _both()
int _first_screen() {
    for (int index = 0; index < screens::SCREEN_COUNT; index++) {
        if (screens::in_use(index)) {
            return index + 1;
        }
    }
    return 0;
}

// A question for both screens, or for the one in use: one_before, its address, then one_after. Falls back to the
// both-screens question if the one-screen question can't be written whole into buffer
const char* _question(char* buffer, size_t size, const char* both, const char* one_before, const char* one_after) {
    if (_both() || buffer == nullptr || size == 0 || one_before == nullptr || one_after == nullptr) {
        return both;
    }
    const int length = snprintf(buffer, size, "%s%d%s", one_before, _first_screen(), one_after);
    return length > 0 && static_cast<size_t>(length) < size ? buffer : both;
}

// Whether every screen in use has replied OK to the latest AUD
bool _all_replied() {
    for (int index = 0; index < screens::SCREEN_COUNT; index++) {
        if (screens::in_use(index) && !screens::get_audio_reply(index).replied) {
            return false;
        }
    }
    return true;
}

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
        TEST_IGNORE_MESSAGE("the screens didn't answer, see test_screens_answer");
    }
}

}  // namespace


void test_screens_answer() {
#ifdef BENCH_SCREEN
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, screens::use_only(BENCH_SCREEN),
                              "screens::use_only() refused run_bench.py --screen's screen");
#endif
    bench::metric("screens_in_use", screens::count_in_use(), "count");
    if (!_both()) {
        bench::info("screen %d alone (run_bench.py --screen %d)", _first_screen(), _first_screen());
    }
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
        while (millis() - sent_ms < COMMAND_WAIT_MS && error == ErrorCode::NORMAL_OPERATION && !_all_replied()) {
            error = _pump(1);
        }
        if (error != ErrorCode::NORMAL_OPERATION || !_all_replied()) {
            bench::info("audio/%s: %s", AUDIO_FILES[i],
                        error != ErrorCode::NORMAL_OPERATION ? error_name(error) : "no OK from every screen in use");
            continue;
        }
        ok++;
        // Each screen's length, e.g. "6840 ms on screen 1, 6840 ms on screen 2", and whether they differ
        char lengths[64] = "";
        size_t used = 0;
        bool have_length = false;
        uint32_t first_length_ms = 0;
        bool lengths_differ = false;
        for (int index = 0; index < screens::SCREEN_COUNT; index++) {
            if (!screens::in_use(index)) {
                continue;
            }
            const screens::AudioReply reply = screens::get_audio_reply(index);
            slowest_reply_ms = max(slowest_reply_ms, reply.reply_ms - sent_ms);
            const int written = snprintf(lengths + used, sizeof(lengths) - used, "%s%lu ms on screen %d",
                                         have_length ? ", " : "", (unsigned long)reply.length_ms, index + 1);
            used = written > 0 ? min(used + static_cast<size_t>(written), sizeof(lengths) - 1) : used;
            if (have_length && reply.length_ms != first_length_ms) {
                lengths_differ = true;
            }
            first_length_ms = have_length ? first_length_ms : reply.length_ms;
            have_length = true;
        }
        bench::info("audio/%s: %s", AUDIO_FILES[i], lengths);
        if (lengths_differ) {
            length_mismatches++;
        }
    }
    HMI::stop_audio();
    _pump(COMMAND_WAIT_MS);
    bench::metric("audio_prompts_ok", ok, "count");
    bench::metric("slowest_audio_reply_ms", slowest_reply_ms, "ms");
    TEST_ASSERT_EQUAL_INT_MESSAGE(AUDIO_COUNT, ok, "audio prompts missing or not played (see the INFO lines)");
    // The pair's check: with one screen there's nothing to compare, so no metric, rather than a PASS that checked nothing
    if (!_both()) {
        bench::info("audio_length_mismatches: skipped, one screen in use (run_bench.py --screen)");
        return;
    }
    bench::metric("audio_length_mismatches", length_mismatches, "count");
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
    char question[160];
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::set_image_audio(HMI::Image::STARTUP, HMI::AudioPrompt::STARTUP));
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, _pump(COMMAND_WAIT_MS));
    const bool image = _ask("startup_image", _question(question, sizeof(question),
                                                       "Do BOTH screens show the start-up image, filling the screen?",
                                                       "Does screen ", " show the start-up image, filling the screen?"));
    const bool audio = _ask("startup_audio", _question(question, sizeof(question),
                                                       "Are BOTH screens playing the start-up prompt, clearly?",
                                                       "Is screen ", " playing the start-up prompt, clearly?"));

    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::set_image(HMI::Image::COMPRESSION));
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, _pump(COMMAND_WAIT_MS));
    const bool sides = _ask("sides", _question(question, sizeof(question),
                                               "The two screens' compressions images differ: does the screen facing the "
                                               "buttons show the button side's version, and the other screen the other "
                                               "side's?",
                                               "The compressions image differs by side: does screen ",
                                               " show the version for the side it faces (the button side's if it "
                                               "faces the buttons)?"));

    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::draw_timer(3725));
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, _pump(COMMAND_WAIT_MS));
    const bool timer = _ask("timer", _question(question, sizeof(question),
                                               "Do both screens show 1:02:05 in the bottom right corner, over the image?",
                                               "Does screen ", " show 1:02:05 in the bottom right corner, over the image?"));

    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::set_image(HMI::Image::ABORT));
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::draw_error_code(ErrorCode::ERROR_ZEROING_NO_CONTACT,
                                                                        CPRState::ZEROING));
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, _pump(COMMAND_WAIT_MS),
                              "a screen refused CODE (BADCMD in the console log): flash it with the latest firmware");
    const bool error_code = _ask("error_code", _question(question, sizeof(question),
                                                         "Do both screens say ZEROING_NO_CONTACT, then \"in ZEROING\", "
                                                         "centered under \"DEVICE ERROR\"?",
                                                         "Does screen ", " say ZEROING_NO_CONTACT, then \"in ZEROING\", "
                                                         "centered under \"DEVICE ERROR\"?"));

    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::stop_audio());
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::clear_screen());
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::draw_voltage(24.3f));
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, _pump(COMMAND_WAIT_MS));
    const bool voltage = _ask("voltage", _question(question, sizeof(question),
                                                   "Has the audio stopped, and are both screens black with "
                                                   "\"Battery: 24.3 V\" in the middle?",
                                                   "Has the audio stopped, and is screen ",
                                                   " black with \"Battery: 24.3 V\" in the middle?"));
    HMI::clear_screen();
    _pump(COMMAND_WAIT_MS);

    bench::metric("image_ok", image ? 1 : 0, "bit");
    bench::metric("audio_ok", audio ? 1 : 0, "bit");
    bench::metric("sides_ok", sides ? 1 : 0, "bit");
    bench::metric("timer_ok", timer ? 1 : 0, "bit");
    bench::metric("error_code_ok", error_code ? 1 : 0, "bit");
    bench::metric("voltage_ok", voltage ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(image, "the start-up image didn't look right");
    TEST_ASSERT_TRUE_MESSAGE(audio, "the start-up prompt didn't sound right");
    TEST_ASSERT_TRUE_MESSAGE(sides, _both() ? "a screen shows the other side's images: swap the SD cards (the screens' "
                                              "test_11_sd_files says which side a card is for)"
                                            : "the screen shows the other side's images: its SD card is for the other "
                                              "side (the screens' test_11_sd_files says which side a card is for)");
    TEST_ASSERT_TRUE_MESSAGE(timer, "the CPR timer didn't look right");
    TEST_ASSERT_TRUE_MESSAGE(error_code, "the error code didn't look right");
    TEST_ASSERT_TRUE_MESSAGE(voltage, "the battery voltage screen didn't look right, or the audio didn't stop");
}


void setup() {
    bench::begin("test_23_screens");
    UNITY_BEGIN();
    RUN_TEST(test_screens_answer);
    RUN_TEST(test_every_image_draws);
    RUN_TEST(test_every_audio_prompt_plays);
    RUN_TEST(test_missing_image_reported);
    RUN_TEST(test_operator_sees_and_hears);
    UNITY_END();
    bench::end();
}


void loop() {}
