// test_20_buttons
// Tier 2: the Go (Next) and Stop (Pause) buttons and their LEDs, through HMI.cpp. Each enable (PB12, PB13) switches its
// button's and LED's ground (Q3, Q2), so:
// - each LED lights only while its button is enabled
// - a held button reads pressed only while it's enabled
// - HMI's readers see a press and release of each, and both held together
// The operator answers questions and presses the buttons when asked.
//
// Needs: the Go button on the Go Button port and the Stop button on the Stop Button port.
#include <Arduino.h>
#include <unity.h>

#include "HMI.h"
#include "bench.h"
#include "pins.h"

namespace {

constexpr uint32_t PROMPT_TIMEOUT_MS = 120000;
constexpr uint32_t PRESS_TIMEOUT_MS = 20000;  // under run_bench.py's 30 s for a silent board
constexpr uint32_t SETTLE_MS = 5;             // the button's 0.1 uF filter capacitor through the pull-up: ~3 ms

// Ask, and skip the test if nobody's there to answer (plain `pio test`)
bool _ask(const char* id, const char* question) {
    bool answer = false;
    if (!bench::prompt_yes_no(id, question, PROMPT_TIMEOUT_MS, answer)) {
        TEST_IGNORE_MESSAGE("nobody answered (run it with run_bench.py)");
    }
    return answer;
}

void _all_off() {
    HMI::disable_next_button();
    HMI::disable_pause_button();
}

// With the button held: whether it reads pressed only while enabled. enable and disable are HMI's
void _test_held_button(const char* name, const char* metric_prefix, uint32_t pin, ErrorCode (*enable)(),
                       ErrorCode (*disable)()) {
    char question[120];
    snprintf(question, sizeof(question), "Press and HOLD the %s button, and keep holding it while you answer: are you "
             "holding it?", name);
    char id[32];
    snprintf(id, sizeof(id), "%s_held", metric_prefix);
    if (!_ask(id, question)) {
        TEST_FAIL_MESSAGE("not held, so the button couldn't be read");
    }
    disable();
    delay(SETTLE_MS);
    const bool reads_while_disabled = digitalRead(pin) == LOW;
    enable();
    delay(SETTLE_MS);
    const bool reads_while_enabled = digitalRead(pin) == LOW;
    disable();
    bench::info("You can let go of the %s button", name);

    char metric[48];
    snprintf(metric, sizeof(metric), "%s_reads_when_enabled", metric_prefix);
    bench::metric(metric, reads_while_enabled ? 1 : 0, "bit");
    snprintf(metric, sizeof(metric), "%s_ignored_when_disabled", metric_prefix);
    bench::metric(metric, reads_while_disabled ? 0 : 1, "bit");
    TEST_ASSERT_TRUE_MESSAGE(reads_while_enabled, "the held button doesn't read pressed while enabled");
    TEST_ASSERT_FALSE_MESSAGE(reads_while_disabled, "the held button reads pressed while disabled: its enable "
                                                    "doesn't switch its ground");
}

// Wait for reader (one of HMI's) to report true, with the operator told what to do
bool _wait_for(const char* instruction, std::pair<ErrorCode, bool> (*reader)()) {
    bench::info("%s (within %lu s)", instruction, (unsigned long)(PRESS_TIMEOUT_MS / 1000));
    const uint32_t start_ms = millis();
    while (millis() - start_ms < PRESS_TIMEOUT_MS) {
        const auto [error, tripped] = reader();
        TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, error, "the button reader returned an error");
        if (tripped) {
            return true;
        }
        delay(1);
    }
    return false;
}

}  // namespace


// The LEDs, each lit only while its button is enabled
void test_leds() {
    _all_off();
    HMI::enable_next_button();
    const bool go_only = _ask("go_led", "Is the Go button's LED ON, and the Stop button's OFF?");
    _all_off();
    HMI::enable_pause_button();
    const bool stop_only = _ask("stop_led", "Now is the Stop button's LED ON, and the Go button's OFF?");
    _all_off();
    const bool both_off = _ask("leds_off", "Now are both buttons' LEDs OFF?");
    bench::metric("go_led_ok", go_only ? 1 : 0, "bit");
    bench::metric("stop_led_ok", stop_only ? 1 : 0, "bit");
    bench::metric("leds_off_ok", both_off ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(go_only, "Go's LED (Go_Enable, PB12, Q3, the Go Button port) didn't look right");
    TEST_ASSERT_TRUE_MESSAGE(stop_only, "Stop's LED (Stop_Enable, PB13, Q2, the Stop Button port) didn't look right");
    TEST_ASSERT_TRUE_MESSAGE(both_off, "an LED stays on with its button disabled");
}


void test_go_held() {
    _test_held_button("Go", "go", NEXT_BTN_PIN, HMI::enable_next_button, HMI::disable_next_button);
}


void test_stop_held() {
    _test_held_button("Stop", "stop", PAUSE_BTN_PIN, HMI::enable_pause_button, HMI::disable_pause_button);
}


void test_go_press_and_release() {
    _all_off();
    HMI::enable_next_button();
    const bool seen = _wait_for("Press and release the Go button", HMI::next_button_pressed);
    _all_off();
    bench::metric("go_release_seen", seen ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(seen, "HMI::next_button_pressed() never reported a release");
}


void test_stop_press_and_release() {
    _all_off();
    HMI::enable_pause_button();
    const bool seen = _wait_for("Press and release the Stop button", HMI::pause_button_pressed);
    _all_off();
    bench::metric("stop_release_seen", seen ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(seen, "HMI::pause_button_pressed() never reported a release");
}


void test_both_held() {
    _all_off();
    HMI::enable_next_button();
    HMI::enable_pause_button();
    const bool seen = _wait_for("Press and hold BOTH buttons together, then let go", HMI::both_buttons_pressed);
    _all_off();
    bench::metric("both_held_seen", seen ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(seen, "HMI::both_buttons_pressed() never reported both held");
}


void setup() {
    bench::begin("test_20_buttons");
    // The buttons and their enables as HMI::init_HMI() sets them up. init_HMI() itself also waits for the screens
    pinMode(NEXT_BTN_PIN, INPUT_PULLUP);
    pinMode(PAUSE_BTN_PIN, INPUT_PULLUP);
    pinMode(NEXT_ENABLE_PIN, OUTPUT);
    pinMode(PAUSE_ENABLE_PIN, OUTPUT);
    _all_off();
    UNITY_BEGIN();
    RUN_TEST(test_leds);
    RUN_TEST(test_go_held);
    RUN_TEST(test_stop_held);
    RUN_TEST(test_go_press_and_release);
    RUN_TEST(test_stop_press_and_release);
    RUN_TEST(test_both_held);
    UNITY_END();
    bench::end();
}


void loop() {}
