// test_21_lasers
// Tier 2: the alignment lasers through HMI.cpp: HMI::enable_lasers() turns them on (PWM on PB14 at 100%, through Q4),
// HMI::disable_lasers() off, then on a second time. The operator says what they see; PB14's own level is read back as
// well. Tier 0's test_07_pwm checked the PWM itself on the bare MCU board.
//
// Don't look into the lasers.
//
// Needs: the alignment lasers on the Laser port.
#include <Arduino.h>
#include <unity.h>

#include "HMI.h"
#include "bench.h"
#include "pins.h"

namespace {

constexpr uint32_t PROMPT_TIMEOUT_MS = 120000;
constexpr uint32_t PIN_MASK = 1UL << 14;  // PB14 in GPIOB's input register
constexpr int LEVEL_SAMPLES = 1000;       // over about 4 PWM periods at 25 kHz

bool _ask(const char* id, const char* question) {
    bool answer = false;
    if (!bench::prompt_yes_no(id, question, PROMPT_TIMEOUT_MS, answer)) {
        HMI::disable_lasers();
        TEST_IGNORE_MESSAGE("nobody answered (run it with run_bench.py)");
    }
    return answer;
}

// How many of LEVEL_SAMPLES reads of PB14 are high
int _high_samples() {
    int high = 0;
    for (int i = 0; i < LEVEL_SAMPLES; i++) {
        if (GPIOB->IDR & PIN_MASK) {
            high++;
        }
        delayMicroseconds(1);
    }
    return high;
}

}  // namespace


void test_lasers_off() {
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::disable_lasers());
    const int high = _high_samples();
    const bool off = _ask("lasers_off", "Are both alignment lasers OFF?");
    bench::metric("off_pin_high_samples", high, "count");
    bench::metric("lasers_off_ok", off ? 1 : 0, "bit");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, high, "PB14 isn't held low with the lasers disabled");
    TEST_ASSERT_TRUE_MESSAGE(off, "the lasers are on while disabled: Q4 or Laser_PWM (PB14)");
}


void test_lasers_on() {
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::enable_lasers());
    delay(10);
    const int high = _high_samples();
    const bool on = _ask("lasers_on", "Are BOTH alignment lasers ON, and steady (no flicker)?");
    HMI::disable_lasers();
    bench::metric("on_pin_high_samples", high, "count");
    bench::metric("lasers_on_ok", on ? 1 : 0, "bit");
    TEST_ASSERT_EQUAL_INT_MESSAGE(LEVEL_SAMPLES, high, "PB14 isn't steady high at HMI.cpp's 100% duty");
    TEST_ASSERT_TRUE_MESSAGE(on, "the lasers didn't both come on: the Laser port, Q4, R31 or the lasers themselves");
}


void test_lasers_off_again() {
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::disable_lasers());
    const bool off = _ask("lasers_off_again", "Did both lasers go OFF again?");
    bench::metric("lasers_off_again_ok", off ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(off, "HMI::disable_lasers() didn't turn them off");
}


// A second enable in the same power-up: the core's setPWM() only hands PB14 back to TIM15 when the channel isn't
// already in PWM mode, so this catches disable_lasers() leaving the pin a GPIO for good
void test_lasers_on_again() {
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::enable_lasers());
    delay(10);
    const int high = _high_samples();
    const bool on = _ask("lasers_on_again", "Did both lasers come back ON?");
    HMI::disable_lasers();
    bench::metric("on_again_pin_high_samples", high, "count");
    bench::metric("lasers_on_again_ok", on ? 1 : 0, "bit");
    TEST_ASSERT_EQUAL_INT_MESSAGE(LEVEL_SAMPLES, high, "PB14 isn't steady high on the second enable: still a GPIO?");
    TEST_ASSERT_TRUE_MESSAGE(on, "the lasers didn't come back on after being disabled");
}


void setup() {
    bench::begin("test_21_lasers");
    UNITY_BEGIN();
    RUN_TEST(test_lasers_off);
    RUN_TEST(test_lasers_on);
    RUN_TEST(test_lasers_off_again);
    RUN_TEST(test_lasers_on_again);
    UNITY_END();
    bench::end();
}


void loop() {}
