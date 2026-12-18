// test_15_rs485_drive
// Tier 1 (the MCU board on the main board): the screens' RS485 transmit path, without a screen or a scope: PD4 (U7's
// DE and /RE, tied), PD5 (U7's D), U7 itself (THVD1439) and the bus on the RS485 ports (J15, J16). Every command to
// the screens goes this way, so test_23_screens can't pass without it. Here PD4 and PD5 are plain outputs, not USART2's
// pins, so each state holds still long enough for a multimeter across the main board's RS485_A and RS485_B test
// points, and the operator says what it reads:
// - driver off (PD4 low): nothing drives the bus, so A minus B is about 0 V
// - driver on, D low (PD4 high, PD5 low): U7 drives A below B, so A minus B is negative, -1.5 to -3.5 V
// - driver on, D high (PD5 high): A above B, positive, +1.5 to +3.5 V
// A reading that stays near 0 V means U7 never drives: PD4 (J2 pin 26) or PD5 (J2 pin 33) doesn't reach it, the MCU
// board isn't seated, or U7 has no 3.3 V. A sign the wrong way round means A and B are swapped. A reading of +-2 V
// with the driver off means U7's DE is stuck high. The receive path (U7's R to PD6) needs another node on the bus:
// test_23_screens.
//
// Needs: the main board only, nothing plugged into the RS485 ports (J15, J16), and a multimeter on DC volts, red probe
// on the RS485_A test point, black on RS485_B.
#include <Arduino.h>
#include <unity.h>

#include "bench.h"
#include "pins.h"

namespace {

constexpr uint32_t PROMPT_TIMEOUT_MS = 120000;
constexpr uint32_t SETTLE_MS = 50;

bool _ask(const char* id, const char* question) {
    bool answer = false;
    if (!bench::prompt_yes_no(id, question, PROMPT_TIMEOUT_MS, answer)) {
        TEST_IGNORE_MESSAGE("nobody answered (run it with run_bench.py)");
    }
    return answer;
}

// Hold U7's driver on or off (PD4, its DE and /RE) with its D input (PD5) at a level. D first, so the driver never
// comes on driving the old level
void _drive(bool driver_on, bool d_high) {
    digitalWrite(SCREEN_TX_PIN, d_high ? HIGH : LOW);
    digitalWrite(SCREEN_DE_PIN, driver_on ? HIGH : LOW);
    delay(SETTLE_MS);
}

}  // namespace


void test_driver_off_leaves_the_bus_idle() {
    _drive(false, true);
    const bool idle = _ask("driver_off", "U7's driver is OFF. Does the meter (red on RS485_A, black on "
                                         "RS485_B) read about 0 V, between -0.5 and +0.5 V?");
    bench::metric("driver_off_ok", idle ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(idle, "the bus isn't idle with the driver off: about +-2 V means U7's DE is stuck high, "
                                   "although R19 pulls it low (PD4, J2 pin 26, shorted to 3.3 V?)");
}


void test_driver_on_d_low_drives_a_below_b() {
    _drive(true, false);
    const bool low = _ask("d_low", "U7's driver is ON with D LOW. Does the meter read NEGATIVE, between -1.5 and -3.5 V?");
    _drive(false, true);
    bench::metric("d_low_ok", low ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(low, "U7 didn't drive A below B: near 0 V means it isn't driving at all (PD4, J2 pin 26, "
                                  "to DE; the MCU board's seating; U7's 3.3 V), positive means A and B are swapped");
}


void test_driver_on_d_high_drives_a_above_b() {
    _drive(true, true);
    const bool high = _ask("d_high", "U7's driver is ON with D HIGH. Does the meter read POSITIVE, between +1.5 and "
                                     "+3.5 V?");
    _drive(false, true);
    bench::metric("d_high_ok", high ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(high, "U7 didn't drive A above B: if D low read negative, PD5 (J2 pin 33) isn't reaching "
                                   "U7's D, so it drives the same level both times");
}


void setup() {
    bench::begin("test_15_rs485_drive");
    pinMode(SCREEN_TX_PIN, OUTPUT);
    pinMode(SCREEN_DE_PIN, OUTPUT);
    _drive(false, true);  // idle, as the UART leaves them: driver off, D high
    UNITY_BEGIN();
    RUN_TEST(test_driver_off_leaves_the_bus_idle);
    RUN_TEST(test_driver_on_d_low_drives_a_below_b);
    RUN_TEST(test_driver_on_d_high_drives_a_above_b);
    UNITY_END();
    _drive(false, true);
    bench::end();
}


void loop() {}
