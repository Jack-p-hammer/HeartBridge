// test_05_pins
// Tier 0 (the MCU board on the main board, its only power, with nothing plugged into the main board's ports or the
// GPIO header; the ST-LINK): solder bridges and stuck pins on the LQFP100, and the two LEDs the firmware drives.
//
// Shorts: every pin with nothing on it here (59 of them, from the MCU board's netlist on main and PINOUT.md): the GPIO
// header's, those that go nowhere, and the MCU connector's that the main board leaves open or runs only to one of its
// empty ports (the 12 hinge inputs, PMM_RST). Each is pulled up, then each in turn is driven low while all the others
// are read. Any other pin reading low is shorted to it. The same again pulled down and driven high. Any pin reading
// low with only its pull-up is shorted to ground (or high with only its pull-down, to 3.3 V).
//
// Left out: the crystal (PF0, PF1), NRST, SWD and SWO (PA13, PA14, PB3), the ST-LINK's serial port (PA9, PA10), USB
// (PA11, PA12), BOOT0 (PB8, pulled down by R7 and R8) and the LEDs (PB0, PB1), which have their own check. And the 14
// pins the main board's circuits hold, which would read as stuck or shorted: the CAN transceiver's (PD0, PD1, PD3),
// the RS485 transceiver's (PD4 to PD6), I2C3 with its 2.2k pull-ups (PC8, PC9), the buttons with their 0.1 uF filter
// capacitors (PD8, PD9), the enables' and laser's 10k pull-downs (PB12 to PB14) and the 5 V buck's PGOOD (PE4).
// Tier 1 checks those (test_10_board_signals, test_11_i2c3_bus, test_13_can_transceiver, test_14_rs485_transceiver,
// test_15_rs485_drive). A short from one of them to a tested pin mostly still shows here, as that pin stuck at the
// level the main board holds it.
#include <Arduino.h>
#include <unity.h>

#include "bench.h"
#include "pins.h"

namespace {

struct TestPin {
    uint32_t pin;
    const char* name;
};

#define P(name) {name, #name}
const TestPin PINS[] = {
    P(PA0), P(PA1), P(PA2), P(PA3), P(PA4), P(PA5), P(PA6), P(PA7), P(PA8), P(PA15),
    P(PB2), P(PB4), P(PB5), P(PB6), P(PB7), P(PB9), P(PB10), P(PB11), P(PB15),
    P(PC0), P(PC1), P(PC2), P(PC3), P(PC4), P(PC5), P(PC6), P(PC7), P(PC10), P(PC11), P(PC12),
    P(PC13), P(PC14), P(PC15),
    P(PD2), P(PD7), P(PD10), P(PD11), P(PD12), P(PD13), P(PD14), P(PD15),
    P(PE0), P(PE1), P(PE2), P(PE3), P(PE5), P(PE6), P(PE7), P(PE8), P(PE9), P(PE10), P(PE11), P(PE12),
    P(PE13), P(PE14), P(PE15),
    P(PF2), P(PF9), P(PF10),
};
#undef P
constexpr int PIN_COUNT = sizeof(PINS) / sizeof(PINS[0]);
constexpr uint32_t SETTLE_US = 50;  // the internal pulls are ~40 kOhm: far longer than the RC time of a floating pin
constexpr int MAX_REPORTED = 20;    // INFO lines per kind of problem, so a badly bridged board doesn't flood the log
constexpr uint32_t PROMPT_TIMEOUT_MS = 60000;

void _all(uint32_t mode) {
    for (const TestPin& p : PINS) {
        pinMode(p.pin, mode);
    }
    delayMicroseconds(SETTLE_US);
}

// Pins that read `stuck_level` with only their pull (to the other level) on. Returns how many
int _stuck(uint32_t pull_mode, int stuck_level, const char* what) {
    _all(pull_mode);
    int count = 0;
    for (const TestPin& p : PINS) {
        if (digitalRead(p.pin) == stuck_level) {
            if (count++ < MAX_REPORTED) bench::info("%s reads %s with its pull-%s on: %s", p.name,
                                                   stuck_level ? "high" : "low", stuck_level ? "down" : "up", what);
        }
    }
    return count;
}

// Pairs that follow each other: drive each pin to drive_level, with every other pin pulled the other way, and look
// for any that moves. Returns how many pairs (each counted once)
int _shorted_pairs(uint32_t pull_mode, int drive_level) {
    _all(pull_mode);
    static bool seen[PIN_COUNT][PIN_COUNT];
    for (auto& row : seen) for (bool& cell : row) cell = false;
    int count = 0;
    for (int i = 0; i < PIN_COUNT; i++) {
        pinMode(PINS[i].pin, OUTPUT);
        digitalWrite(PINS[i].pin, drive_level);
        delayMicroseconds(SETTLE_US);
        for (int j = 0; j < PIN_COUNT; j++) {
            if (j == i || digitalRead(PINS[j].pin) != drive_level) continue;
            const int a = i < j ? i : j;
            const int b = i < j ? j : i;
            if (seen[a][b]) continue;
            seen[a][b] = true;
            if (count++ < MAX_REPORTED) bench::info("%s and %s are shorted", PINS[a].name, PINS[b].name);
        }
        pinMode(PINS[i].pin, pull_mode);
    }
    return count;
}

}  // namespace


void test_no_pin_stuck_low() {
    bench::metric("pins_tested", PIN_COUNT, "count");
    const int stuck = _stuck(INPUT_PULLUP, LOW, "shorted to ground?");
    bench::metric("pins_stuck_low", stuck, "count");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, stuck, "pins stuck low (see the INFO lines)");
}


void test_no_pin_stuck_high() {
    const int stuck = _stuck(INPUT_PULLDOWN, HIGH, "shorted to 3.3 V?");
    bench::metric("pins_stuck_high", stuck, "count");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, stuck, "pins stuck high (see the INFO lines)");
}


void test_no_shorts_driving_low() {
    const int pairs = _shorted_pairs(INPUT_PULLUP, LOW);
    bench::metric("shorted_pairs_low", pairs, "count");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, pairs, "shorted pins (see the INFO lines)");
}


void test_no_shorts_driving_high() {
    const int pairs = _shorted_pairs(INPUT_PULLDOWN, HIGH);
    bench::metric("shorted_pairs_high", pairs, "count");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, pairs, "shorted pins (see the INFO lines)");
    _all(INPUT);  // leave them floating, as after reset
}


// The operator looks: the firmware's green status LED (LED2, PB0) and red fault LED (LED3, PB1). LED1, the other
// green LED, is the power LED and stays on
void test_leds() {
    pinMode(STATUS_LED_PIN, OUTPUT);
    pinMode(FAULT_LED_PIN, OUTPUT);
    bool answered = false;
    bool ok_green = false;
    bool ok_red = false;

    digitalWrite(STATUS_LED_PIN, HIGH);
    digitalWrite(FAULT_LED_PIN, LOW);
    answered = bench::prompt_yes_no("status_led",
                                    "Is the green status LED (LED2) ON and the red fault LED (LED3) OFF? (LED1, the "
                                    "power LED, is always on)",
                                    PROMPT_TIMEOUT_MS, ok_green);
    if (answered) {
        digitalWrite(STATUS_LED_PIN, LOW);
        digitalWrite(FAULT_LED_PIN, HIGH);
        answered = bench::prompt_yes_no("fault_led", "Now is the green status LED (LED2) OFF and the red fault LED "
                                        "(LED3) ON?", PROMPT_TIMEOUT_MS, ok_red);
    }
    digitalWrite(STATUS_LED_PIN, LOW);
    digitalWrite(FAULT_LED_PIN, LOW);
    if (!answered) {
        TEST_IGNORE_MESSAGE("nobody answered the LED questions (run it with run_bench.py)");
    }
    bench::metric("status_led_ok", ok_green ? 1 : 0, "bit");
    bench::metric("fault_led_ok", ok_red ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(ok_green, "the status LED (PB0, LED2) or fault LED didn't look right with only PB0 on");
    TEST_ASSERT_TRUE_MESSAGE(ok_red, "the fault LED (PB1, LED3) or status LED didn't look right with only PB1 on");
}


void setup() {
    bench::begin("test_05_pins");
    UNITY_BEGIN();
    RUN_TEST(test_no_pin_stuck_low);
    RUN_TEST(test_no_pin_stuck_high);
    RUN_TEST(test_no_shorts_driving_low);
    RUN_TEST(test_no_shorts_driving_high);
    RUN_TEST(test_leds);
    UNITY_END();
    bench::end();
}


void loop() {}
