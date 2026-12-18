// test_10_board_signals
// Tier 1 (the MCU board on the main board): each main-board signal's idle level, with nothing plugged into the main
// board's connectors. Shows that the main board's pull resistors are fitted, that its traces reach the MCU, and that no
// connector pin is shorted to a rail. Tier 0's test_05_pins does this for the MCU board's other pins.
//
// The STM32's own pulls are about 40 kOhm (25 to 55), so against them:
// - Go_Enable, Stop_Enable and Laser_PWM read low with the internal pull-up on: the main board's 10k pull-downs
//   (R26, R17, R30) win, so the MOSFETs stay off while the MCU boots
// - Screen_Data_Dir (PD4) likewise reads low against R19 (10k), so the RS485 transceiver (U7) listens while the MCU
//   boots. With R20 (its DNP 10k pull-up) fitted as well, the line sits mid-rail and may read either way
// - Go_Button and Stop_Button charge their 0.1 uF filter capacitors (C14, C10) through the internal pull-up: about
//   3 ms, where a pin with no capacitor rises in microseconds
// - the 12 hinge switch inputs and PMM_RST have nothing on them: high with the pull-up, low with the pull-down
// - PGOOD (PE4), the 5 V buck's power-good (U4, R4 pull-up), reads high
// - RX_CAN (PD0) reads high with the internal pull-down on: the CAN transceiver (U8) drives it, recessive
//
// Needs: the main board only, nothing plugged into the main board's ports.
#include <Arduino.h>
#include <unity.h>

#include "bench.h"
#include "pins.h"

namespace {

constexpr uint32_t SETTLE_US = 50;              // far longer than a bare pin's RC time against the internal pulls
constexpr uint32_t BUTTON_DISCHARGE_MS = 20;    // 0.1 uF shorted by the pin: gone in microseconds, this is generous
constexpr uint32_t BUTTON_RISE_TIMEOUT_MS = 50;

struct Signal {
    uint32_t pin;
    const char* name;
};

const Signal PULLED_DOWN_OUTPUTS[] = {
    {NEXT_ENABLE_PIN, "Go_Enable (PB12, R26)"},
    {PAUSE_ENABLE_PIN, "Stop_Enable (PB13, R17)"},
    {LASER_PIN, "Laser_PWM (PB14, R30)"},
    {SCREEN_DE_PIN, "Screen_Data_Dir (PD4, R19)"},
};
constexpr int PULLED_DOWN_COUNT = sizeof(PULLED_DOWN_OUTPUTS) / sizeof(PULLED_DOWN_OUTPUTS[0]);

const Signal HINGE_INPUTS[] = {
    {HINGE_SWITCH_PINS[0], "Knee 1 (PA3, Knee port pin 8)"},   {HINGE_SWITCH_PINS[1], "Knee 2 (PD13, Knee port pin 6)"},
    {HINGE_SWITCH_PINS[2], "Knee 3 (PC7, Knee port pin 4)"},   {HINGE_SWITCH_PINS[3], "Knee 4 (PD12, Knee port pin 2)"},
    {HINGE_SWITCH_PINS[4], "Hip 1 1 (PD10, Hip port pin 8)"}, {HINGE_SWITCH_PINS[5], "Hip 1 2 (PD11, Hip port pin 6)"},
    {HINGE_SWITCH_PINS[6], "Hip 2 1 (PE0, Hip port pin 4)"},  {HINGE_SWITCH_PINS[7], "Hip 2 2 (PD2, Hip port pin 2)"},
    {HINGE_SWITCH_PINS[8], "Pad 1 (PD14, Pads port pin 8)"},   {HINGE_SWITCH_PINS[9], "Pad 2 (PC6, Pads port pin 6)"},
    {HINGE_SWITCH_PINS[10], "Pad 3 (PC1, Pads port pin 4)"},   {HINGE_SWITCH_PINS[11], "Pad 4 (PA5, Pads port pin 2)"},
};
constexpr int HINGE_COUNT = sizeof(HINGE_INPUTS) / sizeof(HINGE_INPUTS[0]);
static_assert(HINGE_COUNT == sizeof(HINGE_SWITCH_PINS) / sizeof(HINGE_SWITCH_PINS[0]), "a hinge pin is missing");

int _read_with(uint32_t pin, uint32_t mode) {
    pinMode(pin, mode);
    delayMicroseconds(SETTLE_US);
    return digitalRead(pin);
}

// How long a button input takes to read high through the internal pull-up, from its capacitor discharged. Returns
// milliseconds, or BUTTON_RISE_TIMEOUT_MS if it never did
float _button_rise_ms(uint32_t pin) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    delay(BUTTON_DISCHARGE_MS);
    const uint32_t start = bench::cycles();
    pinMode(pin, INPUT_PULLUP);
    while (digitalRead(pin) == LOW) {
        if (bench::cycles_to_us(bench::cycles() - start) > BUTTON_RISE_TIMEOUT_MS * 1000.0f) {
            return BUTTON_RISE_TIMEOUT_MS;
        }
    }
    return bench::cycles_to_us(bench::cycles() - start) / 1000.0f;
}

}  // namespace


void test_pgood_high() {
    const int level = _read_with(PE4, INPUT);
    bench::metric("pgood", level, "bit");
    TEST_ASSERT_EQUAL_INT_MESSAGE(HIGH, level, "PGOOD (PE4) is low: the 5 V buck (U4) says its output isn't good, or "
                                               "R4 is missing");
}


// Low against the internal pull-up: each output's 10k pull-down is there and connected
void test_output_pull_downs() {
    int ok = 0;
    for (const Signal& s : PULLED_DOWN_OUTPUTS) {
        if (_read_with(s.pin, INPUT_PULLUP) == LOW) {
            ok++;
        } else {
            bench::info("%s reads high with the internal pull-up on: its 10k pull-down is missing or not connected",
                        s.name);
        }
        _read_with(s.pin, INPUT);
    }
    bench::metric("output_pull_downs_ok", ok, "count");
    TEST_ASSERT_EQUAL_INT_MESSAGE(PULLED_DOWN_COUNT, ok, "an output's pull-down is missing (see the INFO lines)");
}


void test_button_filter_capacitors() {
    const float go_ms = _button_rise_ms(NEXT_BTN_PIN);
    const float stop_ms = _button_rise_ms(PAUSE_BTN_PIN);
    bench::metric("go_button_rise_ms", go_ms, "ms");
    bench::metric("stop_button_rise_ms", stop_ms, "ms");
    TEST_ASSERT_TRUE_MESSAGE(go_ms < BUTTON_RISE_TIMEOUT_MS, "Go_Button (PD8) never read high: shorted to ground?");
    TEST_ASSERT_TRUE_MESSAGE(stop_ms < BUTTON_RISE_TIMEOUT_MS, "Stop_Button (PD9) never read high: shorted to ground?");
}


void test_hinge_inputs_free() {
    int stuck_low = 0;
    int stuck_high = 0;
    for (const Signal& s : HINGE_INPUTS) {
        if (_read_with(s.pin, INPUT_PULLUP) == LOW) {
            stuck_low++;
            bench::info("%s reads low with the pull-up on: shorted to ground?", s.name);
        }
        if (_read_with(s.pin, INPUT_PULLDOWN) == HIGH) {
            stuck_high++;
            bench::info("%s reads high with the pull-down on: shorted to 3.3 V?", s.name);
        }
        _read_with(s.pin, INPUT);
    }
    bench::metric("hinge_inputs_tested", HINGE_COUNT, "count");
    bench::metric("hinge_stuck_low", stuck_low, "count");
    bench::metric("hinge_stuck_high", stuck_high, "count");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, stuck_low + stuck_high, "hinge inputs stuck (see the INFO lines)");
}


// Nothing on PMM_RST with the PMM port empty. Left high-impedance afterwards, as pins.h asks
void test_pmm_reset_line_free() {
    const int with_pull_up = _read_with(PMM_RST_PIN, INPUT_PULLUP);
    const int with_pull_down = _read_with(PMM_RST_PIN, INPUT_PULLDOWN);
    _read_with(PMM_RST_PIN, INPUT);
    bench::metric("pmm_rst_free", with_pull_up == HIGH && with_pull_down == LOW ? 1 : 0, "bit");
    TEST_ASSERT_EQUAL_INT_MESSAGE(HIGH, with_pull_up, "PMM_RST (PC11) reads low with the pull-up on: shorted to ground?");
    TEST_ASSERT_EQUAL_INT_MESSAGE(LOW, with_pull_down, "PMM_RST (PC11) reads high with the pull-down on: shorted to 3.3 V?");
}


// The CAN transceiver drives RXD high (recessive) on an idle bus, in normal mode and in standby
void test_can_rxd_driven() {
    pinMode(CAN_STANDBY_PIN, OUTPUT);
    digitalWrite(CAN_STANDBY_PIN, LOW);
    delay(1);
    const int level = _read_with(CAN_RX_PIN, INPUT_PULLDOWN);
    _read_with(CAN_RX_PIN, INPUT);
    bench::metric("can_rxd_idle_high", level, "bit");
    TEST_ASSERT_EQUAL_INT_MESSAGE(HIGH, level, "RX_CAN (PD0) isn't driven high: is the CAN transceiver (U8) powered "
                                               "(+5 V and +3.3 V) and connected?");
}


void setup() {
    bench::begin("test_10_board_signals");
    UNITY_BEGIN();
    RUN_TEST(test_pgood_high);
    RUN_TEST(test_output_pull_downs);
    RUN_TEST(test_button_filter_capacitors);
    RUN_TEST(test_hinge_inputs_free);
    RUN_TEST(test_pmm_reset_line_free);
    RUN_TEST(test_can_rxd_driven);
    UNITY_END();
    bench::end();
}


void loop() {}
