// test_12_i2c_bus
// The board's I2C bus (GPIO7 SDA, GPIO8 SCL, started as board::init_i2c() starts it): its 2.2 k pull-ups (to
// 3.3 V) hold both lines high, and the two audio chips on it answer: the ES8311 codec (0x18), which plays the prompts,
// and the ES7210 microphone ADC (0x40), unused but on the same wires, so a dead one can hold the bus. Anything else
// that answers (the LCD's touch controller, if its cable carries one) is reported, not judged.
//
// Needs: the screen board with its LCD, its "USB to UART" USB-C to this computer. No RS485 or speaker
//
#include <unity.h>

#include "bench.h"
#include "board.h"
#include "driver/gpio.h"
#include "driver/i2c_master.h"

namespace {

constexpr uint16_t ES8311_ADDRESS = 0x18;
constexpr uint16_t ES7210_ADDRESS = 0x40;
constexpr uint16_t FIRST_ADDRESS = 0x08;
constexpr uint16_t LAST_ADDRESS = 0x77;
constexpr int PROBE_TIMEOUT_MS = 20;

i2c_master_bus_handle_t _bus = nullptr;
bool _found[LAST_ADDRESS + 1] = {};

}  // namespace


void setUp() {}
void tearDown() {}


// With the ESP32-P4's pull-downs on (~45 k), only the board's pull-ups can hold a line high
void test_pull_ups_hold_both_lines_high() {
    const gpio_num_t pins[] = {board::I2C_SDA_PIN, board::I2C_SCL_PIN};
    int high = 0;
    for (gpio_num_t pin : pins) {
        gpio_reset_pin(pin);
        gpio_set_direction(pin, GPIO_MODE_INPUT);
        gpio_set_pull_mode(pin, GPIO_PULLDOWN_ONLY);
        high += gpio_get_level(pin);
        gpio_reset_pin(pin);
    }
    bench::metric("lines_high", high, "of 2");
    TEST_ASSERT_EQUAL_MESSAGE(2, high, "a line is held low (no pull-up, or a chip holding it)");
}


void test_scan_the_bus() {
    TEST_ASSERT_EQUAL(ESP_OK, board::init_i2c(&_bus));
    int count = 0;
    for (uint16_t address = FIRST_ADDRESS; address <= LAST_ADDRESS; address++) {
        _found[address] = i2c_master_probe(_bus, address, PROBE_TIMEOUT_MS) == ESP_OK;
        if (_found[address]) {
            count++;
            if (address != ES8311_ADDRESS && address != ES7210_ADDRESS) {
                bench::info("also answering: 0x%02X", address);
            }
        }
    }
    bench::metric("devices", count, "count");
}


void test_es8311_codec_answers() {
    TEST_ASSERT_TRUE_MESSAGE(_found[ES8311_ADDRESS], "no ES8311 at 0x18: no audio");
}


void test_es7210_adc_answers() {
    TEST_ASSERT_TRUE_MESSAGE(_found[ES7210_ADDRESS], "no ES7210 at 0x40");
}


extern "C" void app_main(void) {
    bench::begin("test_12_i2c_bus");
    UNITY_BEGIN();
    RUN_TEST(test_pull_ups_hold_both_lines_high);
    RUN_TEST(test_scan_the_bus);
    RUN_TEST(test_es8311_codec_answers);
    RUN_TEST(test_es7210_adc_answers);
    UNITY_END();
    i2c_del_master_bus(_bus);
    bench::end();
}
