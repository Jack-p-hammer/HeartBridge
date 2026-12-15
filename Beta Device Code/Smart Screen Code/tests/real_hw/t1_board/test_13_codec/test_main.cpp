// test_13_codec
// The ES8311 codec is the right chip and starts as the firmware starts it: its chip ID registers read 0x83 0x11, then
// audio::init() brings up I2S, the codec and the NS4150B amplifier's enable (GPIO53) and returns OK. The ES7210's ID is
// recorded too (it shares the bus, see test_12_i2c_bus). Playing is test_14_audio's; hearing it, test_20_speaker's.
//
// Needs: the screen board, its "USB to UART" USB-C to this computer. No SD card, RS485 or speaker
//
#include <unity.h>

#include "audio.h"
#include "bench.h"
#include "board.h"
#include "driver/i2c_master.h"
#include "esp_timer.h"
#include "status.h"

namespace {

constexpr uint16_t ES8311_ADDRESS = 0x18;
constexpr uint16_t ES7210_ADDRESS = 0x40;
constexpr uint8_t ES8311_CHIP_ID1_REG = 0xFD;
constexpr uint8_t ES8311_CHIP_ID2_REG = 0xFE;
constexpr uint8_t ES8311_VERSION_REG = 0xFF;
constexpr uint8_t ES8311_CHIP_ID1 = 0x83;
constexpr uint8_t ES8311_CHIP_ID2 = 0x11;
constexpr uint8_t ES7210_CHIP_ID1_REG = 0x3D;
constexpr uint8_t ES7210_CHIP_ID0_REG = 0x3E;
constexpr uint32_t BUS_HZ = 100000;
constexpr int TIMEOUT_MS = 50;


// One register of a chip on the bus. Fails the test if it doesn't answer
uint8_t _read(i2c_master_bus_handle_t bus, uint16_t address, uint8_t reg) {
    i2c_device_config_t config = {};
    config.dev_addr_length = I2C_ADDR_BIT_LEN_7;
    config.device_address = address;
    config.scl_speed_hz = BUS_HZ;
    i2c_master_dev_handle_t device = nullptr;
    TEST_ASSERT_EQUAL(ESP_OK, i2c_master_bus_add_device(bus, &config, &device));
    uint8_t value = 0;
    const esp_err_t error = i2c_master_transmit_receive(device, &reg, 1, &value, 1, TIMEOUT_MS);
    i2c_master_bus_rm_device(device);
    TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, error, "no answer from the chip");
    return value;
}

}  // namespace


void setUp() {}
void tearDown() {}


void test_chip_ids() {
    i2c_master_bus_handle_t bus = nullptr;
    TEST_ASSERT_EQUAL(ESP_OK, board::init_i2c(&bus));
    const uint8_t id1 = _read(bus, ES8311_ADDRESS, ES8311_CHIP_ID1_REG);
    const uint8_t id2 = _read(bus, ES8311_ADDRESS, ES8311_CHIP_ID2_REG);
    bench::metric("es8311_chip_id", (id1 << 8) | id2, "hex");
    bench::metric("es8311_version", _read(bus, ES8311_ADDRESS, ES8311_VERSION_REG), "hex");
    bench::metric("es7210_chip_id", (_read(bus, ES7210_ADDRESS, ES7210_CHIP_ID1_REG) << 8) |
                                        _read(bus, ES7210_ADDRESS, ES7210_CHIP_ID0_REG), "hex");
    i2c_del_master_bus(bus);  // audio::init() starts its own
    TEST_ASSERT_EQUAL_HEX8(ES8311_CHIP_ID1, id1);
    TEST_ASSERT_EQUAL_HEX8(ES8311_CHIP_ID2, id2);
}


void test_audio_starts() {
    const int64_t start = esp_timer_get_time();
    const Status status = audio::init();
    bench::metric("audio_init_ms", (esp_timer_get_time() - start) / 1000.0, "ms");
    TEST_ASSERT_EQUAL_MESSAGE(static_cast<int>(Status::OK), static_cast<int>(status),
                              "audio::init() failed: see the log for which part");
}


extern "C" void app_main(void) {
    bench::begin("test_13_codec");
    UNITY_BEGIN();
    RUN_TEST(test_chip_ids);
    RUN_TEST(test_audio_starts);
    UNITY_END();
    bench::end();
}
