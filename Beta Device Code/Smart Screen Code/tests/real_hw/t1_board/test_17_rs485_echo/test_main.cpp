// test_17_rs485_echo
// The RS485 UART and the board's transceiver (U11, which switches direction by itself), with nothing on the bus: the
// receiver hears everything the driver sends (the echo bus.cpp ignores), so every byte sent comes back unchanged, and
// with nobody sending, nothing arrives. Same port, pins and baud rate as bus::init() (config.h). Talking to another
// node is test_21_rs485's.
//
// Needs: the screen board, its "USB to UART" USB-C to this computer, and NOTHING on its RS485 connector. No SD card or
// speaker
//
#include <unity.h>

#include <stdint.h>
#include "bench.h"
#include "config.h"
#include "driver/uart.h"
#include "esp_timer.h"

namespace {

constexpr size_t RX_BUFFER_BYTES = 2048;
constexpr size_t ECHO_BYTES = 4096;
constexpr size_t CHUNK_BYTES = 64;      // sent at a time, then read back
constexpr int CHUNK_TIMEOUT_MS = 50;    // 64 bytes take 5.6 ms at 115200 baud
constexpr int IDLE_MS = 500;

bool _ready = false;

}  // namespace


void setUp() {}
void tearDown() {}


void test_uart_starts() {
    uart_config_t config = {};
    config.baud_rate = BAUD;
    config.data_bits = UART_DATA_8_BITS;
    config.parity = UART_PARITY_DISABLE;
    config.stop_bits = UART_STOP_BITS_1;
    config.flow_ctrl = UART_HW_FLOWCTRL_DISABLE;
    config.source_clk = UART_SCLK_DEFAULT;
    TEST_ASSERT_EQUAL(ESP_OK, uart_driver_install(UART_PORT, RX_BUFFER_BYTES, 0, 0, nullptr, 0));
    TEST_ASSERT_EQUAL(ESP_OK, uart_param_config(UART_PORT, &config));
    TEST_ASSERT_EQUAL(ESP_OK, uart_set_pin(UART_PORT, RS485_TX_PIN, RS485_RX_PIN, UART_PIN_NO_CHANGE,
                                           UART_PIN_NO_CHANGE));
    _ready = true;
}


void test_quiet_bus_receives_nothing() {
    if (!_ready) {
        TEST_IGNORE_MESSAGE("no UART");
    }
    uart_flush_input(UART_PORT);
    uint8_t buffer[64];
    int received = 0;
    const int64_t until = esp_timer_get_time() + IDLE_MS * 1000LL;
    while (esp_timer_get_time() < until) {
        const int count = uart_read_bytes(UART_PORT, buffer, sizeof(buffer), pdMS_TO_TICKS(20));
        received += count > 0 ? count : 0;
    }
    bench::metric("idle_bytes", received, "bytes");
    TEST_ASSERT_EQUAL_MESSAGE(0, received, "bytes from an empty bus: noise, or the receiver isn't biased idle");
}


// Every byte value, in chunks like a frame
void test_every_byte_echoes() {
    if (!_ready) {
        TEST_IGNORE_MESSAGE("no UART");
    }
    uart_flush_input(UART_PORT);
    uint8_t sent[CHUNK_BYTES];
    uint8_t echoed[CHUNK_BYTES];
    size_t matching = 0;
    size_t lost = 0;
    const int64_t start = esp_timer_get_time();
    for (size_t offset = 0; offset < ECHO_BYTES; offset += CHUNK_BYTES) {
        for (size_t i = 0; i < CHUNK_BYTES; i++) {
            sent[i] = static_cast<uint8_t>((offset + i) * 7 + 3);
        }
        uart_write_bytes(UART_PORT, sent, CHUNK_BYTES);
        const int count = uart_read_bytes(UART_PORT, echoed, CHUNK_BYTES, pdMS_TO_TICKS(CHUNK_TIMEOUT_MS));
        const size_t got = count > 0 ? static_cast<size_t>(count) : 0;
        lost += CHUNK_BYTES - got;
        for (size_t i = 0; i < got; i++) {
            matching += echoed[i] == sent[i] ? 1 : 0;
        }
        uart_flush_input(UART_PORT);  // a short chunk's stragglers don't shift the next one
    }
    bench::metric("echo_ms", (esp_timer_get_time() - start) / 1000.0, "ms");
    bench::metric("echo_bytes_ok", matching, "bytes");
    bench::metric("echo_bytes_lost", lost, "bytes");
    TEST_ASSERT_EQUAL_MESSAGE(ECHO_BYTES, matching, "the transceiver didn't echo every byte unchanged");
}


extern "C" void app_main(void) {
    bench::begin("test_17_rs485_echo");
    UNITY_BEGIN();
    RUN_TEST(test_uart_starts);
    RUN_TEST(test_quiet_bus_receives_nothing);
    RUN_TEST(test_every_byte_echoes);
    UNITY_END();
    uart_driver_delete(UART_PORT);
    bench::end();
}
