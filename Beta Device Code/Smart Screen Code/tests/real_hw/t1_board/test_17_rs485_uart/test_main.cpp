// test_17_rs485_uart
// The RS485 UART and the board's transceiver (U11, a THVD1406 in auto-direction mode), with nothing on the bus. Same
// port, pins and baud rate as bus::init() (config.h):
// - with nobody sending, nothing arrives: the bus's bias resistors (R79, R73) hold it idle
// - the board sends 4,096 bytes, every byte value, in the time 115200 baud takes, and hears none of them. U11's RE and
//   SHDN are tied high (R66, 0R): its driver follows DI, and its receiver output is off (high impedance, R64 pulls RO
//   high) whenever DI is low, so no start bit sent ever reaches RO (TI's THVD1406 datasheet, 8.4). Hearing its own
//   bytes would mean RE isn't held high, or RO and DI are shorted.
// Whether the bus carries the bytes, and what the board receives from another node, is test_21_rs485's: with nothing
// on the bus there's nothing to hear.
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
constexpr size_t SEND_BYTES = 4096;         // 356 ms at 115200 baud, 10 bits a byte
constexpr int SEND_TIMEOUT_MS = 2000;
constexpr int HEAR_MS = 100;                // after the last byte, for any of them to arrive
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


// Every byte value, sent as one stream; the receiver hears none of it (see the top)
void test_sending_hears_nothing() {
    if (!_ready) {
        TEST_IGNORE_MESSAGE("no UART");
    }
    uart_flush_input(UART_PORT);
    static uint8_t sent[SEND_BYTES];
    for (size_t i = 0; i < SEND_BYTES; i++) {
        sent[i] = static_cast<uint8_t>(i * 7 + 3);
    }
    const int64_t start = esp_timer_get_time();
    const int written = uart_write_bytes(UART_PORT, sent, SEND_BYTES);
    const esp_err_t done = uart_wait_tx_done(UART_PORT, pdMS_TO_TICKS(SEND_TIMEOUT_MS));
    bench::metric("send_ms", (esp_timer_get_time() - start) / 1000.0, "ms");
    uint8_t buffer[64];
    int heard = 0;
    const int64_t until = esp_timer_get_time() + HEAR_MS * 1000LL;
    while (esp_timer_get_time() < until) {
        const int count = uart_read_bytes(UART_PORT, buffer, sizeof(buffer), pdMS_TO_TICKS(20));
        heard += count > 0 ? count : 0;
    }
    bench::metric("sent_bytes_heard", heard, "bytes");
    TEST_ASSERT_EQUAL_MESSAGE(SEND_BYTES, written, "the UART didn't take every byte");
    TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, done, "the UART didn't finish sending");
    TEST_ASSERT_EQUAL_MESSAGE(0, heard, "the board heard its own bytes: U11's RE isn't held high (R66), or RO and DI "
                                        "are shorted");
}


extern "C" void app_main(void) {
    bench::begin("test_17_rs485_uart");
    UNITY_BEGIN();
    RUN_TEST(test_uart_starts);
    RUN_TEST(test_quiet_bus_receives_nothing);
    RUN_TEST(test_sending_hears_nothing);
    UNITY_END();
    uart_driver_delete(UART_PORT);
    bench::end();
}
