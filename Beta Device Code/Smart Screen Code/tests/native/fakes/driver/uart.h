// driver/uart.h
// Native test fake of ESP-IDF's UART driver: the RS485 link. What the MCU sends goes into fake::uart.rx (a test's
// bus_receive()), and what the screen writes collects in fake::uart.tx. The setup calls are recorded, and each can be
// made to fail
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <deque>
#include <string>
#include "esp_err.h"
#include "freertos/FreeRTOS.h"

typedef int uart_port_t;
#define UART_NUM_0 0
#define UART_NUM_1 1
#define UART_NUM_2 2

typedef enum { UART_DATA_5_BITS, UART_DATA_6_BITS, UART_DATA_7_BITS, UART_DATA_8_BITS } uart_word_length_t;
typedef enum { UART_PARITY_DISABLE = 0, UART_PARITY_EVEN = 2, UART_PARITY_ODD = 3 } uart_parity_t;
typedef enum { UART_STOP_BITS_1 = 1, UART_STOP_BITS_1_5 = 2, UART_STOP_BITS_2 = 3 } uart_stop_bits_t;
typedef enum {
    UART_HW_FLOWCTRL_DISABLE = 0,
    UART_HW_FLOWCTRL_RTS = 1,
    UART_HW_FLOWCTRL_CTS = 2,
    UART_HW_FLOWCTRL_CTS_RTS = 3,
} uart_hw_flowcontrol_t;
typedef enum { UART_SCLK_DEFAULT = 0, UART_SCLK_XTAL = 1 } uart_sclk_t;
#define UART_PIN_NO_CHANGE (-1)

typedef struct {
    int baud_rate;
    uart_word_length_t data_bits;
    uart_parity_t parity;
    uart_stop_bits_t stop_bits;
    uart_hw_flowcontrol_t flow_ctrl;
    uint8_t rx_flow_ctrl_thresh;
    uint32_t rx_glitch_filt_thresh;
    uart_sclk_t source_clk;
    struct {
        uint32_t allow_pd : 1;
        uint32_t backup_before_sleep : 1;
    } flags;
} uart_config_t;

typedef void* QueueHandle_t;

namespace fake {

struct Uart {
    // Setup, as the firmware called it
    bool installed = false;
    uart_port_t port = -1;
    int rx_buffer_size = 0;
    int tx_buffer_size = 0;
    bool configured = false;
    uart_config_t config = {};
    int tx_pin = UART_PIN_NO_CHANGE;
    int rx_pin = UART_PIN_NO_CHANGE;
    int rts_pin = UART_PIN_NO_CHANGE;
    int cts_pin = UART_PIN_NO_CHANGE;
    // What each setup call returns
    esp_err_t install_error = ESP_OK;
    esp_err_t config_error = ESP_OK;
    esp_err_t pin_error = ESP_OK;
    bool write_fails = false;  // uart_write_bytes() returns -1, as for a bad argument

    std::deque<uint8_t> rx;  // received, not yet read
    std::string tx;          // everything written
};
inline Uart uart;

}  // namespace fake

inline esp_err_t uart_driver_install(uart_port_t uart_num, int rx_buffer_size, int tx_buffer_size, int queue_size,
                                     QueueHandle_t* uart_queue, int intr_alloc_flags) {
    (void)queue_size;
    (void)uart_queue;
    (void)intr_alloc_flags;
    if (fake::uart.install_error != ESP_OK) {
        return fake::uart.install_error;
    }
    fake::uart.installed = true;
    fake::uart.port = uart_num;
    fake::uart.rx_buffer_size = rx_buffer_size;
    fake::uart.tx_buffer_size = tx_buffer_size;
    return ESP_OK;
}

inline esp_err_t uart_param_config(uart_port_t uart_num, const uart_config_t* uart_config) {
    if (fake::uart.config_error != ESP_OK || uart_num != fake::uart.port) {
        return fake::uart.config_error != ESP_OK ? fake::uart.config_error : ESP_ERR_INVALID_ARG;
    }
    fake::uart.configured = true;
    fake::uart.config = *uart_config;
    return ESP_OK;
}

inline esp_err_t uart_set_pin(uart_port_t uart_num, int tx_io_num, int rx_io_num, int rts_io_num, int cts_io_num) {
    if (fake::uart.pin_error != ESP_OK || uart_num != fake::uart.port) {
        return fake::uart.pin_error != ESP_OK ? fake::uart.pin_error : ESP_ERR_INVALID_ARG;
    }
    fake::uart.tx_pin = tx_io_num;
    fake::uart.rx_pin = rx_io_num;
    fake::uart.rts_pin = rts_io_num;
    fake::uart.cts_pin = cts_io_num;
    return ESP_OK;
}

// Like the real driver: -1 if the driver isn't installed, otherwise the bytes queued (all of them, with no TX buffer
// the call returns once they're in the FIFO)
inline int uart_write_bytes(uart_port_t uart_num, const void* src, size_t size) {
    if (!fake::uart.installed || uart_num != fake::uart.port || fake::uart.write_fails) {
        return -1;
    }
    fake::uart.tx.append(static_cast<const char*>(src), size);
    return static_cast<int>(size);
}

inline esp_err_t uart_get_buffered_data_len(uart_port_t uart_num, size_t* size) {
    if (!fake::uart.installed || uart_num != fake::uart.port) {
        *size = 0;
        return ESP_FAIL;
    }
    *size = fake::uart.rx.size();
    return ESP_OK;
}

inline int uart_read_bytes(uart_port_t uart_num, void* buf, uint32_t length, TickType_t ticks_to_wait) {
    (void)ticks_to_wait;
    if (!fake::uart.installed || uart_num != fake::uart.port) {
        return -1;
    }
    uint8_t* bytes = static_cast<uint8_t*>(buf);
    uint32_t read = 0;
    while (read < length && !fake::uart.rx.empty()) {
        bytes[read++] = fake::uart.rx.front();
        fake::uart.rx.pop_front();
    }
    return static_cast<int>(read);
}
