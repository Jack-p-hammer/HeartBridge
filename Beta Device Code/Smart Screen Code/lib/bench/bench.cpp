// bench.cpp
#include "bench.h"

#include <stdarg.h>
#include <stdio.h>
#include "driver/uart.h"
#include "driver/uart_vfs.h"
#include "esp_mac.h"
#include "esp_system.h"
#include "esp_timer.h"
#include "freertos/FreeRTOS.h"
#include "sdkconfig.h"

namespace bench {
namespace {

constexpr uart_port_t CONSOLE_UART = static_cast<uart_port_t>(CONFIG_ESP_CONSOLE_UART_NUM);
constexpr int CONSOLE_RX_BUFFER_BYTES = 256;  // more than the UART's hardware FIFO, as the driver needs
constexpr int64_t READY_PERIOD_US = 500 * 1000;  // BENCH,READY repeats this often while begin() waits
constexpr uint32_t POLL_MS = 20;

const char* _test_name = "unknown";
char _uid[13] = "";
const char* _reset_reason = "?";
bool _console_started = false;


// stdout and stdin through the UART driver, so the start byte and the operator's answers can be read with a timeout
void _console_begin() {
    if (_console_started) {
        return;
    }
    setvbuf(stdout, nullptr, _IOLBF, 0);
    if (uart_driver_install(CONSOLE_UART, CONSOLE_RX_BUFFER_BYTES, 0, 0, nullptr, 0) == ESP_OK) {
        uart_vfs_dev_use_driver(CONSOLE_UART);
    }
    _console_started = true;
}


// One byte from the console, or -1 if none came within timeout_ms
int _read_byte(uint32_t timeout_ms) {
    uint8_t byte = 0;
    return uart_read_bytes(CONSOLE_UART, &byte, 1, pdMS_TO_TICKS(timeout_ms)) == 1 ? byte : -1;
}


const char* _reset_reason_name(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_POWERON: return "POWERON";
        case ESP_RST_EXT: return "EXT";
        case ESP_RST_SW: return "SW";
        case ESP_RST_PANIC: return "PANIC";
        case ESP_RST_INT_WDT: return "INT_WDT";
        case ESP_RST_TASK_WDT: return "TASK_WDT";
        case ESP_RST_WDT: return "WDT";
        case ESP_RST_DEEPSLEEP: return "DEEPSLEEP";
        case ESP_RST_BROWNOUT: return "BROWNOUT";
        case ESP_RST_SDIO: return "SDIO";
        case ESP_RST_USB: return "USB";
        case ESP_RST_JTAG: return "JTAG";
        case ESP_RST_EFUSE: return "EFUSE";
        case ESP_RST_PWR_GLITCH: return "PWR_GLITCH";
        case ESP_RST_CPU_LOCKUP: return "CPU_LOCKUP";
        default: return "UNKNOWN";
    }
}

}  // namespace


void begin(const char* test_name) {
    _test_name = test_name;
    _console_begin();
    uart_flush_input(CONSOLE_UART);

    const int64_t start_us = esp_timer_get_time();
    int64_t last_ready_us = start_us - READY_PERIOD_US;
    while (esp_timer_get_time() - start_us < static_cast<int64_t>(HOST_WAIT_MS) * 1000) {
        if (esp_timer_get_time() - last_ready_us >= READY_PERIOD_US) {
            last_ready_us = esp_timer_get_time();
            printf("BENCH,READY,%s\n", _test_name);
            fflush(stdout);
        }
        if (_read_byte(POLL_MS) == HOST_START_BYTE) {
            break;
        }
    }

    uint8_t mac[6] = {};
    esp_efuse_mac_get_default(mac);
    snprintf(_uid, sizeof(_uid), "%02X%02X%02X%02X%02X%02X", mac[0], mac[1], mac[2], mac[3], mac[4], mac[5]);
    const esp_reset_reason_t reason = esp_reset_reason();
    _reset_reason = _reset_reason_name(reason);
    printf("BENCH,BOOT,%s,%s,%s\n", _test_name, _uid, _reset_reason);
    if (reason == ESP_RST_PANIC || reason == ESP_RST_INT_WDT || reason == ESP_RST_TASK_WDT || reason == ESP_RST_WDT ||
        reason == ESP_RST_CPU_LOCKUP) {
        printf("BENCH,LASTFAULT,%s,reset=%s\n", _test_name, _reset_reason);
    }
    fflush(stdout);
}


void end() {
    printf("BENCH,DONE,%s\n", _test_name);
    fflush(stdout);
    uart_wait_tx_done(CONSOLE_UART, pdMS_TO_TICKS(1000));
}


void metric(const char* name, double value, const char* unit) {
    printf("METRIC,%s,%s,%.6g,%s\n", _test_name, name, value, unit);
    fflush(stdout);
}


void info(const char* format, ...) {
    printf("INFO,%s,", _test_name);
    va_list args;
    va_start(args, format);
    vprintf(format, args);
    va_end(args);
    printf("\n");
    fflush(stdout);
}


void file(const char* path, uint32_t bytes, uint32_t crc32) {
    printf("BENCH,FILE,%s,%s,%lu,%08lX\n", _test_name, path, static_cast<unsigned long>(bytes),
           static_cast<unsigned long>(crc32));
    fflush(stdout);
}


bool prompt_yes_no(const char* id, const char* question, uint32_t timeout_ms, bool& answer) {
    uart_flush_input(CONSOLE_UART);
    printf("PROMPT,%s,%s,%s\n", _test_name, id, question);
    fflush(stdout);
    const int64_t start_us = esp_timer_get_time();
    while (esp_timer_get_time() - start_us < static_cast<int64_t>(timeout_ms) * 1000) {
        const int c = _read_byte(POLL_MS);
        if (c == 'y' || c == 'Y' || c == 'n' || c == 'N') {
            answer = (c == 'y' || c == 'Y');
            return true;
        }
    }
    return false;
}


void announce(const char* what) {
    printf("BENCH,%s,%s\n", what, _test_name);
    fflush(stdout);
}


bool host_sent(char byte) {
    int c = _read_byte(0);
    while (c >= 0) {
        if (c == byte) {
            return true;
        }
        c = _read_byte(0);
    }
    return false;
}


const char* uid() {
    return _uid;
}


const char* reset_reason() {
    return _reset_reason;
}

}  // namespace bench
