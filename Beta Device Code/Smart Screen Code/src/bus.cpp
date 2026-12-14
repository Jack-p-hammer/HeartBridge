// bus.cpp
#include "bus.h"

#include <errno.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "audio.h"
#include "config.h"
#include "display.h"
#include "driver/uart.h"
#include "esp_log.h"
#include "status.h"

namespace bus {
namespace {

const char* const TAG = "bus";

constexpr size_t RX_BUFFER_BYTES = 2048;  // UART driver's receive buffer: holds what comes in while a command runs
constexpr size_t LINE_CHARS = 96;  // longest frame, without its "\n". The MCU's are at most 72
constexpr size_t MAX_ARGS = 4;  // most arguments after CMD (AUD has 2)

// The line being read
char _rx_line[LINE_CHARS + 1];
size_t _rx_length = 0;
bool _rx_overflow = false;  // the line ran past LINE_CHARS, so it's dropped when it ends

// The last command this screen ran and its reply, to resend if the MCU sends it again (it missed the reply)
bool _have_last = false;
unsigned _last_seq = 0;
char _last_body[LINE_CHARS + 1];  // the frame from CMD up to the '*'
char _last_reply[LINE_CHARS + 8];  // the whole reply frame, "\n" included


// The XOR of every byte from start up to end, see SCREEN_PROTOCOL.md
uint8_t _checksum(const char* start, const char* end) {
    uint8_t checksum = 0;
    for (const char* c = start; c < end; c++) {
        checksum ^= static_cast<uint8_t>(*c);
    }
    return checksum;
}


// Parse text as a whole decimal number no bigger than max. Returns false if it isn't one
bool _parse_uint(const char* text, uint32_t max, uint32_t* value) {
    if (text[0] < '0' || text[0] > '9') {
        return false;  // strtoul would take a sign or whitespace
    }
    char* end = nullptr;
    errno = 0;
    const unsigned long parsed = strtoul(text, &end, 10);
    if (errno != 0 || *end != '\0' || parsed > max) {
        return false;
    }
    *value = static_cast<uint32_t>(parsed);
    return true;
}


// Whether text is a usable file name: not empty, and nothing that leaves the images/ or audio/ folder
bool _valid_file_name(const char* text) {
    return text[0] != '\0' && text[0] != '.' && strchr(text, '/') == nullptr && strchr(text, '\\') == nullptr &&
           strlen(text) < display::FILE_NAME_CHARS;
}


// Run one command. value gets the reply's value after OK, if it has one (AUD's LENGTH_MS)
Status _run(const char* command, char** args, size_t arg_count, char* value, size_t value_size) {
    value[0] = '\0';
    if (strcmp(command, "PING") == 0 && arg_count == 0) {
        return Status::OK;
    }
    if (strcmp(command, "IMG") == 0 && arg_count == 1 && _valid_file_name(args[0])) {
        return display::show_image(args[0]);
    }
    if (strcmp(command, "CLR") == 0 && arg_count == 0) {
        return display::clear();
    }
    uint32_t number = 0;
    if (strcmp(command, "TMR") == 0 && arg_count == 1 && _parse_uint(args[0], UINT32_MAX, &number)) {
        return display::draw_timer(number);
    }
    if (strcmp(command, "VLT") == 0 && arg_count == 1) {
        if (strcmp(args[0], "-") == 0) {
            return display::draw_voltage(nullptr);
        }
        char* end = nullptr;
        const float volts = strtof(args[0], &end);
        if (end != args[0] && *end == '\0' && volts > -1000.0f && volts < 1000.0f) {
            return display::draw_voltage(&volts);
        }
        return Status::BADCMD;
    }
    if (strcmp(command, "AUD") == 0 && arg_count == 2 && _valid_file_name(args[0]) &&
        _parse_uint(args[1], audio::MAX_REPEAT_MS, &number)) {
        uint32_t length_ms = 0;
        const Status status = audio::play(args[0], number, &length_ms);
        if (status == Status::OK) {
            snprintf(value, value_size, "%lu", static_cast<unsigned long>(length_ms));
        }
        return status;
    }
    if (strcmp(command, "AUDSTOP") == 0 && arg_count == 0) {
        audio::stop();
        return Status::OK;
    }
    return Status::BADCMD;
}


// Send a reply frame, "<A,SEQ,STATUS[,VALUE]*CK\n", and keep it in case the MCU asks again
void _reply(unsigned seq, Status status, const char* value) {
    char* line = _last_reply;
    const size_t size = sizeof(_last_reply);
    int length = 0;
    if (status == Status::OK) {
        length = snprintf(line, size, "<%d,%u,OK%s%s", SCREEN_ADDRESS, seq, value[0] != '\0' ? "," : "", value);
    } else {
        length = snprintf(line, size, "<%d,%u,ERR,%s", SCREEN_ADDRESS, seq, status_reason(status));
    }
    snprintf(line + length, size - length, "*%02X\n", _checksum(line + 1, line + length));
    uart_write_bytes(UART_PORT, line, strlen(line));
}


// Handle one line from the bus, without its "\n" or any "\r"
void _handle_line(char* line) {
    // ">A,SEQ,CMD[,ARG...]*CK". Anything else (such as the other screen's reply) is ignored
    if (line[0] != '>') {
        return;
    }
    char* star = strrchr(line, '*');
    if (star == nullptr || strlen(star + 1) != 2) {
        ESP_LOGW(TAG, "Ignored, no checksum: %s", line);
        return;
    }
    char* end = nullptr;
    const unsigned long checksum = strtoul(star + 1, &end, 16);
    if (*end != '\0' || checksum != _checksum(line + 1, star)) {
        ESP_LOGW(TAG, "Ignored, bad checksum: %s", line);
        return;
    }
    *star = '\0';

    // Address and SEQ. A frame for the other screen is ignored, as is one that doesn't parse. Splitting the fields
    // ends each at its comma, so the frame is kept whole for the log
    char frame[LINE_CHARS + 1];
    strcpy(frame, line + 1);
    char* fields = line + 1;
    const char* address_field = strsep(&fields, ",");
    const char* seq_field = strsep(&fields, ",");
    uint32_t address = 0;
    uint32_t seq = 0;
    if (seq_field == nullptr || fields == nullptr || !_parse_uint(address_field, 9, &address) ||
        !_parse_uint(seq_field, 255, &seq)) {
        ESP_LOGW(TAG, "Ignored, doesn't parse: %s", frame);
        return;
    }
    if (address != SCREEN_ADDRESS) {
        return;
    }

    // The same command again: the MCU missed the reply, so send it again without running the command again. The
    // command must match too, so a restarted MCU counting SEQ up from the start doesn't get an old reply
    char* body = fields;
    if (_have_last && seq == _last_seq && strcmp(body, _last_body) == 0) {
        ESP_LOGW(TAG, "Repeated %lu,%s: reply sent again", static_cast<unsigned long>(seq), body);
        uart_write_bytes(UART_PORT, _last_reply, strlen(_last_reply));
        return;
    }
    strcpy(_last_body, body);
    _last_seq = seq;

    // CMD and its arguments
    const char* command = strsep(&fields, ",");
    char* args[MAX_ARGS];
    size_t arg_count = 0;
    bool too_many_args = false;
    while (fields != nullptr) {
        char* arg = strsep(&fields, ",");
        if (arg_count == MAX_ARGS) {
            too_many_args = true;
            break;
        }
        args[arg_count++] = arg;
    }

    char value[16];
    value[0] = '\0';
    const Status status = too_many_args ? Status::BADCMD : _run(command, args, arg_count, value, sizeof(value));
    _reply(seq, status, value);
    _have_last = true;
    if (status == Status::OK) {
        ESP_LOGI(TAG, "%s: OK%s%s", _last_body, value[0] != '\0' ? "," : "", value);
    } else {
        ESP_LOGE(TAG, "%s: ERR,%s", _last_body, status_reason(status));
    }
}

}  // namespace


esp_err_t init() {
    const uart_config_t config = {
        .baud_rate = BAUD,
        .data_bits = UART_DATA_8_BITS,
        .parity = UART_PARITY_DISABLE,
        .stop_bits = UART_STOP_BITS_1,
        .flow_ctrl = UART_HW_FLOWCTRL_DISABLE,
        .rx_flow_ctrl_thresh = 0,
        .rx_glitch_filt_thresh = 0,  // RX glitch filter off
        .source_clk = UART_SCLK_DEFAULT,
        .flags = {},
    };
    // No transmit buffer: a reply (under 40 bytes) fits the UART's FIFO, so uart_write_bytes() returns at once
    esp_err_t error = uart_driver_install(UART_PORT, RX_BUFFER_BYTES, 0, 0, nullptr, 0);
    if (error == ESP_OK) {
        error = uart_param_config(UART_PORT, &config);
    }
    if (error == ESP_OK) {
        // The board's transceiver switches direction by itself, so there's no DE (RTS) pin
        error = uart_set_pin(UART_PORT, RS485_TX_PIN, RS485_RX_PIN, UART_PIN_NO_CHANGE, UART_PIN_NO_CHANGE);
    }
    if (error != ESP_OK) {
        ESP_LOGE(TAG, "RS485 UART failed to start: %s", esp_err_to_name(error));
        return error;
    }
    ESP_LOGI(TAG, "RS485 on UART%d (TX GPIO%d, RX GPIO%d) at %d baud, address %d", UART_PORT, RS485_TX_PIN,
             RS485_RX_PIN, BAUD, SCREEN_ADDRESS);
    return ESP_OK;
}


void update() {
    uint8_t chunk[128];
    size_t buffered = 0;
    uart_get_buffered_data_len(UART_PORT, &buffered);
    while (buffered > 0) {
        const int read = uart_read_bytes(UART_PORT, chunk, buffered < sizeof(chunk) ? buffered : sizeof(chunk), 0);
        if (read <= 0) {
            return;
        }
        buffered -= read;
        for (int index = 0; index < read; index++) {
            const char c = static_cast<char>(chunk[index]);
            if (c == '\r') {
                continue;
            }
            if (c == '\n') {
                if (!_rx_overflow) {
                    _rx_line[_rx_length] = '\0';
                    _handle_line(_rx_line);
                }
                _rx_length = 0;
                _rx_overflow = false;
            } else if (_rx_length < LINE_CHARS) {
                _rx_line[_rx_length++] = c;
            } else {
                _rx_overflow = true;
            }
        }
    }
}

}  // namespace bus
