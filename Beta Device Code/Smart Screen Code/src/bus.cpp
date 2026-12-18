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
constexpr size_t RX_CHUNK_BYTES = 128;  // update() reads at a time
// The most reads update() makes a call: the driver's buffer, and the UART's own 128-byte FIFO. The rest waits for the
// next call
constexpr size_t RX_READS_PER_UPDATE = RX_BUFFER_BYTES / RX_CHUNK_BYTES + 1;
constexpr size_t LINE_CHARS = 96;  // longest frame, without its "\n". The MCU's are at most 72
constexpr size_t MAX_ARGS = 4;  // most arguments after CMD (AUD has 2)
constexpr size_t VALUE_CHARS = 16;  // a reply's VALUE, with its '\0'
constexpr size_t ECHO_BYTES = 128;  // most bytes on one echo line: a longer run without "\n" is printed in pieces
constexpr char HEX_DIGITS[] = "0123456789ABCDEF";

// The line being read
char _rx_line[LINE_CHARS + 1];
size_t _rx_length = 0;
bool _rx_overflow = false;  // the line ran past LINE_CHARS, so it's dropped when it ends

// The last command this screen ran and its reply, to resend if the MCU sends it again (it missed the reply)
bool _have_last = false;
unsigned _last_seq = 0;
char _last_body[LINE_CHARS + 1];  // the frame from CMD up to the '*'
char _last_reply[LINE_CHARS + 8];  // the whole reply frame, "\n" included
// A reply always fits: the longest is OK with a VALUE (an ERR's reason is shorter than one)
static_assert(sizeof("<9,255,OK,") - 1 + (VALUE_CHARS - 1) + sizeof("*FF\n") <= sizeof(_last_reply),
              "_reply()'s frame must fit, whatever the SEQ and VALUE");

// RS485_ECHO (config.h): the bytes received since the last echo line. A variable so the unit tests can turn it on
bool _echo = RS485_ECHO == 1;
uint8_t _echo_bytes[ECHO_BYTES];
size_t _echo_length = 0;


// The XOR of every byte from start up to end, see SCREEN_PROTOCOL.md. A frame is no longer than LINE_CHARS, so
// nothing past that is counted
uint8_t _checksum(const char* start, const char* end) {
    uint8_t checksum = 0;
    for (size_t i = 0; i < LINE_CHARS && start + i < end; i++) {
        checksum ^= static_cast<uint8_t>(start[i]);
    }
    return checksum;
}


// Write byte into text as itself if it's printable, a backslash as "\\", anything else as "\xNN". Returns the number of
// characters written, 0 if they don't fit in size (which counts the '\0' that ends them)
size_t _escape(uint8_t byte, char* text, size_t size) {
    char escaped[5] = {static_cast<char>(byte), '\0', '\0', '\0', '\0'};
    if (byte == '\\') {
        escaped[1] = '\\';
    } else if (byte < 0x20 || byte > 0x7E) {
        escaped[0] = '\\';
        escaped[1] = 'x';
        escaped[2] = HEX_DIGITS[byte >> 4];
        escaped[3] = HEX_DIGITS[byte & 0x0F];
    }
    const size_t length = strlen(escaped);
    if (text == nullptr || length >= size) {
        return 0;
    }
    memcpy(text, escaped, length + 1);
    return length;
}


// RS485_ECHO: print the bytes received since the last echo line, escaped (_escape()), and start the next.
// ended_line: they ended with "\n". Otherwise they're printed as they stand, marked as having no line end yet: the
// end of a burst without one, or a run too long for one echo line
void _echo_flush(bool ended_line) {
    if (!_echo || (_echo_length == 0 && !ended_line)) {
        return;
    }
    if (_echo_length > ECHO_BYTES) {
        ESP_LOGE(TAG, "Echo buffer overrun (%u bytes), dropped", static_cast<unsigned>(_echo_length));
        _echo_length = 0;
        return;
    }
    char text[ECHO_BYTES * 4 + 1];
    text[0] = '\0';
    size_t used = 0;
    for (size_t index = 0; index < _echo_length; index++) {
        used += _escape(_echo_bytes[index], text + used, sizeof(text) - used);
    }
    _echo_length = 0;
    ESP_LOGI(TAG, "RX%s: %s", ended_line ? "" : " (no line end yet)", text);
}


// RS485_ECHO: keep one byte received for the echo. "\n" prints the line it ends, and a full echo line is printed first
void _echo_byte(uint8_t byte) {
    if (!_echo) {
        return;
    }
    if (byte == '\n') {
        _echo_flush(true);
        return;
    }
    if (_echo_length >= ECHO_BYTES) {
        _echo_flush(false);
    }
    _echo_bytes[_echo_length++] = byte;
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
    return text != nullptr && text[0] != '\0' && text[0] != '.' && strchr(text, '/') == nullptr && strchr(text, '\\') == nullptr &&
           strlen(text) < display::FILE_NAME_CHARS;
}


// Whether text is an error code's or a state's name, as the MCU spells them: 1 to ERROR_CODE_CHARS capitals, digits and
// underscores
bool _valid_code_field(const char* text) {
    if (text == nullptr) {
        return false;
    }
    const size_t length = strlen(text);
    return length > 0 && length <= display::ERROR_CODE_CHARS &&
           strspn(text, "ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") == length;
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
    if (strcmp(command, "CODE") == 0 && arg_count == 2 && _valid_code_field(args[0]) && _valid_code_field(args[1])) {
        return display::draw_error_code(args[0], args[1]);
    }
    if (strcmp(command, "AUD") == 0 && arg_count == 2 && _valid_file_name(args[0]) &&
        _parse_uint(args[1], audio::MAX_REPEAT_MS, &number)) {
        uint32_t length_ms = 0;
        const Status status = audio::play(args[0], number, &length_ms);
        if (status == Status::OK) {
            (void)snprintf(value, value_size, "%lu", static_cast<unsigned long>(length_ms));  // fits, see VALUE_CHARS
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
    (void)snprintf(line + length, size - length, "*%02X\n", _checksum(line + 1, line + length));  // fits, see above
    const int frame_length = static_cast<int>(strlen(line));
    if (uart_write_bytes(UART_PORT, line, frame_length) != frame_length) {
        ESP_LOGE(TAG, "Reply not sent: the MCU will time out and ask again");
    }
}


// Check a command frame, ">A,SEQ,CMD[,ARG...]*CK", from the bus, and cut its checksum off. Returns false for anything
// else (such as the other screen's reply), which is ignored
bool _check_frame(char* line) {
    if (line[0] != '>') {
        return false;
    }
    char* star = strrchr(line, '*');
    if (star == nullptr || strlen(star + 1) != 2) {
        ESP_LOGW(TAG, "Ignored, no checksum: %s", line);
        return false;
    }
    char* end = nullptr;
    const unsigned long checksum = strtoul(star + 1, &end, 16);
    if (*end != '\0' || checksum != _checksum(line + 1, star)) {
        ESP_LOGW(TAG, "Ignored, bad checksum: %s", line);
        return false;
    }
    *star = '\0';
    return true;
}


// Run a frame's "CMD[,ARG...]" (fields, split at its commas here), reply with SEQ, and log the outcome
void _run_command(uint32_t seq, char* fields) {
    const char* command = strsep(&fields, ",");
    char* args[MAX_ARGS];
    size_t arg_count = 0;
    bool too_many_args = false;
    for (size_t field = 0; field <= MAX_ARGS && fields != nullptr; field++) {  // one past MAX_ARGS finds too many
        char* arg = strsep(&fields, ",");
        if (arg_count == MAX_ARGS) {
            too_many_args = true;
            break;
        }
        args[arg_count++] = arg;
    }

    char value[VALUE_CHARS];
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


// Handle one line from the bus, without its "\n" or any "\r"
void _handle_line(char* line) {
    if (!_check_frame(line)) {
        return;
    }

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
    if (_have_last && seq == _last_seq && strcmp(fields, _last_body) == 0) {
        ESP_LOGW(TAG, "Repeated %lu,%s: reply sent again", static_cast<unsigned long>(seq), fields);
        const int frame_length = static_cast<int>(strlen(_last_reply));
        if (uart_write_bytes(UART_PORT, _last_reply, frame_length) != frame_length) {
            ESP_LOGE(TAG, "Reply not sent again: the MCU will time out and ask again");
        }
        return;
    }
    strcpy(_last_body, fields);
    _last_seq = seq;
    _run_command(seq, fields);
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
    if (_echo) {
        ESP_LOGI(TAG, "RS485 echo on: every byte received is printed, as \"RX: ...\"");
    }
    return ESP_OK;
}


void update() {
    uint8_t chunk[RX_CHUNK_BYTES];
    size_t buffered = 0;
    if (uart_get_buffered_data_len(UART_PORT, &buffered) != ESP_OK) {
        return;  // only without the UART's driver, which init() reported
    }
    if (buffered == 0) {
        _echo_flush(false);  // RS485_ECHO: the end of a burst, so bytes with no line end are printed now
    }
    for (size_t chunk_read = 0; chunk_read < RX_READS_PER_UPDATE && buffered > 0; chunk_read++) {
        const int read = uart_read_bytes(UART_PORT, chunk, buffered < sizeof(chunk) ? buffered : sizeof(chunk), 0);
        if (read <= 0) {
            return;
        }
        buffered -= read;
        for (int index = 0; index < read; index++) {
            _echo_byte(chunk[index]);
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
