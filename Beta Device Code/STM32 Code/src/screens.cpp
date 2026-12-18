// screens.cpp
#include "screens.h"

#include <stdlib.h>
#include <string.h>
#include "debug_print.h"
#include "pinmap.h"
#include "pins.h"

namespace screens {
namespace {

constexpr uint32_t BAUD = 115200;
constexpr uint32_t REPLY_TIMEOUT_MS = 500;  // from sending a command to giving up on its reply. IMG replies once drawn
constexpr int SEND_ATTEMPTS = 3;  // tries at each command before it fails
constexpr uint32_t BOOT_TIMEOUT_MS = 10000;  // init()'s wait for the screens in use to answer a ping. TODO: Measure the screens' boot time
constexpr uint32_t BOOT_POLL_US = 100;  // init()'s wait between updates while it pings
constexpr uint32_t BOOT_POLLS = BOOT_TIMEOUT_MS * 1000 / BOOT_POLL_US + 1;  // more than BOOT_TIMEOUT_MS allows
constexpr size_t QUEUE_LENGTH = 16;  // commands waiting to go out
constexpr size_t BODY_CHARS = 48;  // longest command body, e.g. "AUD,kneelFailure.wav,1000"
constexpr size_t LINE_CHARS = 72;  // longest frame, the body plus ">A,SEQ," and "*CK\n"
static_assert(sizeof(">255,255,") - 1 + (BODY_CHARS - 1) + sizeof("*FF\n") <= LINE_CHARS,
              "_send_head()'s frame must fit, whatever the address, SEQ and body");
// update() reads no more than the UART's receive buffer holds a call. The rest waits for the next call
constexpr size_t RX_CHARS_PER_UPDATE = SERIAL_RX_BUFFER_SIZE;
// Driver enable assertion and deassertion times around each frame, in 1/16ths of a bit (USART_CR1 DEAT/DEDT), so the
// transceiver is driving before the first bit and until after the last
constexpr uint32_t DE_GUARD_SIXTEENTHS = 8;
constexpr ErrorCode NO_REPLY_ERRORS[SCREEN_COUNT] = {ErrorCode::ERROR_SCREEN1_NO_REPLY,
                                                     ErrorCode::ERROR_SCREEN2_NO_REPLY};  // by address - 1

struct Command {
    uint8_t address;  // 1 or 2
    CommandKind kind;
    char body[BODY_CHARS];
};

Uart _serial(SCREEN_RX_PIN, SCREEN_TX_PIN);

// Commands waiting to go out, a ring buffer. _queue[_queue_head] is the next (or the one in flight)
Command _queue[QUEUE_LENGTH];
size_t _queue_head = 0;
size_t _queue_count = 0;

// The command in flight, at _queue[_queue_head]
bool _in_flight = false;
uint8_t _seq = 0;  // its sequence number, see SCREEN_PROTOCOL.md
int _attempts = 0;  // times it's been sent
uint32_t _sent_ms = 0;  // millis() it was last sent

// The reply being read
char _rx_line[LINE_CHARS];
size_t _rx_length = 0;
bool _rx_overflow = false;  // the line ran past LINE_CHARS, so it's dropped when it ends

ErrorCode _last_error = ErrorCode::NORMAL_OPERATION;  // first error since get_last_error(), see there
bool _in_use[SCREEN_COUNT] = {true, true};  // the screens init() and send_to_all() use, see use_only()
bool _screen_answered[SCREEN_COUNT] = {false, false};  // any valid reply since init(), for init()'s pings
AudioReply _audio_replies[SCREEN_COUNT];


// Whether every screen in use has answered since init()
bool _all_answered() {
    for (int index = 0; index < SCREEN_COUNT; index++) {
        if (_in_use[index] && !_screen_answered[index]) {
            return false;
        }
    }
    return true;
}


// The XOR of every byte from start up to end, see SCREEN_PROTOCOL.md. A frame is no longer than LINE_CHARS, so
// nothing past that is counted
uint8_t _checksum(const char* start, const char* end) {
    uint8_t checksum = 0;
    for (size_t i = 0; i < LINE_CHARS && start + i < end; i++) {
        checksum ^= static_cast<uint8_t>(start[i]);
    }
    return checksum;
}


// Latch an error for get_last_error(), keeping the first since it was last read, unless a fatal
// ERROR_UNKNOWN_IMAGE comes after another: then the fatal one, so it isn't hidden
void _fail(ErrorCode error) {
    if (_last_error == ErrorCode::NORMAL_OPERATION || error == ErrorCode::ERROR_UNKNOWN_IMAGE) {
        _last_error = error;
    }
}


// The error for a command a screen replied ERR to, from the reply's reason (SCREEN_PROTOCOL.md)
ErrorCode _reply_error(CommandKind kind, const char* reason) {
    if (strcmp(reason, "BADCMD") == 0) {
        return ErrorCode::ERROR_SCREEN_BAD_COMMAND;
    }
    if (kind == CommandKind::AUD || kind == CommandKind::AUDSTOP) {
        return ErrorCode::ERROR_SCREEN_AUDIO_FAILED;
    }
    // An image the screen doesn't have is fatal, like an image file missing on the Pi. Anything else aborts
    if (kind == CommandKind::IMG && strcmp(reason, "NOFILE") == 0) {
        return ErrorCode::ERROR_UNKNOWN_IMAGE;
    }
    return ErrorCode::ERROR_SCREEN_DRAW_FAILED;
}


// Queue one command. Returns false if the queue is full
bool _enqueue(uint8_t address, CommandKind kind, const char* body) {
    if (address < 1 || address > SCREEN_COUNT || body == nullptr) {
        LOG_ERROR("No screen at address %u, or no command for it: not queued", (unsigned)address);
        _fail(ErrorCode::INTERNAL_ERROR);  // latched, since the callers know the queue has room
        return false;
    }
    if (_queue_count == QUEUE_LENGTH) {
        return false;
    }
    Command& command = _queue[(_queue_head + _queue_count) % QUEUE_LENGTH];
    command.address = address;
    command.kind = kind;
    strncpy(command.body, body, BODY_CHARS - 1);
    command.body[BODY_CHARS - 1] = '\0';
    _queue_count++;
    if (kind == CommandKind::AUD) {
        _audio_replies[address - 1] = AudioReply();  // not replied until this one is
    }
    return true;
}


// Done with the command in flight, whatever happened to it: on to the next
void _pop() {
    _queue_head = (_queue_head + 1) % QUEUE_LENGTH;
    _queue_count--;
    _in_flight = false;
}


// Send (or resend) the command at the head of the queue
void _send_head() {
    const Command& command = _queue[_queue_head];
    char line[LINE_CHARS];
    // Both always fit, see LINE_CHARS
    const int length = snprintf(line, sizeof(line), ">%u,%u,%s", command.address, _seq, command.body);
    const uint8_t checksum = _checksum(line + 1, line + length);
    (void)snprintf(line + length, sizeof(line) - length, "*%02X\n", checksum);
    _serial.write(line);
    _attempts++;
    _sent_ms = millis();
}


// Handle a complete line from the bus: the reply to the command in flight, or something to ignore
void _handle_line(char* line) {
    // "<A,SEQ,STATUS[,VALUE...]*CK"
    char* star = strrchr(line, '*');
    if (line[0] != '<' || star == nullptr) {
        return;
    }
    const uint8_t checksum = static_cast<uint8_t>(strtoul(star + 1, nullptr, 16));
    if (checksum != _checksum(line + 1, star) || !_in_flight) {
        return;
    }
    *star = '\0';

    const Command& command = _queue[_queue_head];
    char* fields = line + 1;
    const long address = strtol(strsep(&fields, ","), nullptr, 10);
    const char* seq_field = strsep(&fields, ",");
    const char* status = strsep(&fields, ",");
    if (seq_field == nullptr || status == nullptr || address != command.address || strtol(seq_field, nullptr, 10) != _seq) {
        return;  // a late reply to an earlier command, or a garbled one
    }
    _screen_answered[address - 1] = true;

    if (strcmp(status, "OK") == 0) {
        if (command.kind == CommandKind::AUD && fields != nullptr) {
            AudioReply& reply = _audio_replies[address - 1];
            reply.replied = true;
            reply.reply_ms = millis();
            reply.length_ms = strtoul(fields, nullptr, 10);
        }
    } else {
        const char* reason = fields != nullptr ? fields : "";
        LOG_ERROR("Screen %ld failed \"%s\": %s", address, command.body, reason);
        _fail(_reply_error(command.kind, reason));
    }
    _pop();
}


// Start USART2, then hand its DE pin (PD4) to the UART so it drives the transceiver's direction around each frame
void _init_serial() {
    _serial.begin(BAUD);
    pin_function(digitalPinToPinName(SCREEN_DE_PIN), STM_PIN_DATA(STM_MODE_AF_PP, GPIO_NOPULL, GPIO_AF7_USART2));
    USART2->CR1 &= ~USART_CR1_UE;  // DE settings only change while the UART is off
    USART2->CR1 |= (DE_GUARD_SIXTEENTHS << USART_CR1_DEAT_Pos) | (DE_GUARD_SIXTEENTHS << USART_CR1_DEDT_Pos);
    USART2->CR3 |= USART_CR3_DEM;  // DEP stays 0: DE high while transmitting
    USART2->CR1 |= USART_CR1_UE;
}

}  // namespace


ErrorCode use_only(int address) {
    if (address < 0 || address > SCREEN_COUNT) {
        LOG_ERROR("No screen %d: use_only() takes 1, 2, or 0 for both", address);
        return ErrorCode::INTERNAL_ERROR;
    }
    for (int index = 0; index < SCREEN_COUNT; index++) {
        _in_use[index] = address == 0 || index == address - 1;
    }
    return ErrorCode::NORMAL_OPERATION;
}


bool in_use(int index) {
    return index >= 0 && index < SCREEN_COUNT && _in_use[index];
}


int count_in_use() {
    int count = 0;
    for (int index = 0; index < SCREEN_COUNT; index++) {
        count += _in_use[index] ? 1 : 0;
    }
    return count;
}


ErrorCode init() {
    LOG_DEBUG("Initializing screens...");
    if (count_in_use() == 0) {
        LOG_ERROR("No screen in use");  // use_only() never leaves none: memory corrupted
        return ErrorCode::INTERNAL_ERROR;
    }
    for (int index = 0; index < SCREEN_COUNT; index++) {
        if (!_in_use[index]) {
            LOG_WARNING("Screen %d not in use (screens::use_only())", index + 1);
        }
    }
    _init_serial();

    // One ping at a time, taking turns between the screens in use that haven't answered, so one that's still booting
    // doesn't hold up the other
    const uint32_t start_ms = millis();
    int last_pinged = SCREEN_COUNT - 1;
    for (uint32_t poll = 0; poll < BOOT_POLLS && !_all_answered() && millis() - start_ms < BOOT_TIMEOUT_MS; poll++) {
        if (_queue_count == 0) {
            int index = (last_pinged + 1) % SCREEN_COUNT;
            if (_screen_answered[index] || !_in_use[index]) {
                index = last_pinged;
            }
            (void)_enqueue(index + 1, CommandKind::PING, "PING");  // the queue is empty
            last_pinged = index;
        }
        update();
        // A ping that went unanswered while the screens booted isn't an error, so a timeout is dropped. Any other
        // error (an ERR reply) is returned. An update() latches one error at most, so it's checked after each
        bool timed_out = false;
        for (ErrorCode no_reply : NO_REPLY_ERRORS) {
            timed_out = timed_out || _last_error == no_reply;
        }
        if (timed_out) {
            _last_error = ErrorCode::NORMAL_OPERATION;
        } else if (_last_error != ErrorCode::NORMAL_OPERATION) {
            return get_last_error();
        }
        delayMicroseconds(BOOT_POLL_US);
    }

    for (int index = 0; index < SCREEN_COUNT; index++) {
        if (_in_use[index] && !_screen_answered[index]) {
            LOG_ERROR("Screen %d didn't answer within %lu ms", index + 1, (unsigned long)BOOT_TIMEOUT_MS);
            return NO_REPLY_ERRORS[index];
        }
    }
    LOG_INFO("Screens initialized");
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode send_to_all(CommandKind kind, const char* body) {
    if (body == nullptr) {
        LOG_ERROR("No screen command to send");
        return ErrorCode::INTERNAL_ERROR;
    }
    const int in_use_count = count_in_use();
    if (in_use_count == 0) {
        LOG_ERROR("No screen in use, \"%s\" not sent", body);  // use_only() never leaves none: memory corrupted
        return ErrorCode::INTERNAL_ERROR;
    }
    if (_queue_count + in_use_count > QUEUE_LENGTH) {
        LOG_ERROR("Screen command queue full, \"%s\" not sent", body);
        return ErrorCode::ERROR_SCREEN_QUEUE_FULL;
    }
    for (int index = 0; index < SCREEN_COUNT; index++) {
        if (_in_use[index]) {
            (void)_enqueue(index + 1, kind, body);  // there's room, checked above
        }
    }
    return ErrorCode::NORMAL_OPERATION;
}


void update() {
    // Read whatever has come in, a line at a time
    for (size_t i = 0; i < RX_CHARS_PER_UPDATE && _serial.available() > 0; i++) {
        const char c = static_cast<char>(_serial.read());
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
        } else if (_rx_length < LINE_CHARS - 1) {
            _rx_line[_rx_length++] = c;
        } else {
            _rx_overflow = true;
        }
    }

    // No reply in time: send it again, or give up on it
    if (_in_flight && millis() - _sent_ms > REPLY_TIMEOUT_MS) {
        const Command& command = _queue[_queue_head];
        if (_attempts < SEND_ATTEMPTS) {
            LOG_WARNING("Screen %u didn't reply to \"%s\", attempt %d/%d", command.address, command.body, _attempts,
                        SEND_ATTEMPTS);
            _send_head();
        } else {
            LOG_ERROR("Screen %u didn't reply to \"%s\" after %d attempts", command.address, command.body,
                      SEND_ATTEMPTS);
            _fail(NO_REPLY_ERRORS[command.address - 1]);
            _pop();
        }
    }

    // Next command
    if (!_in_flight && _queue_count > 0) {
        _seq++;
        _attempts = 0;
        _in_flight = true;
        _send_head();
    }
}


ErrorCode get_last_error() {
    const ErrorCode error = _last_error;
    _last_error = ErrorCode::NORMAL_OPERATION;
    return error;
}


AudioReply get_audio_reply(int index) {
    if (index < 0 || index >= SCREEN_COUNT) {
        LOG_ERROR("No screen at index %d, its audio not replied", index);
        return AudioReply();
    }
    return _audio_replies[index];
}

}  // namespace screens
