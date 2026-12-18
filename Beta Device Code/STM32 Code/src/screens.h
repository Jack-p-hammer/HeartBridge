// screens.h
// The RS485 link to the two smart screens (USART2, hardware DE), see ../SCREEN_PROTOCOL.md. Commands are queued and
// sent one at a time by update(), each waiting for its screen's reply before the next goes out, so the two screens
// never talk over each other. A command that fails (an ERR reply, or no reply after every attempt) latches an error
// for get_last_error(). HMI.cpp builds the commands; this file only moves them.
#pragma once

#include <Arduino.h>
#include "Enums/error_codes.h"

namespace screens {

constexpr int SCREEN_COUNT = 2;  // addresses 1 and 2

// What a command does, so its reply can be handled. See SCREEN_PROTOCOL.md for each
enum class CommandKind { PING, IMG, CLR, TMR, VLT, CODE, AUD, AUDSTOP };

// The latest reply to an AUD command from one screen
struct AudioReply {
    bool replied = false;     // false until the screen replies OK to the latest AUD sent to it
    uint32_t reply_ms = 0;    // millis() when the reply came, about when the prompt started playing
    uint32_t length_ms = 0;   // length of one play of the prompt, from the reply
};

// Use one screen alone, for testing that screen while the other can't answer (tests/host/run_bench.py --screen). Both
// stay on the bus, since each carries one of its two terminators. Both screens are in use by default, as on the
// device. Call before init(): init() then waits for that screen only, and send_to_all() sends to it only.
//   address: 1 or 2 for that screen alone, 0 for both
// Returns NORMAL_OPERATION, or INTERNAL_ERROR for any other address (the screens in use stay as they were)
ErrorCode use_only(int address);

// Whether a screen (index 0 or 1) is in use: both, unless use_only() picked one
bool in_use(int index);

// How many screens are in use: SCREEN_COUNT, unless use_only() picked one
int count_in_use();

// Start USART2 with hardware DE, then ping the screens in use (both, unless use_only()) until each answers, for up to
// BOOT_TIMEOUT_MS (they boot slower than the MCU). Blocking. Returns NORMAL_OPERATION if every screen in use answered,
// ERROR_SCREEN1_NO_REPLY or ERROR_SCREEN2_NO_REPLY for the first that didn't
ErrorCode init();

// Queue a command for every screen in use. body is the command and its arguments, e.g. "IMG,StartUp.jpg".
// Non-blocking. Returns NORMAL_OPERATION, or ERROR_SCREEN_QUEUE_FULL if the queue is full (the command isn't sent)
ErrorCode send_to_all(CommandKind kind, const char* body);

// Send queued commands and collect their replies, retrying any that time out. Non-blocking: call on every pass of the
// main loop, including while it waits out a tick
void update();

// The first error since the last call, then cleared: ERROR_UNKNOWN_IMAGE if a screen doesn't have an image,
// ERROR_SCREEN1_NO_REPLY or ERROR_SCREEN2_NO_REPLY for a screen that didn't reply, or ERROR_SCREEN_DRAW_FAILED,
// ERROR_SCREEN_AUDIO_FAILED or ERROR_SCREEN_BAD_COMMAND by what it replied. NORMAL_OPERATION if none.
// ERROR_UNKNOWN_IMAGE (fatal) wins over an earlier one
ErrorCode get_last_error();

// The latest AUD reply from a screen (index 0 or 1), see AudioReply
AudioReply get_audio_reply(int index);

}  // namespace screens
