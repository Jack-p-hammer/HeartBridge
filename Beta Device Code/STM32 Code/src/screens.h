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
enum class CommandKind { PING, IMG, CLR, TMR, VLT, AUD, AUDSTOP };

// The latest reply to an AUD command from one screen
struct AudioReply {
    bool replied = false;     // false until the screen replies OK to the latest AUD sent to it
    uint32_t reply_ms = 0;    // millis() when the reply came, about when the prompt started playing
    uint32_t length_ms = 0;   // length of one play of the prompt, from the reply
};

// Start USART2 with hardware DE, then ping both screens until each answers, for up to BOOT_TIMEOUT_MS (they boot
// slower than the MCU). Blocking. Returns NORMAL_OPERATION if both answered, ERROR_INIT_FAILURE if either didn't
ErrorCode init();

// Queue a command for every screen. body is the command and its arguments, e.g. "IMG,StartUp.jpg". Non-blocking.
// Returns NORMAL_OPERATION, or ERROR_SCREEN_FAILURE if the queue is full (the command isn't sent)
ErrorCode send_to_all(CommandKind kind, const char* body);

// Send queued commands and collect their replies, retrying any that time out. Non-blocking: call on every pass of the
// main loop, including while it waits out a tick
void update();

// The first error since the last call, then cleared: ERROR_UNKNOWN_IMAGE if a screen doesn't have an image,
// ERROR_SCREEN_FAILURE for any other failed command. NORMAL_OPERATION if none. ERROR_UNKNOWN_IMAGE (fatal) wins over
// an earlier ERROR_SCREEN_FAILURE
ErrorCode get_last_error();

// The latest AUD reply from a screen (index 0 or 1), see AudioReply
AudioReply get_audio_reply(int index);

}  // namespace screens
