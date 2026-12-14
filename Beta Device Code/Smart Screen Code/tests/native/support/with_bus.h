// with_bus.h
// The real bus.cpp, on the fake UART, running commands on the real display.cpp and audio.cpp (with_display.h,
// with_audio.h). A test sends what the MCU would (bus_receive(), or send() to also run bus::update()) and reads what the
// screen replied (take_tx()). command() and reply() build frames with their checksums, as SCREEN_PROTOCOL.md sets out.
// reset_bus() puts it back the way it is at power-up, with no line half read and no last command to resend
#pragma once

#include <stdio.h>
#include <string.h>
#include <string>
#include "with_audio.h"
#include "with_display.h"

#if defined(__MINGW32__)
// ESP-IDF's C library (newlib) has strsep(), MinGW's doesn't: the same function, for bus.cpp
inline char* strsep(char** string, const char* delimiters) {
    char* start = *string;
    if (start == nullptr) {
        return nullptr;
    }
    char* end = start + strcspn(start, delimiters);
    if (*end == '\0') {
        *string = nullptr;
    } else {
        *end = '\0';
        *string = end + 1;
    }
    return start;
}
#endif

#include "bus.cpp"

inline void reset_bus() {
    bus::_rx_length = 0;
    bus::_rx_overflow = false;
    bus::_have_last = false;
    bus::_last_seq = 0;
    bus::_last_body[0] = '\0';
    bus::_last_reply[0] = '\0';
    bus::_echo = RS485_ECHO == 1;
    bus::_echo_length = 0;
}

// The checksum of a frame's body, the text between '>'/'<' and '*': two uppercase hex digits
inline std::string checksum_of(const std::string& body) {
    unsigned checksum = 0;
    for (char c : body) {
        checksum ^= static_cast<uint8_t>(c);
    }
    char hex[3];
    snprintf(hex, sizeof(hex), "%02X", checksum);
    return hex;
}

// A whole frame: direction ('>' or '<'), body, '*', checksum, "\n"
inline std::string frame(char direction, const std::string& body) {
    return std::string(1, direction) + body + "*" + checksum_of(body) + "\n";
}

// The MCU's command to this screen (address 1, the build's SCREEN_ADDRESS), e.g. command(7, "IMG,a.jpg")
inline std::string command(unsigned seq, const std::string& cmd, int address = SCREEN_ADDRESS) {
    return frame('>', std::to_string(address) + "," + std::to_string(seq) + "," + cmd);
}

// This screen's reply, e.g. reply(7, "OK") or reply(7, "ERR,NOFILE")
inline std::string reply(unsigned seq, const std::string& status) {
    return frame('<', std::to_string(SCREEN_ADDRESS) + "," + std::to_string(seq) + "," + status);
}

// Bytes arriving from the bus, into the UART's receive buffer
inline void bus_receive(const std::string& bytes) {
    fake::uart.rx.insert(fake::uart.rx.end(), bytes.begin(), bytes.end());
}

// What the screen has sent since the last call
inline std::string take_tx() {
    std::string tx = fake::uart.tx;
    fake::uart.tx.clear();
    return tx;
}

// Bytes arriving, then one pass of the main loop's bus::update(). Returns what the screen sent back
inline std::string send(const std::string& bytes) {
    bus_receive(bytes);
    bus::update();
    return take_tx();
}
