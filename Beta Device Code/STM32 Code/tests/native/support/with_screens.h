// with_screens.h
// The real screens.cpp, compiled into the test so its file-local state can be set up and checked. reset_screens() puts
// it back the way it is at power-up.
//
// fake::smart_screens are the two smart screens at the other end of the fake RS485 bus (fake::screen_bus), answering
// the way SCREEN_PROTOCOL.md says: each command addressed to a screen with a good checksum gets a reply, queued for
// the firmware to read on its next update(). connect_smart_screens() puts them on the bus
#pragma once

#include "native_test.h"
#include "screens.cpp"

namespace fake {

struct SmartScreen {
    bool answering = true;  // false: a screen that's off, still booting, or not wired
    uint32_t audio_length_ms = 6840;  // LENGTH_MS in its replies to AUD
    // The reply's STATUS[,VALUE...] to a command body, e.g. "ERR,NOFILE". Unset: OK (OK,audio_length_ms to AUD)
    std::function<std::string(const std::string& body)> status;
    std::vector<std::string> received;  // the body of each command addressed to it, retries included
};
inline SmartScreen smart_screens[screens::SCREEN_COUNT];

}  // namespace fake

// A frame: direction ('>' from the MCU, '<' from a screen), then the fields, then "*CK" (without the "\n")
inline std::string screen_frame(char direction, const std::string& fields) {
    uint8_t checksum = 0;
    for (char c : fields) {
        checksum ^= static_cast<uint8_t>(c);
    }
    char suffix[8];
    snprintf(suffix, sizeof(suffix), "*%02X", checksum);
    return direction + fields + suffix;
}

// Queue bytes on the bus for the firmware to read
inline void screen_bus_receive(const std::string& bytes) {
    fake::screen_bus.rx.insert(fake::screen_bus.rx.end(), bytes.begin(), bytes.end());
}

// The smart screens' side of a line the firmware wrote: ignored unless it's a well-formed command for a screen with a
// good checksum, otherwise recorded and (if that screen is answering) replied to
inline void smart_screens_receive(const std::string& line) {
    const size_t star = line.rfind('*');
    if (line.empty() || line[0] != '>' || star == std::string::npos) {
        return;
    }
    const std::string fields = line.substr(1, star - 1);
    if (screen_frame('>', fields) != line) {
        return;  // bad checksum
    }
    const size_t address_end = fields.find(',');
    const size_t seq_end = fields.find(',', address_end + 1);
    if (address_end == std::string::npos || seq_end == std::string::npos) {
        return;
    }
    const int address = atoi(fields.substr(0, address_end).c_str());
    if (address < 1 || address > screens::SCREEN_COUNT) {
        return;
    }
    const std::string seq = fields.substr(address_end + 1, seq_end - address_end - 1);
    const std::string body = fields.substr(seq_end + 1);

    fake::SmartScreen& screen = fake::smart_screens[address - 1];
    screen.received.push_back(body);
    if (!screen.answering) {
        return;
    }
    std::string status = "OK";
    if (screen.status) {
        status = screen.status(body);
    } else if (body.rfind("AUD,", 0) == 0) {
        status = "OK," + std::to_string(screen.audio_length_ms);
    }
    screen_bus_receive(screen_frame('<', std::to_string(address) + "," + seq + "," + status) + "\n");
}

inline void connect_smart_screens() {
    fake::screen_bus.responder = smart_screens_receive;
}

inline void reset_screens() {
    screens::_queue_head = 0;
    screens::_queue_count = 0;
    screens::_in_flight = false;
    screens::_seq = 0;
    screens::_attempts = 0;
    screens::_sent_ms = 0;
    screens::_rx_length = 0;
    screens::_rx_overflow = false;
    screens::_last_error = ErrorCode::NORMAL_OPERATION;
    for (int index = 0; index < screens::SCREEN_COUNT; index++) {
        screens::_in_use[index] = true;
        screens::_screen_answered[index] = false;
        screens::_audio_replies[index] = screens::AudioReply();
        fake::smart_screens[index] = fake::SmartScreen();
    }
}

// Run the screens' link for ms milliseconds of fake time, calling screens::update() every millisecond like the main
// loop does
inline void run_screens_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        fake::now_ms++;
        screens::update();
    }
}

// screens::init(), which is blocking: the fake clock moves on a millisecond with each millis() call meanwhile
inline ErrorCode init_screens() {
    fake::ms_per_millis_call = 1;
    const ErrorCode error = screens::init();
    fake::ms_per_millis_call = 0;
    return error;
}

// Every line written to the bus addressed to a screen (1 or 2), in order
inline std::vector<std::string> lines_to(int address) {
    std::vector<std::string> lines;
    const std::string prefix = ">" + std::to_string(address) + ",";
    for (const std::string& line : fake::screen_bus.lines) {
        if (line.rfind(prefix, 0) == 0) {
            lines.push_back(line);
        }
    }
    return lines;
}
