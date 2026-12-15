// MoteusStm32Fdcan.h
// Native test fake of the mjbots moteus Arduino library (Moteus.h and MoteusStm32Fdcan.h), with the same names and
// types motor.cpp uses. In place of a CAN bus and a moteus-x1, fake::moteus acts like the controller, the way the Pi
// tests' FakeMoteusController did:
// - Each command is recorded. A position command takes it from stopped (mode 0) into position mode (10); a stop
//   takes it back to 0. Any other mode a test sets (fault, position timeout) is kept until a stop
// - While replying, each command gets a reply (the controller's values when it got the command), read back by Poll()
//   on a later update()
#pragma once

#include <Arduino.h>

namespace mm {

enum class Resolution { kInt8, kInt16, kInt32, kFloat, kIgnore };
constexpr Resolution kInt8 = Resolution::kInt8;
constexpr Resolution kInt16 = Resolution::kInt16;
constexpr Resolution kInt32 = Resolution::kInt32;
constexpr Resolution kFloat = Resolution::kFloat;
constexpr Resolution kIgnore = Resolution::kIgnore;

enum class Mode : int8_t {
    kStopped = 0,
    kFault = 1,
    kPosition = 10,
    kPositionTimeout = 11,
};

struct Query {
    struct Format {
        Resolution mode = kInt8;
        Resolution position = kFloat;
        Resolution velocity = kFloat;
        Resolution torque = kFloat;
        Resolution q_current = kIgnore;
        Resolution voltage = kInt8;
        Resolution fault = kInt8;
    };

    struct Result {
        Mode mode = Mode::kStopped;
        double position = NAN;
        double velocity = NAN;
        double torque = NAN;
        double q_current = NAN;
        double voltage = NAN;
        int8_t fault = 0;
    };
};

struct PositionMode {
    struct Command {
        double position = 0.0;
        double velocity = 0.0;
        double feedforward_torque = 0.0;
        double kp_scale = 1.0;
        double kd_scale = 1.0;
        double maximum_torque = NAN;
        double stop_position = NAN;
        double watchdog_timeout = NAN;
        double velocity_limit = NAN;
        double accel_limit = NAN;
    };

    struct Format {
        Resolution position = kFloat;
        Resolution velocity = kFloat;
        Resolution feedforward_torque = kIgnore;
        Resolution kp_scale = kIgnore;
        Resolution kd_scale = kIgnore;
        Resolution maximum_torque = kIgnore;
        Resolution stop_position = kIgnore;
        Resolution watchdog_timeout = kIgnore;
        Resolution velocity_limit = kIgnore;
        Resolution accel_limit = kIgnore;
    };
};

}  // namespace mm

namespace fake {

// One command motor.cpp sent
struct MoteusCommand {
    bool stop = false;  // a stop (SetStop()/BeginStop()); the rest is only set for a position command
    mm::PositionMode::Command command;
    mm::PositionMode::Format format;
    uint32_t sent_ms = 0;
};

struct Moteus {
    // The controller
    bool replying = true;   // false: commands and replies are lost (the controller isn't there, or the bus is down)
    bool stop_clears_mode = true;  // false: a stop leaves the mode as it was, like a controller stuck in it
    int mode = 0;
    int fault = 0;
    float position = 0.0f;   // rotations
    float velocity = 0.0f;   // rotations per second
    float voltage = 24.0f;   // volts
    float q_current = 0.0f;  // amps
    int foreign_frames = 0;  // frames from other CAN IDs waiting on the bus, which Poll() reads and skips

    // What motor.cpp did
    std::vector<MoteusCommand> commands;  // every command sent, stops included
    std::deque<mm::Query::Result> replies;  // replies on the bus, not read yet
    int stop_count = 0;
    int blocking_stop_count = 0;  // SetStop(), init()'s startup stop
};
inline Moteus moteus;

// The Options motor.cpp's Moteus was built with. Set once, when motor.cpp's globals are built, so reset_fakes() leaves
// them. Constant-initialized, so they're set before any constructor runs
inline int moteus_option_id = -1;
inline mm::Resolution moteus_option_q_current = mm::kIgnore;  // Options::query_format.q_current

// The latest position command sent, nullptr if none
inline const MoteusCommand* last_position_command() {
    for (auto command = moteus.commands.rbegin(); command != moteus.commands.rend(); ++command) {
        if (!command->stop) {
            return &*command;
        }
    }
    return nullptr;
}

// The controller's reply to a command, as it stands now
inline mm::Query::Result moteus_reply() {
    mm::Query::Result reply;
    reply.mode = static_cast<mm::Mode>(moteus.mode);
    reply.fault = static_cast<int8_t>(moteus.fault);
    reply.position = moteus.position;
    reply.velocity = moteus.velocity;
    reply.voltage = moteus.voltage;
    reply.q_current = moteus.q_current;
    return reply;
}

}  // namespace fake

class MoteusStm32FdCan {
public:
    explicit MoteusStm32FdCan(FDCAN_HandleTypeDef* hfdcan) {
        (void)hfdcan;
    }

    bool available() {
        return fake::moteus.foreign_frames > 0 || !fake::moteus.replies.empty();
    }
};

class MoteusController {
public:
    using Query = mm::Query;
    using PositionMode = mm::PositionMode;

    static constexpr mm::Resolution kInt8 = mm::Resolution::kInt8;
    static constexpr mm::Resolution kInt16 = mm::Resolution::kInt16;
    static constexpr mm::Resolution kInt32 = mm::Resolution::kInt32;
    static constexpr mm::Resolution kFloat = mm::Resolution::kFloat;

    struct Options {
        int8_t id = 1;
        mm::Query::Format query_format;
        uint16_t min_rcv_wait_us = 2000;
        Options() {}
    };

    struct Result {
        uint32_t timestamp = 0;
        mm::Query::Result values;
    };

    MoteusController(MoteusStm32FdCan& can, const Options& options) {
        (void)can;
        fake::moteus_option_id = options.id;
        fake::moteus_option_q_current = options.query_format.q_current;
    }

    const Result& last_result() const {
        return _last_result;
    }

    // Blocking stop: true once its reply is in last_result()
    bool SetStop() {
        fake::moteus.blocking_stop_count++;
        _stop();
        if (!fake::moteus.replying) {
            return false;
        }
        fake::moteus.replies.pop_back();
        _last_result.values = fake::moteus_reply();
        return true;
    }

    void BeginStop() {
        _stop();
    }

    void BeginPosition(const PositionMode::Command& command, const PositionMode::Format* format = nullptr) {
        fake::MoteusCommand sent;
        sent.command = command;
        sent.format = format != nullptr ? *format : PositionMode::Format();
        sent.sent_ms = fake::now_ms;
        fake::moteus.commands.push_back(sent);
        if (!fake::moteus.replying) {
            return;
        }
        if (fake::moteus.mode == 0) {
            fake::moteus.mode = 10;
        }
        fake::moteus.replies.push_back(fake::moteus_reply());
    }

    // Read one frame. True if it was this controller's reply, now in last_result()
    bool Poll() {
        if (fake::moteus.foreign_frames > 0) {
            fake::moteus.foreign_frames--;
            return false;
        }
        if (fake::moteus.replies.empty()) {
            return false;
        }
        _last_result.values = fake::moteus.replies.front();
        _last_result.timestamp = micros();
        fake::moteus.replies.pop_front();
        return true;
    }

private:
    void _stop() {
        fake::MoteusCommand sent;
        sent.stop = true;
        sent.sent_ms = fake::now_ms;
        fake::moteus.commands.push_back(sent);
        fake::moteus.stop_count++;
        if (!fake::moteus.replying) {
            return;
        }
        if (fake::moteus.stop_clears_mode) {
            fake::moteus.mode = 0;
        }
        fake::moteus.replies.push_back(fake::moteus_reply());
    }

    Result _last_result;
};

using Moteus = MoteusController;
