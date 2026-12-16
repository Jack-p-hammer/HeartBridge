// with_actuation.h
// The real actuation.cpp, on the real sensing.cpp and motor.cpp, compiled into the test. reset_actuation() puts its
// file-local state back the way it is at power-up.
//
// actuation.cpp's calls to motor::set_target() go through motor::set_target_or_forced(), so a test can make them fail
// the way the Pi tests patched set_target(): the real one never refuses the targets zeroing(), abort_compressions() and
// retract_plunger() send
#pragma once

#include "with_sensing.h"
#include "actuation.h"

namespace motor {

inline std::optional<ErrorCode> forced_set_target_error;  // set: set_target() calls from actuation.cpp return it, unsent

template <typename... Args>
ErrorCode set_target_or_forced(Args... args) {
    if (forced_set_target_error) {
        return *forced_set_target_error;
    }
    return set_target(args...);
}

}  // namespace motor

#define set_target set_target_or_forced
#include "actuation.cpp"
#undef set_target

inline void reset_actuation() {
    actuation::zeroing_start_ms = 0;
    actuation::compression_start_ms = 0;
    actuation::retracting = false;
    motor::forced_set_target_error.reset();
}

// The fake plunger's travel down the ball screw from its startup position, in meters, for a motor position in rotations
inline float plunger_travel_m(float position) {
    return (position - sensing::get_rotary_absolute_zero_position()) / motor::BLDC_ROTATIONS_PER_M;
}

// Run the motor for ms with the fake plunger following its commands: a position target is reached at once, a velocity
// command moves it at that speed (only while the moteus is replying in position mode). Past chest_travel_m, the
// plunger presses on the chest and the q current jumps from free running to pressing. ripple_a adds the free-running
// ripple test_27_air_descent measured: that many amps 14 times per motor revolution, and a quarter amp 28 times
constexpr float FREE_RUNNING_A = 0.2f;
constexpr float PRESSING_A = 3.0f;

inline float free_running_a(float position, float ripple_a) {
    const double cycles = double(position) * sensing::CONTACT_RIPPLE_PER_REVOLUTION;
    return float(FREE_RUNNING_A + ripple_a * std::sin(2.0 * PI * cycles) +
                 (ripple_a > 0.0f ? 0.25 * std::sin(4.0 * PI * cycles + 1.0) : 0.0));
}

inline void run_plant_ms(uint32_t ms, float chest_travel_m = INFINITY, float ripple_a = 0.0f) {
    for (uint32_t i = 0; i < ms; i++) {
        fake::now_ms++;
        const fake::MoteusCommand* command = fake::last_position_command();
        if (command != nullptr && fake::moteus.replying && fake::moteus.mode == 10) {
            if (!std::isnan(command->command.position)) {
                fake::moteus.position = float(command->command.position);
            } else if (!std::isnan(command->command.velocity)) {
                fake::moteus.position += float(command->command.velocity) * 0.001f;
            }
        }
        fake::moteus.q_current = plunger_travel_m(fake::moteus.position) >= chest_travel_m
                                     ? PRESSING_A
                                     : free_running_a(fake::moteus.position, ripple_a);
        motor::update();
    }
}
