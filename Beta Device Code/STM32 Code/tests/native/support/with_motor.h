// with_motor.h
// The real motor.cpp, compiled into the test so its file-local state (motor::_state, motor::_target, ...) can be set
// up and checked. reset_motor() puts it back the way it is at power-up, before motor::init()
#pragma once

#include "native_test.h"
#include "motor.cpp"

inline void reset_motor() {
    motor::_target = motor::MotorTarget();
    motor::_state = motor::MotorState();
    for (motor::MotorState& state : motor::_state_history) {
        state = motor::MotorState();
    }
    motor::_history_next = 0;
    motor::_history_count = 0;
    motor::_last_error = ErrorCode::ERROR_INIT_FAILURE;
    motor::_last_following_ms = 0;
    motor::_initialized = false;
    motor::_command_loop_started = false;
    motor::_last_send_ms = 0;
    motor::_awaiting_reply = false;
    motor::_stop_pending = false;
    motor::_stop_reason = "";
    motor::_stop_attempt = 0;
    motor::_stop_in_flight = false;
}

// Run the motor's command loop for ms milliseconds of fake time, calling motor::update() every millisecond like the
// main loop does
inline void run_motor_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        fake::now_ms++;
        motor::update();
    }
}

// motor::init() on a healthy controller, then one command cycle so the target is following
inline void init_motor_following() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::init());
    run_motor_ms(2 * motor::COMMAND_PERIOD_MS);
}
