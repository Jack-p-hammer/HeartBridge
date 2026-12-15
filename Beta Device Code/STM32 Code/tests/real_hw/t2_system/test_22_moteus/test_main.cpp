// test_22_moteus
// Tier 2: the moteus-x1 over CAN-FD, through motor.cpp, the way the firmware runs it from power-up: motor::init()
// (CAN-FD and the startup stop), then motor::update() on every pass, sending the startup target (hold still, no
// position) every 10 ms. The motor is energized and holds where it is: nothing moves.
// - init: the startup stop gets a reply, with no fault, and the supply voltage the moteus measures
// - RUN_MS of the command loop: a reply to every command, all in position mode, no gaps, no fault, the motor still,
//   and no CAN errors (FDCAN1's error counters)
// - the moteus's watchdog: the command loop is stalled for STALL_MS, so the moteus drops into position timeout. Checks
//   that motor::get_last_error() reports it, and that motor.cpp's stop brings the moteus back once commands resume
//
// Needs: the moteus-x1 on the CAN-FD port, on CAN ID 1, powered, with the motor connected.
#include <Arduino.h>
#include <math.h>
#include <unity.h>

#include "bench.h"
#include "motor.h"

namespace {

// moteus modes, as motor.cpp
constexpr int MODE_POSITION = 10;
constexpr int MODE_POSITION_TIMEOUT = 11;

constexpr uint32_t RUN_MS = 5000;
constexpr uint32_t SETTLE_MS = 200;         // after init(), for the moteus to go from stopped to position mode
constexpr uint32_t STALL_MS = 300;          // past the moteus's ~0.1 s watchdog and motor.cpp's 200 ms tolerance
constexpr uint32_t RECOVERY_TIMEOUT_MS = 2000;

bool _started = false;
motor::MotorState _states[motor::STATE_HISTORY_LENGTH];

// Update the motor for duration_ms, handing each new reply to on_reply
template <typename OnReply>
void _run(uint32_t duration_ms, uint32_t& last_seen_ms, OnReply on_reply) {
    const uint32_t start_ms = millis();
    while (millis() - start_ms < duration_ms) {
        motor::update();
        const size_t count = motor::get_states_since(last_seen_ms, _states, motor::STATE_HISTORY_LENGTH);
        for (size_t i = 0; i < count; i++) {
            on_reply(_states[i]);
            last_seen_ms = _states[i].timestamp_ms;
        }
    }
}

}  // namespace


void test_init() {
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, motor::init(), "FDCAN1 didn't start");
    const motor::MotorState state = motor::get_state();
    TEST_ASSERT_FALSE_MESSAGE(state.stale, "no reply to the startup stop: is the moteus powered, on CAN ID 1, and is "
                                           "the CAN-FD port wired CANH to CANH?");
    bench::metric("supply_voltage_v", state.voltage, "V");
    bench::metric("startup_fault", state.fault, "code");
    _started = true;
}


void test_command_loop() {
    if (!_started) {
        TEST_IGNORE_MESSAGE("no moteus, see test_init");
    }
    uint32_t last_seen_ms = motor::get_state().timestamp_ms;
    _run(SETTLE_MS, last_seen_ms, [](const motor::MotorState&) {});

    int replies = 0;
    int not_position = 0;
    int faults = 0;
    uint32_t previous_ms = last_seen_ms;
    uint32_t max_gap_ms = 0;
    float min_position = INFINITY;
    float max_position = -INFINITY;
    float max_speed = 0.0f;
    float min_voltage = INFINITY;
    _run(RUN_MS, last_seen_ms, [&](const motor::MotorState& s) {
        replies++;
        if (s.mode != MODE_POSITION) {
            not_position++;
        }
        if (s.fault != 0) {
            faults++;
        }
        max_gap_ms = max(max_gap_ms, s.timestamp_ms - previous_ms);
        previous_ms = s.timestamp_ms;
        min_position = fminf(min_position, s.position);
        max_position = fmaxf(max_position, s.position);
        max_speed = fmaxf(max_speed, fabsf(s.velocity));
        min_voltage = fminf(min_voltage, s.voltage);
    });

    const uint32_t ecr = FDCAN1->ECR;
    bench::metric("reply_rate_hz", replies * 1000.0f / RUN_MS, "Hz");
    bench::metric("max_reply_gap_ms", max_gap_ms, "ms");
    bench::metric("not_position_mode_replies", not_position, "count");
    bench::metric("fault_replies", faults, "count");
    bench::metric("position_span_rot", replies ? max_position - min_position : -1.0f, "rot");
    bench::metric("max_speed_rps", max_speed, "rot/s");
    bench::metric("min_supply_voltage_v", replies ? min_voltage : 0.0f, "V");
    bench::metric("tx_error_count", (ecr & FDCAN_ECR_TEC) >> FDCAN_ECR_TEC_Pos, "count");
    bench::metric("rx_error_count", (ecr & FDCAN_ECR_REC) >> FDCAN_ECR_REC_Pos, "count");
    TEST_ASSERT_TRUE_MESSAGE(replies > 0, "no replies to the command loop");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, faults, "the moteus faulted (see the console log for the fault code)");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, not_position, "replies not in position mode");
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, motor::get_last_error(), "motor::get_last_error()");
}


void test_stall_trips_watchdog_and_recovers() {
    if (!_started) {
        TEST_IGNORE_MESSAGE("no moteus, see test_init");
    }
    // The main loop held up: no commands
    delay(STALL_MS);
    const ErrorCode stalled_error = motor::get_last_error();
    bench::metric("stall_reported", stalled_error == ErrorCode::ERROR_MOTOR_FAILURE ? 1 : 0, "bit");

    // Commands again: the moteus replies in position timeout, motor.cpp stops it, and it follows again
    uint32_t last_seen_ms = motor::get_state().timestamp_ms;
    const uint32_t resume_ms = millis();
    bool timeout_seen = false;
    uint32_t recovered_ms = 0;
    const uint32_t deadline_ms = resume_ms + RECOVERY_TIMEOUT_MS;
    while (recovered_ms == 0 && static_cast<int32_t>(deadline_ms - millis()) > 0) {
        _run(1, last_seen_ms, [&](const motor::MotorState& s) {
            if (s.mode == MODE_POSITION_TIMEOUT) {
                timeout_seen = true;
            } else if (timeout_seen && s.mode == MODE_POSITION && recovered_ms == 0) {
                recovered_ms = s.timestamp_ms;
            }
        });
    }
    _run(SETTLE_MS, last_seen_ms, [](const motor::MotorState&) {});  // past motor.cpp's 200 ms tolerance
    const ErrorCode recovered_error = motor::get_last_error();

    bench::metric("watchdog_tripped", timeout_seen ? 1 : 0, "bit");
    bench::metric("recovery_ms", recovered_ms ? recovered_ms - resume_ms : RECOVERY_TIMEOUT_MS, "ms");
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::ERROR_MOTOR_FAILURE, stalled_error,
                              "motor::get_last_error() didn't report the stalled command loop");
    TEST_ASSERT_TRUE_MESSAGE(timeout_seen, "the moteus never went into position timeout: is its watchdog "
                                           "(servo.default_timeout_s) off?");
    TEST_ASSERT_TRUE_MESSAGE(recovered_ms != 0, "the moteus didn't go back to position mode after motor.cpp's stop");
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, recovered_error, "motor::get_last_error() after recovery");
}


void setup() {
    bench::begin("test_22_moteus");
    UNITY_BEGIN();
    RUN_TEST(test_init);
    RUN_TEST(test_command_loop);
    RUN_TEST(test_stall_trips_watchdog_and_recovers);
    UNITY_END();
    bench::end();
}


void loop() {}
