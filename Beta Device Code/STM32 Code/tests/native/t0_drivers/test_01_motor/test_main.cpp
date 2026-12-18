// test_01_motor
// Tier 0 (the module on the fake hardware): motor.cpp, the moteus over CAN-FD, on the fake moteus library. Ported from
// the Pi's test_moteus_thread.py and the motor tests in test_actuation.py; the command loop is motor::update() here,
// run on the fake clock by run_motor_ms()
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include "with_motor.h"

using motor::BLDC_ROTATIONS_PER_M;
using motor::COMMAND_PERIOD_MS;
using motor::MotorState;
using motor::TORQUE_LIMIT_NM;

namespace {

constexpr float ABS_ZERO = 3.0f;  // rotations, a startup position for set_target()
constexpr float ZERO = ABS_ZERO + 0.05f * BLDC_ROTATIONS_PER_M;  // rotations, zeroed 5 cm down the ball screw
constexpr float RETRACT_RPS = motor::RETRACT_VELOCITY_MPS * (BLDC_ROTATIONS_PER_M < 0 ? -BLDC_ROTATIONS_PER_M : BLDC_ROTATIONS_PER_M);

// The latest position command, failing the test if there's none
const fake::MoteusCommand& last_command() {
    const fake::MoteusCommand* command = fake::last_position_command();
    TEST_ASSERT_NOT_NULL_MESSAGE(command, "no position command sent");
    return *command;
}

size_t count_stops() {
    size_t stops = 0;
    for (const fake::MoteusCommand& command : fake::moteus.commands) {
        stops += command.stop ? 1 : 0;
    }
    return stops;
}

}  // namespace

void setUp() {
    reset_fakes();
    reset_motor();
}

void tearDown() {}

// --- Constants ---

void test_timing_constants_fit_the_watchdog_and_lost_frame_gaps() {
    // Commands well inside the moteus's ~100 ms watchdog, even with a lost frame or two
    TEST_ASSERT_TRUE(3 * COMMAND_PERIOD_MS < 100);
    // A lost frame or a stop's round trip is tolerated
    TEST_ASSERT_TRUE(motor::MOTOR_RESPONSE_TOLERANCE_MS >= 5 * COMMAND_PERIOD_MS);
    // The history covers more than the 50 ms main loop tick between get_states_since() calls
    TEST_ASSERT_TRUE(motor::STATE_HISTORY_LENGTH * COMMAND_PERIOD_MS > 2 * 50);
}

void test_torque_limit_is_the_ideal_ball_screw_conversion() {
    const float expected_nm_per_n = motor::BALL_SCREW_LEAD_M / (2.0f * float(PI) * fabsf(motor::BLDC_GEAR_RATIO));
    TEST_ASSERT_EQUAL_FLOAT(expected_nm_per_n, motor::MOTOR_TORQUE_NM_PER_N);  // relative: any lead
    TEST_ASSERT_EQUAL_FLOAT(motor::MAX_PLUNGER_FORCE_N * expected_nm_per_n, TORQUE_LIMIT_NM);
}

// The retract speed is a multiple of the zeroing speed (motor.h): retracting is the faster of the two
void test_retract_is_faster_than_the_zeroing_descent() {
    TEST_ASSERT_TRUE(motor::ZEROING_DESCENT_VELOCITY_MPS > 0.0f);
    TEST_ASSERT_TRUE(motor::RETRACT_VELOCITY_MPS > motor::ZEROING_DESCENT_VELOCITY_MPS);
}

// --- init() ---

void test_init_starts_fdcan_at_the_bit_timing() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::init());

    // Transceiver out of standby
    TEST_ASSERT_EQUAL(OUTPUT, fake::pin_modes[CAN_STANDBY_PIN]);
    TEST_ASSERT_EQUAL(LOW, fake::pin_levels[CAN_STANDBY_PIN]);
    // PD0/PD1 as FDCAN1
    TEST_ASSERT_TRUE(fake::fdcan.gpio_initialized);
    TEST_ASSERT_EQUAL_UINT32(GPIO_PIN_0 | GPIO_PIN_1, fake::fdcan.gpio.Pin);
    TEST_ASSERT_EQUAL_UINT32(GPIO_AF9_FDCAN1, fake::fdcan.gpio.Alternate);

    // 1 Mbps nominal and 5 Mbps data from the 170 MHz FDCAN clock
    const FDCAN_InitTypeDef& init = fake::fdcan.init;
    const uint32_t nominal_tq = 1 + init.NominalTimeSeg1 + init.NominalTimeSeg2;
    const uint32_t data_tq = 1 + init.DataTimeSeg1 + init.DataTimeSeg2;
    TEST_ASSERT_EQUAL_UINT32(1000000, 170000000 / (init.NominalPrescaler * nominal_tq));
    TEST_ASSERT_EQUAL_UINT32(5000000, 170000000 / (init.DataPrescaler * data_tq));
    TEST_ASSERT_EQUAL_UINT32(FDCAN_FRAME_FD_BRS, init.FrameFormat);
    // Transmitter delay compensation at the data phase's sample point
    TEST_ASSERT_TRUE(fake::fdcan.tdc_enabled);
    TEST_ASSERT_EQUAL_UINT32(init.DataPrescaler * init.DataTimeSeg1, fake::fdcan.tdc_offset);
    TEST_ASSERT_TRUE(fake::fdcan.started);
}

void test_init_fails_when_fdcan_does_not_start() {
    HAL_StatusTypeDef fake::Fdcan::*steps[] = {&fake::Fdcan::init_status, &fake::Fdcan::filter_status,
                                               &fake::Fdcan::tdc_config_status, &fake::Fdcan::tdc_enable_status,
                                               &fake::Fdcan::start_status};
    for (HAL_StatusTypeDef fake::Fdcan::*step : steps) {
        reset_fakes();
        reset_motor();
        fake::fdcan.*step = HAL_ERROR;
        TEST_ASSERT_ERROR(ErrorCode::ERROR_CAN_INIT_FAILED, motor::init());
        // Nothing goes out on a bus that didn't start
        run_motor_ms(5 * COMMAND_PERIOD_MS);
        TEST_ASSERT_EQUAL(0, fake::moteus.commands.size());
    }
}

void test_init_sends_startup_stop_and_waits_for_its_reply() {
    fake::moteus.voltage = 23.5f;
    fake::moteus.mode = 11;  // left in position timeout by a previous run
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::init());

    TEST_ASSERT_EQUAL(motor::CONTROLLER_ID, fake::moteus_option_id);
    TEST_ASSERT_TRUE(fake::moteus_option_q_current == mm::kFloat);  // q current is asked for
    TEST_ASSERT_EQUAL(1, fake::moteus.blocking_stop_count);
    // The reply is in straight away
    TEST_ASSERT_FALSE(motor::get_state().stale);
    TEST_ASSERT_EQUAL_FLOAT(23.5f, motor::get_state().voltage);
    TEST_ASSERT_EQUAL(0, motor::get_state().mode);  // the stop cleared the position timeout
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::get_last_error());
}

void test_init_carries_on_when_startup_stop_gets_no_reply() {
    fake::moteus.replying = false;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::init());

    TEST_ASSERT_EQUAL(motor::STOP_ATTEMPTS, fake::moteus.blocking_stop_count);
    TEST_ASSERT_EQUAL(motor::STOP_ATTEMPTS - 1, count_logs("WARNING", "startup stop attempt"));
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "startup stop attempt"));
    // Reported once the state machine checks
    TEST_ASSERT_TRUE(motor::get_state().stale);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NO_REPLY, motor::get_last_error());
}

void test_update_does_nothing_before_init() {
    run_motor_ms(10 * COMMAND_PERIOD_MS);
    TEST_ASSERT_EQUAL(0, fake::moteus.commands.size());
}

// --- The command loop ---

void test_target_is_passed_straight_through_and_resent_every_cycle() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::init());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      motor::set_target(ControlMode::PAUSE_RETRACT, ZERO, ABS_ZERO));
    const size_t stops = fake::moteus.commands.size();  // the startup stop
    run_motor_ms(10 * COMMAND_PERIOD_MS);

    // One command per cycle, every one the same target
    TEST_ASSERT_EQUAL(stops + 10, fake::moteus.commands.size());
    for (size_t i = stops; i < fake::moteus.commands.size(); i++) {
        const fake::MoteusCommand& command = fake::moteus.commands[i];
        TEST_ASSERT_FALSE(command.stop);
        TEST_ASSERT_EQUAL_UINT32((i - stops + 1) * COMMAND_PERIOD_MS, command.sent_ms);
        TEST_ASSERT_EQUAL_FLOAT(ZERO, float(command.command.position));
        TEST_ASSERT_EQUAL_FLOAT(RETRACT_RPS, float(command.command.velocity_limit));
    }
}

void test_set_target_command_contents_per_mode() {
    init_motor_following();

    // ZEROING: the descent, velocity only, force capped
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      motor::set_target(ControlMode::ZEROING, ZERO, ABS_ZERO, 0.0f, NAN, NAN, 0.02f, 50.0f));
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_FLOAT_IS_NAN(float(last_command().command.position));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 0.02f * BLDC_ROTATIONS_PER_M, float(last_command().command.velocity));
    TEST_ASSERT_FLOAT_IS_NAN(float(last_command().command.velocity_limit));
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 50.0f * motor::MOTOR_TORQUE_NM_PER_N, float(last_command().command.maximum_torque));
    TEST_ASSERT_TRUE(last_command().format.accel_limit == mm::kIgnore);

    // COMPRESSIONS: the stroke's extreme, with speed and accel caps
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      motor::set_target(ControlMode::COMPRESSIONS, ZERO, ABS_ZERO, 0.04f, 0.3f, 2.0f));
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, ZERO + 0.04f * BLDC_ROTATIONS_PER_M, float(last_command().command.position));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, float(last_command().command.velocity));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.3f * fabsf(BLDC_ROTATIONS_PER_M), float(last_command().command.velocity_limit));
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 2.0f * fabsf(BLDC_ROTATIONS_PER_M), float(last_command().command.accel_limit));
    TEST_ASSERT_TRUE(last_command().format.accel_limit == mm::kFloat);
    TEST_ASSERT_EQUAL_FLOAT(TORQUE_LIMIT_NM, float(last_command().command.maximum_torque));

    // HOLD_POSITION: no position, no speed
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::set_target(ControlMode::HOLD_POSITION, ZERO, ABS_ZERO));
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_FLOAT_IS_NAN(float(last_command().command.position));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, float(last_command().command.velocity));
    TEST_ASSERT_TRUE(last_command().format.accel_limit == mm::kIgnore);

    // PAUSE_RETRACT: back to the zeroed position
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::set_target(ControlMode::PAUSE_RETRACT, ZERO, ABS_ZERO));
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_EQUAL_FLOAT(ZERO, float(last_command().command.position));
    TEST_ASSERT_FLOAT_IS_NAN(float(last_command().command.velocity));
    TEST_ASSERT_EQUAL_FLOAT(RETRACT_RPS, float(last_command().command.velocity_limit));

    // ABORT_RETRACT: back to the top of the ball screw
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::set_target(ControlMode::ABORT_RETRACT, ZERO, ABS_ZERO));
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_EQUAL_FLOAT(ABS_ZERO, float(last_command().command.position));
    TEST_ASSERT_FLOAT_IS_NAN(float(last_command().command.velocity));
    TEST_ASSERT_EQUAL_FLOAT(RETRACT_RPS, float(last_command().command.velocity_limit));

    // Every command: gains untouched, the values it sets sent as floats
    const fake::MoteusCommand& command = last_command();
    TEST_ASSERT_EQUAL_FLOAT(1.0f, float(command.command.kp_scale));
    TEST_ASSERT_EQUAL_FLOAT(1.0f, float(command.command.kd_scale));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, float(command.command.feedforward_torque));
    TEST_ASSERT_TRUE(command.format.maximum_torque == mm::kFloat);
    TEST_ASSERT_TRUE(command.format.velocity_limit == mm::kFloat);
    TEST_ASSERT_TRUE(command.format.kp_scale == mm::kFloat);
    TEST_ASSERT_TRUE(command.format.feedforward_torque == mm::kFloat);
}

void test_no_mode_commands_more_than_the_plunger_force_limit() {
    init_motor_following();
    for (const ControlMode mode : {ControlMode::ZEROING, ControlMode::COMPRESSIONS,
                                   ControlMode::HOLD_POSITION, ControlMode::PAUSE_RETRACT, ControlMode::ABORT_RETRACT}) {
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                          motor::set_target(mode, ZERO, ABS_ZERO, 0.02f, 0.3f, 2.0f, 0.02f, motor::MAX_PLUNGER_FORCE_N));
        run_motor_ms(COMMAND_PERIOD_MS);
        TEST_ASSERT_TRUE(last_command().command.maximum_torque <= TORQUE_LIMIT_NM * 1.000001);
    }
}

void test_set_target_rejects_positions_outside_ball_screw_travel() {
    init_motor_following();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::set_target(ControlMode::PAUSE_RETRACT, ZERO, ABS_ZERO));

    // Past the bottom of the ball screw
    const float too_deep_m = motor::BALL_SCREW_TRAVEL_M - 0.05f + 0.001f;
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_BAD_TARGET,
                      motor::set_target(ControlMode::COMPRESSIONS, ZERO, ABS_ZERO, too_deep_m, 0.3f, 2.0f));
    // Above the top
    const float above_top = ABS_ZERO - 0.001f * BLDC_ROTATIONS_PER_M;
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_BAD_TARGET, motor::set_target(ControlMode::PAUSE_RETRACT, above_top, ABS_ZERO));

    // The previous target stays
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_EQUAL_FLOAT(ZERO, float(last_command().command.position));
    TEST_ASSERT_EQUAL(2, count_logs("ERROR", "out of travel"));

    // Modes without a position target (NaN) skip the check, like the Pi's: the zeroed position doesn't matter to them
    const float far_off = ABS_ZERO + 1000.0f;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::set_target(ControlMode::HOLD_POSITION, far_off, ABS_ZERO));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      motor::set_target(ControlMode::ZEROING, far_off, ABS_ZERO, 0.0f, NAN, NAN, 0.02f, 50.0f));

    // Either end itself is in travel
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::set_target(ControlMode::ABORT_RETRACT, ZERO, ABS_ZERO));
    const float bottom = ABS_ZERO + (motor::BALL_SCREW_TRAVEL_M - 1e-5f) * BLDC_ROTATIONS_PER_M;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::set_target(ControlMode::PAUSE_RETRACT, bottom, ABS_ZERO));
}

void test_invalid_control_mode_is_rejected_not_raised() {
    init_motor_following();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::set_target(ControlMode::ABORT_RETRACT, ZERO, ABS_ZERO));
    TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, motor::set_target(static_cast<ControlMode>(99), ZERO, ABS_ZERO));
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_EQUAL_FLOAT(ABS_ZERO, float(last_command().command.position));
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Invalid control mode: 99"));
}

void test_descent_target_needs_a_positive_speed_and_a_force_cap_in_range() {
    init_motor_following();
    for (const float speed : {0.0f, -0.02f, float(NAN)}) {
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR,
                          motor::set_target(ControlMode::ZEROING, ZERO, ABS_ZERO, 0.0f, NAN, NAN, speed, 50.0f));
    }
    for (const float force : {0.0f, -1.0f, motor::MAX_PLUNGER_FORCE_N + 1.0f, float(NAN)}) {
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR,
                          motor::set_target(ControlMode::ZEROING, ZERO, ABS_ZERO, 0.0f, NAN, NAN, 0.02f, force));
    }
    // The cap scales the torque, up to the plunger's limit
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      motor::set_target(ControlMode::ZEROING, ZERO, ABS_ZERO, 0.0f, NAN, NAN, 0.02f, 25.0f));
    run_motor_ms(COMMAND_PERIOD_MS);
    const double quarter_torque = last_command().command.maximum_torque;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      motor::set_target(ControlMode::ZEROING, ZERO, ABS_ZERO, 0.0f, NAN, NAN, 0.02f, 100.0f));
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 4.0f * float(quarter_torque), float(last_command().command.maximum_torque));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      motor::set_target(ControlMode::ZEROING, ZERO, ABS_ZERO, 0.0f, NAN, NAN, 0.02f,
                                        motor::MAX_PLUNGER_FORCE_N));
}

void test_compressions_target_needs_both_caps() {
    init_motor_following();
    const float caps[][2] = {{NAN, 2.0f}, {0.3f, NAN}, {0.0f, 2.0f}, {0.3f, 0.0f}, {-0.3f, 2.0f}, {0.3f, -2.0f}};
    for (const auto& cap : caps) {
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR,
                          motor::set_target(ControlMode::COMPRESSIONS, ZERO, ABS_ZERO, 0.02f, cap[0], cap[1]));
    }
    TEST_ASSERT_EQUAL(6, count_logs("ERROR", "Compressions need positive velocity and accel limits"));
}

void test_gear_ratio_sign_sets_the_motor_direction() {
    init_motor_following();
    const float sign = BLDC_ROTATIONS_PER_M < 0.0f ? -1.0f : 1.0f;

    // Descending (plunger down, positive meters) turns the motor the gear ratio's way
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      motor::set_target(ControlMode::ZEROING, ZERO, ABS_ZERO, 0.0f, NAN, NAN, 0.02f, 50.0f));
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_TRUE(sign * last_command().command.velocity > 0.0);

    // A compression's bottom is that way from the zeroed position, and the caps are magnitudes
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      motor::set_target(ControlMode::COMPRESSIONS, ZERO, ABS_ZERO, 0.04f, 0.3f, 2.0f));
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_TRUE(sign * (last_command().command.position - ZERO) > 0.0);
    TEST_ASSERT_TRUE(last_command().command.velocity_limit > 0.0);
    TEST_ASSERT_TRUE(last_command().command.accel_limit > 0.0);
}

// --- Stops ---

void test_position_timeout_mode_is_cleared_with_a_stop() {
    init_motor_following();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::set_target(ControlMode::ABORT_RETRACT, ZERO, ABS_ZERO));
    const size_t stops = count_stops();

    fake::moteus.mode = 11;  // the watchdog tripped
    run_motor_ms(3 * COMMAND_PERIOD_MS);
    TEST_ASSERT_EQUAL(stops + 1, count_stops());
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "position timeout mode"));

    // The next cycle's command takes over, and it's following again
    run_motor_ms(2 * COMMAND_PERIOD_MS);
    TEST_ASSERT_FALSE(fake::moteus.commands.back().stop);
    TEST_ASSERT_EQUAL(10, motor::get_state().mode);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::get_last_error());
}

void test_motor_stuck_in_position_timeout_is_a_motor_failure() {
    init_motor_following();
    fake::moteus.stop_clears_mode = false;
    fake::moteus.mode = 11;
    run_motor_ms(motor::MOTOR_RESPONSE_TOLERANCE_MS - 2 * COMMAND_PERIOD_MS);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::get_last_error());
    run_motor_ms(4 * COMMAND_PERIOD_MS);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NOT_ENABLED, motor::get_last_error());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "latest reply mode 11"));
}

void test_stop_sequence_retries_then_carries_on() {
    init_motor_following();
    fake::moteus.replying = false;
    const size_t stops = count_stops();
    motor::request_stop_sequence();
    run_motor_ms((motor::STOP_ATTEMPTS + 2) * COMMAND_PERIOD_MS);

    TEST_ASSERT_EQUAL(stops + motor::STOP_ATTEMPTS, count_stops());
    TEST_ASSERT_FALSE(fake::moteus.commands.back().stop);  // carried on with the target
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "reset stop failed after 5 attempts"));
}

void test_stop_sequence_stops_retrying_once_one_succeeds() {
    init_motor_following();
    fake::moteus.replying = false;
    const size_t stops = count_stops();
    motor::request_stop_sequence();
    run_motor_ms(2 * COMMAND_PERIOD_MS);  // two stops lost
    fake::moteus.replying = true;
    run_motor_ms(5 * COMMAND_PERIOD_MS);

    TEST_ASSERT_EQUAL(stops + 3, count_stops());
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Moteus reset stop sent"));
    TEST_ASSERT_FALSE(fake::moteus.commands.back().stop);
}

void test_request_stop_sequence_resets_target_then_stops_next_cycle() {
    init_motor_following();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      motor::set_target(ControlMode::COMPRESSIONS, ZERO, ABS_ZERO, 0.04f, 0.3f, 2.0f));
    run_motor_ms(COMMAND_PERIOD_MS);
    const size_t sent = fake::moteus.commands.size();

    motor::request_stop_sequence();
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_TRUE(fake::moteus.commands[sent].stop);

    // Then the startup target: no position, no speed
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_FLOAT_IS_NAN(float(last_command().command.position));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, float(last_command().command.velocity));
    TEST_ASSERT_TRUE(last_command().format.accel_limit == mm::kIgnore);
}

void test_request_during_a_reset_stop_gets_its_own_stop() {
    init_motor_following();
    fake::moteus.replying = false;
    const size_t stops = count_stops();
    motor::request_stop_sequence();
    run_motor_ms(3 * COMMAND_PERIOD_MS);
    motor::request_stop_sequence();  // a fresh set of attempts
    run_motor_ms((motor::STOP_ATTEMPTS + 2) * COMMAND_PERIOD_MS);
    TEST_ASSERT_EQUAL(stops + 3 + motor::STOP_ATTEMPTS, count_stops());
}

// --- Replies and motor failures ---

void test_state_is_stale_until_the_first_reply_then_mirrors_replies() {
    fake::moteus.replying = false;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::init());
    TEST_ASSERT_TRUE(motor::get_state().stale);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NO_REPLY, motor::get_last_error());

    fake::moteus.replying = true;
    fake::moteus.position = -1.5f;
    fake::moteus.velocity = 0.25f;
    fake::moteus.voltage = 22.0f;
    fake::moteus.q_current = -3.5f;
    run_motor_ms(COMMAND_PERIOD_MS + 1);

    const MotorState state = motor::get_state();
    TEST_ASSERT_FALSE(state.stale);
    TEST_ASSERT_EQUAL(10, state.mode);
    TEST_ASSERT_EQUAL_FLOAT(-1.5f, state.position);
    TEST_ASSERT_EQUAL_FLOAT(0.25f, state.velocity);
    TEST_ASSERT_EQUAL_FLOAT(22.0f, state.voltage);
    TEST_ASSERT_EQUAL_FLOAT(-3.5f, state.q_current);
    TEST_ASSERT_EQUAL_UINT32(COMMAND_PERIOD_MS + 1, state.timestamp_ms);
    TEST_ASSERT_EQUAL_FLOAT(-1.5f, motor::get_rotary_position());
    TEST_ASSERT_EQUAL_FLOAT(-3.5f, motor::get_motor_current());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::get_last_error());
}

void test_poll_skips_other_controllers_frames() {
    init_motor_following();
    run_motor_ms(1);  // the last reply in
    const MotorState before = motor::get_state();
    fake::moteus.replying = false;  // nothing of ours comes back
    fake::moteus.foreign_frames = 3;
    run_motor_ms(1);
    TEST_ASSERT_EQUAL(0, fake::moteus.foreign_frames);
    TEST_ASSERT_EQUAL_UINT32(before.timestamp_ms, motor::get_state().timestamp_ms);
}

void test_update_reads_no_more_than_the_rx_fifos_3_frames_a_call() {
    // The G431's FDCAN RX FIFO 0 holds 3 frames: a busy bus can't hold update() past them
    init_motor_following();
    run_motor_ms(1);
    fake::moteus.replying = false;
    fake::moteus.foreign_frames = 5;
    fake::now_ms++;
    motor::update();
    TEST_ASSERT_EQUAL(2, fake::moteus.foreign_frames);
    motor::update();
    TEST_ASSERT_EQUAL(0, fake::moteus.foreign_frames);
}

void test_lost_reply_is_tolerated_and_the_next_command_still_goes() {
    init_motor_following();
    run_motor_ms(1);  // the last reply in
    fake::moteus.replying = false;
    run_motor_ms(COMMAND_PERIOD_MS);  // one command lost
    fake::moteus.replying = true;
    const size_t sent = fake::moteus.commands.size();
    run_motor_ms(COMMAND_PERIOD_MS + 1);

    TEST_ASSERT_EQUAL(sent + 1, fake::moteus.commands.size());
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "no reply within"));
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "no reply within"));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::get_last_error());
}

void test_lost_replies_are_a_motor_failure_only_after_the_tolerance() {
    init_motor_following();
    run_motor_ms(1);
    const uint32_t last_following_ms = motor::get_state().timestamp_ms;
    fake::moteus.replying = false;

    // Within the tolerance: warnings only
    while (fake::now_ms < last_following_ms + motor::MOTOR_RESPONSE_TOLERANCE_MS) {
        run_motor_ms(1);
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::get_last_error());
    }
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "no reply within"));

    // Past it, a failure, and the cycle that finds it logs an error once
    run_motor_ms(1);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NO_REPLY, motor::get_last_error());
    run_motor_ms(COMMAND_PERIOD_MS);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "no reply within"));
    TEST_ASSERT_TRUE(count_logs("ERROR", "not following commands") >= 1);
}

void test_fault_is_reported_straight_away() {
    init_motor_following();
    fake::moteus.mode = 1;
    fake::moteus.fault = 33;
    run_motor_ms(COMMAND_PERIOD_MS + 1);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAULT_OTHER, motor::get_last_error());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Moteus faulted: fault code 33"));
}

void test_replying_but_not_following_is_a_motor_failure_after_tolerance() {
    init_motor_following();
    run_motor_ms(1);
    const uint32_t last_following_ms = motor::get_state().timestamp_ms;
    fake::moteus.mode = 7;  // some mode other than position, kept until a stop
    run_motor_ms(motor::MOTOR_RESPONSE_TOLERANCE_MS - 1);
    TEST_ASSERT_EQUAL(7, motor::get_state().mode);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::get_last_error());

    fake::now_ms = last_following_ms + motor::MOTOR_RESPONSE_TOLERANCE_MS + 1;
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NOT_ENABLED, motor::get_last_error());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "latest reply mode 7"));
}

void test_first_reply_starts_the_response_tolerance() {
    fake::moteus.replying = false;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::init());
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NO_REPLY, motor::get_last_error());  // no reply yet
    run_motor_ms(1000);  // then its commands go unanswered
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NO_REPLY, motor::get_last_error());

    // Its first replies aren't in position mode: it gets the tolerance from the first one
    fake::moteus.replying = true;
    fake::moteus.mode = 7;
    run_motor_ms(COMMAND_PERIOD_MS + 1);
    const uint32_t first_reply_ms = motor::get_state().timestamp_ms;
    run_motor_ms(first_reply_ms + motor::MOTOR_RESPONSE_TOLERANCE_MS - fake::now_ms);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::get_last_error());
    run_motor_ms(1);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NOT_ENABLED, motor::get_last_error());
}

// main.cpp's INIT_STARTUP: motor::init() (the startup stop, answered in stopped mode), then the screens', PMM's and
// IMUs' inits block for seconds with no motor::update(), then the first tick services the motor once and checks it
// before the reply to its first command is in. The tolerance runs from that first command, not from the stop's reply
void test_response_tolerance_starts_with_the_command_loop_not_init() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::init());
    TEST_ASSERT_EQUAL_INT(0, motor::get_state().mode);  // stopped
    fake::now_ms += 3000;  // the other inits
    fake::moteus.replying = false;
    motor::update();       // the first command goes out
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::get_last_error());

    // From then on it's the usual tolerance: a moteus that never follows fails once it's passed
    run_motor_ms(motor::MOTOR_RESPONSE_TOLERANCE_MS);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::get_last_error());
    run_motor_ms(1);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NO_REPLY, motor::get_last_error());
}

void test_status_check_does_not_log_but_get_last_error_logs_the_reason() {
    init_motor_following();
    fake::moteus.mode = 1;
    fake::moteus.fault = 5;
    run_motor_ms(COMMAND_PERIOD_MS + 1);
    fake::console.clear();

    char reason[160];
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAULT_OTHER, motor::_motor_status(reason, sizeof(reason)));
    TEST_ASSERT_EQUAL_STRING("Moteus faulted: fault code 5", reason);
    TEST_ASSERT_EQUAL_STRING("", fake::console.c_str());

    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAULT_OTHER, motor::get_last_error());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "fault code 5"));
}

void test_each_fault_code_has_its_error() {
    const struct {
        int fault;
        ErrorCode error;
    } cases[] = {
        // The moteus firmware's fw/error.h
        {40, ErrorCode::ERROR_MOTOR_UNDERVOLTAGE}, {34, ErrorCode::ERROR_MOTOR_OVERVOLTAGE},
        {38, ErrorCode::ERROR_MOTOR_OVERTEMP},     {51, ErrorCode::ERROR_MOTOR_OVERTEMP},  // the FETs' junctions
        {52, ErrorCode::ERROR_MOTOR_OVERTEMP},     {33, ErrorCode::ERROR_MOTOR_FAULT_OTHER},  // the motor, then the driver
        {35, ErrorCode::ERROR_MOTOR_FAULT_OTHER},  {0, ErrorCode::ERROR_MOTOR_FAULT_OTHER},
        {-1, ErrorCode::ERROR_MOTOR_FAULT_OTHER},  {127, ErrorCode::ERROR_MOTOR_FAULT_OTHER},
    };
    for (const auto& test_case : cases) {
        setUp();
        init_motor_following();
        fake::moteus.mode = 1;
        fake::moteus.fault = test_case.fault;
        run_motor_ms(COMMAND_PERIOD_MS + 1);
        TEST_ASSERT_ERROR(test_case.error, motor::get_last_error());
        TEST_ASSERT_EQUAL(1, count_logs("ERROR", ("fault code " + std::to_string(test_case.fault)).c_str()));
    }
}

void test_a_held_up_main_loop_is_a_stall_not_a_motor_failure() {
    // Checked before update() has run again, as in a tick whose sensor reads took too long
    init_motor_following();
    run_motor_ms(1);
    fake::now_ms += motor::MOTOR_RESPONSE_TOLERANCE_MS + 50;
    TEST_ASSERT_ERROR(ErrorCode::ERROR_LOOP_STALLED, motor::get_last_error());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Main loop stalled"));

    // Once it runs again, the moteus follows again and it's forgotten
    run_motor_ms(5 * COMMAND_PERIOD_MS);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::get_last_error());
    fake::moteus.replying = false;
    run_motor_ms(motor::MOTOR_RESPONSE_TOLERANCE_MS + 1);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NO_REPLY, motor::get_last_error());
}

void test_a_stall_is_only_blamed_past_the_watchdog_and_when_it_made_the_difference() {
    const uint32_t watchdog_ms = motor::MOTOR_WATCHDOG_MS;
    const struct {
        uint32_t stall_ms;
        uint32_t silent_ms;  // the commands after it going unanswered this long
        ErrorCode error;
    } cases[] = {
        {watchdog_ms + 20, 100, ErrorCode::ERROR_LOOP_STALLED},
        // The moteus's watchdog wouldn't have tripped
        {watchdog_ms - 20, 130, ErrorCode::ERROR_MOTOR_NO_REPLY},
        // No reply for longer than the tolerance, even without the stall
        {watchdog_ms + 20, motor::MOTOR_RESPONSE_TOLERANCE_MS + 20, ErrorCode::ERROR_MOTOR_NO_REPLY},
    };
    for (const auto& test_case : cases) {
        setUp();
        init_motor_following();
        run_motor_ms(1);  // the last reply in
        fake::moteus.replying = false;
        fake::now_ms += test_case.stall_ms;
        run_motor_ms(test_case.silent_ms);
        TEST_ASSERT_ERROR(test_case.error, motor::get_last_error());
    }
}

void test_a_stall_before_the_latest_reply_isnt_blamed() {
    // The reply waiting since before the stall is read after it: what follows is the moteus's own silence
    init_motor_following();
    fake::now_ms += motor::MOTOR_WATCHDOG_MS + 50;
    fake::moteus.replying = false;
    motor::update();
    TEST_ASSERT_EQUAL_UINT32(fake::now_ms, motor::get_state().timestamp_ms);
    run_motor_ms(motor::MOTOR_RESPONSE_TOLERANCE_MS + 1);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NO_REPLY, motor::get_last_error());
}

// --- Reply history ---

void test_get_states_since_is_empty_when_nothing_is_newer() {
    MotorState states[motor::STATE_HISTORY_LENGTH];
    TEST_ASSERT_EQUAL(0, motor::get_states_since(0, states, motor::STATE_HISTORY_LENGTH));  // no replies yet
    init_motor_following();
    run_motor_ms(1);
    TEST_ASSERT_EQUAL(0, motor::get_states_since(motor::get_state().timestamp_ms, states, motor::STATE_HISTORY_LENGTH));
}

void test_get_states_since_returns_newer_replies_oldest_first() {
    init_motor_following();
    for (int i = 0; i < 5; i++) {
        fake::moteus.q_current = float(i);
        run_motor_ms(COMMAND_PERIOD_MS);
    }
    run_motor_ms(1);
    MotorState states[motor::STATE_HISTORY_LENGTH];
    const uint32_t since = 2 * COMMAND_PERIOD_MS + 1;  // the reply collected init_motor_following()'s last tick
    const size_t count = motor::get_states_since(since, states, motor::STATE_HISTORY_LENGTH);
    TEST_ASSERT_EQUAL(5, count);
    for (size_t i = 0; i < count; i++) {
        TEST_ASSERT_EQUAL_FLOAT(float(i), states[i].q_current);
        TEST_ASSERT_TRUE(states[i].timestamp_ms > since);
        if (i > 0) {
            TEST_ASSERT_TRUE(states[i].timestamp_ms > states[i - 1].timestamp_ms);
        }
    }
    // Capped at max_states, keeping the oldest
    TEST_ASSERT_EQUAL(2, motor::get_states_since(since, states, 2));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, states[0].q_current);
}

void test_get_states_since_without_a_buffer_copies_nothing() {
    init_motor_following();
    run_motor_ms(5 * COMMAND_PERIOD_MS);
    TEST_ASSERT_EQUAL(0, motor::get_states_since(0, nullptr, motor::STATE_HISTORY_LENGTH));
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "No buffer for the moteus replies"));
    TEST_ASSERT_EQUAL(0, motor::get_states_since(0, nullptr, 0));  // nothing asked for: fine
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "No buffer"));
}

void test_a_corrupted_reply_history_starts_over() {
    init_motor_following();
    run_motor_ms(5 * COMMAND_PERIOD_MS);
    for (size_t next : {motor::STATE_HISTORY_LENGTH, motor::STATE_HISTORY_LENGTH + 7}) {
        motor::_history_next = next;
        motor::_record_reply();
        TEST_ASSERT_EQUAL(1, motor::_history_next);
        TEST_ASSERT_EQUAL(1, motor::_history_count);
    }
    motor::_history_count = motor::STATE_HISTORY_LENGTH + 1;
    motor::_record_reply();
    TEST_ASSERT_EQUAL(1, motor::_history_count);
    TEST_ASSERT_EQUAL(3, count_logs("ERROR", "Moteus reply history corrupted"));
    MotorState states[motor::STATE_HISTORY_LENGTH];
    TEST_ASSERT_EQUAL(1, motor::get_states_since(0, states, motor::STATE_HISTORY_LENGTH));
}

void test_only_the_last_state_history_length_replies_are_kept() {
    init_motor_following();
    for (size_t i = 0; i < motor::STATE_HISTORY_LENGTH + 10; i++) {
        fake::moteus.q_current = float(i);
        run_motor_ms(COMMAND_PERIOD_MS);
    }
    run_motor_ms(1);
    MotorState states[motor::STATE_HISTORY_LENGTH + 10];
    const size_t count = motor::get_states_since(0, states, motor::STATE_HISTORY_LENGTH + 10);
    TEST_ASSERT_EQUAL(motor::STATE_HISTORY_LENGTH, count);
    TEST_ASSERT_EQUAL_FLOAT(float(motor::STATE_HISTORY_LENGTH + 9), states[count - 1].q_current);
}

void test_command_loop_keeps_every_recent_reply_for_slower_callers() {
    // A caller reading every 50 ms (slower than the 10 ms command cycle) still sees every reply, once
    init_motor_following();
    run_motor_ms(1);  // the last reply in
    uint32_t last_seen_ms = motor::get_state().timestamp_ms;
    std::vector<float> seen;
    for (int reply = 0; reply < 30; reply++) {
        fake::moteus.q_current = float(reply);
        run_motor_ms(COMMAND_PERIOD_MS);
        if (reply % 5 == 4) {
            MotorState states[motor::STATE_HISTORY_LENGTH];
            const size_t count = motor::get_states_since(last_seen_ms, states, motor::STATE_HISTORY_LENGTH);
            for (size_t i = 0; i < count; i++) {
                seen.push_back(states[i].q_current);
            }
            last_seen_ms = states[count - 1].timestamp_ms;
        }
    }
    // Each reply carries the current set before the command it answers, collected a cycle later
    TEST_ASSERT_EQUAL(30, seen.size());
    for (size_t i = 1; i < seen.size(); i++) {
        TEST_ASSERT_EQUAL_FLOAT(seen[i - 1] + 1.0f, seen[i]);
    }
}

void test_get_states_since_works_across_millis_wrapping() {
    fake::now_ms = 0xFFFFFFFFu - 25;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::init());
    const uint32_t before_wrap = fake::now_ms;
    run_motor_ms(4 * COMMAND_PERIOD_MS);  // wraps past 0
    MotorState states[motor::STATE_HISTORY_LENGTH];
    const size_t count = motor::get_states_since(before_wrap, states, motor::STATE_HISTORY_LENGTH);
    TEST_ASSERT_TRUE(count >= 3);
    TEST_ASSERT_TRUE(states[count - 1].timestamp_ms < 100);  // after the wrap
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::get_last_error());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_timing_constants_fit_the_watchdog_and_lost_frame_gaps);
    RUN_TEST(test_torque_limit_is_the_ideal_ball_screw_conversion);
    RUN_TEST(test_retract_is_faster_than_the_zeroing_descent);
    RUN_TEST(test_init_starts_fdcan_at_the_bit_timing);
    RUN_TEST(test_init_fails_when_fdcan_does_not_start);
    RUN_TEST(test_init_sends_startup_stop_and_waits_for_its_reply);
    RUN_TEST(test_init_carries_on_when_startup_stop_gets_no_reply);
    RUN_TEST(test_update_does_nothing_before_init);
    RUN_TEST(test_target_is_passed_straight_through_and_resent_every_cycle);
    RUN_TEST(test_set_target_command_contents_per_mode);
    RUN_TEST(test_no_mode_commands_more_than_the_plunger_force_limit);
    RUN_TEST(test_set_target_rejects_positions_outside_ball_screw_travel);
    RUN_TEST(test_invalid_control_mode_is_rejected_not_raised);
    RUN_TEST(test_descent_target_needs_a_positive_speed_and_a_force_cap_in_range);
    RUN_TEST(test_compressions_target_needs_both_caps);
    RUN_TEST(test_gear_ratio_sign_sets_the_motor_direction);
    RUN_TEST(test_position_timeout_mode_is_cleared_with_a_stop);
    RUN_TEST(test_motor_stuck_in_position_timeout_is_a_motor_failure);
    RUN_TEST(test_stop_sequence_retries_then_carries_on);
    RUN_TEST(test_stop_sequence_stops_retrying_once_one_succeeds);
    RUN_TEST(test_request_stop_sequence_resets_target_then_stops_next_cycle);
    RUN_TEST(test_request_during_a_reset_stop_gets_its_own_stop);
    RUN_TEST(test_state_is_stale_until_the_first_reply_then_mirrors_replies);
    RUN_TEST(test_poll_skips_other_controllers_frames);
    RUN_TEST(test_update_reads_no_more_than_the_rx_fifos_3_frames_a_call);
    RUN_TEST(test_lost_reply_is_tolerated_and_the_next_command_still_goes);
    RUN_TEST(test_lost_replies_are_a_motor_failure_only_after_the_tolerance);
    RUN_TEST(test_fault_is_reported_straight_away);
    RUN_TEST(test_replying_but_not_following_is_a_motor_failure_after_tolerance);
    RUN_TEST(test_first_reply_starts_the_response_tolerance);
    RUN_TEST(test_response_tolerance_starts_with_the_command_loop_not_init);
    RUN_TEST(test_status_check_does_not_log_but_get_last_error_logs_the_reason);
    RUN_TEST(test_each_fault_code_has_its_error);
    RUN_TEST(test_a_held_up_main_loop_is_a_stall_not_a_motor_failure);
    RUN_TEST(test_a_stall_is_only_blamed_past_the_watchdog_and_when_it_made_the_difference);
    RUN_TEST(test_a_stall_before_the_latest_reply_isnt_blamed);
    RUN_TEST(test_get_states_since_is_empty_when_nothing_is_newer);
    RUN_TEST(test_get_states_since_returns_newer_replies_oldest_first);
    RUN_TEST(test_get_states_since_without_a_buffer_copies_nothing);
    RUN_TEST(test_a_corrupted_reply_history_starts_over);
    RUN_TEST(test_only_the_last_state_history_length_replies_are_kept);
    RUN_TEST(test_command_loop_keeps_every_recent_reply_for_slower_callers);
    RUN_TEST(test_get_states_since_works_across_millis_wrapping);
    return UNITY_END();
}
