// test_05_actuation
// Tier 1 (the module on the real tier 0 modules, over the fake hardware): actuation.cpp, zeroing, compressions, pause,
// abort and retraction, on the real sensing.cpp and motor.cpp over the fake moteus and IMUs. Ported from the Pi's
// test_actuation.py. Dropped with the hardware: the steppers and the carriage stage of zeroing, and the deprecated
// streamed compressions. The motor and set_target() tests are in test_01_motor
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include "with_actuation.h"

using actuation::ZeroingStage;
using motor::BALL_SCREW_TOP_CLEARANCE_M;
using motor::BALL_SCREW_TRAVEL_M;
using motor::BLDC_ROTATIONS_PER_M;
using motor::COMMAND_PERIOD_MS;

namespace {

// What a failing kneel check returns: an error while the checks are enforced, otherwise they only print
constexpr ErrorCode KNEEL = sensing::KNEEL_FAILURE_ENFORCED ? ErrorCode::ERROR_IMU_KNEEL_FAILURE
                                                            : ErrorCode::NORMAL_OPERATION;
constexpr float ABS_ZERO = 3.0f;  // rotations, the fake moteus's startup position, so it isn't 0
constexpr float DEPTH_M = actuation::COMPRESSION_DEPTH_CM / 100.0f;
const float RETRACT_RPS = motor::RETRACT_VELOCITY_MPS * fabsf(BLDC_ROTATIONS_PER_M);

uint32_t sec_to_ms(float sec) {
    return uint32_t(lroundf(sec * 1000.0f));
}

// The motor up through actuation, sensing up with the frame level, and zeroing started: what main.cpp does before its
// first zeroing() tick
void init_rig() {
    fake::moteus.position = ABS_ZERO;
    set_tilt(0.0f);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::init_motor());
    run_motor_ms(2 * COMMAND_PERIOD_MS);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_sensors());
    TEST_ASSERT_EQUAL_FLOAT(ABS_ZERO, sensing::get_rotary_absolute_zero_position());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::init_zeroing());
}

// The fake plunger travel_m down the ball screw, with a reply that says so
void plunger_at(float travel_m) {
    fake::moteus.position = ABS_ZERO + travel_m * BLDC_ROTATIONS_PER_M;
    run_motor_ms(COMMAND_PERIOD_MS + 1);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, fake::moteus.position, motor::get_rotary_position());
}

// One main loop tick of zeroing(): the motor runs for the tick, then zeroing()
ErrorCode zeroing_tick() {
    run_motor_ms(TICK_MS);
    return actuation::zeroing();
}

// zeroing() ticks until both IMUs' tilt baselines are taken, the plunger left where it is
void take_tilt_baseline_while_zeroing() {
    for (int tick = 0; tick < 200; tick++) {
        if (sensing::_imu_states[0].tilt_baseline && sensing::_imu_states[1].tilt_baseline) {
            return;
        }
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, zeroing_tick());
    }
    TEST_FAIL_MESSAGE("the tilt baseline was never taken");
}

// The plunger stopped where it is (ControlMode::HOLD_POSITION)
bool is_hold_target() {
    return std::isnan(motor::_target.position) && motor::_target.velocity == 0.0f;
}

// The plunger held at its descent start (ControlMode::ZEROING)
void assert_descent_start_target() {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, ABS_ZERO + BALL_SCREW_TOP_CLEARANCE_M * BLDC_ROTATIONS_PER_M, motor::_target.position);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, motor::_target.velocity);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, RETRACT_RPS, motor::_target.velocity_limit);
}

// Descending (ControlMode::ZEROING_DESCENT)
bool is_descent_target() {
    return std::isnan(motor::_target.position) && motor::_target.velocity != 0.0f;
}

// Zeroing in its DESCENT stage, chest contact detection started, the plunger at travel_m
void start_descent_at(float travel_m) {
    plunger_at(travel_m);
    actuation::_start_zeroing_stage(ZeroingStage::DESCENT);
    sensing::init_contact_detection();
}

// A chest contact current spike in the motor's reply history, sensing's baseline already taken
void spike_after_baseline() {
    sensing::_descent_start_ms = fake::now_ms - sec_to_ms(sensing::CONTACT_SETTLE_SEC + sensing::CONTACT_BASELINE_SEC);
    sensing::_contact_baseline_a = FREE_RUNNING_A;
    fake::moteus.q_current = PRESSING_A;
    run_motor_ms((sensing::CONTACT_SPIKE_SAMPLES + 1) * COMMAND_PERIOD_MS);
}

// Compressions set up: zeroed with the plunger zero_travel_m down the ball screw
void zero_at(float zero_travel_m) {
    init_rig();
    plunger_at(zero_travel_m);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::zero_position());
}

}  // namespace

void setUp() {
    reset_fakes();
    reset_motor();
    reset_sensing();
    reset_actuation();
}

void tearDown() {}

// --- init_motor(), check_motor() ---

void test_init_motor_starts_the_motor() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::init_motor());
    TEST_ASSERT_TRUE(motor::_initialized);
    TEST_ASSERT_EQUAL(1, fake::moteus.blocking_stop_count);  // the startup stop
}

void test_init_motor_failure_is_an_init_failure() {
    fake::fdcan.init_status = HAL_ERROR;
    TEST_ASSERT_ERROR(ErrorCode::ERROR_INIT_FAILURE, actuation::init_motor());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Motor controller initialization failed"));
}

void test_check_motor_passes_while_the_motor_follows() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::init_motor());
    run_motor_ms(2 * COMMAND_PERIOD_MS);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::check_motor());
}

void test_check_motor_reports_any_motor_error_as_a_motor_failure() {
    // No reply yet (motor::get_last_error() says ERROR_INIT_FAILURE)
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAILURE, actuation::check_motor());

    // A fault
    reset_fakes();
    reset_motor();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::init_motor());
    run_motor_ms(2 * COMMAND_PERIOD_MS);
    fake::moteus.mode = 1;
    fake::moteus.fault = 33;
    run_motor_ms(COMMAND_PERIOD_MS + 1);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAILURE, actuation::check_motor());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Motor check failed"));
}

// --- init_zeroing(), init_compressions() ---

void test_init_zeroing_starts_plunger_ready_and_starts_the_checks_over() {
    init_rig();
    take_tilt_baseline_while_zeroing();
    actuation::_start_zeroing_stage(ZeroingStage::DESCENT);
    sensing::init_contact_detection();
    sensing::_contact_baseline_a = 1.0f;  // an earlier descent got as far as its baseline
    run_motor_ms(500);

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::init_zeroing());

    TEST_ASSERT_TRUE(actuation::zeroing_stage == ZeroingStage::PLUNGER_READY);
    TEST_ASSERT_EQUAL_UINT32(fake::now_ms, actuation::zeroing_stage_start_ms);
    // Chest contact detection is off until the descent starts again
    TEST_ASSERT_FALSE(sensing::_descent_start_ms.has_value());
    TEST_ASSERT_FALSE(sensing::_contact_baseline_a.has_value());
    // The frame has just been placed on the patient: a new tilt baseline from here
    for (const sensing::ImuState& state : sensing::_imu_states) {
        TEST_ASSERT_FALSE(state.tilt_baseline.has_value());
        TEST_ASSERT_FALSE(state.tilt_baseline_start_ms.has_value());
    }
}

void test_init_compressions_returns_its_start_time() {
    fake::now_ms = 12345;
    const std::pair<ErrorCode, uint32_t> result = actuation::init_compressions();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, result.first);
    TEST_ASSERT_EQUAL_UINT32(12345, result.second);
    TEST_ASSERT_EQUAL_UINT32(12345, actuation::compression_start_ms);
}

// --- zeroing(): PLUNGER_READY ---

void test_zeroing_succeeds_when_sensors_healthy() {
    init_rig();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, zeroing_tick());
}

void test_zeroing_holds_the_plunger_at_its_descent_start_until_its_there() {
    init_rig();
    plunger_at(0.0f);  // at the top, where it starts

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::zeroing());
    TEST_ASSERT_TRUE(actuation::zeroing_stage == ZeroingStage::PLUNGER_READY);
    assert_descent_start_target();
    TEST_ASSERT_FALSE(sensing::_descent_start_ms.has_value());  // no chest contact detection yet
}

void test_zeroing_starts_the_descent_within_tolerance_of_its_start_from_either_side() {
    const float tolerance_m = actuation::ZEROING_PLUNGER_READY_TOLERANCE_M;
    const float inside[] = {-0.9f * tolerance_m, 0.0f, 0.9f * tolerance_m};
    for (float offset_m : inside) {
        setUp();
        init_rig();
        plunger_at(BALL_SCREW_TOP_CLEARANCE_M + offset_m);

        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::zeroing());
        TEST_ASSERT_TRUE(actuation::zeroing_stage == ZeroingStage::DESCENT);
        TEST_ASSERT_EQUAL_UINT32(fake::now_ms, actuation::zeroing_stage_start_ms);
        // The descent and the chest contact detection start together
        TEST_ASSERT_TRUE(sensing::_descent_start_ms.has_value());
        TEST_ASSERT_EQUAL_UINT32(fake::now_ms, *sensing::_descent_start_ms);
        TEST_ASSERT_TRUE(is_descent_target());
    }

    const float outside[] = {-1.1f * tolerance_m, 1.1f * tolerance_m};
    for (float offset_m : outside) {
        setUp();
        init_rig();
        plunger_at(BALL_SCREW_TOP_CLEARANCE_M + offset_m);

        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::zeroing());
        TEST_ASSERT_TRUE(actuation::zeroing_stage == ZeroingStage::PLUNGER_READY);
        assert_descent_start_target();
    }
}

// --- zeroing(): DESCENT ---

void test_zeroing_descent_commands_constant_velocity_with_force_cap() {
    init_rig();
    start_descent_at(BALL_SCREW_TOP_CLEARANCE_M);

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::zeroing());
    TEST_ASSERT_TRUE(std::isnan(motor::_target.position));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, actuation::ZEROING_DESCENT_VELOCITY_MPS * BLDC_ROTATIONS_PER_M,
                             motor::_target.velocity);
    TEST_ASSERT_TRUE(std::isnan(motor::_target.velocity_limit));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, actuation::ZEROING_DESCENT_MAX_FORCE_N * motor::MOTOR_TORQUE_NM_PER_N,
                             motor::_target.maximum_torque);

    // The command that goes out moves the plunger down the ball screw
    run_motor_ms(COMMAND_PERIOD_MS + 1);
    const double velocity_rps = fake::last_position_command()->command.velocity;
    TEST_ASSERT_TRUE(velocity_rps / BLDC_ROTATIONS_PER_M > 0.0);
}

void test_zeroing_descent_force_cap_is_well_under_plunger_limit() {
    TEST_ASSERT_TRUE(actuation::ZEROING_DESCENT_MAX_FORCE_N > 0.0f);
    TEST_ASSERT_TRUE(actuation::ZEROING_DESCENT_MAX_FORCE_N < 0.5f * motor::MAX_PLUNGER_FORCE_N);
}

void test_zeroing_descent_fails_and_holds_at_plunger_travel_limit() {
    init_rig();
    start_descent_at(actuation::ZEROING_PLUNGER_TRAVEL_LIMIT_M - 0.001f);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::zeroing());
    TEST_ASSERT_TRUE(is_descent_target());

    plunger_at(actuation::ZEROING_PLUNGER_TRAVEL_LIMIT_M + 1e-5f);  // at the limit, clear of float rounding
    TEST_ASSERT_ERROR(ErrorCode::ERROR_ZEROING_FAILURE, actuation::zeroing());
    TEST_ASSERT_TRUE(is_hold_target());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "travel limit"));
}

void test_zeroing_plunger_limits_come_from_ball_screw_and_compression_constants() {
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, BALL_SCREW_TRAVEL_M - DEPTH_M - actuation::ZEROING_COAST_MARGIN_M,
                             actuation::ZEROING_PLUNGER_TRAVEL_LIMIT_M);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f,
                             1.5f * (actuation::ZEROING_PLUNGER_TRAVEL_LIMIT_M - BALL_SCREW_TOP_CLEARANCE_M) /
                                 actuation::ZEROING_DESCENT_VELOCITY_MPS,
                             actuation::ZEROING_DESCENT_TIMEOUT_SEC);
    // A chest found right at the limit still leaves the compression target inside the ball screw travel
    TEST_ASSERT_TRUE(actuation::ZEROING_PLUNGER_TRAVEL_LIMIT_M + DEPTH_M <= BALL_SCREW_TRAVEL_M);
    // There's a descent at all (also a static_assert in actuation.cpp)
    TEST_ASSERT_TRUE(actuation::ZEROING_DESCENT_DISTANCE_M > 0.0f);
}

void test_zeroing_plunger_ready_timeout_matches_zeroing_hold_speed() {
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.5f * BALL_SCREW_TRAVEL_M / motor::RETRACT_VELOCITY_MPS,
                             actuation::ZEROING_PLUNGER_READY_TIMEOUT_SEC);
    // The ZEROING hold moves at RETRACT_VELOCITY_MPS
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::set_target(ControlMode::ZEROING, ABS_ZERO, ABS_ZERO));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, RETRACT_RPS, motor::_target.velocity_limit);
}

// --- zeroing(): chest contact ---

void test_zeroing_finishes_and_holds_plunger_on_chest_contact() {
    init_rig();
    start_descent_at(0.03f);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::zeroing());
    spike_after_baseline();

    TEST_ASSERT_ERROR(ErrorCode::ZEROING_FINISHED, actuation::zeroing());
    TEST_ASSERT_TRUE(is_hold_target());
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Plunger zeroed at 0.0300 m"));
}

void test_zeroing_finds_the_chest_by_motor_current_spike_end_to_end() {
    // The plunger follows its commands; the chest is 5 cm down the ball screw
    const float chest_m = 0.05f;
    init_rig();

    ErrorCode result = ErrorCode::NORMAL_OPERATION;
    uint32_t ticks = 0;
    for (; ticks < 1000 && result == ErrorCode::NORMAL_OPERATION; ticks++) {
        run_plant_ms(TICK_MS, chest_m);
        result = actuation::zeroing();
    }

    TEST_ASSERT_ERROR(ErrorCode::ZEROING_FINISHED, result);
    TEST_ASSERT_TRUE(is_hold_target());
    // Stopped within a few samples' descent of the chest: 0.02 m/s for a few 10 ms samples and a tick
    const float stopped_m = plunger_travel_m(motor::get_rotary_position());
    TEST_ASSERT_FLOAT_WITHIN(0.002f, chest_m + 0.001f, stopped_m);
    // Took about the descent from its start to the chest
    const float expected_sec = (chest_m - BALL_SCREW_TOP_CLEARANCE_M) / actuation::ZEROING_DESCENT_VELOCITY_MPS;
    TEST_ASSERT_FLOAT_WITHIN(0.2f, expected_sec, ticks * TICK_MS / 1000.0f);

    // Then main.cpp zeroes there and compresses from it
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::zero_position());
    actuation::init_compressions();
    run_plant_ms(TICK_MS, chest_m);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::compressions());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, stopped_m + DEPTH_M, plunger_travel_m(motor::_target.position));
}

void test_zeroing_restart_clears_earlier_contact() {
    init_rig();
    start_descent_at(0.03f);
    spike_after_baseline();
    TEST_ASSERT_TRUE(sensing::_chest_contact_detected());

    actuation::init_zeroing();
    plunger_at(0.0f);  // back at the top, so PLUNGER_READY carries on
    fake::moteus.q_current = PRESSING_A;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, zeroing_tick());
    TEST_ASSERT_TRUE(actuation::zeroing_stage == ZeroingStage::PLUNGER_READY);
}

// --- zeroing(): stopping ---

void test_zeroing_stages_each_time_out_on_their_own_timeout() {
    const ZeroingStage stages[] = {ZeroingStage::PLUNGER_READY, ZeroingStage::DESCENT};
    for (ZeroingStage stage : stages) {
        setUp();
        init_rig();
        if (stage == ZeroingStage::DESCENT) {
            start_descent_at(BALL_SCREW_TOP_CLEARANCE_M);
        } else {
            plunger_at(0.0f);  // far from the descent start, so PLUNGER_READY doesn't finish
            actuation::_start_zeroing_stage(stage);
        }
        const uint32_t timeout_ms = sec_to_ms(actuation::_zeroing_stage_timeout_sec(stage));

        run_motor_ms(timeout_ms - 2);
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::zeroing());
        TEST_ASSERT_TRUE(actuation::zeroing_stage == stage);

        run_motor_ms(4);
        TEST_ASSERT_ERROR(ErrorCode::ERROR_ZEROING_FAILURE, actuation::zeroing());
        TEST_ASSERT_EQUAL(1, count_logs("ERROR", "timed out"));
        if (stage == ZeroingStage::DESCENT) {
            TEST_ASSERT_TRUE(is_hold_target());
        } else {
            assert_descent_start_target();  // already held at its descent start
        }
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, actuation::ZEROING_PLUNGER_READY_TIMEOUT_SEC,
                             actuation::_zeroing_stage_timeout_sec(ZeroingStage::PLUNGER_READY));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, actuation::ZEROING_DESCENT_TIMEOUT_SEC,
                             actuation::_zeroing_stage_timeout_sec(ZeroingStage::DESCENT));
}

void test_zeroing_stage_change_restarts_stage_timeout() {
    init_rig();
    plunger_at(BALL_SCREW_TOP_CLEARANCE_M);
    // Most of PLUNGER_READY's timeout already used
    actuation::zeroing_stage_start_ms = fake::now_ms - (sec_to_ms(actuation::ZEROING_PLUNGER_READY_TIMEOUT_SEC) - 500);

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::zeroing());
    TEST_ASSERT_TRUE(actuation::zeroing_stage == ZeroingStage::DESCENT);
    TEST_ASSERT_EQUAL_UINT32(fake::now_ms, actuation::zeroing_stage_start_ms);

    // Past PLUNGER_READY's timeout, well inside DESCENT's
    run_motor_ms(1000);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::zeroing());
}

void test_zeroing_motor_error_stops_and_is_a_motor_failure() {
    const ZeroingStage stages[] = {ZeroingStage::PLUNGER_READY, ZeroingStage::DESCENT};
    for (ZeroingStage stage : stages) {
        setUp();
        init_rig();
        if (stage == ZeroingStage::DESCENT) {
            start_descent_at(BALL_SCREW_TOP_CLEARANCE_M);
        } else {
            plunger_at(0.0f);
        }
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::zeroing());

        fake::moteus.mode = 1;  // fault
        fake::moteus.fault = 33;
        run_motor_ms(COMMAND_PERIOD_MS + 1);
        TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAILURE, actuation::zeroing());
        TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Zeroing failed: motor error"));
        if (stage == ZeroingStage::DESCENT) {
            TEST_ASSERT_TRUE(is_hold_target());
        } else {
            assert_descent_start_target();
        }
    }
}

void test_zeroing_motor_command_failure_is_a_motor_failure() {
    const ZeroingStage stages[] = {ZeroingStage::PLUNGER_READY, ZeroingStage::DESCENT};
    for (ZeroingStage stage : stages) {
        setUp();
        init_rig();
        start_descent_at(BALL_SCREW_TOP_CLEARANCE_M);  // ready for, and well short of the limit in, DESCENT
        actuation::_start_zeroing_stage(stage);
        motor::forced_set_target_error = ErrorCode::ERROR_MOTOR_FAILURE;

        TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAILURE, actuation::zeroing());
        TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Zeroing failed on motor command"));
    }
}

void test_zeroing_sensor_failure_stops_each_stage() {
    const ZeroingStage stages[] = {ZeroingStage::PLUNGER_READY, ZeroingStage::DESCENT};
    for (ZeroingStage stage : stages) {
        setUp();
        init_rig();
        if (stage == ZeroingStage::DESCENT) {
            start_descent_at(BALL_SCREW_TOP_CLEARANCE_M);
        } else {
            plunger_at(0.0f);
        }
        fake::imus[1].accel_read_fails = true;

        TEST_ASSERT_ERROR(ErrorCode::ERROR_SENSOR_FAILURE, actuation::zeroing());
        if (stage == ZeroingStage::DESCENT) {
            TEST_ASSERT_TRUE(is_hold_target());
        } else {
            assert_descent_start_target();
        }
    }
}

void test_zeroing_passes_a_kneel_failure_through_and_stops_each_stage() {
    const ZeroingStage stages[] = {ZeroingStage::PLUNGER_READY, ZeroingStage::DESCENT};
    for (ZeroingStage stage : stages) {
        setUp();
        init_rig();
        plunger_at(0.0f);
        take_tilt_baseline_while_zeroing();
        if (stage == ZeroingStage::DESCENT) {
            start_descent_at(BALL_SCREW_TOP_CLEARANCE_M);
        }
        set_tilt(sensing::zeroing_limits.tilt_deg + 3.0f);

        TEST_ASSERT_ERROR(KNEEL, zeroing_tick());
        if (KNEEL != ErrorCode::NORMAL_OPERATION) {
            if (stage == ZeroingStage::DESCENT) {
                TEST_ASSERT_TRUE(is_hold_target());
            } else {
                assert_descent_start_target();
            }
        }
    }
}

// --- Compression waveform ---

void test_compression_constants_follow_aha_guidelines() {
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f * 2.54f, actuation::COMPRESSION_DEPTH_CM);
    TEST_ASSERT_TRUE(actuation::COMPRESSION_DEPTH_CM >= 2.0f * 2.54f - 1e-5f);
    TEST_ASSERT_TRUE(actuation::COMPRESSION_DEPTH_CM <= 2.4f * 2.54f);
    TEST_ASSERT_TRUE(motor::COMPRESSIONS_PER_MIN >= 100.0f && motor::COMPRESSIONS_PER_MIN <= 120.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 60.0f / motor::COMPRESSIONS_PER_MIN, 2.0f * actuation::STROKE_SEC);
}

void test_compression_caps_make_each_stroke_take_stroke_sec() {
    // Speeding up and slowing down at the acceleration cap, cruising at the speed cap, covers the depth from rest to
    // rest in exactly STROKE_SEC, a third each
    const float accel_sec = actuation::COMPRESSION_SPEED_MPS / actuation::COMPRESSION_ACCEL_MPS2;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, actuation::STROKE_SEC / 3.0f, accel_sec);
    const float ramps_m = actuation::COMPRESSION_SPEED_MPS * accel_sec;  // both ramps together
    const float cruise_sec = (DEPTH_M - ramps_m) / actuation::COMPRESSION_SPEED_MPS;
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, actuation::STROKE_SEC, 2.0f * accel_sec + cruise_sec);
}

void test_compute_compression_setpoint_flips_between_stroke_ends() {
    // STROKE_SEC is 272.7 ms at 110 per minute
    const uint32_t start_ms = 1000;
    fake::now_ms = start_ms;
    actuation::init_compressions();
    const struct {
        uint32_t elapsed_ms;
        float setpoint_m;
    } expected[] = {
        {0, DEPTH_M},  // the down stroke starts straight away
        {136, DEPTH_M},
        {272, DEPTH_M},
        {273, 0.0f},  // bottom reached, head back up
        {409, 0.0f},
        {545, 0.0f},
        {546, DEPTH_M},  // the cycle repeats
        {682, DEPTH_M},
        {7 * 545 + 100, DEPTH_M},
    };
    for (const auto& point : expected) {
        fake::now_ms = start_ms + point.elapsed_ms;
        TEST_ASSERT_EQUAL_FLOAT_MESSAGE(point.setpoint_m, actuation::compute_compression_setpoint(),
                                        std::to_string(point.elapsed_ms).c_str());
    }
}

void test_compression_setpoint_carries_on_across_millis_wrapping() {
    fake::now_ms = 0xFFFFFFFFu - 100;
    actuation::init_compressions();
    fake::now_ms += 200;  // wrapped
    TEST_ASSERT_EQUAL_FLOAT(DEPTH_M, actuation::compute_compression_setpoint());
    fake::now_ms += 150;  // 350 ms in: the up stroke
    TEST_ASSERT_EQUAL_FLOAT(0.0f, actuation::compute_compression_setpoint());
}

void test_init_compressions_restarts_waveform_at_down_stroke() {
    // Each init_compressions() (every entry into COMPRESSION, including a resume from PAUSE) restarts the waveform,
    // wherever the previous run's was
    const float stroke_fractions[] = {0.0f, 0.5f, 1.0f, 1.5f, 7.25f};
    const float stroke_ms = actuation::STROKE_SEC * 1000.0f;
    for (float fraction : stroke_fractions) {
        fake::now_ms = 5000;
        actuation::init_compressions();  // the previous run

        fake::now_ms += uint32_t((fraction + 0.25f) * stroke_ms);  // resume a quarter stroke into any part of the old cycle
        actuation::init_compressions();
        TEST_ASSERT_EQUAL_FLOAT(DEPTH_M, actuation::compute_compression_setpoint());
        fake::now_ms += uint32_t(1.5f * stroke_ms);  // halfway through the up stroke after the new start
        TEST_ASSERT_EQUAL_FLOAT(0.0f, actuation::compute_compression_setpoint());
    }
}

// --- compressions() ---

void test_compressions_sends_the_stroke_extreme_with_caps() {
    const float zero_m = 0.04f;
    zero_at(zero_m);
    actuation::init_compressions();

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::compressions());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, zero_m + DEPTH_M, plunger_travel_m(motor::_target.position));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, motor::_target.velocity);  // stops at the extreme
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, actuation::COMPRESSION_SPEED_MPS * fabsf(BLDC_ROTATIONS_PER_M),
                             motor::_target.velocity_limit);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, actuation::COMPRESSION_ACCEL_MPS2 * fabsf(BLDC_ROTATIONS_PER_M),
                             motor::_target.accel_limit);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, motor::TORQUE_LIMIT_NM, motor::_target.maximum_torque);

    // The up stroke goes back to the zeroed position
    run_motor_ms(uint32_t(1.5f * actuation::STROKE_SEC * 1000.0f));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::compressions());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, zero_m, plunger_travel_m(motor::_target.position));

    // Sent to the moteus with both caps
    run_motor_ms(COMMAND_PERIOD_MS + 1);
    const fake::MoteusCommand& command = *fake::last_position_command();
    TEST_ASSERT_TRUE(command.format.velocity_limit == mm::kFloat);
    TEST_ASSERT_TRUE(command.format.accel_limit == mm::kFloat);
}

void test_compressions_fails_on_sensor_error() {
    zero_at(0.04f);
    actuation::init_compressions();
    fake::imus[0].fifo_read_fails = true;

    TEST_ASSERT_ERROR(ErrorCode::ERROR_SENSOR_FAILURE, actuation::compressions());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Compressions stopped on sensors"));
}

void test_compressions_and_pause_pass_a_kneel_failure_through() {
    for (int pause = 0; pause < 2; pause++) {
        setUp();
        zero_at(0.04f);
        take_tilt_baseline(ControlMode::COMPRESSIONS);
        run_motor_ms(COMMAND_PERIOD_MS + 1);  // the motor replying again after the reads
        set_tilt(sensing::compression_limits.tilt_deg + 3.0f);

        TEST_ASSERT_ERROR(KNEEL, pause ? actuation::pause_compressions() : actuation::compressions());
    }
}

void test_compressions_fails_on_motor_error() {
    zero_at(0.04f);
    actuation::init_compressions();
    fake::moteus.mode = 1;
    fake::moteus.fault = 33;
    run_motor_ms(COMMAND_PERIOD_MS + 1);

    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAILURE, actuation::compressions());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Compressions failed on motor:"));
}

void test_compressions_fails_on_a_refused_motor_command() {
    // Zeroed so deep the bottom of the stroke would be past the end of the ball screw
    zero_at(BALL_SCREW_TRAVEL_M - 0.5f * DEPTH_M);
    actuation::init_compressions();

    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAILURE, actuation::compressions());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Compressions failed on motor command"));
}

// --- pause_compressions() ---

void test_pause_compressions_returns_plunger_to_zeroed_position() {
    const float zero_m = 0.04f;
    zero_at(zero_m);
    actuation::init_compressions();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::compressions());

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::pause_compressions());
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, zero_m, plunger_travel_m(motor::_target.position));
    TEST_ASSERT_TRUE(std::isnan(motor::_target.velocity));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, RETRACT_RPS, motor::_target.velocity_limit);
    TEST_ASSERT_TRUE(std::isnan(motor::_target.accel_limit));  // the moteus's default, not the compression cap
}

void test_pause_compressions_fails_on_sensor_error() {
    zero_at(0.04f);
    fake::imus[1].accel_read_fails = true;

    TEST_ASSERT_ERROR(ErrorCode::ERROR_SENSOR_FAILURE, actuation::pause_compressions());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Pause retract stopped on sensors"));
}

void test_pause_compressions_fails_on_motor_error() {
    zero_at(0.04f);
    fake::moteus.mode = 1;
    fake::moteus.fault = 33;
    run_motor_ms(COMMAND_PERIOD_MS + 1);

    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAILURE, actuation::pause_compressions());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Pause retract failed on motor:"));
}

void test_pause_compressions_fails_on_a_refused_motor_command() {
    zero_at(0.04f);
    // A zeroed position above the top of the ball screw
    sensing::rotary_zero_position = ABS_ZERO - 0.01f * BLDC_ROTATIONS_PER_M;

    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAILURE, actuation::pause_compressions());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Pause retract failed on motor command"));
}

// --- abort_compressions() ---

void test_abort_compressions_does_not_require_sensing_init() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::init_motor());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::abort_compressions());
}

void test_abort_compressions_returns_plunger_to_top_without_reading_sensors() {
    zero_at(0.04f);
    fake::imus[0].accel_read_fails = true;  // not read
    fake::imus[1].accel_read_fails = true;

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, actuation::abort_compressions());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, ABS_ZERO, motor::_target.position);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, RETRACT_RPS, motor::_target.velocity_limit);
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Stopping compressions"));
}

void test_abort_compressions_reports_motor_command_failure() {
    zero_at(0.04f);
    motor::forced_set_target_error = ErrorCode::ERROR_MOTOR_FAILURE;

    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAILURE, actuation::abort_compressions());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Abort compressions failed on motor command"));
    TEST_ASSERT_EQUAL(0, count_logs("INFO", "Stopping compressions"));
}

// --- retract_plunger() ---

void test_retract_plunger_when_home_reports_home_without_logging() {
    init_rig();
    plunger_at(0.0f);
    const motor::MotorTarget before = motor::_target;
    const size_t console_before = fake::console.size();

    for (int tick = 0; tick < 3; tick++) {
        const std::pair<ErrorCode, bool> result = actuation::retract_plunger();
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, result.first);
        TEST_ASSERT_TRUE(result.second);
    }
    TEST_ASSERT_EQUAL(console_before, fake::console.size());
    TEST_ASSERT_FALSE(actuation::retracting);
    TEST_ASSERT_EQUAL_MEMORY(&before, &motor::_target, sizeof(before));  // nothing new commanded
}

void test_retract_plunger_retracts_to_the_top_and_logs_once_each_way() {
    init_rig();
    plunger_at(0.05f);

    for (int tick = 0; tick < 3; tick++) {
        const std::pair<ErrorCode, bool> result = actuation::retract_plunger();
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, result.first);
        TEST_ASSERT_FALSE(result.second);
        TEST_ASSERT_TRUE(actuation::retracting);
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, ABS_ZERO, motor::_target.position);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, RETRACT_RPS, motor::_target.velocity_limit);
    }
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Retracting plunger 0.0500 m"));

    // Within the home tolerance
    plunger_at(0.5f * actuation::PLUNGER_HOME_TOLERANCE_M);
    std::pair<ErrorCode, bool> result = actuation::retract_plunger();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, result.first);
    TEST_ASSERT_TRUE(result.second);
    TEST_ASSERT_FALSE(actuation::retracting);
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Plunger retracted"));

    // Home: quiet from here
    result = actuation::retract_plunger();
    TEST_ASSERT_TRUE(result.second);
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Retracting plunger"));
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Plunger retracted"));
}

void test_retract_plunger_reports_motor_command_failure() {
    init_rig();
    plunger_at(0.05f);
    motor::forced_set_target_error = ErrorCode::ERROR_MOTOR_FAILURE;

    const std::pair<ErrorCode, bool> result = actuation::retract_plunger();
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_FAILURE, result.first);
    TEST_ASSERT_FALSE(result.second);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Plunger retract failed on motor command"));
}

void test_retract_plunger_moves_the_plunger_home_end_to_end() {
    init_rig();
    plunger_at(0.06f);

    std::pair<ErrorCode, bool> result = {ErrorCode::NORMAL_OPERATION, false};
    for (int tick = 0; tick < 100 && !result.second; tick++) {
        result = actuation::retract_plunger();
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, result.first);
        run_plant_ms(TICK_MS);
    }
    TEST_ASSERT_TRUE(result.second);
    TEST_ASSERT_FLOAT_WITHIN(actuation::PLUNGER_HOME_TOLERANCE_M, 0.0f, plunger_travel_m(motor::get_rotary_position()));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_init_motor_starts_the_motor);
    RUN_TEST(test_init_motor_failure_is_an_init_failure);
    RUN_TEST(test_check_motor_passes_while_the_motor_follows);
    RUN_TEST(test_check_motor_reports_any_motor_error_as_a_motor_failure);
    RUN_TEST(test_init_zeroing_starts_plunger_ready_and_starts_the_checks_over);
    RUN_TEST(test_init_compressions_returns_its_start_time);
    RUN_TEST(test_zeroing_succeeds_when_sensors_healthy);
    RUN_TEST(test_zeroing_holds_the_plunger_at_its_descent_start_until_its_there);
    RUN_TEST(test_zeroing_starts_the_descent_within_tolerance_of_its_start_from_either_side);
    RUN_TEST(test_zeroing_descent_commands_constant_velocity_with_force_cap);
    RUN_TEST(test_zeroing_descent_force_cap_is_well_under_plunger_limit);
    RUN_TEST(test_zeroing_descent_fails_and_holds_at_plunger_travel_limit);
    RUN_TEST(test_zeroing_plunger_limits_come_from_ball_screw_and_compression_constants);
    RUN_TEST(test_zeroing_plunger_ready_timeout_matches_zeroing_hold_speed);
    RUN_TEST(test_zeroing_finishes_and_holds_plunger_on_chest_contact);
    RUN_TEST(test_zeroing_finds_the_chest_by_motor_current_spike_end_to_end);
    RUN_TEST(test_zeroing_restart_clears_earlier_contact);
    RUN_TEST(test_zeroing_stages_each_time_out_on_their_own_timeout);
    RUN_TEST(test_zeroing_stage_change_restarts_stage_timeout);
    RUN_TEST(test_zeroing_motor_error_stops_and_is_a_motor_failure);
    RUN_TEST(test_zeroing_motor_command_failure_is_a_motor_failure);
    RUN_TEST(test_zeroing_sensor_failure_stops_each_stage);
    RUN_TEST(test_zeroing_passes_a_kneel_failure_through_and_stops_each_stage);
    RUN_TEST(test_compression_constants_follow_aha_guidelines);
    RUN_TEST(test_compression_caps_make_each_stroke_take_stroke_sec);
    RUN_TEST(test_compute_compression_setpoint_flips_between_stroke_ends);
    RUN_TEST(test_compression_setpoint_carries_on_across_millis_wrapping);
    RUN_TEST(test_init_compressions_restarts_waveform_at_down_stroke);
    RUN_TEST(test_compressions_sends_the_stroke_extreme_with_caps);
    RUN_TEST(test_compressions_fails_on_sensor_error);
    RUN_TEST(test_compressions_and_pause_pass_a_kneel_failure_through);
    RUN_TEST(test_compressions_fails_on_motor_error);
    RUN_TEST(test_compressions_fails_on_a_refused_motor_command);
    RUN_TEST(test_pause_compressions_returns_plunger_to_zeroed_position);
    RUN_TEST(test_pause_compressions_fails_on_sensor_error);
    RUN_TEST(test_pause_compressions_fails_on_motor_error);
    RUN_TEST(test_pause_compressions_fails_on_a_refused_motor_command);
    RUN_TEST(test_abort_compressions_does_not_require_sensing_init);
    RUN_TEST(test_abort_compressions_returns_plunger_to_top_without_reading_sensors);
    RUN_TEST(test_abort_compressions_reports_motor_command_failure);
    RUN_TEST(test_retract_plunger_when_home_reports_home_without_logging);
    RUN_TEST(test_retract_plunger_retracts_to_the_top_and_logs_once_each_way);
    RUN_TEST(test_retract_plunger_reports_motor_command_failure);
    RUN_TEST(test_retract_plunger_moves_the_plunger_home_end_to_end);
    return UNITY_END();
}
