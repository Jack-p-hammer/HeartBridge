// test_08_sensing_imus_off
// Tier 1 (the module on the real tier 0 modules, over the fake hardware): sensing.cpp built with the bench-only
// SKIP_IMUS (sensing.h), as platformio.ini can build the firmware. The other suites build it without, both IMUs on.
// The IMUs are never started or read, so there's no leveling and no kneel failure, init warns about it, and I2C3 still
// starts for the PMM. The rotary encoder and chest contact work as with the IMUs on
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#define SKIP_IMUS 1  // as platformio.ini sets it for the firmware
#include "with_sensing.h"

namespace {

// Neither IMU answers or reads: anything sensing.cpp asked of them would fail
void silence_imus() {
    for (fake::Imu& imu : fake::imus) {
        imu.begin_status = LSM6DSV16X_ERROR;
        imu.who_am_i = 0x00;
        imu.config_status = LSM6DSV16X_ERROR;
        imu.accel_read_fails = true;
        imu.fifo_read_fails = true;
    }
}

// Whether sensing.cpp has asked anything of either IMU
void assert_imus_untouched() {
    for (const fake::Imu& imu : fake::imus) {
        TEST_ASSERT_FALSE(imu.begun);
        TEST_ASSERT_FALSE(imu.accel_enabled);
        TEST_ASSERT_FALSE(imu.rotation_vector_enabled);
        TEST_ASSERT_EQUAL(0, imu.accel_reads);
    }
    for (const sensing::ImuState& state : sensing::_imu_states) {
        TEST_ASSERT_FALSE(state.quaternion.has_value());
        TEST_ASSERT_FALSE(state.tilt_baseline.has_value());
        TEST_ASSERT_EQUAL(0, state.shove_count);
    }
}

}  // namespace

void setUp() {
    reset_fakes();
    reset_motor();
    reset_sensing();
}

void tearDown() {}

void test_the_imus_are_off() {
    TEST_ASSERT_FALSE(sensing::IMUS_ENABLED);
}

void test_init_sensors_never_touches_the_imus_and_warns() {
    init_sensing();
    assert_imus_untouched();
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "The IMUs are OFF (SKIP_IMUS)"));
}

void test_init_sensors_passes_with_both_imus_silent() {
    init_motor_following();
    silence_imus();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_sensors());
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "IMU"));
}

void test_init_sensors_doesnt_level_so_needs_no_pose() {
    // Lying flat and shaking: leveling would fail this, and it doesn't run
    init_motor_following();
    for (fake::Imu& imu : fake::imus) {
        imu.accel_mg[0] = 0;
        imu.accel_mg[1] = 0;
        imu.accel_mg[2] = 1000;
        imu.shake_mg[0] = 2000;
    }
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_sensors());
    TEST_ASSERT_EQUAL(0, count_logs("INFO", "IMUs leveled"));
    for (int axis = 0; axis < 3; axis++) {
        for (int component = 0; component < 3; component++) {
            TEST_ASSERT_EQUAL_FLOAT(sensing::IMU_NOMINAL_DEVICE_AXES[axis][component],
                                    sensing::_device_axes[axis][component]);
        }
    }
}

void test_init_sensors_doesnt_wait_for_the_imus() {
    // No first game rotation vector to wait for, and no leveling reads
    init_motor_following();
    const uint32_t start_ms = fake::now_ms;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_sensors());
    TEST_ASSERT_EQUAL_UINT32(start_ms, fake::now_ms);
}

void test_init_sensors_still_captures_the_rotary_absolute_zero() {
    fake::moteus.position = 4.25f;
    init_sensing();
    TEST_ASSERT_EQUAL_FLOAT(motor::get_rotary_position(), sensing::get_rotary_absolute_zero_position());
    TEST_ASSERT_EQUAL_FLOAT(motor::get_rotary_position(), sensing::get_rotary_zero_position());
}

void test_init_sensors_still_fails_without_a_motor_reply() {
    fake::moteus.replying = false;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::init());
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NO_REPLY, sensing::init_sensors());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "absolute zeroing failed"));
}

void test_i2c3_still_starts_for_the_pmm() {
    set_healthy_pmm(true);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    TEST_ASSERT_TRUE(sensing::_imu_wire.begun);
    TEST_ASSERT_EQUAL_UINT32(sensing::IMU_I2C_CLOCK_HZ, sensing::_imu_wire.clock_hz);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, pmm::init(sensing::get_i2c3_bus()));
    TEST_ASSERT_TRUE(pmm::get_status().battery_v.has_value());
}

void test_read_sensors_never_reads_the_imus() {
    init_sensing();
    silence_imus();
    for (ControlMode mode : {ControlMode::ZEROING, ControlMode::COMPRESSIONS, ControlMode::PAUSE_RETRACT}) {
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_for_ms(mode, 3000));
    }
    assert_imus_untouched();
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "IMU"));
}

void test_read_sensors_still_rejects_a_bad_control_mode() {
    init_sensing();
    TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, sensing::read_sensors(ControlMode::HOLD_POSITION));
    TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, sensing::read_sensors(ControlMode::ABORT_RETRACT));
}

void test_no_kneel_failure_however_the_imus_move() {
    // Tipped far and shoved hard: the IMUs aren't read, so no check runs
    init_sensing();
    read_for_ms(ControlMode::COMPRESSIONS, 2000);
    fake::console.clear();  // init's warning names the checks
    set_tilt(60.0f, 30.0f);
    for (fake::Imu& imu : fake::imus) {
        imu.shake_mg[0] = 3000;
    }
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_for_ms(ControlMode::COMPRESSIONS, 2000));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_for_ms(ControlMode::ZEROING, 2000));
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "check"));
    TEST_ASSERT_EQUAL(0, count_logs("WARNING", "check"));
}

void test_zeroing_still_finishes_on_chest_contact() {
    init_sensing();
    run_motor_ms(5);
    sensing::init_contact_detection();
    // Settling, then a quiet baseline, then a spike well over the threshold
    fake::moteus.q_current = 1.0f;
    run_motor_ms(uint32_t((sensing::CONTACT_SETTLE_SEC + sensing::CONTACT_BASELINE_SEC) * 1000.0f) +
                 motor::COMMAND_PERIOD_MS);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::read_sensors(ControlMode::ZEROING));
    fake::moteus.q_current = 1.0f + sensing::CONTACT_THRESHOLD_A + 1.0f;
    run_motor_ms((sensing::CONTACT_AVERAGE_REPLIES + sensing::CONTACT_SPIKE_SAMPLES) * motor::COMMAND_PERIOD_MS);
    TEST_ASSERT_ERROR(ErrorCode::ZEROING_FINISHED, sensing::read_sensors(ControlMode::ZEROING));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_the_imus_are_off);
    RUN_TEST(test_init_sensors_never_touches_the_imus_and_warns);
    RUN_TEST(test_init_sensors_passes_with_both_imus_silent);
    RUN_TEST(test_init_sensors_doesnt_level_so_needs_no_pose);
    RUN_TEST(test_init_sensors_doesnt_wait_for_the_imus);
    RUN_TEST(test_init_sensors_still_captures_the_rotary_absolute_zero);
    RUN_TEST(test_init_sensors_still_fails_without_a_motor_reply);
    RUN_TEST(test_i2c3_still_starts_for_the_pmm);
    RUN_TEST(test_read_sensors_never_reads_the_imus);
    RUN_TEST(test_read_sensors_still_rejects_a_bad_control_mode);
    RUN_TEST(test_no_kneel_failure_however_the_imus_move);
    RUN_TEST(test_zeroing_still_finishes_on_chest_contact);
    return UNITY_END();
}
