// test_08_sensing_imu_skip
// Tier 1 (the module on the real tier 0 modules, over the fake hardware): sensing.cpp built with the TEMPORARY
// SKIP_IMU_U6 (sensing.h), as platformio.ini builds the firmware while U6 doesn't answer on the bench. The other suites
// build it without, both IMUs on. A skipped IMU is never started or read, init warns about it, and the kneel failure
// checks still run on the other. Delete this suite with SKIP_IMU_U6
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#define SKIP_IMU_U6 1  // as platformio.ini sets it for the firmware
#include "with_sensing.h"

namespace {

constexpr int U5 = 0;
constexpr int U6 = 1;

// What a failing kneel check returns: an error while the checks are enforced, otherwise they only print
constexpr ErrorCode KNEEL = sensing::KNEEL_FAILURE_ENFORCED ? ErrorCode::ERROR_IMU_KNEEL_FAILURE
                                                            : ErrorCode::NORMAL_OPERATION;

// Read every tick until U5's tilt baseline is taken (U6's never is)
void take_u5_tilt_baseline() {
    for (int tick = 0; tick < 200; tick++) {
        if (sensing::_imu_states[U5].tilt_baseline) {
            return;
        }
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_tick(ControlMode::COMPRESSIONS));
    }
    TEST_FAIL_MESSAGE("U5's tilt baseline was never taken");
}

}  // namespace

void setUp() {
    reset_fakes();
    reset_motor();
    reset_sensing();
}

void tearDown() {}

void test_only_u6_is_skipped() {
    TEST_ASSERT_FALSE(sensing::IMU_SKIPPED[U5]);
    TEST_ASSERT_TRUE(sensing::IMU_SKIPPED[U6]);
}

void test_init_sensors_starts_u5_only_and_warns_about_u6() {
    init_sensing();
    TEST_ASSERT_TRUE(fake::imus[U5].begun);
    TEST_ASSERT_TRUE(fake::imus[U5].rotation_vector_enabled);
    TEST_ASSERT_FALSE(fake::imus[U6].begun);
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "IMU U6 is skipped"));
    TEST_ASSERT_EQUAL(0, count_logs("WARNING", "IMU U5 is skipped"));
}

void test_init_sensors_passes_with_u6_silent() {
    // As on the bench: U6 doesn't answer
    init_motor_following();
    fake::imus[U6].begin_status = LSM6DSV16X_ERROR;
    fake::imus[U6].who_am_i = 0x00;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_sensors());
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "IMU U6"));
}

void test_init_sensors_still_fails_when_u5_is_missing() {
    init_motor_following();
    fake::imus[U5].who_am_i = 0x00;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    TEST_ASSERT_ERROR(ErrorCode::ERROR_INIT_FAILURE, sensing::init_sensors());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "IMU U5 not found"));
}

void test_leveling_reads_u5_only() {
    // U6 lying flat, far off U5's up: not read, so neither the agreement check nor the average sees it
    init_motor_following();
    fake::imus[U6].accel_mg[0] = 0;
    fake::imus[U6].accel_mg[1] = 0;
    fake::imus[U6].accel_mg[2] = 1000;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_sensors());
    TEST_ASSERT_EQUAL(0, fake::imus[U6].accel_reads);
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "disagree"));
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, sensing::_device_axes[1][1]);  // U5's up, the nominal vertical
}

void test_read_sensors_never_reads_u6() {
    init_sensing();
    fake::imus[U6].accel_read_fails = true;
    fake::imus[U6].fifo_read_fails = true;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_tick(ControlMode::COMPRESSIONS));
    TEST_ASSERT_FALSE(sensing::_imu_states[U6].quaternion.has_value());
    // U5 is still read, and its failure still stops compressions
    TEST_ASSERT_TRUE(sensing::_imu_states[U5].quaternion.has_value());
    fake::imus[U5].fifo_read_fails = true;
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SENSOR_FAILURE, read_tick(ControlMode::COMPRESSIONS));
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "IMU U5 read failed"));
}

void test_kneel_failure_checks_run_on_u5_only() {
    init_sensing();
    take_u5_tilt_baseline();
    TEST_ASSERT_FALSE(sensing::_imu_states[U6].tilt_baseline.has_value());
    // U6 tipped: not read, so it passes
    set_tilt(10.0f, 0.0f, U6);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_tick(ControlMode::COMPRESSIONS));
    // U5 tipped: fails
    fake::console.clear();
    set_tilt(10.0f, 0.0f, U5);
    TEST_ASSERT_ERROR(KNEEL, read_for_ms(ControlMode::COMPRESSIONS, 200));
    const char* failing_level = sensing::KNEEL_FAILURE_ENFORCED ? "ERROR" : "WARNING";
    TEST_ASSERT_EQUAL(1, count_logs(failing_level, "tilt check"));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_only_u6_is_skipped);
    RUN_TEST(test_init_sensors_starts_u5_only_and_warns_about_u6);
    RUN_TEST(test_init_sensors_passes_with_u6_silent);
    RUN_TEST(test_init_sensors_still_fails_when_u5_is_missing);
    RUN_TEST(test_leveling_reads_u5_only);
    RUN_TEST(test_read_sensors_never_reads_u6);
    RUN_TEST(test_kneel_failure_checks_run_on_u5_only);
    return UNITY_END();
}
