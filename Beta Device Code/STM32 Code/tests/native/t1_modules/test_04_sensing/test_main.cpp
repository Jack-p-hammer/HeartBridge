// test_04_sensing
// Tier 1 (the module on the real tier 0 modules, over the fake hardware): sensing.cpp, the two IMUs' kneel failure
// checks (tilt and shove), chest contact by motor current, the rotary encoder and I2C3, on the fake IMUs and
// moteus. Ported from the Pi's test_sensing.py. Dropped with the hardware: the IMU log, the ToF and force sensor, and
// the lead screw checks
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include <climits>
#include "with_sensing.h"
#include "measured_air_current.h"

using sensing::Quaternion;
using sensing::Shove;
using sensing::SensorLimits;

namespace {

// What a failing kneel check returns: an error while the checks are enforced, otherwise they only print
constexpr ErrorCode KNEEL = sensing::KNEEL_FAILURE_ENFORCED ? ErrorCode::ERROR_IMU_KNEEL_FAILURE
                                                            : ErrorCode::NORMAL_OPERATION;
constexpr float CHECK_MARGIN_DEG = 0.3f;  // clear of a limit, past the fake IMU's whole-mg rounding

const Vec3 LEVEL = {0.0f, GRAVITY_MPS2, 0.0f};

Quaternion level_quaternion() {
    return fake::quaternion_for_up(imu_axes_from_device(LEVEL));
}

// Up, as the IMU's quaternion would give it, for a frame tilted as tilted_gravity()
Quaternion tilted_quaternion(float tilt_x_deg, float tilt_z_deg = 0.0f, float heading_deg = 0.0f) {
    return fake::quaternion_for_up(imu_axes_from_device(tilted_gravity(tilt_x_deg, tilt_z_deg)), heading_deg);
}

// The motor's q current for ms: each command cycle's reply carries the value set when the command went out
void run_current(float amps, uint32_t ms) {
    fake::moteus.q_current = amps;
    run_motor_ms(ms);
}

// sensing's chest contact check, which must not fail: whether it found contact
bool contact() {
    const std::pair<ErrorCode, bool> result = sensing::_chest_contact_detected();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, result.first);
    return result.second;
}

// The motor up, chest contact detection started (clear of the 10 ms reply grid), and its settling time over
void start_descent(float settling_amps = 0.0f) {
    init_sensing();
    run_motor_ms(5);
    sensing::init_contact_detection();
    run_current(settling_amps, uint32_t(sensing::CONTACT_SETTLE_SEC * 1000.0f));
}

// start_descent(), then the baseline window at a steady push current of baseline_amps, and a reply after it so the
// baseline is taken
void start_descent_with_baseline(float baseline_amps) {
    start_descent(20.0f);  // a big settling transient, ignored
    run_current(baseline_amps, uint32_t(sensing::CONTACT_BASELINE_SEC * 1000.0f) + motor::COMMAND_PERIOD_MS);
    TEST_ASSERT_FALSE(contact());
    TEST_ASSERT_TRUE(sensing::_contact_baseline_a.has_value());
}

// The free-running push current test_27_air_descent measured in air (2026-12-15): about +0.7 A, rippling +-0.7 A 14
// times per motor revolution and +-0.25 A 28 times, so it dips below 0 A. At ms into the descent, at its 2 cm/s
float measured_ripple_a(uint32_t ms, float amplitude_a = 0.7f) {
    const double revolutions = ms * 1e-3 * sensing::CONTACT_ROTATIONS_PER_M * motor::ZEROING_DESCENT_VELOCITY_MPS;
    const double cycles = revolutions * sensing::CONTACT_RIPPLE_PER_REVOLUTION;
    return float(0.7 + amplitude_a * std::sin(2.0 * PI * cycles) + 0.25 * std::sin(4.0 * PI * cycles + 1.0));
}

// The motor's current replies set by amps_at(ms since start_ms) for ms, one reply at a time, reading for contact every
// main loop tick as main.cpp does. Returns whether any read found contact
template <typename AmpsAt>
bool run_current_reading(AmpsAt amps_at, uint32_t start_ms, uint32_t ms) {
    bool found = false;
    for (uint32_t elapsed = 0; elapsed < ms; elapsed += motor::COMMAND_PERIOD_MS) {
        run_current(amps_at(fake::now_ms - start_ms), motor::COMMAND_PERIOD_MS);
        if ((elapsed / motor::COMMAND_PERIOD_MS) % (TICK_MS / motor::COMMAND_PERIOD_MS) == 0) {
            found = contact() || found;
        }
    }
    return found;
}

}  // namespace

void setUp() {
    reset_fakes();
    reset_motor();
    reset_sensing();
}

void tearDown() {}

// --- init_i2c3_bus(), init_sensors() ---

void test_init_i2c3_bus_starts_it_within_the_pmms_clock() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    TEST_ASSERT_TRUE(sensing::_imu_wire.begun);
    TEST_ASSERT_TRUE(&sensing::get_i2c3_bus() == &sensing::_imu_wire);
    // I2C3 is also the PMM port's SMBus: the PMM35 and its battery take 10 to 100 kHz (PMM35 Spec 3.5)
    TEST_ASSERT_GREATER_OR_EQUAL_UINT32(10000, sensing::_imu_wire.clock_hz);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(100000, sensing::_imu_wire.clock_hz);
    // Nothing on the bus yet: pmm::init() comes next, and waits out the PMM's battery authentication
    for (const fake::Imu& imu : fake::imus) {
        TEST_ASSERT_FALSE(imu.begun);
    }
}

void test_wire_blocks_i2c3_inside_the_motor_watchdog_without_cutting_short_a_stretched_call() {
    // From the hardware, not sensing.cpp: the core's Wire waits 100 ms a call by default; an SMBus slave may stretch
    // the clock 25 ms in one message (SMBus 2.0 tLOW:SEXT); the longest call is 7 bytes of 9 clocks at 50 kHz; the
    // moteus's watchdog defaults to 0.1 s (servo.default_timeout_s); a transaction that goes through is two calls
    constexpr uint32_t WIRE_DEFAULT_TIMEOUT_MS = 100;
    constexpr float SMBUS_STRETCH_MS = 25.0f;
    constexpr float LONGEST_CALL_MS = 7 * 9 * 1000.0f / 50000.0f;
    constexpr uint32_t MOTEUS_DEFAULT_WATCHDOG_MS = 100;
    const uint32_t timeout_ms = sensing::I2C3_WIRE_TIMEOUT_MS;
    TEST_ASSERT_EQUAL_UINT32(I2C_TIMEOUT_TICK, timeout_ms);  // the macro the core's Wire reads
    TEST_ASSERT_LESS_THAN_UINT32(WIRE_DEFAULT_TIMEOUT_MS, timeout_ms);
    TEST_ASSERT_TRUE(timeout_ms > SMBUS_STRETCH_MS + LONGEST_CALL_MS);
    TEST_ASSERT_EQUAL_UINT32(MOTEUS_DEFAULT_WATCHDOG_MS, motor::MOTOR_WATCHDOG_MS);
    TEST_ASSERT_LESS_THAN_UINT32(MOTEUS_DEFAULT_WATCHDOG_MS, 2 * timeout_ms + motor::COMMAND_PERIOD_MS);
    TEST_ASSERT_EQUAL_UINT32(50000, sensing::IMU_I2C_CLOCK_HZ);  // LONGEST_CALL_MS's clock
}

void test_init_sensors_starts_both_imus_and_captures_absolute_zero() {
    fake::moteus.position = 4.25f;
    init_motor_following();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_sensors());

    // The bus is init_i2c3_bus()'s: not restarted or reclocked
    TEST_ASSERT_EQUAL(1, sensing::_imu_wire.begin_calls);
    TEST_ASSERT_EQUAL(1, sensing::_imu_wire.set_clock_calls);
    for (const fake::Imu& imu : fake::imus) {
        TEST_ASSERT_TRUE(imu.begun);
        TEST_ASSERT_TRUE(imu.accel_enabled);
        TEST_ASSERT_TRUE(imu.gyro_enabled);
        TEST_ASSERT_TRUE(imu.rotation_vector_enabled);
        TEST_ASSERT_EQUAL_FLOAT(sensing::IMU_ODR_HZ, imu.accel_odr_hz);
        TEST_ASSERT_EQUAL_FLOAT(sensing::IMU_ODR_HZ, imu.gyro_odr_hz);
        TEST_ASSERT_EQUAL_FLOAT(sensing::SFLP_ODR_HZ, imu.sflp_odr_hz);
        TEST_ASSERT_EQUAL(sensing::IMU_ACCEL_FULL_SCALE_G, imu.accel_full_scale_g);
        TEST_ASSERT_EQUAL(sensing::IMU_GYRO_FULL_SCALE_DPS, imu.gyro_full_scale_dps);
        TEST_ASSERT_EQUAL(LSM6DSV16X_STREAM_MODE, imu.fifo_mode);
    }
    TEST_ASSERT_EQUAL_FLOAT(4.25f, sensing::get_rotary_absolute_zero_position());
    TEST_ASSERT_EQUAL_FLOAT(4.25f, sensing::get_rotary_zero_position());
    // The kneel failure checks start from a new baseline
    TEST_ASSERT_FALSE(sensing::_imu_states[0].tilt_baseline.has_value());
    // A warning while the checks only print
    TEST_ASSERT_EQUAL(sensing::KNEEL_FAILURE_ENFORCED ? 0 : 1, count_logs("WARNING", "checks are OFF"));
}

void test_imu_rates_are_faster_than_the_main_loop_tick_and_the_sflps_one_it_runs_at() {
    TEST_ASSERT_TRUE(sensing::IMU_ODR_HZ > 1000.0f / TICK_MS);
    TEST_ASSERT_TRUE(sensing::SFLP_ODR_HZ > 1000.0f / TICK_MS);
    // The SFLP is fused from the accelerometer and gyro, so it can't outrun them
    TEST_ASSERT_TRUE(sensing::SFLP_ODR_HZ <= sensing::IMU_ODR_HZ);
    bool sflp_rate = false;
    for (const float rate : {15.0f, 30.0f, 60.0f, 120.0f, 240.0f, 480.0f}) {
        sflp_rate = sflp_rate || rate == sensing::SFLP_ODR_HZ;
    }
    TEST_ASSERT_TRUE(sflp_rate);
}

void test_each_imus_no_reply_error_names_it() {
    TEST_ASSERT_EQUAL_STRING("U5", sensing::IMU_NAMES[0]);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_IMU_U5_NO_REPLY, sensing::IMU_NO_REPLY_ERRORS[0]);
    TEST_ASSERT_EQUAL_STRING("U6", sensing::IMU_NAMES[1]);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_IMU_U6_NO_REPLY, sensing::IMU_NO_REPLY_ERRORS[1]);
}

void test_init_sensors_fails_when_an_imu_is_missing() {
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        for (int fault = 0; fault < 2; fault++) {
            setUp();
            init_motor_following();
            if (fault == 0) {
                fake::imus[index].begin_status = LSM6DSV16X_ERROR;
            } else {
                fake::imus[index].who_am_i = 0x6B;  // some other chip
            }
            TEST_ASSERT_ERROR(sensing::IMU_NO_REPLY_ERRORS[index], sensing::init_sensors());
            char expected[32];
            snprintf(expected, sizeof(expected), "IMU %s not found", sensing::IMU_NAMES[index]);
            TEST_ASSERT_EQUAL(1, count_logs("ERROR", expected));
        }
    }
}

void test_init_sensors_fails_when_an_imu_configuration_fails() {
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        setUp();
        init_motor_following();
        fake::imus[index].config_status = LSM6DSV16X_ERROR;
        TEST_ASSERT_ERROR(ErrorCode::ERROR_IMU_SETUP_FAILED, sensing::init_sensors());
        TEST_ASSERT_EQUAL(1, count_logs("ERROR", "configuration failed"));
    }
}

// Each of begin(), the WHO_AM_I read and the WHO_AM_I itself is checked on its own: setup stops at the first that
// fails, says which, and makes no more calls to the chip
void test_init_sensors_stops_at_an_imus_first_failed_startup_call() {
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        for (int fault = 0; fault < 3; fault++) {
            setUp();
            init_motor_following();
            const char* reason = nullptr;
            if (fault == 0) {
                fake::imus[index].begin_status = LSM6DSV16X_ERROR;
                reason = "it didn't start";
            } else if (fault == 1) {
                fake::imus[index].id_status = LSM6DSV16X_ERROR;
                reason = "WHO_AM_I read failed";
            } else {
                fake::imus[index].who_am_i = 0x6B;  // some other chip
                reason = "WHO_AM_I 0x6B";
            }
            TEST_ASSERT_ERROR(sensing::IMU_NO_REPLY_ERRORS[index], sensing::init_sensors());
            TEST_ASSERT_EQUAL(1, count_logs("ERROR", reason));
            TEST_ASSERT_EQUAL(fault == 0 ? 0 : 1, fake::imus[index].id_reads);
            TEST_ASSERT_EQUAL(0, fake::imus[index].config_calls);
        }
    }
}

// Each of the nine configuration calls is checked on its own: setup stops at the one that fails and names it
void test_init_sensors_stops_at_an_imus_first_failed_configuration_call() {
    const char* const steps[] = {"accelerometer enable", "gyro enable", "accelerometer full scale", "gyro full scale",
                                 "accelerometer rate", "gyro rate", "game rotation vector rate",
                                 "game rotation vector enable", "FIFO stream mode"};
    constexpr int STEPS = sizeof(steps) / sizeof(steps[0]);
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        for (int step = 0; step < STEPS; step++) {
            setUp();
            init_motor_following();
            fake::imus[index].config_fails_at = step + 1;
            TEST_ASSERT_ERROR(ErrorCode::ERROR_IMU_SETUP_FAILED, sensing::init_sensors());
            char expected[64];
            snprintf(expected, sizeof(expected), "IMU %s configuration failed: %s", sensing::IMU_NAMES[index],
                     steps[step]);
            TEST_ASSERT_EQUAL_MESSAGE(1, count_logs("ERROR", expected), steps[step]);
            TEST_ASSERT_EQUAL_MESSAGE(step + 1, fake::imus[index].config_calls, steps[step]);
        }
    }
}

void test_init_sensors_fails_when_the_first_imu_read_fails() {
    // No game rotation vector ever comes in: given up on after IMU_FIRST_READ_TIMEOUT_MS
    init_motor_following();
    fake::imus[1].rotation_samples_per_read = 0;
    const uint32_t start_ms = fake::now_ms;
    TEST_ASSERT_ERROR(ErrorCode::ERROR_IMU_SETUP_FAILED, sensing::init_sensors());
    TEST_ASSERT_TRUE(fake::now_ms - start_ms > sensing::IMU_FIRST_READ_TIMEOUT_MS);
    TEST_ASSERT_TRUE(fake::now_ms - start_ms < 2 * sensing::IMU_FIRST_READ_TIMEOUT_MS);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "IMU U6 gave no game rotation vector"));

    // The accelerometer read failing
    setUp();
    init_motor_following();
    fake::imus[0].accel_read_fails = true;
    TEST_ASSERT_ERROR(ErrorCode::ERROR_IMU_SETUP_FAILED, sensing::init_sensors());
}

void test_init_sensors_fails_without_a_motor_reply() {
    fake::moteus.replying = false;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::init());
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NO_REPLY, sensing::init_sensors());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "absolute zeroing failed"));
}

// --- IMU device axes and startup leveling ---

namespace {

// The device standing at rest as it powers up, turned from the nominal mount's vertical as tilted_gravity(), on both
// IMUs (or one), then init_sensors(). Returns its result
ErrorCode init_standing(float tilt_x_deg, float tilt_z_deg = 0.0f) {
    init_motor_following();
    set_tilt(tilt_x_deg, tilt_z_deg);
    return sensing::init_sensors();
}

// Degrees between two vectors, for checking axes
float angle_between_deg(const Vec3& a, const Vec3& b) {
    return sensing::_angle_deg(a, b);
}

// An IMU's accelerometer reading now, in m/s^2 in its own axes
Vec3 imu_reading(int index) {
    const fake::Imu& imu = fake::imus[index];
    return {imu.accel_mg[0] * sensing::MPS2_PER_MG, imu.accel_mg[1] * sensing::MPS2_PER_MG,
            imu.accel_mg[2] * sensing::MPS2_PER_MG};
}

}  // namespace

void test_nominal_mount_has_device_y_along_the_imus_minus_y() {
    // The main board stands vertical with KiCad's -Y up. The IMUs' +Y runs toward pins 12-14 (datasheet Figure 5),
    // which the footprints' 180 degree turn points along KiCad's +Y: up is the IMUs' -Y
    const Vec3& device_y = sensing::IMU_NOMINAL_DEVICE_AXES[1];
    TEST_ASSERT_EQUAL_FLOAT(0.0f, device_y[0]);
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, device_y[1]);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, device_y[2]);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::_check_device_axes(sensing::IMU_NOMINAL_DEVICE_AXES, "x"));
    // The fake IMUs power up as mounted, so the device stands on the nominal vertical
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_standing(0.0f));
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, angle_between_deg(device_y, imu_reading(index)));
    }
}

void test_bad_device_axes_fail_the_check() {
    const sensing::DeviceAxes bad_sets[] = {
        {{{2.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},   // not unit length
        {{{1.0f, 0.0f, 0.0f}, {0.6f, 0.8f, 0.0f}, {0.0f, 0.0f, 1.0f}}},   // not perpendicular
        {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, -1.0f}}},  // left-handed
        {{{NAN, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}},    // NaN
    };
    for (const sensing::DeviceAxes& axes : bad_sets) {
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, sensing::_check_device_axes(axes, "Some axes"));
    }
    TEST_ASSERT_EQUAL(4, count_logs("ERROR", "Some axes aren't unit length"));
    const sensing::DeviceAxes identity = {{{1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}, {0.0f, 0.0f, 1.0f}}};
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::_check_device_axes(identity, "Some axes"));
}

void test_leveling_puts_device_y_on_the_measured_up() {
    // Leaning on its mount, any way within the limit: device_y follows gravity, and the axes stay a valid set
    const float tilts[][2] = {{0.0f, 0.0f}, {10.0f, 0.0f}, {-10.0f, 0.0f}, {0.0f, 15.0f}, {12.0f, -9.0f}};
    for (const auto& tilt : tilts) {
        setUp();
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_standing(tilt[0], tilt[1]));
        for (int index = 0; index < sensing::IMU_COUNT; index++) {
            const Vec3 gravity = sensing::_to_device_axes(imu_reading(index));
            TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, gravity[0]);
            TEST_ASSERT_FLOAT_WITHIN(0.02f, GRAVITY_MPS2, gravity[1]);
            TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, gravity[2]);
        }
        TEST_ASSERT_FLOAT_WITHIN(0.1f, hypotf(tilt[0], tilt[1]),
                                 angle_between_deg(sensing::IMU_NOMINAL_DEVICE_AXES[1], sensing::_device_axes[1]));
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::_check_device_axes(sensing::_device_axes, "x"));
        TEST_ASSERT_EQUAL(1, count_logs("INFO", "IMUs leveled"));
    }
}

void test_leveling_keeps_the_nominal_heading() {
    // The smallest turn: leaning about device_z leaves device_z where it was, and about device_x leaves device_x
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_standing(15.0f, 0.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, angle_between_deg(sensing::IMU_NOMINAL_DEVICE_AXES[2], sensing::_device_axes[2]));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 15.0f, angle_between_deg(sensing::IMU_NOMINAL_DEVICE_AXES[0], sensing::_device_axes[0]));
    setUp();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_standing(0.0f, 15.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 0.0f, angle_between_deg(sensing::IMU_NOMINAL_DEVICE_AXES[0], sensing::_device_axes[0]));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 15.0f, angle_between_deg(sensing::IMU_NOMINAL_DEVICE_AXES[2], sensing::_device_axes[2]));
}

void test_leveling_turns_readings_into_device_axes_and_back() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_standing(12.0f, -9.0f));
    const Vec3 device = {1.5f, GRAVITY_MPS2, -0.5f};
    const Vec3 back = sensing::_to_device_axes(imu_axes_from_device(device));
    for (int axis = 0; axis < 3; axis++) {
        TEST_ASSERT_FLOAT_WITHIN(1e-5f, device[axis], back[axis]);
    }
}

void test_leveling_fails_past_its_limit_off_vertical_in_every_direction() {
    const float limit = sensing::LEVELING_MAX_TILT_DEG;
    const float directions[][2] = {{1.0f, 0.0f}, {-1.0f, 0.0f}, {0.0f, 1.0f}, {0.0f, -1.0f}, {0.6f, 0.8f}};
    for (const auto& direction : directions) {
        for (const float tilt_deg : {limit - CHECK_MARGIN_DEG, limit + CHECK_MARGIN_DEG}) {
            setUp();
            const bool within = tilt_deg <= limit;
            TEST_ASSERT_ERROR(within ? ErrorCode::NORMAL_OPERATION : ErrorCode::ERROR_IMU_NOT_VERTICAL,
                              init_standing(tilt_deg * direction[0], tilt_deg * direction[1]));
            TEST_ASSERT_EQUAL(within ? 0 : 1, count_logs("ERROR", "off vertical as it powered up"));
            if (!within) {
                // A failed leveling leaves the nominal mount
                TEST_ASSERT_EQUAL_FLOAT(-1.0f, sensing::_device_axes[1][1]);
            }
        }
    }
}

void test_leveling_fails_lying_flat_or_upside_down() {
    // Lying flat (90 degrees off) and upside down (180, where the smallest turn has no axis)
    const Vec3 ups[] = {{0.0f, 0.0f, 1.0f}, {1.0f, 0.0f, 0.0f}, {0.0f, 1.0f, 0.0f}};
    for (const Vec3& up : ups) {
        setUp();
        init_motor_following();
        for (fake::Imu& imu : fake::imus) {
            for (int axis = 0; axis < 3; axis++) {
                imu.accel_mg[axis] = static_cast<int32_t>(1000.0f * up[axis]);
            }
        }
        TEST_ASSERT_ERROR(ErrorCode::ERROR_IMU_NOT_VERTICAL, sensing::init_sensors());
        TEST_ASSERT_EQUAL(1, count_logs("ERROR", "off vertical as it powered up"));
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::_check_device_axes(sensing::_device_axes, "x"));
    }
}

void test_leveling_needs_the_device_still() {
    // One IMU's reads jumping along an axis by just under, then just over, the limit
    const float limit = sensing::LEVELING_STILL_MPS2;
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        for (int axis = 0; axis < 3; axis++) {
            for (const float span : {limit - 0.05f, limit + 0.05f}) {
                setUp();
                fake::imus[index].shake_mg[axis] = static_cast<int32_t>(lroundf(span / sensing::MPS2_PER_MG));
                const bool still = span <= limit;
                TEST_ASSERT_ERROR(still ? ErrorCode::NORMAL_OPERATION : ErrorCode::ERROR_IMU_MOVED,
                                  init_standing(0.0f));
                char expected[48];
                snprintf(expected, sizeof(expected), "IMU %s moved while leveling", sensing::IMU_NAMES[index]);
                TEST_ASSERT_EQUAL(still ? 0 : 1, count_logs("ERROR", expected));
            }
        }
    }
}

void test_leveling_needs_gravitys_length() {
    // Accelerating steadily (e.g. carried in a lift), or reading a scaled gravity: off by just under, then just over
    const float limit = sensing::LEVELING_STILL_MPS2;
    for (const float off : {limit - 0.05f, limit + 0.05f, -(limit - 0.05f), -(limit + 0.05f)}) {
        setUp();
        init_motor_following();
        for (int index = 0; index < sensing::IMU_COUNT; index++) {
            set_imu_accel(index, {0.0f, GRAVITY_MPS2 + off, 0.0f});
        }
        const bool within = fabsf(off) <= limit;
        TEST_ASSERT_ERROR(within ? ErrorCode::NORMAL_OPERATION : ErrorCode::ERROR_IMU_MOVED, sensing::init_sensors());
        TEST_ASSERT_EQUAL(within ? 0 : 1, count_logs("ERROR", "not gravity's"));
    }
}

void test_leveling_needs_the_imus_to_agree_and_averages_them() {
    // U6 leaning from U5 by just under, then just over, the limit
    const float limit = sensing::LEVELING_IMU_AGREEMENT_DEG;
    for (const float apart_deg : {limit - CHECK_MARGIN_DEG, limit + CHECK_MARGIN_DEG}) {
        setUp();
        init_motor_following();
        set_tilt(0.0f, 0.0f, 0);
        set_tilt(apart_deg, 0.0f, 1);
        const bool agree = apart_deg <= limit;
        TEST_ASSERT_ERROR(agree ? ErrorCode::NORMAL_OPERATION : ErrorCode::ERROR_IMU_DISAGREE, sensing::init_sensors());
        TEST_ASSERT_EQUAL(agree ? 0 : 1, count_logs("ERROR", "IMUs U5 and U6 disagree on up"));
        if (agree) {
            // One up for both, half way between them
            TEST_ASSERT_FLOAT_WITHIN(0.1f, apart_deg / 2.0f,
                                     angle_between_deg(sensing::IMU_NOMINAL_DEVICE_AXES[1], sensing::_device_axes[1]));
        }
    }
}

void test_leveling_reads_for_leveling_sec_with_a_fresh_sample_each_read() {
    TEST_ASSERT_TRUE(sensing::LEVELING_READ_MS > 1000.0f / sensing::IMU_ODR_HZ);
    init_motor_following();
    for (fake::Imu& imu : fake::imus) {
        imu.accel_reads = 0;
    }
    const uint32_t start_ms = fake::now_ms;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::_level_imus());
    const uint32_t leveling_ms = uint32_t(sensing::LEVELING_SEC * 1000.0f);
    TEST_ASSERT_TRUE(fake::now_ms - start_ms >= leveling_ms);
    TEST_ASSERT_TRUE(fake::now_ms - start_ms <= leveling_ms + sensing::LEVELING_READ_MS);
    for (const fake::Imu& imu : fake::imus) {
        TEST_ASSERT_INT_WITHIN(1, int(leveling_ms / sensing::LEVELING_READ_MS), imu.accel_reads);
    }
}

void test_leveling_fails_when_a_read_does_and_keeps_the_axes() {
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        setUp();
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_standing(10.0f));
        const sensing::DeviceAxes before = sensing::_device_axes;
        fake::imus[index].fifo_read_fails = true;
        TEST_ASSERT_ERROR(sensing::IMU_NO_REPLY_ERRORS[index], sensing::_level_imus());
        char expected[48];
        snprintf(expected, sizeof(expected), "IMU %s read failed while leveling", sensing::IMU_NAMES[index]);
        TEST_ASSERT_EQUAL(1, count_logs("ERROR", expected));
        TEST_ASSERT_TRUE(before == sensing::_device_axes);
    }
}

namespace {

// Set both fake IMUs' accelerometers to a reading in m/s^2 in their own axes. hold_quaternion keeps the orientation
// they report now (for a push), otherwise it follows the reading
void set_imu_reading(const Vec3& imu_mps2, bool hold_quaternion) {
    for (fake::Imu& imu : fake::imus) {
        if (hold_quaternion) {
            imu.quaternion = fake::imu_quaternion(imu);
        }
        for (int axis = 0; axis < 3; axis++) {
            imu.accel_mg[axis] = static_cast<int32_t>(lroundf(imu_mps2[axis] / sensing::MPS2_PER_MG));
        }
    }
}

// The shove read on U5 for a 3 m/s^2 push along the body, with the board leaning lean_deg (about device_z) off the
// nominal vertical. The push is built from the mount's true axes, worked out here rather than taken from sensing: the
// true device_y is the gravity U5 reads at power-up, and device_z is the nominal one, since the lean turns about it
Shove shove_on_leaning_mount(float lean_deg) {
    setUp();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_standing(lean_deg));
    const Vec3 gravity = imu_reading(0);
    const float length = sqrtf(sensing::_dot(gravity, gravity));
    const Vec3 true_y = {gravity[0] / length, gravity[1] / length, gravity[2] / length};
    const Vec3& true_z = sensing::IMU_NOMINAL_DEVICE_AXES[2];
    const Vec3 true_x = sensing::_cross(true_y, true_z);

    // Level on the patient, then the push
    set_imu_reading({GRAVITY_MPS2 * true_y[0], GRAVITY_MPS2 * true_y[1], GRAVITY_MPS2 * true_y[2]}, false);
    take_tilt_baseline();
    read_for_ms(ControlMode::COMPRESSIONS, 2000);
    Vec3 pushed;
    for (int axis = 0; axis < 3; axis++) {
        pushed[axis] = 3.0f * true_x[axis] + GRAVITY_MPS2 * true_y[axis];
    }
    set_imu_reading(pushed, true);
    read_for_ms(ControlMode::COMPRESSIONS, 200);
    const std::optional<Shove> shove = sensing::_shove_mps2(sensing::_imu_states[0]);
    TEST_ASSERT_TRUE(shove.has_value());
    return *shove;
}

}  // namespace

void test_a_shove_on_a_leaning_mount_reads_as_on_an_upright_one() {
    // Leveled axes read the push in full along device_x, as on the nominal vertical. Unleveled ones would read cos 15
    // of it (0.1 m/s^2 short here), and part of it along device_y
    const Shove upright = shove_on_leaning_mount(0.0f);
    const Shove leaning = shove_on_leaning_mount(15.0f);
    TEST_ASSERT_TRUE(upright[0] > sensing::COMPRESSION_LIMITS.shove_x_mps2);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, upright[0], leaning[0]);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, leaning[1]);
}

// --- IMU reads ---

void test_an_imu_that_isnt_there_is_refused_by_every_imu_function() {
    for (int index : {-1, sensing::IMU_COUNT, INT_MAX}) {
        TEST_ASSERT_FALSE(sensing::_read_imu(index));
        TEST_ASSERT_FALSE(sensing::_empty_fifo(index, 0));
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, sensing::_configure_imu(index));
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, sensing::_init_imu(index));
        std::optional<float> tilt_deg;
        std::optional<Shove> shove;
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, sensing::_read_imu_checks(index, 0, tilt_deg, shove));
        TEST_ASSERT_FALSE(tilt_deg.has_value());
        TEST_ASSERT_FALSE(shove.has_value());
        sensing::_update_shove(index, 0);
        sensing::_report_check(index, "tilt check", true, "reading");
    }
    TEST_ASSERT_EQUAL(3 * 7, count_logs("ERROR", "No IMU"));
    TEST_ASSERT_EQUAL(0, fake::imus[0].config_calls + fake::imus[1].config_calls);  // no IMU was touched
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "tilt check failed"));
}

void test_a_corrupted_shove_window_starts_over_from_the_latest_read() {
    sensing::ImuState& state = sensing::_imu_states[0];
    const size_t corrupted[][2] = {{sensing::SHOVE_WINDOW_CAPACITY, 0}, {0, sensing::SHOVE_WINDOW_CAPACITY + 1}};
    for (const auto& oldest_count : corrupted) {
        state.shove_oldest = oldest_count[0];
        state.shove_count = oldest_count[1];
        sensing::_update_shove(0, 1000);
        TEST_ASSERT_EQUAL(0, state.shove_oldest);
        TEST_ASSERT_EQUAL(1, state.shove_count);
    }
    TEST_ASSERT_EQUAL(2, count_logs("ERROR", "IMU U5 shove window corrupted"));
}

void test_checking_for_a_motor_restart_without_the_replies_does_nothing() {
    sensing::_note_motor_restarts(nullptr, 3);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "No moteus replies to check for a restart"));
    sensing::_note_motor_restarts(nullptr, 0);  // none to check: fine
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "No moteus replies"));
}

void test_read_imu_returns_the_acceleration_and_the_latest_quaternion() {
    fake::imus[0].accel_mg[0] = 100;
    fake::imus[0].accel_mg[1] = -200;
    fake::imus[0].accel_mg[2] = 1000;
    fake::imus[0].quaternion = Quaternion{0.1f, 0.2f, 0.3f, 0.927f};
    fake::imus[0].other_samples_per_read = 3;  // read out and skipped
    fake::imus[0].rotation_samples_per_read = 2;
    TEST_ASSERT_TRUE(sensing::_read_imu(0));
    const sensing::ImuState& state = sensing::_imu_states[0];
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 100 * sensing::MPS2_PER_MG, state.accel[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, -200 * sensing::MPS2_PER_MG, state.accel[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, GRAVITY_MPS2, state.accel[2]);
    TEST_ASSERT_TRUE(state.quaternion.has_value());
    TEST_ASSERT_EQUAL_FLOAT(0.3f, (*state.quaternion)[2]);
    TEST_ASSERT_TRUE(fake::imus[0].fifo_tags.empty());  // the FIFO was emptied

    // A read with no new game rotation vector keeps the last one
    fake::imus[0].rotation_samples_per_read = 0;
    TEST_ASSERT_TRUE(sensing::_read_imu(0));
}

void test_read_imu_fails_if_any_read_does() {
    fake::imus[1].rotation_samples_per_read = 0;
    TEST_ASSERT_TRUE(sensing::_read_imu(1));  // a good read, with no game rotation vector yet: the caller's to check
    TEST_ASSERT_FALSE(sensing::_imu_states[1].quaternion.has_value());
    fake::imus[1].rotation_samples_per_read = 1;
    TEST_ASSERT_TRUE(sensing::_read_imu(1));
    fake::imus[1].accel_read_fails = true;
    TEST_ASSERT_FALSE(sensing::_read_imu(1));
    fake::imus[1].accel_read_fails = false;
    fake::imus[1].fifo_read_fails = true;
    TEST_ASSERT_FALSE(sensing::_read_imu(1));
}

void test_read_imu_empties_a_full_fifo_but_fails_on_a_level_past_it() {
    // FIFO_STATUS1/2's DIFF_FIFO is 9 bits: the FIFO level reads 511 at most
    TEST_ASSERT_EQUAL(511, sensing::IMU_FIFO_MAX_SAMPLES);
    fake::imus[0].backlog_samples = 510;
    fake::imus[0].rotation_samples_per_read = 1;
    TEST_ASSERT_TRUE(sensing::_read_imu(0));
    TEST_ASSERT_TRUE(fake::imus[0].fifo_tags.empty());
    TEST_ASSERT_EQUAL(0, fake::imus[0].fifo_tag_reads);  // a backlog, emptied unread
    fake::imus[0].other_samples_per_read = 511;
    TEST_ASSERT_FALSE(sensing::_read_imu(0));
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "IMU U5 FIFO level 512 is past its 511 samples"));
}

void test_read_imu_drains_up_to_a_backlog_and_empties_a_bigger_one_unread() {
    // What comes in over SHOVE_MAX_GAP_SEC is drained, about 2 ms a sample on I2C3. More means reads had stopped
    TEST_ASSERT_TRUE(sensing::IMU_FIFO_BACKLOG_SAMPLES >= sensing::SFLP_ODR_HZ * sensing::SHOVE_MAX_GAP_SEC);
    TEST_ASSERT_TRUE(sensing::_read_imu(0));  // a first game rotation vector
    fake::imus[0].rotation_samples_per_read = 0;
    fake::imus[0].backlog_samples = sensing::IMU_FIFO_BACKLOG_SAMPLES;
    const int tag_reads = fake::imus[0].fifo_tag_reads;
    TEST_ASSERT_TRUE(sensing::_read_imu(0));
    TEST_ASSERT_EQUAL(sensing::IMU_FIFO_BACKLOG_SAMPLES, fake::imus[0].fifo_tag_reads - tag_reads);
    TEST_ASSERT_TRUE(sensing::_imu_states[0].quaternion.has_value());
    TEST_ASSERT_FALSE(sensing::_imu_states[0].emptied_ms.has_value());

    fake::imus[0].fifo_modes.clear();
    fake::imus[0].backlog_samples = sensing::IMU_FIFO_BACKLOG_SAMPLES + 1;
    fake::now_ms = 5000;
    TEST_ASSERT_TRUE(sensing::_read_imu(0));
    TEST_ASSERT_EQUAL(tag_reads + sensing::IMU_FIFO_BACKLOG_SAMPLES, fake::imus[0].fifo_tag_reads);  // none read
    TEST_ASSERT_EQUAL(2, fake::imus[0].fifo_modes.size());
    TEST_ASSERT_EQUAL(LSM6DSV16X_BYPASS_MODE, fake::imus[0].fifo_modes[0]);  // empties it
    TEST_ASSERT_EQUAL(LSM6DSV16X_STREAM_MODE, fake::imus[0].fifo_modes[1]);  // and starts it again
    TEST_ASSERT_FALSE(sensing::_imu_states[0].quaternion.has_value());  // stale
    TEST_ASSERT_EQUAL_UINT32(5000, *sensing::_imu_states[0].emptied_ms);
    TEST_ASSERT_EQUAL(1, count_logs("DEBUG", "IMU U5 FIFO emptied"));
}

void test_read_imu_fails_if_emptying_a_backlog_does() {
    TEST_ASSERT_TRUE(sensing::_read_imu(0));
    fake::imus[0].backlog_samples = sensing::IMU_FIFO_MAX_SAMPLES;
    fake::imus[0].config_status = LSM6DSV16X_ERROR;  // FIFO_Set_Mode() fails
    TEST_ASSERT_FALSE(sensing::_read_imu(0));
}

void test_a_backlog_is_emptied_and_tilt_waits_for_a_fresh_game_rotation_vector() {
    init_sensing();
    sensing::reset_kneel_failure_checks();  // as zeroing starts, after the IMUs went unread since init
    for (fake::Imu& imu : fake::imus) {
        imu.backlog_samples = sensing::IMU_FIFO_MAX_SAMPLES;
        imu.rotation_samples_per_read = 0;  // none newer yet
        imu.fifo_modes.clear();
    }
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_tick(ControlMode::COMPRESSIONS));
    for (int index = 0; index < 2; index++) {
        TEST_ASSERT_EQUAL(2, fake::imus[index].fifo_modes.size());  // bypass, then stream
        TEST_ASSERT_FALSE(sensing::_imu_states[index].quaternion.has_value());
        // The stale game rotation vector isn't in the tilt baseline
        TEST_ASSERT_FALSE(sensing::_imu_states[index].tilt_baseline_start_ms.has_value());
    }
    // The next read's fresh one starts it
    for (fake::Imu& imu : fake::imus) {
        imu.rotation_samples_per_read = 1;
    }
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_tick(ControlMode::COMPRESSIONS));
    for (int index = 0; index < 2; index++) {
        TEST_ASSERT_TRUE(sensing::_imu_states[index].quaternion.has_value());
        TEST_ASSERT_TRUE(sensing::_imu_states[index].tilt_baseline_start_ms.has_value());
    }
}

void test_no_game_rotation_vector_within_the_timeout_after_a_backlog_is_the_imus_no_reply_error() {
    init_sensing();
    fake::imus[1].backlog_samples = sensing::IMU_FIFO_MAX_SAMPLES;
    fake::imus[1].rotation_samples_per_read = 0;
    // Emptied on the first tick, then IMU_FIRST_READ_TIMEOUT_MS without one: no tilt, but no error yet
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      read_for_ms(ControlMode::COMPRESSIONS, sensing::IMU_FIRST_READ_TIMEOUT_MS + TICK_MS));
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "gave no game rotation vector"));
    TEST_ASSERT_ERROR(ErrorCode::ERROR_IMU_U6_NO_REPLY, read_tick(ControlMode::COMPRESSIONS));
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "IMU U6 gave no game rotation vector within 200 ms of its FIFO being emptied"));
}

// --- Tilt detection ---

void test_up_is_the_worlds_z_in_the_imus_axes() {
    const Vec3 up = sensing::_up_from_quaternion({0.0f, 0.0f, 0.0f, 1.0f});  // no turn
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, up[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, up[1]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, up[2]);
    const Vec3 y_up = sensing::_up_from_quaternion(fake::quaternion_for_up({0.0f, 1.0f, 0.0f}));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, y_up[1]);
}

void test_up_ignores_the_heading_and_the_quaternions_sign() {
    const Vec3 tipped = {0.3f, 0.2f, 0.93f};
    const Vec3 expected = sensing::_up_from_quaternion(fake::quaternion_for_up(tipped));
    for (const float heading : {15.0f, -40.0f, 170.0f}) {
        Quaternion quaternion = fake::quaternion_for_up(tipped, heading);
        for (int sign = 0; sign < 2; sign++) {
            const Vec3 up = sensing::_up_from_quaternion(quaternion);
            for (int axis = 0; axis < 3; axis++) {
                TEST_ASSERT_FLOAT_WITHIN(1e-5f, expected[axis], up[axis]);
            }
            for (float& value : quaternion) {
                value = -value;
            }
        }
    }
}

void test_angle_between_two_vectors() {
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, sensing::_angle_deg({0.0f, 2.0f, 0.0f}, {0.0f, 5.0f, 0.0f}));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 90.0f, sensing::_angle_deg({3.0f, 0.0f, 0.0f}, {0.0f, 0.0f, 0.5f}));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 180.0f, sensing::_angle_deg({0.0f, 1.0f, 0.0f}, {0.0f, -7.0f, 0.0f}));
    // Accurate near 0, where acos isn't
    const float small = 0.01f * float(PI) / 180.0f;
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.01f, sensing::_angle_deg({0.0f, 1.0f, 0.0f}, {sinf(small), cosf(small), 0.0f}));
}

void test_angle_with_nan_is_nan() {
    TEST_ASSERT_FLOAT_IS_NAN(sensing::_angle_deg({NAN, 1.0f, 0.0f}, {0.0f, 1.0f, 0.0f}));
}

void test_tilt_baseline_is_the_average_of_the_first_reads() {
    sensing::ImuState state;
    uint32_t now_ms = 1000;
    // Leaning 2 degrees each way, read after read, for TILT_BASELINE_SEC: no tilt until it's taken
    float lean_sum = 0.0f;
    int reads = 0;
    for (uint32_t elapsed = 0; elapsed + TICK_MS < uint32_t(sensing::TILT_BASELINE_SEC * 1000.0f); elapsed += TICK_MS) {
        const float lean = (elapsed / TICK_MS) % 2 ? 2.0f : -2.0f;
        TEST_ASSERT_FALSE(sensing::_update_tilt(state, tilted_quaternion(lean), now_ms).has_value());
        lean_sum += lean;
        reads++;
        now_ms += TICK_MS;
    }
    // The read that completes it goes into it, and is compared with it: level, against the average of every read. An
    // odd number of leaning reads leaves one lean over, spread across them all
    const std::optional<float> tilt = sensing::_update_tilt(state, level_quaternion(), now_ms + TICK_MS);
    TEST_ASSERT_TRUE(tilt.has_value());
    TEST_ASSERT_FLOAT_WITHIN(0.01f, fabsf(lean_sum) / float(reads + 1), *tilt);
}

// A state whose baseline is a level frame
sensing::ImuState level_baseline_state(uint32_t& now_ms) {
    sensing::ImuState state;
    for (uint32_t elapsed = 0; elapsed <= uint32_t(sensing::TILT_BASELINE_SEC * 1000.0f); elapsed += TICK_MS) {
        sensing::_update_tilt(state, level_quaternion(), now_ms);
        now_ms += TICK_MS;
    }
    TEST_ASSERT_TRUE(state.tilt_baseline.has_value());
    return state;
}

void test_tilt_is_the_angle_in_any_direction_on_the_next_read() {
    uint32_t now_ms = 0;
    sensing::ImuState state = level_baseline_state(now_ms);
    // Each read on its own, no averaging
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.0f, *sensing::_update_tilt(state, tilted_quaternion(3.0f, 4.0f), now_ms));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 7.0f, *sensing::_update_tilt(state, tilted_quaternion(-7.0f), now_ms + 20));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 2.0f, *sensing::_update_tilt(state, tilted_quaternion(0.0f, -2.0f), now_ms + 40));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, *sensing::_update_tilt(state, level_quaternion(), now_ms + 60));
}

void test_heading_drift_doesnt_change_the_tilt() {
    // A frame placed on a slope, then the heading drifts
    uint32_t now_ms = 0;
    sensing::ImuState state;
    for (uint32_t elapsed = 0; elapsed <= uint32_t(sensing::TILT_BASELINE_SEC * 1000.0f); elapsed += TICK_MS) {
        sensing::_update_tilt(state, tilted_quaternion(6.0f, 0.0f, 0.0f), now_ms);
        now_ms += TICK_MS;
    }
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.0f, *sensing::_update_tilt(state, tilted_quaternion(6.0f, 0.0f, 90.0f), now_ms));
    // Leaning further, or sideways, still reads right with the heading drifted
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 3.0f, *sensing::_update_tilt(state, tilted_quaternion(9.0f, 0.0f, 120.0f), now_ms));
    const float sideways = sensing::_angle_deg(tilted_gravity(6.0f), tilted_gravity(6.0f, 4.0f));
    TEST_ASSERT_FLOAT_WITHIN(0.02f, sideways,
                             *sensing::_update_tilt(state, tilted_quaternion(6.0f, 4.0f, -75.0f), now_ms));
}

void test_tilt_works_with_a_z_down_world() {
    // A chip whose world has z down: every up flips, the angle between them doesn't
    const Vec3 level_up = imu_axes_from_device(LEVEL);
    const Vec3 tipped_up = imu_axes_from_device(tilted_gravity(4.0f, 3.0f));
    sensing::ImuState state;
    uint32_t now_ms = 0;
    for (uint32_t elapsed = 0; elapsed <= uint32_t(sensing::TILT_BASELINE_SEC * 1000.0f); elapsed += TICK_MS) {
        sensing::_update_tilt(state, fake::quaternion_for_up({-level_up[0], -level_up[1], -level_up[2]}), now_ms);
        now_ms += TICK_MS;
    }
    const std::optional<float> tilt =
        sensing::_update_tilt(state, fake::quaternion_for_up({-tipped_up[0], -tipped_up[1], -tipped_up[2]}), now_ms);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 5.0f, *tilt);
}

void test_a_nan_quaternion_reads_as_nan_tilt() {
    uint32_t now_ms = 0;
    sensing::ImuState state = level_baseline_state(now_ms);
    TEST_ASSERT_FLOAT_IS_NAN(*sensing::_update_tilt(state, {NAN, 0.0f, 0.0f, 1.0f}, now_ms));
}

void test_tilt_exceeded() {
    const SensorLimits limits = {5.0f};
    TEST_ASSERT_FALSE(sensing::_tilt_exceeded(limits, 5.0f));  // at the limit passes
    TEST_ASSERT_TRUE(sensing::_tilt_exceeded(limits, 5.01f));
    TEST_ASSERT_TRUE(sensing::_tilt_exceeded(limits, NAN));
    TEST_ASSERT_FALSE(sensing::_tilt_exceeded(limits, std::nullopt));  // no baseline yet
}

// --- read_sensors() ---

void test_read_sensors_is_normal_operation_within_limits_in_every_mode() {
    init_sensing();
    for (const ControlMode mode : {ControlMode::ZEROING, ControlMode::COMPRESSIONS, ControlMode::PAUSE_RETRACT}) {
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_for_ms(mode, 2000));
    }
}

void test_read_sensors_rejects_an_invalid_control_mode() {
    init_sensing();
    for (const ControlMode mode : {ControlMode::HOLD_POSITION, ControlMode::ABORT_RETRACT,
                                   static_cast<ControlMode>(42)}) {
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, sensing::read_sensors(mode));
    }
}

void test_read_sensors_detects_an_imu_failure_mid_operation() {
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        setUp();
        init_sensing();
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_tick(ControlMode::COMPRESSIONS));
        fake::imus[index].fifo_read_fails = true;
        TEST_ASSERT_ERROR(sensing::IMU_NO_REPLY_ERRORS[index], read_tick(ControlMode::COMPRESSIONS));
        char expected[32];
        snprintf(expected, sizeof(expected), "IMU %s read failed", sensing::IMU_NAMES[index]);
        TEST_ASSERT_EQUAL(1, count_logs("ERROR", expected));
    }
}

void test_tilt_limit_applies_in_every_direction_on_either_imu() {
    const float limit = sensing::COMPRESSION_LIMITS.tilt_deg;
    const float over = limit + CHECK_MARGIN_DEG;
    const float diagonal = (limit + CHECK_MARGIN_DEG) / sqrtf(2.0f);  // each under the limit, together over it
    const float leans[][2] = {{over, 0.0f}, {-over, 0.0f}, {0.0f, over}, {0.0f, -over}, {diagonal, diagonal},
                              {-diagonal, diagonal}};
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        for (const auto& lean : leans) {
            setUp();
            init_sensing();
            take_tilt_baseline();
            set_tilt(lean[0], lean[1], index);
            TEST_ASSERT_ERROR(KNEEL, read_tick(ControlMode::COMPRESSIONS));
            // Under it passes
            set_tilt(lean[0] * (limit - CHECK_MARGIN_DEG) / (limit + CHECK_MARGIN_DEG),
                     lean[1] * (limit - CHECK_MARGIN_DEG) / (limit + CHECK_MARGIN_DEG), index);
            TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_tick(ControlMode::COMPRESSIONS));
        }
    }
}

void test_tilt_limits_follow_the_control_mode() {
    const struct {
        ControlMode mode;
        float limit;
    } cases[] = {{ControlMode::ZEROING, sensing::ZEROING_LIMITS.tilt_deg},
                 {ControlMode::COMPRESSIONS, sensing::COMPRESSION_LIMITS.tilt_deg},
                 {ControlMode::PAUSE_RETRACT, sensing::COMPRESSION_LIMITS.tilt_deg}};
    for (const auto& c : cases) {
        setUp();
        init_sensing();
        take_tilt_baseline(c.mode);
        set_tilt(c.limit - CHECK_MARGIN_DEG);
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_tick(c.mode));
        set_tilt(c.limit + CHECK_MARGIN_DEG);
        TEST_ASSERT_ERROR(KNEEL, read_tick(c.mode));
    }
}

void test_tilt_is_measured_from_where_the_frame_was_placed() {
    // Placed on a sloped chest, 8 degrees over: that's the baseline, only further tipping counts
    init_sensing();
    set_tilt(8.0f);
    take_tilt_baseline();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_for_ms(ControlMode::COMPRESSIONS, 1000));
    set_tilt(8.0f + sensing::COMPRESSION_LIMITS.tilt_deg + CHECK_MARGIN_DEG);
    TEST_ASSERT_ERROR(KNEEL, read_tick(ControlMode::COMPRESSIONS));
    // Back to where it was placed passes again
    set_tilt(8.0f);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_tick(ControlMode::COMPRESSIONS));
}

void test_tilt_comes_from_the_quaternion_not_the_accelerometer() {
    // Compression-sized shaking in the accelerometer (a read ~10 degrees off) with the quaternion level: no tilt
    init_sensing();
    take_tilt_baseline();
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        fake::imus[index].quaternion = level_quaternion();
    }
    for (int tick = 0; tick < 50; tick++) {
        const Vec3 shaken = tilted_gravity(tick % 5 == 0 ? 10.0f : 0.0f);
        for (int index = 0; index < sensing::IMU_COUNT; index++) {
            set_imu_accel(index, shaken, false);
        }
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_tick(ControlMode::COMPRESSIONS));
    }
}

// --- Shove ---

// Every IMU's accelerometer reads gravity plus a push (m/s^2 along device_x and device_z), its quaternion level
void set_push(float along_x, float along_z = 0.0f) {
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        fake::imus[index].quaternion = level_quaternion();
        set_imu_accel(index, {along_x, GRAVITY_MPS2, along_z}, false);
    }
}

std::optional<Shove> latest_shove(int index = 0) {
    return sensing::_shove_mps2(sensing::_imu_states[index]);
}

void test_no_shove_while_the_tilt_baseline_is_taken() {
    init_sensing();
    set_push(5.0f);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_for_ms(ControlMode::COMPRESSIONS, 500));
    TEST_ASSERT_FALSE(latest_shove().has_value());
}

void test_a_still_frame_has_no_shove() {
    init_sensing();
    take_tilt_baseline();
    read_for_ms(ControlMode::COMPRESSIONS, 2000);
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, (*latest_shove(index))[0]);
        TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.0f, (*latest_shove(index))[1]);
    }
}

void test_a_shove_reads_the_push_then_the_stop() {
    init_sensing();
    take_tilt_baseline();
    read_for_ms(ControlMode::COMPRESSIONS, 2000);

    // Pushed toward end A for 0.2 s: positive along device_x, past the limit
    set_push(3.0f);
    read_for_ms(ControlMode::COMPRESSIONS, 200);
    TEST_ASSERT_TRUE((*latest_shove())[0] > sensing::COMPRESSION_LIMITS.shove_x_mps2);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, (*latest_shove())[1]);
    // Its stop: negative, past it
    set_push(-3.0f);
    read_for_ms(ControlMode::COMPRESSIONS, 200);
    TEST_ASSERT_TRUE((*latest_shove())[0] < -sensing::COMPRESSION_LIMITS.shove_x_mps2);
    // Still again: back to nothing once the push is out of the window
    set_push(0.0f);
    read_for_ms(ControlMode::COMPRESSIONS, 2000);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, (*latest_shove())[0]);
}

void test_a_shove_across_the_body_reads_along_device_z() {
    init_sensing();
    take_tilt_baseline();
    set_push(0.0f, -3.0f);
    read_for_ms(ControlMode::COMPRESSIONS, 200);
    TEST_ASSERT_TRUE((*latest_shove())[1] < -sensing::COMPRESSION_LIMITS.shove_z_mps2);
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.0f, (*latest_shove())[0]);
}

void test_a_slow_lean_is_not_a_shove() {
    // Leaning 8 degrees over a second, accelerometer and quaternion together
    init_sensing();
    take_tilt_baseline();
    read_for_ms(ControlMode::COMPRESSIONS, 2000);
    for (int tick = 0; tick <= 50; tick++) {
        set_tilt(8.0f * tick / 50.0f);
        read_tick(ControlMode::COMPRESSIONS);
        TEST_ASSERT_TRUE(fabsf((*latest_shove())[0]) < 0.8f);
    }
}

void test_a_shove_doesnt_move_the_tilt() {
    init_sensing();
    take_tilt_baseline();
    set_push(6.0f, 6.0f);
    read_for_ms(ControlMode::COMPRESSIONS, 200);
    TEST_ASSERT_FALSE(sensing::_imu_states[0].tilt_check_failing);
    TEST_ASSERT_TRUE(sensing::_imu_states[0].shove_check_failing);
}

void test_the_shove_average_carries_on_across_a_wait_between_reads() {
    init_sensing();
    take_tilt_baseline();
    read_for_ms(ControlMode::COMPRESSIONS, 2000);
    const sensing::ImuState& state = sensing::_imu_states[0];
    const float clock_before = state.shove_clock;
    const size_t count_before = state.shove_count;

    fake::now_ms += 2000;  // a 2 s wait with no reads (e.g. a pause)
    read_tick(ControlMode::COMPRESSIONS);
    // The shove's clock only moved SHOVE_MAX_GAP_SEC (plus the tick), so most of the window's reads are still in it
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, clock_before + sensing::SHOVE_MAX_GAP_SEC, state.shove_clock);
    TEST_ASSERT_TRUE(state.shove_count > count_before / 2);
}

void test_shove_limits_apply_both_ways_along_both_axes() {
    const SensorLimits limits = {5.0f, 2.0f, 1.5f};
    for (const Shove shove : {Shove{2.1f, 0.0f}, Shove{-2.1f, 0.0f}, Shove{0.0f, 1.6f}, Shove{0.0f, -1.6f},
                              Shove{NAN, 0.0f}, Shove{0.0f, NAN}}) {
        TEST_ASSERT_TRUE(sensing::_shove_detected(limits, shove));
    }
    TEST_ASSERT_FALSE(sensing::_shove_detected(limits, Shove{1.9f, -1.4f}));
    TEST_ASSERT_FALSE(sensing::_shove_detected(limits, Shove{2.0f, 1.5f}));  // at the limits passes
    TEST_ASSERT_FALSE(sensing::_shove_detected(limits, std::nullopt));
    // Without shove limits the check is off
    TEST_ASSERT_FALSE(sensing::_shove_detected(SensorLimits{5.0f}, Shove{1000.0f, -1000.0f}));
}

void test_reset_kneel_failure_checks_starts_over() {
    init_sensing();
    take_tilt_baseline();
    read_for_ms(ControlMode::COMPRESSIONS, 1000);
    set_tilt(15.0f);
    TEST_ASSERT_ERROR(KNEEL, read_tick(ControlMode::COMPRESSIONS));

    // A new placement: no tilt or shove until the new baseline, which is the frame as it now sits
    sensing::reset_kneel_failure_checks();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_tick(ControlMode::COMPRESSIONS));
    TEST_ASSERT_FALSE(latest_shove().has_value());
    take_tilt_baseline();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_for_ms(ControlMode::COMPRESSIONS, 1000));
    TEST_ASSERT_TRUE(latest_shove().has_value());
}

void test_read_sensors_reports_a_shove_and_logs_each_change_once() {
    init_sensing();
    take_tilt_baseline();
    read_for_ms(ControlMode::COMPRESSIONS, 2000);
    fake::console.clear();

    set_push(3.0f);
    TEST_ASSERT_ERROR(KNEEL, read_for_ms(ControlMode::COMPRESSIONS, 200));
    set_push(-3.0f);
    TEST_ASSERT_ERROR(KNEEL, read_for_ms(ControlMode::COMPRESSIONS, 200));
    set_push(0.0f);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_for_ms(ControlMode::COMPRESSIONS, 2000));

    // Each IMU: one line when the shove check starts failing and one when it passes again, for the push and again for
    // its stop (the shove passes through zero between them, as the frame stops speeding up). Not a line per read. The
    // tilt check never fails
    const char* failing_level = sensing::KNEEL_FAILURE_ENFORCED ? "ERROR" : "WARNING";
    TEST_ASSERT_EQUAL(2, count_logs(failing_level, "IMU U5 shove check"));
    TEST_ASSERT_EQUAL(2, count_logs(failing_level, "IMU U6 shove check"));
    TEST_ASSERT_EQUAL(4, count_logs("INFO", "shove check passing again"));
    TEST_ASSERT_EQUAL(0, count_logs(failing_level, "tilt check"));
}

void test_tilt_check_logs_each_change_once_and_again_after_a_reset() {
    init_sensing();
    take_tilt_baseline();
    fake::console.clear();
    const char* failing_level = sensing::KNEEL_FAILURE_ENFORCED ? "ERROR" : "WARNING";

    set_tilt(10.0f, 0.0f, 1);
    TEST_ASSERT_ERROR(KNEEL, read_for_ms(ControlMode::COMPRESSIONS, 500));
    TEST_ASSERT_EQUAL(1, count_logs(failing_level, "IMU U6 tilt check"));
    TEST_ASSERT_EQUAL(0, count_logs(failing_level, "IMU U5"));
    set_tilt(0.0f, 0.0f, 1);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_for_ms(ControlMode::COMPRESSIONS, 500));
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "IMU U6 tilt check passing again"));

    // After a new placement, the next failure is logged again
    sensing::reset_kneel_failure_checks();
    take_tilt_baseline();
    set_tilt(10.0f, 0.0f, 1);
    TEST_ASSERT_ERROR(KNEEL, read_tick(ControlMode::COMPRESSIONS));
    TEST_ASSERT_EQUAL(2, count_logs(failing_level, "IMU U6 tilt check"));
}

void test_a_tilt_and_a_shove_on_the_same_read_log_both_checks() {
    init_sensing();
    take_tilt_baseline();
    read_for_ms(ControlMode::COMPRESSIONS, 2000);
    fake::console.clear();
    // Tipped (quaternion) and pushed (accelerometer) at once
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        fake::imus[index].quaternion = tilted_quaternion(10.0f);
    }
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        set_imu_accel(index, {4.0f, GRAVITY_MPS2, 0.0f}, false);
    }
    TEST_ASSERT_ERROR(KNEEL, read_for_ms(ControlMode::COMPRESSIONS, 200));
    const char* failing_level = sensing::KNEEL_FAILURE_ENFORCED ? "ERROR" : "WARNING";
    TEST_ASSERT_EQUAL(2, count_logs(failing_level, "tilt check"));
    TEST_ASSERT_EQUAL(2, count_logs(failing_level, "shove check"));
}

// --- Chest contact (motor current during the zeroing descent) ---

void test_chest_contact_not_detected_before_detection_starts() {
    init_sensing();
    run_current(30.0f, 2000);
    TEST_ASSERT_FALSE(contact());
}

void test_chest_contact_ignores_settling_and_compares_to_the_baseline_average() {
    start_descent(20.0f);  // a 20 A settling transient
    // The window alternating 1.5 and 0.5 A: the baseline is their average
    TEST_ASSERT_FALSE(run_current_reading([](uint32_t ms) { return (ms / motor::COMMAND_PERIOD_MS) % 2 ? 1.5f : 0.5f; },
                                          fake::now_ms, uint32_t(sensing::CONTACT_BASELINE_SEC * 1000.0f) + 20));
    TEST_ASSERT_TRUE(sensing::_contact_baseline_a.has_value());
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 1.0f, *sensing::_contact_baseline_a);
}

void test_chest_contact_baseline_is_signed_so_dips_below_zero_lower_it() {
    // Regression for the |q current| baseline: the ripple dips below 0 A, and taking the magnitude turned the dips into
    // more current. Signed, +1.6 and -0.4 A average 0.6 A (their magnitudes would average 1.0)
    start_descent(20.0f);
    run_current_reading([](uint32_t ms) { return (ms / motor::COMMAND_PERIOD_MS) % 2 ? 1.6f : -0.4f; }, fake::now_ms,
                        uint32_t(sensing::CONTACT_BASELINE_SEC * 1000.0f) + 20);
    TEST_ASSERT_TRUE(sensing::_contact_baseline_a.has_value());
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.6f, *sensing::_contact_baseline_a);
}

void test_chest_contact_baseline_covers_one_motor_revolution() {
    // The window is one revolution at the descent speed, so a ripple that repeats every revolution averages out
    const float revolution_sec = 1.0f / (sensing::CONTACT_ROTATIONS_PER_M * motor::ZEROING_DESCENT_VELOCITY_MPS);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, revolution_sec, sensing::CONTACT_BASELINE_SEC);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 0.635f, sensing::CONTACT_BASELINE_SEC);  // 12.7 mm at 2 cm/s
    // Every reply of it is summed, though it's as long as the motor's reply history: reads every tick, the first replies
    // of the window at 0.5 A and the rest at 1.0 A
    start_descent(20.0f);
    const uint32_t start_ms = fake::now_ms;
    run_current_reading([](uint32_t ms) { return ms < 5 * motor::COMMAND_PERIOD_MS ? 0.5f : 1.0f; }, start_ms,
                        uint32_t(sensing::CONTACT_BASELINE_SEC * 1000.0f) + 20);
    TEST_ASSERT_TRUE(sensing::_contact_baseline_a.has_value());
    const int replies = sensing::_baseline_count;
    TEST_ASSERT_TRUE(replies >= int(sensing::CONTACT_BASELINE_SEC * 1000.0f / motor::COMMAND_PERIOD_MS) - 1);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, (5 * 0.5f + (replies - 5) * 1.0f) / replies, *sensing::_contact_baseline_a);
}

void test_chest_contact_ignores_the_measured_free_running_ripple() {
    // A model of the ripple test_27 measured in air (measured_ripple_a()), through the baseline window and 3 s of
    // descent, read every tick: never contact. Also with the ripple 20% bigger than measured
    for (const float amplitude_a : {0.7f, 0.84f}) {
        setUp();
        start_descent(20.0f);
        const uint32_t start_ms = fake::now_ms;
        const auto ripple = [amplitude_a](uint32_t ms) { return measured_ripple_a(ms, amplitude_a); };
        TEST_ASSERT_FALSE(run_current_reading(ripple, start_ms, uint32_t(sensing::CONTACT_BASELINE_SEC * 1000.0f) + 3000));
        TEST_ASSERT_TRUE(sensing::_contact_baseline_a.has_value());
        TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.7f, *sensing::_contact_baseline_a);
    }
    TEST_ASSERT_EQUAL(0, count_logs("INFO", "Chest contact"));
}

void test_chest_contact_finds_a_sustained_rise_within_the_average_and_run() {
    // A rise of twice the threshold is over it once half the average holds it, and found CONTACT_SPIKE_SAMPLES - 1
    // replies later: within CONTACT_AVERAGE_REPLIES + CONTACT_SPIKE_SAMPLES - 1 replies of the rise, at most
    start_descent_with_baseline(1.0f);
    run_current(1.0f, sensing::CONTACT_AVERAGE_REPLIES * motor::COMMAND_PERIOD_MS);  // a full average at the baseline
    const float pressing = 1.0f + 2.0f * sensing::CONTACT_THRESHOLD_A;
    const int first_over = sensing::CONTACT_AVERAGE_REPLIES / 2 + 1;
    run_current(pressing, (first_over + sensing::CONTACT_SPIKE_SAMPLES - 2) * motor::COMMAND_PERIOD_MS);
    TEST_ASSERT_FALSE(contact());
    run_current(pressing, motor::COMMAND_PERIOD_MS);
    TEST_ASSERT_TRUE(contact());
    TEST_ASSERT_TRUE(first_over + sensing::CONTACT_SPIKE_SAMPLES - 1 <=
                     sensing::CONTACT_AVERAGE_REPLIES + sensing::CONTACT_SPIKE_SAMPLES - 1);
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Chest contact"));
}

void test_chest_contact_short_spike_no_longer_counts() {
    // Regression: CONTACT_SPIKE_SAMPLES replies over the threshold used to be contact. Averaged, they aren't
    start_descent_with_baseline(1.0f);
    run_current(1.0f + 2.0f * sensing::CONTACT_THRESHOLD_A, sensing::CONTACT_SPIKE_SAMPLES * motor::COMMAND_PERIOD_MS);
    run_current(1.0f, 200);
    TEST_ASSERT_FALSE(contact());
}

void test_chest_contact_never_counts_braking() {
    // A negative push current is the motor holding the plunger back: however big, never contact (its magnitude was)
    start_descent_with_baseline(1.0f);
    run_current(-10.0f, 300);
    TEST_ASSERT_FALSE(contact());
}

void test_chest_contact_uses_every_kept_sample() {
    // A rise that's over by the time of the read still counts
    start_descent_with_baseline(1.0f);
    run_current(3.0f, (sensing::CONTACT_AVERAGE_REPLIES + sensing::CONTACT_SPIKE_SAMPLES) * motor::COMMAND_PERIOD_MS);
    run_current(1.0f, 200);
    TEST_ASSERT_TRUE(contact());
}

void test_chest_contact_only_counts_samples_after_detection_starts() {
    init_sensing();
    run_current(30.0f, 300);  // before the descent
    sensing::init_contact_detection();
    // The settling time passes with no replies at all, then the baseline at 1 A
    fake::moteus.replying = false;
    run_motor_ms(uint32_t(sensing::CONTACT_SETTLE_SEC * 1000.0f));
    fake::moteus.replying = true;
    run_current(1.0f, uint32_t(sensing::CONTACT_BASELINE_SEC * 1000.0f) + 20);
    TEST_ASSERT_FALSE(contact());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, *sensing::_contact_baseline_a);
}

void test_chest_contact_never_detected_without_a_baseline() {
    // No replies during the baseline window: nothing to compare against, even with a rise later
    init_sensing();
    sensing::init_contact_detection();
    fake::moteus.replying = false;
    run_motor_ms(uint32_t((sensing::CONTACT_SETTLE_SEC + sensing::CONTACT_BASELINE_SEC) * 1000.0f) + 5);
    fake::moteus.replying = true;
    run_current(10.0f, 200);
    TEST_ASSERT_FALSE(contact());
    TEST_ASSERT_FALSE(sensing::_contact_baseline_a.has_value());
}

void test_chest_contact_stays_reported_until_detection_restarts() {
    start_descent_with_baseline(1.0f);
    run_current(3.0f, 150);
    TEST_ASSERT_TRUE(contact());
    run_current(3.0f, 100);
    TEST_ASSERT_TRUE(contact());
    // A new descent forgets it, and everything summed for its baseline
    sensing::init_contact_detection();
    TEST_ASSERT_FALSE(contact());
    TEST_ASSERT_FALSE(sensing::_contact_baseline_a.has_value());
    TEST_ASSERT_EQUAL(0, sensing::_baseline_count);
}

void test_chest_contact_ignores_a_motor_restart_after_the_baseline() {
    // A stalled main loop trips the moteus's watchdog: it replies in position timeout until motor.cpp's stop, and the
    // next command starts the descent again from rest, with a current spike
    start_descent_with_baseline(1.0f);
    run_current(1.0f, 200);
    fake::moteus.mode = motor::MODE_POSITION_TIMEOUT;
    const uint32_t restart_ms = fake::now_ms;
    run_current(3.0f, 150);
    TEST_ASSERT_FALSE(contact());
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "the motor restarted"));
    // Still ignored once the restart's replies have left the motor's history, while the spike's are still in it
    const uint32_t history_ms = motor::STATE_HISTORY_LENGTH * motor::COMMAND_PERIOD_MS;
    run_current(1.0f, restart_ms + history_ms + 60 - fake::now_ms);
    TEST_ASSERT_FALSE(contact());
    // The baseline is kept, and a rise after the settling counts
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 1.0f, *sensing::_contact_baseline_a);
    run_current(3.0f, (sensing::CONTACT_AVERAGE_REPLIES + sensing::CONTACT_SPIKE_SAMPLES) * motor::COMMAND_PERIOD_MS);
    TEST_ASSERT_TRUE(contact());
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "the motor restarted"));
}

void test_chest_contact_starts_over_after_a_motor_restart_before_the_baseline() {
    start_descent(20.0f);
    run_current(1.0f, 200);  // into the baseline window, read as main.cpp does
    TEST_ASSERT_FALSE(contact());
    fake::moteus.mode = motor::MODE_POSITION_TIMEOUT;
    run_current(5.0f, 100);  // the restart's spike
    TEST_ASSERT_FALSE(contact());
    // The settling and the baseline window again, from the restart: neither the 1 A before it nor the spike counts
    run_current(2.0f, uint32_t((sensing::CONTACT_SETTLE_SEC + sensing::CONTACT_BASELINE_SEC) * 1000.0f));
    TEST_ASSERT_FALSE(contact());
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 2.0f, *sensing::_contact_baseline_a);
    run_current(2.0f + 2.0f * sensing::CONTACT_THRESHOLD_A,
                (sensing::CONTACT_AVERAGE_REPLIES + sensing::CONTACT_SPIKE_SAMPLES) * motor::COMMAND_PERIOD_MS);
    TEST_ASSERT_TRUE(contact());
}

void test_chest_contact_average_restarts_after_a_motor_restart() {
    // Replies over the threshold on either side of the restart's settling don't add up to an average
    start_descent_with_baseline(1.0f);
    const float pressing = 1.0f + 2.0f * sensing::CONTACT_THRESHOLD_A;
    run_current(pressing, (sensing::CONTACT_AVERAGE_REPLIES - 1) * motor::COMMAND_PERIOD_MS);
    fake::moteus.mode = motor::MODE_POSITION_TIMEOUT;
    run_current(pressing, uint32_t(sensing::CONTACT_SETTLE_SEC * 1000.0f) + 3 * motor::COMMAND_PERIOD_MS);
    // Just after the settling: still short of a full average (this read also notes the restart)
    TEST_ASSERT_FALSE(contact());
    // From the end of the settling, a full average and a run take CONTACT_AVERAGE_REPLIES + CONTACT_SPIKE_SAMPLES - 1
    // replies: not found before, read after every reply
    const uint32_t settled_ms = sensing::_contact_settled_ms;
    const uint32_t needed = sensing::CONTACT_AVERAGE_REPLIES + sensing::CONTACT_SPIKE_SAMPLES - 1;
    while (fake::now_ms + motor::COMMAND_PERIOD_MS < settled_ms + needed * motor::COMMAND_PERIOD_MS) {
        run_current(pressing, motor::COMMAND_PERIOD_MS);
        TEST_ASSERT_FALSE(contact());
    }
    run_current(pressing, 3 * motor::COMMAND_PERIOD_MS);
    TEST_ASSERT_TRUE(contact());
}

void test_read_sensors_reports_contact_only_while_zeroing_and_not_over_a_kneel_failure() {
    start_descent_with_baseline(1.0f);
    run_current(3.0f, 150);
    // Outside zeroing, contact is ignored
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::read_sensors(ControlMode::COMPRESSIONS));
    TEST_ASSERT_ERROR(ErrorCode::ZEROING_FINISHED, sensing::read_sensors(ControlMode::ZEROING));

    // Tipped past the limit too: an enforced kneel failure wins, so contact on the same read can't hide it. While the
    // checks only print, the contact goes through
    take_tilt_baseline(ControlMode::COMPRESSIONS);
    set_tilt(sensing::ZEROING_LIMITS.tilt_deg + 5.0f);
    TEST_ASSERT_ERROR(sensing::KNEEL_FAILURE_ENFORCED ? KNEEL : ErrorCode::ZEROING_FINISHED,
                      sensing::read_sensors(ControlMode::ZEROING));
    TEST_ASSERT_TRUE(sensing::_imu_states[0].tilt_check_failing);
}

// --- push_current_a(), find_contact(): the maths, with the constants varied ---

void test_push_current_follows_the_gear_trains_direction() {
    TEST_ASSERT_EQUAL_FLOAT(1.2f, sensing::push_current_a(1.2f, 78.74f));
    TEST_ASSERT_EQUAL_FLOAT(-1.2f, sensing::push_current_a(1.2f, -78.74f));  // the motor reversed (motor.h)
    TEST_ASSERT_EQUAL_FLOAT(0.5f, sensing::push_current_a(-0.5f, -1.0f));
    TEST_ASSERT_EQUAL_FLOAT(sensing::push_current_a(0.3f, motor::BLDC_ROTATIONS_PER_M) * (motor::BLDC_ROTATIONS_PER_M < 0.0f ? -1.0f : 1.0f), 0.3f);
    for (const float bad : {NAN, INFINITY, -INFINITY}) {
        TEST_ASSERT_TRUE(std::isnan(sensing::push_current_a(bad, 78.74f)));
        TEST_ASSERT_TRUE(std::isnan(sensing::push_current_a(1.0f, bad)));
    }
    TEST_ASSERT_TRUE(std::isnan(sensing::push_current_a(1.0f, 0.0f)));
}

// find_contact() on values at baseline 0 that step to rise at index step, with settings
std::optional<sensing::ContactFound> find_step(float rise, size_t step, size_t count, const sensing::ContactSettings& settings) {
    float values[200] = {};
    TEST_ASSERT_TRUE(count <= 200);
    for (size_t i = 0; i < count; i++) {
        values[i] = i < step ? 0.0f : rise;
    }
    const auto result = sensing::find_contact(values, count, 0.0f, settings);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, result.first);
    return result.second;
}

void test_find_contact_counts_averages_in_a_row_for_any_settings() {
    const sensing::ContactSettings cases[] = {
        sensing::CONTACT_SETTINGS, {0.5f, 1, 1}, {0.8f, 4, 2}, {1.5f, sensing::CONTACT_AVERAGE_MAX_REPLIES, 5},
        {0.1f, 2, 10}};
    for (const sensing::ContactSettings& settings : cases) {
        // A step of twice the threshold: an average is over it once more than half of it holds the step
        const size_t step = 40;
        const size_t first_over = size_t(settings.average_replies / 2 + 1);
        const size_t found_at = step + first_over - 1 + size_t(settings.spike_samples) - 1;
        const auto found = find_step(2.0f * settings.threshold_a, step, found_at + 5, settings);
        TEST_ASSERT_TRUE(found.has_value());
        TEST_ASSERT_EQUAL_UINT32(found_at, found->index);
        // One value short of the run: none
        TEST_ASSERT_FALSE(find_step(2.0f * settings.threshold_a, step, found_at, settings).has_value());
    }
}

void test_find_contact_at_the_threshold_is_not_over_it() {
    for (const float threshold : {0.25f, 0.5f, 0.8f, 2.0f}) {
        const sensing::ContactSettings settings = {threshold, 4, 2};
        TEST_ASSERT_FALSE(find_step(threshold, 0, 50, settings).has_value());
        TEST_ASSERT_TRUE(find_step(threshold * 1.01f, 0, 50, settings).has_value());
    }
}

void test_find_contact_nan_starts_the_average_over() {
    const sensing::ContactSettings settings = {0.5f, 3, 1};
    const float split[] = {1.0f, 1.0f, NAN, 1.0f, 1.0f};
    TEST_ASSERT_FALSE(sensing::find_contact(split, 5, 0.0f, settings).second.has_value());
    const float whole[] = {1.0f, 1.0f, NAN, 1.0f, 1.0f, 1.0f};
    const auto found = sensing::find_contact(whole, 6, 0.0f, settings).second;
    TEST_ASSERT_TRUE(found.has_value());
    TEST_ASSERT_EQUAL_UINT32(5, found->index);
    TEST_ASSERT_EQUAL_FLOAT(1.0f, found->average_a);
    // Finite values too big to add up count as untrusted, not as contact
    const float huge[] = {3e38f, 3e38f, 3e38f, 3e38f};
    TEST_ASSERT_FALSE(sensing::find_contact(huge, 4, 0.0f, {0.5f, 2, 1}).second.has_value());
}

void test_find_contact_refuses_invalid_arguments() {
    const float values[] = {1.0f, 2.0f};
    const sensing::ContactSettings bad_settings[] = {
        {0.0f, 3, 1}, {-0.5f, 3, 1}, {NAN, 3, 1}, {INFINITY, 3, 1}, {0.5f, 0, 1},
        {0.5f, sensing::CONTACT_AVERAGE_MAX_REPLIES + 1, 1}, {0.5f, 3, 0}};
    for (const sensing::ContactSettings& settings : bad_settings) {
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, sensing::find_contact(values, 2, 0.0f, settings).first);
    }
    TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, sensing::find_contact(nullptr, 2, 0.0f, sensing::CONTACT_SETTINGS).first);
    TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, sensing::find_contact(values, 2, NAN, sensing::CONTACT_SETTINGS).first);
    // Nothing to look at is fine
    const auto empty = sensing::find_contact(values, 0, 0.0f, sensing::CONTACT_SETTINGS);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, empty.first);
    TEST_ASSERT_FALSE(empty.second.has_value());
}

void test_find_contact_needs_the_average_on_the_measured_current() {
    // The current test_27 recorded in air (measured_air_current.h): its first replies are the baseline window, the rest
    // what's compared. Single replies, as the detector compared them with the old 0.5 A threshold, find contact there.
    // Averaged, they don't, at the built-in threshold or lower ones
    const size_t window = size_t(sensing::CONTACT_BASELINE_SEC * 1000.0f / motor::COMMAND_PERIOD_MS);
    float baseline = 0.0f;
    for (size_t i = 0; i < window; i++) {
        baseline += MEASURED_AIR_CURRENT_A[i];
    }
    baseline /= window;
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.68f, baseline);
    const float* compared = MEASURED_AIR_CURRENT_A + window;
    const size_t count = MEASURED_AIR_CURRENT_COUNT - window;
    const sensing::ContactSettings single = {0.5f, 1, sensing::CONTACT_SPIKE_SAMPLES};
    TEST_ASSERT_TRUE(sensing::find_contact(compared, count, baseline, single).second.has_value());
    for (const float threshold : {sensing::CONTACT_THRESHOLD_A, 0.5f, 0.3f}) {
        const sensing::ContactSettings averaged = {threshold, sensing::CONTACT_AVERAGE_REPLIES,
                                                   sensing::CONTACT_SPIKE_SAMPLES};
        TEST_ASSERT_FALSE(sensing::find_contact(compared, count, baseline, averaged).second.has_value());
    }
}

void test_chest_contact_ignores_the_recorded_free_running_current() {
    // The same recording, fed to the fake moteus one reply at a time from the end of the settling, read every tick
    start_descent(20.0f);
    const auto recorded = [](uint32_t ms) {
        const size_t index = ms / motor::COMMAND_PERIOD_MS;
        return MEASURED_AIR_CURRENT_A[index < MEASURED_AIR_CURRENT_COUNT ? index : MEASURED_AIR_CURRENT_COUNT - 1];
    };
    TEST_ASSERT_FALSE(run_current_reading(recorded, fake::now_ms,
                                          uint32_t(MEASURED_AIR_CURRENT_COUNT * motor::COMMAND_PERIOD_MS)));
    TEST_ASSERT_TRUE(sensing::_contact_baseline_a.has_value());
    TEST_ASSERT_FLOAT_WITHIN(0.05f, 0.68f, *sensing::_contact_baseline_a);
    TEST_ASSERT_EQUAL(0, count_logs("INFO", "Chest contact"));
}

void test_contact_average_is_two_ripple_cycles() {
    // 9 replies at the 2 cm/s descent: 90 ms, against a 45 ms ripple cycle
    const float cycle_ms = 1000.0f * sensing::CONTACT_BASELINE_SEC / sensing::CONTACT_RIPPLE_PER_REVOLUTION;
    TEST_ASSERT_EQUAL(9, sensing::CONTACT_AVERAGE_REPLIES);
    TEST_ASSERT_INT_WITHIN(1, int(2.0f * cycle_ms / motor::COMMAND_PERIOD_MS), sensing::CONTACT_AVERAGE_REPLIES);
    // Room in the motor's history for a whole run, twice over
    TEST_ASSERT_TRUE(2 * (sensing::CONTACT_AVERAGE_REPLIES + sensing::CONTACT_SPIKE_SAMPLES) <=
                     int(motor::STATE_HISTORY_LENGTH));
}

// --- Rotary encoder, battery (through the PMM), hinges ---

void test_zero_position_captures_the_current_position() {
    fake::moteus.position = 2.0f;
    init_sensing();
    fake::moteus.position = -1.25f;
    run_motor_ms(motor::COMMAND_PERIOD_MS + 1);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::zero_position());
    TEST_ASSERT_EQUAL_FLOAT(-1.25f, sensing::get_rotary_zero_position());
    TEST_ASSERT_EQUAL_FLOAT(2.0f, sensing::get_rotary_absolute_zero_position());  // kept
}

void test_zero_position_fails_without_a_motor_reply() {
    fake::moteus.replying = false;
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, motor::init());
    TEST_ASSERT_ERROR(ErrorCode::ERROR_MOTOR_NO_REPLY, sensing::zero_position());
}

// The PMM up on sensing's I2C3, as main starts it, with the battery reading volts
void init_pmm_with_battery_at(float volts, bool wall_connected = true) {
    set_healthy_pmm(wall_connected);
    fake::smbus.words[pmm35::BATTERY][pmm35::BATTERY_VOLTAGE] = static_cast<uint16_t>(lroundf(volts * 1000.0f));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, pmm::init(sensing::get_i2c3_bus()));
}

void test_battery_check_reads_the_batterys_voltage_through_the_pmm() {
    const float threshold = sensing::BATTERY_THRESHOLD_V;
    const struct {
        float volts;
        ErrorCode expected;
    } cases[] = {{27.0f, ErrorCode::NORMAL_OPERATION},
                 {threshold, ErrorCode::NORMAL_OPERATION},
                 {threshold - 0.1f, ErrorCode::ERROR_BATTERY_LOW},
                 {0.0f, ErrorCode::ERROR_BATTERY_LOW}};
    for (const auto& c : cases) {
        setUp();
        init_pmm_with_battery_at(c.volts);
        TEST_ASSERT_ERROR(c.expected, sensing::battery_check());
    }
    // Not the moteus's voltage
    setUp();
    fake::moteus.voltage = 10.0f;
    init_motor_following();
    init_pmm_with_battery_at(27.0f);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::battery_check());
}

void test_battery_check_without_a_battery_reading_is_a_battery_failure() {
    // Before pmm::init()
    set_healthy_pmm();
    TEST_ASSERT_ERROR(ErrorCode::ERROR_BATTERY_NO_REPLY, sensing::battery_check());
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Battery voltage unknown"));

    // The battery gone silent long enough for its reading to go stale
    setUp();
    init_pmm_with_battery_at(27.0f);
    fake::smbus.status[pmm35::BATTERY] = 3;
    run_pmm_ms(pmm::VALUE_STALE_MS + 1);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_BATTERY_NO_REPLY, sensing::battery_check());
}

void test_get_battery_voltage_follows_the_batterys_reading_through_the_pmm() {
    // Not the moteus's voltage
    fake::moteus.voltage = 10.0f;
    init_motor_following();
    init_pmm_with_battery_at(27.0f);
    std::pair<ErrorCode, float> result = sensing::get_battery_voltage();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, result.first);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 27.0f, result.second);

    // A new reading, once the PMM polls it (well inside VALUE_STALE_MS)
    fake::smbus.words[pmm35::BATTERY][pmm35::BATTERY_VOLTAGE] = 26480;
    run_pmm_ms(pmm::VALUE_STALE_MS / 2);
    result = sensing::get_battery_voltage();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, result.first);
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 26.48f, result.second);
}

void test_get_battery_voltage_without_a_battery_reading_is_a_battery_failure() {
    // Before pmm::init()
    set_healthy_pmm();
    std::pair<ErrorCode, float> result = sensing::get_battery_voltage();
    TEST_ASSERT_ERROR(ErrorCode::ERROR_BATTERY_NO_REPLY, result.first);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, result.second);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Battery voltage unknown"));

    // The battery gone silent long enough for its reading to go stale
    setUp();
    init_pmm_with_battery_at(27.0f);
    fake::smbus.status[pmm35::BATTERY] = 3;
    run_pmm_ms(pmm::VALUE_STALE_MS + 1);
    result = sensing::get_battery_voltage();
    TEST_ASSERT_ERROR(ErrorCode::ERROR_BATTERY_NO_REPLY, result.first);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, result.second);
}

bool off_wall() {
    const std::pair<ErrorCode, bool> result = sensing::off_wall_power();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, result.first);
    return result.second;
}

void test_off_wall_power_follows_the_pmms_wall_flag() {
    // Unknown (before pmm::init() and its first reads) -> not off the wall
    TEST_ASSERT_FALSE(off_wall());
    init_pmm_with_battery_at(27.0f);
    TEST_ASSERT_FALSE(off_wall());
    run_pmm_until_ready();  // the flash settings check
    TEST_ASSERT_FALSE(off_wall());

    // On the wall
    run_pmm_ms(10 * pmm::SLOT_MS);
    TEST_ASSERT_TRUE(pmm::get_status().wall_connected == true);
    TEST_ASSERT_FALSE(off_wall());

    // Taken off it: once the PMM's flag settles
    fake::smbus.words[pmm35::CHARGER][pmm35::CHARGER_STATUS] = pmm35::charger_status(false);
    run_pmm_ms(10 * pmm::SLOT_MS);
    TEST_ASSERT_TRUE(off_wall());

    // Back on it
    fake::smbus.words[pmm35::CHARGER][pmm35::CHARGER_STATUS] = pmm35::charger_status(true);
    run_pmm_ms(10 * pmm::SLOT_MS);
    TEST_ASSERT_FALSE(off_wall());
}

void test_off_wall_power_on_battery_from_power_up() {
    // Powered up off the wall: off as soon as the flag settles
    init_pmm_with_battery_at(27.0f, false);
    run_pmm_until_ready();  // the flash settings check
    run_pmm_ms(10 * pmm::SLOT_MS);
    TEST_ASSERT_TRUE(off_wall());
}

void test_check_hinges_is_a_placeholder_that_passes() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::check_hinges());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_init_i2c3_bus_starts_it_within_the_pmms_clock);
    RUN_TEST(test_wire_blocks_i2c3_inside_the_motor_watchdog_without_cutting_short_a_stretched_call);
    RUN_TEST(test_init_sensors_starts_both_imus_and_captures_absolute_zero);
    RUN_TEST(test_imu_rates_are_faster_than_the_main_loop_tick_and_the_sflps_one_it_runs_at);
    RUN_TEST(test_each_imus_no_reply_error_names_it);
    RUN_TEST(test_init_sensors_fails_when_an_imu_is_missing);
    RUN_TEST(test_init_sensors_fails_when_an_imu_configuration_fails);
    RUN_TEST(test_init_sensors_stops_at_an_imus_first_failed_startup_call);
    RUN_TEST(test_init_sensors_stops_at_an_imus_first_failed_configuration_call);
    RUN_TEST(test_init_sensors_fails_when_the_first_imu_read_fails);
    RUN_TEST(test_init_sensors_fails_without_a_motor_reply);
    RUN_TEST(test_nominal_mount_has_device_y_along_the_imus_minus_y);
    RUN_TEST(test_bad_device_axes_fail_the_check);
    RUN_TEST(test_leveling_puts_device_y_on_the_measured_up);
    RUN_TEST(test_leveling_keeps_the_nominal_heading);
    RUN_TEST(test_leveling_turns_readings_into_device_axes_and_back);
    RUN_TEST(test_leveling_fails_past_its_limit_off_vertical_in_every_direction);
    RUN_TEST(test_leveling_fails_lying_flat_or_upside_down);
    RUN_TEST(test_leveling_needs_the_device_still);
    RUN_TEST(test_leveling_needs_gravitys_length);
    RUN_TEST(test_leveling_needs_the_imus_to_agree_and_averages_them);
    RUN_TEST(test_leveling_reads_for_leveling_sec_with_a_fresh_sample_each_read);
    RUN_TEST(test_leveling_fails_when_a_read_does_and_keeps_the_axes);
    RUN_TEST(test_a_shove_on_a_leaning_mount_reads_as_on_an_upright_one);
    RUN_TEST(test_an_imu_that_isnt_there_is_refused_by_every_imu_function);
    RUN_TEST(test_a_corrupted_shove_window_starts_over_from_the_latest_read);
    RUN_TEST(test_checking_for_a_motor_restart_without_the_replies_does_nothing);
    RUN_TEST(test_read_imu_returns_the_acceleration_and_the_latest_quaternion);
    RUN_TEST(test_read_imu_fails_if_any_read_does);
    RUN_TEST(test_read_imu_empties_a_full_fifo_but_fails_on_a_level_past_it);
    RUN_TEST(test_read_imu_drains_up_to_a_backlog_and_empties_a_bigger_one_unread);
    RUN_TEST(test_read_imu_fails_if_emptying_a_backlog_does);
    RUN_TEST(test_a_backlog_is_emptied_and_tilt_waits_for_a_fresh_game_rotation_vector);
    RUN_TEST(test_no_game_rotation_vector_within_the_timeout_after_a_backlog_is_the_imus_no_reply_error);
    RUN_TEST(test_up_is_the_worlds_z_in_the_imus_axes);
    RUN_TEST(test_up_ignores_the_heading_and_the_quaternions_sign);
    RUN_TEST(test_angle_between_two_vectors);
    RUN_TEST(test_angle_with_nan_is_nan);
    RUN_TEST(test_tilt_baseline_is_the_average_of_the_first_reads);
    RUN_TEST(test_tilt_is_the_angle_in_any_direction_on_the_next_read);
    RUN_TEST(test_heading_drift_doesnt_change_the_tilt);
    RUN_TEST(test_tilt_works_with_a_z_down_world);
    RUN_TEST(test_a_nan_quaternion_reads_as_nan_tilt);
    RUN_TEST(test_tilt_exceeded);
    RUN_TEST(test_read_sensors_is_normal_operation_within_limits_in_every_mode);
    RUN_TEST(test_read_sensors_rejects_an_invalid_control_mode);
    RUN_TEST(test_read_sensors_detects_an_imu_failure_mid_operation);
    RUN_TEST(test_tilt_limit_applies_in_every_direction_on_either_imu);
    RUN_TEST(test_tilt_limits_follow_the_control_mode);
    RUN_TEST(test_tilt_is_measured_from_where_the_frame_was_placed);
    RUN_TEST(test_tilt_comes_from_the_quaternion_not_the_accelerometer);
    RUN_TEST(test_no_shove_while_the_tilt_baseline_is_taken);
    RUN_TEST(test_a_still_frame_has_no_shove);
    RUN_TEST(test_a_shove_reads_the_push_then_the_stop);
    RUN_TEST(test_a_shove_across_the_body_reads_along_device_z);
    RUN_TEST(test_a_slow_lean_is_not_a_shove);
    RUN_TEST(test_a_shove_doesnt_move_the_tilt);
    RUN_TEST(test_the_shove_average_carries_on_across_a_wait_between_reads);
    RUN_TEST(test_shove_limits_apply_both_ways_along_both_axes);
    RUN_TEST(test_reset_kneel_failure_checks_starts_over);
    RUN_TEST(test_read_sensors_reports_a_shove_and_logs_each_change_once);
    RUN_TEST(test_tilt_check_logs_each_change_once_and_again_after_a_reset);
    RUN_TEST(test_a_tilt_and_a_shove_on_the_same_read_log_both_checks);
    RUN_TEST(test_chest_contact_not_detected_before_detection_starts);
    RUN_TEST(test_chest_contact_ignores_settling_and_compares_to_the_baseline_average);
    RUN_TEST(test_chest_contact_baseline_is_signed_so_dips_below_zero_lower_it);
    RUN_TEST(test_chest_contact_baseline_covers_one_motor_revolution);
    RUN_TEST(test_chest_contact_ignores_the_measured_free_running_ripple);
    RUN_TEST(test_chest_contact_finds_a_sustained_rise_within_the_average_and_run);
    RUN_TEST(test_chest_contact_short_spike_no_longer_counts);
    RUN_TEST(test_chest_contact_never_counts_braking);
    RUN_TEST(test_chest_contact_uses_every_kept_sample);
    RUN_TEST(test_chest_contact_only_counts_samples_after_detection_starts);
    RUN_TEST(test_chest_contact_never_detected_without_a_baseline);
    RUN_TEST(test_chest_contact_stays_reported_until_detection_restarts);
    RUN_TEST(test_chest_contact_ignores_a_motor_restart_after_the_baseline);
    RUN_TEST(test_chest_contact_starts_over_after_a_motor_restart_before_the_baseline);
    RUN_TEST(test_chest_contact_average_restarts_after_a_motor_restart);
    RUN_TEST(test_read_sensors_reports_contact_only_while_zeroing_and_not_over_a_kneel_failure);
    RUN_TEST(test_push_current_follows_the_gear_trains_direction);
    RUN_TEST(test_find_contact_counts_averages_in_a_row_for_any_settings);
    RUN_TEST(test_find_contact_at_the_threshold_is_not_over_it);
    RUN_TEST(test_find_contact_nan_starts_the_average_over);
    RUN_TEST(test_find_contact_refuses_invalid_arguments);
    RUN_TEST(test_find_contact_needs_the_average_on_the_measured_current);
    RUN_TEST(test_chest_contact_ignores_the_recorded_free_running_current);
    RUN_TEST(test_contact_average_is_two_ripple_cycles);
    RUN_TEST(test_zero_position_captures_the_current_position);
    RUN_TEST(test_zero_position_fails_without_a_motor_reply);
    RUN_TEST(test_battery_check_reads_the_batterys_voltage_through_the_pmm);
    RUN_TEST(test_battery_check_without_a_battery_reading_is_a_battery_failure);
    RUN_TEST(test_get_battery_voltage_follows_the_batterys_reading_through_the_pmm);
    RUN_TEST(test_get_battery_voltage_without_a_battery_reading_is_a_battery_failure);
    RUN_TEST(test_off_wall_power_follows_the_pmms_wall_flag);
    RUN_TEST(test_off_wall_power_on_battery_from_power_up);
    RUN_TEST(test_check_hinges_is_a_placeholder_that_passes);
    return UNITY_END();
}
