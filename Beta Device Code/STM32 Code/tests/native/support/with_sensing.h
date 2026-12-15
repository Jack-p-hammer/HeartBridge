// with_sensing.h
// The real sensing.cpp (and motor.cpp, which it reads the rotary encoder and motor current from, and pmm.cpp, which it
// reads the battery from, on with_pmm.h's fake PMM35), compiled into the test so its file-local state can be set up and
// checked. reset_sensing() puts it (and pmm.cpp) back the way it is at power-up.
//
// The fake IMUs are set up in device axes (sensing.cpp's device axes: device_x along the body toward end A, device_y up,
// device_z across), through the axes sensing.cpp has now (the nominal mount until init_sensors() levels it), so the
// tests don't depend on how the IMUs are mounted
#pragma once

#include "with_motor.h"
#include "with_pmm.h"
#include "sensing.cpp"

using sensing::Vec3;

constexpr float GRAVITY_MPS2 = 9.80665f;
constexpr uint32_t TICK_MS = 50;  // main.cpp's loop tick, how often read_sensors() is called

inline void reset_sensing() {
    for (sensing::ImuState& state : sensing::_imu_states) {
        state = sensing::ImuState();
    }
    sensing::_device_axes = sensing::IMU_NOMINAL_DEVICE_AXES;
    sensing::rotary_absolute_zero_position = 0.0f;
    sensing::rotary_zero_position = 0.0f;
    sensing::_descent_start_ms.reset();
    sensing::_contact_baseline_a.reset();
    sensing::_contact_settled_ms = 0;
    sensing::_imu_wire.begun = false;
    sensing::_imu_wire.clock_hz = 0;
    sensing::_imu_wire.begin_calls = 0;
    sensing::_imu_wire.set_clock_calls = 0;
    reset_pmm();
}

// A vector in device axes, in the IMUs' own axes (both IMUs share them), through sensing's device axes now
inline Vec3 imu_axes_from_device(const Vec3& device) {
    Vec3 imu = {0.0f, 0.0f, 0.0f};
    for (int axis = 0; axis < 3; axis++) {
        for (int component = 0; component < 3; component++) {
            imu[component] += device[axis] * sensing::_device_axes[axis][component];
        }
    }
    return imu;
}

// Set what an IMU's accelerometer reads, in m/s^2 in its device axes. Its game rotation vector follows (an orientation
// with that as up) unless quaternion_follows is false, which leaves the one it has (e.g. for a shove)
inline void set_imu_accel(int index, const Vec3& device_mps2, bool quaternion_follows = true) {
    const Vec3 imu = imu_axes_from_device(device_mps2);
    for (int axis = 0; axis < 3; axis++) {
        fake::imus[index].accel_mg[axis] = static_cast<int32_t>(lroundf(imu[axis] / sensing::MPS2_PER_MG));
    }
    if (quaternion_follows) {
        fake::imus[index].quaternion = fake::quaternion_for_up(imu);
    }
}

// The frame at rest, turned from level by one rotation: tilt_x_deg about device_z (its top toward end A) and tilt_z_deg
// about device_x (its top to the right of end A). The tilt sensing reports is that rotation's angle,
// hypot(tilt_x_deg, tilt_z_deg). Returns gravity's reading in device axes (leaning shifts it the other way)
inline Vec3 tilted_gravity(float tilt_x_deg, float tilt_z_deg = 0.0f) {
    const double tilt_x = tilt_x_deg * PI / 180.0;
    const double tilt_z = tilt_z_deg * PI / 180.0;
    const double angle = std::hypot(tilt_x, tilt_z);
    if (angle == 0.0) {
        return {0.0f, GRAVITY_MPS2, 0.0f};
    }
    // Up (0, 1, 0) turned about the axis (-tilt_z, 0, tilt_x) by angle (Rodrigues, axis perpendicular to up)
    const double along = std::sin(angle) / angle;
    return {float(-tilt_x * along * GRAVITY_MPS2), float(std::cos(angle) * GRAVITY_MPS2),
            float(-tilt_z * along * GRAVITY_MPS2)};
}

// Both IMUs (or one) at rest with the frame tilted, see tilted_gravity()
inline void set_tilt(float tilt_x_deg, float tilt_z_deg = 0.0f, int only_index = -1) {
    for (int index = 0; index < sensing::IMU_COUNT; index++) {
        if (only_index < 0 || only_index == index) {
            set_imu_accel(index, tilted_gravity(tilt_x_deg, tilt_z_deg));
        }
    }
}

// One main loop tick's read: the clock moves on a tick, then read_sensors()
inline ErrorCode read_tick(ControlMode mode) {
    fake::now_ms += TICK_MS;
    return sensing::read_sensors(mode);
}

// Read every tick for ms, returning the last read's result
inline ErrorCode read_for_ms(ControlMode mode, uint32_t ms) {
    ErrorCode result = ErrorCode::NORMAL_OPERATION;
    for (uint32_t elapsed = 0; elapsed < ms; elapsed += TICK_MS) {
        result = read_tick(mode);
    }
    return result;
}

// Read every tick until both IMUs' tilt baselines are taken, with the IMUs as they are
inline void take_tilt_baseline(ControlMode mode = ControlMode::COMPRESSIONS) {
    for (int tick = 0; tick < 200; tick++) {
        if (sensing::_imu_states[0].tilt_baseline && sensing::_imu_states[1].tilt_baseline) {
            return;
        }
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, read_tick(mode));
    }
    TEST_FAIL_MESSAGE("the tilt baseline was never taken");
}

// The motor up and replying, then I2C3 and sensing::init_sensors(), as main starts them
inline void init_sensing() {
    init_motor_following();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, sensing::init_sensors());
}
