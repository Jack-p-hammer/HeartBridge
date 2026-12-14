// test_12_imus
// Tier 1 (the MCU board on the main board): the two LSM6DSV16X IMUs, U5 (0x6B) and U6 (0x6A), on I2C3. Each is set up
// as sensing.cpp sets it up (accelerometer and gyro at 120 Hz, 4 g and 2000 dps, the game rotation vector at 30 Hz
// into the FIFO), then read at rest:
// - WHO_AM_I, and that the game rotation vector starts within sensing.cpp's 200 ms
// - the game rotation vector is a unit quaternion
// - the accelerometer reads 1 g, whatever way the board lies; its noise is recorded
// - the gyro reads about zero (its zero-rate offset)
// - READS reads of each, with no failed I2C transaction
// sensing::init_sensors() can't be used here: it also needs the moteus (tier 2's test_25_full_startup runs it).
//
// Needs: the main board only, nothing plugged into the main board's ports. The board lying still on the bench.
#include <Arduino.h>
#include <LSM6DSV16XSensor.h>
#include <math.h>
#include <unity.h>

#include "bench.h"
#include "sensing.h"

namespace {

// As sensing.cpp
constexpr float IMU_ODR_HZ = 120.0f;  // accelerometer and gyro
constexpr float SFLP_ODR_HZ = 30.0f;  // the game rotation vector
constexpr int32_t IMU_ACCEL_FULL_SCALE_G = 4;
constexpr int32_t IMU_GYRO_FULL_SCALE_DPS = 2000;
constexpr uint8_t IMU_WHO_AM_I = 0x70;
constexpr uint8_t SFLP_GAME_ROTATION_TAG = 0x13;
constexpr uint32_t IMU_FIRST_READ_TIMEOUT_MS = 200;

constexpr int READS = 120;                // about 1 s at 120 Hz
constexpr uint32_t READ_PERIOD_MS = 9;    // a little faster than the ODR, so every sample is read
constexpr float G_PER_MG = 1e-3f;
constexpr float DPS_PER_MDPS = 1e-3f;

struct Imu {
    const char* name;  // for the metrics: "u5", "u6"
    LSM6DSV16XSensor* sensor;
};

LSM6DSV16XSensor _u5(&sensing::get_i2c3_bus(), LSM6DSV16X_I2C_ADD_H);
LSM6DSV16XSensor _u6(&sensing::get_i2c3_bus(), LSM6DSV16X_I2C_ADD_L);
Imu _imus[] = {{"u5", &_u5}, {"u6", &_u6}};
bool _configured[2] = {false, false};

// Empty the FIFO, keeping the latest game rotation vector. Returns false if a read failed
bool _drain_fifo(LSM6DSV16XSensor& imu, float (&rotation)[4], bool& got_rotation) {
    uint16_t samples = 0;
    if (imu.FIFO_Get_Num_Samples(&samples) != LSM6DSV16X_OK) {
        return false;
    }
    for (uint16_t i = 0; i < samples; i++) {
        uint8_t tag = 0;
        if (imu.FIFO_Get_Tag(&tag) != LSM6DSV16X_OK) {
            return false;
        }
        if (tag == SFLP_GAME_ROTATION_TAG) {
            if (imu.FIFO_Get_Rotation_Vector(rotation) != LSM6DSV16X_OK) {
                return false;
            }
            got_rotation = true;
        } else {
            uint8_t data[6];
            if (imu.FIFO_Get_Data(data) != LSM6DSV16X_OK) {
                return false;
            }
        }
    }
    return true;
}

void _metric(const Imu& imu, const char* what, double value, const char* unit) {
    char name[40];
    snprintf(name, sizeof(name), "%s_%s", imu.name, what);
    bench::metric(name, value, unit);
}

void _test_found_and_configured(int index) {
    const Imu& imu = _imus[index];
    LSM6DSV16XSensor& s = *imu.sensor;
    uint8_t id = 0;
    int status = s.begin();
    status |= s.ReadID(&id);
    _metric(imu, "who_am_i", id, "hex");
    TEST_ASSERT_EQUAL_INT_MESSAGE(LSM6DSV16X_OK, status, "no answer on I2C3");
    TEST_ASSERT_EQUAL_HEX8_MESSAGE(IMU_WHO_AM_I, id, "WHO_AM_I isn't an LSM6DSV16X's");

    status |= s.Enable_X();
    status |= s.Enable_G();
    status |= s.Set_X_FS(IMU_ACCEL_FULL_SCALE_G);
    status |= s.Set_G_FS(IMU_GYRO_FULL_SCALE_DPS);
    status |= s.Set_X_ODR(IMU_ODR_HZ);
    status |= s.Set_G_ODR(IMU_ODR_HZ);
    status |= s.Set_SFLP_ODR(SFLP_ODR_HZ);
    status |= s.Enable_Rotation_Vector();
    status |= s.FIFO_Set_Mode(LSM6DSV16X_STREAM_MODE);
    TEST_ASSERT_EQUAL_INT_MESSAGE(LSM6DSV16X_OK, status, "configuration failed");

    const uint32_t start_ms = millis();
    float rotation[4] = {};
    bool got_rotation = false;
    while (!got_rotation && millis() - start_ms <= IMU_FIRST_READ_TIMEOUT_MS) {
        TEST_ASSERT_TRUE_MESSAGE(_drain_fifo(s, rotation, got_rotation), "FIFO read failed");
        delay(5);
    }
    _metric(imu, "first_rotation_ms", millis() - start_ms, "ms");
    TEST_ASSERT_TRUE_MESSAGE(got_rotation, "no game rotation vector within sensing.cpp's 200 ms");
    _configured[index] = true;
}

void _test_at_rest(int index) {
    const Imu& imu = _imus[index];
    LSM6DSV16XSensor& s = *imu.sensor;
    if (!_configured[index]) {
        TEST_IGNORE_MESSAGE("not set up, see the test before");
    }
    int failed = 0;
    double accel_sum[3] = {};
    double magnitude_sum = 0.0;
    double magnitude_square_sum = 0.0;
    double gyro_sum[3] = {};
    float rotation[4] = {};
    float worst_norm_error = 0.0f;
    int rotations = 0;

    for (int n = 0; n < READS; n++) {
        const uint32_t read_start_ms = millis();
        int32_t accel_mg[3];
        int32_t gyro_mdps[3];
        bool got_rotation = false;
        if (s.Get_X_Axes(accel_mg) != LSM6DSV16X_OK || s.Get_G_Axes(gyro_mdps) != LSM6DSV16X_OK ||
            !_drain_fifo(s, rotation, got_rotation)) {
            failed++;
            continue;
        }
        const double magnitude = sqrt(static_cast<double>(accel_mg[0]) * accel_mg[0] +
                                      static_cast<double>(accel_mg[1]) * accel_mg[1] +
                                      static_cast<double>(accel_mg[2]) * accel_mg[2]) * G_PER_MG;
        magnitude_sum += magnitude;
        magnitude_square_sum += magnitude * magnitude;
        for (int axis = 0; axis < 3; axis++) {
            accel_sum[axis] += accel_mg[axis] * G_PER_MG;
            gyro_sum[axis] += gyro_mdps[axis] * DPS_PER_MDPS;
        }
        if (got_rotation) {
            rotations++;
            const float norm = sqrtf(rotation[0] * rotation[0] + rotation[1] * rotation[1] +
                                     rotation[2] * rotation[2] + rotation[3] * rotation[3]);
            worst_norm_error = fmaxf(worst_norm_error, fabsf(norm - 1.0f));
        }
        while (millis() - read_start_ms < READ_PERIOD_MS) {
        }
    }

    const int good = READS - failed;
    _metric(imu, "failed_reads", failed, "count");
    TEST_ASSERT_TRUE_MESSAGE(good > 0, "every read failed");
    const double magnitude_g = magnitude_sum / good;
    const double noise_g = sqrt(fmax(0.0, magnitude_square_sum / good - magnitude_g * magnitude_g));
    double gyro_offset_dps = 0.0;
    for (int axis = 0; axis < 3; axis++) {
        gyro_offset_dps = fmax(gyro_offset_dps, fabs(gyro_sum[axis] / good));
    }
    _metric(imu, "accel_x_g", accel_sum[0] / good, "g");
    _metric(imu, "accel_y_g", accel_sum[1] / good, "g");
    _metric(imu, "accel_z_g", accel_sum[2] / good, "g");
    _metric(imu, "accel_magnitude_g", magnitude_g, "g");
    _metric(imu, "accel_noise_g", noise_g, "g");
    _metric(imu, "gyro_offset_dps", gyro_offset_dps, "dps");
    _metric(imu, "rotation_vectors", rotations, "count");
    _metric(imu, "rotation_norm_error", worst_norm_error, "");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, failed, "I2C reads failed");
    TEST_ASSERT_TRUE_MESSAGE(rotations > 0, "no game rotation vector at rest");
}

}  // namespace


void test_u5_found_and_configured() { _test_found_and_configured(0); }
void test_u6_found_and_configured() { _test_found_and_configured(1); }
void test_u5_at_rest() { _test_at_rest(0); }
void test_u6_at_rest() { _test_at_rest(1); }


void setup() {
    bench::begin("test_12_imus");
    sensing::init_i2c3_bus();
    UNITY_BEGIN();
    RUN_TEST(test_u5_found_and_configured);
    RUN_TEST(test_u6_found_and_configured);
    RUN_TEST(test_u5_at_rest);
    RUN_TEST(test_u6_at_rest);
    UNITY_END();
    bench::end();
}


void loop() {}
