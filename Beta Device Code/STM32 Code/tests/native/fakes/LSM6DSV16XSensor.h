// LSM6DSV16XSensor.h
// Native test fake of the STM32duino LSM6DSV16X library, for the two IMUs (sensing.cpp). fake::imus[0] is U5 (SA0
// high), fake::imus[1] is U6 (SA0 low). Like the Pi tests' fake BNO085, an IMU's game rotation vector follows its
// accelerometer unless a test sets one: an orientation with the accelerometer's direction as up, as for a frame at
// rest. Set it apart to fake a shove (the orientation stays put while the accelerometer sees the push) or heading
// drift. See Arduino.h
#pragma once

#include <Arduino.h>
#include <Wire.h>

typedef enum {
    LSM6DSV16X_OK = 0,
    LSM6DSV16X_ERROR = -1,
} LSM6DSV16XStatusTypeDef;

#define LSM6DSV16X_I2C_ADD_L 0xD5U
#define LSM6DSV16X_I2C_ADD_H 0xD7U

enum {
    LSM6DSV16X_BYPASS_MODE = 0,  // the FIFO off and empty
    LSM6DSV16X_STREAM_MODE = 6,
};

namespace fake {

constexpr uint8_t IMU_GAME_ROTATION_TAG = 0x13;
constexpr uint8_t IMU_OTHER_TAG = 0x02;  // e.g. a gyro sample

// A game rotation vector (i, j, k, real) for an IMU whose up points along up (IMU axes, any length): the shortest turn
// of the IMU's axes that puts up on the world's z, then heading_deg about z (its heading is arbitrary and drifts)
inline std::array<float, 4> quaternion_for_up(const std::array<float, 3>& up, float heading_deg = 0.0f) {
    const double length = std::sqrt(double(up[0]) * up[0] + double(up[1]) * up[1] + double(up[2]) * up[2]);
    const double ux = up[0] / length, uy = up[1] / length, uz = up[2] / length;
    // Half-way quaternion from up to z: real 1 + up.z, vector up x z, normalized
    double real = 1.0 + uz, i = uy, j = -ux, k = 0.0;
    const double norm = std::sqrt(real * real + i * i + j * j + k * k);
    if (norm < 1e-9) {  // up is straight down: half a turn about x
        real = 0.0, i = 1.0, j = 0.0, k = 0.0;
    } else {
        real /= norm, i /= norm, j /= norm, k /= norm;
    }
    // Then turn about the world's z: q_heading * q
    const double half = heading_deg * PI / 180.0 / 2.0;
    const double hr = std::cos(half), hk = std::sin(half);
    return {float(hr * i - hk * j), float(hr * j + hk * i), float(hr * k + hk * real), float(hr * real - hk * k)};
}

struct Imu {
    // What the IMU answers
    LSM6DSV16XStatusTypeDef begin_status = LSM6DSV16X_OK;
    LSM6DSV16XStatusTypeDef id_status = LSM6DSV16X_OK;
    uint8_t who_am_i = 0x70;
    LSM6DSV16XStatusTypeDef config_status = LSM6DSV16X_OK;  // returned by every Enable_*/Set_*/FIFO_Set_Mode call
    int config_fails_at = 0;  // the one Enable_*/Set_*/FIFO_Set_Mode call (counting from 1) that fails. 0: none
    bool accel_read_fails = false;
    bool fifo_read_fails = false;
    // IMU axes, mg. As mounted on the device standing at rest: the main board vertical with KiCad's -Y up, which is the
    // IMUs' -Y (LSM6DSV16X datasheet Figure 5, footprints turned 180 degrees)
    int32_t accel_mg[3] = {0, -1000, 0};
    int32_t shake_mg[3] = {0, 0, 0};  // added to accel_mg on every other accelerometer read, for a frame that's moving
    std::optional<std::array<float, 4>> quaternion;  // none: follows accel_mg
    int rotation_samples_per_read = 1;  // game rotation vectors in the FIFO at each read. 0: none has come in
    int other_samples_per_read = 0;     // other samples in the FIFO at each read, ahead of the rotation vectors
    // Game rotation vectors that built up while the FIFO wasn't read, ahead of the next read's. Bypass mode empties them
    int backlog_samples = 0;

    // How sensing.cpp set it up
    bool begun = false;
    int id_reads = 0;
    int config_calls = 0;  // Enable_*/Set_*/FIFO_Set_Mode calls
    bool accel_enabled = false;
    bool gyro_enabled = false;
    bool rotation_vector_enabled = false;
    int32_t accel_full_scale_g = 0;
    int32_t gyro_full_scale_dps = 0;
    float accel_odr_hz = 0.0f;
    float gyro_odr_hz = 0.0f;
    float sflp_odr_hz = 0.0f;
    int fifo_mode = -1;
    std::vector<int> fifo_modes;  // every FIFO_Set_Mode(), in order
    int fifo_tag_reads = 0;
    int accel_reads = 0;

    // The FIFO's samples still to be read, oldest first
    std::deque<uint8_t> fifo_tags;
    uint8_t current_tag = 0;
};
inline Imu imus[2];

// The game rotation vector an IMU reports now
inline std::array<float, 4> imu_quaternion(const Imu& imu) {
    if (imu.quaternion) {
        return *imu.quaternion;
    }
    return quaternion_for_up({float(imu.accel_mg[0]), float(imu.accel_mg[1]), float(imu.accel_mg[2])});
}

}  // namespace fake

class LSM6DSV16XSensor {
public:
    LSM6DSV16XSensor(TwoWire* wire, uint8_t address) : _index(address == LSM6DSV16X_I2C_ADD_H ? 0 : 1) {
        (void)wire;
    }

    LSM6DSV16XStatusTypeDef begin() {
        _imu().begun = true;
        return _imu().begin_status;
    }

    LSM6DSV16XStatusTypeDef ReadID(uint8_t* id) {
        _imu().id_reads++;
        *id = _imu().who_am_i;
        return _imu().id_status;
    }

    LSM6DSV16XStatusTypeDef Enable_X() {
        _imu().accel_enabled = true;
        return _config_status();
    }

    LSM6DSV16XStatusTypeDef Enable_G() {
        _imu().gyro_enabled = true;
        return _config_status();
    }

    LSM6DSV16XStatusTypeDef Set_X_FS(int32_t full_scale) {
        _imu().accel_full_scale_g = full_scale;
        return _config_status();
    }

    LSM6DSV16XStatusTypeDef Set_G_FS(int32_t full_scale) {
        _imu().gyro_full_scale_dps = full_scale;
        return _config_status();
    }

    LSM6DSV16XStatusTypeDef Set_X_ODR(float odr) {
        _imu().accel_odr_hz = odr;
        return _config_status();
    }

    LSM6DSV16XStatusTypeDef Set_G_ODR(float odr) {
        _imu().gyro_odr_hz = odr;
        return _config_status();
    }

    LSM6DSV16XStatusTypeDef Set_SFLP_ODR(float odr) {
        _imu().sflp_odr_hz = odr;
        return _config_status();
    }

    LSM6DSV16XStatusTypeDef Enable_Rotation_Vector() {
        _imu().rotation_vector_enabled = true;
        return _config_status();
    }

    LSM6DSV16XStatusTypeDef FIFO_Set_Mode(uint8_t mode) {
        fake::Imu& imu = _imu();
        const LSM6DSV16XStatusTypeDef status = _config_status();
        if (status != LSM6DSV16X_OK) {
            return status;
        }
        imu.fifo_mode = mode;
        imu.fifo_modes.push_back(mode);
        if (mode == LSM6DSV16X_BYPASS_MODE) {
            imu.fifo_tags.clear();
            imu.backlog_samples = 0;
        }
        return LSM6DSV16X_OK;
    }

    LSM6DSV16XStatusTypeDef Get_X_Axes(int32_t* acceleration) {
        fake::Imu& imu = _imu();
        if (imu.accel_read_fails) {
            return LSM6DSV16X_ERROR;
        }
        imu.accel_reads++;
        const bool shaken = imu.accel_reads % 2 == 0;
        for (int axis = 0; axis < 3; axis++) {
            acceleration[axis] = imu.accel_mg[axis] + (shaken ? imu.shake_mg[axis] : 0);
        }
        return LSM6DSV16X_OK;
    }

    // Each call is a new read: the FIFO holds this read's samples
    LSM6DSV16XStatusTypeDef FIFO_Get_Num_Samples(uint16_t* samples) {
        fake::Imu& imu = _imu();
        if (imu.fifo_read_fails) {
            return LSM6DSV16X_ERROR;
        }
        imu.fifo_tags.clear();
        if (imu.fifo_mode == LSM6DSV16X_BYPASS_MODE) {
            *samples = 0;
            return LSM6DSV16X_OK;
        }
        for (int i = 0; i < imu.backlog_samples; i++) {
            imu.fifo_tags.push_back(fake::IMU_GAME_ROTATION_TAG);
        }
        imu.backlog_samples = 0;
        for (int i = 0; i < imu.other_samples_per_read; i++) {
            imu.fifo_tags.push_back(fake::IMU_OTHER_TAG);
        }
        for (int i = 0; i < imu.rotation_samples_per_read; i++) {
            imu.fifo_tags.push_back(fake::IMU_GAME_ROTATION_TAG);
        }
        *samples = static_cast<uint16_t>(imu.fifo_tags.size());
        return LSM6DSV16X_OK;
    }

    LSM6DSV16XStatusTypeDef FIFO_Get_Tag(uint8_t* tag) {
        fake::Imu& imu = _imu();
        if (imu.fifo_read_fails || imu.fifo_tags.empty()) {
            return LSM6DSV16X_ERROR;
        }
        imu.fifo_tag_reads++;
        imu.current_tag = imu.fifo_tags.front();
        imu.fifo_tags.pop_front();
        *tag = imu.current_tag;
        return LSM6DSV16X_OK;
    }

    LSM6DSV16XStatusTypeDef FIFO_Get_Rotation_Vector(float* rotation) {
        fake::Imu& imu = _imu();
        if (imu.fifo_read_fails || imu.current_tag != fake::IMU_GAME_ROTATION_TAG) {
            return LSM6DSV16X_ERROR;
        }
        const std::array<float, 4> quaternion = fake::imu_quaternion(imu);
        for (int i = 0; i < 4; i++) {
            rotation[i] = quaternion[i];
        }
        return LSM6DSV16X_OK;
    }

    LSM6DSV16XStatusTypeDef FIFO_Get_Data(uint8_t* data) {
        if (_imu().fifo_read_fails) {
            return LSM6DSV16X_ERROR;
        }
        memset(data, 0, 6);
        return LSM6DSV16X_OK;
    }

private:
    fake::Imu& _imu() {
        return fake::imus[_index];
    }

    // What an Enable_*/Set_*/FIFO_Set_Mode call returns: config_status, or an error for the config_fails_at'th call
    LSM6DSV16XStatusTypeDef _config_status() {
        fake::Imu& imu = _imu();
        imu.config_calls++;
        return imu.config_calls == imu.config_fails_at ? LSM6DSV16X_ERROR : imu.config_status;
    }

    int _index;
};
