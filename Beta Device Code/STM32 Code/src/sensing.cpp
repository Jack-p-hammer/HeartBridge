// sensing.cpp
#include "sensing.h"

#include <Wire.h>
#include <LSM6DSV16XSensor.h>
#include <math.h>
#include <array>
#include <optional>
#include <tuple>
#include "debug_print.h"
#include "motor.h"
#include "pins.h"
#include "pmm.h"

namespace sensing {
namespace {

using Vec3 = std::array<float, 3>;
using Quaternion = std::array<float, 4>;  // (i, j, k, real)
using Shove = std::array<float, 2>;  // m/s^2, (along device_x, along device_z)
using DeviceAxes = std::array<Vec3, 3>;  // (device_x, device_y, device_z), unit vectors in IMU axes, see IMU mount

// Low battery threshold, against the battery's Voltage() from the PMM. TODO: Calibrate against actual battery performance
constexpr float BATTERY_THRESHOLD_V = 25.2f;  // the RRC3570's 7S at 3.6 V per cell (full is 29.4 V)

// Chest contact detection by motor current during the zeroing descent: its constants are in sensing.h (Chest Contact
// Detection), see _chest_contact_detected()

// Sensor limits, see _check_sensor_error(). Both directions alike, since the frame works either way round
struct SensorLimits {
    float tilt_deg;  // most tilt since the tilt baseline, in any direction, in degrees
    float shove_x_mps2 = INFINITY;  // most |shove| along device_x (along the body). INFINITY turns the shove check off
    float shove_z_mps2 = INFINITY;  // most |shove| along device_z (across the body)
};

// Limits for zeroing and compressions. Carried over from the Pi's BNO085, checked on the bench without compressions
// (2026-12-03). TODO: Check them with these IMUs, and against compressions on a manikin
const SensorLimits ZEROING_LIMITS = {5.0f, 2.0f, 2.0f};
const SensorLimits COMPRESSION_LIMITS = {5.0f, 2.0f, 2.0f};
// const SensorLimits ZEROING_LIMITS = {INFINITY, INFINITY, INFINITY};  // no limits on zeroing, since the frame is held by hand and can tilt and shove
// const SensorLimits COMPRESSION_LIMITS = {INFINITY, INFINITY, INFINITY};  // no limits on compressions, since the frame is held by hand and can tilt and shove

// Whether a kneel failure stops compressions. While false, both checks still run and print, so only run on the bench
// or a manikin with someone on the Pause button
constexpr bool KNEEL_FAILURE_ENFORCED = false;

// --- IMUs ---
constexpr int IMU_COUNT = 2;
const char* const IMU_NAMES[IMU_COUNT] = {"U5", "U6"};
constexpr ErrorCode IMU_NO_REPLY_ERRORS[IMU_COUNT] = {ErrorCode::ERROR_IMU_U5_NO_REPLY,
                                                      ErrorCode::ERROR_IMU_U6_NO_REPLY};
// BENCH ONLY, see SKIP_IMUS (sensing.h). While false the IMUs aren't started or read: no leveling, and no tilt or shove
// check, so I2C3 carries only the PMM35's and battery's SMBus traffic
constexpr bool IMUS_ENABLED = SKIP_IMUS == 0;
// Accelerometer and gyro rate. Must be faster than the main loop's tick so each read gets a fresh sample
constexpr float IMU_ODR_HZ = 120.0f;
// Game rotation vector (SFLP) rate. Every one is batched into the FIFO and read out (7 bytes, two transactions), so
// this sets most of the IMUs' I2C3 traffic, which collides now and then with the PMM35's and the battery's (pmm.h).
// Must be faster than the main loop's tick so each read gets a fresh one. The SFLP runs at 15, 30, 60, 120, 240 or
// 480 Hz
constexpr float SFLP_ODR_HZ = 30.0f;
constexpr int32_t IMU_ACCEL_FULL_SCALE_G = 4;
constexpr int32_t IMU_GYRO_FULL_SCALE_DPS = 2000;
// I2C3 is J11's SMBus too, so the PMM35 and its battery are on it whenever J11 is plugged in: their 10 to 100 kHz
// (PMM35 Spec 3.5), not the IMUs' 400 kHz. Half that, since its pull-ups are weak for SMBus 1.1: the main board's 22k
// (R16, R22) in parallel with the PMM35's own 10k, 6.9k in all, at least the 6.8k RRC asks for (Spec 6.3). Their edges
// take one to two microseconds, more than standard mode's 1 us at 100 kHz. Wire rounds this up to 100 kHz's standard
// mode, so platformio.ini's I2C_TIMING_SM sets standard mode's timing to 50 kHz
constexpr uint32_t IMU_I2C_CLOCK_HZ = 50000;
// How long each of Wire's calls on I2C3 may wait, in ms: platformio.ini's I2C_TIMEOUT_TICK, which the core's Wire reads
// (its own default is 100). While the bus hangs (a device holding a line low), the call that meets the hang waits this
// long for its transfer and fails, and every later call waits about as long for the peripheral, still busy with it, and
// fails. A failed call ends the PMM's transaction (pmm.cpp), so a hang holds up one pmm::update() by about this, and a
// transaction that goes through takes at most two calls' waits. Either must stay inside the moteus's watchdog, with a
// command period to spare. The IMU library carries on after a failed call, so with the IMUs on, a hang during
// read_sensors() blocks for this long per call it makes
#ifndef I2C_TIMEOUT_TICK
#error "I2C_TIMEOUT_TICK isn't set: platformio.ini's [i2c3] caps how long Wire blocks the main loop on I2C3"
#endif
constexpr uint32_t I2C3_WIRE_TIMEOUT_MS = I2C_TIMEOUT_TICK;
// It must also outlast any call that goes through: a slave may stretch the clock for up to 25 ms in one message
// (SMBus 2.0 tLOW:SEXT), on top of the call's own bits at IMU_I2C_CLOCK_HZ, at most I2C3_LONGEST_CALL_BYTES bytes
// (an IMU FIFO sample and its address) of 9 clocks each
constexpr float SMBUS_CLOCK_STRETCH_MS = 25.0f;
constexpr int I2C3_LONGEST_CALL_BYTES = 7;
constexpr float I2C3_LONGEST_CALL_MS = I2C3_LONGEST_CALL_BYTES * 9 * 1000.0f / IMU_I2C_CLOCK_HZ;
static_assert(I2C3_WIRE_TIMEOUT_MS > SMBUS_CLOCK_STRETCH_MS + I2C3_LONGEST_CALL_MS,
              "I2C_TIMEOUT_TICK (platformio.ini) would cut short a call a slave is allowed to stretch");
static_assert(2 * I2C3_WIRE_TIMEOUT_MS + motor::COMMAND_PERIOD_MS < motor::MOTOR_WATCHDOG_MS,
              "I2C_TIMEOUT_TICK (platformio.ini) lets one SMBus transaction block past the moteus's watchdog");
// How long a game rotation vector may take to come in: init_sensors()'s wait for each IMU's first, and read_sensors()'s
// after _read_imu() empties a FIFO
constexpr uint32_t IMU_FIRST_READ_TIMEOUT_MS = 200;
constexpr uint32_t IMU_FIRST_READ_POLL_MS = 5;  // its wait between tries
// More tries than the timeout allows, since each waits IMU_FIRST_READ_POLL_MS
constexpr uint32_t IMU_FIRST_READ_TRIES = IMU_FIRST_READ_TIMEOUT_MS / IMU_FIRST_READ_POLL_MS + 2;
constexpr uint16_t IMU_FIFO_MAX_SAMPLES = 511;  // the most the FIFO level (FIFO_STATUS1/2's DIFF_FIFO, 9 bits) can read
constexpr uint8_t IMU_WHO_AM_I = 0x70;  // LSM6DSV16X's WHO_AM_I register value
constexpr uint8_t SFLP_GAME_ROTATION_TAG = 0x13;  // FIFO tag of a game rotation vector sample
constexpr float MPS2_PER_MG = 9.80665e-3f;  // the accelerometer reads in mg
constexpr float STANDARD_GRAVITY_MPS2 = 9.80665f;
constexpr float SEC_PER_MS = 1e-3f;  // millis() differences to seconds. Unsigned differences, so they work across wrapping

// --- IMU mount ---
// Device axes, right-handed: device_x along the body toward end A of the frame, device_y up (as the frame stands on the
// patient), device_z across the body to the right when facing end A. Accelerometer readings are turned into device
// axes for the shove check. The tilt check doesn't need them, see Tilt Detection.
// U5 and U6 share one set: both sit on the main board's top side, 7 mm apart, turned the same way (both footprints at
// 180 degrees in KiCad), so their axes match.
// The nominal mount, unit vectors in IMU axes. The board stands vertical in the frame with KiCad's -Y up. Each IMU's +Y
// runs toward its pins 12-14 (LSM6DSV16X datasheet, Figure 5), which the footprints' 180 degree turn points along
// KiCad's +Y, so device_y is the IMUs' -Y. init_sensors() levels this mount to the gravity it measures, see Startup
// Leveling. Gravity can't tell which way the board faces about the vertical, so device_x and device_z come from here.
// TODO: device_x and device_z are PLACEHOLDERS, assuming the IMUs' +X (KiCad's -X) points toward end A
const DeviceAxes IMU_NOMINAL_DEVICE_AXES = {{{1.0f, 0.0f, 0.0f}, {0.0f, -1.0f, 0.0f}, {0.0f, 0.0f, -1.0f}}};
constexpr float IMU_MOUNT_TOLERANCE = 0.02f;  // most the axes may be off unit length, or off perpendicular (as a dot product)

// Startup leveling, see Startup Leveling. The device stands vertical and at rest while it powers up (on the wall)
constexpr float LEVELING_SEC = 0.5f;  // seconds of accelerometer reads averaged into gravity at init
constexpr uint32_t LEVELING_READ_MS = static_cast<uint32_t>(1000.0f / IMU_ODR_HZ) + 1;  // a fresh sample each read
// The most reads LEVELING_SEC allows, since each waits LEVELING_READ_MS
constexpr int LEVELING_MAX_READS = static_cast<int>(LEVELING_SEC * 1000.0f / LEVELING_READ_MS) + 1;
// Most the measured up may be off the nominal mount's up, in degrees. Past it the device wasn't standing vertical at
// power-up, or the nominal mount is wrong. TODO: Tune to how far the frame can lean on its wall mount
constexpr float LEVELING_MAX_TILT_DEG = 20.0f;
// Most any axis of an IMU's reads may span over LEVELING_SEC, and its average's length may be off standard gravity, in
// m/s^2, for the frame to count as at rest. TODO: Tune against the IMUs' noise on the wall mount
constexpr float LEVELING_STILL_MPS2 = 0.5f;
// Most the two IMUs' ups may differ, in degrees. They're on one board, so more than their offsets means a bad IMU
constexpr float LEVELING_IMU_AGREEMENT_DEG = 5.0f;

// Tilt, see Tilt Detection. TODO: Check on a manikin that compressions' shaking doesn't leak into it
constexpr float TILT_BASELINE_SEC = 1.0f;  // seconds of reads after reset_kneel_failure_checks() averaged into the baseline

// Shove, see Shove
// 2 reads at the 20 Hz main loop: smooths out single-read noise but keeps a push of 0.1-0.3 s
constexpr float SHOVE_RECENT_WINDOW_SEC = 0.1f;
// Two compressions, a whole number so their shaking cancels out of the gravity (plus slow lean) average
constexpr float SHOVE_GRAVITY_WINDOW_SEC = 2.0f * 60.0f / motor::COMPRESSIONS_PER_MIN;
// The shove's averages run on their own clock, where a wait between reads (e.g. a pause) counts as at most this long. So
// the averages carry on from the last reads, instead of starting over from the first few shaken ones
constexpr float SHOVE_MAX_GAP_SEC = 0.25f;
// Reads kept for the shove's averages: SHOVE_GRAVITY_WINDOW_SEC at the 20 Hz main loop is about 22, with room to spare
constexpr size_t SHOVE_WINDOW_CAPACITY = 128;

// More samples in an IMU's FIFO than come in over SHOVE_MAX_GAP_SEC built up while it wasn't read (a state that doesn't
// read the IMUs). Draining them would hold the main loop about 2 ms a sample, so _read_imu() empties them unread
constexpr uint16_t IMU_FIFO_BACKLOG_SAMPLES = static_cast<uint16_t>(SFLP_ODR_HZ * SHOVE_MAX_GAP_SEC) + 1;

// One read in the shove's window
struct ShoveSample {
    float clock;  // shove clock time of the read, seconds
    Vec3 device;  // accelerometer reading in device axes, m/s^2
};

// Each IMU's latest reading and check state
struct ImuState {
    Vec3 accel = {0.0f, 0.0f, 0.0f};  // m/s^2, in IMU axes
    std::optional<Quaternion> quaternion;  // latest game rotation vector, none before the first one or after a backlog
    std::optional<uint32_t> emptied_ms;  // millis() _read_imu() last emptied the FIFO of a backlog, none before
    // Verdicts of the last tilt and shove checks, so only changes are printed, see _check_sensor_error()
    bool tilt_check_failing = false;
    bool shove_check_failing = false;
    // Tilt baseline, see _update_tilt() and reset_kneel_failure_checks()
    std::optional<uint32_t> tilt_baseline_start_ms;  // millis() of the baseline's first read, none before one
    Vec3 tilt_baseline_sum = {0.0f, 0.0f, 0.0f};  // up, in IMU axes, summed over the baseline's reads
    std::optional<Vec3> tilt_baseline;  // that sum once the baseline is taken, none while it's taken
    // Shove state, see _update_shove(). A ring buffer of reads over SHOVE_GRAVITY_WINDOW_SEC, oldest at shove_oldest
    ShoveSample shove_window[SHOVE_WINDOW_CAPACITY];
    size_t shove_oldest = 0;
    size_t shove_count = 0;
    float shove_clock = 0.0f;  // seconds, the clock the shove's averages run on, see SHOVE_MAX_GAP_SEC
    std::optional<uint32_t> shove_last_read_ms;  // millis() of the last read added
};

TwoWire _imu_wire(IMU_SDA_PIN, IMU_SCL_PIN);
LSM6DSV16XSensor _imu_u5(&_imu_wire, LSM6DSV16X_I2C_ADD_H);  // SA0 high, 0x6B
LSM6DSV16XSensor _imu_u6(&_imu_wire, LSM6DSV16X_I2C_ADD_L);  // SA0 low, 0x6A
LSM6DSV16XSensor* const _imus[IMU_COUNT] = {&_imu_u5, &_imu_u6};
ImuState _imu_states[IMU_COUNT];
DeviceAxes _device_axes = IMU_NOMINAL_DEVICE_AXES;  // both IMUs' device axes, leveled by init_sensors()

// Sensor starting and zeroed positions
float rotary_absolute_zero_position = 0.0f;  // The absolute position of rotary encoder on startup
float _rotary_zero_position = 0.0f;  // The zeroed position of the rotary encoder after zeroing

// Chest contact detection state, see _chest_contact_detected(). Its samples come from the motor's reply history on
// every read, so only what outlives that history is kept here: the baseline, and its sum while its window is open
std::optional<uint32_t> _descent_start_ms;  // millis() when the descent started, none while not detecting
std::optional<float> _contact_baseline_a;  // this descent's free-running push current, none until its window has passed
float _baseline_sum_a = 0.0f;  // push current of the baseline window's settled replies so far, summed
int _baseline_count = 0;  // replies in _baseline_sum_a
std::optional<uint32_t> _baseline_last_ms;  // timestamp of the newest reply _take_contact_baseline() has looked at
uint32_t _contact_settled_ms = 0;  // millis() until which the motor is settling and its current isn't trusted

// --- IMU reads ----------------------------------------------------------------------------------------------------

// Empty an IMU's FIFO unread, a backlog of samples (see IMU_FIFO_BACKLOG_SAMPLES): bypass mode clears it, then stream
// mode starts it again. Its game rotation vector is dropped as stale until a fresh one comes in. Returns false if a
// mode change failed
bool _empty_fifo(int index, uint16_t samples) {
    if (index < 0 || index >= IMU_COUNT) {
        LOG_ERROR("No IMU %d", index);
        return false;
    }
    LSM6DSV16XSensor& imu = *_imus[index];
    if (imu.FIFO_Set_Mode(LSM6DSV16X_BYPASS_MODE) != LSM6DSV16X_OK) {
        return false;
    }
    if (imu.FIFO_Set_Mode(LSM6DSV16X_STREAM_MODE) != LSM6DSV16X_OK) {
        return false;
    }
    ImuState& state = _imu_states[index];
    state.quaternion.reset();
    state.emptied_ms = millis();
    LOG_DEBUG("IMU %s FIFO emptied: %u samples had built up while it wasn't read", IMU_NAMES[index],
              (unsigned)samples);
    return true;
}


// Read an IMU's accelerometer, and empty its FIFO of game rotation vectors (the accelerometer and gyro fused on the
// chip into an orientation), keeping the latest. A backlog is emptied unread instead (_empty_fifo()), leaving no game
// rotation vector. Returns false if a read failed. Whether a game rotation vector has come in is the caller's to check
bool _read_imu(int index) {
    if (index < 0 || index >= IMU_COUNT) {
        LOG_ERROR("No IMU %d", index);
        return false;
    }
    LSM6DSV16XSensor& imu = *_imus[index];
    ImuState& state = _imu_states[index];

    int32_t accel_mg[3];
    if (imu.Get_X_Axes(accel_mg) != LSM6DSV16X_OK) {
        return false;
    }
    state.accel = {accel_mg[0] * MPS2_PER_MG, accel_mg[1] * MPS2_PER_MG, accel_mg[2] * MPS2_PER_MG};

    uint16_t samples = 0;
    if (imu.FIFO_Get_Num_Samples(&samples) != LSM6DSV16X_OK) {
        return false;
    }
    if (samples > IMU_FIFO_MAX_SAMPLES) {
        LOG_ERROR("IMU %s FIFO level %u is past its %u samples", IMU_NAMES[index], (unsigned)samples,
                  (unsigned)IMU_FIFO_MAX_SAMPLES);
        return false;
    }
    if (samples > IMU_FIFO_BACKLOG_SAMPLES) {
        return _empty_fifo(index, samples);
    }
    for (uint16_t i = 0; i < samples; i++) {
        uint8_t tag = 0;
        if (imu.FIFO_Get_Tag(&tag) != LSM6DSV16X_OK) {
            return false;
        }
        if (tag == SFLP_GAME_ROTATION_TAG) {
            float rotation[4];  // (i, j, k, real)
            if (imu.FIFO_Get_Rotation_Vector(rotation) != LSM6DSV16X_OK) {
                return false;
            }
            state.quaternion = Quaternion{rotation[0], rotation[1], rotation[2], rotation[3]};
        } else {
            // Only game rotation vectors are batched, but read anything else out so the FIFO moves on
            uint8_t data[6];
            if (imu.FIFO_Get_Data(data) != LSM6DSV16X_OK) {
                return false;
            }
        }
    }
    return true;
}


// Set an IMU up: accelerometer and gyro at IMU_ODR_HZ, the game rotation vector at SFLP_ODR_HZ, batched into the FIFO.
// Stops at the first call that fails. Returns NORMAL_OPERATION or ERROR_IMU_SETUP_FAILED
ErrorCode _configure_imu(int index) {
    if (index < 0 || index >= IMU_COUNT) {
        LOG_ERROR("No IMU %d", index);
        return ErrorCode::INTERNAL_ERROR;
    }
    LSM6DSV16XSensor& imu = *_imus[index];
    const char* failed = nullptr;
    if (imu.Enable_X() != LSM6DSV16X_OK) {
        failed = "accelerometer enable";
    } else if (imu.Enable_G() != LSM6DSV16X_OK) {
        failed = "gyro enable";
    } else if (imu.Set_X_FS(IMU_ACCEL_FULL_SCALE_G) != LSM6DSV16X_OK) {
        failed = "accelerometer full scale";
    } else if (imu.Set_G_FS(IMU_GYRO_FULL_SCALE_DPS) != LSM6DSV16X_OK) {
        failed = "gyro full scale";
    } else if (imu.Set_X_ODR(IMU_ODR_HZ) != LSM6DSV16X_OK) {
        failed = "accelerometer rate";
    } else if (imu.Set_G_ODR(IMU_ODR_HZ) != LSM6DSV16X_OK) {
        failed = "gyro rate";
    } else if (imu.Set_SFLP_ODR(SFLP_ODR_HZ) != LSM6DSV16X_OK) {
        failed = "game rotation vector rate";
    } else if (imu.Enable_Rotation_Vector() != LSM6DSV16X_OK) {
        failed = "game rotation vector enable";
    } else if (imu.FIFO_Set_Mode(LSM6DSV16X_STREAM_MODE) != LSM6DSV16X_OK) {
        failed = "FIFO stream mode";
    }
    if (failed != nullptr) {
        LOG_ERROR("IMU %s configuration failed: %s", IMU_NAMES[index], failed);
        return ErrorCode::ERROR_IMU_SETUP_FAILED;
    }
    return ErrorCode::NORMAL_OPERATION;
}


// Start an IMU: check it's there, set it up (_configure_imu()), then wait for its first game rotation vector, so a dead
// IMU fails init here instead of at zeroing
ErrorCode _init_imu(int index) {
    if (index < 0 || index >= IMU_COUNT) {
        LOG_ERROR("No IMU %d", index);
        return ErrorCode::INTERNAL_ERROR;
    }
    LSM6DSV16XSensor& imu = *_imus[index];
    if (imu.begin() != LSM6DSV16X_OK) {
        LOG_ERROR("IMU %s not found: it didn't start", IMU_NAMES[index]);
        return IMU_NO_REPLY_ERRORS[index];
    }
    uint8_t id = 0;
    if (imu.ReadID(&id) != LSM6DSV16X_OK) {
        LOG_ERROR("IMU %s not found: WHO_AM_I read failed", IMU_NAMES[index]);
        return IMU_NO_REPLY_ERRORS[index];
    }
    if (id != IMU_WHO_AM_I) {
        LOG_ERROR("IMU %s not found (WHO_AM_I 0x%02X, expected 0x%02X)", IMU_NAMES[index], id, IMU_WHO_AM_I);
        return IMU_NO_REPLY_ERRORS[index];
    }
    const ErrorCode error = _configure_imu(index);
    if (error != ErrorCode::NORMAL_OPERATION) {
        return error;
    }

    // The first read doesn't need the frame still
    const uint32_t start_ms = millis();
    for (uint32_t attempt = 0; attempt < IMU_FIRST_READ_TRIES; attempt++) {
        if (_read_imu(index) && _imu_states[index].quaternion) {
            return ErrorCode::NORMAL_OPERATION;
        }
        if (millis() - start_ms > IMU_FIRST_READ_TIMEOUT_MS) {
            break;
        }
        delay(IMU_FIRST_READ_POLL_MS);
    }
    LOG_ERROR("IMU %s gave no game rotation vector within %lu ms", IMU_NAMES[index],
              (unsigned long)IMU_FIRST_READ_TIMEOUT_MS);
    return ErrorCode::ERROR_IMU_SETUP_FAILED;
}


// --- IMU device axes ----------------------------------------------------------------------------------------------

float _dot(const Vec3& a, const Vec3& b) {
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
}


Vec3 _cross(const Vec3& a, const Vec3& b) {
    return {a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]};
}


// Check a set of device axes are unit length, perpendicular and right-handed (to within IMU_MOUNT_TOLERANCE), so a
// mistyped nominal mount, or a bad leveling, fails init instead of skewing the shove check. name says which set
ErrorCode _check_device_axes(const DeviceAxes& axes, const char* name) {
    const Vec3& device_x = axes[0];
    const Vec3& device_y = axes[1];
    const Vec3& device_z = axes[2];
    // Written so NaN fails too
    bool unit_length = true;
    for (const Vec3& axis : axes) {
        unit_length = unit_length && fabsf(sqrtf(_dot(axis, axis)) - 1.0f) <= IMU_MOUNT_TOLERANCE;
    }
    const bool perpendicular = fabsf(_dot(device_x, device_y)) <= IMU_MOUNT_TOLERANCE &&
                               fabsf(_dot(device_y, device_z)) <= IMU_MOUNT_TOLERANCE &&
                               fabsf(_dot(device_z, device_x)) <= IMU_MOUNT_TOLERANCE;
    const bool right_handed = _dot(_cross(device_x, device_y), device_z) >= 1.0f - IMU_MOUNT_TOLERANCE;
    if (!(unit_length && perpendicular && right_handed)) {
        LOG_ERROR("%s aren't unit length, perpendicular, right-handed axes", name);
        return ErrorCode::INTERNAL_ERROR;
    }
    return ErrorCode::NORMAL_OPERATION;
}


// An IMU reading (either IMU's, since they share axes) in device axes (device_x, device_y, device_z), see IMU mount
Vec3 _to_device_axes(const Vec3& reading) {
    return {_dot(_device_axes[0], reading), _dot(_device_axes[1], reading), _dot(_device_axes[2], reading)};
}


// --- Tilt Detection -----------------------------------------------------------------------------------------------
// The game rotation vector is the IMU's own fusion of accelerometer and gyro, so shoves and shaking barely move it. Its
// pitch and roll are held to gravity, but its heading has no reference and drifts, so only which way is up is taken
// from it. Tilt is the angle between up now and the baseline's up (averaged over TILT_BASELINE_SEC once the frame is
// placed), in any direction. Each read is compared on its own, since the chip's fusion already smooths it. An angle
// between two vectors is the same in any axes, so this needs no device axes. It's the same with the frame either way
// round, and the same if the chip's world has z down (both ups flip together).

// Which way is up, in the IMU's axes, from a game rotation vector (i, j, k, real): the world's z turned back into the
// IMU's axes, the bottom row of the quaternion's rotation matrix. Unit length for a unit quaternion. The heading
// doesn't change it, and neither does the quaternion's sign (q and -q are the same orientation)
Vec3 _up_from_quaternion(const Quaternion& quaternion) {
    const float i = quaternion[0], j = quaternion[1], k = quaternion[2], real = quaternion[3];
    return {2.0f * (i * k - real * j), 2.0f * (j * k + real * i), 1.0f - 2.0f * (i * i + j * j)};
}


// Degrees between two vectors of any length. atan2 of the cross and dot products stays accurate near 0, where acos of
// the dot product loses precision. NaN in either gives NaN
float _angle_deg(const Vec3& a, const Vec3& b) {
    const Vec3 cross = _cross(a, b);
    return degrees(atan2f(sqrtf(_dot(cross, cross)), _dot(a, b)));
}


// Add a read to an IMU's tilt baseline while it's taken, otherwise compare it with the baseline. Returns degrees
// tipped since the baseline, in any direction. None until TILT_BASELINE_SEC of reads after
// reset_kneel_failure_checks() have gone into the baseline. The read that completes it is compared with it too
std::optional<float> _update_tilt(ImuState& state, const Quaternion& quaternion, uint32_t now_ms) {
    const Vec3 up = _up_from_quaternion(quaternion);
    if (!state.tilt_baseline) {
        if (!state.tilt_baseline_start_ms) {
            state.tilt_baseline_start_ms = now_ms;
        }
        for (int axis = 0; axis < 3; axis++) {
            state.tilt_baseline_sum[axis] += up[axis];
        }
        if ((now_ms - *state.tilt_baseline_start_ms) * SEC_PER_MS < TILT_BASELINE_SEC) {
            return std::nullopt;
        }
        state.tilt_baseline = state.tilt_baseline_sum;  // a sum points the same way as an average
    }
    return _angle_deg(*state.tilt_baseline, up);
}


// --- Startup Leveling ---------------------------------------------------------------------------------------------
// The device powers up standing vertical and at rest (on the wall), so each accelerometer reads only gravity's
// reaction: up. init_sensors() averages LEVELING_SEC of reads from each IMU, checks the IMUs agree (they share a
// board) and adds their averages into one up. It then turns the nominal mount (IMU_NOMINAL_DEVICE_AXES) by the smallest
// rotation that puts its device_y on that up, so the board's and the frame's lean is measured, not assumed. Gravity
// can't show a turn about the vertical, so device_x and device_z keep the nominal mount's heading.

// Read both IMUs' accelerometers for LEVELING_SEC, averaging each IMU's reads in its own axes. Returns
// the IMU's no-reply error if a read fails, or ERROR_IMU_MOVED if one moved (any axis of its reads spanning more than LEVELING_STILL_MPS2)
ErrorCode _measure_gravity(Vec3 (&average)[IMU_COUNT]) {
    Vec3 low[IMU_COUNT];
    Vec3 high[IMU_COUNT];
    for (int index = 0; index < IMU_COUNT; index++) {
        average[index] = {0.0f, 0.0f, 0.0f};
        low[index] = {INFINITY, INFINITY, INFINITY};
        high[index] = {-INFINITY, -INFINITY, -INFINITY};
    }
    int reads = 0;
    const uint32_t start_ms = millis();
    for (; reads < LEVELING_MAX_READS && (millis() - start_ms) * SEC_PER_MS < LEVELING_SEC; reads++) {
        delay(LEVELING_READ_MS);
        for (int index = 0; index < IMU_COUNT; index++) {
            if (!_read_imu(index)) {
                LOG_ERROR("IMU %s read failed while leveling", IMU_NAMES[index]);
                return IMU_NO_REPLY_ERRORS[index];
            }
            for (int axis = 0; axis < 3; axis++) {
                const float reading = _imu_states[index].accel[axis];
                average[index][axis] += reading;
                low[index][axis] = min(low[index][axis], reading);
                high[index][axis] = max(high[index][axis], reading);
            }
        }
    }
    if (reads == 0) {  // LEVELING_SEC is positive, so the loop always reads
        LOG_ERROR("No IMU reads while leveling");
        return ErrorCode::INTERNAL_ERROR;
    }

    for (int index = 0; index < IMU_COUNT; index++) {
        for (int axis = 0; axis < 3; axis++) {
            const float span = high[index][axis] - low[index][axis];
            if (!(span <= LEVELING_STILL_MPS2)) {  // written so NaN fails too
                LOG_ERROR("IMU %s moved while leveling: its axis %d spanned %.2f m/s^2 (limit %g). The device must be "
                          "at rest as it powers up", IMU_NAMES[index], axis, span, LEVELING_STILL_MPS2);
                return ErrorCode::ERROR_IMU_MOVED;
            }
            average[index][axis] /= reads;
        }
    }
    return ErrorCode::NORMAL_OPERATION;
}


// Add the averages _measure_gravity() took into one up, in IMU axes (the IMUs share them). Returns ERROR_IMU_MOVED
// if an average is more than LEVELING_STILL_MPS2 off standard gravity (the frame was accelerating, e.g. carried), or
// ERROR_IMU_DISAGREE if the IMUs' ups are more than LEVELING_IMU_AGREEMENT_DEG apart
ErrorCode _combine_gravity(const Vec3 (&average)[IMU_COUNT], Vec3& up) {
    up = {0.0f, 0.0f, 0.0f};
    for (int index = 0; index < IMU_COUNT; index++) {
        const float length = sqrtf(_dot(average[index], average[index]));
        if (!(fabsf(length - STANDARD_GRAVITY_MPS2) <= LEVELING_STILL_MPS2)) {  // written so NaN fails too
            LOG_ERROR("IMU %s read %.2f m/s^2 while leveling, not gravity's %.2f (limit %g off). The device must be "
                      "at rest as it powers up", IMU_NAMES[index], length, STANDARD_GRAVITY_MPS2, LEVELING_STILL_MPS2);
            return ErrorCode::ERROR_IMU_MOVED;
        }
        // Each compared with the first
        const float apart_deg = _angle_deg(average[0], average[index]);
        if (!(apart_deg <= LEVELING_IMU_AGREEMENT_DEG)) {
            LOG_ERROR("IMUs %s and %s disagree on up by %.1f deg while leveling (limit %g)", IMU_NAMES[0],
                      IMU_NAMES[index], apart_deg, LEVELING_IMU_AGREEMENT_DEG);
            return ErrorCode::ERROR_IMU_DISAGREE;
        }
        for (int axis = 0; axis < 3; axis++) {
            up[axis] += average[index][axis];
        }
    }
    return ErrorCode::NORMAL_OPERATION;
}


// The nominal mount turned by the smallest rotation that takes its device_y onto up (IMU axes, any length). Rodrigues'
// formula: v cos + c x v + c (c . v) / (1 + cos), with c = device_y x unit up and cos = device_y . unit up. Returns
// ERROR_IMU_NOT_VERTICAL if up is more than LEVELING_MAX_TILT_DEG off the nominal device_y, which keeps cos well above -1
ErrorCode _level_device_axes(const Vec3& up, DeviceAxes& axes) {
    const Vec3& nominal_up = IMU_NOMINAL_DEVICE_AXES[1];
    const float length = sqrtf(_dot(up, up));
    const float tilt_deg = _angle_deg(nominal_up, up);
    if (!(length > 0.0f) || !(tilt_deg <= LEVELING_MAX_TILT_DEG)) {  // written so NaN fails too
        LOG_ERROR("The device was %.1f deg off vertical as it powered up (limit %g). It must stand vertical and at rest "
                  "as it powers up", tilt_deg, LEVELING_MAX_TILT_DEG);
        return ErrorCode::ERROR_IMU_NOT_VERTICAL;
    }
    const Vec3 unit_up = {up[0] / length, up[1] / length, up[2] / length};
    const Vec3 c = _cross(nominal_up, unit_up);
    const float cos_angle = _dot(nominal_up, unit_up);
    for (int i = 0; i < 3; i++) {
        const Vec3& v = IMU_NOMINAL_DEVICE_AXES[i];
        const Vec3 c_cross_v = _cross(c, v);
        const float along_c = _dot(c, v) / (1.0f + cos_angle);
        for (int axis = 0; axis < 3; axis++) {
            axes[i][axis] = v[axis] * cos_angle + c_cross_v[axis] + c[axis] * along_c;
        }
    }
    LOG_INFO("IMUs leveled: the device stood %.1f deg off the nominal mount's vertical", tilt_deg);
    return _check_device_axes(axes, "The leveled device axes");
}


// Level the device axes to the up the IMUs measure, see Startup Leveling. Only sets them if every step passes.
// Returns NORMAL_OPERATION, or the failing step's error
ErrorCode _level_imus() {
    Vec3 average[IMU_COUNT];
    ErrorCode error = _measure_gravity(average);
    if (error != ErrorCode::NORMAL_OPERATION) {
        return error;
    }
    Vec3 up;
    error = _combine_gravity(average, up);
    if (error != ErrorCode::NORMAL_OPERATION) {
        return error;
    }
    DeviceAxes leveled;
    error = _level_device_axes(up, leveled);
    if (error != ErrorCode::NORMAL_OPERATION) {
        return error;
    }
    _device_axes = leveled;
    return ErrorCode::NORMAL_OPERATION;
}


// Start both IMUs, then level their device axes (for the shove check) to the gravity they measure now. Returns
// NORMAL_OPERATION, or the failing step's error
ErrorCode _init_imus() {
    for (int index = 0; index < IMU_COUNT; index++) {
        const ErrorCode error = _init_imu(index);
        if (error != ErrorCode::NORMAL_OPERATION) {
            return error;
        }
    }
    const ErrorCode error = _check_device_axes(IMU_NOMINAL_DEVICE_AXES, "IMU_NOMINAL_DEVICE_AXES (sensing.cpp)");
    if (error != ErrorCode::NORMAL_OPERATION) {
        return error;
    }
    return _level_imus();
}


// --- Shove --------------------------------------------------------------------------------------------------------
// The raw accelerometer reading averaged over the last SHOVE_RECENT_WINDOW_SEC, minus its average over
// SHOVE_GRAVITY_WINDOW_SEC (gravity plus any slow lean), along device_x and device_z, is how hard the frame is
// accelerating along the floor. A shove reads one sign while the frame speeds up and the other as it stops. A slow
// slide barely accelerates, so this misses it; and a quick change of lean looks like a shove for a moment, since an
// accelerometer can't tell the two apart.

// Add an IMU's accelerometer reading to its shove window, for _shove_mps2(), and drop readings older than
// SHOVE_GRAVITY_WINDOW_SEC on the shove clock
void _update_shove(int index, uint32_t now_ms) {
    if (index < 0 || index >= IMU_COUNT) {
        LOG_ERROR("No IMU %d", index);
        return;
    }
    ImuState& state = _imu_states[index];
    if (state.shove_oldest >= SHOVE_WINDOW_CAPACITY || state.shove_count > SHOVE_WINDOW_CAPACITY) {
        LOG_ERROR("IMU %s shove window corrupted (oldest %u, %u reads), started over", IMU_NAMES[index],
                  (unsigned)state.shove_oldest, (unsigned)state.shove_count);
        state.shove_oldest = 0;
        state.shove_count = 0;
    }

    // A long wait between reads only moves the shove clock SHOVE_MAX_GAP_SEC
    if (state.shove_last_read_ms) {
        const float gap_sec = (now_ms - *state.shove_last_read_ms) * SEC_PER_MS;
        state.shove_clock += max(0.0f, min(gap_sec, SHOVE_MAX_GAP_SEC));
    }
    state.shove_last_read_ms = now_ms;

    // Full: drop the oldest, so the window covers a little less than SHOVE_GRAVITY_WINDOW_SEC
    if (state.shove_count == SHOVE_WINDOW_CAPACITY) {
        state.shove_oldest = (state.shove_oldest + 1) % SHOVE_WINDOW_CAPACITY;
        state.shove_count--;
    }
    state.shove_window[(state.shove_oldest + state.shove_count) % SHOVE_WINDOW_CAPACITY] =
        ShoveSample{state.shove_clock, _to_device_axes(state.accel)};
    state.shove_count++;

    // The newest read always stays
    for (size_t i = 0; i < SHOVE_WINDOW_CAPACITY && state.shove_count > 1 &&
                       state.shove_window[state.shove_oldest].clock < state.shove_clock - SHOVE_GRAVITY_WINDOW_SEC;
         i++) {
        state.shove_oldest = (state.shove_oldest + 1) % SHOVE_WINDOW_CAPACITY;
        state.shove_count--;
    }
}


// How hard the frame is accelerating along the floor, from the readings _update_shove() keeps for an IMU. Call it
// after _update_shove() for the latest read. Returns shove in m/s^2, (along device_x, along device_z), positive while
// accelerating toward end A, toward device_z. None while the tilt baseline is taken
std::optional<Shove> _shove_mps2(const ImuState& state) {
    if (!state.tilt_baseline || state.shove_count == 0) {
        return std::nullopt;
    }
    const float latest = state.shove_window[(state.shove_oldest + state.shove_count - 1) % SHOVE_WINDOW_CAPACITY].clock;
    float long_sum[2] = {0.0f, 0.0f};
    float short_sum[2] = {0.0f, 0.0f};
    int short_count = 0;
    for (size_t i = 0; i < state.shove_count; i++) {
        const ShoveSample& sample = state.shove_window[(state.shove_oldest + i) % SHOVE_WINDOW_CAPACITY];
        // device_x and device_z, the two along the floor
        long_sum[0] += sample.device[0];
        long_sum[1] += sample.device[2];
        if (sample.clock >= latest - SHOVE_RECENT_WINDOW_SEC) {
            short_sum[0] += sample.device[0];
            short_sum[1] += sample.device[2];
            short_count++;
        }
    }
    const float count = static_cast<float>(state.shove_count);
    return Shove{short_sum[0] / short_count - long_sum[0] / count, short_sum[1] / short_count - long_sum[1] / count};
}


// --- Checks -------------------------------------------------------------------------------------------------------

// Whether a check's reading is past its limit. Written so NaN counts as past it: a bad read fails the check
bool _exceeds(float value, float limit) {
    return !(value <= limit);
}


// Whether the frame has tipped too far since the tilt baseline, in any direction. None (the baseline is still being
// taken) passes. NaN fails
bool _tilt_exceeded(const SensorLimits& sensor_limits, const std::optional<float>& tilt_deg) {
    return tilt_deg && _exceeds(*tilt_deg, sensor_limits.tilt_deg);
}


// Whether the frame is being pushed along the floor harder than the limits, either way along either axis. None (the
// tilt baseline is still being taken) passes
bool _shove_detected(const SensorLimits& sensor_limits, const std::optional<Shove>& shove) {
    if (!shove) {
        return false;
    }
    return _exceeds(fabsf((*shove)[0]), sensor_limits.shove_x_mps2) ||
           _exceeds(fabsf((*shove)[1]), sensor_limits.shove_z_mps2);
}


// Print a check's new verdict: a failure (an error if it stops compressions, a warning if it's only printing, see
// KNEEL_FAILURE_ENFORCED), or passing again
void _report_check(int index, const char* check, bool failed, const char* reading) {
    if (index < 0 || index >= IMU_COUNT) {
        LOG_ERROR("No IMU %d", index);
        return;
    }
    if (!failed) {
        LOG_INFO("IMU %s %s passing again: %s", IMU_NAMES[index], check, reading);
    } else if (KNEEL_FAILURE_ENFORCED) {
        LOG_ERROR("IMU %s %s failed: %s", IMU_NAMES[index], check, reading);
    } else {
        LOG_WARNING("IMU %s %s failing (print only, compressions continue): %s", IMU_NAMES[index], check, reading);
    }
}


// Read an IMU for read_sensors(): its tilt and shove, each left none while unknown. Without a game rotation vector (its
// FIFO was just emptied of a backlog) there's no tilt this read. Returns the IMU's no-reply error if the read failed, or
// no game rotation vector came in within IMU_FIRST_READ_TIMEOUT_MS of the FIFO being emptied
ErrorCode _read_imu_checks(int index, uint32_t now_ms, std::optional<float>& tilt_deg, std::optional<Shove>& shove) {
    if (index < 0 || index >= IMU_COUNT) {
        LOG_ERROR("No IMU %d", index);
        return ErrorCode::INTERNAL_ERROR;
    }
    if (!_read_imu(index)) {
        LOG_ERROR("IMU %s read failed", IMU_NAMES[index]);
        return IMU_NO_REPLY_ERRORS[index];
    }
    ImuState& state = _imu_states[index];
    if (state.quaternion) {
        tilt_deg = _update_tilt(state, *state.quaternion, now_ms);
    } else if (!state.emptied_ms || millis() - *state.emptied_ms > IMU_FIRST_READ_TIMEOUT_MS) {
        LOG_ERROR("IMU %s gave no game rotation vector within %lu ms of its FIFO being emptied", IMU_NAMES[index],
                  (unsigned long)IMU_FIRST_READ_TIMEOUT_MS);
        return IMU_NO_REPLY_ERRORS[index];
    }
    _update_shove(index, now_ms);
    shove = _shove_mps2(state);
    return ErrorCode::NORMAL_OPERATION;
}


// Whether any sensor readings are out of intended range: the tilt check and the shove check, on each IMU. Prints each
// check's verdict when it changes, so failing reads don't flood the console. Each reading is none while the tilt
// baseline is taken, which passes.
// Returns NORMAL_OPERATION if readings are valid, ERROR_IMU_KNEEL_FAILURE if any check failed (the printed check names
// which). Only NORMAL_OPERATION while the checks are only printing (KNEEL_FAILURE_ENFORCED)
ErrorCode _check_sensor_error(const SensorLimits& sensor_limits, const std::optional<float> (&tilt_deg)[IMU_COUNT],
                             const std::optional<Shove> (&shove)[IMU_COUNT]) {
    bool any_failed = false;
    for (int index = 0; index < IMU_COUNT; index++) {
        ImuState& state = _imu_states[index];
        char reading[120];  // a reading cut short still prints

        // A verdict only changes with a reading: reset_kneel_failure_checks() sets both passing while there's none
        const bool tilt_failed = _tilt_exceeded(sensor_limits, tilt_deg[index]);
        if (tilt_deg[index] && tilt_failed != state.tilt_check_failing) {
            state.tilt_check_failing = tilt_failed;
            (void)snprintf(reading, sizeof(reading), "tilt %.1f deg since the baseline (limit %g)", *tilt_deg[index],
                     sensor_limits.tilt_deg);
            _report_check(index, "tilt check", tilt_failed, reading);
        }

        const bool shove_found = _shove_detected(sensor_limits, shove[index]);
        if (shove[index] && shove_found != state.shove_check_failing) {
            state.shove_check_failing = shove_found;
            (void)snprintf(reading, sizeof(reading), "shove %+.2f m/s^2 along device_x (limit %g), %+.2f along device_z "
                     "(limit %g)", (*shove[index])[0], sensor_limits.shove_x_mps2, (*shove[index])[1],
                     sensor_limits.shove_z_mps2);
            _report_check(index, "shove check", shove_found, reading);
        }

        any_failed = any_failed || tilt_failed || shove_found;
    }

    if (KNEEL_FAILURE_ENFORCED && any_failed) {
        return ErrorCode::ERROR_IMU_KNEEL_FAILURE;
    }
    return ErrorCode::NORMAL_OPERATION;
}


// Whether a sample's motor current can be trusted: it came after the motor settled (_contact_settled_ms)
bool _contact_sample_settled(const motor::MotorState& state) {
    return static_cast<int32_t>(state.timestamp_ms - _contact_settled_ms) > 0;
}

// Forget the baseline and everything summed into it, for a new descent or a restart before the baseline is taken
void _reset_contact_baseline() {
    _contact_baseline_a.reset();
    _baseline_sum_a = 0.0f;
    _baseline_count = 0;
    _baseline_last_ms.reset();
}

// Note any reply that wasn't in position mode: the moteus restarting from rest. When a stalled main loop trips its
// watchdog (MODE_POSITION_TIMEOUT), motor.cpp clears that with a stop and the next command starts the descent again
// from rest, with a current spike the chest didn't cause. So the motor settles again for CONTACT_SETTLE_SEC from the
// last such reply, and before the baseline is taken, detection starts over from it (its window would hold the spike)
void _note_motor_restarts(const motor::MotorState* states, size_t count) {
    if (states == nullptr && count > 0) {
        LOG_ERROR("No moteus replies to check for a restart");
        return;
    }
    const uint32_t settle_ms = static_cast<uint32_t>(CONTACT_SETTLE_SEC * 1000.0f);
    for (size_t i = 0; i < count; i++) {
        if (states[i].mode == motor::MODE_POSITION) {
            continue;
        }
        const uint32_t restart_ms = states[i].timestamp_ms;
        if (static_cast<int32_t>(restart_ms + settle_ms - _contact_settled_ms) <= 0) {
            continue;  // already noted
        }
        if (_contact_sample_settled(states[i])) {  // a new restart, not the same one's next reply
            LOG_WARNING("Chest contact detection: the motor restarted (mode %d) %.2f s into the descent, its current "
                        "is ignored for %g s", states[i].mode, (restart_ms - *_descent_start_ms) * SEC_PER_MS,
                        CONTACT_SETTLE_SEC);
        }
        _contact_settled_ms = restart_ms + settle_ms;
        if (!_contact_baseline_a) {
            _descent_start_ms = restart_ms;
            _reset_contact_baseline();
        }
    }
}

// millis() when the baseline window ends: CONTACT_SETTLE_SEC + CONTACT_BASELINE_SEC into the descent, which started at
// descent_start_ms
uint32_t _baseline_window_end_ms(uint32_t descent_start_ms) {
    return descent_start_ms + static_cast<uint32_t>((CONTACT_SETTLE_SEC + CONTACT_BASELINE_SEC) * 1000.0f);
}

// Sum the replies not looked at yet that are settled and inside the baseline window, as push current. The sum outlives
// the motor's reply history, which only just covers the window (one motor revolution) between two reads. Once a later
// reply shows the window is over, takes the baseline: the sum's average. No settled reply in the window means nothing
// to compare against: the motor not replying stops the descent as a motor failure anyway. Returns whether it's taken
bool _take_contact_baseline(const motor::MotorState* states, size_t count) {
    if (states == nullptr || !_descent_start_ms) {
        return false;
    }
    const uint32_t window_end_ms = _baseline_window_end_ms(*_descent_start_ms);
    bool window_over = false;
    for (size_t i = 0; i < count; i++) {
        const uint32_t timestamp_ms = states[i].timestamp_ms;
        if (_baseline_last_ms && static_cast<int32_t>(timestamp_ms - *_baseline_last_ms) <= 0) {
            continue;  // summed (or passed over) on an earlier read
        }
        _baseline_last_ms = timestamp_ms;
        if (static_cast<int32_t>(timestamp_ms - window_end_ms) >= 0) {
            window_over = true;
            continue;
        }
        const float push_a = push_current_a(states[i].q_current, motor::BLDC_ROTATIONS_PER_M);
        if (_contact_sample_settled(states[i]) && isfinite(push_a)) {
            _baseline_sum_a += push_a;
            _baseline_count++;
        }
    }
    if (!window_over || _baseline_count <= 0) {
        return false;
    }
    _contact_baseline_a = _baseline_sum_a / static_cast<float>(_baseline_count);
    LOG_DEBUG("Contact detection baseline: %.2f A pushing, from %d replies", *_contact_baseline_a, _baseline_count);
    return true;
}

// Whether the plunger has reached the chest during the zeroing descent. Called by read_sensors() on every ZEROING
// read, and looks at every motor reply the motor module still keeps (motor::STATE_HISTORY_LENGTH, far more than come
// in between reads), so a rise that's over by the time of the read still counts:
// 1. Ignore the current for CONTACT_SETTLE_SEC after the descent starts, while the motor accelerates, and again after
//    any restart (_note_motor_restarts())
// 2. Average the push current over the next CONTACT_BASELINE_SEC, one motor revolution: the free-running baseline,
//    kept once its window has passed (_take_contact_baseline())
// 3. Contact once the push current, averaged over CONTACT_AVERAGE_REPLIES replies, is more than CONTACT_THRESHOLD_A
//    above the baseline for CONTACT_SPIKE_SAMPLES averages in a row (find_contact())
// Returns NORMAL_OPERATION and whether there's contact (false before init_contact_detection()), or find_contact()'s
// INTERNAL_ERROR
std::pair<ErrorCode, bool> _chest_contact_detected() {
    if (!_descent_start_ms) {
        return {ErrorCode::NORMAL_OPERATION, false};
    }
    static motor::MotorState states[motor::STATE_HISTORY_LENGTH];
    const size_t count = motor::get_states_since(*_descent_start_ms, states, motor::STATE_HISTORY_LENGTH);
    _note_motor_restarts(states, count);
    if (!_contact_baseline_a && !_take_contact_baseline(states, count)) {
        return {ErrorCode::NORMAL_OPERATION, false};
    }

    // Only settled replies past the baseline window are compared. The rest are NaN, which starts the averaging over
    const uint32_t window_end_ms = _baseline_window_end_ms(*_descent_start_ms);
    float push_a[motor::STATE_HISTORY_LENGTH];
    for (size_t i = 0; i < count; i++) {
        const bool compared = _contact_sample_settled(states[i]) &&
                              static_cast<int32_t>(states[i].timestamp_ms - window_end_ms) >= 0;
        push_a[i] = compared ? push_current_a(states[i].q_current, motor::BLDC_ROTATIONS_PER_M) : NAN;
    }
    ErrorCode error = ErrorCode::NORMAL_OPERATION;
    std::optional<ContactFound> found;
    std::tie(error, found) = find_contact(push_a, count, *_contact_baseline_a, CONTACT_SETTINGS);
    if (error != ErrorCode::NORMAL_OPERATION || !found) {
        return {error, false};
    }
    if (found->index >= count) {
        return {ErrorCode::INTERNAL_ERROR, false};  // find_contact() points past what it was given
    }
    const uint32_t found_ms = states[found->index].timestamp_ms - *_descent_start_ms;
    LOG_INFO("Chest contact: %.2f A pushing (averaged) vs baseline %.2f A, %.2f s into the descent", found->average_a,
             *_contact_baseline_a, static_cast<float>(found_ms) * SEC_PER_MS);
    return {ErrorCode::NORMAL_OPERATION, true};
}

}  // namespace


float push_current_a(float q_current_a, float rotations_per_m) {
    if (!isfinite(q_current_a) || !isfinite(rotations_per_m) || rotations_per_m == 0.0f) {
        return NAN;
    }
    return rotations_per_m < 0.0f ? -q_current_a : q_current_a;
}


std::pair<ErrorCode, std::optional<ContactFound>> find_contact(const float* push_a, size_t count, float baseline_a,
                                                               const ContactSettings& settings) {
    const bool valid = push_a != nullptr && isfinite(baseline_a) && isfinite(settings.threshold_a) &&
                       settings.threshold_a > 0.0f && settings.average_replies >= 1 &&
                       settings.average_replies <= CONTACT_AVERAGE_MAX_REPLIES && settings.spike_samples >= 1;
    if (!valid) {
        LOG_ERROR("find_contact(): invalid arguments (baseline %f A, threshold %f A, %d replies, %d in a row)",
                  baseline_a, settings.threshold_a, settings.average_replies, settings.spike_samples);
        return {ErrorCode::INTERNAL_ERROR, std::nullopt};
    }
    float window[CONTACT_AVERAGE_MAX_REPLIES] = {};
    int next = 0;    // where the next value goes in window
    int filled = 0;  // values in window since the averaging last started over, up to settings.average_replies
    int run = 0;     // averages in a row over the threshold
    for (size_t i = 0; i < count; i++) {
        if (!isfinite(push_a[i])) {
            filled = 0;
            run = 0;
            continue;
        }
        window[next] = push_a[i];
        next = (next + 1) % settings.average_replies;
        filled = filled < settings.average_replies ? filled + 1 : filled;
        if (filled < settings.average_replies) {
            continue;
        }
        float sum_a = 0.0f;
        for (int k = 0; k < settings.average_replies; k++) {
            sum_a += window[k];
        }
        const float average_a = sum_a / static_cast<float>(settings.average_replies);
        if (!isfinite(average_a)) {  // finite values too big to add up: not a current the moteus can report
            filled = 0;
            run = 0;
            continue;
        }
        run = average_a - baseline_a > settings.threshold_a ? run + 1 : 0;
        if (run >= settings.spike_samples) {
            return {ErrorCode::NORMAL_OPERATION, ContactFound{i, average_a}};
        }
    }
    return {ErrorCode::NORMAL_OPERATION, std::nullopt};
}


ErrorCode init_i2c3_bus() {
    LOG_DEBUG("Starting I2C3 at %lu Hz", (unsigned long)IMU_I2C_CLOCK_HZ);
    _imu_wire.begin();
    _imu_wire.setClock(IMU_I2C_CLOCK_HZ);
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode init_sensors() {
    LOG_DEBUG("Initializing sensors...");

    if (IMUS_ENABLED) {
        const ErrorCode error = _init_imus();
        if (error != ErrorCode::NORMAL_OPERATION) {
            return error;
        }
    } else {
        LOG_WARNING("The IMUs are OFF (SKIP_IMUS): no tilt or shove checks, so no kneel failure. I2C3 carries only the "
                    "PMM's SMBus. Unset SKIP_IMUS in platformio.ini to turn them on");
    }

    // Zero the position sensors
    if (motor::get_state().stale) {
        LOG_ERROR("Rotary encoder absolute zeroing failed: no reply from the moteus");
        return ErrorCode::ERROR_MOTOR_NO_REPLY;
    }
    _rotary_zero_position = motor::get_rotary_position();
    rotary_absolute_zero_position = _rotary_zero_position;

    reset_kneel_failure_checks();
    if (!KNEEL_FAILURE_ENFORCED) {
        LOG_WARNING("IMU kneel failure checks are OFF (print only): a kneel failure won't stop compressions. Set "
                    "KNEEL_FAILURE_ENFORCED in sensing.cpp to turn them on");
    }

    LOG_INFO("Sensors initialized");
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode read_sensors(ControlMode control_mode) {
    const SensorLimits* sensor_limits = nullptr;
    switch (control_mode) {
        case ControlMode::ZEROING:
            sensor_limits = &ZEROING_LIMITS;
            break;
        case ControlMode::COMPRESSIONS:
        case ControlMode::PAUSE_RETRACT:
            sensor_limits = &COMPRESSION_LIMITS;
            break;
        default:
            LOG_ERROR("Invalid control mode for sensor reading: %s", control_mode_name(control_mode));
            return ErrorCode::INTERNAL_ERROR;
    }

    // Tilt and shove from each IMU's reading, see Tilt Detection and Shove. With the IMUs off (IMUS_ENABLED) there's
    // neither, which passes
    const uint32_t now_ms = millis();
    std::optional<float> tilt_deg[IMU_COUNT];
    std::optional<Shove> shove[IMU_COUNT];
    for (int index = 0; IMUS_ENABLED && index < IMU_COUNT; index++) {
        const ErrorCode imu_error = _read_imu_checks(index, now_ms, tilt_deg[index], shove[index]);
        if (imu_error != ErrorCode::NORMAL_OPERATION) {
            return imu_error;
        }
    }

    // Check readings against limits for the current control mode. A failed check is passed on as it is, and wins:
    // chest contact on the same read can't hide it
    const ErrorCode check_result = _check_sensor_error(*sensor_limits, tilt_deg, shove);
    if (check_result != ErrorCode::NORMAL_OPERATION) {
        return check_result;
    }

    // Zeroing case: chest contact finishes zeroing
    if (control_mode == ControlMode::ZEROING) {
        bool contact = false;
        ErrorCode contact_error = ErrorCode::NORMAL_OPERATION;
        std::tie(contact_error, contact) = _chest_contact_detected();
        if (contact_error != ErrorCode::NORMAL_OPERATION) {
            return contact_error;
        }
        if (contact) {
            LOG_INFO("Zeroing complete: chest contact detected");
            return ErrorCode::ZEROING_FINISHED;
        }
    }

    return ErrorCode::NORMAL_OPERATION;
}


TwoWire& get_i2c3_bus() {
    return _imu_wire;
}


ErrorCode zero_position() {
    if (motor::get_state().stale) {
        LOG_ERROR("Failed to set zeroed positions for sensors: no reply from the moteus");
        return ErrorCode::ERROR_MOTOR_NO_REPLY;
    }
    _rotary_zero_position = motor::get_rotary_position();
    LOG_INFO("Zeroed positions set: Rotary %f", _rotary_zero_position);
    return ErrorCode::NORMAL_OPERATION;
}


float get_rotary_zero_position() {
    return _rotary_zero_position;
}


float get_rotary_absolute_zero_position() {
    return rotary_absolute_zero_position;
}


std::pair<ErrorCode, float> get_battery_voltage() {
    const std::optional<float> battery_v = pmm::get_status().battery_v;
    if (!battery_v) {
        LOG_ERROR("Battery voltage unknown: no recent reading from the battery");
        return {ErrorCode::ERROR_BATTERY_NO_REPLY, 0.0f};
    }
    return {ErrorCode::NORMAL_OPERATION, *battery_v};
}


ErrorCode battery_check() {
    LOG_DEBUG("Checking battery voltage...");
    ErrorCode error = ErrorCode::NORMAL_OPERATION;
    float battery_v = 0.0f;
    std::tie(error, battery_v) = get_battery_voltage();
    if (error != ErrorCode::NORMAL_OPERATION) {
        return error;
    }
    if (battery_v < BATTERY_THRESHOLD_V) {
        LOG_ERROR("Battery low: %.1f V, threshold %.1f V", battery_v, BATTERY_THRESHOLD_V);
        return ErrorCode::ERROR_BATTERY_LOW;
    }
    return ErrorCode::NORMAL_OPERATION;
}


std::pair<ErrorCode, bool> off_wall_power() {
    return {ErrorCode::NORMAL_OPERATION, pmm::get_status().wall_connected == false};
}


ErrorCode check_hinges() {
    // TODO: Read HINGE_SWITCH_PINS (pins.h, INPUT_PULLUP, switch to GND) once the switches are fitted, and return an
    // error naming any hinge that didn't close
    return ErrorCode::NORMAL_OPERATION;
}


void init_contact_detection() {
    _descent_start_ms = millis();  // only replies from after the descent started count
    _reset_contact_baseline();
    _contact_settled_ms = *_descent_start_ms + static_cast<uint32_t>(CONTACT_SETTLE_SEC * 1000.0f);
    LOG_DEBUG("Chest contact detection started");
}



void reset_kneel_failure_checks() {
    for (ImuState& state : _imu_states) {
        state.tilt_baseline_start_ms.reset();
        state.tilt_baseline_sum = {0.0f, 0.0f, 0.0f};
        state.tilt_baseline.reset();
        state.shove_oldest = 0;
        state.shove_count = 0;
        state.tilt_check_failing = false;
        state.shove_check_failing = false;
    }
}

}  // namespace sensing
