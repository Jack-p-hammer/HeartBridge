// sensing.h
// Reading and validating the sensors: the rotary encoder (from the moteus) and the two IMUs (main board U5 and U6,
// LSM6DSV16X on I2C3). Non-blocking, called through read_sensors() by actuation every tick.
//
// Each IMU's readings are validated by two checks (check_sensor_error()), each with a limit per control mode. Any check
// failing on either IMU is a kneel failure: the frame has moved, so the rescuers kneeling on it aren't holding it in
// place.
// - Tilt check: how far the frame has tilted since it was placed on the patient, from the IMU's game rotation vector
//   (its sensor fusion, SFLP). See Tilt Detection in sensing.cpp
// - Shove check: how hard the frame is being pushed along the floor, from the raw accelerometer in device axes. The
//   axes are leveled to gravity at power-up, see Startup Leveling. See Shove
// KNEEL_FAILURE_ENFORCED decides whether a kneel failure stops compressions; both checks always run.
//
// Chest contact during the zeroing descent is found from the motor current, see _chest_contact_detected().
//
// BEFORE AND DURING ZEROING, THE zero_position VARIABLES MUST EQUAL THE absolute_zero_position VARIABLES
#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <utility>
#include "Enums/error_codes.h"
#include "Enums/control_modes.h"

// BENCH ONLY: 1 turns the IMUs off (sensing.cpp's IMUS_ENABLED), set in platformio.ini. They're never started or read,
// so there's no startup leveling and no tilt or shove check (no kneel failure), and I2C3 carries only the PMM35's and
// battery's SMBus traffic. Unset, both IMUs are used
#ifndef SKIP_IMUS
#define SKIP_IMUS 0
#endif

namespace sensing {

// Start I2C3, the IMUs' bus, at 50 kHz (sensing.cpp's IMU_I2C_CLOCK_HZ): it's J11's SMBus too, so the PMM35 and its
// battery are on it. Its own step, so pmm::init() can run (and wait out the PMM's battery authentication) before
// init_sensors() talks to the IMUs. Returns NORMAL_OPERATION
ErrorCode init_i2c3_bus();

// Start both IMUs, level their device axes to gravity (sensing.cpp's Startup Leveling: the device must stand vertical
// and at rest, about half a second), and take the rotary encoder's startup (absolute zero) position. Call after
// motor::init(), init_i2c3_bus() and pmm::init(). Returns NORMAL_OPERATION if every sensor came up and the device was
// vertical and still, otherwise what failed: an ERROR_IMU_* error, or ERROR_MOTOR_NO_REPLY for the rotary encoder. With
// SKIP_IMUS, only the rotary encoder: the IMUs aren't touched
ErrorCode init_sensors();

// Read and validate sensor readings for control mode-appropriate limits. Returns NORMAL_OPERATION if readings are
// valid, ERROR_IMU_KNEEL_FAILURE (see check_sensor_error()), ERROR_IMU_U5_NO_REPLY or
// ERROR_IMU_U6_NO_REPLY if a read failed, or INTERNAL_ERROR for any other control mode. ZEROING_FINISHED on chest contact while zeroing, only if the readings are valid: a failure on the same read wins
ErrorCode read_sensors(ControlMode control_mode);

// I2C3, started by init_i2c3_bus(). The main board's PMM port (J11) is on it too, so pmm::init() takes it
TwoWire& get_i2c3_bus();

// Set the rotary encoder's zeroed position. Call once zeroing is complete, with the plunger at the zeroed position.
// Returns NORMAL_OPERATION, or ERROR_MOTOR_NO_REPLY if the motor hasn't replied yet
ErrorCode zero_position();

float get_rotary_zero_position();           // Zeroed (chest contact) position of the rotary encoder, in rotations
float get_rotary_absolute_zero_position();  // Startup (top of ball screw travel) position, in rotations

// The battery's voltage, from its Voltage() through the PMM (pmm::get_status(), read by pmm::init(), then polled).
// Returns NORMAL_OPERATION and the voltage in volts, or ERROR_BATTERY_NO_REPLY and 0 if there's no recent reading
// (before pmm::init(), or the battery silent for pmm.cpp's VALUE_STALE_MS)
std::pair<ErrorCode, float> get_battery_voltage();

// Ensure sufficient charge for operation, from get_battery_voltage(). Returns NORMAL_OPERATION if the battery is
// sufficient, ERROR_BATTERY_LOW if not, ERROR_BATTERY_NO_REPLY if there's no recent reading.
// TODO: Split into a startup check with a higher threshold, so a run doesn't die midway, and continuous monitoring
ErrorCode battery_check();

// Whether the device is off the wall supply: the PMM's debounced wall flag (pmm::get_status().wall_connected) reads
// disconnected. False while it's unknown (before the PMM's first few ChargerStatus() reads, or once they stop; a PMM
// that stops answering is ERROR_PMM_NO_REPLY, see pmm::get_last_error()). The device hangs on the wall supply like a fire
// extinguisher until it's needed. Returns NORMAL_OPERATION, and whether it's off the wall
std::pair<ErrorCode, bool> off_wall_power();

// Whether every hinge of the frame closed when it was unfolded, from the hinge limit switches (pins.h).
// TODO: PLACEHOLDER, the switches aren't fitted yet: always NORMAL_OPERATION
ErrorCode check_hinges();

// Start chest contact detection, at the start of the zeroing descent (actuation::init_zeroing()). Clears any earlier
// detection, so a repeat zeroing (e.g. after a kneel failure) starts over. Until it's called, no contact is reported
void init_contact_detection();

// Start the kneel failure checks over, once the frame is placed on the patient (actuation::init_zeroing()): a new tilt
// baseline from the next TILT_BASELINE_SEC of reads. Until then there's no tilt or shove, and both checks pass
void reset_kneel_failure_checks();

}  // namespace sensing
