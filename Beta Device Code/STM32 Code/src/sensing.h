// sensing.h
// Reading and validating the sensors: the rotary encoder (from the moteus) and the two IMUs (main board U5 and U6,
// LSM6DSV16X on I2C3). Non-blocking, called through read_sensors() by actuation every tick.
//
// Each IMU's readings are validated by two checks (check_sensor_error()), each with a limit per control mode. Any check
// failing on either IMU is a kneel failure: the frame has moved, so the rescuers kneeling on it aren't holding it in
// place.
// - Tilt check: how far the frame has tilted since it was placed on the patient, from the IMU's game rotation vector
//   (its sensor fusion, SFLP). See Tilt Detection in sensing.cpp
// - Shove check: how hard the frame is being pushed along the floor, from the raw accelerometer. See Shove
// KNEEL_FAILURE_ENFORCED decides whether a kneel failure stops compressions; both checks always run.
//
// Chest contact during the zeroing descent is found from the motor current, see _chest_contact_detected().
//
// BEFORE AND DURING ZEROING, THE zero_position VARIABLES MUST EQUAL THE absolute_zero_position VARIABLES
#pragma once

#include <Arduino.h>
#include "Enums/error_codes.h"
#include "Enums/control_modes.h"

namespace sensing {

// Start I2C3 and both IMUs, check the IMU device axes, and take the rotary encoder's startup (absolute zero) position.
// Call after motor::init(). Returns NORMAL_OPERATION if every sensor came up, ERROR_INIT_FAILURE otherwise
ErrorCode init_sensors();

// Read and validate sensor readings for control mode-appropriate limits. Returns NORMAL_OPERATION if readings are
// valid, ERROR_IMU_KNEEL_FAILURE (see check_sensor_error()), ZEROING_FINISHED on chest contact while zeroing (whatever
// else was found), ERROR_SENSOR_FAILURE otherwise
ErrorCode read_sensors(ControlMode control_mode);

// Set the rotary encoder's zeroed position. Call once zeroing is complete, with the plunger at the zeroed position.
// Returns NORMAL_OPERATION, or ERROR_SENSOR_FAILURE if the motor hasn't replied yet
ErrorCode zero_position();

float get_rotary_zero_position();           // Zeroed (chest contact) position of the rotary encoder, in rotations
float get_rotary_absolute_zero_position();  // Startup (top of ball screw travel) position, in rotations

// Ensure sufficient charge for operation. Returns NORMAL_OPERATION if the battery is sufficient, ERROR_LOW_BATTERY if
// not, ERROR_MOTOR_FAILURE if the moteus hasn't replied with a voltage.
// TODO: Split into a startup check with a higher threshold, so a run doesn't die midway, and continuous monitoring.
// TODO: Read the battery from the RRC PMM35 (SMBus on J11) once it's implemented
ErrorCode battery_check();

// Whether every hinge of the frame closed when it was unfolded, from the hinge limit switches (pins.h).
// TODO: PLACEHOLDER, the switches aren't fitted yet: always NORMAL_OPERATION
ErrorCode check_hinges();

// Start chest contact detection, at the start of the zeroing descent (actuation::zeroing()). Clears any earlier
// detection, so a repeat zeroing (e.g. after a kneel failure) starts over
void init_contact_detection();

// Stop chest contact detection and forget any detection, e.g. when a new zeroing starts. Until
// init_contact_detection() is called again, no contact is reported
void reset_contact_detection();

// Start the kneel failure checks over, once the frame is placed on the patient (actuation::init_zeroing()): a new tilt
// baseline from the next TILT_BASELINE_SEC of reads. Until then there's no tilt or shove, and both checks pass
void reset_kneel_failure_checks();

}  // namespace sensing
