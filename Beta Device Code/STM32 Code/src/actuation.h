// actuation.h
// Plunger actuation: zeroing, compressions, pause, abort and retraction. These functions are non-blocking.
//
// The plunger rides one long ball screw driven by the moteus-driven BLDC (motor.cpp), which does all of zeroing
// (descending until the motor current shows chest contact) and compressions. It's assumed to start fully retracted,
// at the top of the ball screw.
//
// NOTE: ALL SETPOINTS ARE IN METERS, AND COMPRESSION SETPOINTS ARE RELATIVE TO ZEROED POSITION. DO NOT CONVERT TO
// ROTATIONS, THAT IS ALL DONE WITHIN motor.cpp
#pragma once

#include <Arduino.h>
#include <utility>
#include "Enums/error_codes.h"

namespace actuation {

// Start the moteus-x1 over CAN-FD. Returns NORMAL_OPERATION if successful, ERROR_INIT_FAILURE if failed
ErrorCode init_motor();

// Check the motor is responding (replying and following commands, see motor::get_last_error()). Non-blocking. Call
// every tick once the motor is up, so the motor not responding aborts from any state. Returns NORMAL_OPERATION if the
// motor is responding, ERROR_MOTOR_FAILURE otherwise
ErrorCode check_motor();

// Start zeroing at its first stage and clear any earlier chest contact detection (e.g. from a zeroing before a kneel
// failure). Also starts the kneel failure checks over, since the frame has just been placed on the patient with the
// rescuers on the knee pads. Returns NORMAL_OPERATION
ErrorCode init_zeroing();

// Perform the zeroing procedure. Call every tick until it returns something other than NORMAL_OPERATION. Runs in
// stages, each with its own timeout:
// 1. PLUNGER_READY: hold the plunger at BALL_SCREW_TOP_CLEARANCE_M below the top of travel until it's there
// 2. DESCENT: descend the plunger at constant velocity until read_sensors() sees the motor current spike on chest
//    contact, then hold it there. Fails if it reaches ZEROING_PLUNGER_TRAVEL_LIMIT_M first
// Sensors are read every tick in every stage, so a kneel or sensor failure stops zeroing in either of them.
// Returns NORMAL_OPERATION while zeroing, ZEROING_FINISHED when finished, ERROR_ZEROING_FAILURE if failed (a stage
// timed out, or the plunger reached its travel limit), ERROR_MOTOR_FAILURE on a motor failure, or read_sensors()'s
// failure
ErrorCode zeroing();

// Restart the compression waveform from the start of a down stroke. Returns NORMAL_OPERATION, and the start of the
// compressions (millis())
std::pair<ErrorCode, uint32_t> init_compressions();

// Perform compressions. Returns NORMAL_OPERATION while compressing, ERROR_IMU_KNEEL_FAILURE on a kneel failure,
// ERROR_SENSOR_FAILURE on any other sensor failure, ERROR_MOTOR_FAILURE on a motor failure
ErrorCode compressions();

// Pause compressions by returning the plunger to the zeroed position. Returns NORMAL_OPERATION if successful,
// ERROR_IMU_KNEEL_FAILURE on a kneel failure, ERROR_SENSOR_FAILURE on any other sensor failure, ERROR_MOTOR_FAILURE on
// a motor failure
ErrorCode pause_compressions();

// Return the plunger to the top of its ball screw travel for an abort, as fast as possible: doesn't read sensors. Can
// be called every tick. Returns NORMAL_OPERATION if successful, ERROR_MOTOR_FAILURE if the motor command fails
ErrorCode abort_compressions();

// Retract the plunger home, to the top of its ball screw travel (its startup position), the same way as
// abort_compressions(). Call every tick until home. Like abort_compressions(), doesn't read sensors. Takes the place of
// the Pi's retract_carriage(), since the ball screw is the only axis.
// Returns NORMAL_OPERATION if successful, ERROR_MOTOR_FAILURE if failed, and whether the plunger is home
std::pair<ErrorCode, bool> retract_plunger();

}  // namespace actuation
