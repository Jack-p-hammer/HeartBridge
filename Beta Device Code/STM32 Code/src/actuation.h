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
#include "motor.h"

namespace actuation {

// Plunger travel of each compression, in cm: 2 in, the bottom of the AHA's adult chest depth (5 to 6 cm, 2 to 2.4 in).
// Padding and flex take up some of the travel before the chest moves, so the chest moves less than this. How much less
// hasn't been measured. TODO: Check that the chest moves 5 to 6 cm on a manikin, before the device is used on anyone
constexpr float COMPRESSION_DEPTH_CM = 5.08f;

// Deepest the chest may be found, in meters below the top of the ball screw, leaving room for a full compression below
// it. Reaching it without contact fails the descent (overextension). Here so the tests use the firmware's own limit
constexpr float ZEROING_PLUNGER_TRAVEL_LIMIT_M = motor::BALL_SCREW_TRAVEL_M - COMPRESSION_DEPTH_CM / 100.0f;

static_assert(ZEROING_PLUNGER_TRAVEL_LIMIT_M > 0.0f,
              "No ball screw travel left to zero in: the compressions don't fit in BALL_SCREW_TRAVEL_M");

// Start the moteus-x1 over CAN-FD. Returns NORMAL_OPERATION if successful, motor::init()'s error (ERROR_CAN_INIT_FAILED)
// if failed. Like everything here, a module's error is passed on as it is, so main sees what actually failed
ErrorCode init_motor();

// Check the motor is responding (replying and following commands, see motor::get_last_error()). Non-blocking. Call
// every tick once the motor is up, so the motor not responding aborts from any state. Returns NORMAL_OPERATION if the
// motor is responding, motor::get_last_error()'s error otherwise
ErrorCode check_motor();

// Start zeroing: its timeout, and chest contact detection, clearing any earlier detection (e.g. from a zeroing before a
// kneel failure). Also starts the kneel failure checks over, since the frame has just been placed on the patient with
// the rescuers on the knee pads. Returns NORMAL_OPERATION
ErrorCode init_zeroing();

// Perform the zeroing procedure. Call every tick until it returns something other than NORMAL_OPERATION. The plunger is
// assumed to start at the top of the ball screw: it descends at constant velocity until read_sensors() sees the motor
// current spike on chest contact, then holds there. Fails if it reaches ZEROING_PLUNGER_TRAVEL_LIMIT_M first, or
// ZEROING_TIMEOUT_SEC passes. Sensors are read every tick, so a kneel or sensor failure stops zeroing too.
// Returns NORMAL_OPERATION while zeroing, ZEROING_FINISHED when finished, ERROR_ZEROING_TIMEOUT if it timed
// out, ERROR_ZEROING_NO_CONTACT if the plunger reached its travel limit, the motor's error on a motor failure, or read_sensors()'s failure. Whatever
// ends zeroing, the descent is stopped: if that stop fails, its motor error is returned instead, since the plunger
// may still be descending
ErrorCode zeroing();

// Restart the compression waveform from the start of a down stroke. Returns NORMAL_OPERATION, and the start of the
// compressions (millis())
std::pair<ErrorCode, uint32_t> init_compressions();

// Perform compressions. Returns NORMAL_OPERATION while compressing, read_sensors()'s failure, or the motor's error on a motor failure
ErrorCode compressions();

// Pause compressions by returning the plunger to the zeroed position. Returns NORMAL_OPERATION if successful,
// read_sensors()'s failure, or the motor's error on a motor failure
ErrorCode pause_compressions();

// Return the plunger to the top of its ball screw travel for an abort, as fast as possible: doesn't read sensors. Can
// be called every tick. Returns NORMAL_OPERATION if successful, motor::set_target()'s error if the command fails
ErrorCode abort_compressions();

// Retract the plunger home, to the top of its ball screw travel (its startup position), the same way as
// abort_compressions(). Call every tick until home. Like abort_compressions(), doesn't read sensors. Takes the place of
// the Pi's retract_carriage(), since the ball screw is the only axis.
// Returns NORMAL_OPERATION if successful, motor::set_target()'s error if failed, and whether the plunger is home
std::pair<ErrorCode, bool> retract_plunger();

}  // namespace actuation
