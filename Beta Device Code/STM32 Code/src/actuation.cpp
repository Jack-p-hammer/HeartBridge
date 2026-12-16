// actuation.cpp
#include "actuation.h"

#include <math.h>
#include "Enums/control_modes.h"
#include "debug_print.h"
#include "motor.h"
#include "sensing.h"

namespace actuation {
namespace {

using motor::BLDC_ROTATIONS_PER_M;
using motor::ZEROING_DESCENT_VELOCITY_MPS;

constexpr float SEC_PER_MS = 1e-3f;  // millis() differences to seconds. Unsigned differences, so they work across wrapping

// Plunger travel of each compression, in cm: 2 in, the bottom of the AHA's adult chest depth (5 to 6 cm, 2 to 2.4 in).
// Padding and flex take up some of the travel before the chest moves, so the chest moves less than this. How much less
// hasn't been measured. TODO: Check that the chest moves 5 to 6 cm on a manikin, before the device is used on anyone
constexpr float COMPRESSION_DEPTH_CM = 5.08f;
// Deepest the chest may be found, in meters below the top of the ball screw, leaving room for a full compression below
// it. Reaching it without contact fails the descent (overextension). Here so the tests use the firmware's own limit
constexpr float ZEROING_PLUNGER_TRAVEL_LIMIT_M = motor::BALL_SCREW_TRAVEL_M - COMPRESSION_DEPTH_CM / 100.0f;
static_assert(ZEROING_PLUNGER_TRAVEL_LIMIT_M > 0.0f,
              "No ball screw travel left to zero in: the compressions don't fit in BALL_SCREW_TRAVEL_M");
              
constexpr float STROKE_SEC = 60.0f / motor::COMPRESSIONS_PER_MIN / 2.0f;  // time for one stroke in one direction, half a compression
// The moteus is only sent the extreme of the current stroke (bottom, then top), with speed and acceleration capped, so
// each stroke speeds up, cruises and slows down to stop at the extreme. A third of STROKE_SEC each needs caps of
// 1.5 * depth / time and 4.5 * depth / time^2
constexpr float COMPRESSION_SPEED_MPS = 1.5f * (COMPRESSION_DEPTH_CM / 100.0f) / STROKE_SEC;  // speed cap, meters per second
constexpr float COMPRESSION_ACCEL_MPS2 = 4.5f * (COMPRESSION_DEPTH_CM / 100.0f) / (STROKE_SEC * STROKE_SEC);  // acceleration cap, meters per second squared

// --- Zeroing (see zeroing()) ---
// The plunger starts at the top of the ball screw and descends until sensing sees the motor current rise on chest
// contact, at motor::ZEROING_DESCENT_VELOCITY_MPS
// Force cap while descending, well under motor::MAX_PLUNGER_FORCE_N since only contact is looked for. The q current
// saturates at the torque this allows, so sensing's baseline plus CONTACT_THRESHOLD_A must stay below that current.
// TODO: Tune
constexpr float ZEROING_DESCENT_MAX_FORCE_N = 50.0f;  // newtons
// ZEROING_PLUNGER_TRAVEL_LIMIT_M (the deepest the chest may be found): see actuation.h
// 1.5x the time for the longest descent, from the top to ZEROING_PLUNGER_TRAVEL_LIMIT_M, for the accel ramp
constexpr float ZEROING_TIMEOUT_SEC = 1.5f * ZEROING_PLUNGER_TRAVEL_LIMIT_M / ZEROING_DESCENT_VELOCITY_MPS;

// Meters from the top of the ball screw that retract_plunger() counts as home
constexpr float PLUNGER_HOME_TOLERANCE_M = 0.002f;  // TODO: Tune

// See motor.h for BLDC/ball screw constants, sensing.cpp for chest contact detection constants

uint32_t zeroing_start_ms = 0;  // millis() zeroing started, set by init_zeroing()
uint32_t compression_start_ms = 0;  // millis() compressions started, the waveform is timed from it
bool retracting = false;  // retract_plunger() has started a retraction that hasn't reached home yet


// Stop the zeroing descent: the plunger holds where it is. Returns NORMAL_OPERATION, or motor::set_target()'s error
ErrorCode _stop_descent() {
    const ErrorCode error = motor::set_target(ControlMode::HOLD_POSITION,
                                              sensing::get_rotary_zero_position(),
                                              sensing::get_rotary_absolute_zero_position());
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Failed to stop the zeroing descent: %s", error_name(error));
    }
    return error;
}


// End zeroing with result: stop the descent, and return result, unless the stop failed. Then the plunger may still be
// descending, so the stop's motor error is returned instead (it's what main has to act on)
ErrorCode _end_zeroing(ErrorCode result) {
    const ErrorCode stop_error = _stop_descent();
    if (stop_error != ErrorCode::NORMAL_OPERATION) {
        if (result != ErrorCode::NORMAL_OPERATION) {
            LOG_ERROR("Zeroing ended with %s, but the stop failed: reporting %s", error_name(result),
                      error_name(stop_error));
        }
        return stop_error;
    }
    return result;
}


// Plunger position below the top of the ball screw (its startup position), in meters, positive down
float _plunger_travel_m() {
    return (motor::get_rotary_position() - sensing::get_rotary_absolute_zero_position()) / BLDC_ROTATIONS_PER_M;
}


// Keep the plunger descending at constant velocity (ControlMode::ZEROING). read_sensors() in zeroing() looks for chest
// contact.
// Returns NORMAL_OPERATION while descending, ERROR_ZEROING_NO_CONTACT at ZEROING_PLUNGER_TRAVEL_LIMIT_M
// (overextension), or motor::set_target()'s error
ErrorCode _descend_plunger() {
    const float travel_m = _plunger_travel_m();
    if (travel_m >= ZEROING_PLUNGER_TRAVEL_LIMIT_M) {
        LOG_ERROR("Zeroing failed: plunger reached its %.4f m travel limit (%.4f m) without chest contact",
                  ZEROING_PLUNGER_TRAVEL_LIMIT_M, travel_m);
        return ErrorCode::ERROR_ZEROING_NO_CONTACT;
    }

    const ErrorCode error = motor::set_target(ControlMode::ZEROING,
                                              sensing::get_rotary_zero_position(),
                                              sensing::get_rotary_absolute_zero_position(),
                                              0.0f, NAN, NAN,
                                              ZEROING_DESCENT_VELOCITY_MPS,
                                              ZEROING_DESCENT_MAX_FORCE_N);
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Zeroing failed on motor command: %s", error_name(error));
    }
    return error;
}


// Current compression setpoint: the extreme of the current stroke, COMPRESSION_DEPTH_CM down for the first half of
// each cycle, then the zeroed position for the second half, at motor::COMPRESSIONS_PER_MIN. The moteus's speed and
// acceleration caps make each stroke take exactly STROKE_SEC, so it stops at each extreme just as the setpoint flips.
// Returns the compression setpoint, relative to zeroed position, in meters. Down (towards the chest) is positive
float compute_compression_setpoint() {
    const float cycle_time = fmodf((millis() - compression_start_ms) * SEC_PER_MS, 2.0f * STROKE_SEC);
    const bool going_down = cycle_time < STROKE_SEC;
    return going_down ? COMPRESSION_DEPTH_CM / 100.0f : 0.0f;
}

}  // namespace


ErrorCode init_motor() {
    LOG_DEBUG("Initializing motor...");
    const ErrorCode error = motor::init();
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Motor controller initialization failed: %s", error_name(error));
    }
    return error;
}


ErrorCode check_motor() {
    const ErrorCode error = motor::get_last_error();
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Motor check failed: %s", error_name(error));
    }
    return error;
}


ErrorCode init_zeroing() {
    sensing::reset_kneel_failure_checks();
    sensing::init_contact_detection();  // the descent starts with this tick's zeroing()
    zeroing_start_ms = millis();
    LOG_DEBUG("Zeroing initialized");
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode zeroing() {
    // Check for timeout, before touching the motor
    if ((millis() - zeroing_start_ms) * SEC_PER_MS > ZEROING_TIMEOUT_SEC) {
        LOG_ERROR("Zeroing failed: timed out after %.1f s", ZEROING_TIMEOUT_SEC);
        return _end_zeroing(ErrorCode::ERROR_ZEROING_TIMEOUT);
    }

    // Check for motor errors
    ErrorCode error = motor::get_last_error();
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Zeroing failed: motor error %s", error_name(error));
        return _end_zeroing(error);
    }

    error = _descend_plunger();
    if (error != ErrorCode::NORMAL_OPERATION) {
        return _end_zeroing(error);
    }

    // read_sensors() reports chest contact as ZEROING_FINISHED (looked for since init_zeroing(), see
    // sensing::init_contact_detection()), passed straight on to the state machine
    const ErrorCode result = sensing::read_sensors(ControlMode::ZEROING);
    if (result == ErrorCode::NORMAL_OPERATION) {
        return result;
    }
    // Chest found (or a sensor failure), stop either way
    if (result == ErrorCode::ZEROING_FINISHED) {
        LOG_INFO("Plunger zeroed at %.4f m below the top of the ball screw", _plunger_travel_m());
    }
    return _end_zeroing(result);
}


std::pair<ErrorCode, uint32_t> init_compressions() {
    compression_start_ms = millis();
    LOG_DEBUG("Compressions initialized");
    return {ErrorCode::NORMAL_OPERATION, compression_start_ms};
}


ErrorCode compressions() {
    // Read sensors
    ErrorCode error = sensing::read_sensors(ControlMode::COMPRESSIONS);
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Compressions stopped on sensors: %s", error_name(error));
        return error;
    }

    // Check for motor failure
    error = motor::get_last_error();
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Compressions failed on motor: %s", error_name(error));
        return error;
    }

    // Setpoint is the extreme of the current stroke, so it only changes twice per compression. The caps shape the motion
    error = motor::set_target(ControlMode::COMPRESSIONS,
                              sensing::get_rotary_zero_position(),
                              sensing::get_rotary_absolute_zero_position(),
                              compute_compression_setpoint(),
                              COMPRESSION_SPEED_MPS,
                              COMPRESSION_ACCEL_MPS2);
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Compressions failed on motor command: %s", error_name(error));
        return error;
    }
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode pause_compressions() {
    // Read sensors
    ErrorCode error = sensing::read_sensors(ControlMode::PAUSE_RETRACT);
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Pause retract stopped on sensors: %s", error_name(error));
        return error;
    }

    // Check for motor failure
    error = motor::get_last_error();
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Pause retract failed on motor: %s", error_name(error));
        return error;
    }

    // Retract the plunger to the zeroed position
    error = motor::set_target(ControlMode::PAUSE_RETRACT,
                              sensing::get_rotary_zero_position(),
                              sensing::get_rotary_absolute_zero_position());
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Pause retract failed on motor command: %s", error_name(error));
        return error;
    }
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode abort_compressions() {
    const ErrorCode error = motor::set_target(ControlMode::ABORT_RETRACT,
                                              sensing::get_rotary_zero_position(),
                                              sensing::get_rotary_absolute_zero_position());
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Abort compressions failed on motor command: %s", error_name(error));
        return error;
    }
    LOG_INFO("Stopping compressions");
    return ErrorCode::NORMAL_OPERATION;
}


std::pair<ErrorCode, bool> retract_plunger() {
    const bool home = fabsf(_plunger_travel_m()) <= PLUNGER_HOME_TOLERANCE_M;

    // Already home: report it without starting (and printing) an empty retraction, since ABORT calls this every tick
    if (home && !retracting) {
        return {ErrorCode::NORMAL_OPERATION, true};
    }

    // First tick: print where it's retracting from
    if (!retracting) {
        retracting = true;
        LOG_INFO("Retracting plunger %.4f m to the top of the ball screw", _plunger_travel_m());
    }

    const ErrorCode error = motor::set_target(ControlMode::ABORT_RETRACT,
                                              sensing::get_rotary_zero_position(),
                                              sensing::get_rotary_absolute_zero_position());
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Plunger retract failed on motor command: %s", error_name(error));
        return {error, false};
    }

    if (home) {
        LOG_INFO("Plunger retracted to %.4f m", _plunger_travel_m());
        retracting = false;
        return {ErrorCode::NORMAL_OPERATION, true};
    }
    return {ErrorCode::NORMAL_OPERATION, false};
}

}  // namespace actuation
