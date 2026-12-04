// actuation.cpp
#include "actuation.h"

#include <math.h>
#include "Enums/control_modes.h"
#include "debug_print.h"
#include "motor.h"
#include "sensing.h"

namespace actuation {
namespace {

using motor::BALL_SCREW_TOP_CLEARANCE_M;
using motor::BALL_SCREW_TRAVEL_M;
using motor::BLDC_ROTATIONS_PER_M;

constexpr float SEC_PER_MS = 1e-3f;  // millis() differences to seconds. Unsigned differences, so they work across wrapping

constexpr float COMPRESSION_DEPTH_CM = 5.08f;  // depth of compressions in cm (2 in). AHA adult depth is 2 to 2.4 in
constexpr float STROKE_SEC = 60.0f / motor::COMPRESSIONS_PER_MIN / 2.0f;  // time for one stroke in one direction, half a compression
// The moteus is only sent the extreme of the current stroke (bottom, then top), with speed and acceleration capped, so
// each stroke speeds up, cruises and slows down to stop at the extreme. A third of STROKE_SEC each needs caps of
// 1.5 * depth / time and 4.5 * depth / time^2
constexpr float COMPRESSION_SPEED_MPS = 1.5f * (COMPRESSION_DEPTH_CM / 100.0f) / STROKE_SEC;  // speed cap, meters per second
constexpr float COMPRESSION_ACCEL_MPS2 = 4.5f * (COMPRESSION_DEPTH_CM / 100.0f) / (STROKE_SEC * STROKE_SEC);  // acceleration cap, meters per second squared

// --- Zeroing (see zeroing()) ---
// Move to BALL_SCREW_TOP_CLEARANCE_M below the top of travel (PLUNGER_READY), then descend until sensing sees the motor
// current spike on chest contact (DESCENT)
// Descent speed, sent with each ControlMode::ZEROING_DESCENT command. TODO: Tune
constexpr float ZEROING_DESCENT_VELOCITY_MPS = 0.02f;  // meters per second
// Force cap while descending, well under motor::MAX_PLUNGER_FORCE_N since only contact is looked for. The q current
// saturates at the torque this allows, so sensing's CONTACT_THRESHOLD_A must stay below that current. TODO: Tune
constexpr float ZEROING_DESCENT_MAX_FORCE_N = 50.0f;  // newtons
constexpr float ZEROING_PLUNGER_READY_TOLERANCE_M = 0.002f;  // meters from the descent start that counts as there. TODO: Tune
// 1.5x the time to cross the whole ball screw at the ZEROING hold's speed (motor::RETRACT_VELOCITY_MPS)
constexpr float ZEROING_PLUNGER_READY_TIMEOUT_SEC = 1.5f * BALL_SCREW_TRAVEL_M / motor::RETRACT_VELOCITY_MPS;
constexpr float ZEROING_COAST_MARGIN_M = 0.005f;  // meters, the plunger coasts a little past where the stop is commanded
// Deepest the chest may be found, in meters below the top of the ball screw, leaving room for a full compression below
// it. Reaching it without contact fails the descent (overextension)
constexpr float ZEROING_PLUNGER_TRAVEL_LIMIT_M = BALL_SCREW_TRAVEL_M - COMPRESSION_DEPTH_CM / 100.0f - ZEROING_COAST_MARGIN_M;
constexpr float ZEROING_DESCENT_DISTANCE_M = ZEROING_PLUNGER_TRAVEL_LIMIT_M - BALL_SCREW_TOP_CLEARANCE_M;  // longest descent, in meters
// 1.5x the time for the longest descent, for the accel ramp
constexpr float ZEROING_DESCENT_TIMEOUT_SEC = 1.5f * ZEROING_DESCENT_DISTANCE_M / ZEROING_DESCENT_VELOCITY_MPS;

static_assert(ZEROING_DESCENT_DISTANCE_M > 0.0f,
              "No ball screw travel left to zero in: the compressions and top clearance don't fit in BALL_SCREW_TRAVEL_M");

// Meters from the top of the ball screw that retract_plunger() counts as home
constexpr float PLUNGER_HOME_TOLERANCE_M = 0.002f;  // TODO: Tune

enum class ZeroingStage {
    PLUNGER_READY,  // plunger moves to its descent start, BALL_SCREW_TOP_CLEARANCE_M below the top of travel
    DESCENT,  // plunger descends until chest contact
};

// See motor.h for BLDC/ball screw constants, sensing.cpp for chest contact detection constants

ZeroingStage zeroing_stage = ZeroingStage::PLUNGER_READY;  // current zeroing stage, set by init_zeroing()
uint32_t zeroing_stage_start_ms = 0;  // millis() of when the current zeroing stage started
uint32_t compression_start_ms = 0;  // millis() compressions started, the waveform is timed from it
bool retracting = false;  // retract_plunger() has started a retraction that hasn't reached home yet


// Move zeroing on to a stage, restarting the stage timeout
void _start_zeroing_stage(ZeroingStage stage) {
    zeroing_stage = stage;
    zeroing_stage_start_ms = millis();
    LOG_DEBUG("Zeroing stage: %s", stage == ZeroingStage::PLUNGER_READY ? "PLUNGER_READY" : "DESCENT");
}


// Longest a zeroing stage may take, in seconds
float _zeroing_stage_timeout_sec(ZeroingStage stage) {
    switch (stage) {
        case ZeroingStage::PLUNGER_READY:
            return ZEROING_PLUNGER_READY_TIMEOUT_SEC;
        case ZeroingStage::DESCENT:
            return ZEROING_DESCENT_TIMEOUT_SEC;
    }
    return 0.0f;
}


// Stop whatever the current zeroing stage is moving. The plunger holds where it is during DESCENT; in PLUNGER_READY
// it's already held at its descent start
void _stop_zeroing_motion() {
    if (zeroing_stage == ZeroingStage::DESCENT) {
        const ErrorCode error = motor::set_target(ControlMode::HOLD_POSITION,
                                                  sensing::get_rotary_zero_position(),
                                                  sensing::get_rotary_absolute_zero_position());
        if (error != ErrorCode::NORMAL_OPERATION) {
            LOG_ERROR("Failed to stop the zeroing descent: %s", error_name(error));
        }
    }
}


// Command the plunger to BALL_SCREW_TOP_CLEARANCE_M below the top of its travel (ControlMode::ZEROING)
ErrorCode _hold_plunger_at_descent_start() {
    const ErrorCode error = motor::set_target(ControlMode::ZEROING,
                                              sensing::get_rotary_zero_position(),
                                              sensing::get_rotary_absolute_zero_position());
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Zeroing failed on motor command: %s", error_name(error));
        return ErrorCode::ERROR_MOTOR_FAILURE;
    }
    return ErrorCode::NORMAL_OPERATION;
}


// Plunger position below the top of the ball screw (its startup position), in meters, positive down
float _plunger_travel_m() {
    return (motor::get_rotary_position() - sensing::get_rotary_absolute_zero_position()) / BLDC_ROTATIONS_PER_M;
}


// DESCENT stage: keep the plunger descending at constant velocity (ControlMode::ZEROING_DESCENT). read_sensors() in
// zeroing() looks for chest contact.
// Returns NORMAL_OPERATION while descending, ERROR_ZEROING_FAILURE at ZEROING_PLUNGER_TRAVEL_LIMIT_M
// (overextension), ERROR_MOTOR_FAILURE on a motor failure
ErrorCode _descend_plunger() {
    const float travel_m = _plunger_travel_m();
    if (travel_m >= ZEROING_PLUNGER_TRAVEL_LIMIT_M) {
        LOG_ERROR("Zeroing failed: plunger reached its %.4f m travel limit (%.4f m) without chest contact",
                  ZEROING_PLUNGER_TRAVEL_LIMIT_M, travel_m);
        return ErrorCode::ERROR_ZEROING_FAILURE;
    }

    const ErrorCode error = motor::set_target(ControlMode::ZEROING_DESCENT,
                                              sensing::get_rotary_zero_position(),
                                              sensing::get_rotary_absolute_zero_position(),
                                              0.0f, NAN, NAN,
                                              ZEROING_DESCENT_VELOCITY_MPS,
                                              ZEROING_DESCENT_MAX_FORCE_N);
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Zeroing failed on motor command: %s", error_name(error));
        return ErrorCode::ERROR_MOTOR_FAILURE;
    }
    return ErrorCode::NORMAL_OPERATION;
}


// PLUNGER_READY stage: hold the plunger at its descent start until it's within ZEROING_PLUNGER_READY_TOLERANCE_M of
// it, then start the descent and the chest contact detection together.
// Returns NORMAL_OPERATION if successful, ERROR_MOTOR_FAILURE on a motor failure
ErrorCode _ready_plunger() {
    const ErrorCode error = _hold_plunger_at_descent_start();
    if (error != ErrorCode::NORMAL_OPERATION) {
        return error;
    }

    if (fabsf(_plunger_travel_m() - BALL_SCREW_TOP_CLEARANCE_M) <= ZEROING_PLUNGER_READY_TOLERANCE_M) {
        _start_zeroing_stage(ZeroingStage::DESCENT);
        sensing::init_contact_detection();
        return _descend_plunger();
    }
    return ErrorCode::NORMAL_OPERATION;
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
    const ErrorCode motor_error = motor::init();
    if (motor_error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Motor controller initialization failed: %s", error_name(motor_error));
        return ErrorCode::ERROR_INIT_FAILURE;
    }
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode check_motor() {
    const ErrorCode error = motor::get_last_error();
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Motor check failed: %s", error_name(error));
        return ErrorCode::ERROR_MOTOR_FAILURE;
    }
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode init_zeroing() {
    sensing::reset_contact_detection();
    sensing::reset_kneel_failure_checks();
    _start_zeroing_stage(ZeroingStage::PLUNGER_READY);
    LOG_DEBUG("Zeroing initialized");
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode zeroing() {
    // Check for timeout, before touching the motor
    const float timeout_sec = _zeroing_stage_timeout_sec(zeroing_stage);
    if ((millis() - zeroing_stage_start_ms) * SEC_PER_MS > timeout_sec) {
        LOG_ERROR("Zeroing failed: %s stage timed out after %.1f s",
                  zeroing_stage == ZeroingStage::PLUNGER_READY ? "PLUNGER_READY" : "DESCENT", timeout_sec);
        _stop_zeroing_motion();
        return ErrorCode::ERROR_ZEROING_FAILURE;
    }

    // Check for motor errors
    ErrorCode error = motor::get_last_error();
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Zeroing failed: motor error %s", error_name(error));
        _stop_zeroing_motion();
        return ErrorCode::ERROR_MOTOR_FAILURE;
    }

    // Advance the current stage
    switch (zeroing_stage) {
        case ZeroingStage::PLUNGER_READY:
            error = _ready_plunger();
            break;
        case ZeroingStage::DESCENT:
            error = _descend_plunger();
            break;
    }
    if (error != ErrorCode::NORMAL_OPERATION) {
        _stop_zeroing_motion();
        return error;
    }

    // read_sensors() reports chest contact as ZEROING_FINISHED (only looked for during DESCENT, see
    // sensing::init_contact_detection()), passed straight on to the state machine
    const ErrorCode result = sensing::read_sensors(ControlMode::ZEROING);
    if (result != ErrorCode::NORMAL_OPERATION) {
        // Chest found (or a sensor failure), stop either way
        _stop_zeroing_motion();
        if (result == ErrorCode::ZEROING_FINISHED) {
            LOG_INFO("Plunger zeroed at %.4f m below the top of the ball screw", _plunger_travel_m());
        }
    }
    return result;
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
        return ErrorCode::ERROR_MOTOR_FAILURE;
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
        return ErrorCode::ERROR_MOTOR_FAILURE;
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
        return ErrorCode::ERROR_MOTOR_FAILURE;
    }

    // Retract the plunger to the zeroed position
    error = motor::set_target(ControlMode::PAUSE_RETRACT,
                              sensing::get_rotary_zero_position(),
                              sensing::get_rotary_absolute_zero_position());
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Pause retract failed on motor command: %s", error_name(error));
        return ErrorCode::ERROR_MOTOR_FAILURE;
    }
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode abort_compressions() {
    const ErrorCode error = motor::set_target(ControlMode::ABORT_RETRACT,
                                              sensing::get_rotary_zero_position(),
                                              sensing::get_rotary_absolute_zero_position());
    if (error != ErrorCode::NORMAL_OPERATION) {
        LOG_ERROR("Abort compressions failed on motor command: %s", error_name(error));
        return ErrorCode::ERROR_MOTOR_FAILURE;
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
        return {ErrorCode::ERROR_MOTOR_FAILURE, false};
    }

    if (home) {
        LOG_INFO("Plunger retracted to %.4f m", _plunger_travel_m());
        retracting = false;
        return {ErrorCode::NORMAL_OPERATION, true};
    }
    return {ErrorCode::NORMAL_OPERATION, false};
}

}  // namespace actuation
