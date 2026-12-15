// motor.h
// The moteus-x1 motor controller over CAN-FD (FDCAN1), the port of the Pi's moteus_thread.py. With no threads here,
// update() does the command loop's work: call it on every pass of the main loop and it sends the latest target every
// COMMAND_PERIOD_MS and collects the replies. The rest of the API is non-blocking and never stalls: failures surface
// as ErrorCodes (init(), set_target(), get_last_error()).
#pragma once

#include <Arduino.h>
#include <math.h>
#include "Enums/error_codes.h"
#include "Enums/control_modes.h"

namespace motor {

constexpr int CONTROLLER_ID = 1;  // The ID of the moteus-x1 controller on the CAN bus
constexpr uint32_t COMMAND_PERIOD_MS = 10;  // 100 Hz, well under MOTOR_WATCHDOG_MS
// The moteus's watchdog: with no command for this long it latches MODE_POSITION_TIMEOUT and stops, and the next command
// after the stop starts the motion again from rest. Its servo.default_timeout_s, assumed left at the moteus's 0.1 s
// default. TODO: check against the moteus's config. Nothing in the main loop may block for this long
constexpr uint32_t MOTOR_WATCHDOG_MS = 100;
// Replies kept for get_states_since(), so a caller polling slower than COMMAND_PERIOD_MS (the main loop) still sees every
// sample. 64 replies is 0.64 s at 100 Hz
constexpr size_t STATE_HISTORY_LENGTH = 64;
// Zeroing descent speed, sent with each ControlMode::ZEROING command (by actuation.cpp). Here, below actuation.cpp, so
// the retract speed can follow it. TODO: Tune
constexpr float ZEROING_DESCENT_VELOCITY_MPS = 0.02f;  // meters per second
// Retracting (pause and abort) runs this many times faster than the zeroing descent, so raising the zeroing speed
// raises both
constexpr float RETRACT_VELOCITY_MPS = 4.0f * ZEROING_DESCENT_VELOCITY_MPS;  // meters per second, plunger speed cap along the ball screw while retracting

// --- Ball screw constants (PLACEHOLDERS, TODO: replace with real hardware values) ---
constexpr float BALL_SCREW_LEAD_M = 0.0254f * 0.5f;  // meters of plunger travel per ball screw revolution
// Signed: the gear train may reverse rotation. This sign is the only place the BLDC's direction is set; flip it to
// reverse the motor. Plunger travel is always positive down
constexpr float BLDC_GEAR_RATIO = 1.0f;  // motor revolutions per ball screw revolution
constexpr float BLDC_ROTATIONS_PER_M = BLDC_GEAR_RATIO / BALL_SCREW_LEAD_M;  // motor rotations per meter of plunger travel, signed
// The ball screw is the plunger's only axis on the beta device: its travel covers zeroing, compressions and safety
// room at either end
// Note that travel is combined for zeroing range and compression range
constexpr float BALL_SCREW_TRAVEL_M = 0.0254f * 9.0f;  // meters, total usable ball screw travel down from the startup (absolute zero) position.

constexpr float MAX_PLUNGER_FORCE_N = 500.0f;
// Motor torque, in newton meters, per newton of plunger force. Assumes an ideal ball screw (F = 2*pi*T / lead); real
// losses only lower the force, so a torque limit from this is conservative
constexpr float MOTOR_TORQUE_NM_PER_N = BALL_SCREW_LEAD_M / (2.0f * PI * (BLDC_GEAR_RATIO < 0.0f ? -BLDC_GEAR_RATIO : BLDC_GEAR_RATIO));
constexpr float TORQUE_LIMIT_NM = MAX_PLUNGER_FORCE_N * MOTOR_TORQUE_NM_PER_N;

// Compression rate, AHA is 100 to 120 per minute. Here, below both actuation.cpp (the waveform) and sensing.cpp (the
// shove's averaging)
constexpr float COMPRESSIONS_PER_MIN = 110.0f;

// moteus modes, as reported in each reply
constexpr int MODE_FAULT = 1;  // the moteus has faulted (MotorState::fault says why) and stopped driving the motor
constexpr int MODE_POSITION = 10;  // following position commands: the only mode the motor counts as responding in
constexpr int MODE_POSITION_TIMEOUT = 11;  // latched when its watchdog sees no command for ~0.1 s, ignores commands until a stop

// Values from one moteus reply
struct MotorState {
    int mode = 0;               // moteus mode, see MODE_* above
    int fault = 0;              // moteus fault code, meaningful in fault mode
    float position = 0.0f;      // rotations
    float velocity = 0.0f;      // rotations per second
    float voltage = 0.0f;       // volts, battery
    float q_current = 0.0f;     // amps, torque-producing (q-axis) phase current. Not battery draw
    bool stale = true;          // true until the first reply
    uint32_t timestamp_ms = 0;  // millis() of the reply
};

// Start CAN-FD and send the startup stop, which clears any fault or position timeout left from a previous run. Waits
// for the stop's reply (up to STOP_ATTEMPTS tries), so the battery voltage can be read straight after.
// Returns ERROR_CAN_INIT_FAILED if CAN-FD didn't start, NORMAL_OPERATION otherwise (a stop that got no reply is printed,
// and get_last_error() reports it)
ErrorCode init();

// Send the latest target if COMMAND_PERIOD_MS has passed, and collect any replies. Non-blocking: call on every pass of
// the main loop, including while it waits out a tick
void update();

// Put the motor back the way it is after a power cycle: the startup target, and a stop on the next command cycle
void request_stop_sequence();

// Set the target update() sends from its next cycle. Setpoints are meters of ball screw travel, converted to motor
// rotations here. A rejected target leaves the previous one in place.
//   control_mode: What the plunger should be doing
//   zero_position: Zeroed (chest contact) motor position, in rotations
//   abs_zero_position: Startup (top of ball screw travel) motor position, in rotations
//   compression_setpoint_m: COMPRESSIONS: the extreme of the current stroke, in meters below zero_position
//   compression_speed_limit_mps: Speed cap on the way to the stroke's extreme, in meters per second. Required
//       (positive) for COMPRESSIONS
//   compression_accel_limit_mps2: Acceleration cap on the way to the stroke's extreme, in meters per second squared.
//       Required (positive) for COMPRESSIONS
//   descent_velocity_mps: Plunger speed down the ball screw, in meters per second
//       (ZEROING_DESCENT_VELOCITY_MPS). Required (positive) for ZEROING
//   descent_max_force_n: Force cap on the plunger while descending, in newtons (actuation's
//       ZEROING_DESCENT_MAX_FORCE_N). Required for ZEROING: positive, and at most MAX_PLUNGER_FORCE_N
// Returns INTERNAL_ERROR if the control mode is invalid or a required COMPRESSIONS or ZEROING cap is missing or out of
// range, ERROR_MOTOR_BAD_TARGET if the position target is outside the ball screw travel, NORMAL_OPERATION otherwise
ErrorCode set_target(ControlMode control_mode, float zero_position, float abs_zero_position,
                     float compression_setpoint_m = 0.0f,
                     float compression_speed_limit_mps = NAN,
                     float compression_accel_limit_mps2 = NAN,
                     float descent_velocity_mps = NAN,
                     float descent_max_force_n = NAN);

// Every kept reply (the last STATE_HISTORY_LENGTH) newer than timestamp_ms, oldest first, copied into states (up to
// max_states). A caller polling slower than COMMAND_PERIOD_MS can process every sample by passing the timestamp of the
// last one it saw. Returns how many were copied, 0 if none have arrived since
size_t get_states_since(uint32_t timestamp_ms, MotorState* states, size_t max_states);

// The latest reply. stale is true until the controller has replied once
MotorState get_state();

// Whether the motor is following commands (replying in position mode). Motor failures:
// - a fault: reported straight away, and its reason printed. ERROR_MOTOR_UNDERVOLTAGE, ERROR_MOTOR_OVERVOLTAGE,
//   ERROR_MOTOR_OVERTEMP, or ERROR_MOTOR_FAULT_OTHER for the rest
// - no reply in position mode for MOTOR_RESPONSE_TOLERANCE_MS, for any reason (lost replies, stuck in position
//   timeout or stopped): reported, and its reason printed. Shorter gaps are tolerated. Counted from update()'s first
//   command, not from init(), so the blocking inits that run between them don't count. ERROR_LOOP_STALLED if update()
//   wasn't called for over MOTOR_WATCHDOG_MS of it and that's what made it too long, else ERROR_MOTOR_NO_REPLY if there
//   were no replies at all, ERROR_MOTOR_NOT_ENABLED if there were
// Returns NORMAL_OPERATION, or the error above. ERROR_MOTOR_NO_REPLY before the first reply
ErrorCode get_last_error();

float get_battery_voltage();  // The battery voltage, in volts, from the latest reply
float get_rotary_position();  // The motor position, in rotations, from the latest reply
float get_motor_current();    // The motor's q-axis (torque-producing) phase current, in amps, from the latest reply

}  // namespace motor
