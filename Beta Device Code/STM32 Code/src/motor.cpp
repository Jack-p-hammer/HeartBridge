// motor.cpp
#include "motor.h"

#include <MoteusStm32Fdcan.h>
#include "debug_print.h"
#include "pins.h"

namespace motor {
namespace {

constexpr int STOP_ATTEMPTS = 5;  // tries at a stop command before carrying on anyway (get_last_error() then reports it)
constexpr uint16_t STARTUP_REPLY_TIMEOUT_US = 5000;  // init()'s wait for each startup stop's reply
// get_last_error() reports a motor failure once there's been no reply in MODE_POSITION for this long. Covers the normal
// gaps: an occasional lost frame costs a cycle or two, and a stop takes a cycle or two to get back to position mode
constexpr uint32_t MOTOR_RESPONSE_TOLERANCE_MS = 200;

// The moteus's fault codes with an error of their own (its firmware's fw/error.h)
constexpr int FAULT_OVER_VOLTAGE = 34;
constexpr int FAULT_OVER_TEMPERATURE = 38;
constexpr int FAULT_UNDER_VOLTAGE = 40;
constexpr int FAULT_FET_JUNCTION_OVER_TEMPERATURE = 51;
constexpr int FAULT_MOTOR_OVER_TEMPERATURE = 52;

// CAN-FD bit timing, from the 170 MHz FDCAN clock (system_clock.cpp). Both phases are 17 time quanta per bit:
// 1 sync + 12 + 4, sampling at 76%. The data phase rate only matters for frames with bit rate switching (BRS): the
// library sends without it, but the moteus's replies are read either way
constexpr uint32_t NOMINAL_PRESCALER = 10;  // 170 MHz / 10 / 17 = 1 Mbps
constexpr uint32_t DATA_PRESCALER = 2;      // 170 MHz / 2 / 17 = 5 Mbps
constexpr uint32_t TIME_SEG1 = 12;
constexpr uint32_t TIME_SEG2 = 4;
constexpr uint32_t SYNC_JUMP_WIDTH = 4;
// The G431's FDCAN RX FIFO 0 holds 3 frames (its message RAM is fixed, RM0440), so update() reads no more than
// that a call. Frames that come in meanwhile wait for the next call
constexpr int CAN_RX_FIFO_FRAMES = 3;

// Every value sent to the moteus in a position command, in motor units. update() resends the latest target every
// cycle until it's replaced
struct MotorTarget {
    // Defaults are the startup target: no position (NaN) and zero velocity
    float position = NAN;
    float velocity = 0.0f;
    float kp_scale = 1.0f;
    float kd_scale = 1.0f;
    float feedforward_torque = 0.0f;
    float velocity_limit = 0.0f;
    float maximum_torque = TORQUE_LIMIT_NM;  // Torque command should never exceed MAX_PLUNGER_FORCE_N out of the ball screw
    // Acceleration cap on the way to position, in rotations per second squared. NaN leaves it out of the command, so the
    // controller uses its configured default (servo.default_accel_limit)
    float accel_limit = NAN;
};

FDCAN_HandleTypeDef _hfdcan = {};
MoteusStm32FdCan _can(&_hfdcan);
Moteus _moteus(_can, []() {
    Moteus::Options options;
    options.id = CONTROLLER_ID;
    // Q current is left out of the default query, so request it explicitly
    options.query_format.q_current = Moteus::kFloat;
    options.min_rcv_wait_us = STARTUP_REPLY_TIMEOUT_US;
    return options;
}());

MotorTarget _target;
MotorState _state;
// Recent replies, a ring buffer: _state_history[_history_next] is the oldest once it's full
MotorState _state_history[STATE_HISTORY_LENGTH];
size_t _history_next = 0;
size_t _history_count = 0;

// millis() of the latest reply in MODE_POSITION. Also set at the first reply and at update()'s first command, so the
// moteus gets MOTOR_RESPONSE_TOLERANCE_MS from then to reach position mode
uint32_t _last_following_ms = 0;
// The longest update() has gone without sending a command since _last_following_ms, to tell a main loop that was held up
// from a moteus that stopped following
uint32_t _longest_gap_ms = 0;

// update() has sent its first command since init(). Until then the moteus is stopped (init()'s startup stop) and isn't
// expected to follow: main's other inits block for seconds between init() and the command loop's start
bool _command_loop_started = false;
uint32_t _last_send_ms = 0;  // millis() of the latest command
bool _awaiting_reply = false;  // a command is out and its reply hasn't come back yet

// Stop sequence, see request_stop_sequence() and _send_command(). Sent instead of the target until the moteus replies
bool _stop_pending = false;
const char* _stop_reason = "";  // what the stop is for ("startup", "reset" or "position timeout"), for printing
int _stop_attempt = 0;  // stop commands sent for the pending stop
// The latest command sent was a stop, so its reply ends the stop sequence. A reply to a position command sent before
// the stop was requested doesn't
bool _stop_in_flight = false;


// The error for a moteus fault code
ErrorCode _fault_error(int fault) {
    switch (fault) {
        case FAULT_UNDER_VOLTAGE:
            return ErrorCode::ERROR_MOTOR_UNDERVOLTAGE;
        case FAULT_OVER_VOLTAGE:
            return ErrorCode::ERROR_MOTOR_OVERVOLTAGE;
        case FAULT_OVER_TEMPERATURE:
        case FAULT_FET_JUNCTION_OVER_TEMPERATURE:
        case FAULT_MOTOR_OVER_TEMPERATURE:
            return ErrorCode::ERROR_MOTOR_OVERTEMP;
        default:
            return ErrorCode::ERROR_MOTOR_FAULT_OTHER;
    }
}


// How long it's been at now_ms since the last command, or since _last_following_ms if that's later
uint32_t _command_gap_ms(uint32_t now_ms) {
    return min(now_ms - _last_send_ms, now_ms - _last_following_ms);
}


// The check behind get_last_error(): what it reports, and the reason to print when the fault or not-following check
// failed (an empty string otherwise). Doesn't print
ErrorCode _motor_status(char* reason, size_t reason_size) {
    reason[0] = '\0';  // a reason cut short still prints, so snprintf()'s length isn't needed
    if (_state.stale) {
        return ErrorCode::ERROR_MOTOR_NO_REPLY;
    }
    if (_state.mode == MODE_FAULT) {
        (void)snprintf(reason, reason_size, "Moteus faulted: fault code %d", _state.fault);
        return _fault_error(_state.fault);
    }
    const uint32_t now_ms = millis();
    const uint32_t not_following_ms = now_ms - _last_following_ms;
    if (not_following_ms > MOTOR_RESPONSE_TOLERANCE_MS) {
        // The main loop's doing if it left the moteus without commands past its watchdog, and without that gap this would
        // still be within the tolerance
        const uint32_t gap_ms = max(_longest_gap_ms, _command_gap_ms(now_ms));
        if (gap_ms > MOTOR_WATCHDOG_MS && not_following_ms - gap_ms <= MOTOR_RESPONSE_TOLERANCE_MS) {
            (void)snprintf(reason, reason_size, "Main loop stalled: the moteus got no command for %lu ms (its watchdog "
                           "is %lu ms)", (unsigned long)gap_ms, (unsigned long)MOTOR_WATCHDOG_MS);
            return ErrorCode::ERROR_LOOP_STALLED;
        }
        (void)snprintf(reason, reason_size,
                       "Moteus not following commands for %lu ms: latest reply mode %d (position mode is %d), latest "
                       "command %s", (unsigned long)not_following_ms, _state.mode, MODE_POSITION,
                       _awaiting_reply ? "unanswered" : "replied");
        const bool replying = now_ms - _state.timestamp_ms <= MOTOR_RESPONSE_TOLERANCE_MS;
        return replying ? ErrorCode::ERROR_MOTOR_NOT_ENABLED : ErrorCode::ERROR_MOTOR_NO_REPLY;
    }
    return ErrorCode::NORMAL_OPERATION;
}


// Store the reply in the moteus library's last_result()
void _record_reply() {
    const auto& values = _moteus.last_result().values;
    const bool first_reply = _state.stale;
    _state.mode = static_cast<int>(values.mode);
    _state.fault = values.fault;
    _state.position = values.position;
    _state.velocity = values.velocity;
    _state.voltage = values.voltage;
    _state.q_current = values.q_current;
    _state.stale = false;
    _state.timestamp_ms = millis();

    if (_history_next >= STATE_HISTORY_LENGTH || _history_count > STATE_HISTORY_LENGTH) {
        LOG_ERROR("Moteus reply history corrupted (next %u, %u replies), started over", (unsigned)_history_next,
                  (unsigned)_history_count);
        _history_next = 0;
        _history_count = 0;
    }
    _state_history[_history_next] = _state;
    _history_next = (_history_next + 1) % STATE_HISTORY_LENGTH;
    if (_history_count < STATE_HISTORY_LENGTH) {
        _history_count++;
    }

    _awaiting_reply = false;
    if (first_reply || _state.mode == MODE_POSITION) {
        _last_following_ms = _state.timestamp_ms;
        _longest_gap_ms = 0;
    }

    if (_stop_pending && _stop_in_flight) {
        // The reply to a stop: done
        LOG_INFO("Moteus %s stop sent", _stop_reason);
        _stop_pending = false;
    } else if (!_stop_pending && _state.mode == MODE_POSITION_TIMEOUT) {
        // The main loop was held up long enough for the watchdog to trip. Clear it with a stop; the next cycle's
        // command takes over. Only sent when the moteus is already ignoring commands, so it never interrupts followed
        // motion
        LOG_WARNING("Moteus in position timeout mode (%d), ignoring commands: sending a stop to clear it",
                    MODE_POSITION_TIMEOUT);
        _stop_pending = true;
        _stop_reason = "position timeout";
        _stop_attempt = 0;
    }
}


// Send this cycle's command: the pending stop if there is one, otherwise the target
void _send_command() {
    if (_stop_pending) {
        if (_stop_attempt >= STOP_ATTEMPTS) {
            // Carry on anyway. get_last_error() reports the motor not following if it never comes back
            LOG_ERROR("Moteus %s stop failed after %d attempts, carrying on", _stop_reason, STOP_ATTEMPTS);
            _stop_pending = false;
        } else {
            _stop_attempt++;
            _moteus.BeginStop();
            _stop_in_flight = true;
            return;
        }
    }
    _stop_in_flight = false;

    Moteus::PositionMode::Command command;
    command.position = _target.position;
    command.velocity = _target.velocity;
    command.kp_scale = _target.kp_scale;
    command.kd_scale = _target.kd_scale;
    command.feedforward_torque = _target.feedforward_torque;
    command.velocity_limit = _target.velocity_limit;
    command.maximum_torque = _target.maximum_torque;
    command.accel_limit = _target.accel_limit;

    // Target values are passed straight through. NaN accel_limit is left out, so commands without one keep the
    // controller's default
    Moteus::PositionMode::Format format;
    format.feedforward_torque = Moteus::kFloat;
    format.kp_scale = Moteus::kFloat;
    format.kd_scale = Moteus::kFloat;
    format.maximum_torque = Moteus::kFloat;
    format.velocity_limit = Moteus::kFloat;
    format.accel_limit = isnan(_target.accel_limit) ? mm::kIgnore : Moteus::kFloat;
    _moteus.BeginPosition(command, &format);
}


// FDCAN1 on PD0/PD1, at the bit timing above. The moteus library's own begin() is for a Nucleo's pins
bool _init_fdcan() {
    __HAL_RCC_GPIOD_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {};
    gpio.Pin = GPIO_PIN_0 | GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF9_FDCAN1;
    HAL_GPIO_Init(GPIOD, &gpio);

    __HAL_RCC_FDCAN_CLK_ENABLE();
    _hfdcan.Instance = FDCAN1;
    _hfdcan.Init.ClockDivider = FDCAN_CLOCK_DIV1;
    _hfdcan.Init.FrameFormat = FDCAN_FRAME_FD_BRS;
    _hfdcan.Init.Mode = FDCAN_MODE_NORMAL;
    _hfdcan.Init.AutoRetransmission = DISABLE;
    _hfdcan.Init.TransmitPause = DISABLE;
    _hfdcan.Init.ProtocolException = DISABLE;
    _hfdcan.Init.NominalPrescaler = NOMINAL_PRESCALER;
    _hfdcan.Init.NominalSyncJumpWidth = SYNC_JUMP_WIDTH;
    _hfdcan.Init.NominalTimeSeg1 = TIME_SEG1;
    _hfdcan.Init.NominalTimeSeg2 = TIME_SEG2;
    _hfdcan.Init.DataPrescaler = DATA_PRESCALER;
    _hfdcan.Init.DataSyncJumpWidth = SYNC_JUMP_WIDTH;
    _hfdcan.Init.DataTimeSeg1 = TIME_SEG1;
    _hfdcan.Init.DataTimeSeg2 = TIME_SEG2;
    _hfdcan.Init.StdFiltersNbr = 0;
    _hfdcan.Init.ExtFiltersNbr = 0;
    _hfdcan.Init.TxFifoQueueMode = FDCAN_TX_FIFO_OPERATION;
    if (HAL_FDCAN_Init(&_hfdcan) != HAL_OK) {
        return false;
    }

    // Accept every frame into RX FIFO0, the moteus library picks out its controller's replies
    if (HAL_FDCAN_ConfigGlobalFilter(&_hfdcan, FDCAN_ACCEPT_IN_RX_FIFO0, FDCAN_ACCEPT_IN_RX_FIFO0,
                                     FDCAN_REJECT_REMOTE, FDCAN_REJECT_REMOTE) != HAL_OK) {
        return false;
    }
    // Transmitter delay compensation, needed for any frame sent with BRS at 5 Mbps
    if (HAL_FDCAN_ConfigTxDelayCompensation(&_hfdcan, DATA_PRESCALER * TIME_SEG1, 0) != HAL_OK ||
        HAL_FDCAN_EnableTxDelayCompensation(&_hfdcan) != HAL_OK) {
        return false;
    }
    return HAL_FDCAN_Start(&_hfdcan) == HAL_OK;
}


// ZEROING's target: pure velocity control (position NaN), down only, force capped. No position target, so
// set_target()'s travel check doesn't apply: actuation::zeroing() stops the descent at its travel limit. Meters
// (positive down) times BLDC_ROTATIONS_PER_M gives motor rotations, signed by the screw. Written so NaN fails
ErrorCode _zeroing_target(float descent_velocity_mps, float descent_max_force_n, MotorTarget& target) {
    if (!(descent_velocity_mps > 0.0f)) {
        LOG_ERROR("Zeroing descent needs a positive speed, got %f m/s", descent_velocity_mps);
        return ErrorCode::INTERNAL_ERROR;
    }
    if (!(descent_max_force_n > 0.0f && descent_max_force_n <= MAX_PLUNGER_FORCE_N)) {
        LOG_ERROR("Zeroing descent needs a force cap above 0 and at most %g N, got %f N",
                  MAX_PLUNGER_FORCE_N, descent_max_force_n);
        return ErrorCode::INTERNAL_ERROR;
    }
    target.position = NAN;
    target.velocity = descent_velocity_mps * BLDC_ROTATIONS_PER_M;  // rotations per second, signed by the screw
    target.velocity_limit = NAN;
    target.maximum_torque = descent_max_force_n * MOTOR_TORQUE_NM_PER_N;
    return ErrorCode::NORMAL_OPERATION;
}


// COMPRESSIONS' target: the stroke's extreme (setpoint_position, in rotations) with velocity 0 there. The moteus speeds
// up, cruises and slows down within the speed and accel caps, so the stroke is smooth between main loop ticks and
// survives a lost frame. Without both caps it would jump to each extreme as fast as it can, so they're required.
// Written so NaN fails
ErrorCode _compression_target(float setpoint_position, float speed_limit_mps, float accel_limit_mps2,
                              MotorTarget& target) {
    if (!(speed_limit_mps > 0.0f && accel_limit_mps2 > 0.0f)) {
        LOG_ERROR("Compressions need positive velocity and accel limits, got %f m/s and %f m/s^2",
                  speed_limit_mps, accel_limit_mps2);
        return ErrorCode::INTERNAL_ERROR;
    }
    target.position = setpoint_position;  // rotations, relative to zeroed position
    target.velocity = 0.0f;  // stop at the end of the stroke
    target.velocity_limit = speed_limit_mps * fabsf(BLDC_ROTATIONS_PER_M);  // rotations per second, a magnitude
    target.accel_limit = accel_limit_mps2 * fabsf(BLDC_ROTATIONS_PER_M);  // rotations per second squared, a magnitude
    target.maximum_torque = TORQUE_LIMIT_NM;
    return ErrorCode::NORMAL_OPERATION;
}

}  // namespace


ErrorCode init() {
    LOG_DEBUG("Initializing motor...");

    // Transceiver out of standby
    pinMode(CAN_STANDBY_PIN, OUTPUT);
    digitalWrite(CAN_STANDBY_PIN, LOW);

    if (!_init_fdcan()) {
        LOG_ERROR("FDCAN1 initialization failed");
        return ErrorCode::ERROR_CAN_INIT_FAILED;
    }

    // A previous run leaves the moteus latched in position timeout mode, ignoring commands until a stop: clear it.
    // Waited on here, so the moteus is stopped and its state read once this returns
    for (int attempt = 1; attempt <= STOP_ATTEMPTS; attempt++) {
        if (_moteus.SetStop()) {
            _record_reply();
            LOG_INFO("Moteus startup stop sent");
            break;
        }
        if (attempt == STOP_ATTEMPTS) {
            LOG_ERROR("Moteus startup stop attempt %d/%d failed: no reply", attempt, STOP_ATTEMPTS);
        } else {
            LOG_WARNING("Moteus startup stop attempt %d/%d failed: no reply", attempt, STOP_ATTEMPTS);
        }
    }

    _last_send_ms = millis();
    _command_loop_started = false;
    return ErrorCode::NORMAL_OPERATION;
}


void update() {
    // Nothing to do until init() starts FDCAN1 (the main loop's first tick runs it after its first call to this), or if
    // init() failed
    if (HAL_FDCAN_GetState(&_hfdcan) != HAL_FDCAN_STATE_BUSY) {
        return;
    }

    // Collect replies. Poll() reads one frame per call, and only returns true for this controller's replies
    for (int frame = 0; frame < CAN_RX_FIFO_FRAMES && _can.available(); frame++) {
        if (_moteus.Poll()) {
            _record_reply();
        }
    }

    const uint32_t now_ms = millis();
    if (now_ms - _last_send_ms < COMMAND_PERIOD_MS) {
        return;
    }
    _longest_gap_ms = max(_longest_gap_ms, _command_gap_ms(now_ms));
    _last_send_ms = now_ms;

    // The last command's reply never came: a lost frame. The next command goes out anyway, and get_last_error()
    // tolerates the gap for MOTOR_RESPONSE_TOLERANCE_MS
    if (_awaiting_reply) {
        char reason[160];
        const bool failing = _motor_status(reason, sizeof(reason)) != ErrorCode::NORMAL_OPERATION;
        if (_stop_in_flight) {
            LOG_WARNING("Moteus %s stop attempt %d/%d failed: no reply", _stop_reason, _stop_attempt, STOP_ATTEMPTS);
        } else if (failing) {
            LOG_ERROR("Moteus command loop failed: no reply within %lu ms", (unsigned long)COMMAND_PERIOD_MS);
        } else {
            LOG_WARNING("Moteus command loop failed: no reply within %lu ms", (unsigned long)COMMAND_PERIOD_MS);
        }
    }

    // The command loop's first command: the moteus gets the tolerance from now to reach position mode, not from
    // init()'s stop reply
    if (!_command_loop_started) {
        _command_loop_started = true;
        _last_following_ms = now_ms;
        _longest_gap_ms = 0;
    }
    _send_command();
    _awaiting_reply = true;
}


void request_stop_sequence() {
    _target = MotorTarget();
    _stop_pending = true;
    _stop_reason = "reset";
    _stop_attempt = 0;
}


ErrorCode set_target(ControlMode control_mode, float zero_position, float abs_zero_position,
                     float compression_setpoint_m,
                     float compression_speed_limit_mps,
                     float compression_accel_limit_mps2,
                     float descent_velocity_mps,
                     float descent_max_force_n) {
    const float retract_velocity_rps = RETRACT_VELOCITY_MPS * fabsf(BLDC_ROTATIONS_PER_M);  // velocity_limit is a magnitude
    MotorTarget target;  // accel_limit stays NaN (left out of the command) except for COMPRESSIONS
    ErrorCode error = ErrorCode::NORMAL_OPERATION;
    switch (control_mode) {
        case ControlMode::ZEROING:
            error = _zeroing_target(descent_velocity_mps, descent_max_force_n, target);
            if (error != ErrorCode::NORMAL_OPERATION) return error;
            break;
        case ControlMode::COMPRESSIONS:
            error = _compression_target(zero_position + compression_setpoint_m * BLDC_ROTATIONS_PER_M,
                                        compression_speed_limit_mps, compression_accel_limit_mps2, target);
            if (error != ErrorCode::NORMAL_OPERATION) return error;
            break;
        case ControlMode::HOLD_POSITION:
            target.position = NAN;  // TODO: Verify that NaN actually forces the controller to hold position
            target.velocity = 0.0f;
            target.velocity_limit = NAN;
            target.maximum_torque = TORQUE_LIMIT_NM;  // TODO: Change to 1.5x min torque to hold plunger against gravity
            break;
        case ControlMode::PAUSE_RETRACT:
            target.position = zero_position;  // rotations, retract to zeroed position
            target.velocity = NAN;
            target.velocity_limit = retract_velocity_rps;  // rotations per second
            target.maximum_torque = TORQUE_LIMIT_NM;
            break;
        case ControlMode::ABORT_RETRACT:
            target.position = abs_zero_position;  // rotations, retract to top of ball screw travel
            target.velocity = NAN;
            target.velocity_limit = retract_velocity_rps;  // rotations per second
            target.maximum_torque = TORQUE_LIMIT_NM;
            break;
        default:
            LOG_ERROR("Invalid control mode: %d", static_cast<int>(control_mode));
            return ErrorCode::INTERNAL_ERROR;
    }

    // Never command the plunger past either end of the ball screw
    if (!isnan(target.position)) {
        const float travel_m = (target.position - abs_zero_position) / BLDC_ROTATIONS_PER_M;
        if (!(travel_m >= 0.0f && travel_m <= BALL_SCREW_TRAVEL_M)) {
            LOG_ERROR("Ball screw target out of travel: %f m, limit %f m", travel_m, BALL_SCREW_TRAVEL_M);
            return ErrorCode::ERROR_MOTOR_BAD_TARGET;
        }
    }

    // Picked up by update() on its next cycle
    _target = target;
    return ErrorCode::NORMAL_OPERATION;
}


size_t get_states_since(uint32_t timestamp_ms, MotorState* states, size_t max_states) {
    if (states == nullptr && max_states > 0) {
        LOG_ERROR("No buffer for the moteus replies");
        return 0;
    }
    size_t copied = 0;
    const size_t oldest = (_history_next + STATE_HISTORY_LENGTH - _history_count) % STATE_HISTORY_LENGTH;
    for (size_t i = 0; i < _history_count && copied < max_states; i++) {
        const MotorState& state = _state_history[(oldest + i) % STATE_HISTORY_LENGTH];
        // Signed difference, so this still works across millis() wrapping
        if (static_cast<int32_t>(state.timestamp_ms - timestamp_ms) > 0) {
            states[copied++] = state;
        }
    }
    return copied;
}


MotorState get_state() {
    return _state;
}


ErrorCode get_last_error() {
    char reason[160];
    const ErrorCode error = _motor_status(reason, sizeof(reason));
    if (reason[0] != '\0') {
        LOG_ERROR("%s", reason);
    }
    return error;
}


float get_rotary_position() {
    return _state.position;
}


float get_motor_current() {
    return _state.q_current;
}

}  // namespace motor
