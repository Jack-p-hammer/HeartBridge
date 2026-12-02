# stepper.py
"""Non-blocking control of the two lead screw steppers that raise and lower the plunger carriage (BLDC + ball screw).
Both drivers share one STEP/DIR input, so they are one axis.

update() must be called once per main loop tick (actuation.py does). It tops up a short queue of step chunks as pigpio
waveforms, which the daemon plays back to back by DMA, and returns immediately. Steps are counted only once their
waveform has finished, so the position is always known exactly in steps.

While chunks play, the carriage is between get_position() and the end of the queued chunks, which is get_setpoint()
unless the setpoint was moved back behind them. The lead screw encoders are checked against that range
(sensing.check_lead_screw_position()).

NOTE: ALL PUBLIC POSITIONS ARE IN METERS OF CARRIAGE TRAVEL FROM THE STARTUP (HOME) POSITION, POSITIVE IS DOWN
(TOWARDS THE PATIENT), MATCHING THE BLDC CONVENTION
"""
# External imports
import pigpio
import math
import logging

# Internal imports
from Enums.error_codes import ErrorCode

# These are real pins
STEPPER_STEP_PIN: int = 20
STEPPER_DIR_PIN: int = 21
STEPPER_SLEEP_PIN: int = 16
STEPPER_SLEEP_ACTIVE_LOW: bool = False  # True if a LOW level enables the drivers (EN pins); SLEEP pins enable HIGH

# --- Mechanical constants ---
LEAD_SCREW_PITCH_M: float = 0.0254*0.1  # meters of carriage travel per lead screw revolution (the lead)
# Stepper revolutions per lead screw revolution, negative as the 1:1 gear train reverses rotation. Only its magnitude is
# used (STEPS_PER_M); direction is set by STEPPER_DIR_DOWN_LEVEL
STEPPER_GEAR_RATIO: float = -1.0
STEPPER_FULL_STEPS_PER_REV: int = 200  # 1.8 degree steppers
STEPPER_MICROSTEPS: int = 1  # Microstepping set on the drivers
STEPS_PER_M: float = STEPPER_FULL_STEPS_PER_REV * STEPPER_MICROSTEPS * abs(STEPPER_GEAR_RATIO) / LEAD_SCREW_PITCH_M  # magnitude, DIR sets direction

# DIR pin level that drives the carriage down (verified on hardware, includes the gear train's reversal). Flip to reverse
STEPPER_DIR_DOWN_LEVEL: int = 1

LEAD_SCREW_TRAVEL_M: float = .09-(2*.0254) #(ACTUAL MAX EXTENSION: 0.12)  # meters of usable travel, placeholder

# --- Motion constants ---
CHUNK_DURATION_S: float = 0.04  # seconds per queued chunk of steps
CHUNK_QUEUE_DEPTH: int = 2  # CHUNK_DURATION_S * CHUNK_QUEUE_DEPTH must exceed main.py LOOP_TICK_SEC + jitter
ZEROING_VELOCITY_MPS: float = 0.0135  #(starting 0.04) meters per second, carriage velocity while lowering during zeroing
RETRACT_VELOCITY_MPS: float = ZEROING_VELOCITY_MPS  # meters per second, carriage velocity when retracting
STEPPER_ACCEL_MPS2: float = 0.2  # meters per second^2, ramp limit so the steppers don't stall. TODO: Tune
STEP_PULSE_HIGH_US: int = 5  # microseconds of STEP high per step, most drivers need 1-2us
DIR_SETUP_US: int = 5  # microseconds DIR settles before a chunk's first step, most drivers need under 1us

# See sensing.py for lead screw encoder tolerance constants

# Shared pigpio instance
_pi: pigpio.pi

# Stepper state, in signed steps from the startup position, assumed to be home (same as the BLDC zero)
position_steps: int = 0  # Steps whose chunks have finished playing
target_steps: int = 0
velocity_limit_steps_per_s: float = 0.0
rate_steps_per_s: float = 0.0  # Signed rate of the last queued chunk, for the ramp. 0 once queued to the target
chunk_queue: list[tuple[int, int]] = []  # (wave_id, signed steps) of chunks sent to the daemon, in play order
# Steps queued downwards since init or reset_extended_steps(); up steps don't reduce it.
# actuation.retract_carriage() retracts exactly this many steps, then resets it
extended_steps: int = 0


def init_steppers(pi: pigpio.pi) -> ErrorCode:
    """Configure the stepper GPIO and enable the drivers.

    Args:
        pi (pigpio.pi): The shared pigpio instance from HMI.init_Pi()

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_INIT_FAILURE if failed
    """
    global _pi, position_steps, target_steps, rate_steps_per_s, chunk_queue, extended_steps
    logging.debug("Initializing steppers...")

    _pi = pi
    position_steps = 0
    target_steps = 0
    rate_steps_per_s = 0.0
    chunk_queue = []
    extended_steps = 0

    try:
        # STEP/DIR/SLEEP as outputs, STEP low, DIR down
        _pi.set_mode(STEPPER_STEP_PIN, pigpio.OUTPUT)
        _pi.set_mode(STEPPER_DIR_PIN, pigpio.OUTPUT)
        _pi.set_mode(STEPPER_SLEEP_PIN, pigpio.OUTPUT)
        _pi.write(STEPPER_STEP_PIN, 0)
        _pi.write(STEPPER_DIR_PIN, STEPPER_DIR_DOWN_LEVEL)
        # Enabled for the whole run: holding torque stops the carriage back-driving under compression load
        _pi.write(STEPPER_SLEEP_PIN, 0 if STEPPER_SLEEP_ACTIVE_LOW else 1)
        _pi.wave_clear()
    except Exception as e:
        logging.error(f"Stepper GPIO initialization failed: {e}")
        return ErrorCode.ERROR_INIT_FAILURE

    logging.info("Steppers initialized")
    return ErrorCode.NORMAL_OPERATION


def update() -> ErrorCode:
    """Count finished chunks and keep up to CHUNK_QUEUE_DEPTH chunks queued towards the target. Non-blocking, call
    once per main loop tick.

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_MOTOR_FAILURE on a pigpio failure
    """
    global target_steps, rate_steps_per_s, chunk_queue

    error: ErrorCode = retire_finished_chunks()
    if error != ErrorCode.NORMAL_OPERATION:
        return error

    while len(chunk_queue) < CHUNK_QUEUE_DEPTH and queued_end_steps() != target_steps:
        error = queue_next_chunk()
        if error != ErrorCode.NORMAL_OPERATION:
            return error

    if queued_end_steps() == target_steps:
        rate_steps_per_s = 0.0

    return ErrorCode.NORMAL_OPERATION


def set_target(position_m: float, velocity_limit_mps: float) -> ErrorCode:
    """Set the carriage position setpoint, picked up on the next update().

    Args:
        position_m (float): Target carriage position in meters from home, positive is down
        velocity_limit_mps (float): Maximum carriage speed in meters per second

    Returns:
        ErrorCode: ERROR_MOTOR_FAILURE if the target is invalid or outside the lead screw travel, else NORMAL_OPERATION
    """
    global target_steps, velocity_limit_steps_per_s

    # Written so NaN fails both checks
    try:
        target_valid: bool = (0.0 <= position_m <= LEAD_SCREW_TRAVEL_M) and (velocity_limit_mps > 0.0)
    except Exception as e:
        # e.g. not a number
        logging.error(f"Stepper target could not be checked: {position_m} m at {velocity_limit_mps} m/s: {e}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    if not target_valid:
        logging.error(f"Invalid stepper target: {position_m} m at {velocity_limit_mps} m/s")
        return ErrorCode.ERROR_MOTOR_FAILURE

    target_steps = round(position_m * STEPS_PER_M)
    velocity_limit_steps_per_s = velocity_limit_mps * STEPS_PER_M
    return ErrorCode.NORMAL_OPERATION


def halt() -> None:
    """Stop where the already queued chunks end (at most CHUNK_QUEUE_DEPTH chunks of CHUNK_DURATION_S away).
    NOTE: No deceleration ramp, which is fine at zeroing speed."""
    global target_steps, rate_steps_per_s
    target_steps = queued_end_steps()
    rate_steps_per_s = 0.0


def get_position() -> float:
    """Returns the carriage position from steps finished playing, in meters from home, positive is down"""
    global position_steps
    return position_steps / STEPS_PER_M


def get_setpoint() -> float:
    """Returns the carriage position setpoint, in meters from home, positive is down"""
    global target_steps
    return target_steps / STEPS_PER_M


def at_target() -> bool:
    """Returns True once every queued chunk has played and the position is the target"""
    global chunk_queue, position_steps, target_steps
    return not chunk_queue and position_steps == target_steps


def get_extended_distance() -> float:
    """Returns the carriage travel queued downwards since init or reset_extended_steps(), in meters.
    Up steps don't reduce it"""
    global extended_steps
    return extended_steps / STEPS_PER_M


def reset_extended_steps() -> None:
    """Zero the extending step count, once the carriage has been retracted by that many steps"""
    global extended_steps
    extended_steps = 0
    
    
def enable_steppers() -> ErrorCode:
    """Enable the stepper drivers. init_steppers() already enables them, so only needed after disable_steppers().

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_MOTOR_FAILURE on a pigpio failure
    """
    global _pi
    try:
        _pi.write(STEPPER_SLEEP_PIN, 0 if STEPPER_SLEEP_ACTIVE_LOW else 1)
    except Exception as e:
        logging.error(f"Failed to enable stepper drivers: {e}")
        return ErrorCode.ERROR_MOTOR_FAILURE
    return ErrorCode.NORMAL_OPERATION


def disable_steppers() -> ErrorCode:
    """Disable the stepper drivers, dropping holding torque so the carriage can back-drive.

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_MOTOR_FAILURE on a pigpio failure
    """
    global _pi
    try:
        _pi.write(STEPPER_SLEEP_PIN, 1 if STEPPER_SLEEP_ACTIVE_LOW else 0)
    except Exception as e:
        logging.error(f"Failed to disable stepper drivers: {e}")
        return ErrorCode.ERROR_MOTOR_FAILURE
    return ErrorCode.NORMAL_OPERATION


# -------- PRIVATE FUNCTIONS --------

def queued_end_steps() -> int:
    """Returns the position in steps once every queued chunk has played"""
    global position_steps, chunk_queue
    return position_steps + sum(steps for _, steps in chunk_queue)


def retire_finished_chunks() -> ErrorCode:
    """Add each finished chunk's steps to the position and delete its waveform

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_MOTOR_FAILURE on a pigpio failure
    """
    global _pi, position_steps, chunk_queue
    if not chunk_queue:
        return ErrorCode.NORMAL_OPERATION

    try:
        playing_id: int = _pi.wave_tx_at()  # A non-wave id when nothing is playing
    except Exception as e:
        logging.error(f"Failed to read the playing stepper waveform: {e}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    queued_ids: list[int] = [wave_id for wave_id, _ in chunk_queue]
    num_finished: int = queued_ids.index(playing_id) if playing_id in queued_ids else len(queued_ids)
    finished_chunks: list[tuple[int, int]] = chunk_queue[:num_finished]
    del chunk_queue[:num_finished]

    # Count before deleting, so a delete failure doesn't lose steps that have played
    for wave_id, steps in finished_chunks:
        position_steps += steps

    for wave_id, _ in finished_chunks:
        try:
            _pi.wave_delete(wave_id)
        except Exception as e:
            logging.error(f"Failed to delete stepper waveform {wave_id}: {e}")
            return ErrorCode.ERROR_MOTOR_FAILURE

    return ErrorCode.NORMAL_OPERATION


def queue_next_chunk() -> ErrorCode:
    """Queue one chunk of steps towards the target, limited by velocity and acceleration, to play right after the
    previous chunk. Only call when the queue doesn't already end at the target.

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_MOTOR_FAILURE on a pigpio failure
    """
    global _pi, target_steps, velocity_limit_steps_per_s, rate_steps_per_s, chunk_queue, extended_steps
    remaining_steps: int = target_steps - queued_end_steps()
    direction: int = 1 if remaining_steps > 0 else -1

    # Rate is the lowest of the velocity limit, the rate we can still stop from before the target, and the last rate
    # plus one chunk of acceleration. A reversal ramps up from zero; the old direction isn't ramped down first.
    accel_steps_per_s2: float = STEPPER_ACCEL_MPS2 * STEPS_PER_M
    prev_rate: float = max(0.0, rate_steps_per_s * direction)
    rate: float = min(
        velocity_limit_steps_per_s,
        math.sqrt(2 * accel_steps_per_s2 * abs(remaining_steps)),
        prev_rate + accel_steps_per_s2 * CHUNK_DURATION_S,
    )
    # Always take at least one step so the ramp can start from rest
    num_steps: int = min(abs(remaining_steps), max(1, int(rate * CHUNK_DURATION_S)))
    rate = max(rate, 1.0 / CHUNK_DURATION_S)
    step_period_us: int = max(2 * STEP_PULSE_HIGH_US, int(1e6 / rate))

    step_mask: int = 1 << STEPPER_STEP_PIN
    # DIR is set by the chunk's own waveform, not written now: changing it under still-playing earlier chunks would
    # run their remaining steps the wrong way while counting them the right way
    dir_mask: int = 1 << STEPPER_DIR_PIN
    dir_level: int = STEPPER_DIR_DOWN_LEVEL if direction > 0 else 1 - STEPPER_DIR_DOWN_LEVEL
    pulses: list = [pigpio.pulse(dir_mask, 0, DIR_SETUP_US) if dir_level else pigpio.pulse(0, dir_mask, DIR_SETUP_US)]
    for _ in range(num_steps):
        pulses.append(pigpio.pulse(step_mask, 0, STEP_PULSE_HIGH_US))
        pulses.append(pigpio.pulse(0, step_mask, step_period_us - STEP_PULSE_HIGH_US))

    try:
        _pi.wave_add_generic(pulses)
        wave_id: int = _pi.wave_create()
    except Exception as e:
        logging.error(f"Failed to build stepper waveform: {e}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    if wave_id < 0:
        logging.error(f"pigpio wave_create failed: {wave_id}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    # SYNC links the new wave onto the last wave sent. If that wave was deleted, the new wave can reuse its memory,
    # link to itself and replay forever. With an empty queue every sent wave is deleted, so send plainly.
    send_mode: int = pigpio.WAVE_MODE_ONE_SHOT_SYNC if chunk_queue else pigpio.WAVE_MODE_ONE_SHOT
    try:
        _pi.wave_send_using_mode(wave_id, send_mode)
    except Exception as e:
        logging.error(f"Failed to send stepper waveform {wave_id}: {e}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    chunk_queue.append((wave_id, direction * num_steps))
    rate_steps_per_s = direction * rate
    # Sent waveforms are never cancelled, so these steps will play
    if direction > 0:
        extended_steps += num_steps
    return ErrorCode.NORMAL_OPERATION