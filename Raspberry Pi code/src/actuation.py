# actuation.py
"""Functions that dictate actuation of the plunger, including zeroing and compressions. These functions are non-blocking.

The plunger is a nested two-stage actuator:
- Two lead screws, driven by steppers sharing one STEP/DIR input (stepper.py), move the whole carriage. Used for the first, rough stage of zeroing (STEPPER_ZEROING) and fully retracting on abort.
- The moteus-driven BLDC moves the plunger along a ball screw within the carriage (moteus_thread.py). Used to finish zeroing (descending until the motor current shows chest contact) and for compressions.

The system is assumed to start fully retracted on both stages.

NOTE: ALL SETPOINTS ARE IN METERS, AND COMPRESSION SETPOINTS ARE RELATIVE TO ZEROED POSITION. DO NOT CONVERT TO ROTATIONS OR STEPS, THAT IS ALL DONE WITHIN moteus_thread.py AND stepper.py
"""

# External imports
import logging
import time
import math
from enum import Enum, auto

# Internal imports
import sensing
from Enums.error_codes import ErrorCode
from Enums.control_modes import ControlMode
import moteus_thread
from moteus_thread import (BALL_SCREW_TRAVEL_M, BALL_SCREW_TOP_CLEARANCE_M, BLDC_ROTATIONS_PER_M,
                           MoteusThread, CONTROLLER_ID)
import stepper
from stepper import LEAD_SCREW_TRAVEL_M, ZEROING_VELOCITY_MPS, RETRACT_VELOCITY_MPS


COMPRESSION_DEPTH_CM: float = 5.08 # depth of compressions in cm (2 in, same as demo/jog_compressions.py). AHA adult depth is 2 to 2.4 in
COMPRESSIONS_PER_MIN: float = 110.0 # AHA rate is 100 to 120 per minute, same as demo/jog_compressions.py
STROKE_SEC: float = 60.0 / COMPRESSIONS_PER_MIN / 2.0 # time for one stroke in one direction, half a compression
# Compressions work like demo/jog_compressions.py: the moteus is only ever sent the extreme of the current stroke (the
# bottom, then the top), with its speed capped at COMPRESSION_SPEED_MPS and its acceleration capped at
# COMPRESSION_ACCEL_MPS2. So each stroke speeds up at the acceleration cap, cruises at the speed cap, and slows down at
# the acceleration cap to stop at the extreme. These caps make that take exactly STROKE_SEC, a third each:
# reaching the speed cap in a third of the stroke time needs a cap of 1.5 * depth / time and 4.5 * depth / time^2
COMPRESSION_SPEED_MPS: float = 1.5 * (COMPRESSION_DEPTH_CM / 100.0) / STROKE_SEC # speed cap, meters per second
COMPRESSION_ACCEL_MPS2: float = 4.5 * (COMPRESSION_DEPTH_CM / 100.0) / STROKE_SEC ** 2 # acceleration cap, meters per second squared

# --- Zeroing (see zeroing()) ---
# Zeroing runs in stages. Only the first (CARRIAGE) uses the lead screw steppers; the plunger stages only use the ball
# screw, and their limits and timeouts come from the ball screw and compression constants alone. To remove stepper
# zeroing, set STEPPER_ZEROING to False (zeroing then starts at PLUNGER_READY), then delete the carriage stage
# (_zero_carriage() and the constants in its block below)
STEPPER_ZEROING: bool = True

# Carriage stage, steppers only. The steppers lower the carriage to the hardcoded zeroing distance (LEAD_SCREW_TRAVEL_M,
# the same distance as demo/actuation.py's DEMO_ZERO_POSITION_M) less ZEROING_CARRIAGE_STANDOFF_M, so the chest is still
# below the plunger when its descent starts
ZEROING_CARRIAGE_STANDOFF_M: float = 0.5 * 0.0254  # meters, 0.5 in
EXTENSION_STROKE_LIMIT_M: float = LEAD_SCREW_TRAVEL_M - ZEROING_CARRIAGE_STANDOFF_M # carriage position the stage lowers to, in meters
# 1.5x buffer on top of the time to reach it, for accel ramps. Name kept since demo/actuation.py uses it. TODO: Tune
ZEROING_TIMEOUT_SEC: float = 1.5 * EXTENSION_STROKE_LIMIT_M / ZEROING_VELOCITY_MPS # maximum time for the carriage stage, in seconds

# Plunger stages, ball screw only. The plunger first moves to BALL_SCREW_TOP_CLEARANCE_M below the top of its travel
# (PLUNGER_READY), then descends at ZEROING_DESCENT_VELOCITY_MPS until sensing sees the motor current spike on chest
# contact (DESCENT)
# Plunger speed down the ball screw while finding the chest, same as demo/current_zeroing/current_zeroing.py. Sent to the
# moteus with each descent command (ControlMode.ZEROING_DESCENT). TODO: Tune
ZEROING_DESCENT_VELOCITY_MPS: float = 0.02  # meters per second
# Force cap on the plunger while descending, same as demo/current_zeroing/current_zeroing.py. Well under
# moteus_thread.MAX_PLUNGER_FORCE_N, since contact is what's being looked for. The q current saturates at the torque
# this allows, so sensing.ZEROING_CURRENT_THRESHOLD_A must stay below the current it allows. TODO: Tune
ZEROING_DESCENT_MAX_FORCE_N: float = 50.0  # newtons
ZEROING_PLUNGER_READY_TOLERANCE_M: float = 0.002  # meters from the start position that counts as there. TODO: Tune
# 1.5x the time to cross the whole ball screw at the speed the ZEROING hold moves at
ZEROING_PLUNGER_READY_TIMEOUT_SEC: float = 1.5 * BALL_SCREW_TRAVEL_M / moteus_thread.RETRACT_VELOCITY_MPS
ZEROING_COAST_MARGIN_M: float = 0.005  # meters, the plunger coasts a little past where the stop is commanded
# Deepest the plunger may find the chest, in meters below the top of the ball screw: the compressions below it still
# have to fit in the ball screw travel. The descent fails (overextension) if it gets here without contact
ZEROING_PLUNGER_TRAVEL_LIMIT_M: float = BALL_SCREW_TRAVEL_M - COMPRESSION_DEPTH_CM / 100.0 - ZEROING_COAST_MARGIN_M
ZEROING_DESCENT_DISTANCE_M: float = ZEROING_PLUNGER_TRAVEL_LIMIT_M - BALL_SCREW_TOP_CLEARANCE_M # longest descent, in meters
# 1.5x buffer on top of the time for the longest descent, for the accel ramp (same as demo/current_zeroing/current_zeroing.py)
ZEROING_DESCENT_TIMEOUT_SEC: float = 1.5 * ZEROING_DESCENT_DISTANCE_M / ZEROING_DESCENT_VELOCITY_MPS

if ZEROING_DESCENT_DISTANCE_M <= 0.0:
    raise ValueError(f"No ball screw travel left to zero in: the {COMPRESSION_DEPTH_CM} cm compressions and "
                     f"{BALL_SCREW_TOP_CLEARANCE_M} m top clearance don't fit in {BALL_SCREW_TRAVEL_M} m of travel")
# The carriage stops ZEROING_CARRIAGE_STANDOFF_M early, so the plunger must be able to reach at least that much further
if STEPPER_ZEROING and ZEROING_DESCENT_DISTANCE_M < ZEROING_CARRIAGE_STANDOFF_M:
    raise ValueError(f"The plunger's {ZEROING_DESCENT_DISTANCE_M} m descent can't cover the "
                     f"{ZEROING_CARRIAGE_STANDOFF_M} m the carriage stops short")


class ZeroingStage(Enum):
    CARRIAGE = auto()  # steppers lower the carriage, plunger held (STEPPER_ZEROING only)
    PLUNGER_READY = auto()  # plunger moves to its descent start, BALL_SCREW_TOP_CLEARANCE_M below the top of travel
    DESCENT = auto()  # plunger descends until chest contact


# See moteus_thread.py for BLDC/ball screw constants, stepper.py for stepper/lead screw constants
# See sensing.py for chest contact detection constants

zeroing_stage: ZeroingStage = ZeroingStage.CARRIAGE  # current zeroing stage, set by init_zeroing()
zeroing_start_time: float = 0.0 # time.monotonic() of when the current zeroing stage started
compression_start_time: float = 0.0 # time.monotonic() of when compressions started, used to compute trapezoidal waveform
retract_target_m: float | None = None # Carriage position the current retraction ends at, set on its first tick, None while not retracting

_motor_controller: MoteusThread  # The shared moteus controller instance


def init_motor() -> ErrorCode:
    """Initialize moteus-x1 motor driver thread and controller settings.
    Motor controller communication is done via CAN-FD board over USB (from raspi side)

    Returns:
        ErrorCode: Normal operation if successful, ERROR_INIT_FAILURE if failed
    """
    global _motor_controller 
    logging.debug("Initializing motor...")
    
    _motor_controller = MoteusThread(controller_id=CONTROLLER_ID)
    motor_error: ErrorCode = _motor_controller.start()
    
    if motor_error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Motor controller initialization failed: {motor_error}")
        return ErrorCode.ERROR_INIT_FAILURE

    return ErrorCode.NORMAL_OPERATION

def init_steppers(pi) -> ErrorCode:
    """Initialize the lead screw steppers on the shared pigpio instance.

    Args:
        pi (pigpio.pi): The shared pigpio instance from HMI.init_Pi()

    Returns:
        ErrorCode: Normal operation if successful, ERROR_INIT_FAILURE if failed
    """
    global retract_target_m
    retract_target_m = None  # stepper.init_steppers() zeroes the extending step count, so no retraction is in progress

    error: ErrorCode = stepper.init_steppers(pi)
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Stepper initialization failed: {error}")
        return ErrorCode.ERROR_INIT_FAILURE

    return ErrorCode.NORMAL_OPERATION

def check_motor() -> ErrorCode:
    """Check the motor is responding (replying and following commands, see MoteusThread.get_last_error()). Non-blocking.
    Call every tick once the motor is up, so the motor not responding aborts from any state.

    Returns:
        ErrorCode: NORMAL_OPERATION if the motor is responding, ERROR_MOTOR_FAILURE otherwise
    """
    global _motor_controller
    error = _motor_controller.get_last_error()
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Motor check failed: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE
    return ErrorCode.NORMAL_OPERATION


def get_motor_controller() -> MoteusThread:
    """Get the shared moteus controller instance.

    Returns:
        MoteusThread: The shared moteus controller instance
    """
    global _motor_controller
    return _motor_controller

def init_zeroing() -> ErrorCode:
    """Perform pre-zeroing setup: start at the first stage, and clear any earlier chest contact detection (e.g. from a
    zeroing before a kneel failure). Non-blocking.

    Returns:
        ErrorCode: Normal operation
    """
    sensing.reset_contact_detection()
    _start_zeroing_stage(ZeroingStage.CARRIAGE if STEPPER_ZEROING else ZeroingStage.PLUNGER_READY)
    logging.debug("Zeroing initialized")

    return ErrorCode.NORMAL_OPERATION


def zeroing() -> ErrorCode:
    """Perform the zeroing procedure. Non-blocking, call every tick until it returns something other than
    NORMAL_OPERATION. Runs in stages, each with its own timeout:
    1. CARRIAGE (only with STEPPER_ZEROING): hold the plunger just below the top of its ball screw travel, and lower the
       carriage with the steppers to EXTENSION_STROKE_LIMIT_M, ZEROING_CARRIAGE_STANDOFF_M short of the hardcoded
       zeroing distance. The carriage holds there for the rest of compressions
    2. PLUNGER_READY: hold the plunger at BALL_SCREW_TOP_CLEARANCE_M below the top of travel until it's there
    3. DESCENT: descend the plunger at constant velocity until sensing sees the motor current spike on chest contact
       (via read_sensors), then hold it there. Fails if it reaches ZEROING_PLUNGER_TRAVEL_LIMIT_M first
    Sensors are read every tick in every stage, so a kneel failure or sensor failure stops zeroing in any of them.

    Returns:
        ErrorCode: Normal while zeroing, ZEROING_FINISHED when finished, ERROR_ZEROING_FAILURE if failed (a stage timed
            out, or the plunger reached its travel limit), ERROR_MOTOR_FAILURE on a motor or stepper failure, or
            read_sensors()'s failure
    """
    global _motor_controller

    # Check for timeout, before touching the motor controller
    timeout_sec: float = _zeroing_stage_timeout_sec(zeroing_stage)
    if time.monotonic() - zeroing_start_time > timeout_sec:
        logging.error(f"Zeroing failed: {zeroing_stage.name} stage timed out after {timeout_sec:.1f} s")
        _stop_zeroing_motion()
        return ErrorCode.ERROR_ZEROING_FAILURE

    # Check for motor errors
    error = _motor_controller.get_last_error()
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Zeroing failed: motor error {error}")
        _stop_zeroing_motion()
        return ErrorCode.ERROR_MOTOR_FAILURE

    # Move the current stage along, can be done repeatedly since it is non-blocking
    match zeroing_stage:
        case ZeroingStage.CARRIAGE:
            error = _zero_carriage()
        case ZeroingStage.PLUNGER_READY:
            error = _ready_plunger()
        case ZeroingStage.DESCENT:
            error = _descend_plunger()
    if error != ErrorCode.NORMAL_OPERATION:
        _stop_zeroing_motion()
        return error

    # Read sensors to determine if chest reached. Contact is only looked for during DESCENT, see sensing.init_contact_detection()
    # ZEROING_FINISHED exists to transmit zeroing success to state machine, just pass along results of sensor read
    # All sensor reading logic is in sensing.py
    result: ErrorCode = sensing.read_sensors(ControlMode.ZEROING)
    if result != ErrorCode.NORMAL_OPERATION:
        # Chest found (or a sensor failure), stop either way
        _stop_zeroing_motion()
        if result == ErrorCode.ZEROING_FINISHED:
            logging.info(f"Plunger zeroed at {_plunger_travel_m():.4f} m below the top of the ball screw")
    return result


def _start_zeroing_stage(stage: ZeroingStage) -> None:
    """Move zeroing on to a stage, restarting the stage timeout"""
    global zeroing_stage, zeroing_start_time
    zeroing_stage = stage
    zeroing_start_time = time.monotonic()
    logging.debug(f"Zeroing stage: {stage.name}")


def _zeroing_stage_timeout_sec(stage: ZeroingStage) -> float:
    """Longest a zeroing stage may take, in seconds"""
    match stage:
        case ZeroingStage.CARRIAGE:
            return ZEROING_TIMEOUT_SEC
        case ZeroingStage.PLUNGER_READY:
            return ZEROING_PLUNGER_READY_TIMEOUT_SEC
        case ZeroingStage.DESCENT:
            return ZEROING_DESCENT_TIMEOUT_SEC


def _stop_zeroing_motion() -> None:
    """Stop whatever the current zeroing stage is moving. The carriage stops where its queued steps end. The plunger
    holds where it is during DESCENT; in the other stages it's already held at its descent start"""
    global _motor_controller
    match zeroing_stage:
        case ZeroingStage.CARRIAGE:
            stepper.halt()
        case ZeroingStage.DESCENT:
            error = _motor_controller.set_target(ControlMode.HOLD_POSITION,
                                                 sensing.get_rotary_zero_position(),
                                                 sensing.get_rotary_absolute_zero_position())
            if error != ErrorCode.NORMAL_OPERATION:
                logging.error(f"Failed to stop the zeroing descent: {error}")
        case ZeroingStage.PLUNGER_READY:
            pass


def _hold_plunger_at_descent_start() -> ErrorCode:
    """Command the plunger to BALL_SCREW_TOP_CLEARANCE_M below the top of its travel (ControlMode.ZEROING)"""
    global _motor_controller
    error = _motor_controller.set_target(ControlMode.ZEROING,
                                         sensing.get_rotary_zero_position(),
                                         sensing.get_rotary_absolute_zero_position())
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Zeroing failed on motor command: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE
    return ErrorCode.NORMAL_OPERATION


def _plunger_travel_m() -> float:
    """Plunger position below the top of the ball screw (its startup position), in meters, positive down"""
    global _motor_controller
    return (_motor_controller.get_rotary_position() - sensing.get_rotary_absolute_zero_position()) / BLDC_ROTATIONS_PER_M


def _zero_carriage() -> ErrorCode:
    """CARRIAGE stage (STEPPER_ZEROING only): hold the plunger at its descent start and lower the carriage to
    EXTENSION_STROKE_LIMIT_M, then move on to PLUNGER_READY. The only part of zeroing that uses the steppers.

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_MOTOR_FAILURE on a motor or stepper failure
    """
    error = _hold_plunger_at_descent_start()
    if error != ErrorCode.NORMAL_OPERATION:
        return error

    error = stepper.set_target(EXTENSION_STROKE_LIMIT_M, ZEROING_VELOCITY_MPS)
    if error == ErrorCode.NORMAL_OPERATION:
        error = stepper.update()
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Zeroing failed on stepper: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    # Done once every step to the target has played. Checked in steps with at_target(), not by comparing get_position()
    # to EXTENSION_STROKE_LIMIT_M: the target rounds to a whole step, so the position can read just under it
    if stepper.at_target():
        logging.info(f"Carriage lowered to {stepper.get_position():.4f} m, "
                     f"{ZEROING_CARRIAGE_STANDOFF_M} m short of the zeroing distance")
        _start_zeroing_stage(ZeroingStage.PLUNGER_READY)
    return ErrorCode.NORMAL_OPERATION


def _ready_plunger() -> ErrorCode:
    """PLUNGER_READY stage: hold the plunger at its descent start until it's within ZEROING_PLUNGER_READY_TOLERANCE_M
    of it, then start the descent and the chest contact detection together.

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_MOTOR_FAILURE on a motor failure
    """
    global _motor_controller

    error = _hold_plunger_at_descent_start()
    if error != ErrorCode.NORMAL_OPERATION:
        return error

    if abs(_plunger_travel_m() - BALL_SCREW_TOP_CLEARANCE_M) <= ZEROING_PLUNGER_READY_TOLERANCE_M:
        _start_zeroing_stage(ZeroingStage.DESCENT)
        sensing.init_contact_detection()
        return _descend_plunger()
    return ErrorCode.NORMAL_OPERATION


def _descend_plunger() -> ErrorCode:
    """DESCENT stage: keep the plunger descending at constant velocity (ControlMode.ZEROING_DESCENT). read_sensors()
    in zeroing() looks for chest contact.

    Returns:
        ErrorCode: NORMAL_OPERATION while descending, ERROR_ZEROING_FAILURE at ZEROING_PLUNGER_TRAVEL_LIMIT_M
            (overextension), ERROR_MOTOR_FAILURE on a motor failure
    """
    global _motor_controller

    travel_m: float = _plunger_travel_m()
    if travel_m >= ZEROING_PLUNGER_TRAVEL_LIMIT_M:
        logging.error(f"Zeroing failed: plunger reached its {ZEROING_PLUNGER_TRAVEL_LIMIT_M:.4f} m travel limit "
                      f"({travel_m:.4f} m) without chest contact")
        return ErrorCode.ERROR_ZEROING_FAILURE

    error = _motor_controller.set_target(ControlMode.ZEROING_DESCENT,
                                         sensing.get_rotary_zero_position(),
                                         sensing.get_rotary_absolute_zero_position(),
                                         zeroingDescentVelocity=ZEROING_DESCENT_VELOCITY_MPS,
                                         zeroingDescentMaxForce=ZEROING_DESCENT_MAX_FORCE_N)
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Zeroing failed on motor command: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE
    return ErrorCode.NORMAL_OPERATION


def init_compressions() -> tuple[ErrorCode, float]:
    """Perform pre-compressions setup. Non-blocking.

    Returns:
        ErrorCode: Normal operation
        float: The start time of the compressions
    """
    global compression_start_time
    compression_start_time = time.monotonic()
    logging.debug("Compressions initialized")
    
    return ErrorCode.NORMAL_OPERATION, compression_start_time


def compressions() -> ErrorCode:
    """Perform compressions. Non-blocking.

    Returns:
        ErrorCode: Normal operation while compressing, ERROR_SENSOR_FAILURE if sensor failure detected
    """
    global _motor_controller

    # Read sensors
    error = sensing.read_sensors(ControlMode.COMPRESSIONS)
    if error == ErrorCode.ERROR_IMU_KNEEL_FAILURE:
        logging.error(f"Compressions failed on IMU kneel: {error}")
        return ErrorCode.ERROR_IMU_KNEEL_FAILURE
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Compressions failed on sensors: {error}")
        return ErrorCode.ERROR_SENSOR_FAILURE
    
    # Check for motor failure
    error = _motor_controller.get_last_error()
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Compressions failed on motor: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    # Carriage holds at its zeroed position, finish playing out any steps still queued from zeroing
    error = stepper.update()
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Compressions failed on stepper: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    # Update compression setpoint: the extreme of the current stroke. The speed and acceleration caps set how the moteus
    # moves there, so this only changes twice per compression
    error = _motor_controller.set_target(ControlMode.COMPRESSIONS,
                                         sensing.get_rotary_zero_position(),
                                         sensing.get_rotary_absolute_zero_position(),
                                         computeCompressionSetpoint(),
                                         compressionVelocityLimit=COMPRESSION_SPEED_MPS,
                                         compressionAccelLimit=COMPRESSION_ACCEL_MPS2)
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Compressions failed on motor command: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    return ErrorCode.NORMAL_OPERATION


def compressions_streamed_deprecated() -> ErrorCode:
    """DEPRECATED: use compressions(). Perform compressions by streaming every position and velocity along the stroke
    profile from the main loop, instead of sending the stroke's extreme with speed and acceleration caps. Kept for
    profiles that capping speed and acceleration can't produce (e.g. a hold at the bottom of each stroke).
    Follows the main loop's tick, so late ticks and lost frames show up in the motion. Non-blocking.
    Call init_compressions() first, same as compressions().

    Returns:
        ErrorCode: Normal operation while compressing, ERROR_SENSOR_FAILURE if sensor failure detected
    """
    global _motor_controller

    # Read sensors. Same sensor limits as compressions(), so the sensing modules don't need the deprecated mode
    error = sensing.read_sensors(ControlMode.COMPRESSIONS)
    if error == ErrorCode.ERROR_IMU_KNEEL_FAILURE:
        logging.error(f"Compressions failed on IMU kneel: {error}")
        return ErrorCode.ERROR_IMU_KNEEL_FAILURE
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Compressions failed on sensors: {error}")
        return ErrorCode.ERROR_SENSOR_FAILURE

    # Check for motor failure
    error = _motor_controller.get_last_error()
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Compressions failed on motor: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    # Carriage holds at its zeroed position, finish playing out any steps still queued from zeroing
    error = stepper.update()
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Compressions failed on stepper: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    # Update compression setpoint: the current position along the profile, and its velocity
    position_m, velocity_mps = computeCompressionSetpoint_streamed_deprecated()
    error = _motor_controller.set_target(ControlMode.COMPRESSIONS_STREAMED_DEPRECATED,
                                         sensing.get_rotary_zero_position(),
                                         sensing.get_rotary_absolute_zero_position(),
                                         position_m,
                                         compressionVelocity=velocity_mps)
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Compressions failed on motor command: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    return ErrorCode.NORMAL_OPERATION


def pause_compressions() -> ErrorCode:
    """Pause compressions by returning to zeroed position. Non-blocking.

    Returns:
        ErrorCode: Normal operation if successful, ERROR_SENSOR_FAILURE if failed
    """
    global _motor_controller
    
    # Read sensors
    error = sensing.read_sensors(ControlMode.PAUSE_RETRACT)
    if error == ErrorCode.ERROR_IMU_KNEEL_FAILURE:
        logging.error(f"Compressions failed on IMU kneel: {error}")
        return ErrorCode.ERROR_IMU_KNEEL_FAILURE
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Pause retract failed on sensors: {error}")
        return ErrorCode.ERROR_SENSOR_FAILURE
    
    # Check for motor failure
    error = _motor_controller.get_last_error()
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Pause retract failed on motor: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    # Carriage stays at its zeroed position so compressions can resume without re-zeroing
    error = stepper.update()
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Pause retract failed on stepper: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE

    # Update motor command to pause retract
    # This works because motor setpoints are retained between calls
    error = _motor_controller.set_target(ControlMode.PAUSE_RETRACT, 
                                         sensing.get_rotary_zero_position(), 
                                         sensing.get_rotary_absolute_zero_position())
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Pause retract failed on motor command: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE
    return ErrorCode.NORMAL_OPERATION


def reset_motor() -> ErrorCode:
    """Put the motor back the way it is after a power cycle: target back to the startup default (hold position) and
    the same stop sequence the moteus thread sends at startup. Non-blocking, the stop goes out on the moteus thread's
    next cycle.

    Returns:
        ErrorCode: Normal operation
    """
    global _motor_controller
    _motor_controller.request_stop_sequence()
    logging.info("Motor reset requested")
    return ErrorCode.NORMAL_OPERATION


def abort_compressions() -> ErrorCode:
    """Return plunger to the top of its ball screw travel for compressions abort. Non-blocking.
    NOTE: This does not move the carriage. Use retract_carriage() to fully retract.

    Returns:
        ErrorCode: Normal operation if successful, ERROR_ZEROING_FAILURE if failed
    """
    global _motor_controller
    
    # Abort process does not call sensors, just return to absolute zero position ASAP
    # If this happens we don't care about state, but whatever
    
    # Update motor command to pause retract, non-blocking so it can be called repeatedly
    error = _motor_controller.set_target(ControlMode.ABORT_RETRACT, 
                                         sensing.get_rotary_zero_position(), 
                                         sensing.get_rotary_absolute_zero_position())
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Abort compressions failed on motor command: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE
    
    logging.info("Stopping compressions")
    return ErrorCode.NORMAL_OPERATION
    

def computeCompressionSetpoint() -> float:
    """Computes the current compression setpoint, returns position relative to zeroed position.

    Same as demo/jog_compressions.py: the setpoint is the extreme of the current stroke, COMPRESSION_DEPTH_CM down for
    the first half of each cycle, then back to the zeroed position for the second half, at COMPRESSIONS_PER_MIN.
    The motion in between comes from the moteus capping speed at COMPRESSION_SPEED_MPS and acceleration at
    COMPRESSION_ACCEL_MPS2 on its way to the extreme, which takes exactly STROKE_SEC, so it stops there just as the
    setpoint flips to the other extreme.

    Returns:
        float: compression setpoint, relative to zeroed position, in meters. Down (towards the chest) is positive
    """
    global compression_start_time
    cycle_time: float = (time.monotonic() - compression_start_time) % (2.0 * STROKE_SEC)
    going_down: bool = cycle_time < STROKE_SEC
    return COMPRESSION_DEPTH_CM / 100.0 if going_down else 0.0


def computeCompressionSetpoint_streamed_deprecated() -> tuple[float, float]:
    """DEPRECATED: used by compressions_streamed_deprecated(). Computes the current position and velocity along the
    stroke profile, relative to zeroed position.

    Same motion the speed and acceleration caps give compressions(): each cycle is a down stroke of
    COMPRESSION_DEPTH_CM then an up stroke back to the zeroed position, with no hold at either end, at
    COMPRESSIONS_PER_MIN. Each stroke takes STROKE_SEC, a third each: speed up at COMPRESSION_ACCEL_MPS2, cruise at
    COMPRESSION_SPEED_MPS, slow down at COMPRESSION_ACCEL_MPS2 to a stop. Here every position and velocity along it is
    computed in Python instead.

    Returns:
        tuple[float, float]: position in meters and velocity in meters per second, relative to zeroed position.
            Down (towards the chest) is positive for both
    """
    global compression_start_time
    time_sec: float = time.monotonic() - compression_start_time
    cycle_time: float = time_sec % (2.0 * STROKE_SEC)
    going_down: bool = cycle_time < STROKE_SEC
    stroke_time: float = cycle_time if going_down else cycle_time - STROKE_SEC  # time into the current stroke

    # Each third covers a quarter, a half and a quarter of the stroke
    depth_m: float = COMPRESSION_DEPTH_CM / 100.0
    speed_up_end: float = STROKE_SEC / 3.0
    slow_down_start: float = 2.0 * STROKE_SEC / 3.0
    if stroke_time < speed_up_end:
        stroke_m: float = 0.5 * COMPRESSION_ACCEL_MPS2 * stroke_time ** 2
        speed_mps: float = COMPRESSION_ACCEL_MPS2 * stroke_time
    elif stroke_time < slow_down_start:
        stroke_m: float = 0.25 * depth_m + COMPRESSION_SPEED_MPS * (stroke_time - speed_up_end)
        speed_mps: float = COMPRESSION_SPEED_MPS
    else:
        stroke_m: float = depth_m - 0.5 * COMPRESSION_ACCEL_MPS2 * (STROKE_SEC - stroke_time) ** 2
        speed_mps: float = COMPRESSION_ACCEL_MPS2 * (STROKE_SEC - stroke_time)

    # The up stroke runs the same profile from the bottom back to the zeroed position, moving up (negative)
    if going_down:
        return stroke_m, speed_mps
    return depth_m - stroke_m, -speed_mps


def DEPRICATED_computeCompressionSetpoint() -> float:
    """Computes the current compression setpoint from the trapezoidal waveform, returns position relative to zeroed position

    Returns:
        float: compression setpoint, relative to zeroed position, in meters
    """
    global compression_start_time
    time_sec: float = (time.monotonic() - compression_start_time)
    cycle_time: float = time_sec % 0.56 # One cycle takes 0.56 seconds
    outputPos_cm: float = 0.0
    
    # Piecewise trapezoidal profile (periodic)
    # Down (towards the chest) is positive. moteus_thread.py converts this to motor rotations, including the gear train's reversal
    if cycle_time < 0.12:
        outputPos_cm = 0.0
    elif cycle_time < 0.24:
        outputPos_cm = COMPRESSION_DEPTH_CM * (cycle_time - 0.12) / 0.12
    elif cycle_time < 0.323:
        outputPos_cm = COMPRESSION_DEPTH_CM
    elif cycle_time < 0.56:
        outputPos_cm = COMPRESSION_DEPTH_CM * (1.0 - (cycle_time - 0.323) / (0.56 - 0.323))
    
    # Convert to meters and return
    return outputPos_cm / 100.0

def retract_carriage() -> tuple[ErrorCode, bool]:
    """Retract the carriage to its home (startup) position with the steppers, by retracting exactly as many steps as
    have been commanded in the extending direction (stepper.get_extended_distance()). Non-blocking, must be called
    every tick until the carriage is home. Like abort_compressions(), does not read sensors.
    Once home, the extending step count is reset so the next retraction only undoes extension commanded after this one.

    Returns:
        ErrorCode: Normal operation if successful, ERROR_MOTOR_FAILURE if failed
        bool: True if the carriage is home, False otherwise
    """
    global retract_target_m

    # Already home with nothing extended since: report home without starting (and logging) an empty retraction, since
    # ABORT keeps calling this every tick
    if retract_target_m is None and stepper.get_extended_distance() == 0.0 and stepper.at_target():
        return ErrorCode.NORMAL_OPERATION, True

    # First tick of this retraction: stop where the already-commanded steps end, then set the target exactly the
    # commanded extension above it. Kept fixed until home, since the extending step count doesn't change while retracting
    if retract_target_m is None:
        stepper.halt()
        retract_target_m = stepper.get_setpoint() - stepper.get_extended_distance()
        logging.info(f"Retracting carriage {stepper.get_extended_distance()} m, from {stepper.get_setpoint()} m to {retract_target_m} m")

    error = stepper.set_target(retract_target_m, RETRACT_VELOCITY_MPS)
    if error == ErrorCode.NORMAL_OPERATION:
        error = stepper.update()
    if error != ErrorCode.NORMAL_OPERATION:
        logging.error(f"Carriage retract failed on stepper: {error}")
        return ErrorCode.ERROR_MOTOR_FAILURE, False

    if stepper.at_target():
        logging.info(f"Carriage retracted to {stepper.get_position()} m")
        stepper.reset_extended_steps()
        retract_target_m = None
        return ErrorCode.NORMAL_OPERATION, True
    return ErrorCode.NORMAL_OPERATION, False