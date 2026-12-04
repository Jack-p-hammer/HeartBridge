# sensing.py
"""
Library of functions for reading and validating sensor readings: the rotary encoder (from the moteus) and the IMU. These
functions are non-blocking. The force sensor (ADC) and time-of-flight sensor are DEPRICATED in favor of chest contact
detection by motor current (see _chest_contact_detected()); their read functions are kept for reference but not called.

All functions that read sensors return a value assuming a successful read. All reading validation functions return an
error code. Therefore, try/except blocks are used when calling the read functions, all of which is done through
read_sensors(), which is called by actuation.py every tick. Every IMU read is also written to a CSV for review (see
_log_imu_row() and scripts/plot_imu_log.py).

The IMU's readings are validated by two checks (check_sensor_error()), each with a limit per control mode. Either one
failing is a kneel failure: the frame has moved, so the rescuers kneeling on it aren't holding it in place.
- Tilt check: how far the frame has tilted since it was placed on the patient, from the BNO085's game rotation vector
  (see Tilt Detection)
- Shove check: how hard the frame is being pushed along the floor, from the raw accelerometer (see Shove)
KNEEL_CHECK_ENABLED decides whether a kneel failure stops compressions; both checks always run and go to the IMU log.

BEFORE AND DURING ZEROING, THE zero_position VARIABLES MUST EQUAL THE absolute_zero_position VARIABLES
"""
# External imports
import atexit
import collections
import csv
import dataclasses
import math
import os
import threading
import time
from pathlib import Path
from typing import Any, TextIO
import pigpio
import board
import busio
import logging
import adafruit_vl53l0x
import adafruit_bno08x
from adafruit_bno08x.i2c import BNO08X_I2C

# Internal imports
from Enums.error_codes import ErrorCode
from moteus_thread import MoteusThread, BLDC_ROTATIONS_PER_M
from Enums.control_modes import ControlMode

# Global variables for shared sensor instances
_pi: pigpio.pi
_vl53: adafruit_vl53l0x.VL53L0X
_bno: BNO08X_I2C
_i2c: busio.I2C
_motor_controller: MoteusThread

# DEPRICATED - NO MORE ADC
ADC_ADDR = 0x48  # I2C address
ADC_VDD: float = 5.0  # reference voltage
ADC_BITS: int = 10

# Low battery threshold. TODO: Calibrate against actual battery performance
BATTERY_THRESHOLD_V: float = 21.6  # 6S LiPo at 3.6 V per cell (full is 25.2 V)

# DEPRICATED - NO MORE FORCE SENSOR OR ToF
# ZEROING_FORCE_THRESHOLD_N: float = 50.0  # Newtons, threshold for detecting contact with the patient during zeroing
# COMPRESSION_FORCE_THRESHOLD_N: float = 500.0  # Newtons
# POSITION_DISAGREE_THRESHOLD_MM: int = 2 # Millimeters

# Chest contact detection by motor current during the zeroing descent, see _chest_contact_detected(). TODO: Tune
ZEROING_SETTLE_SEC: float = 0.5  # seconds after the descent starts before the current is trusted (acceleration transient)
ZEROING_BASELINE_SEC: float = 0.5  # seconds of free-running current averaged into the baseline, after ZEROING_SETTLE_SEC
# Amps above the baseline |q current| that counts as contact. Must stay below the current that
# actuation.ZEROING_DESCENT_MAX_FORCE_N allows, since the current saturates there
ZEROING_CURRENT_THRESHOLD_A: float = 0.5
ZEROING_SPIKE_SAMPLES: int = 3  # samples in a row above the threshold before it counts, rejects single-sample noise

# Lead screw encoder tolerances, see check_lead_screw_position()
STEPPER_POSITION_TOLERANCE_M: float = 0.001  # meters, max allowed disagreement between commanded and encoder position. TODO: Tune
LEAD_SCREW_SYNC_TOLERANCE_M: float = 0.0005  # meters, max allowed disagreement between the two lead screws. TODO: Tune

# Global variables for sensor starting positions
rotary_absolute_zero_position: float = 0.0  # The absolute position of rotary encoder on startup
ToF_absolute_zero_position: int = 0  # The absolute position of the ToF sensor on startup

# Global variables for sensor zeroed positions
rotary_zero_position: float = 0.0  # The zeroed position of the rotary encoder after zeroing
ToF_zero_position: int = 0  # The zeroed position of the ToF sensor after zeroing
force_zero_value: float = 0.0 # Newtons, force sensor reading under no load

# Chest contact detection state, see _chest_contact_detected(). Its samples come from the motor controller's reply
# history on every read, so only the baseline, which outlives that history, is kept here
_descent_start_time: float | None = None  # time.monotonic() when the descent started, None while not detecting
_contact_baseline_a: float | None = None  # this descent's free-running |q current|, None until its window has passed

# Define sensor limits struct, see check_sensor_error(). Both directions alike, since the frame works either way round
@dataclasses.dataclass()
class SensorLimits:
    tilt_deg: float  # most tilt since the tilt baseline, in any direction, in degrees
    shove_x_mps2: float = math.inf  # most |shove| along device_x (along the body). inf turns the shove check off
    shove_z_mps2: float = math.inf  # most |shove| along device_z (across the body)

# Define limits for zeroing and compressions. Checked on the bench with scripts/movement_check.py (2026-12-03), without
# compressions. TODO: Check them against compressions on a manikin (scripts/plot_imu_log.py summarizes them per mode)
zeroing_limits = SensorLimits(tilt_deg=5.0, shove_x_mps2=2, shove_z_mps2=2)
compression_limits = SensorLimits(tilt_deg=5.0, shove_x_mps2=2, shove_z_mps2=2)

# Whether a kneel failure stops compressions. While False, both checks still run and go to the IMU log, so only
# run on the bench or a manikin with someone on the Pause button
KNEEL_CHECK_ENABLED: bool = True

# Accelerometer and game rotation vector report period. Must be shorter than the main loop's tick so each read gets a
# fresh sample; at the same rate, the two drift against each other and reads repeat or skip samples
IMU_REPORT_INTERVAL_US: int = 15_000

# Device axes (device_x, device_y, device_z), unit vectors in IMU axes, right-handed: device_x along the body toward
# end A of the frame, device_y up, device_z across the body to the right when facing end A. Accelerometer readings are
# turned into device axes with them, for the shove check and the IMU log. The tilt check doesn't need them, see Tilt
# Detection. Measured 2026-12-03: the IMU sits about 8 degrees off, with -X toward end A and -Y up. Remeasure whenever the
# IMU or its board is remounted, with `python scripts/imu_calibrate.py --mount`, and paste in what it prints
IMU_DEVICE_AXES: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]] = (
    (-0.9899, 0.132, 0.05179),
    (-0.13315, -0.99091, -0.01929),
    (0.04877, -0.02599, 0.99847),
)
IMU_MOUNT_TOLERANCE: float = 0.02  # most the axes may be off unit length, or off perpendicular (as a dot product)

# Tilt, see Tilt Detection. TODO: Check on a manikin that compressions' shaking doesn't leak into it
TILT_BASELINE_SEC: float = 1.0  # seconds of reads after reset_kneel_failure_checks() averaged into the baseline

# Shove, see Shove
SHOVE_AVERAGE_SEC: float = 0.1  # about 5 reads, smooths out single-read noise but keeps a push of 0.1-0.3 s
# Two compressions at actuation.COMPRESSIONS_PER_MIN (110 a minute). A whole number of compressions, so their shaking
# cancels out of the average. Keep it in step if the rate changes (sensing can't import actuation, which imports it)
SHOVE_GRAVITY_SEC: float = 2 * 60.0 / 110.0
# The shove's averages run on their own clock, where a wait between reads (e.g. a pause) counts as at most this long. So
# the averages carry on from the last reads, instead of starting over from the first few shaken ones
SHOVE_MAX_STEP_SEC: float = 0.25

# IMU log: one CSV row per IMU read in read_sensors(), see _log_imu_row()
IMU_LOG_FSYNC_SEC: float = 5.0  # seconds between saves to the SD card, bounds what a power cut can lose
IMU_LOG_COLUMNS: list[str] = [
    "t_mono",          # time.monotonic() of the read, same clock as MotorState.timestamp
    "t_unix",          # time.time() of the read, same clock as the moteus_raw_*.log stamps
    "mode",            # ControlMode read_sensors() was called with
    "tilt_check",      # "pass" or "fail", the tilt check's own verdict, or "wait" while the tilt baseline is taken
    "kneel_enforced",  # 1 if a kneel failure stops compressions (KNEEL_CHECK_ENABLED), 0 if it's only logged
    "shove_check",     # "pass" or "fail" (a shove past the mode's limit), or "wait" while the tilt baseline is taken
    "ax", "ay", "az",  # accelerometer, m/s^2, in IMU axes
    "dev_x", "dev_y", "dev_z",  # the same reading in device axes (see IMU_DEVICE_AXES), m/s^2. dev_y is up
    "quat_i", "quat_j", "quat_k", "quat_real",  # the BNO085's game rotation vector, what tilt is worked out from
    "tilt_deg",        # tilt since the baseline, in any direction, degrees. Blank while the baseline is taken
    "shove_x_mps2",    # shove along device_x, m/s^2, positive while accelerating toward end A. Blank like tilt_deg
    "shove_z_mps2",    # shove along device_z, m/s^2, positive while accelerating to the right of end A. Blank likewise
    "motor_pos_m",     # plunger travel down from the startup position (rotary absolute zero), meters
    "motor_iq_a",      # motor q-axis current, amps. Blank if the motor controller can't give one
]

# IMU log state, see _open_imu_log()
_imu_log_file: TextIO | None = None
_imu_log_writer: Any = None  # csv.writer for _imu_log_file
_imu_log_last_mode: ControlMode | None = None  # mode of the last row. A mode change saves the log to the SD card
_imu_log_last_fsync: float = 0.0  # time.monotonic() of the last save to the SD card
_imu_log_fsync_thread: threading.Thread | None = None  # see _request_imu_log_fsync()
_imu_log_atexit_registered: bool = False

# Verdicts of the last tilt and shove checks, so only changes are logged, see check_sensor_error()
_tilt_check_failing: bool = False
_shove_check_failing: bool = False

# Tilt baseline, see _update_tilt() and reset_kneel_failure_checks()
_tilt_baseline_start: float | None = None  # time.monotonic() of the baseline's first read, None before one
_tilt_baseline_sum: tuple[float, float, float] = (0.0, 0.0, 0.0)  # up, in IMU axes, summed over the baseline's reads
_tilt_baseline: tuple[float, float, float] | None = None  # that sum once the baseline is taken, None while it's taken

# Shove state, see _update_shove()
# (shove clock time, accelerometer reading in device axes) over SHOVE_GRAVITY_SEC
_shove_window: collections.deque[tuple[float, tuple[float, float, float]]] = collections.deque()
_shove_clock: float = 0.0  # seconds, the clock the shove's averages run on, see SHOVE_MAX_STEP_SEC
_shove_last_read: float | None = None  # time.monotonic() of the last read added


def init_sensors(motor_controller: MoteusThread, pi: pigpio.pi, imu_log_path: Path | None = None) -> ErrorCode:
    """Initialize the shared GPIO and sensor hardware used by the system.

    Args:
        motor_controller (MoteusThread): The shared moteus controller instance, from actuation.py
        pi (pigpio.pi): The shared pigpio instance, from HMI.py
        imu_log_path (Path | None): CSV to log every IMU read to (see _log_imu_row()), or None for no log

    Returns:
        ErrorCode: Normal if every sensor came up, ERROR_INIT_FAILURE otherwise. The IMU log failing to open is logged
        but doesn't fail init
    """
    global _pi, _vl53, _bno, _i2c, _motor_controller
    global rotary_absolute_zero_position, ToF_absolute_zero_position, force_zero_value
    global rotary_zero_position, ToF_zero_position

    logging.debug("Initializing sensors...")
    
    # Pull the shared moteus controller instance from actuation.py
    _motor_controller = motor_controller
    _pi = pi

    # The Pi's default I2C pins (SCL GPIO 3, SDA GPIO 2)
    try:
        _i2c = busio.I2C(board.SCL, board.SDA)
    except Exception as e:
        logging.error(f"Failed to initialize I2C bus: {e}")
        return ErrorCode.ERROR_INIT_FAILURE

    # DEPRICATED - NO MORE ToF
    # # VL53L0X time-of-flight sensor
    # try:
    #     _vl53 = adafruit_vl53l0x.VL53L0X(_i2c)
    # except Exception as e:
    #     logging.error(f"VL53L0X initialization failed: {e}")
    #     return ErrorCode.ERROR_INIT_FAILURE

    # BNO085 IMU 
    try:
        _bno = BNO08X_I2C(_i2c)
        # The accelerometer (shove check) and game rotation vector (tilt) reports
        _enable_imu_reports()
        # One read, so a dead IMU fails init here instead of at zeroing. The frame doesn't need to be still
        if read_IMU() is None:
            raise RuntimeError("IMU read returned None")
    except Exception as e:
        logging.error(f"BNO085 initialization failed: {e}")
        return ErrorCode.ERROR_INIT_FAILURE

    # Device axes, for the shove check
    error: ErrorCode = _check_imu_device_axes()
    if error != ErrorCode.NORMAL_OPERATION:
        return error
    
    # Zero the position sensors
    try:
        rotary_zero_position = read_rotary_encoder()
        rotary_absolute_zero_position = rotary_zero_position
    except Exception as e:
        logging.error(f"Rotary encoder absolute zeroing failed: {e}")
        return ErrorCode.ERROR_INIT_FAILURE
    
    # DEPRICATED - NO MORE ToF
    # try:
    #     ToF_zero_position = read_ToF_sensor()
    #     ToF_absolute_zero_position = ToF_zero_position
    # except Exception as e:
    #     logging.error(f"ToF absolute zeroing failed: {e}")
    #     return ErrorCode.ERROR_INIT_FAILURE
    
    # DEPRICATED - CURRENT SENSING VIA MOTEUS INSTEAD
    # Zero the force sensor
    # try:
    #     force_zero_value = read_force_sensor()
    # except Exception as e:
    #     logging.error(f"Force sensor zeroing failed: {e}")
    #     return ErrorCode.ERROR_INIT_FAILURE
    
    reset_kneel_failure_checks()
    if not KNEEL_CHECK_ENABLED:
        logging.warning("IMU kneel failure checks are OFF (log only): a kneel failure won't stop "
                        "compressions. Set KNEEL_CHECK_ENABLED in sensing.py to turn them on")

    # The IMU log is for review after a run, so it failing to open doesn't stop the machine
    if imu_log_path is not None:
        _open_imu_log(imu_log_path)

    logging.info("Sensors initialized")
    return ErrorCode.NORMAL_OPERATION


def read_sensors(control_mode: ControlMode) -> ErrorCode:
    """Read and validate sensor readings for control mode-appropriate setpoints

    Returns:
        ErrorCode: Normal if readings are valid, ERROR_IMU_KNEEL_FAILURE (see check_sensor_error()),
        ZEROING_FINISHED on chest contact while zeroing (whatever else was found), ERROR_SENSOR_FAILURE otherwise
    """
    global zeroing_limits, compression_limits
    sensor_limits: SensorLimits
    match control_mode:
        case ControlMode.ZEROING:
            sensor_limits = zeroing_limits
        case ControlMode.COMPRESSIONS:
            sensor_limits = compression_limits
        case ControlMode.PAUSE_RETRACT:
            sensor_limits = compression_limits
        case _:
            logging.error(f"Invalid control mode for sensor reading: {control_mode}")
            return ErrorCode.ERROR_SENSOR_FAILURE
        
    # TODO: Decide whether to keep the latest readings in globals for other functions instead of polling
    # The rotary reading isn't validated against anything, but reading it still catches a lost moteus
    try:
        rotary_position: float = read_rotary_encoder()
    except Exception as e:
        logging.error(f"Rotary encoder read failed: {e}")
        return ErrorCode.ERROR_SENSOR_FAILURE

    try:
        reading = read_IMU()
        if reading is None:
            logging.error("IMU read returned None")
            return ErrorCode.ERROR_SENSOR_FAILURE
        current_accel, current_quaternion = reading
    except Exception as e:
        logging.error(f"IMU read failed: {e}")
        return ErrorCode.ERROR_SENSOR_FAILURE

    # Tilt and shove from the IMU reading, see Tilt Detection and Shove
    now: float = time.monotonic()
    tilt_deg: float | None = _update_tilt(current_quaternion, now)
    _update_shove(current_accel, now)
    shove: tuple[float, float] | None = _shove_mps2()

    # Logged before validation, so a new failure's fsync (see _report_check()) includes this row
    _log_imu_row(control_mode, sensor_limits, current_accel, current_quaternion, rotary_position, tilt_deg, shove)

    # Defensive programming: default to error, but if all readings are valid return normal operation
    validation_error: ErrorCode = ErrorCode.ERROR_SENSOR_FAILURE

    # Check readings against limits for the current control mode
    check_result: ErrorCode = check_sensor_error(sensor_limits, (tilt_deg, shove))
    if check_result in (ErrorCode.NORMAL_OPERATION, ErrorCode.ERROR_IMU_KNEEL_FAILURE):
        # Pass through IMU kneel failure error code
        validation_error = check_result

    # Zeroing Case: chest contact finishes zeroing, whatever the checks found
    if control_mode == ControlMode.ZEROING and _chest_contact_detected():
        logging.info("Zeroing complete: chest contact detected")
        return ErrorCode.ZEROING_FINISHED

    return validation_error

def zero_position() -> ErrorCode:
    """Set the rotary encoder's zeroed position. Call once zeroing is complete, with the plunger at the zeroed position.

    Returns:
        ErrorCode: Normal if successful, ERROR_SENSOR_FAILURE if failed
    """
    global rotary_zero_position

    # TODO: Determine if this read_sensors() is necessary
    error = read_sensors(ControlMode.ZEROING)
    if error != ErrorCode.ZEROING_FINISHED:
        logging.error(f"Zeroing not finished, cannot set zeroed positions: {error}")
        return ErrorCode.ERROR_SENSOR_FAILURE

    if zero_rotary_encoder() != ErrorCode.NORMAL_OPERATION:
        logging.error("Failed to set zeroed positions for sensors")
        return ErrorCode.ERROR_SENSOR_FAILURE

    logging.info(f"Zeroed positions set: Rotary {rotary_zero_position}")
    return ErrorCode.NORMAL_OPERATION

def get_rotary_zero_position() -> float:
    """Get the zeroed position of the rotary encoder in rotations.

    Returns:
        float: Zeroed position of the rotary encoder in rotations.
    """
    global rotary_zero_position
    return rotary_zero_position

def get_rotary_absolute_zero_position() -> float:
    """Get the absolute zeroed position of the rotary encoder in rotations.

    Returns:
        float: Absolute zeroed position of the rotary encoder in rotations.
    """
    global rotary_absolute_zero_position
    return rotary_absolute_zero_position


def battery_check() -> ErrorCode:
    """Ensure sufficient charge for operation.
    TODO: Split into a startup check with a higher threshold, so a run doesn't die midway, and continuous monitoring.

    Returns:
        ErrorCode: Normal if battery is sufficient, otherwise ERROR_LOW_BATTERY
    """
    global _motor_controller
    logging.debug("Checking battery voltage...")
    
    try:
        battery_voltage: float = _motor_controller.get_battery_voltage()
    except Exception as e:
        logging.error(f"Battery voltage read failed: {e}")
        # Motor failure because moteus let us down
        return ErrorCode.ERROR_MOTOR_FAILURE
    
    if battery_voltage < BATTERY_THRESHOLD_V:
        return ErrorCode.ERROR_LOW_BATTERY
    return ErrorCode.NORMAL_OPERATION


def check_lead_screw_position(position_m: float, setpoint_m: float, encoder_positions_m: tuple[float, ...]) -> ErrorCode:
    """Validate the lead screw encoders against the stepper position and against each other, catching missed steps or
    stalls and the two lead screws drifting out of sync (racking). While steps are playing out the carriage may be
    anywhere between its position and setpoint, so encoders are accepted anywhere in that range (plus tolerance).

    Args:
        position_m (float): Current carriage position from stepper.get_position(), in meters from home
        setpoint_m (float): Carriage setpoint from stepper.get_setpoint(), in meters from home
        encoder_positions_m (tuple[float, ...]): Position of each lead screw from its encoder, in meters from home

    Returns:
        ErrorCode: Normal if valid, ERROR_MOTOR_FAILURE if the steppers disagree with the encoders, ERROR_SENSOR_FAILURE if the encoder readings are unusable
    """
    lower_m: float = min(position_m, setpoint_m) - STEPPER_POSITION_TOLERANCE_M
    upper_m: float = max(position_m, setpoint_m) + STEPPER_POSITION_TOLERANCE_M

    for index, encoder_m in enumerate(encoder_positions_m):
        if not (lower_m <= encoder_m <= upper_m):
            logging.error(f"Lead screw {index} position error: Position {position_m} m, Setpoint {setpoint_m} m, Encoder {encoder_m} m")
            return ErrorCode.ERROR_MOTOR_FAILURE

    try:
        encoder_spread_m: float = max(encoder_positions_m) - min(encoder_positions_m)
    except Exception as e:
        # e.g. no encoder readings at all
        logging.error(f"Lead screw encoder spread could not be computed: {e}")
        return ErrorCode.ERROR_SENSOR_FAILURE

    if encoder_spread_m > LEAD_SCREW_SYNC_TOLERANCE_M:
        logging.error(f"Lead screws out of sync: Encoders {encoder_positions_m} m")
        return ErrorCode.ERROR_MOTOR_FAILURE

    return ErrorCode.NORMAL_OPERATION


def init_contact_detection() -> None:
    """Start chest contact detection, at the start of the zeroing descent (actuation.zeroing()). Clears any earlier
    detection, so a repeat zeroing (e.g. after a kneel failure) starts over. Non-blocking.
    """
    global _descent_start_time, _contact_baseline_a
    _descent_start_time = time.monotonic()  # only replies from after the descent started count
    _contact_baseline_a = None
    logging.debug("Chest contact detection started")


def reset_contact_detection() -> None:
    """Stop chest contact detection and forget any detection, e.g. when a new zeroing starts. Until
    init_contact_detection() is called again, _chest_contact_detected() reports no contact. Non-blocking.
    """
    global _descent_start_time, _contact_baseline_a
    _descent_start_time = None
    _contact_baseline_a = None


def reset_kneel_failure_checks() -> None:
    """Start the kneel failure checks over, once the frame is placed on the patient (actuation.init_zeroing()): a new
    tilt baseline from the next TILT_BASELINE_SEC of reads. Until then there's no tilt or shove, and both checks pass.
    Non-blocking.
    """
    global _tilt_baseline_start, _tilt_baseline_sum, _tilt_baseline, _tilt_check_failing, _shove_check_failing
    _tilt_baseline_start = None
    _tilt_baseline_sum = (0.0, 0.0, 0.0)
    _tilt_baseline = None
    _shove_window.clear()
    _tilt_check_failing = False
    _shove_check_failing = False

# -------- PRIVATE FUNCTIONS --------

def check_sensor_error(sensor_limits: SensorLimits,
                       sensor_readings: tuple[float | None, tuple[float, float] | None]) -> ErrorCode:
    """Determines if any sensor readings are out of intended range: the tilt check and the shove check. Logs
    each check's verdict when it changes, so failing reads don't flood the log (the IMU log has every read).

    Args:
        sensor_limits (SensorLimits): Sensor limits struct for the current operation
        sensor_readings (tuple): (tilt_deg, shove), from _update_tilt() and _shove_mps2(). Each is None while the tilt
            baseline is taken, which passes

    Returns:
        ErrorCode: Normal if readings are valid, ERROR_IMU_KNEEL_FAILURE if either check failed (the logged check
        names which). Only Normal while the checks are only logging (KNEEL_CHECK_ENABLED)
    """
    global _tilt_check_failing, _shove_check_failing
    tilt_deg, shove = sensor_readings

    # A verdict only changes with a reading: reset_kneel_failure_checks() sets both passing while there's none
    tilt_failed: bool = tilt_exceeded(sensor_limits, tilt_deg)
    if tilt_deg is not None and tilt_failed != _tilt_check_failing:
        _tilt_check_failing = tilt_failed
        _report_check("tilt check", tilt_failed,
                      f"tilt {tilt_deg:.1f} deg since the baseline (limit {sensor_limits.tilt_deg:g})")

    shove_found: bool = shove_detected(sensor_limits, shove)
    if shove is not None and shove_found != _shove_check_failing:
        _shove_check_failing = shove_found
        _report_check("shove check", shove_found,
                      f"shove {shove[0]:+.2f} m/s^2 along device_x (limit {sensor_limits.shove_x_mps2:g}), "
                      f"{shove[1]:+.2f} along device_z (limit {sensor_limits.shove_z_mps2:g})")

    if KNEEL_CHECK_ENABLED and (tilt_failed or shove_found):
        return ErrorCode.ERROR_IMU_KNEEL_FAILURE
    return ErrorCode.NORMAL_OPERATION


def _report_check(check: str, failed: bool, reading: str) -> None:
    """Log a check's new verdict: a failure (an error if it stops compressions, a warning if it's only logging, see
    KNEEL_CHECK_ENABLED), or passing again. A new failure also saves the IMU log to the SD card.

    Args:
        check (str): The check's name, e.g. "tilt check"
        failed (bool): The check's new verdict
        reading (str): The reading it's from, with its limit
    """
    if not failed:
        logging.info(f"IMU {check} passing again: {reading}")
        return
    if KNEEL_CHECK_ENABLED:
        logging.error(f"IMU {check} failed: {reading}")
    else:
        logging.warning(f"IMU {check} failing (log only, compressions continue): {reading}")
    _request_imu_log_fsync()


def tilt_exceeded(sensor_limits: SensorLimits, tilt_deg: float | None) -> bool:
    """Determines if the frame has tipped too far since the tilt baseline, in any direction.

    Args:
        sensor_limits (SensorLimits): Tilt limit for the current operation
        tilt_deg (float | None): Tilt since the baseline in degrees, from _update_tilt(). None while the baseline is
            taken, which passes

    Returns:
        bool: True if the tilt is past the limit (or NaN)
    """
    return tilt_deg is not None and _exceeds(tilt_deg, sensor_limits.tilt_deg)


def shove_detected(sensor_limits: SensorLimits, shove: tuple[float, float] | None) -> bool:
    """Determines if the frame is being pushed along the floor harder than the limits, either way along either axis.

    Args:
        sensor_limits (SensorLimits): Shove limits for the current operation
        shove (tuple[float, float] | None): Shove in m/s^2 (along device_x, along device_z), from _shove_mps2(). None
            while the tilt baseline is taken, which passes

    Returns:
        bool: True if either shove is past its limit
    """
    if shove is None:
        return False
    return _exceeds(abs(shove[0]), sensor_limits.shove_x_mps2) or _exceeds(abs(shove[1]), sensor_limits.shove_z_mps2)


def _exceeds(value: float, limit: float) -> bool:
    """Whether a check's reading is past its limit. Written so NaN counts as past it: a bad read fails the check."""
    return not value <= limit


def _chest_contact_detected() -> bool:
    """Whether the plunger has reached the chest during the zeroing descent. Called by read_sensors() on every ZEROING
    read, and checks every motor sample the motor controller still keeps (moteus_thread.STATE_HISTORY_LENGTH, far more
    than come in between reads), so a spike that's over by the time of the read still counts:
    1. Ignore the current for ZEROING_SETTLE_SEC after the descent starts, while the motor accelerates
    2. Average |q current| for the next ZEROING_BASELINE_SEC: the free-running baseline, kept once its window has passed
    3. Contact once |q current| exceeds the baseline by ZEROING_CURRENT_THRESHOLD_A for ZEROING_SPIKE_SAMPLES samples
       in a row
    False outside the descent (before init_contact_detection(), or after reset_contact_detection()).

    Returns:
        bool: True once chest contact is detected, False otherwise
    """
    global _contact_baseline_a

    if _descent_start_time is None:
        return False

    # Every kept sample since the motor settled, as (seconds into the descent, |q current|). The current's sign depends
    # on the motor direction, only the magnitude matters
    samples: list[tuple[float, float]] = [
        (state.timestamp - _descent_start_time, abs(state.q_current))
        for state in _motor_controller.get_states_since(_descent_start_time + ZEROING_SETTLE_SEC)
    ]
    baseline_end_s: float = ZEROING_SETTLE_SEC + ZEROING_BASELINE_SEC

    # Average the free-running current into the baseline once a later sample shows its window is over. No samples in
    # the window means nothing to compare against: the motor not replying stops the descent as a motor failure anyway
    if _contact_baseline_a is None:
        if not samples or samples[-1][0] < baseline_end_s:
            return False
        window: list[float] = [current_a for sample_s, current_a in samples if sample_s < baseline_end_s]
        if not window:
            return False
        _contact_baseline_a = sum(window) / len(window)

    spike_run: int = 0  # samples in a row over the threshold
    for sample_s, current_a in samples:
        if sample_s < baseline_end_s:
            continue
        spike_run = spike_run + 1 if current_a - _contact_baseline_a > ZEROING_CURRENT_THRESHOLD_A else 0
        if spike_run >= ZEROING_SPIKE_SAMPLES:
            logging.info(f"Chest contact: {current_a:.2f} A vs baseline {_contact_baseline_a:.2f} A, "
                         f"{sample_s:.2f} s into the descent")
            return True

    return False


def read_force_sensor() -> float:
    """DEPRICATED - Read the force sensor and return the value in Newtons

    Returns:
        float: Force sensor reading in Newtons
    """
    raw_reading: int = read_ADC()
    raw_voltage: float = (raw_reading / (2**ADC_BITS)) * ADC_VDD

    # TODO: Calibrate force sensor
    # Placeholder conversion: 1V = 100N
    force_newtons: float = raw_voltage * 100.0

    return force_newtons


def read_ADC() -> int:
    """DEPRICATED - Read the analog-to-digital converter (ADC) and return the raw value

    The chip sends 2 bytes:
      Byte 1: 0 0 0 0 0 0 D9 D8   (upper 6 bits are don't-care/zero)
      Byte 2: D7 D6 D5 D4 D3 D2 D1 D0

    So the 10-bit value is ((byte1 & 0x03) << 8) | byte2

    Returns:
        int: ADC reading in raw counts (0-1023)
    """
    global _pi, _i2c

    result: bytearray = bytearray(2)

    # Read ADC
    _i2c.readfrom_into(ADC_ADDR, result)
    raw: int = ((result[0] & 0x03) << 8) | result[1]
    
    return raw


def read_ToF_sensor() -> int:
    """DEPRICATED - Read the time-of-flight sensor and return the value in millimeters

    Returns:
        int: ToF sensor reading in millimeters
    """
    global _vl53
    return _vl53.range


def read_IMU() -> tuple[tuple[float, float, float], tuple[float, float, float, float]] | None:
    """Read the IMU's accelerometer and game rotation vector (the accelerometer and gyro fused on the chip into an
    orientation).

    Returns:
        tuple | None: (acceleration, quaternion), or None if either read returned None. Acceleration in m/s^2
        (x, y, z), in IMU axes. Quaternion (i, j, k, real), a unit quaternion that turns the IMU's axes into the chip's
        world axes (z up, heading arbitrary)
    """
    global _bno
    accel: tuple[float, float, float] | None = _bno.acceleration
    quaternion: tuple[float, float, float, float] | None = _bno.game_quaternion
    if accel is None or quaternion is None:
        return None
    return accel, quaternion


def _enable_imu_reports() -> None:
    """Turn on the BNO085's accelerometer and game rotation vector reports, each every IMU_REPORT_INTERVAL_US.
    enable_feature() returns once the report's first reading is in, so both can be read straight away. Library versions
    without report_interval (e.g. 1.2.0) fall back to the 50 ms default with a warning instead of failing init.
    """
    global _bno
    for report in (adafruit_bno08x.BNO_REPORT_ACCELEROMETER, adafruit_bno08x.BNO_REPORT_GAME_ROTATION_VECTOR):
        try:
            _bno.enable_feature(report, report_interval=IMU_REPORT_INTERVAL_US)
        except TypeError:
            logging.warning("This adafruit-circuitpython-bno08x has no report_interval, so the IMU reports every 50 ms "
                            "and some IMU log rows will repeat a sample. Upgrade the library to fix it")
            _bno.enable_feature(report)


# --- IMU device axes --------------------------------------------------------------------------------------------------

def _dot(a: tuple[float, ...], b: tuple[float, ...]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _check_imu_device_axes() -> ErrorCode:
    """Check IMU_DEVICE_AXES are unit length, perpendicular and right-handed (to within IMU_MOUNT_TOLERANCE), so a
    mistyped paste fails init instead of skewing the shove check.

    Returns:
        ErrorCode: NORMAL_OPERATION if they are, ERROR_INIT_FAILURE otherwise
    """
    device_x, device_y, device_z = IMU_DEVICE_AXES
    # Written so NaN fails too
    unit_length: bool = all(abs(math.sqrt(_dot(axis, axis)) - 1.0) <= IMU_MOUNT_TOLERANCE for axis in IMU_DEVICE_AXES)
    perpendicular: bool = all(abs(_dot(a, b)) <= IMU_MOUNT_TOLERANCE
                              for a, b in ((device_x, device_y), (device_y, device_z), (device_z, device_x)))
    right_handed: bool = _dot(_cross(device_x, device_y), device_z) >= 1.0 - IMU_MOUNT_TOLERANCE
    if not (unit_length and perpendicular and right_handed):
        logging.error("sensing.IMU_DEVICE_AXES isn't a set of unit length, perpendicular, right-handed axes. "
                      "Remeasure with scripts/imu_calibrate.py --mount")
        return ErrorCode.ERROR_INIT_FAILURE
    return ErrorCode.NORMAL_OPERATION


def _to_device_axes(reading: tuple[float, float, float]) -> tuple[float, float, float]:
    """An IMU reading in device axes (device_x, device_y, device_z), see IMU_DEVICE_AXES."""
    return (_dot(IMU_DEVICE_AXES[0], reading), _dot(IMU_DEVICE_AXES[1], reading), _dot(IMU_DEVICE_AXES[2], reading))


# --- Tilt Detection ---------------------------------------------------------------------------------------------------
# The BNO085's game rotation vector is its own fusion of accelerometer and gyro, so shoves and shaking barely move it.
# Its pitch and roll are held to gravity, but its heading has no reference and drifts, so only which way is up is taken
# from it. Tilt is the angle between up now and the baseline's up (averaged over TILT_BASELINE_SEC once the frame is
# placed), in any direction. Each read is compared on its own, since the chip's fusion already smooths it. An angle
# between two vectors is the same in any axes, so this needs no device axes. It's the same with the frame either way
# round, and the same if the chip's world has z down (both ups flip together).

def _up_from_quaternion(quaternion: tuple[float, float, float, float]) -> tuple[float, float, float]:
    """Which way is up, in the IMU's axes, from a game rotation vector (i, j, k, real): the world's z turned back into
    the IMU's axes, the bottom row of the quaternion's rotation matrix. Unit length for a unit quaternion. The heading
    doesn't change it, and neither does the quaternion's sign (q and -q are the same orientation)."""
    i, j, k, real = quaternion
    return (2.0 * (i * k - real * j), 2.0 * (j * k + real * i), 1.0 - 2.0 * (i * i + j * j))


def _angle_deg(a: tuple[float, float, float], b: tuple[float, float, float]) -> float:
    """Degrees between two vectors of any length. atan2 of the cross and dot products stays accurate near 0, where acos
    of the dot product loses precision. NaN in either gives NaN."""
    cross: tuple[float, float, float] = _cross(a, b)
    return math.degrees(math.atan2(math.sqrt(_dot(cross, cross)), _dot(a, b)))


def _update_tilt(quaternion: tuple[float, float, float, float], now: float) -> float | None:
    """Add a read to the tilt baseline while it's taken, otherwise compare it with the baseline.

    Args:
        quaternion (tuple[float, float, float, float]): The IMU's game rotation vector, (i, j, k, real)
        now (float): time.monotonic() of the read

    Returns:
        float | None: Degrees tipped since the baseline, in any direction. None until TILT_BASELINE_SEC of reads after
        reset_kneel_failure_checks() have gone into the baseline. The read that completes it is compared with it too
    """
    global _tilt_baseline_start, _tilt_baseline_sum, _tilt_baseline
    up: tuple[float, float, float] = _up_from_quaternion(quaternion)
    if _tilt_baseline is None:
        if _tilt_baseline_start is None:
            _tilt_baseline_start = now
        _tilt_baseline_sum = (_tilt_baseline_sum[0] + up[0], _tilt_baseline_sum[1] + up[1],
                              _tilt_baseline_sum[2] + up[2])
        if now - _tilt_baseline_start < TILT_BASELINE_SEC:
            return None
        _tilt_baseline = _tilt_baseline_sum  # a sum points the same way as an average
    return _angle_deg(_tilt_baseline, up)


# --- Shove ------------------------------------------------------------------------------------------------------------
# The raw accelerometer reading averaged over the last SHOVE_AVERAGE_SEC, minus its average over SHOVE_GRAVITY_SEC
# (gravity plus any slow lean), along device_x and device_z, is how hard the frame is accelerating along the floor. A
# shove reads one sign while the frame speeds up and the other as it stops. A slow slide barely accelerates, so this
# misses it; and a quick change of lean looks like a shove for a moment, since an accelerometer can't tell the two apart.

def _update_shove(accel: tuple[float, float, float], now: float) -> None:
    """Add an accelerometer reading to the shove's window, for _shove_mps2(), and drop readings older than
    SHOVE_GRAVITY_SEC on the shove clock.

    Args:
        accel (tuple[float, float, float]): IMU accelerometer reading in m/s^2, in IMU axes
        now (float): time.monotonic() of the read
    """
    global _shove_clock, _shove_last_read

    # A long wait between reads only moves the shove clock SHOVE_MAX_STEP_SEC
    if _shove_last_read is not None:
        _shove_clock += max(0.0, min(now - _shove_last_read, SHOVE_MAX_STEP_SEC))
    _shove_last_read = now

    _shove_window.append((_shove_clock, _to_device_axes(accel)))
    while _shove_window[0][0] < _shove_clock - SHOVE_GRAVITY_SEC:
        _shove_window.popleft()


def _shove_mps2() -> tuple[float, float] | None:
    """How hard the frame is accelerating along the floor, from the accelerometer readings _update_shove() keeps. Call
    it after _update_shove() for the latest read.

    Returns:
        tuple[float, float] | None: Shove in m/s^2, (along device_x, along device_z), positive while accelerating toward
        end A, toward device_z. None while the tilt baseline is taken
    """
    if _tilt_baseline is None or not _shove_window:
        return None
    latest: float = _shove_window[-1][0]
    long_sum: list[float] = [0.0, 0.0]
    short_sum: list[float] = [0.0, 0.0]
    short_count: int = 0
    for clock, reading in _shove_window:  # device_x and device_z, the two along the floor
        long_sum[0] += reading[0]
        long_sum[1] += reading[2]
        if clock >= latest - SHOVE_AVERAGE_SEC:
            short_sum[0] += reading[0]
            short_sum[1] += reading[2]
            short_count += 1
    count: int = len(_shove_window)
    return (short_sum[0] / short_count - long_sum[0] / count, short_sum[1] / short_count - long_sum[1] / count)


# --- IMU log ---------------------------------------------------------------------------------------------------------

def _open_imu_log(path: Path) -> None:
    """Start a new IMU log at path and write the header row, closing any log already open. Line buffered, so a crash
    loses nothing; a power cut can lose what isn't saved to the SD card yet (see _request_imu_log_fsync()). If the
    file can't be opened, that's logged and the machine runs without the log.

    Args:
        path (Path): CSV file to create, its folder is created if needed
    """
    global _imu_log_file, _imu_log_writer, _imu_log_last_mode, _imu_log_last_fsync, _imu_log_atexit_registered

    close_imu_log()
    try:
        path.parent.mkdir(parents=True, exist_ok=True)
        _imu_log_file = open(path, "w", newline="", buffering=1)
        _imu_log_writer = csv.writer(_imu_log_file, lineterminator="\n")
        _imu_log_writer.writerow(IMU_LOG_COLUMNS)
    except OSError as e:
        logging.error(f"Couldn't open the IMU log at {path}, IMU reads won't be logged: {e}")
        close_imu_log()
        return

    _imu_log_last_mode = None
    _imu_log_last_fsync = time.monotonic()
    # So sys.exit() (main.py's fatal error path) and any other normal exit still save the end of the log
    if not _imu_log_atexit_registered:
        atexit.register(close_imu_log)
        _imu_log_atexit_registered = True
    logging.info(f"Logging IMU reads to {path}")


def _log_imu_row(control_mode: ControlMode, sensor_limits: SensorLimits, accel: tuple[float, float, float],
                 quaternion: tuple[float, float, float, float], rotary_position: float, tilt_deg: float | None,
                 shove: tuple[float, float] | None) -> None:
    """Write one IMU read to the IMU log as a row of IMU_LOG_COLUMNS, if a log is open, with each check's verdict
    against sensor_limits. Never raises: if the write fails, that's logged and IMU logging stops for the rest of the
    run, but the machine carries on. Saves the log to the SD card when the mode changes, and every IMU_LOG_FSYNC_SEC.

    Args:
        control_mode (ControlMode): Mode read_sensors() was called with
        sensor_limits (SensorLimits): Sensor limits struct for the current operation
        accel (tuple[float, float, float]): IMU accelerometer reading in m/s^2 (x, y, z)
        quaternion (tuple[float, float, float, float]): The IMU's game rotation vector from the same read
        rotary_position (float): Motor rotary position in rotations, from the same read_sensors() call
        tilt_deg (float | None): Tilt since the baseline in degrees, None while it's taken
        shove (tuple[float, float] | None): Shove from _shove_mps2(), None while the tilt baseline is taken
    """
    global _imu_log_last_mode

    if _imu_log_writer is None:
        return

    try:
        motor_pos_m: float = (rotary_position - rotary_absolute_zero_position) / BLDC_ROTATIONS_PER_M
        device: tuple[float, float, float] = _to_device_axes(accel)
        _imu_log_writer.writerow([
            f"{time.monotonic():.4f}",
            f"{time.time():.4f}",
            control_mode.name,
            "wait" if tilt_deg is None else ("fail" if tilt_exceeded(sensor_limits, tilt_deg) else "pass"),
            int(KNEEL_CHECK_ENABLED),
            "wait" if shove is None else ("fail" if shove_detected(sensor_limits, shove) else "pass"),
            f"{accel[0]:.4f}", f"{accel[1]:.4f}", f"{accel[2]:.4f}",
            f"{device[0]:.4f}", f"{device[1]:.4f}", f"{device[2]:.4f}",
            *(f"{value:.5f}" for value in quaternion),
            "" if tilt_deg is None else f"{tilt_deg:.3f}",
            "" if shove is None else f"{shove[0]:.4f}",
            "" if shove is None else f"{shove[1]:.4f}",
            f"{motor_pos_m:.5f}",
            _motor_current_for_log(),
        ])
    except Exception as e:
        logging.error(f"IMU log write failed, IMU logging stopped for this run: {e}")
        close_imu_log()
        return

    if control_mode != _imu_log_last_mode or time.monotonic() - _imu_log_last_fsync >= IMU_LOG_FSYNC_SEC:
        _request_imu_log_fsync()
    _imu_log_last_mode = control_mode


def _motor_current_for_log() -> str:
    """Motor q-axis current for the IMU log's motor_iq_a column, blank if the motor controller can't give one."""
    try:
        return f"{_motor_controller.get_motor_current():.4f}"
    except Exception:
        return ""


def _request_imu_log_fsync() -> None:
    """Save the IMU log to the SD card (os.fsync) in a background thread, since Linux can otherwise hold about 30 s of
    writes in memory. An fsync can take tens of ms, longer than a main loop tick, so it stays off the main thread.
    Skipped if the last one is still running; the next one covers what it missed.
    """
    global _imu_log_fsync_thread, _imu_log_last_fsync

    _imu_log_last_fsync = time.monotonic()
    if _imu_log_file is None:
        return
    if _imu_log_fsync_thread is not None and _imu_log_fsync_thread.is_alive():
        return
    _imu_log_fsync_thread = threading.Thread(target=_fsync_quietly, args=(_imu_log_file.fileno(),), daemon=True,
                                             name="imu-log-fsync")
    _imu_log_fsync_thread.start()


def _fsync_quietly(fd: int) -> None:
    """os.fsync() for _request_imu_log_fsync()'s thread. Errors are ignored: close_imu_log() does a last one itself."""
    try:
        os.fsync(fd)
    except OSError:
        pass


def close_imu_log() -> None:
    """Save the IMU log to the SD card and close it. Does nothing if no log is open, so it's safe to call more than
    once. init_sensors() registers it with atexit, so a normal exit (including sys.exit()) always closes the log.
    """
    global _imu_log_file, _imu_log_writer, _imu_log_fsync_thread

    log_file: TextIO | None = _imu_log_file
    _imu_log_file = None
    _imu_log_writer = None
    if log_file is None:
        return

    # Let a background save finish first, so it isn't left running on a closed file
    if _imu_log_fsync_thread is not None:
        _imu_log_fsync_thread.join(timeout=1.0)
        _imu_log_fsync_thread = None

    try:
        log_file.flush()
        os.fsync(log_file.fileno())
    except (OSError, ValueError) as e:
        logging.error(f"Couldn't save the IMU log to disk: {e}")
    finally:
        try:
            log_file.close()
        except (OSError, ValueError):
            pass


def zero_rotary_encoder() -> ErrorCode:
    """Zero the rotary encoder by setting the current position as zero.

    Returns:
        ErrorCode: Normal if successful, ERROR_SENSOR_FAILURE if failed
    """
    global rotary_zero_position
    try:
        rotary_zero_position = read_rotary_encoder()
        return ErrorCode.NORMAL_OPERATION
    except Exception as e:
        logging.error(f"Failed to zero rotary encoder: {e}")
        return ErrorCode.ERROR_SENSOR_FAILURE
  
    
def zero_ToF_sensor() -> ErrorCode:
    """DEPRICATED - Zero the time-of-flight sensor by setting the current position as zero.

    Returns:
        ErrorCode: Normal if successful, ERROR_SENSOR_FAILURE if failed
    """
    global ToF_zero_position
    try:
        ToF_zero_position = read_ToF_sensor()
        return ErrorCode.NORMAL_OPERATION
    except Exception as e:
        logging.error(f"Failed to zero ToF sensor: {e}")
        return ErrorCode.ERROR_SENSOR_FAILURE
    

def read_rotary_encoder() -> float:
    """Read the rotary encoder from the moteus-x1 and return the value in rotations

    Returns:
        float: Rotary position in rotations
    """
    global _motor_controller
    return _motor_controller.get_rotary_position()