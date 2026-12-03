# sensing.py
"""
Reads and validates the sensors: the rotary encoder (from the moteus) and the IMU. Non-blocking.
The force sensor (ADC) and time-of-flight sensor are DEPRICATED in favor of chest detection by motor current (see
_chest_contact_detected()). Their read functions are kept for reference but not called.

Read functions raise on failure and validation functions return an ErrorCode, so read_sensors() wraps the reads in
try/except.

Every IMU read in read_sensors() is written to a CSV (Logs/imu_<timestamp>.csv) for review, see scripts/plot_imu_log.py.

The kneel check is a tilt check. Readings are turned into the frame's own axes with the IMU mount calibration
(imu_mount.json), and the frame's tilt since it was placed on the patient is compared with limits per control mode, see
_update_tilt() and check_sensor_error().

The shove check looks for the frame being pushed along the floor: a quick acceleration along device_x (along the body)
or device_z (across it), with gravity and any slow lean taken out, compared with limits per control mode, see
_shove_mps2() and shove_detected(). With SHOVE_CHECK_ENABLED, a shove is handled like a kneel failure.

BEFORE AND DURING ZEROING, THE zero_position VARIABLES MUST EQUAL THE absolute_zero_position VARIABLES
"""
# External imports
import atexit
import collections
import csv
import dataclasses
import json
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
imu_zero_vector: tuple[float, float, float] = (1.0, 0.0, 0.0)  # Unit vector of IMU reading at rest, direction of gravity

# Chest contact detection state, see init_contact_detection() and _chest_contact_detected()
_contact_detection_active: bool = False  # True from init_contact_detection() until reset_contact_detection()
_contact_detected: bool = False  # Latched once contact is seen, so zero_position()'s repeat read still sees it
_descent_start_time: float = 0.0  # time.monotonic() when the descent started
_last_sample_time: float = 0.0  # MotorState.timestamp of the last motor sample processed, so each is only used once
_baseline_sum_a: float = 0.0
_baseline_count: int = 0
_spike_count: int = 0  # consecutive samples above the threshold

# IMU check limits, per control mode. Both directions alike, since the frame works either way round
# Kneel check: how far the frame may tip since the tilt baseline (taken once it's placed on the patient, see
# reset_tilt_baseline()), in degrees. Shove check: how hard the frame may be pushed along the floor, in m/s^2
@dataclasses.dataclass()
class SensorLimits:
    tilt_x_deg: float  # most |tilt| along device_x, toward either end of the frame
    tilt_z_deg: float  # most |tilt| along device_z, toward either side
    shove_x_mps2: float = math.inf  # most |shove| along device_x (along the body). inf turns the shove check off
    shove_z_mps2: float = math.inf  # most |shove| along device_z (across the body)

# Checked on the bench with scripts/movement_check.py (2026-12-03), which doesn't run compressions. TODO: Check them
# against compressions on a manikin, the tilt_x_deg/tilt_z_deg and shove_x_mps2/shove_z_mps2 columns of the IMU log
# (scripts/plot_imu_log.py summarizes them per mode)
zeroing_limits = SensorLimits(tilt_x_deg=5.0, tilt_z_deg=5.0, shove_x_mps2=1.5, shove_z_mps2=1.5)
compression_limits = SensorLimits(tilt_x_deg=5.0, tilt_z_deg=5.0, shove_x_mps2=1.5, shove_z_mps2=1.5)

# While False, the kneel check still runs and goes to the IMU log, but a failure doesn't stop compressions. Off while
# collecting data to set real limits (the current ones are placeholders), so only run on the bench or a manikin
# with someone on the Pause button. TODO: Turn on once the limits are set
KNEEL_CHECK_ENABLED: bool = True

# Accelerometer report period. Must be shorter than the main loop's tick so each read gets a fresh sample; at the same
# rate, the two drift against each other and reads repeat or skip samples
IMU_REPORT_INTERVAL_US: int = 15_000

# IMU zeroing in init_sensors(), with the device at rest: the averaged reading must be gravity, and its direction is
# recorded as imu_zero_vector. The device axes for IMU math come from the mount calibration instead, see IMU_MOUNT_FILE
GRAVITY_MPS2: float = 9.81
IMU_ZERO_TOLERANCE: float = 0.05  # fraction of GRAVITY_MPS2 the at-rest magnitude may be off by
IMU_ZERO_SAMPLES: int = 10  # reads averaged, one per IMU_REPORT_INTERVAL_US, to smooth out sensor noise

# Device axes from the IMU mount calibration (scripts/imu_mount_calibrate.py), unit vectors in IMU axes, right-handed:
# device_x along the body toward end A of the frame, device_y up, device_z across the body to the right when facing
# end A. Readings are turned into device axes with them
IMU_MOUNT_FILE: Path = Path(__file__).resolve().parent.parent / "imu_mount.json"
# The file's "axes_version". Files without it are from before the axes were renamed (device_y across and left, device_z
# up), which would load as valid axes with the wrong meanings, so they're refused
IMU_MOUNT_AXES_VERSION: int = 2
IMU_MOUNT_TOLERANCE: float = 0.02  # most the axes may be off unit length, or off perpendicular (as a dot product)

# Tilt: the gravity direction averaged over the last TILT_AVERAGE_SEC of reads, compared with the baseline averaged over
# the first TILT_BASELINE_SEC of reads after reset_tilt_baseline()
TILT_BASELINE_SEC: float = 1.0
# Two compressions at actuation.COMPRESSIONS_PER_MIN (110 a minute). A whole number of compressions, so their shaking
# cancels out of the average. Keep it in step if the rate changes (sensing can't import actuation, which imports it)
TILT_AVERAGE_SEC: float = 2 * 60.0 / 110.0
# The averages run on their own clock, where a wait between reads (COMPRESSION_PREP, a pause) counts as at most this
# long. So they carry on from the last reads, instead of starting over from the first few shaken ones
TILT_MAX_STEP_SEC: float = 0.25

# Shove: the reading averaged over the last SHOVE_AVERAGE_SEC, minus the tilt average over TILT_AVERAGE_SEC (gravity plus
# any slow lean), along device_x and device_z. What's left is how hard the frame is accelerating along the floor. A shove
# reads one sign while the frame speeds up and the other as it stops. A slow slide barely accelerates, so this misses
# it; and a quick change of lean looks like a shove for a moment, since an accelerometer can't tell the two apart.
SHOVE_AVERAGE_SEC: float = 0.1  # about 5 reads, smooths out single-read noise but keeps a push of 0.1-0.3 s
# A shove is only over once the check has passed for this long, so a push and the stop after it (the other sign, with a
# pass or two between as it crosses zero) are logged as one shove
SHOVE_MERGE_SEC: float = 0.3

# While False, the shove check still runs and goes to the IMU log, but a shove doesn't stop compressions. When True, a
# shove returns ERROR_IMU_SHOVE, which main.py handles like a kneel failure (KNEEL_FAILURE state: pause, prompt, realign).
# Only run with it off on the bench or a manikin, with someone on the Pause button, like KNEEL_CHECK_ENABLED
SHOVE_CHECK_ENABLED: bool = True

# IMU log: one CSV row per IMU read in read_sensors(), see _log_imu_row()
IMU_LOG_FSYNC_SEC: float = 5.0  # seconds between saves to the SD card, bounds what a power cut can lose
IMU_LOG_COLUMNS: list[str] = [
    "t_mono",          # time.monotonic() of the read, same clock as MotorState.timestamp
    "t_unix",          # time.time() of the read, same clock as the moteus_raw_*.log stamps
    "mode",            # ControlMode read_sensors() was called with
    "kneel_check",     # "pass" or "fail", the kneel check's own verdict, or "wait" while the tilt baseline is taken
    "kneel_enforced",  # 1 if a failure stops compressions (KNEEL_CHECK_ENABLED), 0 if it's only logged
    "shove_check",     # "pass" or "fail" (a shove past the mode's limit), or "wait" while the tilt baseline is taken
    "shove_enforced",  # 1 if a shove stops compressions (SHOVE_CHECK_ENABLED), 0 if it's only logged
    "ax", "ay", "az",  # accelerometer, m/s^2, in IMU axes
    "dev_x", "dev_y", "dev_z",  # the same reading in device axes (see IMU_MOUNT_FILE), m/s^2. dev_y is up
    "tilt_x_deg",      # tilt since the baseline along device_x, positive toward end A. Blank while the baseline is taken
    "tilt_z_deg",      # tilt since the baseline along device_z, positive toward the right of end A. Blank likewise
    "shove_x_mps2",    # shove along device_x, m/s^2, positive while accelerating toward end A. Blank like tilt_x_deg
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
_kneel_check_failing: bool = False  # verdict of the last kneel check, so log-only mode logs only the changes

# Tilt state, see _update_tilt()
_device_axes: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]] = (
    (1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))  # device_x, device_y, device_z, set by _load_imu_mount()
_tilt_window: collections.deque[tuple[float, tuple[float, float, float]]] = collections.deque()  # (time, reading)
_tilt_baseline_start: float | None = None  # tilt clock time of the first baseline read, None before one
_tilt_baseline_sum: list[float] = [0.0, 0.0, 0.0]
_tilt_baseline_count: int = 0
_tilt_baseline_deg: tuple[float, float] | None = None  # baseline angles (x, z), None while the baseline is taken
_tilt_clock: float = 0.0  # seconds, the clock the tilt averages run on, see TILT_MAX_STEP_SEC
_tilt_last_read: float | None = None  # time.monotonic() of the last read added

# Shove check state, see _report_shove_check()
_shove_active: bool = False  # a shove is under way: it passed the limits less than SHOVE_MERGE_SEC ago
_shove_start: float = 0.0  # time.monotonic() of the current shove's first read past the limits
_shove_last_seen: float = 0.0  # time.monotonic() of its latest read past the limits
_shove_peak: list[float] = [0.0, 0.0]  # the current shove's largest reading along (device_x, device_z), signed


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
    global _pi, _vl53, _bno, _i2c
    global _kneel_check_failing
    global rotary_absolute_zero_position, ToF_absolute_zero_position, force_zero_value
    global rotary_zero_position, ToF_zero_position, imu_zero_vector
    global _motor_controller, _pi
    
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
        # Enable the accelerometer report used for kneel detection
        _enable_imu_accelerometer()
    except Exception as e:
        logging.error(f"BNO085 initialization failed: {e}")
        return ErrorCode.ERROR_INIT_FAILURE

    # Device axes, without which there's no tilt and so no kneel check
    error: ErrorCode = _load_imu_mount()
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
    
    # Zero the IMU: the device is assumed at rest, so the only acceleration is gravity. Its direction becomes 'down'
    # for IMU math, so the board doesn't have to be mounted with gravity along a particular axis
    try:
        accel_sum: list[float] = [0.0, 0.0, 0.0]
        for _ in range(IMU_ZERO_SAMPLES):
            time.sleep(IMU_REPORT_INTERVAL_US / 1e6)  # a fresh report each read, and the first one time to arrive
            sample: tuple[float, float, float] | None = read_IMU()
            if sample is None:
                logging.error("IMU zeroing failed: IMU read returned None")
                return ErrorCode.ERROR_INIT_FAILURE
            accel_sum = [total + value for total, value in zip(accel_sum, sample)]
    except Exception as e:
        logging.error(f"IMU zeroing failed: {e}")
        return ErrorCode.ERROR_INIT_FAILURE

    accel_at_rest: list[float] = [total / IMU_ZERO_SAMPLES for total in accel_sum]
    magnitude: float = math.sqrt(sum(value * value for value in accel_at_rest))
    if not abs(magnitude - GRAVITY_MPS2) <= IMU_ZERO_TOLERANCE * GRAVITY_MPS2:  # written so NaN fails too
        logging.error(f"IMU zeroing failed: at-rest acceleration magnitude {magnitude:.3f} m/s^2 is not within "
                      f"{IMU_ZERO_TOLERANCE:.0%} of {GRAVITY_MPS2} m/s^2. Is the device still?")
        return ErrorCode.ERROR_INIT_FAILURE
    imu_zero_vector = (accel_at_rest[0] / magnitude, accel_at_rest[1] / magnitude, accel_at_rest[2] / magnitude)
    logging.info(f"IMU zeroed: gravity {magnitude:.3f} m/s^2 along "
                 f"({imu_zero_vector[0]:.3f}, {imu_zero_vector[1]:.3f}, {imu_zero_vector[2]:.3f})")

    _kneel_check_failing = False
    reset_tilt_baseline()
    if not KNEEL_CHECK_ENABLED:
        logging.warning("IMU kneel check is OFF (log only): a kneel failure won't stop compressions. "
                        "Set KNEEL_CHECK_ENABLED in sensing.py to turn it on")
    if not SHOVE_CHECK_ENABLED:
        logging.warning("IMU shove check is OFF (log only): a shove won't stop compressions. "
                        "Set SHOVE_CHECK_ENABLED in sensing.py to turn it on")

    # The IMU log is for review after a run, so it failing to open doesn't stop the machine
    if imu_log_path is not None:
        _open_imu_log(imu_log_path)

    logging.info("Sensors initialized")
    return ErrorCode.NORMAL_OPERATION


def read_sensors(control_mode: ControlMode) -> ErrorCode:
    """Read and validate sensor readings for control mode-appropriate setpoints

    Returns:
        ErrorCode: Normal if readings are valid. ERROR_IMU_KNEEL_FAILURE on a kneel failure, or ERROR_IMU_SHOVE on a
        shove, unless that check is only logging (KNEEL_CHECK_ENABLED, SHOVE_CHECK_ENABLED). ZEROING_FINISHED on chest
        contact while zeroing, whatever else was found. ERROR_SENSOR_FAILURE if a read fails or the mode is invalid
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
        current_accel: tuple[float, float, float] | None = read_IMU()
        if current_accel is None:
            logging.error("IMU read returned None")
            return ErrorCode.ERROR_SENSOR_FAILURE
    except Exception as e:
        logging.error(f"IMU read failed: {e}")
        return ErrorCode.ERROR_SENSOR_FAILURE
    
    # Default to error, only cleared by valid readings
    validation_error: ErrorCode = ErrorCode.ERROR_SENSOR_FAILURE

    # Check the tilt against the limits for the current control mode
    tilt: tuple[float, float] | None = _update_tilt(current_accel, time.monotonic())
    check_result: ErrorCode = check_sensor_error(sensor_limits, tilt)
    kneel_check_failed: bool = check_result == ErrorCode.ERROR_IMU_KNEEL_FAILURE

    # Check for a shove (see SHOVE_AVERAGE_SEC)
    shove: tuple[float, float] | None = _shove_mps2()
    shove_found: bool = shove_detected(sensor_limits, shove)

    # Log the read with the checks' own verdicts, before chest contact below can change what's returned
    _log_imu_row(control_mode, current_accel, tilt, kneel_check_failed, rotary_position, shove, shove_found)
    _report_kneel_check(kneel_check_failed, tilt, sensor_limits)
    _report_shove_check(shove_found, shove, sensor_limits)

    if(check_result == ErrorCode.NORMAL_OPERATION):
        validation_error = ErrorCode.NORMAL_OPERATION
    elif(kneel_check_failed):
        # Pass through IMU kneel failure error code, unless the check is only logging (KNEEL_CHECK_ENABLED)
        validation_error = ErrorCode.ERROR_IMU_KNEEL_FAILURE if KNEEL_CHECK_ENABLED else ErrorCode.NORMAL_OPERATION

    # A shove ends up in the same place as a kneel failure, so a kneel failure on the same read is reported instead.
    # Passed on only if the shove check isn't just logging (SHOVE_CHECK_ENABLED)
    if shove_found and SHOVE_CHECK_ENABLED and validation_error == ErrorCode.NORMAL_OPERATION:
        validation_error = ErrorCode.ERROR_IMU_SHOVE

    # Zeroing Case: Check for successful zeroing (chest contact)
    if (control_mode == ControlMode.ZEROING and
        _chest_contact_detected()
    ):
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
    
# -------- PRIVATE FUNCTIONS --------

def check_sensor_error(sensor_limits: SensorLimits, tilt: tuple[float, float] | None) -> ErrorCode:
    """Determines if the frame has tipped too far since the tilt baseline, in either direction along either axis.

    Args:
        sensor_limits (SensorLimits): Tilt limits for the current operation
        tilt (tuple[float, float] | None): Tilt since the baseline in degrees (along device_x, along device_z), from
            _update_tilt(). None while the baseline is taken, which passes

    Returns:
        ErrorCode: ERROR_IMU_KNEEL_FAILURE if either tilt is past its limit, otherwise NORMAL_OPERATION
    """
    if tilt is None:
        return ErrorCode.NORMAL_OPERATION
    # Written so NaN fails too. Logged by _report_kneel_check(), which knows whether the check is only logging
    if not (abs(tilt[0]) <= sensor_limits.tilt_x_deg and abs(tilt[1]) <= sensor_limits.tilt_z_deg):
        return ErrorCode.ERROR_IMU_KNEEL_FAILURE
    return ErrorCode.NORMAL_OPERATION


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
    # Written so NaN counts as a shove too
    return not (abs(shove[0]) <= sensor_limits.shove_x_mps2 and abs(shove[1]) <= sensor_limits.shove_z_mps2)


def init_contact_detection() -> None:
    """Start chest contact detection, at the start of the zeroing descent (actuation.zeroing()). Clears any earlier
    detection, so a repeat zeroing (e.g. after a kneel failure) starts over. Non-blocking.
    """
    global _contact_detection_active, _contact_detected, _descent_start_time, _last_sample_time
    global _baseline_sum_a, _baseline_count, _spike_count

    _contact_detection_active = True
    _contact_detected = False
    _descent_start_time = time.monotonic()
    _last_sample_time = _descent_start_time  # only replies from after the descent started count
    _baseline_sum_a = 0.0
    _baseline_count = 0
    _spike_count = 0
    logging.debug("Chest contact detection started")


def reset_contact_detection() -> None:
    """Stop chest contact detection and forget any detection, e.g. when a new zeroing starts. Until
    init_contact_detection() is called again, _chest_contact_detected() reports no contact. Non-blocking.
    """
    global _contact_detection_active, _contact_detected
    _contact_detection_active = False
    _contact_detected = False


def reset_tilt_baseline() -> None:
    """Take a new tilt baseline from the next TILT_BASELINE_SEC of reads, once the frame is placed on the patient
    (actuation.init_zeroing()). Until then there's no tilt or shove, and both checks pass. Non-blocking.
    """
    global _tilt_baseline_start, _tilt_baseline_sum, _tilt_baseline_count, _tilt_baseline_deg, _shove_active
    _tilt_window.clear()
    _tilt_baseline_start = None
    _tilt_baseline_sum = [0.0, 0.0, 0.0]
    _tilt_baseline_count = 0
    _tilt_baseline_deg = None
    _shove_active = False


def _chest_contact_detected() -> bool:
    """Whether the plunger has reached the chest during the zeroing descent. Called by read_sensors() on every ZEROING
    read, and checks every motor sample since the last call:
    1. Ignore the current for ZEROING_SETTLE_SEC after the descent starts, while the motor accelerates
    2. Average |q current| for the next ZEROING_BASELINE_SEC: the free-running baseline
    3. Contact once |q current| exceeds the baseline by ZEROING_CURRENT_THRESHOLD_A for ZEROING_SPIKE_SAMPLES samples
       in a row
    False before init_contact_detection(), and latched True until the next init_contact_detection() or
    reset_contact_detection().

    Returns:
        bool: True once chest contact is detected, False otherwise
    """
    global _contact_detected, _last_sample_time, _baseline_sum_a, _baseline_count, _spike_count

    if _contact_detected:
        return True
    if not _contact_detection_active:
        return False

    for state in _motor_controller.get_states_since(_last_sample_time):
        _last_sample_time = state.timestamp
        sample_time_s: float = state.timestamp - _descent_start_time
        current_a: float = abs(state.q_current)  # sign depends on motor direction, only the magnitude matters

        # Acceleration transient, current isn't meaningful yet
        if sample_time_s < ZEROING_SETTLE_SEC:
            continue

        # Average the free-running current into the baseline
        if sample_time_s < ZEROING_SETTLE_SEC + ZEROING_BASELINE_SEC:
            _baseline_sum_a += current_a
            _baseline_count += 1
            continue

        # No baseline means no replies during its window, which stops the descent as a motor failure anyway
        if _baseline_count == 0:
            continue

        baseline_a: float = _baseline_sum_a / _baseline_count
        if current_a - baseline_a > ZEROING_CURRENT_THRESHOLD_A:
            _spike_count += 1
        else:
            _spike_count = 0

        if _spike_count >= ZEROING_SPIKE_SAMPLES:
            logging.info(f"Chest contact: {current_a:.2f} A vs baseline {baseline_a:.2f} A, "
                         f"{sample_time_s:.2f} s into the descent")
            _contact_detected = True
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


def read_IMU() -> tuple[float, float, float] | None:
    """Read the IMU and return the values

    Returns:
        tuple [float, float, float]: IMU accelerometer readings in m/s^2 (x, y, z) or None
    """
    global _bno
    accel_reading: tuple[float, float, float] | None = _bno.acceleration
    return accel_reading


def _enable_imu_accelerometer() -> None:
    """Turn on the BNO085's accelerometer report, every IMU_REPORT_INTERVAL_US. Library versions without
    report_interval (e.g. 1.2.0) fall back to the 50 ms default with a warning instead of failing init.
    """
    global _bno
    try:
        _bno.enable_feature(adafruit_bno08x.BNO_REPORT_ACCELEROMETER, report_interval=IMU_REPORT_INTERVAL_US)
    except TypeError:
        logging.warning("This adafruit-circuitpython-bno08x has no report_interval, so the IMU reports every 50 ms and "
                        "some IMU log rows will repeat a sample. Upgrade the library to fix it")
        _bno.enable_feature(adafruit_bno08x.BNO_REPORT_ACCELEROMETER)


def _report_kneel_check(failed: bool, tilt: tuple[float, float] | None, sensor_limits: SensorLimits) -> None:
    """Log the kneel check's verdict: every failure when KNEEL_CHECK_ENABLED, otherwise only changes, so failing reads
    don't flood the log (the IMU log has every read). A new failure also saves the IMU log to the SD card.
    """
    global _kneel_check_failing
    reading: str = ("no tilt yet, the baseline is being taken" if tilt is None else
                    f"tilt {tilt[0]:+.1f} deg along device_x (limit {sensor_limits.tilt_x_deg:g}), "
                    f"{tilt[1]:+.1f} deg along device_z (limit {sensor_limits.tilt_z_deg:g})")
    if failed and KNEEL_CHECK_ENABLED:
        logging.error(f"IMU kneel check failed: {reading}")
    elif failed and not _kneel_check_failing:
        logging.warning(f"IMU kneel check failing (log only, compressions continue): {reading}")
    elif not failed and _kneel_check_failing:
        logging.info(f"IMU kneel check passing again: {reading}")

    if failed and not _kneel_check_failing:
        _request_imu_log_fsync()
    _kneel_check_failing = failed


def _report_shove_check(detected: bool, shove: tuple[float, float] | None, sensor_limits: SensorLimits) -> None:
    """Log each shove: once when it starts, and once it's over (SHOVE_MERGE_SEC of passing reads) with how long it was
    past the limits and its peak, for setting the limits. A new shove also saves the IMU log to the SD card.
    """
    global _shove_active, _shove_start, _shove_last_seen
    now: float = time.monotonic()
    if detected and shove is not None:
        if not _shove_active:
            _shove_active = True
            _shove_start = now
            _shove_peak[:] = [0.0, 0.0]
            reading: str = (f"{shove[0]:+.2f} m/s^2 along device_x (limit {sensor_limits.shove_x_mps2:g}), "
                            f"{shove[1]:+.2f} along device_z (limit {sensor_limits.shove_z_mps2:g})")
            if SHOVE_CHECK_ENABLED:
                logging.error(f"IMU shove detected: {reading}")
            else:
                logging.warning(f"IMU shove detected (log only, compressions continue): {reading}")
            _request_imu_log_fsync()
        _shove_last_seen = now
        for axis in range(2):
            if not abs(shove[axis]) <= abs(_shove_peak[axis]):  # written so NaN is kept as the peak
                _shove_peak[axis] = shove[axis]
    elif _shove_active and now - _shove_last_seen >= SHOVE_MERGE_SEC:
        _shove_active = False
        logging.info(f"IMU shove over: past the limits for {_shove_last_seen - _shove_start:.2f} s, peak "
                     f"{_shove_peak[0]:+.2f} m/s^2 along device_x, {_shove_peak[1]:+.2f} along device_z")


# --- Tilt ------------------------------------------------------------------------------------------------------------

def _dot(a: tuple[float, ...], b: tuple[float, ...]) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def _cross(a: tuple[float, ...], b: tuple[float, ...]) -> tuple[float, float, float]:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _load_imu_mount() -> ErrorCode:
    """Load the device axes from IMU_MOUNT_FILE, written by scripts/imu_mount_calibrate.py.

    Returns:
        ErrorCode: NORMAL_OPERATION if loaded, ERROR_INIT_FAILURE if the file is missing or unreadable, or its axes
        aren't unit length, perpendicular and right-handed (to within IMU_MOUNT_TOLERANCE)
    """
    global _device_axes
    try:
        data: dict = json.loads(IMU_MOUNT_FILE.read_text())
        axes = tuple(tuple(float(value) for value in data[name]) for name in ("device_x", "device_y", "device_z"))
        if any(len(axis) != 3 for axis in axes):
            raise ValueError("each axis needs 3 values")
    except (OSError, ValueError, KeyError, TypeError) as e:
        logging.error(f"Couldn't load the IMU mount calibration from {IMU_MOUNT_FILE}: {e!r}. "
                      "Run scripts/imu_mount_calibrate.py")
        return ErrorCode.ERROR_INIT_FAILURE
    if data.get("axes_version") != IMU_MOUNT_AXES_VERSION:
        logging.error(f"The IMU mount calibration in {IMU_MOUNT_FILE} uses the old axis names (device_y across, device_z "
                      "up). Run scripts/imu_mount_calibrate.py again")
        return ErrorCode.ERROR_INIT_FAILURE

    device_x, device_y, device_z = axes
    # Written so NaN fails too
    unit_length: bool = all(abs(math.sqrt(_dot(axis, axis)) - 1.0) <= IMU_MOUNT_TOLERANCE for axis in axes)
    perpendicular: bool = all(abs(_dot(a, b)) <= IMU_MOUNT_TOLERANCE
                              for a, b in ((device_x, device_y), (device_y, device_z), (device_z, device_x)))
    right_handed: bool = _dot(_cross(device_x, device_y), device_z) >= 1.0 - IMU_MOUNT_TOLERANCE
    if not (unit_length and perpendicular and right_handed):
        logging.error(f"The IMU mount calibration in {IMU_MOUNT_FILE} isn't a set of unit length, perpendicular, "
                      "right-handed axes. Run scripts/imu_mount_calibrate.py again")
        return ErrorCode.ERROR_INIT_FAILURE

    _device_axes = (device_x, device_y, device_z)
    logging.info(f"IMU mount calibration loaded from {IMU_MOUNT_FILE.name}")
    return ErrorCode.NORMAL_OPERATION


def _to_device_axes(accel: tuple[float, float, float]) -> tuple[float, float, float]:
    """An IMU reading in device axes (device_x, device_y, device_z), see IMU_MOUNT_FILE."""
    return (_dot(_device_axes[0], accel), _dot(_device_axes[1], accel), _dot(_device_axes[2], accel))


def _tilt_angles_deg(reading: tuple[float, ...]) -> tuple[float, float]:
    """Which way the frame leans, from an at-rest reading in device axes: (toward end A, toward device_z, the right when
    facing end A), in degrees. device_y is up. Leaning the top one way shifts the measured up the other way, hence the
    minus signs."""
    return math.degrees(math.atan2(-reading[0], reading[1])), math.degrees(math.atan2(-reading[2], reading[1]))


def _update_tilt(accel: tuple[float, float, float], now: float) -> tuple[float, float] | None:
    """Add a read to the tilt averages and return the tilt since the baseline.

    Args:
        accel (tuple[float, float, float]): IMU accelerometer reading in m/s^2, in IMU axes
        now (float): time.monotonic() of the read

    Returns:
        tuple[float, float] | None: Tilt since the baseline in degrees, (along device_x, along device_z), positive when
        the top leans toward end A, toward device_z. Averaged over the last TILT_AVERAGE_SEC of reads, on the tilt
        clock (see TILT_MAX_STEP_SEC). None until the first TILT_BASELINE_SEC of reads after reset_tilt_baseline()
        have been averaged into the baseline
    """
    global _tilt_baseline_start, _tilt_baseline_count, _tilt_baseline_deg, _tilt_clock, _tilt_last_read

    # A long wait between reads only moves the tilt clock TILT_MAX_STEP_SEC
    if _tilt_last_read is not None:
        _tilt_clock += max(0.0, min(now - _tilt_last_read, TILT_MAX_STEP_SEC))
    _tilt_last_read = now
    clock: float = _tilt_clock

    reading: tuple[float, float, float] = _to_device_axes(accel)
    _tilt_window.append((clock, reading))
    if TILT_AVERAGE_SEC <= 0.0:
        while len(_tilt_window) > 1:
            _tilt_window.popleft()
    while _tilt_window[0][0] < clock - TILT_AVERAGE_SEC:
        _tilt_window.popleft()

    if _tilt_baseline_deg is None:
        if _tilt_baseline_start is None:
            _tilt_baseline_start = clock
        for axis in range(3):
            _tilt_baseline_sum[axis] += reading[axis]
        _tilt_baseline_count += 1
        if clock - _tilt_baseline_start < TILT_BASELINE_SEC:
            return None
        _tilt_baseline_deg = _tilt_angles_deg(tuple(total / _tilt_baseline_count for total in _tilt_baseline_sum))
        logging.info(f"Tilt baseline taken from {_tilt_baseline_count} reads: the frame leans "
                     f"{_tilt_baseline_deg[0]:+.1f} deg toward end A, {_tilt_baseline_deg[1]:+.1f} deg toward device_z")

    average: tuple[float, ...] = tuple(sum(item[1][axis] for item in _tilt_window) / len(_tilt_window)
                                       for axis in range(3))
    angles: tuple[float, float] = _tilt_angles_deg(average)
    return angles[0] - _tilt_baseline_deg[0], angles[1] - _tilt_baseline_deg[1]


# --- Shove -----------------------------------------------------------------------------------------------------------

def _shove_mps2() -> tuple[float, float] | None:
    """How hard the frame is accelerating along the floor, from the reads _update_tilt() keeps. Call it after
    _update_tilt() for the latest read.

    Returns:
        tuple[float, float] | None: Shove in m/s^2, (along device_x, along device_z), positive while accelerating toward
        end A, toward device_z: the average reading over the last SHOVE_AVERAGE_SEC minus the average over the last
        TILT_AVERAGE_SEC (gravity plus any slow lean), on the tilt clock. None while the tilt baseline is taken
    """
    if _tilt_baseline_deg is None or not _tilt_window:
        return None
    latest: float = _tilt_window[-1][0]
    long_sum: list[float] = [0.0, 0.0]
    short_sum: list[float] = [0.0, 0.0]
    short_count: int = 0
    for clock, reading in _tilt_window:  # device_x and device_z, the two along the floor
        long_sum[0] += reading[0]
        long_sum[1] += reading[2]
        if clock >= latest - SHOVE_AVERAGE_SEC:
            short_sum[0] += reading[0]
            short_sum[1] += reading[2]
            short_count += 1
    count: int = len(_tilt_window)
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


def _log_imu_row(control_mode: ControlMode, accel: tuple[float, float, float], tilt: tuple[float, float] | None,
                 kneel_check_failed: bool, rotary_position: float, shove: tuple[float, float] | None = None,
                 shove_found: bool = False) -> None:
    """Write one IMU read to the IMU log as a row of IMU_LOG_COLUMNS, if a log is open. Never raises: if the write
    fails, that's logged and IMU logging stops for the rest of the run, but the machine carries on. Saves the log to the
    SD card when the mode changes, and every IMU_LOG_FSYNC_SEC.

    Args:
        control_mode (ControlMode): Mode read_sensors() was called with
        accel (tuple[float, float, float]): IMU accelerometer reading in m/s^2 (x, y, z)
        tilt (tuple[float, float] | None): Tilt since the baseline from _update_tilt(), None while it's taken
        kneel_check_failed (bool): The kneel check's verdict for this reading
        rotary_position (float): Motor rotary position in rotations, from the same read_sensors() call
        shove (tuple[float, float] | None): Shove from _shove_mps2(), None while the tilt baseline is taken
        shove_found (bool): The shove check's verdict for this reading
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
            "wait" if tilt is None else ("fail" if kneel_check_failed else "pass"),
            int(KNEEL_CHECK_ENABLED),
            "wait" if shove is None else ("fail" if shove_found else "pass"),
            int(SHOVE_CHECK_ENABLED),
            f"{accel[0]:.4f}", f"{accel[1]:.4f}", f"{accel[2]:.4f}",
            f"{device[0]:.4f}", f"{device[1]:.4f}", f"{device[2]:.4f}",
            "" if tilt is None else f"{tilt[0]:.3f}",
            "" if tilt is None else f"{tilt[1]:.3f}",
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