# sensing.py
"""
Library of functions for reading and validating sensor readings: the rotary encoder (from the moteus) and the IMU. These functions are non-blocking.
The force sensor (ADC) and time-of-flight sensor are DEPRICATED, in favor of chest detection by motor current sensing (see
_chest_contact_detected()). Their read functions are kept for reference but are not called.
Contact detection only uses the moteus, not the carriage steppers.

All functions that read sensors return a value assuming a successful read. All reading validation functions return an error code indicating whether the readings are valid or not. Therefore, try/except blocks are used when calling the read functions, all of which is done through the read_sensors() function, which is called by the main loop.

Every IMU read in read_sensors() is also written to a CSV (Logs/imu_<timestamp>.csv, opened by init_sensors()) for
review after a run. scripts/plot_imu_log.py plots one.

BEFORE AND DURING ZEROING, THE zero_position VARIABLES MUST EQUAL THE absolute_zero_position VARIABLES
"""
# External imports
import atexit
import csv
import dataclasses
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
# I2C address for the analog-to-digital converter. TODO: Use the I2C_scanner.py script to verify this!
ADC_ADDR = 0x48   # A0 variant: device code 1001 + address bits 000
ADC_VDD: float = 5.0  # 5V reference voltage for the ADC, used to convert the raw ADC reading to a voltage value
ADC_BITS: int = 10 

# Battery voltage threshold for low battery detection. TODO: Calibrate this value based on actual battery performance.
BATTERY_THRESHOLD_V: float = 21.6  # 6S LiPo battery, 3.6V per cell minimum, 4.2V per cell maximum. 6S = 21.6V minimum, 25.2V maximum.

# DEPRICATED - NO MORE FORCE SENSOR OR ToF
# ZEROING_FORCE_THRESHOLD_N: float = 50.0  # Newtons, threshold for detecting contact with the patient during zeroing
# COMPRESSION_FORCE_THRESHOLD_N: float = 500.0  # Newtons
# POSITION_DISAGREE_THRESHOLD_MM: int = 2 # Millimeters

# Chest contact detection by motor current, during the zeroing descent (see _chest_contact_detected()). Same method as
# demo/current_zeroing/current_zeroing.py. Only uses the moteus, so it doesn't depend on the carriage steppers. TODO: Tune
ZEROING_SETTLE_SEC: float = 0.5  # seconds after the descent starts before the current is trusted (acceleration transient)
ZEROING_BASELINE_SEC: float = 0.5  # seconds of free-running current averaged into the baseline, after ZEROING_SETTLE_SEC
# Amps above the baseline |q current| that counts as contact. Must stay below the current that
# actuation.ZEROING_DESCENT_MAX_FORCE_N allows, since the current saturates there
# (demo/current_zeroing/current_zeroing.py uses 1.0 A)
ZEROING_CURRENT_THRESHOLD_A: float = 0.5
ZEROING_SPIKE_SAMPLES: int = 3  # motor samples in a row above the threshold before it counts, rejects single-sample noise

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

# Chest contact detection state, see init_contact_detection() and _chest_contact_detected()
_contact_detection_active: bool = False  # True from init_contact_detection() until reset_contact_detection()
_contact_detected: bool = False  # Latched once contact is seen, so zero_position()'s repeat read still sees it
_descent_start_time: float = 0.0  # time.monotonic() when the descent started
_last_sample_time: float = 0.0  # MotorState.timestamp of the last motor sample processed, so each is only used once
_baseline_sum_a: float = 0.0
_baseline_count: int = 0
_spike_count: int = 0  # consecutive samples above the threshold

# Define setpoint struct
# Not including position setpoints because those are validated against e/o
@dataclasses.dataclass()
class SensorLimits:
    accel: tuple[float, float, float]  # IMU accelerometer readings in m/s^2 (x, y, z)

# Define setpoints for zeroing and compressions
zeroing_limits = SensorLimits(
    accel = (0.0, 0.0, 9.81)  # TODO: Determine method to set this based on IMU orientation. Assuming the IMU is oriented such that gravity is along the z-axis
)

compression_limits = SensorLimits(
    accel = (0.0, 0.0, 9.81) # TODO: Determine method to set this based on IMU orientation. Assuming the IMU is oriented such that gravity is along the z-axis
)

# IMU kneel check. While False, the check still runs on every read_sensors() call and its verdict goes to the IMU log,
# but a failure doesn't stop compressions. Off while collecting data to choose real limits from: the placeholder limits
# above trip on any real reading, since accelerometer noise keeps x and y from ever reading exactly 0.
# With it off, only run on the bench or a manikin, with someone on the Pause button. TODO: Turn on once the limits are set
KNEEL_CHECK_ENABLED: bool = False

# IMU log: every IMU read in read_sensors() becomes one row of a CSV, see init_sensors(imu_log_path) and _log_imu_row()
# Accelerometer report period. Faster than the main loop's 50 ms tick, so each read gets a fresh sample. At the library's
# 50 ms default the sensor and the loop run at the same rate and drift against each other, repeating or skipping samples
IMU_REPORT_INTERVAL_US: int = 20_000
IMU_LOG_FSYNC_SEC: float = 5.0  # seconds between saves to the SD card, bounds what a power cut can lose
IMU_LOG_COLUMNS: list[str] = [
    "t_mono",          # time.monotonic() of the read, same clock as MotorState.timestamp
    "t_unix",          # time.time() of the read, same clock as the moteus_raw_*.log stamps
    "mode",            # ControlMode read_sensors() was called with
    "kneel_check",     # "pass" or "fail": the kneel check's own verdict, whatever read_sensors() went on to return
    "kneel_enforced",  # 1 if a failure stops compressions (KNEEL_CHECK_ENABLED), 0 if it's only logged
    "ax", "ay", "az",  # accelerometer, m/s^2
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
    global rotary_zero_position, ToF_zero_position
    global _motor_controller, _pi
    
    logging.debug("Initializing sensors...")
    
    # Pull the shared moteus controller instance from actuation.py
    _motor_controller = motor_controller
    _pi = pi

    # board.SCL and board.SDA refer to the Pi's default I2C pins (GPIO 3 and 2).
    # Both sensors share this same I2C bus.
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
    
    # TODO: Zero the IMU?

    _kneel_check_failing = False
    if not KNEEL_CHECK_ENABLED:
        logging.warning("IMU kneel check is OFF (log only): a kneel failure won't stop compressions. "
                        "Set KNEEL_CHECK_ENABLED in sensing.py to turn it on")

    # The IMU log is for review after a run, so it failing to open doesn't stop the machine
    if imu_log_path is not None:
        _open_imu_log(imu_log_path)

    logging.info("Sensors initialized")
    return ErrorCode.NORMAL_OPERATION


def read_sensors(control_mode: ControlMode) -> ErrorCode:
    """Read and validate sensor readings for control mode-appropriate setpoints

    Returns:
        ErrorCode: Normal if readings are valid, otherwise ERROR_SENSOR_FAILURE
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
        
    # TODO: Decide whether to store most recent sensor readings in a global variable for use by other functions, or just poll the sensors when needed. For now, just read and validate the sensors.
    # The rotary reading isn't validated against anything since the ToF was removed, but reading it still catches a lost moteus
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
    
    # Defensive programming: default to error, but if all readings are valid return normal operation
    validation_error: ErrorCode = ErrorCode.ERROR_SENSOR_FAILURE

    # Check readings against limits for the current control mode
    check_result: ErrorCode = check_sensor_error(sensor_limits, current_accel)
    kneel_check_failed: bool = check_result == ErrorCode.ERROR_IMU_KNEEL_FAILURE

    # Log the read with the kneel check's own verdict, before chest contact below can change what's returned
    _log_imu_row(control_mode, current_accel, kneel_check_failed, rotary_position)
    _report_kneel_check(kneel_check_failed, current_accel, sensor_limits)

    if(check_result == ErrorCode.NORMAL_OPERATION):
        validation_error = ErrorCode.NORMAL_OPERATION
    elif(kneel_check_failed):
        # Pass through IMU kneel failure error code, unless the check is only logging (KNEEL_CHECK_ENABLED)
        validation_error = ErrorCode.ERROR_IMU_KNEEL_FAILURE if KNEEL_CHECK_ENABLED else ErrorCode.NORMAL_OPERATION

    # Zeroing Case: Check for successful zeroing (chest contact)
    if (control_mode == ControlMode.ZEROING and
        _chest_contact_detected()
    ):
        logging.info("Zeroing complete: chest contact detected")
        return ErrorCode.ZEROING_FINISHED

    return validation_error

def zero_position() -> ErrorCode:
    """Set the zeroed position for the rotary encoder. This should be called after zeroing is complete, and the plunger is at the zeroed position.

    Returns:
        ErrorCode: Error code describing the success or failure of the operation. Normal if successful, ERROR_SENSOR_FAILURE if failed.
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
    TODO: Split into startup battery check and continuous monitoring. Higher threshold on startup to prevent mid-operation shutdown, but still check battery voltage during operation.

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
    """Validate the lead screw encoders against the stepper position, and against each other.
    Catches missed steps/stalls (encoders lagging behind the position) and the two lead screws drifting out of sync (racking).

    While steps are playing out, the carriage may be anywhere between its position and its setpoint, so encoders
    are accepted anywhere in that range (plus tolerance).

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

def check_sensor_error(sensor_limits: SensorLimits, accel: tuple[float, float, float]) -> ErrorCode:
    """Determines if any sensor readings are out of intended range.

    Args:
        sensor_limits (SensorLimits): Sensor limits struct for the current operation
        accel (tuple[float, float, float]): Current IMU accelerometer reading in m/s^2 (x, y, z)

    Returns:
        ErrorCode: Normal if readings are valid, ERROR_IMU_KNEEL_FAILURE if IMU error
    """
    # Validation Method ---------------------------------------------------------------
    # If IMU readings exceed sensor limits, kneel failure
    # (The force limit and the ToF/rotary disagreement check went with the DEPRICATED force and ToF sensors)
    # ---------------------------------------------------------------------------------

    # Loop over accel tuple to validate each
    for accel_tuple_index in range(3):
        # TODO: Check is abs is correct for all 3 cases
        if abs(accel[accel_tuple_index]) > abs(sensor_limits.accel[accel_tuple_index]):
            # Logged by _report_kneel_check(), which knows whether the check is only logging
            return ErrorCode.ERROR_IMU_KNEEL_FAILURE

    return ErrorCode.NORMAL_OPERATION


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


def _chest_contact_detected() -> bool:
    """Whether the plunger has reached the chest during the zeroing descent. Called by read_sensors() on every ZEROING
    read. Same method as demo/current_zeroing/current_zeroing.py, applied to every motor sample since the last call
    (MoteusThread.get_states_since()), since the main loop polls slower than the moteus replies:
    1. Ignore the current for ZEROING_SETTLE_SEC after the descent starts, while the motor accelerates
    2. Average |q current| for the next ZEROING_BASELINE_SEC: the free-running baseline
    3. Contact once |q current| exceeds the baseline by ZEROING_CURRENT_THRESHOLD_A for ZEROING_SPIKE_SAMPLES samples
       in a row
    Always False before init_contact_detection(). Once True it stays True (latched) until the next
    init_contact_detection() or reset_contact_detection().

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

        # No baseline means no replies during its window, which MoteusThread.get_last_error() reports as a motor
        # failure, so the descent stops there. Nothing to compare against until then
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
    """Turn on the BNO085's accelerometer report, every IMU_REPORT_INTERVAL_US. Older versions of
    adafruit-circuitpython-bno08x (e.g. 1.2.0) have no report_interval argument. Those fall back to the library's 50 ms
    default with a warning, instead of failing init.
    """
    global _bno
    try:
        _bno.enable_feature(adafruit_bno08x.BNO_REPORT_ACCELEROMETER, report_interval=IMU_REPORT_INTERVAL_US)
    except TypeError:
        logging.warning("This adafruit-circuitpython-bno08x has no report_interval, so the IMU reports every 50 ms and "
                        "some IMU log rows will repeat a sample. Upgrade the library to fix it")
        _bno.enable_feature(adafruit_bno08x.BNO_REPORT_ACCELEROMETER)


def _report_kneel_check(failed: bool, accel: tuple[float, float, float], sensor_limits: SensorLimits) -> None:
    """Log the kneel check's verdict. With the check on (KNEEL_CHECK_ENABLED), every failure is logged, since each one
    stops compressions. While it's only logging, only the changes are, so a stretch of failing reads (every read, with
    the placeholder limits) doesn't flood the log at the main loop's rate. The IMU log has every read. A new failure
    also saves the IMU log to the SD card.
    """
    global _kneel_check_failing
    reading: str = f"accel ({accel[0]:.3f}, {accel[1]:.3f}, {accel[2]:.3f}) m/s^2, limits {sensor_limits.accel}"
    if failed and KNEEL_CHECK_ENABLED:
        logging.error(f"IMU kneel check failed: {reading}")
    elif failed and not _kneel_check_failing:
        logging.warning(f"IMU kneel check failing (log only, compressions continue): {reading}")
    elif not failed and _kneel_check_failing:
        logging.info(f"IMU kneel check passing again: {reading}")

    if failed and not _kneel_check_failing:
        _request_imu_log_fsync()
    _kneel_check_failing = failed


# --- IMU log ---------------------------------------------------------------------------------------------------------

def _open_imu_log(path: Path) -> None:
    """Start a new IMU log at path and write the header row, closing any log already open (a repeat init_sensors()).
    The file is line buffered, so every row reaches the OS as it's written and a crash of this program loses nothing.
    A power cut can still lose what the OS hasn't saved to the SD card yet, see _request_imu_log_fsync(). If the file
    can't be opened, that's logged and the machine runs without the log.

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


def _log_imu_row(control_mode: ControlMode, accel: tuple[float, float, float], kneel_check_failed: bool,
                 rotary_position: float) -> None:
    """Write one IMU read to the IMU log as a row of IMU_LOG_COLUMNS, if a log is open. Never raises: if the write
    fails, that's logged and IMU logging stops for the rest of the run, but the machine carries on. Saves the log to the
    SD card when the mode changes, and every IMU_LOG_FSYNC_SEC.

    Args:
        control_mode (ControlMode): Mode read_sensors() was called with
        accel (tuple[float, float, float]): IMU accelerometer reading in m/s^2 (x, y, z)
        kneel_check_failed (bool): The kneel check's verdict for this reading
        rotary_position (float): Motor rotary position in rotations, from the same read_sensors() call
    """
    global _imu_log_last_mode

    if _imu_log_writer is None:
        return

    try:
        motor_pos_m: float = (rotary_position - rotary_absolute_zero_position) / BLDC_ROTATIONS_PER_M
        _imu_log_writer.writerow([
            f"{time.monotonic():.4f}",
            f"{time.time():.4f}",
            control_mode.name,
            "fail" if kneel_check_failed else "pass",
            int(KNEEL_CHECK_ENABLED),
            f"{accel[0]:.4f}", f"{accel[1]:.4f}", f"{accel[2]:.4f}",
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
    """Save the IMU log to the SD card (os.fsync) in a background thread. Without it, Linux can hold up to about 30 s of
    writes in memory, all lost in a power cut. An fsync can take tens of ms on an SD card, which would stretch the main
    loop's 50 ms tick, so it never runs on the main thread. Skipped if the last one is still running; the next one
    covers what it missed.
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