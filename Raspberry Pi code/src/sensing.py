# sensing.py
"""
Library of functions for reading and validating sensor readings: the rotary encoder (from the moteus) and the IMU. These functions are non-blocking.
The force sensor (ADC) and time-of-flight sensor are DEPRICATED, in favor of chest detection by motor current sensing (see
_chest_contact_detected()). Their read functions are kept for reference but are not called.
Contact detection only uses the moteus, not the carriage steppers.

All functions that read sensors return a value assuming a successful read. All reading validation functions return an error code indicating whether the readings are valid or not. Therefore, try/except blocks are used when calling the read functions, all of which is done through the read_sensors() function, which is called by the main loop.

BEFORE AND DURING ZEROING, THE zero_position VARIABLES MUST EQUAL THE absolute_zero_position VARIABLES
"""
# External imports
import dataclasses
import time
import pigpio
import board
import busio
import logging
import adafruit_vl53l0x
import adafruit_bno08x
from adafruit_bno08x.i2c import BNO08X_I2C

# Internal imports
from Enums.error_codes import ErrorCode
from moteus_thread import MoteusThread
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


def init_sensors(motor_controller: MoteusThread, pi: pigpio.pi) -> ErrorCode:
    """Initialize the shared GPIO and sensor hardware used by the system."""
    global _pi, _vl53, _bno, _i2c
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
        _bno.enable_feature(adafruit_bno08x.BNO_REPORT_ACCELEROMETER)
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
        read_rotary_encoder()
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
    if(check_result == ErrorCode.NORMAL_OPERATION):
        validation_error = ErrorCode.NORMAL_OPERATION
    elif(check_result == ErrorCode.ERROR_IMU_KNEEL_FAILURE):
        # Pass through IMU kneel failure error code
        validation_error = ErrorCode.ERROR_IMU_KNEEL_FAILURE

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
            logging.error(
                f"IMU reading out of range: Read {accel[accel_tuple_index]}, Limit {sensor_limits.accel[accel_tuple_index]} for direction {accel_tuple_index}"
            )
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