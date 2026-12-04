# moteus_thread.py
"""MoteusThread: a background thread that commands the moteus-x1 motor controller at a fixed rate, with a non-blocking
API for setting targets and reading state. The moteus library is asyncio-only, so the thread runs its own event loop.
"""
# External imports
import moteus
import asyncio
import collections
import dataclasses
import threading
import math
import time
import logging
import argparse
from datetime import datetime
from pathlib import Path
from typing import Any, Optional

# Internal imports
from Enums.error_codes import ErrorCode
from Enums.control_modes import ControlMode

CONTROLLER_ID: int = 1  # The ID of the moteus-x1 controller on the CAN bus
COMMAND_RATE_HZ: float = 100.0  # well under the ~0.1s watchdog timeout
REPLY_TIMEOUT_S: float = 0.05  # give up on a reply well before the ~0.1s watchdog
STOP_ATTEMPTS: int = 5  # tries at a stop command before carrying on anyway (the command loop then logs errors)
# get_last_error() reports a motor failure once there's been no reply in MODE_POSITION for this long. Covers the normal
# gaps: ~0.2% of commands are lost on the way to the CAN adapter, costing one or two cycles each (~0.13 s for two back
# to back), and a stop takes a cycle or two to get back to position mode
MOTOR_RESPONSE_TOLERANCE_S: float = 0.2
LOST_FRAME_ADAPTER_ERROR: str = "unknown flag"  # in the adapter's reply to a command read joined onto a lost one
# moteus modes (moteus.Mode), as reported in each reply
MODE_FAULT: int = 1  # the moteus has faulted (MotorState.fault says why) and stopped driving the motor
MODE_POSITION: int = 10  # following position commands: the only mode the motor counts as responding in
MODE_POSITION_TIMEOUT: int = 11  # latched when its watchdog sees no command for ~0.1 s, ignores commands until a stop
RETRACT_VELOCITY_MPS: float = 0.08  # meters per second, plunger speed cap along the ball screw during retract/zeroing
# Replies kept for get_states_since(), so a caller polling slower than COMMAND_RATE_HZ (the main loop) still sees every
# sample. 64 replies is 0.64 s at 100 Hz
STATE_HISTORY_LENGTH: int = 64

# Diagnostics: log every raw line to and from the CAN adapter to Logs/moteus_raw_<timestamp>.log, stamped with
# time.time() (the command loop's error messages use the same clock).
# TODO: Turn off once the lost frames are diagnosed, it adds a file write per line on the moteus thread
RAW_TRAFFIC_LOG: bool = True
RAW_TRAFFIC_LOG_DIR: Path = Path(__file__).resolve().parent.parent / "Logs"  # same folder as the main logs

# --- Ball screw constants (PLACEHOLDERS, TODO: replace with real hardware values) ---
BALL_SCREW_LEAD_M: float = 0.0254*0.5  # meters of plunger travel per ball screw revolution
# Signed: the 1:1 gear train reverses rotation. This sign is the only place the BLDC's direction is set; flip it to
# reverse the motor. Plunger travel is always positive down
BLDC_GEAR_RATIO: float = -1.0  # motor revolutions per ball screw revolution
BLDC_ROTATIONS_PER_M: float = BLDC_GEAR_RATIO / BALL_SCREW_LEAD_M  # motor rotations per meter of plunger travel, signed
# Ball screw travel covers compressions plus safety room at either end; the steppers (stepper.py) move the carriage
BALL_SCREW_TOP_CLEARANCE_M: float = 0.01  # meters below the top of travel the plunger holds at while zeroing
BALL_SCREW_TRAVEL_M: float = 0.12  # meters, total usable ball screw travel down from the startup (absolute zero) position

MAX_PLUNGER_FORCE_N: float = 500.0
# Motor torque, in newton meters, per newton of plunger force. Assumes an ideal ball screw (F = 2*pi*T / lead); real
# losses only lower the force, so a torque limit from this is conservative
MOTOR_TORQUE_NM_PER_N: float = BALL_SCREW_LEAD_M / (2 * math.pi * abs(BLDC_GEAR_RATIO))
TORQUE_LIMIT_NM: float = MAX_PLUNGER_FORCE_N * MOTOR_TORQUE_NM_PER_N

# Compression rate, AHA is 100 to 120 per minute. Here, below both actuation.py (the waveform) and sensing.py (the
# shove's averaging), since neither can import the other's
COMPRESSIONS_PER_MIN: float = 110.0

# ZEROING_DESCENT's speed and force cap live in actuation.py and are passed in with each command (actuation imports
# this module, so this one can't import them back)

# --- data structures ---------------------------------------------------

@dataclasses.dataclass(frozen=True)
class MotorTarget:
    """Every value sent to the moteus in a position command, in motor units. The command loop resends the latest target
    every cycle until it's replaced.
    """
    # Defaults are the startup target: no position (NaN) and zero velocity
    position: float = math.nan
    velocity: float = 0.0
    kp_scale: float = 1.0
    kd_scale: float = 1.0
    feedforward_torque: float = 0.0
    velocity_limit: float = 0.0
    maximum_torque: float = TORQUE_LIMIT_NM # Torque command should never exceed MAX_PLUNGER_FORCE_N out of the ball screw
    # Acceleration cap on the way to position, in rotations per second squared. NaN leaves it out of the command, so the
    # controller uses its configured default (servo.default_accel_limit)
    accel_limit: float = math.nan


@dataclasses.dataclass(frozen=True)
class MotorState:
    """Values from one moteus reply, updated every command loop tick that gets one"""
    mode: int            # moteus.Mode, see MODE_*
    fault: int           # moteus fault code, meaningful in MODE_FAULT
    position: float      # rotations
    velocity: float      # rotations per second
    voltage: float       # volts, battery
    q_current: float     # amps, torque-producing (q-axis) phase current. Not battery draw
    stale: bool          # True until the first reply
    timestamp: float     # time.monotonic() of the reply


class MoteusThread:
    """Background thread + event loop that commands a single moteus controller at a fixed rate. Public methods are
    non-blocking and never raise: failures surface as ErrorCodes (set_target(), start(), get_last_error())."""

    def __init__(
        self,
        controller_id: int = CONTROLLER_ID,
        rate_hz: float = COMMAND_RATE_HZ,
    ) -> None:
        self._controller_id: int = controller_id
        self._period_s: float = 1.0 / rate_hz

        self._loop: Optional[asyncio.AbstractEventLoop] = None
        self._controller: Optional[moteus.Controller] = None
        self._thread: threading.Thread = threading.Thread(
            target=self._run_loop, daemon=True
        )
        self._ready: threading.Event = threading.Event()
        self._stop_requested: bool = False
        # Set by request_stop_sequence(), cleared by the command loop when it runs the stop sequence
        self._stop_sequence_requested: bool = False

        self._target: MotorTarget = MotorTarget(position=math.nan, velocity=0.0)
        self._state: MotorState = MotorState(
            mode=0, fault=0, position=0.0, velocity=0.0, voltage=0.0,
            q_current=0.0, stale=True, timestamp=0.0,
        )
        # Recent replies, oldest first, for get_states_since(). Shared with the main thread, so guarded by the lock
        self._state_history: collections.deque[MotorState] = collections.deque(maxlen=STATE_HISTORY_LENGTH)
        self._state_history_lock: threading.Lock = threading.Lock()

        # Latest command cycle's communication/setup error. Not the moteus's own fault register (MotorState.fault)
        self._last_error: ErrorCode = ErrorCode.ERROR_INIT_FAILURE
        # True when _last_error came from a lost frame (no reply in time, or the adapter rejecting the next command
        # joined onto the lost one), the only failures get_last_error() tolerates for MOTOR_RESPONSE_TOLERANCE_S
        self._last_error_from_lost_frame: bool = False
        # time.monotonic() of the latest reply in MODE_POSITION. Also set at the first reply, so the moteus gets
        # MOTOR_RESPONSE_TOLERANCE_S from then to reach position mode
        self._last_following_time: float = 0.0
        self._init_error: ErrorCode = ErrorCode.ERROR_INIT_FAILURE

    # --- lifecycle ---------------------------------------------------

    def start(self, timeout: float = 5.0) -> ErrorCode:
        """Start the background thread and wait up to timeout seconds for it to build the controller.
        Returns NORMAL_OPERATION on success, ERROR_INIT_FAILURE if setup failed or timed out."""
        self._thread.start()
        if not self._ready.wait(timeout=timeout):
            return ErrorCode.ERROR_INIT_FAILURE
        return self._init_error

    def stop(self) -> None:
        self._stop_requested = True

    def _run_loop(self) -> None:
        try:
            loop: asyncio.AbstractEventLoop = asyncio.new_event_loop()
            asyncio.set_event_loop(loop)
            self._loop = loop
            # Q current is ignored by the default query, so request it explicitly
            query_resolution = moteus.QueryResolution()
            query_resolution.q_current = moteus.F32
            controller_kwargs: dict[str, Any] = {}
            if RAW_TRAFFIC_LOG:
                # The transport only takes a debug log when it's built, so build it here (from moteus's own transport
                # options) instead of letting the controller build it on the first command
                try:
                    RAW_TRAFFIC_LOG_DIR.mkdir(parents=True, exist_ok=True)
                    log_path: Path = RAW_TRAFFIC_LOG_DIR / f"moteus_raw_{datetime.now().strftime('%Y-%m-%d_%H-%M-%S')}.log"
                    parser = argparse.ArgumentParser()
                    moteus.make_transport_args(parser) # pyright: ignore[reportAttributeAccessIssue]
                    transport_args = parser.parse_args(["--can-debug", str(log_path)])

                    # The fdcanusb transport starts a reader task when built, so it needs this thread's loop running
                    async def build_transport() -> Any:
                        return moteus.get_singleton_transport(transport_args) # pyright: ignore[reportAttributeAccessIssue]
                    controller_kwargs["transport"] = loop.run_until_complete(build_transport())
                    logging.info(f"Logging raw moteus traffic to {log_path}")
                except Exception as e:
                    # Diagnostics only: carry on without the log
                    logging.warning(f"Raw moteus traffic log not started, continuing without it: {e}")
            self._controller = moteus.Controller(id=self._controller_id, query_resolution=query_resolution, **controller_kwargs)
        except Exception:
            self._init_error = ErrorCode.ERROR_INIT_FAILURE
            self._ready.set()
            return

        self._init_error = ErrorCode.NORMAL_OPERATION  # explicit confirmation of success
        self._ready.set()
        try:
            loop.run_until_complete(self._command_loop())
        finally:
            loop.close()

    async def _command_loop(self) -> None:
        try:
            assert self._controller is not None
        except AssertionError:
            logging.error("Moteus controller not initialized - Command loop assert error")
            self._last_error = ErrorCode.ERROR_INIT_FAILURE
            self._last_error_from_lost_frame = False
            return

        # A previous run leaves the moteus latched in position timeout mode, ignoring commands until a stop: clear it
        await self._stop_sequence(self._controller, "startup")

        while not self._stop_requested:
            cycle_start: float = time.monotonic()
            cycle_wall_time: float = time.time()  # same clock as the raw traffic log

            # Reset (request_stop_sequence()). Cleared first, so a request made during the stop gets its own next cycle
            if self._stop_sequence_requested:
                self._stop_sequence_requested = False
                await self._stop_sequence(self._controller, "reset")

            target: MotorTarget = self._target

            # Target values are passed straight through
            try:
                # The moteus library waits forever for a lost reply, which would freeze this loop; the timeout turns it
                # into a normal failure below
                result: moteus.Result = await asyncio.wait_for(self._controller.set_position( # pyright: ignore[reportAttributeAccessIssue]
                    position=target.position,
                    velocity=target.velocity,
                    kp_scale=target.kp_scale,
                    kd_scale=target.kd_scale,
                    feedforward_torque=target.feedforward_torque,
                    velocity_limit=target.velocity_limit,
                    maximum_torque=target.maximum_torque,
                    # None omits the register, so commands without an accel limit are unchanged on the bus
                    accel_limit=None if math.isnan(target.accel_limit) else target.accel_limit,
                    query=True,
                ), timeout=REPLY_TIMEOUT_S)
                first_reply: bool = self._state.stale
                self._state = MotorState(
                    mode=result.values[moteus.Register.MODE],
                    fault=result.values[moteus.Register.FAULT],
                    position=result.values[moteus.Register.POSITION],
                    velocity=result.values[moteus.Register.VELOCITY],
                    voltage=result.values[moteus.Register.VOLTAGE],
                    q_current=result.values[moteus.Register.Q_CURRENT],
                    stale=False,
                    timestamp=time.monotonic(),
                )
                with self._state_history_lock:
                    self._state_history.append(self._state)
                self._last_error = ErrorCode.NORMAL_OPERATION
                self._last_error_from_lost_frame = False
                if first_reply or self._state.mode == MODE_POSITION:
                    self._last_following_time = self._state.timestamp

                # This thread was held up long enough for the watchdog to trip (e.g. while pygame starts up). Clear it
                # with a stop; the next cycle's command takes over. Only sent when the moteus is already ignoring
                # commands, so it never interrupts followed motion
                if self._state.mode == MODE_POSITION_TIMEOUT:
                    logging.warning(f"Moteus in position timeout mode ({MODE_POSITION_TIMEOUT}), ignoring commands: "
                                    f"sending a stop to clear it (reply at {time.time():.6f}, raw log clock)")
                    await self._stop_sequence(self._controller, "position timeout")
            except asyncio.TimeoutError:
                # Lost reply. The next cycle sends the target again
                self._last_error = ErrorCode.ERROR_MOTOR_FAILURE
                self._last_error_from_lost_frame = True
                logging.log(self._failed_cycle_log_level(),
                            f"Moteus command loop failed: no reply within {REPLY_TIMEOUT_S} s "
                            f"(sent at {cycle_wall_time:.6f}, raw log clock)")
            except Exception as e:
                # Communication failure. Only the adapter rejecting a command joined onto a lost one is a lost frame
                self._last_error = ErrorCode.ERROR_MOTOR_FAILURE
                self._last_error_from_lost_frame = LOST_FRAME_ADAPTER_ERROR in str(e)
                logging.log(self._failed_cycle_log_level(),
                            f"Moteus command loop failed: {e} (sent at {cycle_wall_time:.6f}, raw log clock)")

            elapsed: float = time.monotonic() - cycle_start
            await asyncio.sleep(max(0.0, self._period_s - elapsed))

    def _failed_cycle_log_level(self) -> int:
        """Log level for a failed command cycle: ERROR exactly when get_last_error() would report a motor failure
        (both use _motor_status()), WARNING for a tolerated lost frame. Call after setting _last_error and
        _last_error_from_lost_frame.

        Returns:
            int: logging.WARNING or logging.ERROR
        """
        error, _ = self._motor_status()
        return logging.WARNING if error == ErrorCode.NORMAL_OPERATION else logging.ERROR

    async def _stop_sequence(self, controller: moteus.Controller, reason: str) -> None:
        """Send a stop, clearing any latched fault or position timeout mode. Queried, so a lost frame is retried, up to
        STOP_ATTEMPTS times; if every attempt fails it returns anyway and the command loop logs the errors.

        Args:
            controller (moteus.Controller): The controller to stop
            reason (str): What the stop is for ("startup", "reset" or "position timeout"), for logging
        """
        for attempt in range(1, STOP_ATTEMPTS + 1):
            try:
                await asyncio.wait_for(controller.set_stop(query=True), timeout=REPLY_TIMEOUT_S) # pyright: ignore[reportAttributeAccessIssue]
                logging.info(f"Moteus {reason} stop sent")
                return
            except Exception as e:
                if attempt == STOP_ATTEMPTS:
                    logging.error(f"Moteus {reason} stop attempt {attempt}/{STOP_ATTEMPTS} failed: {str(e) or 'no reply'}")
                else:
                    logging.warning(f"Moteus {reason} stop attempt {attempt}/{STOP_ATTEMPTS} failed: {str(e) or 'no reply'}")

    # --- public, non-blocking API --------------------------------------

    def request_stop_sequence(self) -> None:
        """Put the motor back the way it is after a power cycle: the target goes back to the startup default, and the
        command loop runs the startup stop sequence at the start of its next cycle. The target is reset here, so a
        set_target() made after this call is never overwritten.
        """
        self._target = MotorTarget(position=math.nan, velocity=0.0)
        self._stop_sequence_requested = True

    def set_target(self, control_mode: ControlMode, zero_position: float, abs_zero_position: float,
                   compression_setpoint_m: float = 0,
                   compression_velocity_mps: float = 0.0,
                   compression_speed_limit_mps: float = math.nan,
                   compression_accel_limit_mps2: float = math.nan,
                   descent_velocity_mps: float = math.nan,
                   descent_max_force_n: float = math.nan) -> ErrorCode:
        """Set the target the command loop sends from its next cycle. Setpoints are meters of ball screw travel, converted
        to motor rotations here. A rejected target leaves the previous one in place.

            Args:
                control_mode (ControlMode): What the plunger should be doing
                zero_position (float): Zeroed (chest contact) motor position, in rotations
                abs_zero_position (float): Startup (top of ball screw travel) motor position, in rotations
                compression_setpoint_m (float): Compression depth below zero_position, in meters. COMPRESSIONS: the
                    extreme of the current stroke. COMPRESSIONS_STREAMED_DEPRECATED: the current position along the stroke
                compression_velocity_mps (float): Plunger velocity at compression_setpoint_m, in meters per second,
                    positive down. Only used for COMPRESSIONS_STREAMED_DEPRECATED
                compression_speed_limit_mps (float): Speed cap on the way to the stroke's extreme, in meters per second.
                    Required (positive) for COMPRESSIONS
                compression_accel_limit_mps2 (float): Acceleration cap on the way to the stroke's extreme, in meters per
                    second squared. Required (positive) for COMPRESSIONS
                descent_velocity_mps (float): Plunger speed down the ball screw, in meters per second
                    (actuation.ZEROING_DESCENT_VELOCITY_MPS). Required (positive) for ZEROING_DESCENT
                descent_max_force_n (float): Force cap on the plunger while descending, in newtons
                    (actuation.ZEROING_DESCENT_MAX_FORCE_N). Required for ZEROING_DESCENT: positive, and at most
                    MAX_PLUNGER_FORCE_N

            Returns:
                ErrorCode: ERROR_MOTOR_FAILURE if the control mode is invalid, a required COMPRESSIONS or ZEROING_DESCENT
                    cap is missing or out of range, or the position target is outside the ball screw travel,
                    NORMAL_OPERATION otherwise
        """
        retract_velocity_rps: float = RETRACT_VELOCITY_MPS * abs(BLDC_ROTATIONS_PER_M)  # velocity_limit is a magnitude
        accel_limit: float = math.nan  # NaN leaves accel_limit out of the command, only COMPRESSIONS sets it
        match control_mode:
            # Meters (positive down) times BLDC_ROTATIONS_PER_M gives motor rotations, including the gear train's reversal
            case ControlMode.ZEROING:
                # The steppers lower the carriage; the plunger holds just below the top of its travel
                position: float = abs_zero_position + BALL_SCREW_TOP_CLEARANCE_M * BLDC_ROTATIONS_PER_M # rotations
                velocity: float = 0.0
                kp_scale: float = 1.0
                kd_scale: float = 1.0
                feedforward_torque: float = 0.0
                velocity_limit: float = retract_velocity_rps # rotations per second
                maximum_torque: float = TORQUE_LIMIT_NM
            case ControlMode.ZEROING_DESCENT:
                # Pure velocity control (position NaN), down only, force capped. No position target, so the travel check
                # below doesn't apply: actuation.zeroing() stops the descent at its travel limit. Written so NaN fails
                if not descent_velocity_mps > 0.0:
                    logging.error(f"Zeroing descent needs a positive speed, got {descent_velocity_mps} m/s")
                    return ErrorCode.ERROR_MOTOR_FAILURE
                if not 0.0 < descent_max_force_n <= MAX_PLUNGER_FORCE_N:
                    logging.error(f"Zeroing descent needs a force cap above 0 and at most {MAX_PLUNGER_FORCE_N} N, "
                                  f"got {descent_max_force_n} N")
                    return ErrorCode.ERROR_MOTOR_FAILURE
                position: float = math.nan
                velocity: float = descent_velocity_mps * BLDC_ROTATIONS_PER_M # rotations per second, signed by the gear train
                kp_scale: float = 1.0
                kd_scale: float = 1.0
                feedforward_torque: float = 0.0
                velocity_limit: float = math.nan
                maximum_torque: float = descent_max_force_n * MOTOR_TORQUE_NM_PER_N
            case ControlMode.COMPRESSIONS:
                # Target the stroke's extreme with velocity 0 there; the moteus speeds up, cruises and slows down within
                # the speed and accel caps, so the stroke is smooth between main loop ticks and survives a lost frame.
                # Without both caps it would jump to each extreme as fast as it can, so they're required. Written so
                # NaN fails
                if not (compression_speed_limit_mps > 0.0 and compression_accel_limit_mps2 > 0.0):
                    logging.error(f"Compressions need positive velocity and accel limits, got "
                                  f"{compression_speed_limit_mps} m/s and {compression_accel_limit_mps2} m/s^2")
                    return ErrorCode.ERROR_MOTOR_FAILURE
                position: float = zero_position + compression_setpoint_m * BLDC_ROTATIONS_PER_M # rotations, relative to zeroed position
                velocity: float = 0.0 # stop at the end of the stroke
                kp_scale: float = 1.0
                kd_scale: float = 1.0
                feedforward_torque: float = 0.0
                velocity_limit: float = compression_speed_limit_mps * abs(BLDC_ROTATIONS_PER_M) # rotations per second, a magnitude
                accel_limit = compression_accel_limit_mps2 * abs(BLDC_ROTATIONS_PER_M) # rotations per second squared, a magnitude
                maximum_torque: float = TORQUE_LIMIT_NM # Torque command should never exceed MAX_PLUNGER_FORCE_N out of the ball screw
            case ControlMode.COMPRESSIONS_STREAMED_DEPRECATED:
                # Deprecated: the main loop streams each position along the stroke, with the matching velocity so the
                # moteus keeps moving between commands. No speed or acceleration caps
                position: float = zero_position + compression_setpoint_m * BLDC_ROTATIONS_PER_M # rotations, relative to zeroed position
                velocity: float = compression_velocity_mps * BLDC_ROTATIONS_PER_M # rotations per second, signed like position
                kp_scale: float = 1.0
                kd_scale: float = 1.0
                feedforward_torque: float = 0.0
                velocity_limit: float = math.nan
                maximum_torque: float = TORQUE_LIMIT_NM # Torque command should never exceed MAX_PLUNGER_FORCE_N out of the ball screw
            case ControlMode.HOLD_POSITION:
                position: float = math.nan # TODO: Verify that NaN actually forces the controller to hold position
                velocity: float = 0.0 
                kp_scale: float = 1.0
                kd_scale: float = 1.0
                feedforward_torque: float = 0.0
                velocity_limit: float = math.nan
                maximum_torque: float = TORQUE_LIMIT_NM # TODO: Change to 1.5x min torque to hold plunger against gravity
            case ControlMode.PAUSE_RETRACT:
                position: float = zero_position # rotations, retract to zeroed position
                velocity: float = math.nan
                kp_scale: float = 1.0
                kd_scale: float = 1.0
                feedforward_torque: float = 0.0
                velocity_limit: float = retract_velocity_rps # rotations per second
                maximum_torque: float = TORQUE_LIMIT_NM
            case ControlMode.ABORT_RETRACT:
                position: float = abs_zero_position # rotations, retract to top of ball screw travel
                velocity: float = math.nan
                kp_scale: float = 1.0
                kd_scale: float = 1.0
                feedforward_torque: float = 0.0
                velocity_limit: float = retract_velocity_rps # rotations per second
                maximum_torque: float = TORQUE_LIMIT_NM
            case _:
                logging.error(f"Invalid control mode: {control_mode}")
                return ErrorCode.ERROR_MOTOR_FAILURE

        # Never command the plunger past either end of the ball screw
        if not math.isnan(position):
            travel_m: float = (position - abs_zero_position) / BLDC_ROTATIONS_PER_M
            if not (0.0 <= travel_m <= BALL_SCREW_TRAVEL_M):
                logging.error(f"Ball screw target out of travel: {travel_m} m, limit {BALL_SCREW_TRAVEL_M} m")
                return ErrorCode.ERROR_MOTOR_FAILURE

        # Picked up by the command loop on its next cycle
        self._target = MotorTarget(
            position=position, 
            velocity=velocity, 
            kp_scale=kp_scale, 
            kd_scale=kd_scale, 
            feedforward_torque=feedforward_torque, 
            velocity_limit=velocity_limit,
            maximum_torque=maximum_torque,
            accel_limit=accel_limit
        )
        
        return ErrorCode.NORMAL_OPERATION

    def set_raw_target(self, target: MotorTarget) -> None:
        """Send a target in raw motor units, bypassing set_target()'s conversion and ball screw travel check (the caller
        must keep it inside the travel). Used by demo/jog_compressions.py

        Args:
            target (MotorTarget): Every value the moteus is sent on its next command loop tick
        """
        self._target = target

    def get_states_since(self, timestamp: float) -> list[MotorState]:
        """Every kept reply (the last STATE_HISTORY_LENGTH) newer than the given time, oldest first, so a caller polling
        slower than COMMAND_RATE_HZ can process every sample by passing the timestamp of the last one it saw.

        Args:
            timestamp (float): MotorState.timestamp (time.monotonic()) of the last sample already processed

        Returns:
            list[MotorState]: The newer replies, oldest first. Empty if none have arrived since
        """
        with self._state_history_lock:
            return [state for state in self._state_history if state.timestamp > timestamp]

    def get_state(self) -> MotorState:
        """Returns:
            MotorState: The latest reply. stale is True until the controller has replied once.
        """
        return self._state

    def get_last_error(self) -> ErrorCode:
        """Whether the motor is following commands (replying in MODE_POSITION). Motor failures:
        - a fault (MODE_FAULT): reported straight away, and its reason logged
        - a command failure other than a lost frame: reported straight away
        - no reply in MODE_POSITION for MOTOR_RESPONSE_TOLERANCE_S, for any reason (lost replies, stuck in position
          timeout or stopped): reported, and its reason logged. Shorter gaps are tolerated
        Before the first reply, the latest error is reported as is.

        Returns:
            ErrorCode: NORMAL_OPERATION, ERROR_INIT_FAILURE (command loop hasn't run yet, or has no controller), or
                ERROR_MOTOR_FAILURE as above
        """
        error, reason = self._motor_status()
        if reason is not None:
            logging.error(reason)
        return error

    def _motor_status(self) -> tuple[ErrorCode, Optional[str]]:
        """The check behind both get_last_error() and _failed_cycle_log_level(), so they always agree. Doesn't log.

        Returns:
            tuple[ErrorCode, Optional[str]]: what get_last_error() reports, and the reason for it to log when the fault
                or not-following check failed, None otherwise
        """
        if self._state.stale:
            return self._last_error, None
        if self._last_error != ErrorCode.NORMAL_OPERATION and not self._last_error_from_lost_frame:
            return self._last_error, None
        if self._state.mode == MODE_FAULT:
            return ErrorCode.ERROR_MOTOR_FAILURE, f"Moteus faulted: fault code {self._state.fault}"
        not_following_s: float = time.monotonic() - self._last_following_time
        if not_following_s > MOTOR_RESPONSE_TOLERANCE_S:
            return ErrorCode.ERROR_MOTOR_FAILURE, (
                f"Moteus not following commands for {not_following_s:.3f} s: latest reply mode {self._state.mode} "
                f"(position mode is {MODE_POSITION}), latest command "
                f"{'failed' if self._last_error != ErrorCode.NORMAL_OPERATION else 'replied'}")
        return ErrorCode.NORMAL_OPERATION, None
    
    def get_battery_voltage(self) -> float:
        """Returns the 6S LiPo battery voltage, in volts, from the latest reply."""
        return self._state.voltage
    
    def get_rotary_position(self) -> float:
        """Returns the motor position, in rotations, from the latest reply."""
        return self._state.position

    def get_motor_current(self) -> float:
        """Returns the motor's q-axis (torque-producing) phase current, in amps, from the latest reply."""
        return self._state.q_current