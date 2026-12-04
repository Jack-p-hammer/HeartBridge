"""Tests for actuation.py: motor init, zeroing, compressions, pause, and abort.

Most tests here rely on the real actuation -> sensing -> moteus_thread chain
via the `hardware` fixture. Behavior that depends on the motor controller's
latest queried state (motor error, position, battery voltage) requires a
short sleep after configuring hardware.moteus_controller, since that state is
only updated once MoteusThread's background command-loop thread ticks -- see
the `hardware` fixture's docstring in conftest.py.
"""
import pytest

from Enums.error_codes import ErrorCode
from conftest import init_sensing, level_baseline, tilted_accel


# -------------------- init_motor / get_motor_controller --------------------

def test_init_motor_success_creates_motor_controller(hardware):
    import actuation

    assert actuation.init_motor() == ErrorCode.NORMAL_OPERATION
    assert actuation.get_motor_controller() is not None


def test_init_motor_failure_when_moteus_construction_fails(hardware):
    hardware.moteus_connect_error = RuntimeError("no CAN adapter")
    import actuation

    assert actuation.init_motor() == ErrorCode.ERROR_INIT_FAILURE


@pytest.mark.parametrize("q_current", [-12.5, 0.0, 3.0, 40.0])
def test_motor_state_reports_q_current(hardware, q_current):
    """The q-axis current register is requested from the controller and passed through to MotorState."""
    import time
    import actuation

    actuation.init_motor()
    hardware.moteus_controller.q_current = q_current
    time.sleep(0.05)

    motor = actuation.get_motor_controller()
    assert hardware.moteus_controller.query_resolution.q_current == "f32"
    assert motor.get_state().q_current == pytest.approx(q_current)
    assert motor.get_motor_current() == pytest.approx(q_current)


def test_command_loop_without_controller_reports_init_failure(hardware, caplog):
    """The command loop's guard for a missing moteus controller reports an init failure and returns, rather than raising."""
    import asyncio
    from moteus_thread import MoteusThread
    thread = MoteusThread()  # never started, so no controller was constructed
    thread._last_error = ErrorCode.NORMAL_OPERATION  # so the check can't pass on the initial value alone

    asyncio.run(thread._command_loop())

    assert thread.get_last_error() == ErrorCode.ERROR_INIT_FAILURE
    assert "Moteus controller not initialized" in caplog.text


def _following_thread():
    """A never-started MoteusThread whose latest reply, just now, was in position mode (following commands)."""
    import time
    import dataclasses
    from moteus_thread import MoteusThread, MODE_POSITION
    thread = MoteusThread()
    now = time.monotonic()
    thread._state = dataclasses.replace(thread._state, stale=False, timestamp=now, mode=MODE_POSITION)
    thread._last_error = ErrorCode.NORMAL_OPERATION
    thread._last_following_time = now
    return thread


def test_motor_following_commands_is_normal(hardware):
    assert _following_thread().get_last_error() == ErrorCode.NORMAL_OPERATION


def test_errors_before_first_reply_are_reported_as_is(hardware):
    from moteus_thread import MoteusThread
    thread = MoteusThread()  # never started: no reply yet
    assert thread.get_last_error() == ErrorCode.ERROR_INIT_FAILURE
    thread._last_error = ErrorCode.ERROR_MOTOR_FAILURE
    thread._last_error_from_lost_frame = True
    assert thread.get_last_error() == ErrorCode.ERROR_MOTOR_FAILURE


def test_lost_frame_is_only_a_motor_failure_after_tolerance(hardware):
    """A lost frame shortly after following a command is tolerated; not following for MOTOR_RESPONSE_TOLERANCE_S is
    reported."""
    import time
    from moteus_thread import MOTOR_RESPONSE_TOLERANCE_S
    thread = _following_thread()
    thread._last_error = ErrorCode.ERROR_MOTOR_FAILURE
    thread._last_error_from_lost_frame = True
    assert thread.get_last_error() == ErrorCode.NORMAL_OPERATION

    thread._last_following_time = time.monotonic() - 2.0 * MOTOR_RESPONSE_TOLERANCE_S
    assert thread.get_last_error() == ErrorCode.ERROR_MOTOR_FAILURE


def test_other_motor_errors_are_reported_straight_away(hardware):
    """Only lost frames are tolerated: any other failed cycle is reported even right after following a command."""
    thread = _following_thread()
    thread._last_error = ErrorCode.ERROR_MOTOR_FAILURE
    thread._last_error_from_lost_frame = False
    assert thread.get_last_error() == ErrorCode.ERROR_MOTOR_FAILURE


def test_fault_is_reported_straight_away(hardware):
    """A faulted moteus has stopped driving the motor, even though it's still replying."""
    import dataclasses
    from moteus_thread import MODE_FAULT
    thread = _following_thread()
    thread._state = dataclasses.replace(thread._state, mode=MODE_FAULT, fault=33)
    assert thread.get_last_error() == ErrorCode.ERROR_MOTOR_FAILURE


@pytest.mark.parametrize("mode_name", ["MODE_POSITION_TIMEOUT", "stopped"])
def test_replying_but_not_following_is_a_motor_failure_after_tolerance(hardware, mode_name):
    """The case that left the motor still with no abort: the moteus replies to every command, with no command errors,
    but isn't in position mode, so it isn't following them. Tolerated briefly (a stop takes a cycle or two to clear),
    then a motor failure."""
    import time
    import dataclasses
    import moteus_thread
    from moteus_thread import MOTOR_RESPONSE_TOLERANCE_S
    mode = 0 if mode_name == "stopped" else getattr(moteus_thread, mode_name)
    thread = _following_thread()

    # Replies keep coming, in the wrong mode, and position mode was last seen just now: tolerated
    thread._state = dataclasses.replace(thread._state, mode=mode, timestamp=time.monotonic())
    assert thread.get_last_error() == ErrorCode.NORMAL_OPERATION

    # Still replying in the wrong mode, last in position mode longer ago than the tolerance: a motor failure
    thread._last_following_time = time.monotonic() - 2.0 * MOTOR_RESPONSE_TOLERANCE_S
    assert thread.get_last_error() == ErrorCode.ERROR_MOTOR_FAILURE


def test_motor_stuck_in_position_timeout_is_a_motor_failure(hardware):
    """End to end through the command loop: a moteus that stays in position timeout mode, even after stops, is a motor
    failure once the tolerance passes."""
    import time
    import actuation
    from moteus_thread import MODE_POSITION_TIMEOUT, MOTOR_RESPONSE_TOLERANCE_S
    actuation.init_motor()
    time.sleep(0.05)
    assert actuation.check_motor() == ErrorCode.NORMAL_OPERATION

    # A stop no longer clears it
    controller = hardware.moteus_controller
    original_set_stop = controller.set_stop

    async def set_stop_that_does_not_clear(**kwargs):
        await original_set_stop(**kwargs)
        controller.mode = MODE_POSITION_TIMEOUT
    controller.set_stop = set_stop_that_does_not_clear
    controller.mode = MODE_POSITION_TIMEOUT
    time.sleep(MOTOR_RESPONSE_TOLERANCE_S + 0.1)

    assert actuation.check_motor() == ErrorCode.ERROR_MOTOR_FAILURE


@pytest.mark.parametrize("failure, from_lost_frame", [
    (RuntimeError("Error: b'ERR unknown flag'"), True),   # adapter rejecting a command joined onto a lost one
    (RuntimeError("comm lost"), False),                   # anything else
])
def test_command_loop_marks_only_lost_frame_errors(hardware, failure, from_lost_frame):
    """The command loop marks the adapter's "unknown flag" error as a lost frame, and nothing else."""
    import time
    import actuation
    actuation.init_motor()
    time.sleep(0.05)  # commanding normally
    hardware.moteus_controller.raise_on_set_position = failure
    time.sleep(0.05)

    motor = actuation.get_motor_controller()
    assert motor._last_error == ErrorCode.ERROR_MOTOR_FAILURE
    assert motor._last_error_from_lost_frame == from_lost_frame


def test_failed_cycle_log_level_warns_only_for_tolerated_lost_frames(hardware):
    """A lost frame shortly after the motor last followed a command is logged as a warning; a lost frame past the
    tolerance, before any reply, or any other failure is logged as an error."""
    import time
    import dataclasses
    import logging
    from moteus_thread import MoteusThread, MOTOR_RESPONSE_TOLERANCE_S

    thread = _following_thread()
    thread._last_error = ErrorCode.ERROR_MOTOR_FAILURE
    thread._last_error_from_lost_frame = True
    assert thread._failed_cycle_log_level() == logging.WARNING

    thread._last_following_time = time.monotonic() - 2.0 * MOTOR_RESPONSE_TOLERANCE_S
    assert thread._failed_cycle_log_level() == logging.ERROR

    thread = _following_thread()
    thread._last_error = ErrorCode.ERROR_MOTOR_FAILURE
    thread._last_error_from_lost_frame = False
    assert thread._failed_cycle_log_level() == logging.ERROR

    thread = MoteusThread()  # no reply yet
    thread._last_error = ErrorCode.ERROR_MOTOR_FAILURE
    thread._last_error_from_lost_frame = True
    assert thread._state.stale
    assert thread._failed_cycle_log_level() == logging.ERROR


@pytest.mark.parametrize("scenario", ["lost_recent", "lost_old", "lost_while_faulted", "other_failure", "no_reply_yet"])
def test_failed_cycle_logs_error_exactly_when_motor_failure_is_reported(hardware, scenario):
    """Every failed cycle logged as an ERROR comes with get_last_error() (and so check_motor()) reporting a motor
    failure, and every WARNING with NORMAL_OPERATION, so an error in the log always means the system aborts."""
    import time
    import dataclasses
    import logging
    from moteus_thread import MoteusThread, MODE_FAULT, MOTOR_RESPONSE_TOLERANCE_S

    thread = MoteusThread() if scenario == "no_reply_yet" else _following_thread()
    thread._last_error = ErrorCode.ERROR_MOTOR_FAILURE
    thread._last_error_from_lost_frame = scenario != "other_failure"
    if scenario == "lost_old":
        thread._last_following_time = time.monotonic() - 2.0 * MOTOR_RESPONSE_TOLERANCE_S
    if scenario == "lost_while_faulted":
        thread._state = dataclasses.replace(thread._state, mode=MODE_FAULT, fault=33)

    level = thread._failed_cycle_log_level()
    reported = thread.get_last_error()
    expect_error = scenario != "lost_recent"
    assert level == (logging.ERROR if expect_error else logging.WARNING)
    assert (reported != ErrorCode.NORMAL_OPERATION) == expect_error


@pytest.mark.parametrize("failure, level", [
    (RuntimeError("Error: b'ERR unknown flag'"), "WARNING"),   # a lost frame, tolerated
    (RuntimeError("comm lost"), "ERROR"),                      # a real failure
])
def test_command_loop_logs_lost_frames_as_warnings(hardware, caplog, failure, level):
    """End to end: the first failed cycle after normal commanding is logged at the level matching how it's reported."""
    import time
    import actuation
    actuation.init_motor()
    time.sleep(0.05)  # commanding normally
    caplog.clear()
    hardware.moteus_controller.raise_on_set_position = failure

    # Wait for the first failed cycle. It comes one cycle after the last good reply, well within the tolerance
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        failed = [r for r in caplog.records if "Moteus command loop failed" in r.getMessage()]
        if failed:
            break
        time.sleep(0.005)
    else:
        raise AssertionError("No failed cycle was logged")
    assert failed[0].levelname == level


def test_position_timeout_mode_is_cleared_with_a_stop(hardware, caplog):
    """A reply in position timeout mode (the moteus ignoring commands) makes the command loop send a stop to clear it."""
    import time
    import actuation
    from moteus_thread import MODE_POSITION_TIMEOUT, MODE_POSITION
    actuation.init_motor()
    time.sleep(0.05)  # startup stop done, commanding normally
    stops_before = hardware.moteus_controller.stop_count

    hardware.moteus_controller.mode = MODE_POSITION_TIMEOUT

    # One stop clears it: the fake goes to stopped (0), then the next command puts it back in position mode. Waits for
    # that rather than a fixed time, since the command loop thread can be scheduled late
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline:
        if hardware.moteus_controller.stop_count > stops_before and hardware.moteus_controller.mode == MODE_POSITION:
            break
        time.sleep(0.005)
    assert hardware.moteus_controller.stop_count == stops_before + 1
    assert hardware.moteus_controller.mode == MODE_POSITION
    assert "position timeout" in caplog.text
    assert actuation.check_motor() == ErrorCode.NORMAL_OPERATION


def _daemon_gone(*args, **kwargs):
    """Stand-in for a pigpio call that raises, e.g. the daemon or its socket going away."""
    raise RuntimeError("daemon gone")


@pytest.mark.parametrize("pigpio_method, pin_name", [
    ("set_mode", None),
    ("write", "STEPPER_STEP_PIN"),
    ("write", "STEPPER_DIR_PIN"),
    ("write", "STEPPER_SLEEP_PIN"),
    ("wave_clear", None),
])
def test_init_steppers_reports_pigpio_failure(hardware, monkeypatch, caplog, pigpio_method, pin_name):
    """Each pigpio call while setting up the steppers that raises is an init failure, not an exception.
    pin_name picks out which of the write() calls fails."""
    import actuation
    import stepper

    if pin_name is None:
        monkeypatch.setattr(hardware.pi, pigpio_method, _daemon_gone)
    else:
        failing_pin = getattr(stepper, pin_name)
        real_write = hardware.pi.write
        monkeypatch.setattr(hardware.pi, "write",
                            lambda pin, value: _daemon_gone() if pin == failing_pin else real_write(pin, value))

    assert actuation.init_steppers(hardware.pi) == ErrorCode.ERROR_INIT_FAILURE
    assert "Stepper GPIO initialization failed" in caplog.text


def test_get_motor_controller_returns_same_instance_after_init(hardware):
    import actuation
    actuation.init_motor()

    controller = actuation.get_motor_controller()
    assert actuation.get_motor_controller() is controller


# -------------------- init_zeroing / init_compressions --------------------

def test_init_zeroing_sets_start_time(hardware):
    import time
    import actuation

    before = time.monotonic()
    assert actuation.init_zeroing() == ErrorCode.NORMAL_OPERATION
    after = time.monotonic()

    assert before <= actuation.zeroing_stage_start_time <= after


def test_init_compressions_sets_start_time(hardware):
    import time
    import actuation

    before = time.monotonic()
    error, start_time = actuation.init_compressions()
    after = time.monotonic()

    assert error == ErrorCode.NORMAL_OPERATION
    assert before <= actuation.compression_start_time <= after
    # The returned start time is the one compressions() runs the waveform from, so main.py's CPR timer matches it
    assert start_time == actuation.compression_start_time


# -------------------- zeroing --------------------

def test_zeroing_fails_on_timeout(hardware):
    """The timeout check runs before touching the motor controller at all."""
    import actuation
    actuation.init_zeroing()
    actuation.zeroing_stage_start_time -= 9999  # simulate far more than ZEROING_CARRIAGE_TIMEOUT_SEC elapsed

    assert actuation.zeroing() == ErrorCode.ERROR_ZEROING_FAILURE


def test_zeroing_fails_on_motor_error(hardware):
    import time
    import actuation
    actuation.init_motor()
    actuation.init_zeroing()

    hardware.moteus_controller.raise_on_set_position = RuntimeError("comm lost")
    time.sleep(0.05)  # let the background command loop record the failure

    assert actuation.zeroing() == ErrorCode.ERROR_MOTOR_FAILURE


def _zeroing_rig(hardware, monkeypatch, stepper_zeroing: bool):
    """Motor, sensing (and steppers, with stepper zeroing) initialized, and zeroing started"""
    import time
    import actuation
    import sensing
    monkeypatch.setattr(actuation, "STEPPER_ZEROING", stepper_zeroing)
    actuation.init_motor()
    if stepper_zeroing:
        actuation.init_steppers(hardware.pi)
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    actuation.init_zeroing()
    time.sleep(0.05)  # let the background command loop complete its first tick
    return actuation, sensing


def _plunger_at(hardware, sensing, travel_m: float) -> None:
    """Have the fake moteus report the plunger travel_m below the top of the ball screw"""
    import time
    from moteus_thread import BLDC_ROTATIONS_PER_M
    hardware.moteus_controller.position = sensing.get_rotary_absolute_zero_position() + travel_m * BLDC_ROTATIONS_PER_M
    time.sleep(0.03)  # let the background command loop pick up the new position


def _forbid_steppers(monkeypatch) -> None:
    """Make any stepper use fail the test, for zeroing without stepper zeroing"""
    import stepper

    def forbidden(*args, **kwargs):
        raise AssertionError("Steppers used with STEPPER_ZEROING off")

    for name in ("set_target", "update", "halt", "at_target", "get_position"):
        monkeypatch.setattr(stepper, name, forbidden)


def _is_hold_target(target) -> bool:
    """Whether a MotorTarget is ControlMode.HOLD_POSITION's: stopped, no position"""
    import math
    return math.isnan(target.position) and target.velocity == 0.0


def test_zeroing_carriage_stops_standoff_short_of_zeroing_distance(hardware):
    """The carriage stage lowers to the hardcoded zeroing distance (LEAD_SCREW_TRAVEL_M) less 0.5 in, leaving the
    plunger to find the chest from there."""
    import actuation
    import stepper

    assert actuation.ZEROING_CARRIAGE_STANDOFF_M == pytest.approx(0.5 * 0.0254)
    assert actuation.ZEROING_CARRIAGE_TARGET_M == pytest.approx(stepper.LEAD_SCREW_TRAVEL_M - 0.5 * 0.0254)


@pytest.mark.parametrize("target_fraction", [0.3, 0.6, 1.0])
def test_zeroing_carriage_stage_lowers_to_target_then_readies_plunger(hardware, monkeypatch, target_fraction):
    """CARRIAGE holds the plunger at its descent start and lowers the carriage to ZEROING_CARRIAGE_TARGET_M, then moves
    on to PLUNGER_READY. Reaching the target is the end of the stage, not a failure."""
    import math
    import stepper
    from moteus_thread import BALL_SCREW_TOP_CLEARANCE_M, BLDC_ROTATIONS_PER_M
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing=True)
    target_m = target_fraction * actuation.ZEROING_CARRIAGE_TARGET_M
    monkeypatch.setattr(actuation, "ZEROING_CARRIAGE_TARGET_M", target_m)
    assert actuation.zeroing_stage == actuation.ZeroingStage.CARRIAGE

    for _ in range(10_000):
        assert actuation.zeroing() == ErrorCode.NORMAL_OPERATION
        if actuation.zeroing_stage != actuation.ZeroingStage.CARRIAGE:
            break
    else:
        raise AssertionError("Carriage stage never finished")

    assert actuation.zeroing_stage == actuation.ZeroingStage.PLUNGER_READY
    assert stepper.position_steps == round(target_m * stepper.STEPS_PER_M)
    target = actuation.get_motor_controller()._target
    expected_hold = sensing.get_rotary_absolute_zero_position() + BALL_SCREW_TOP_CLEARANCE_M * BLDC_ROTATIONS_PER_M
    assert not math.isnan(target.position) and target.position == pytest.approx(expected_hold)


@pytest.mark.parametrize("tolerance_m", [0.001, 0.002, 0.005])
@pytest.mark.parametrize("stepper_zeroing", [True, False])
def test_zeroing_waits_for_plunger_at_descent_start(hardware, monkeypatch, tolerance_m, stepper_zeroing):
    """PLUNGER_READY only starts the descent once the plunger is within ZEROING_PLUNGER_READY_TOLERANCE_M of
    BALL_SCREW_TOP_CLEARANCE_M, from above or below. Without stepper zeroing, zeroing starts here."""
    from moteus_thread import BALL_SCREW_TOP_CLEARANCE_M
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing)
    monkeypatch.setattr(actuation, "ZEROING_PLUNGER_READY_TOLERANCE_M", tolerance_m)
    if stepper_zeroing:
        actuation._start_zeroing_stage(actuation.ZeroingStage.PLUNGER_READY)  # skip the carriage stage
    else:
        assert actuation.zeroing_stage == actuation.ZeroingStage.PLUNGER_READY
        _forbid_steppers(monkeypatch)

    for offset_m in (1.5 * tolerance_m, -1.5 * tolerance_m):
        _plunger_at(hardware, sensing, BALL_SCREW_TOP_CLEARANCE_M + offset_m)
        assert actuation.zeroing() == ErrorCode.NORMAL_OPERATION
        assert actuation.zeroing_stage == actuation.ZeroingStage.PLUNGER_READY
        assert sensing._descent_start_time is None

    _plunger_at(hardware, sensing, BALL_SCREW_TOP_CLEARANCE_M - 0.5 * tolerance_m)
    assert actuation.zeroing() == ErrorCode.NORMAL_OPERATION
    assert actuation.zeroing_stage == actuation.ZeroingStage.DESCENT
    assert sensing._descent_start_time is not None


@pytest.mark.parametrize("velocity_mps", [0.005, 0.02, 0.05])
@pytest.mark.parametrize("max_force_n", [20.0, 50.0, 120.0])
def test_zeroing_descent_commands_constant_velocity_with_force_cap(hardware, monkeypatch, velocity_mps, max_force_n):
    """The descent drives the plunger down (the gear train's direction) at actuation.ZEROING_DESCENT_VELOCITY_MPS in
    pure velocity control, with the torque capped at actuation.ZEROING_DESCENT_MAX_FORCE_N's, not the compression one."""
    import math
    import moteus_thread
    from moteus_thread import BALL_SCREW_TOP_CLEARANCE_M, BLDC_ROTATIONS_PER_M
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing=False)
    monkeypatch.setattr(actuation, "ZEROING_DESCENT_VELOCITY_MPS", velocity_mps)
    monkeypatch.setattr(actuation, "ZEROING_DESCENT_MAX_FORCE_N", max_force_n)
    _plunger_at(hardware, sensing, BALL_SCREW_TOP_CLEARANCE_M)

    assert actuation.zeroing() == ErrorCode.NORMAL_OPERATION
    target = actuation.get_motor_controller()._target
    assert math.isnan(target.position)
    assert target.velocity == pytest.approx(velocity_mps * BLDC_ROTATIONS_PER_M)
    # Same ball screw conversion as the overall limit, so it scales with the force
    assert target.maximum_torque == pytest.approx(
        moteus_thread.TORQUE_LIMIT_NM * max_force_n / moteus_thread.MAX_PLUNGER_FORCE_N)
    assert target.maximum_torque < moteus_thread.TORQUE_LIMIT_NM


def test_zeroing_descent_force_cap_is_well_under_plunger_limit(hardware):
    """The descent's force cap is well under the plunger's overall (compression) force limit, since it's looking for
    contact, not pushing."""
    import actuation
    import moteus_thread

    assert 0.0 < actuation.ZEROING_DESCENT_MAX_FORCE_N < 0.5 * moteus_thread.MAX_PLUNGER_FORCE_N


@pytest.mark.parametrize("velocity_mps", [float("nan"), 0.0, -0.02])
def test_zeroing_descent_target_needs_a_positive_speed(hardware, velocity_mps):
    """ZEROING_DESCENT without a speed (the default), or with one that isn't down, is refused rather than sent."""
    from Enums.control_modes import ControlMode
    from moteus_thread import MoteusThread

    thread = MoteusThread()  # never started, set_target() only stores the target
    before = thread._target
    assert thread.set_target(ControlMode.ZEROING_DESCENT, 3.0, 3.0, descent_velocity_mps=velocity_mps,
                             descent_max_force_n=50.0) == ErrorCode.ERROR_MOTOR_FAILURE
    assert thread.set_target(ControlMode.ZEROING_DESCENT, 3.0, 3.0,
                             descent_max_force_n=50.0) == ErrorCode.ERROR_MOTOR_FAILURE
    assert thread._target is before


@pytest.mark.parametrize("max_force_n", [float("nan"), 0.0, -10.0, 500.1, 1000.0])
def test_zeroing_descent_target_needs_a_force_cap_in_range(hardware, max_force_n):
    """ZEROING_DESCENT without a force cap (the default), or with one that isn't above 0 and at most the plunger's
    overall MAX_PLUNGER_FORCE_N, is refused rather than sent. The overall limit itself is accepted."""
    from Enums.control_modes import ControlMode
    from moteus_thread import MoteusThread, MAX_PLUNGER_FORCE_N

    thread = MoteusThread()  # never started, set_target() only stores the target
    before = thread._target
    assert thread.set_target(ControlMode.ZEROING_DESCENT, 3.0, 3.0, descent_velocity_mps=0.02,
                             descent_max_force_n=max_force_n) == ErrorCode.ERROR_MOTOR_FAILURE
    assert thread.set_target(ControlMode.ZEROING_DESCENT, 3.0, 3.0,
                             descent_velocity_mps=0.02) == ErrorCode.ERROR_MOTOR_FAILURE
    assert thread._target is before
    assert thread.set_target(ControlMode.ZEROING_DESCENT, 3.0, 3.0, descent_velocity_mps=0.02,
                             descent_max_force_n=MAX_PLUNGER_FORCE_N) == ErrorCode.NORMAL_OPERATION


@pytest.mark.parametrize("stepper_zeroing", [True, False])
def test_zeroing_descent_fails_and_holds_at_plunger_travel_limit(hardware, monkeypatch, stepper_zeroing):
    """Reaching ZEROING_PLUNGER_TRAVEL_LIMIT_M without chest contact is an overextension: zeroing fails and the plunger
    stops where it is. Just short of the limit it keeps descending."""
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing)
    actuation._start_zeroing_stage(actuation.ZeroingStage.DESCENT)
    sensing.init_contact_detection()
    if not stepper_zeroing:
        _forbid_steppers(monkeypatch)

    _plunger_at(hardware, sensing, actuation.ZEROING_PLUNGER_TRAVEL_LIMIT_M - 0.001)
    assert actuation.zeroing() == ErrorCode.NORMAL_OPERATION
    assert not _is_hold_target(actuation.get_motor_controller()._target)

    _plunger_at(hardware, sensing, actuation.ZEROING_PLUNGER_TRAVEL_LIMIT_M)
    assert actuation.zeroing() == ErrorCode.ERROR_ZEROING_FAILURE
    assert _is_hold_target(actuation.get_motor_controller()._target)


def test_zeroing_plunger_limits_come_from_ball_screw_and_compression_constants(hardware):
    """The deepest the chest may be found leaves room for a full compression below it (plus the coast margin) in the
    ball screw travel, and the descent timeout is 1.5x the time to descend from the start to that limit."""
    import actuation
    import moteus_thread

    depth_m = actuation.COMPRESSION_DEPTH_CM / 100.0
    assert actuation.ZEROING_PLUNGER_TRAVEL_LIMIT_M == pytest.approx(
        moteus_thread.BALL_SCREW_TRAVEL_M - depth_m - actuation.ZEROING_COAST_MARGIN_M)
    assert actuation.ZEROING_DESCENT_TIMEOUT_SEC == pytest.approx(
        1.5 * (actuation.ZEROING_PLUNGER_TRAVEL_LIMIT_M - moteus_thread.BALL_SCREW_TOP_CLEARANCE_M)
        / actuation.ZEROING_DESCENT_VELOCITY_MPS)
    # A chest found right at the limit still leaves the compression target inside the ball screw travel
    assert actuation.ZEROING_PLUNGER_TRAVEL_LIMIT_M + depth_m <= moteus_thread.BALL_SCREW_TRAVEL_M


@pytest.mark.parametrize("travel_m", [0.09, 0.12, 0.30])
def test_zeroing_plunger_limits_follow_ball_screw_constants(hardware, monkeypatch, travel_m):
    """The plunger limits are recomputed from whatever ball screw travel moteus_thread.py has (e.g. a longer ball screw
    once the steppers are gone)."""
    import importlib
    import actuation
    import moteus_thread
    monkeypatch.setattr(moteus_thread, "BALL_SCREW_TRAVEL_M", travel_m)
    importlib.reload(actuation)

    limit_m = travel_m - actuation.COMPRESSION_DEPTH_CM / 100.0 - actuation.ZEROING_COAST_MARGIN_M
    assert actuation.ZEROING_PLUNGER_TRAVEL_LIMIT_M == pytest.approx(limit_m)
    assert actuation.ZEROING_DESCENT_TIMEOUT_SEC == pytest.approx(
        1.5 * (limit_m - moteus_thread.BALL_SCREW_TOP_CLEARANCE_M) / actuation.ZEROING_DESCENT_VELOCITY_MPS)


@pytest.mark.parametrize("travel_m", [0.05, 0.06])
def test_zeroing_rejects_ball_screw_too_short_to_zero_in(hardware, monkeypatch, travel_m):
    """A ball screw with no room left to descend once the compression stroke, top clearance and coast margin are
    taken out is refused at import, rather than every zeroing failing on the device."""
    import importlib
    import actuation
    import moteus_thread
    monkeypatch.setattr(moteus_thread, "BALL_SCREW_TRAVEL_M", travel_m)

    with pytest.raises(ValueError, match="No ball screw travel left"):
        importlib.reload(actuation)


def test_zeroing_rejects_descent_shorter_than_carriage_standoff(hardware, monkeypatch):
    """With stepper zeroing, the plunger's descent must be able to cover the distance the carriage stops short."""
    import importlib
    import actuation
    import moteus_thread
    # Leaves a 5 mm descent, shorter than the 12.7 mm standoff
    monkeypatch.setattr(moteus_thread, "BALL_SCREW_TRAVEL_M",
                        actuation.COMPRESSION_DEPTH_CM / 100.0 + actuation.ZEROING_COAST_MARGIN_M
                        + moteus_thread.BALL_SCREW_TOP_CLEARANCE_M + 0.005)

    with pytest.raises(ValueError, match="carriage stops short"):
        importlib.reload(actuation)


@pytest.mark.parametrize("stage_name", ["CARRIAGE", "PLUNGER_READY", "DESCENT"])
def test_zeroing_stages_each_time_out_on_their_own_timeout(hardware, monkeypatch, stage_name):
    """Each stage has its own timeout, counted from when that stage started: just inside it zeroing carries on, just
    past it zeroing fails and that stage's motion stops."""
    import time
    import stepper
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing=True)
    stage = actuation.ZeroingStage[stage_name]
    actuation._start_zeroing_stage(stage)
    timeout_sec = {
        actuation.ZeroingStage.CARRIAGE: actuation.ZEROING_CARRIAGE_TIMEOUT_SEC,
        actuation.ZeroingStage.PLUNGER_READY: actuation.ZEROING_PLUNGER_READY_TIMEOUT_SEC,
        actuation.ZeroingStage.DESCENT: actuation.ZEROING_DESCENT_TIMEOUT_SEC,
    }[stage]
    if stage == actuation.ZeroingStage.DESCENT:
        sensing.init_contact_detection()
    _plunger_at(hardware, sensing, 0.0)  # far from the descent start, so PLUNGER_READY doesn't finish
    halts: list[bool] = []
    real_halt = stepper.halt
    monkeypatch.setattr(stepper, "halt", lambda: halts.append(True) or real_halt())

    setattr(actuation, "zeroing_stage_start_time", time.monotonic() - timeout_sec + 0.5)
    assert actuation.zeroing() == ErrorCode.NORMAL_OPERATION
    assert actuation.zeroing_stage == stage
    assert not halts

    setattr(actuation, "zeroing_stage_start_time", time.monotonic() - timeout_sec - 0.05)
    assert actuation.zeroing() == ErrorCode.ERROR_ZEROING_FAILURE
    assert bool(halts) == (stage == actuation.ZeroingStage.CARRIAGE)
    assert _is_hold_target(actuation.get_motor_controller()._target) == (stage == actuation.ZeroingStage.DESCENT)


@pytest.mark.parametrize("stepper_zeroing", [True, False])
def test_zeroing_finds_chest_by_motor_current_spike(hardware, monkeypatch, stepper_zeroing):
    """End to end through the real moteus thread: the carriage stage (if any), then the plunger readies, descends, and
    finishes zeroing on a q current spike over its free-running baseline, holding there; zero_position() then takes
    the contact position as the zeroed position."""
    import time
    import stepper
    from moteus_thread import BALL_SCREW_TOP_CLEARANCE_M, BLDC_ROTATIONS_PER_M
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing)
    monkeypatch.setattr(sensing, "CONTACT_SETTLE_SEC", 0.05)
    monkeypatch.setattr(sensing, "CONTACT_BASELINE_SEC", 0.1)
    if stepper_zeroing:
        monkeypatch.setattr(actuation, "ZEROING_CARRIAGE_TARGET_M", 0.2 * actuation.ZEROING_CARRIAGE_TARGET_M)  # quicker
    else:
        _forbid_steppers(monkeypatch)
    hardware.moteus_controller.q_current = -1.0  # free-running
    _plunger_at(hardware, sensing, BALL_SCREW_TOP_CLEARANCE_M)

    def run_zeroing_for(seconds: float) -> ErrorCode:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            result = actuation.zeroing()
            if result != ErrorCode.NORMAL_OPERATION:
                return result
            time.sleep(0.01)
        return ErrorCode.NORMAL_OPERATION

    assert run_zeroing_for(0.3) == ErrorCode.NORMAL_OPERATION  # carriage, ready, settle and baseline
    assert actuation.zeroing_stage == actuation.ZeroingStage.DESCENT
    if stepper_zeroing:
        assert stepper.get_position() == pytest.approx(actuation.ZEROING_CARRIAGE_TARGET_M, abs=1.0 / stepper.STEPS_PER_M)

    contact_travel_m = BALL_SCREW_TOP_CLEARANCE_M + 0.02
    _plunger_at(hardware, sensing, contact_travel_m)
    hardware.moteus_controller.q_current = -(1.0 + sensing.CONTACT_THRESHOLD_A + 0.5)  # chest contact

    assert run_zeroing_for(1.0) == ErrorCode.ZEROING_FINISHED
    assert _is_hold_target(actuation.get_motor_controller()._target)
    assert sensing.zero_position() == ErrorCode.NORMAL_OPERATION
    assert sensing.get_rotary_zero_position() == pytest.approx(
        sensing.get_rotary_absolute_zero_position() + contact_travel_m * BLDC_ROTATIONS_PER_M)


def test_zeroing_restart_clears_earlier_contact(hardware, monkeypatch):
    """A new zeroing (e.g. after a kneel failure) forgets the last one's contact and starts from the first stage."""
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing=True)
    sensing.init_contact_detection()
    monkeypatch.setattr(sensing, "_contact_baseline_a", 1.0)  # the earlier descent got as far as its baseline

    actuation.init_zeroing()

    assert sensing._descent_start_time is None and sensing._contact_baseline_a is None
    assert sensing._chest_contact_detected() is False
    assert actuation.zeroing_stage == actuation.ZeroingStage.CARRIAGE


def test_zeroing_lowers_carriage_with_steppers(hardware):
    import time
    import actuation
    actuation.init_motor()
    actuation.init_steppers(hardware.pi)
    actuation.init_zeroing()
    time.sleep(0.05)

    for _ in range(5):
        actuation.zeroing()

    assert actuation.stepper.get_position() > 0.0


@pytest.mark.parametrize("position_m, velocity_mps, log_text", [
    (-0.01, 0.04, "Invalid stepper target"),                        # above home
    (1e6, 0.04, "Invalid stepper target"),                          # past the end of the lead screws
    (float("nan"), 0.04, "Invalid stepper target"),
    (0.05, 0.0, "Invalid stepper target"),
    (0.05, float("nan"), "Invalid stepper target"),
    ("0.05", 0.04, "Stepper target could not be checked"),          # wrong type raises in the range check
])
def test_stepper_set_target_rejects_invalid_targets(hardware, caplog, position_m, velocity_mps, log_text):
    """Invalid stepper targets report a motor failure instead of raising or being accepted."""
    import stepper
    stepper.init_steppers(hardware.pi)

    assert stepper.set_target(position_m, velocity_mps) == ErrorCode.ERROR_MOTOR_FAILURE
    assert log_text in caplog.text
    assert stepper.get_setpoint() == 0.0  # previous setpoint kept


def test_zeroing_reports_stepper_failure_and_halts(hardware, monkeypatch, caplog):
    """A pigpio failure while lowering the carriage is a motor failure, and the steppers stop."""
    import time
    import actuation
    import stepper
    actuation.init_motor()
    actuation.init_steppers(hardware.pi)
    actuation.init_zeroing()
    time.sleep(0.05)
    monkeypatch.setattr(hardware.pi, "wave_add_generic", _daemon_gone)

    assert actuation.zeroing() == ErrorCode.ERROR_MOTOR_FAILURE
    assert stepper.get_setpoint() == stepper.get_position()
    assert "Failed to build stepper waveform" in caplog.text


def test_stepper_update_reports_rejected_waveform(hardware, monkeypatch, caplog):
    """pigpio rejecting a waveform (negative wave_create status) is a motor failure, not an exception."""
    import stepper
    stepper.init_steppers(hardware.pi)
    assert stepper.set_target(0.5 * stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    monkeypatch.setattr(hardware.pi, "wave_create", lambda: -1)

    assert stepper.update() == ErrorCode.ERROR_MOTOR_FAILURE
    assert "wave_create failed" in caplog.text


def test_stepper_only_syncs_onto_a_queued_chunk(hardware, monkeypatch):
    """A chunk sent with nothing queued is sent plainly: the waves it would sync onto were deleted, and pigpio
    warns syncing onto a deleted wave is unsafe. Chunks sent behind a queued chunk sync onto it."""
    import pigpio
    import stepper
    stepper.init_steppers(hardware.pi)
    assert stepper.set_target(0.5 * stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION

    assert stepper.update() == ErrorCode.NORMAL_OPERATION  # empty queue: first chunk plain, second syncs onto it
    assert hardware.pi.sent_modes == [pigpio.WAVE_MODE_ONE_SHOT, pigpio.WAVE_MODE_ONE_SHOT_SYNC]

    playing_id = stepper.chunk_queue[-1][0]
    monkeypatch.setattr(hardware.pi, "wave_tx_at", lambda: playing_id)  # last chunk still playing
    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    assert hardware.pi.sent_modes[2:] == [pigpio.WAVE_MODE_ONE_SHOT_SYNC]


@pytest.mark.parametrize("pigpio_method, log_text", [
    ("wave_tx_at", "Failed to read the playing stepper waveform"),
    ("wave_delete", "Failed to delete stepper waveform"),
    ("wave_add_generic", "Failed to build stepper waveform"),
    ("wave_create", "Failed to build stepper waveform"),
    ("wave_send_using_mode", "Failed to send stepper waveform"),
])
def test_stepper_update_reports_pigpio_failure(hardware, monkeypatch, caplog, pigpio_method, log_text):
    """Each pigpio call in update() that raises is a motor failure, not an exception."""
    import stepper
    stepper.init_steppers(hardware.pi)
    stepper.chunk_queue = [(0, 1)]  # a finished chunk to retire (fake daemon reports nothing playing)
    # and more steps to queue
    assert stepper.set_target(0.5 * stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    monkeypatch.setattr(hardware.pi, pigpio_method, _daemon_gone)

    assert stepper.update() == ErrorCode.ERROR_MOTOR_FAILURE
    assert log_text in caplog.text


@pytest.mark.parametrize("actuation_fn_name", ["compressions", "pause_compressions"])
def test_compressions_and_pause_report_stepper_failure(hardware, monkeypatch, actuation_fn_name, caplog):
    """A pigpio failure while the steppers finish their last queued chunk is a motor failure in compressions/pause."""
    import time
    import actuation
    import sensing
    import stepper
    actuation.init_motor()
    actuation.init_steppers(hardware.pi)
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    stepper.chunk_queue = [(0, 1)]  # a chunk still playing out from zeroing

    def daemon_gone():
        raise RuntimeError("daemon gone")

    monkeypatch.setattr(hardware.pi, "wave_tx_at", daemon_gone)
    time.sleep(0.05)  # let the background command loop report a healthy motor first

    assert getattr(actuation, actuation_fn_name)() == ErrorCode.ERROR_MOTOR_FAILURE
    assert "Failed to read the playing stepper waveform" in caplog.text


def test_retract_carriage_reports_pigpio_failure(hardware, monkeypatch):
    """A pigpio failure while retracting surfaces as a motor failure rather than raising."""
    import actuation
    import stepper
    actuation.init_steppers(hardware.pi)
    stepper.position_steps = round(0.05 * stepper.STEPS_PER_M)  # carriage lowered, so retracting needs new steps
    stepper.extended_steps = stepper.position_steps  # as if those steps were commanded down
    monkeypatch.setattr(hardware.pi, "wave_add_generic", _daemon_gone)

    assert actuation.retract_carriage() == (ErrorCode.ERROR_MOTOR_FAILURE, False)


def _run_steppers_to(stepper, position_m: float, velocity_mps: float) -> None:
    """Drive the steppers to a position on the fake pigpio, whose waves finish instantly"""
    assert stepper.set_target(position_m, velocity_mps) == ErrorCode.NORMAL_OPERATION
    for _ in range(10_000):
        assert stepper.update() == ErrorCode.NORMAL_OPERATION
        if stepper.at_target():
            return
    raise AssertionError("Steppers never reached the target")


def test_stepper_counts_only_extending_steps(hardware):
    """Every step commanded down adds to the extending count, and steps commanded up don't reduce it."""
    import stepper
    stepper.init_steppers(hardware.pi)
    deep_m = 0.8 * stepper.LEAD_SCREW_TRAVEL_M
    shallow_m = 0.5 * stepper.LEAD_SCREW_TRAVEL_M

    _run_steppers_to(stepper, deep_m, stepper.ZEROING_VELOCITY_MPS)
    assert stepper.extended_steps == round(deep_m * stepper.STEPS_PER_M)

    _run_steppers_to(stepper, shallow_m, stepper.RETRACT_VELOCITY_MPS)
    assert stepper.extended_steps == round(deep_m * stepper.STEPS_PER_M)
    assert stepper.get_extended_distance() == pytest.approx(deep_m, abs=1.0 / stepper.STEPS_PER_M)

    stepper.reset_extended_steps()
    assert stepper.extended_steps == 0


def test_retract_carriage_retracts_exactly_the_extended_steps(hardware):
    """retract_carriage() moves the carriage up by exactly the commanded extending steps, reports home once there,
    and resets the count so a second extend and retract cycle only undoes the second extension."""
    import actuation
    import stepper
    actuation.init_steppers(hardware.pi)

    for depth_m in (0.8 * stepper.LEAD_SCREW_TRAVEL_M, 0.3 * stepper.LEAD_SCREW_TRAVEL_M):
        _run_steppers_to(stepper, depth_m, stepper.ZEROING_VELOCITY_MPS)
        assert stepper.extended_steps == round(depth_m * stepper.STEPS_PER_M)

        for _ in range(10_000):
            error, home = actuation.retract_carriage()
            assert error == ErrorCode.NORMAL_OPERATION
            if home:
                break
        else:
            raise AssertionError("Carriage never reported home")

        assert stepper.position_steps == 0
        assert stepper.extended_steps == 0
        assert actuation.retract_target_m is None


def test_retract_carriage_when_home_reports_home_without_logging(hardware, caplog):
    """ABORT keeps calling retract_carriage() after the carriage is home: each call reports home straight away,
    without starting another (empty) retraction or logging one."""
    import logging
    import actuation
    import stepper
    actuation.init_steppers(hardware.pi)
    _run_steppers_to(stepper, 0.3 * stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS)
    for _ in range(10_000):
        if actuation.retract_carriage() == (ErrorCode.NORMAL_OPERATION, True):
            break
    else:
        raise AssertionError("Carriage never reported home")

    caplog.clear()
    with caplog.at_level(logging.INFO):
        for _ in range(5):
            assert actuation.retract_carriage() == (ErrorCode.NORMAL_OPERATION, True)

    assert caplog.text == ""
    assert stepper.position_steps == 0
    assert actuation.retract_target_m is None


def test_zeroing_succeeds_when_sensors_healthy(hardware):
    import time
    import actuation
    import sensing
    actuation.init_motor()
    actuation.init_steppers(hardware.pi)
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    actuation.init_zeroing()

    # zeroing() checks get_last_error(), which only reflects NORMAL_OPERATION
    # once the background command loop has completed its first tick.
    time.sleep(0.05)

    assert actuation.zeroing() == ErrorCode.NORMAL_OPERATION


def test_zeroing_finishes_and_holds_plunger_on_chest_contact(hardware, monkeypatch):
    """Chest contact reported by sensing during the descent finishes zeroing and stops the plunger there, without
    touching the steppers (the carriage already stopped)."""
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing=True)
    actuation._start_zeroing_stage(actuation.ZeroingStage.DESCENT)
    _forbid_steppers(monkeypatch)
    monkeypatch.setattr(sensing, "_chest_contact_detected", lambda: True)

    assert actuation.zeroing() == ErrorCode.ZEROING_FINISHED
    assert _is_hold_target(actuation.get_motor_controller()._target)


def test_init_zeroing_starts_a_new_tilt_baseline(hardware, monkeypatch):
    """The frame has just been placed on the patient when zeroing starts, so that's where the tilt baseline comes from."""
    import actuation
    import sensing
    resets: list[bool] = []
    monkeypatch.setattr(sensing, "reset_kneel_failure_checks", lambda: resets.append(True))
    actuation.init_motor()

    actuation.init_zeroing()

    assert resets == [True]


@pytest.mark.parametrize("stage_name", ["CARRIAGE", "PLUNGER_READY", "DESCENT"])
def test_zeroing_sensor_failure_stops_each_stage(hardware, monkeypatch, instant_tilt, stage_name):
    """A sensor failure (or kneel failure) is read every tick in every stage, and stops that stage's motion: the
    steppers during CARRIAGE, the plunger during DESCENT."""
    import stepper
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing=True)
    stage = actuation.ZeroingStage[stage_name]
    actuation._start_zeroing_stage(stage)
    halts: list[bool] = []
    real_halt = stepper.halt
    monkeypatch.setattr(stepper, "halt", lambda: halts.append(True) or real_halt())
    monkeypatch.setattr(sensing, "KNEEL_FAILURE_ENFORCED", True)  # so a kneel failure stops the stage
    level_baseline(sensing)
    hardware.imu.acceleration = tilted_accel(10.0)  # kneel failure

    assert actuation.zeroing() == ErrorCode.ERROR_IMU_KNEEL_FAILURE
    assert bool(halts) == (stage == actuation.ZeroingStage.CARRIAGE)
    assert _is_hold_target(actuation.get_motor_controller()._target) == (stage == actuation.ZeroingStage.DESCENT)


def test_moteus_keeps_every_recent_reply_for_slower_callers(hardware, monkeypatch):
    """get_states_since() returns every reply after the given time, oldest first, so a caller polling slower than the
    moteus loop still sees each sample; only the last STATE_HISTORY_LENGTH replies are kept."""
    import time
    import actuation
    import moteus_thread
    monkeypatch.setattr(moteus_thread, "STATE_HISTORY_LENGTH", 5)
    actuation.init_motor()
    time.sleep(0.15)  # ~15 replies at 100 Hz

    motor = actuation.get_motor_controller()
    states = motor.get_states_since(0.0)
    assert len(states) == 5
    timestamps = [state.timestamp for state in states]
    assert timestamps == sorted(timestamps)
    newer = motor.get_states_since(timestamps[2])
    assert newer[:2] == states[3:]  # replies that arrived since the first read come after these
    assert all(state.timestamp > timestamps[2] for state in newer)


# -------------------- motor directions --------------------

def test_gear_trains_reverse_both_motors(hardware):
    """Both 1:1 gear trains reverse rotation (matching scripts/slow_jog.py), so both gear ratios are negative, and
    the steppers drive down with DIR high (as wired). Every other direction is derived from these; update this test
    only if the gear trains or the wiring change."""
    import moteus_thread
    import stepper

    assert moteus_thread.BLDC_GEAR_RATIO == -1.0
    assert moteus_thread.BLDC_ROTATIONS_PER_M < 0  # down on the ball screw is negative motor rotation
    assert moteus_thread.TORQUE_LIMIT_NM > 0
    assert stepper.STEPPER_GEAR_RATIO == -1.0
    assert stepper.STEPPER_DIR_DOWN_LEVEL == 1
    assert stepper.STEPS_PER_M > 0  # step counts stay positive down, DIR carries the direction


def test_bldc_targets_follow_gear_ratio_sign(hardware):
    """Plunger travel down converts to motor rotation in the direction BLDC_GEAR_RATIO sets, while velocity
    limits stay positive magnitudes whichever way the gear train turns."""
    import math
    from Enums.control_modes import ControlMode
    from moteus_thread import MoteusThread, BLDC_GEAR_RATIO, BLDC_ROTATIONS_PER_M, BALL_SCREW_TOP_CLEARANCE_M
    thread = MoteusThread()  # never started, set_target() only stores the target
    abs_zero = 3.0
    zero = abs_zero + BALL_SCREW_TOP_CLEARANCE_M * BLDC_ROTATIONS_PER_M  # where zeroing leaves the plunger

    assert thread.set_target(ControlMode.ZEROING, abs_zero, abs_zero) == ErrorCode.NORMAL_OPERATION
    assert math.copysign(1.0, thread._target.position - abs_zero) == math.copysign(1.0, BLDC_GEAR_RATIO)
    assert thread._target.velocity_limit > 0

    assert thread.set_target(ControlMode.COMPRESSIONS, zero, abs_zero, 0.07,
                             compression_speed_limit_mps=0.5, compression_accel_limit_mps2=5.0) == ErrorCode.NORMAL_OPERATION
    assert math.copysign(1.0, thread._target.position - zero) == math.copysign(1.0, BLDC_GEAR_RATIO)
    assert thread._target.velocity_limit > 0
    assert thread._target.accel_limit > 0

    # Plunger moving down (positive velocity) turns the motor the same way as moving the position down
    assert thread.set_target(ControlMode.COMPRESSIONS_STREAMED_DEPRECATED, zero, abs_zero, 0.03,
                             compression_velocity_mps=0.5) == ErrorCode.NORMAL_OPERATION
    assert math.copysign(1.0, thread._target.velocity) == math.copysign(1.0, BLDC_GEAR_RATIO)

    for mode in (ControlMode.PAUSE_RETRACT, ControlMode.ABORT_RETRACT):
        assert thread.set_target(mode, zero, abs_zero) == ErrorCode.NORMAL_OPERATION
        assert thread._target.velocity_limit > 0

    # Above the top of travel (the wrong way for the gear train) is still rejected
    assert thread.set_target(ControlMode.COMPRESSIONS, abs_zero, abs_zero, -0.01,
                             compression_speed_limit_mps=0.5, compression_accel_limit_mps2=5.0) == ErrorCode.ERROR_MOTOR_FAILURE


def _chunk_dir_level(hardware, stepper, wave_id: int) -> int:
    """DIR level a queued chunk's waveform sets with its first pulse, before any step. The fake pigpio.pulse() is a
    (gpio_on, gpio_off, delay) tuple"""
    gpio_on, gpio_off, _delay = hardware.pi.waves[wave_id][0]
    dir_mask: int = 1 << stepper.STEPPER_DIR_PIN
    assert (gpio_on | gpio_off) & dir_mask, "chunk doesn't start by setting DIR"
    assert not (gpio_on | gpio_off) & (1 << stepper.STEPPER_STEP_PIN), "DIR must settle before the first step"
    return 1 if gpio_on & dir_mask else 0


def test_stepper_dir_pin_follows_gear_ratio_sign(hardware):
    """A chunk lowering the carriage sets the DIR pin to STEPPER_DIR_DOWN_LEVEL, and one raising it sets the other
    level, both from within the chunk's waveform."""
    import stepper
    stepper.init_steppers(hardware.pi)

    assert stepper.set_target(0.5 * stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    assert _chunk_dir_level(hardware, stepper, stepper.chunk_queue[-1][0]) == stepper.STEPPER_DIR_DOWN_LEVEL

    stepper.init_steppers(hardware.pi)
    stepper.position_steps = round(0.5 * stepper.LEAD_SCREW_TRAVEL_M * stepper.STEPS_PER_M)  # carriage lowered, so retracting moves up
    stepper.set_target(0.0, stepper.RETRACT_VELOCITY_MPS)
    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    assert _chunk_dir_level(hardware, stepper, stepper.chunk_queue[-1][0]) == 1 - stepper.STEPPER_DIR_DOWN_LEVEL


def test_stepper_reversal_does_not_change_dir_under_playing_chunks(hardware, monkeypatch):
    """Reversing while down chunks are still playing (e.g. a retract starting mid-descent) must not touch the DIR pin
    straight away: the playing chunks keep their own DIR, and only the new up chunk sets the up level when it starts.
    Otherwise their remaining steps run up while being counted as down, and the retract overshoots home."""
    import stepper
    stepper.init_steppers(hardware.pi)

    # Keep the first queued chunk "playing", so update() can't retire the down chunks
    playing: dict[str, int] = {"id": -1}
    monkeypatch.setattr(hardware.pi, "wave_tx_at", lambda: playing["id"])
    stepper.set_target(0.5 * stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS)
    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    down_chunks: list[tuple[int, int]] = list(stepper.chunk_queue)
    assert all(steps > 0 for _, steps in down_chunks)
    playing["id"] = down_chunks[0][0]

    # Retract starts: stop where the queued steps end, then reverse. The playing chunk frees a queue slot for the up chunk
    stepper.halt()
    stepper.chunk_queue.pop()  # make room as if the second chunk had finished
    stepper.position_steps += down_chunks[1][1]
    writes_before: int = len(hardware.pi.writes)
    stepper.set_target(0.0, stepper.RETRACT_VELOCITY_MPS)
    assert stepper.update() == ErrorCode.NORMAL_OPERATION

    assert [pin for pin, _ in hardware.pi.writes[writes_before:]].count(stepper.STEPPER_DIR_PIN) == 0
    up_wave_id, up_steps = stepper.chunk_queue[-1]
    assert up_steps < 0
    assert _chunk_dir_level(hardware, stepper, down_chunks[0][0]) == stepper.STEPPER_DIR_DOWN_LEVEL
    assert _chunk_dir_level(hardware, stepper, up_wave_id) == 1 - stepper.STEPPER_DIR_DOWN_LEVEL


# -------------------- compute_compression_setpoint (pure) --------------------

def test_compute_compression_setpoint_flips_between_stroke_ends(hardware, monkeypatch):
    """The setpoint is the extreme of the current stroke: the bottom for the first half of each cycle, the top for the second."""
    import actuation

    fake_time = {"t": 0.0}
    monkeypatch.setattr(actuation.time, "monotonic", lambda: fake_time["t"])
    actuation.init_compressions()  # compression_start_time = 0.0
    depth = actuation.COMPRESSION_DEPTH_CM / 100.0
    stroke = actuation.STROKE_SEC

    expected = [
        (0.0, depth),                 # down stroke starts straight away
        (0.5 * stroke, depth),
        (0.999 * stroke, depth),
        (stroke, 0.0),                # bottom reached, head back up
        (1.5 * stroke, 0.0),
        (2.0 * stroke, depth),        # cycle repeats
        (2.5 * stroke, depth),
    ]
    for t, position in expected:
        fake_time["t"] = t
        assert actuation.compute_compression_setpoint() == pytest.approx(position), t


@pytest.mark.parametrize("stroke_fraction", [0.0, 0.5, 1.0, 1.5, 7.25])
def test_init_compressions_restarts_waveform_at_down_stroke(hardware, monkeypatch, stroke_fraction):
    """Each init_compressions() (every entry into COMPRESSION, including a resume from PAUSE) restarts the waveform:
    the next setpoint is the start of a down stroke, wherever the previous run's waveform was, and the timing of the
    stroke after it is measured from the new start, not the old one."""
    import actuation

    fake_time = {"t": 0.0}
    monkeypatch.setattr(actuation.time, "monotonic", lambda: fake_time["t"])
    depth = actuation.COMPRESSION_DEPTH_CM / 100.0
    stroke = actuation.STROKE_SEC
    actuation.init_compressions()  # the previous run

    fake_time["t"] = stroke_fraction * stroke + 0.25 * stroke  # resume a quarter stroke into any part of the old cycle
    actuation.init_compressions()
    assert actuation.compute_compression_setpoint() == pytest.approx(depth)
    fake_time["t"] += 1.5 * stroke  # halfway through the up stroke after the new start (clear of the boundary)
    assert actuation.compute_compression_setpoint() == pytest.approx(0.0)


def test_compression_caps_make_each_stroke_take_stroke_sec(hardware):
    """Speeding up and slowing down at the acceleration cap, cruising at the speed cap, covers the depth from rest to rest in exactly STROKE_SEC, a third each."""
    import actuation

    depth = actuation.COMPRESSION_DEPTH_CM / 100.0
    accel_time = actuation.COMPRESSION_SPEED_MPS / actuation.COMPRESSION_ACCEL_MPS2
    assert accel_time == pytest.approx(actuation.STROKE_SEC / 3.0)
    ramps_m = actuation.COMPRESSION_SPEED_MPS * accel_time  # both ramps together
    cruise_time = (depth - ramps_m) / actuation.COMPRESSION_SPEED_MPS
    assert 2.0 * accel_time + cruise_time == pytest.approx(actuation.STROKE_SEC)


def test_compressions_target_rejected_without_caps(hardware):
    """COMPRESSIONS without both the speed and acceleration caps would jump to each extreme, so it's refused."""
    import math
    from Enums.control_modes import ControlMode
    from moteus_thread import MoteusThread

    thread = MoteusThread()  # never started, set_target() only stores the target
    for velocity_limit, accel_limit in ((math.nan, 5.0), (0.5, math.nan), (0.0, 5.0), (0.5, -1.0)):
        assert thread.set_target(ControlMode.COMPRESSIONS, 3.0, 3.0, 0.03,
                                 compression_speed_limit_mps=velocity_limit,
                                 compression_accel_limit_mps2=accel_limit) == ErrorCode.ERROR_MOTOR_FAILURE


# -------------------- compute_compression_setpoint_streamed_deprecated (pure) --------------------

def test_streamed_setpoint_stroke_profile(hardware, monkeypatch):
    """Down stroke then up stroke, each a thirds trapezoid (quarter, half, quarter of the depth), repeating,
    with the matching velocity: zero at each end, the cruise speed in the middle, negative on the way up."""
    import actuation

    fake_time = {"t": 0.0}
    monkeypatch.setattr(actuation.time, "monotonic", lambda: fake_time["t"])
    actuation.init_compressions()  # compression_start_time = 0.0
    depth = actuation.COMPRESSION_DEPTH_CM / 100.0
    stroke = actuation.STROKE_SEC
    speed = actuation.COMPRESSION_SPEED_MPS

    expected = [
        (0.0, 0.0, 0.0),                            # top, at rest, starting the down stroke
        (stroke / 3.0, 0.25 * depth, speed),        # end of speeding up
        (stroke / 2.0, 0.5 * depth, speed),         # middle of the cruise
        (2.0 * stroke / 3.0, 0.75 * depth, speed),  # start of slowing down
        (stroke, depth, 0.0),                       # bottom, at rest, starting the up stroke
        (1.5 * stroke, 0.5 * depth, -speed),        # middle of the up stroke
        (2.0 * stroke, 0.0, 0.0),                   # back at the top, cycle repeats
        (2.5 * stroke, 0.5 * depth, speed),         # middle of the next down stroke
    ]
    for t, position, velocity in expected:
        fake_time["t"] = t
        actual_position, actual_velocity = actuation.compute_compression_setpoint_streamed_deprecated()
        assert actual_position == pytest.approx(position, abs=1e-9), t
        assert actual_velocity == pytest.approx(velocity, abs=1e-9), t


def test_streamed_setpoint_is_continuous_and_velocity_matches(hardware, monkeypatch):
    """No jumps anywhere in the cycle, never outside 0 to depth, and the velocity matches how fast the position changes."""
    import actuation

    fake_time = {"t": 0.0}
    monkeypatch.setattr(actuation.time, "monotonic", lambda: fake_time["t"])
    actuation.init_compressions()
    depth = actuation.COMPRESSION_DEPTH_CM / 100.0
    dt = 1e-5
    # Fastest possible change per step is the cruise speed
    max_step = actuation.COMPRESSION_SPEED_MPS * dt * 1.01
    # Velocity changes by at most COMPRESSION_ACCEL_MPS2 * dt within a step, so the finite difference is that close to it
    velocity_tolerance = actuation.COMPRESSION_ACCEL_MPS2 * dt * 1.01

    previous, _ = actuation.compute_compression_setpoint_streamed_deprecated()
    for i in range(1, int(2.0 * actuation.STROKE_SEC / dt) + 2):
        fake_time["t"] = i * dt
        position, velocity = actuation.compute_compression_setpoint_streamed_deprecated()
        assert -1e-12 <= position <= depth + 1e-12
        assert abs(position - previous) <= max_step
        assert abs((position - previous) / dt - velocity) <= velocity_tolerance
        previous = position


# -------------------- compressions --------------------

def test_compressions_normal_operation(hardware):
    import time
    import actuation
    import sensing
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)

    # compressions() checks get_last_error(), which only reflects NORMAL_OPERATION
    # once the background command loop has completed its first tick.
    time.sleep(0.05)

    assert actuation.compressions() == ErrorCode.NORMAL_OPERATION


def test_compressions_sends_stroke_extreme_with_caps(hardware):
    """compressions() commands the bottom of the first stroke with velocity 0 and both speed and acceleration caps set."""
    import time
    import actuation
    import sensing
    from moteus_thread import BLDC_ROTATIONS_PER_M
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    time.sleep(0.05)  # let the background command loop complete its first tick

    actuation.init_compressions()
    assert actuation.compressions() == ErrorCode.NORMAL_OPERATION
    target = actuation.get_motor_controller()._target
    bottom = sensing.get_rotary_zero_position() + actuation.COMPRESSION_DEPTH_CM / 100.0 * BLDC_ROTATIONS_PER_M
    assert target.position == pytest.approx(bottom)
    assert target.velocity == 0.0
    assert target.velocity_limit == pytest.approx(actuation.COMPRESSION_SPEED_MPS * abs(BLDC_ROTATIONS_PER_M))
    assert target.accel_limit == pytest.approx(actuation.COMPRESSION_ACCEL_MPS2 * abs(BLDC_ROTATIONS_PER_M))


def test_compressions_streamed_deprecated_sends_position_and_velocity(hardware):
    """The deprecated streamed mode still runs, sending a position and velocity with no speed or acceleration caps."""
    import math
    import time
    import actuation
    import sensing
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    time.sleep(0.05)  # let the background command loop complete its first tick

    actuation.init_compressions()
    assert actuation.compressions_streamed_deprecated() == ErrorCode.NORMAL_OPERATION
    target = actuation.get_motor_controller()._target
    assert not math.isnan(target.position)
    assert not math.isnan(target.velocity)
    assert math.isnan(target.velocity_limit)
    assert math.isnan(target.accel_limit)


def test_compressions_fails_on_sensor_error(hardware):
    """A non-IMU-kneel sensor failure (here, the IMU read itself failing) should
    convert to the generic ERROR_SENSOR_FAILURE -- contrast with
    test_compressions_propagates_imu_kneel_failure below, where an IMU-specific
    failure is passed through unchanged instead."""
    import time
    import actuation
    import sensing
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    hardware.imu.raise_on_read = RuntimeError("device not found")
    time.sleep(0.05)  # let the background command loop complete its first tick

    assert actuation.compressions() == ErrorCode.ERROR_SENSOR_FAILURE


def test_compressions_propagates_imu_kneel_failure(hardware, monkeypatch, instant_tilt):
    """ERROR_IMU_KNEEL_FAILURE from read_sensors() must pass through as-is, unlike
    every other non-normal result, which compressions() converts to
    ERROR_SENSOR_FAILURE (see test_compressions_fails_on_sensor_error above)."""
    import actuation
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_FAILURE_ENFORCED", True)
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    level_baseline(sensing)
    hardware.imu.acceleration = tilted_accel(10.0)  # tipped past the compression tilt limit

    assert actuation.compressions() == ErrorCode.ERROR_IMU_KNEEL_FAILURE


def test_compressions_and_pause_pass_a_kneel_failure_through(hardware, monkeypatch):
    """ERROR_IMU_KNEEL_FAILURE passes through as-is, for main.py to send to KNEEL_FAILURE, instead of becoming
    ERROR_SENSOR_FAILURE (ABORT)."""
    import actuation
    import sensing
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    monkeypatch.setattr(sensing, "read_sensors", lambda control_mode: ErrorCode.ERROR_IMU_KNEEL_FAILURE)

    assert actuation.compressions() == ErrorCode.ERROR_IMU_KNEEL_FAILURE
    assert actuation.compressions_streamed_deprecated() == ErrorCode.ERROR_IMU_KNEEL_FAILURE
    assert actuation.pause_compressions() == ErrorCode.ERROR_IMU_KNEEL_FAILURE


@pytest.mark.parametrize("stage_name", ["CARRIAGE", "PLUNGER_READY", "DESCENT"])
def test_zeroing_passes_a_kneel_failure_through_and_stops_each_stage(hardware, monkeypatch, instant_tilt, stage_name):
    import stepper
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing=True)
    stage = actuation.ZeroingStage[stage_name]
    actuation._start_zeroing_stage(stage)
    halts: list[bool] = []
    real_halt = stepper.halt
    monkeypatch.setattr(stepper, "halt", lambda: halts.append(True) or real_halt())
    monkeypatch.setattr(sensing, "read_sensors", lambda control_mode: ErrorCode.ERROR_IMU_KNEEL_FAILURE)

    assert actuation.zeroing() == ErrorCode.ERROR_IMU_KNEEL_FAILURE
    assert bool(halts) == (stage == actuation.ZeroingStage.CARRIAGE)
    assert _is_hold_target(actuation.get_motor_controller()._target) == (stage == actuation.ZeroingStage.DESCENT)


def test_compressions_fails_on_motor_error(hardware):
    import time
    import actuation
    import sensing
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)

    hardware.moteus_controller.raise_on_set_position = RuntimeError("comm lost")
    time.sleep(0.05)

    assert actuation.compressions() == ErrorCode.ERROR_MOTOR_FAILURE


# -------------------- pause_compressions --------------------

def test_pause_compressions_normal_operation(hardware):
    import time
    import actuation
    import sensing
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)

    # pause_compressions() checks get_last_error(), which only reflects
    # NORMAL_OPERATION once the background command loop has completed its
    # first tick.
    time.sleep(0.05)

    assert actuation.pause_compressions() == ErrorCode.NORMAL_OPERATION


def test_pause_compressions_fails_on_sensor_error(hardware):
    """Same distinction as test_compressions_fails_on_sensor_error above, for
    pause_compressions()."""
    import time
    import actuation
    import sensing
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    hardware.imu.raise_on_read = RuntimeError("device not found")
    time.sleep(0.05)  # let the background command loop complete its first tick

    assert actuation.pause_compressions() == ErrorCode.ERROR_SENSOR_FAILURE


def test_pause_compressions_propagates_imu_kneel_failure(hardware, monkeypatch, instant_tilt):
    """Same distinction as test_compressions_propagates_imu_kneel_failure above,
    for pause_compressions()."""
    import actuation
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_FAILURE_ENFORCED", True)
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    level_baseline(sensing)
    hardware.imu.acceleration = tilted_accel(10.0)

    assert actuation.pause_compressions() == ErrorCode.ERROR_IMU_KNEEL_FAILURE


def test_pause_compressions_fails_on_motor_error(hardware):
    import time
    import actuation
    import sensing
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)

    hardware.moteus_controller.raise_on_set_position = RuntimeError("comm lost")
    time.sleep(0.05)

    assert actuation.pause_compressions() == ErrorCode.ERROR_MOTOR_FAILURE


# -------------------- abort_compressions --------------------

def test_abort_compressions_does_not_require_sensing_init(hardware):
    """Abort intentionally skips sensor reads to return to zero as fast as possible."""
    import actuation
    actuation.init_motor()
    # Deliberately skip init_sensing() -- abort must not depend on it.

    assert actuation.abort_compressions() == ErrorCode.NORMAL_OPERATION


def test_abort_compressions_returns_plunger_to_top_without_sensors_or_carriage(hardware, monkeypatch):
    """abort_compressions() targets the top of the ball screw travel, without reading sensors or moving the carriage."""
    import actuation
    import sensing
    from moteus_thread import BLDC_ROTATIONS_PER_M
    actuation.init_motor()
    _forbid_steppers(monkeypatch)

    def forbidden(*args, **kwargs):
        raise AssertionError("Sensors read during abort")
    monkeypatch.setattr(sensing, "read_sensors", forbidden)
    # A zeroed position away from the top, so the two retract targets differ
    monkeypatch.setattr(sensing, "get_rotary_zero_position",
                        lambda: sensing.get_rotary_absolute_zero_position() + 0.05 * BLDC_ROTATIONS_PER_M)

    assert actuation.abort_compressions() == ErrorCode.NORMAL_OPERATION
    assert actuation.get_motor_controller()._target.position == pytest.approx(sensing.get_rotary_absolute_zero_position())


def test_abort_compressions_reports_motor_command_failure(hardware, monkeypatch):
    """A refused motor command during abort is ERROR_MOTOR_FAILURE."""
    import actuation
    actuation.init_motor()
    monkeypatch.setattr(actuation.get_motor_controller(), "set_target",
                        lambda *args, **kwargs: ErrorCode.ERROR_MOTOR_FAILURE)

    assert actuation.abort_compressions() == ErrorCode.ERROR_MOTOR_FAILURE


# -------------------- constants --------------------

def test_compression_constants_follow_aha_guidelines(hardware):
    """Depth is 2 in, within the AHA 2 to 2.4 in, the rate is within 100 to 120 per minute, and STROKE_SEC is half a
    compression."""
    import actuation

    assert actuation.COMPRESSION_DEPTH_CM == pytest.approx(2.0 * 2.54)
    assert 2.0 * 2.54 <= actuation.COMPRESSION_DEPTH_CM <= 2.4 * 2.54
    assert 100.0 <= actuation.COMPRESSIONS_PER_MIN <= 120.0
    assert 2.0 * actuation.STROKE_SEC == pytest.approx(60.0 / actuation.COMPRESSIONS_PER_MIN)


def test_zeroing_carriage_timeout_is_1_5x_time_to_lower_carriage(hardware):
    """ZEROING_CARRIAGE_TIMEOUT_SEC is 1.5x the time to lower the carriage to ZEROING_CARRIAGE_TARGET_M at zeroing speed."""
    import actuation
    import stepper

    assert actuation.ZEROING_CARRIAGE_TIMEOUT_SEC == pytest.approx(
        1.5 * actuation.ZEROING_CARRIAGE_TARGET_M / stepper.ZEROING_VELOCITY_MPS)


def test_zeroing_plunger_ready_timeout_matches_zeroing_hold_speed(hardware):
    """ZEROING_PLUNGER_READY_TIMEOUT_SEC is 1.5x the time to cross the ball screw at the speed the ZEROING hold moves
    at, which is moteus_thread.RETRACT_VELOCITY_MPS."""
    import actuation
    import moteus_thread
    from Enums.control_modes import ControlMode
    from moteus_thread import MoteusThread

    assert actuation.ZEROING_PLUNGER_READY_TIMEOUT_SEC == pytest.approx(
        1.5 * moteus_thread.BALL_SCREW_TRAVEL_M / moteus_thread.RETRACT_VELOCITY_MPS)
    thread = MoteusThread()  # never started, set_target() only stores the target
    assert thread.set_target(ControlMode.ZEROING, 3.0, 3.0) == ErrorCode.NORMAL_OPERATION
    assert thread._target.velocity_limit == pytest.approx(
        moteus_thread.RETRACT_VELOCITY_MPS * abs(moteus_thread.BLDC_ROTATIONS_PER_M))


# -------------------- zeroing stages, stops and retraction --------------------

def test_zeroing_stage_change_restarts_stage_timeout(hardware, monkeypatch):
    """Moving on to the next stage restarts the timeout, so time spent in the last stage doesn't count against it."""
    import time
    from moteus_thread import BALL_SCREW_TOP_CLEARANCE_M
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing=False)
    setattr(actuation, "zeroing_stage_start_time", time.monotonic() - actuation.ZEROING_PLUNGER_READY_TIMEOUT_SEC + 0.5)
    _plunger_at(hardware, sensing, BALL_SCREW_TOP_CLEARANCE_M)

    before = time.monotonic()
    assert actuation.zeroing() == ErrorCode.NORMAL_OPERATION
    assert actuation.zeroing_stage == actuation.ZeroingStage.DESCENT
    assert actuation.zeroing_stage_start_time >= before


@pytest.mark.parametrize("stage_name", ["CARRIAGE", "PLUNGER_READY", "DESCENT"])
def test_zeroing_motor_command_failure_is_motor_failure(hardware, monkeypatch, stage_name):
    """A refused motor command in any stage is ERROR_MOTOR_FAILURE."""
    from moteus_thread import BALL_SCREW_TOP_CLEARANCE_M
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing=True)
    actuation._start_zeroing_stage(actuation.ZeroingStage[stage_name])
    _plunger_at(hardware, sensing, BALL_SCREW_TOP_CLEARANCE_M)  # ready for, and well short of the limit in, DESCENT
    monkeypatch.setattr(actuation.get_motor_controller(), "set_target",
                        lambda *args, **kwargs: ErrorCode.ERROR_MOTOR_FAILURE)

    assert actuation.zeroing() == ErrorCode.ERROR_MOTOR_FAILURE


@pytest.mark.parametrize("stage_name", ["CARRIAGE", "PLUNGER_READY"])
def test_zeroing_stop_outside_descent_keeps_plunger_at_descent_start(hardware, monkeypatch, stage_name):
    """Stopping zeroing outside DESCENT leaves the plunger held at its descent start, where those stages hold it."""
    import time
    from moteus_thread import BALL_SCREW_TOP_CLEARANCE_M, BLDC_ROTATIONS_PER_M
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing=True)
    stage = actuation.ZeroingStage[stage_name]
    actuation._start_zeroing_stage(stage)
    _plunger_at(hardware, sensing, 0.0)  # far from the descent start, so PLUNGER_READY doesn't finish
    assert actuation.zeroing() == ErrorCode.NORMAL_OPERATION

    setattr(actuation, "zeroing_stage_start_time", time.monotonic() - actuation._zeroing_stage_timeout_sec(stage) - 0.05)
    assert actuation.zeroing() == ErrorCode.ERROR_ZEROING_FAILURE
    expected_hold = sensing.get_rotary_absolute_zero_position() + BALL_SCREW_TOP_CLEARANCE_M * BLDC_ROTATIONS_PER_M
    assert actuation.get_motor_controller()._target.position == pytest.approx(expected_hold)


def test_zeroing_carriage_stop_ends_where_queued_steps_end(hardware, monkeypatch):
    """Stopping the CARRIAGE stage keeps the steps already queued: the carriage stops where they end, not where it is."""
    import time
    import stepper
    actuation, sensing = _zeroing_rig(hardware, monkeypatch, stepper_zeroing=True)
    assert actuation.zeroing() == ErrorCode.NORMAL_OPERATION
    assert stepper.chunk_queue  # steps queued, none played yet
    queued_end_steps = stepper.queued_end_steps()
    assert queued_end_steps > stepper.position_steps

    setattr(actuation, "zeroing_stage_start_time", time.monotonic() - actuation.ZEROING_CARRIAGE_TIMEOUT_SEC - 0.05)
    assert actuation.zeroing() == ErrorCode.ERROR_ZEROING_FAILURE
    assert stepper.target_steps == queued_end_steps


def test_init_steppers_clears_retraction_in_progress(hardware):
    """init_steppers() zeroes the extending step count, so it also forgets any retraction in progress."""
    import actuation
    actuation.retract_target_m = 0.01

    assert actuation.init_steppers(hardware.pi) == ErrorCode.NORMAL_OPERATION
    assert actuation.retract_target_m is None


def test_retract_carriage_stops_queued_steps_then_keeps_target_until_home(hardware):
    """Retracting mid-descent stops where the queued steps end, sets the target on the first tick, and keeps it fixed
    until home."""
    import actuation
    import stepper
    actuation.init_steppers(hardware.pi)
    assert stepper.set_target(0.8 * stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    assert stepper.update() == ErrorCode.NORMAL_OPERATION  # chunks queued, the descent not finished
    queued_end_steps = stepper.queued_end_steps()
    assert 0 < queued_end_steps < stepper.target_steps

    assert actuation.retract_carriage() == (ErrorCode.NORMAL_OPERATION, False)
    first_target_m = actuation.retract_target_m
    assert first_target_m == pytest.approx(0.0, abs=0.5 / stepper.STEPS_PER_M)
    deepest_steps = stepper.position_steps
    for _ in range(10_000):
        error, home = actuation.retract_carriage()
        assert error == ErrorCode.NORMAL_OPERATION
        deepest_steps = max(deepest_steps, stepper.position_steps)
        if home:
            break
        assert actuation.retract_target_m == first_target_m
    else:
        raise AssertionError("Carriage never reported home")

    assert deepest_steps <= queued_end_steps
    assert stepper.position_steps == 0


# -------------------- compressions, pause and reset (comment claims) --------------------

@pytest.mark.parametrize("actuation_fn_name", ["compressions", "pause_compressions", "compressions_streamed_deprecated"])
def test_compressions_and_pause_keep_carriage_and_finish_queued_steps(hardware, actuation_fn_name):
    """Compressions and pause leave the carriage setpoint where zeroing left it, and play out any steps still queued."""
    import time
    import actuation
    import sensing
    import stepper
    actuation.init_motor()
    actuation.init_steppers(hardware.pi)
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    actuation.init_compressions()
    time.sleep(0.05)  # let the background command loop report a healthy motor first
    zeroed_m = 0.3 * stepper.LEAD_SCREW_TRAVEL_M
    assert stepper.set_target(zeroed_m, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    setpoint_m = stepper.get_setpoint()

    for _ in range(10_000):
        assert getattr(actuation, actuation_fn_name)() == ErrorCode.NORMAL_OPERATION
        assert stepper.get_setpoint() == setpoint_m
        if stepper.at_target():
            break
    else:
        raise AssertionError("Queued steps never played out")
    assert stepper.get_position() == pytest.approx(zeroed_m, abs=1.0 / stepper.STEPS_PER_M)


@pytest.mark.parametrize("failure", ["kneel", "sensor", "motor"])
def test_compressions_streamed_deprecated_reports_failures_like_compressions(hardware, monkeypatch, instant_tilt,
                                                                             failure):
    """The deprecated streamed mode returns the same errors as compressions(): kneel and other sensor failures, and
    motor failures."""
    import time
    import actuation
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_FAILURE_ENFORCED", True)
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    actuation.init_compressions()
    level_baseline(sensing)
    if failure == "kneel":
        hardware.imu.acceleration = tilted_accel(10.0)
    elif failure == "sensor":
        hardware.imu.raise_on_read = RuntimeError("device not found")
    else:
        hardware.moteus_controller.raise_on_set_position = RuntimeError("comm lost")
    time.sleep(0.05)

    expected = actuation.compressions()
    assert expected == {"kneel": ErrorCode.ERROR_IMU_KNEEL_FAILURE, "sensor": ErrorCode.ERROR_SENSOR_FAILURE,
                        "motor": ErrorCode.ERROR_MOTOR_FAILURE}[failure]
    assert actuation.compressions_streamed_deprecated() == expected


def test_pause_compressions_returns_plunger_to_zeroed_position(hardware, monkeypatch):
    """pause_compressions() targets the zeroed position, not the top of the ball screw."""
    import time
    import actuation
    import sensing
    from moteus_thread import BLDC_ROTATIONS_PER_M
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware)
    zero = sensing.get_rotary_absolute_zero_position() + 0.05 * BLDC_ROTATIONS_PER_M
    monkeypatch.setattr(sensing, "get_rotary_zero_position", lambda: zero)
    time.sleep(0.05)  # let the background command loop report a healthy motor first

    assert actuation.pause_compressions() == ErrorCode.NORMAL_OPERATION
    assert actuation.get_motor_controller()._target.position == pytest.approx(zero)


def test_reset_motor_holds_and_sends_startup_stop_on_next_cycle(hardware):
    """reset_motor() puts the target back to hold position straight away, and the moteus thread sends a stop soon
    after."""
    import time
    import actuation
    from Enums.control_modes import ControlMode
    actuation.init_motor()
    time.sleep(0.05)  # startup stop done
    motor = actuation.get_motor_controller()
    abs_zero = motor.get_rotary_position()
    assert motor.set_target(ControlMode.ZEROING, abs_zero, abs_zero) == ErrorCode.NORMAL_OPERATION
    assert not _is_hold_target(motor._target)
    stops_before = hardware.moteus_controller.stop_count

    assert actuation.reset_motor() == ErrorCode.NORMAL_OPERATION
    assert _is_hold_target(motor._target)
    deadline = time.monotonic() + 1.0
    while time.monotonic() < deadline and hardware.moteus_controller.stop_count == stops_before:
        time.sleep(0.005)
    assert hardware.moteus_controller.stop_count > stops_before


def test_depricated_setpoint_is_0_56_s_trapezoid(hardware, monkeypatch):
    """The old waveform repeats every 0.56 s: hold at the top, down, hold at the bottom, back up."""
    import actuation

    fake_time = {"t": 0.0}
    monkeypatch.setattr(actuation.time, "monotonic", lambda: fake_time["t"])
    actuation.init_compressions()
    depth = actuation.COMPRESSION_DEPTH_CM / 100.0

    for t, position in [(0.06, 0.0), (0.18, 0.5 * depth), (0.28, depth), (0.4415, 0.5 * depth),
                        (0.56 + 0.06, 0.0), (0.56 + 0.28, depth)]:
        fake_time["t"] = t
        assert actuation.DEPRICATED_compute_compression_setpoint() == pytest.approx(position), t
