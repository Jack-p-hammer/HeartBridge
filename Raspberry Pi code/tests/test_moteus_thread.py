"""Tests for moteus_thread.py claims not covered in test_actuation.py / test_sensing.py.

Threads are started through actuation.init_motor() where possible, so the `hardware` fixture stops them. Background
timing is waited on with _wait_for() rather than fixed sleeps, since the command loop thread can be scheduled late.
"""
import argparse
import asyncio
import dataclasses
import logging
import math
import threading
import time
from pathlib import Path
from typing import Any, Callable, cast

import pytest

from conftest import HardwareHarness
from Enums.control_modes import ControlMode
from Enums.error_codes import ErrorCode


def _wait_for(condition: Callable[[], bool], timeout_s: float = 1.0) -> bool:
    """Poll condition until it's true or timeout_s passes. Returns its final value"""
    deadline: float = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        if condition():
            return True
        time.sleep(0.005)
    return condition()


def _start_motor() -> Any:
    """Start the shared MoteusThread the way main.py does (the hardware fixture stops it) and return it"""
    import actuation
    assert actuation.init_motor() == ErrorCode.NORMAL_OPERATION
    return actuation.get_motor_controller()


def _same_target(a: Any, b: Any) -> bool:
    """MotorTarget equality that treats NaN == NaN"""
    for field in dataclasses.fields(a):
        x: float = getattr(a, field.name)
        y: float = getattr(b, field.name)
        if not ((math.isnan(x) and math.isnan(y)) or x == pytest.approx(y)):
            return False
    return True


# -------------------- constants --------------------

def test_timing_constants_fit_the_watchdog_and_lost_frame_gaps(hardware: HardwareHarness) -> None:
    """Commands and reply timeouts are well under the ~0.1 s watchdog; the response tolerance covers two lost frames
    back to back; STATE_HISTORY_LENGTH is 0.64 s of replies."""
    import moteus_thread as mt
    watchdog_s: float = 0.1
    assert 1.0 / mt.COMMAND_RATE_HZ < watchdog_s
    assert mt.REPLY_TIMEOUT_S < watchdog_s
    assert mt.MOTOR_RESPONSE_TOLERANCE_S > 2.0 * (mt.REPLY_TIMEOUT_S + 1.0 / mt.COMMAND_RATE_HZ)
    assert mt.STATE_HISTORY_LENGTH / mt.COMMAND_RATE_HZ == pytest.approx(0.64)


def test_torque_limit_is_the_ideal_ball_screw_conversion(hardware: HardwareHarness) -> None:
    """TORQUE_LIMIT_NM pushes exactly MAX_PLUNGER_FORCE_N through an ideal ball screw (F = 2*pi*T / lead, through the
    gear ratio), and BLDC_ROTATIONS_PER_M is the signed gear ratio over the lead."""
    import moteus_thread as mt
    force_n: float = 2 * math.pi * mt.TORQUE_LIMIT_NM * abs(mt.BLDC_GEAR_RATIO) / mt.BALL_SCREW_LEAD_M
    assert force_n == pytest.approx(mt.MAX_PLUNGER_FORCE_N)
    assert mt.MAX_PLUNGER_FORCE_N * mt.MOTOR_TORQUE_NM_PER_N == mt.TORQUE_LIMIT_NM
    assert mt.BLDC_ROTATIONS_PER_M == mt.BLDC_GEAR_RATIO / mt.BALL_SCREW_LEAD_M


# -------------------- set_target / set_raw_target --------------------

ABS_ZERO: float = 3.0


def _zero_position() -> float:
    """A zeroed (chest contact) position 2 cm down the ball screw from ABS_ZERO"""
    from moteus_thread import BLDC_ROTATIONS_PER_M
    return ABS_ZERO + 0.02 * BLDC_ROTATIONS_PER_M


@pytest.mark.parametrize("mode", [ControlMode.ZEROING, ControlMode.COMPRESSIONS,
                                  ControlMode.COMPRESSIONS_STREAMED_DEPRECATED, ControlMode.HOLD_POSITION,
                                  ControlMode.PAUSE_RETRACT, ControlMode.ABORT_RETRACT])
def test_set_target_command_contents_per_mode(hardware: HardwareHarness, mode: ControlMode) -> None:
    """Each ControlMode's command, as its comments describe: ZEROING holds BALL_SCREW_TOP_CLEARANCE_M below the top at
    retract speed, retracts go to zero/abs zero at RETRACT_VELOCITY_MPS, HOLD_POSITION has no position, the streamed
    mode converts velocity, and only COMPRESSIONS sets accel_limit."""
    from moteus_thread import (MoteusThread, MotorTarget, BLDC_ROTATIONS_PER_M, BALL_SCREW_TOP_CLEARANCE_M,
                               RETRACT_VELOCITY_MPS, TORQUE_LIMIT_NM)
    rpm: float = BLDC_ROTATIONS_PER_M
    zero: float = _zero_position()
    retract_rps: float = RETRACT_VELOCITY_MPS * abs(rpm)
    expected: dict[ControlMode, MotorTarget] = {
        ControlMode.ZEROING: MotorTarget(position=ABS_ZERO + BALL_SCREW_TOP_CLEARANCE_M * rpm, velocity=0.0,
                                         velocity_limit=retract_rps),
        ControlMode.COMPRESSIONS: MotorTarget(position=zero + 0.05 * rpm, velocity=0.0, velocity_limit=0.4 * abs(rpm),
                                              accel_limit=6.0 * abs(rpm)),
        ControlMode.COMPRESSIONS_STREAMED_DEPRECATED: MotorTarget(position=zero + 0.05 * rpm, velocity=0.3 * rpm,
                                                                  velocity_limit=math.nan),
        ControlMode.HOLD_POSITION: MotorTarget(position=math.nan, velocity=0.0, velocity_limit=math.nan),
        ControlMode.PAUSE_RETRACT: MotorTarget(position=zero, velocity=math.nan, velocity_limit=retract_rps),
        ControlMode.ABORT_RETRACT: MotorTarget(position=ABS_ZERO, velocity=math.nan, velocity_limit=retract_rps),
    }
    thread = MoteusThread()  # never started, set_target() only stores the target

    assert thread.set_target(mode, zero, ABS_ZERO, 0.05, compression_velocity_mps=0.3, compression_speed_limit_mps=0.4,
                             compression_accel_limit_mps2=6.0) == ErrorCode.NORMAL_OPERATION
    assert _same_target(thread._target, expected[mode]), thread._target
    assert thread._target.maximum_torque == TORQUE_LIMIT_NM


def test_no_mode_commands_more_than_the_plunger_force_limit(hardware: HardwareHarness) -> None:
    """maximum_torque never exceeds TORQUE_LIMIT_NM (MAX_PLUNGER_FORCE_N), in any mode or the MotorTarget default."""
    from moteus_thread import MoteusThread, MotorTarget, TORQUE_LIMIT_NM, MAX_PLUNGER_FORCE_N
    assert MotorTarget().maximum_torque == TORQUE_LIMIT_NM
    thread = MoteusThread()
    for mode in ControlMode:
        assert thread.set_target(mode, _zero_position(), ABS_ZERO, 0.05, compression_velocity_mps=0.3,
                                 compression_speed_limit_mps=0.4, compression_accel_limit_mps2=6.0,
                                 descent_velocity_mps=0.02,
                                 descent_max_force_n=MAX_PLUNGER_FORCE_N) == ErrorCode.NORMAL_OPERATION, mode
        assert thread._target.maximum_torque <= TORQUE_LIMIT_NM * (1 + 1e-12), mode


def test_set_target_rejects_positions_outside_ball_screw_travel(hardware: HardwareHarness, caplog: Any) -> None:
    """Position targets past either end of BALL_SCREW_TRAVEL_M are rejected and leave the previous target; NaN-position
    modes (HOLD_POSITION, ZEROING_DESCENT) skip the check."""
    from moteus_thread import MoteusThread, BALL_SCREW_TRAVEL_M
    thread = MoteusThread()
    caps: dict[str, float] = {"compression_speed_limit_mps": 0.4, "compression_accel_limit_mps2": 6.0}

    assert thread.set_target(ControlMode.ABORT_RETRACT, ABS_ZERO, ABS_ZERO) == ErrorCode.NORMAL_OPERATION  # top end
    assert thread.set_target(ControlMode.COMPRESSIONS, ABS_ZERO, ABS_ZERO, BALL_SCREW_TRAVEL_M - 1e-9,
                             **caps) == ErrorCode.NORMAL_OPERATION  # bottom end
    before = thread._target
    assert thread.set_target(ControlMode.COMPRESSIONS, ABS_ZERO, ABS_ZERO, BALL_SCREW_TRAVEL_M + 1e-6,
                             **caps) == ErrorCode.ERROR_MOTOR_FAILURE
    assert thread.set_target(ControlMode.COMPRESSIONS, ABS_ZERO, ABS_ZERO, -1e-6, **caps) == ErrorCode.ERROR_MOTOR_FAILURE
    assert thread._target is before
    assert "Ball screw target out of travel" in caplog.text

    far_off: float = ABS_ZERO + 1000.0
    assert thread.set_target(ControlMode.HOLD_POSITION, far_off, ABS_ZERO) == ErrorCode.NORMAL_OPERATION
    assert thread.set_target(ControlMode.ZEROING_DESCENT, far_off, ABS_ZERO, descent_velocity_mps=0.02,
                             descent_max_force_n=50.0) == ErrorCode.NORMAL_OPERATION


def test_invalid_control_mode_is_rejected_not_raised(hardware: HardwareHarness, caplog: Any) -> None:
    """set_target() with an unknown control mode returns ERROR_MOTOR_FAILURE (never raises) and keeps the old target."""
    from moteus_thread import MoteusThread
    thread = MoteusThread()
    before = thread._target
    assert thread.set_target(cast(ControlMode, "bogus"), ABS_ZERO, ABS_ZERO) == ErrorCode.ERROR_MOTOR_FAILURE
    assert thread._target is before
    assert "Invalid control mode" in caplog.text


def test_set_raw_target_skips_conversion_and_travel_check(hardware: HardwareHarness) -> None:
    """set_raw_target() stores the target as given, even outside the ball screw travel."""
    from moteus_thread import MoteusThread, MotorTarget
    thread = MoteusThread()
    target = MotorTarget(position=1e6, velocity=-1e3)
    thread.set_raw_target(target)
    assert thread._target is target


# -------------------- start / setup --------------------

def test_start_returns_normal_operation_and_uses_controller_id(hardware: HardwareHarness) -> None:
    """start() returns NORMAL_OPERATION once the controller is built, with CONTROLLER_ID by default."""
    from moteus_thread import MoteusThread, CONTROLLER_ID
    thread = MoteusThread()
    try:
        assert thread.start() == ErrorCode.NORMAL_OPERATION
        assert hardware.moteus_controller.controller_id == CONTROLLER_ID
    finally:
        thread.stop()
        thread._thread.join(timeout=1.0)


def test_start_times_out_with_init_failure(hardware: HardwareHarness, monkeypatch: pytest.MonkeyPatch) -> None:
    """start() returns ERROR_INIT_FAILURE if setup doesn't finish within its timeout."""
    import moteus
    from moteus_thread import MoteusThread
    release = threading.Event()
    real_controller = getattr(moteus, "Controller")

    def slow_controller(**kwargs: Any) -> Any:
        release.wait(timeout=2.0)
        return real_controller(**kwargs)
    monkeypatch.setattr(moteus, "Controller", slow_controller)

    thread = MoteusThread()
    try:
        assert thread.start(timeout=0.05) == ErrorCode.ERROR_INIT_FAILURE
    finally:
        thread.stop()
        release.set()
        thread._thread.join(timeout=1.0)


def test_raw_traffic_log_failure_is_not_fatal(hardware: HardwareHarness, caplog: Any) -> None:
    """If the raw traffic log can't be started (the fake moteus has no transport helpers), setup carries on without it
    and commands still flow."""
    import moteus_thread
    assert moteus_thread.RAW_TRAFFIC_LOG
    _start_motor()
    assert "Raw moteus traffic log not started" in caplog.text
    assert _wait_for(lambda: len(hardware.moteus_controller.commands) > 0)


def test_raw_traffic_log_transport_is_built_in_the_running_loop(hardware: HardwareHarness, monkeypatch: pytest.MonkeyPatch,
                                                                tmp_path: Path) -> None:
    """With RAW_TRAFFIC_LOG, the transport is built inside the thread's running loop, with --can-debug logging to
    RAW_TRAFFIC_LOG_DIR/moteus_raw_<timestamp>.log, and handed to the controller."""
    import moteus
    import moteus_thread
    monkeypatch.setattr(moteus_thread, "RAW_TRAFFIC_LOG_DIR", tmp_path)
    built: dict[str, Any] = {}
    transport = object()

    def make_transport_args(parser: argparse.ArgumentParser) -> None:
        parser.add_argument("--can-debug")

    def get_singleton_transport(args: argparse.Namespace) -> Any:
        built["loop_running"] = asyncio.get_running_loop().is_running()
        built["can_debug"] = args.can_debug
        return transport
    real_controller = getattr(moteus, "Controller")

    def recording_controller(**kwargs: Any) -> Any:
        built["transport"] = kwargs.get("transport")
        return real_controller(**kwargs)
    monkeypatch.setattr(moteus, "make_transport_args", make_transport_args, raising=False)
    monkeypatch.setattr(moteus, "get_singleton_transport", get_singleton_transport, raising=False)
    monkeypatch.setattr(moteus, "Controller", recording_controller)

    _start_motor()
    assert built["loop_running"]
    log_path = Path(built["can_debug"])
    assert log_path.parent == tmp_path and log_path.name.startswith("moteus_raw_") and log_path.suffix == ".log"
    assert built["transport"] is transport


# -------------------- command loop --------------------

def test_startup_stop_precedes_commands_and_clears_position_timeout(hardware: HardwareHarness,
                                                                    monkeypatch: pytest.MonkeyPatch) -> None:
    """The command loop sends a (queried) stop before its first command, clearing a latched position timeout, and
    sends no further stops while the motor follows commands."""
    from moteus_thread import MODE_POSITION, MODE_POSITION_TIMEOUT
    controller = hardware.moteus_controller
    controller.mode = MODE_POSITION_TIMEOUT  # left latched by a previous run
    calls: list[str] = []
    stop_kwargs: list[dict[str, Any]] = []
    real_stop = controller.set_stop
    real_position = controller.set_position

    async def set_stop(**kwargs: Any) -> None:
        calls.append("stop")
        stop_kwargs.append(kwargs)
        await real_stop(**kwargs)

    async def set_position(**kwargs: Any) -> Any:
        calls.append("position")
        return await real_position(**kwargs)
    monkeypatch.setattr(controller, "set_stop", set_stop)
    monkeypatch.setattr(controller, "set_position", set_position)

    motor = _start_motor()
    assert _wait_for(lambda: calls.count("position") >= 10)
    assert calls[0] == "stop"
    assert calls.count("stop") == 1
    assert stop_kwargs[0].get("query") is True
    assert motor.get_state().mode == MODE_POSITION
    assert motor.get_last_error() == ErrorCode.NORMAL_OPERATION


def test_stop_sequence_retries_then_carries_on(hardware: HardwareHarness, monkeypatch: pytest.MonkeyPatch,
                                               caplog: Any) -> None:
    """A failing stop is tried STOP_ATTEMPTS times (warnings, then an error on the last), then the command loop starts
    commanding anyway."""
    from moteus_thread import STOP_ATTEMPTS
    controller = hardware.moteus_controller
    attempts: list[int] = []

    async def failing_stop(**kwargs: Any) -> None:
        attempts.append(1)
        raise RuntimeError("stop lost")
    monkeypatch.setattr(controller, "set_stop", failing_stop)

    _start_motor()
    assert _wait_for(lambda: len(controller.commands) > 0)
    assert len(attempts) == STOP_ATTEMPTS
    stop_records = [r for r in caplog.records if "startup stop attempt" in r.getMessage()]
    assert [r.levelno for r in stop_records] == [logging.WARNING] * (STOP_ATTEMPTS - 1) + [logging.ERROR]
    assert f"{STOP_ATTEMPTS}/{STOP_ATTEMPTS}" in stop_records[-1].getMessage()


def test_stop_sequence_stops_retrying_once_one_succeeds(hardware: HardwareHarness, monkeypatch: pytest.MonkeyPatch,
                                                        caplog: Any) -> None:
    """A lost stop is retried, and the retries end at the first one that gets a reply."""
    caplog.set_level(logging.INFO)
    controller = hardware.moteus_controller
    attempts: list[int] = []
    real_stop = controller.set_stop

    async def flaky_stop(**kwargs: Any) -> None:
        attempts.append(1)
        if len(attempts) == 1:
            raise asyncio.TimeoutError()
        await real_stop(**kwargs)
    monkeypatch.setattr(controller, "set_stop", flaky_stop)

    _start_motor()
    assert _wait_for(lambda: len(controller.commands) > 0)
    assert len(attempts) == 2
    assert "startup stop attempt 1" in caplog.text and "no reply" in caplog.text
    assert "Moteus startup stop sent" in caplog.text


def test_lost_reply_times_out_as_a_lost_frame_and_is_resent(hardware: HardwareHarness,
                                                            monkeypatch: pytest.MonkeyPatch, caplog: Any) -> None:
    """A reply that never comes is given up on after REPLY_TIMEOUT_S, marked as a lost frame, and the loop keeps going
    and sends the target again."""
    controller = hardware.moteus_controller
    motor = _start_motor()
    assert _wait_for(lambda: len(controller.commands) > 0)
    real_position = controller.set_position

    async def no_reply(**kwargs: Any) -> Any:
        await asyncio.sleep(10.0)
    monkeypatch.setattr(controller, "set_position", no_reply)

    assert _wait_for(lambda: "no reply within" in caplog.text)
    assert motor._last_error == ErrorCode.ERROR_MOTOR_FAILURE
    assert motor._last_error_from_lost_frame

    sent: int = len(controller.commands)
    monkeypatch.setattr(controller, "set_position", real_position)
    assert _wait_for(lambda: len(controller.commands) > sent)
    assert _wait_for(lambda: motor._last_error == ErrorCode.NORMAL_OPERATION)


def test_target_is_passed_straight_through_and_resent_every_cycle(hardware: HardwareHarness) -> None:
    """Every MotorTarget value goes to set_position() unchanged (queried) on every cycle until replaced; a NaN
    accel_limit is left out of the command (None)."""
    from moteus_thread import MotorTarget
    controller = hardware.moteus_controller
    motor = _start_motor()
    target = MotorTarget(position=1.5, velocity=-0.25, kp_scale=0.8, kd_scale=0.6, feedforward_torque=0.05,
                         velocity_limit=4.0, maximum_torque=0.3, accel_limit=12.0)
    motor.set_raw_target(target)

    def matching() -> list[dict[str, Any]]:
        return [c for c in controller.commands if c.get("position") == 1.5]
    assert _wait_for(lambda: len(matching()) >= 3)
    expected: dict[str, Any] = dataclasses.asdict(target)
    expected["query"] = True
    for command in matching():
        assert command == expected

    motor.set_raw_target(dataclasses.replace(target, position=2.5, accel_limit=math.nan))
    assert _wait_for(lambda: any(c.get("position") == 2.5 for c in controller.commands))
    assert next(c for c in controller.commands if c.get("position") == 2.5)["accel_limit"] is None


def test_first_reply_starts_the_response_tolerance(hardware: HardwareHarness, monkeypatch: pytest.MonkeyPatch) -> None:
    """From the first reply the moteus gets MOTOR_RESPONSE_TOLERANCE_S to reach position mode before it's a motor
    failure."""
    from moteus_thread import MOTOR_RESPONSE_TOLERANCE_S
    controller = hardware.moteus_controller

    async def stop_keeps_mode(**kwargs: Any) -> None:
        pass
    monkeypatch.setattr(controller, "set_stop", stop_keeps_mode)
    controller.mode = 7  # neither stopped, position, fault nor position timeout: the fake keeps it

    motor = _start_motor()
    assert _wait_for(lambda: not motor.get_state().stale)
    assert motor._last_following_time > 0.0
    assert motor.get_last_error() == ErrorCode.NORMAL_OPERATION
    time.sleep(MOTOR_RESPONSE_TOLERANCE_S + 0.05)
    assert motor.get_last_error() == ErrorCode.ERROR_MOTOR_FAILURE


# -------------------- request_stop_sequence --------------------

def test_request_stop_sequence_resets_target_then_stops_next_cycle(hardware: HardwareHarness) -> None:
    """request_stop_sequence() resets the target to the startup default straight away and sends one stop on the next
    cycle; a target set right after the request is kept and commanded after the stop."""
    from moteus_thread import MotorTarget
    controller = hardware.moteus_controller
    motor = _start_motor()
    assert _wait_for(lambda: len(controller.commands) > 0)
    motor.set_raw_target(MotorTarget(position=1.0))
    stops_before: int = controller.stop_count

    motor.request_stop_sequence()
    assert _same_target(motor._target, MotorTarget())
    new_target = MotorTarget(position=2.0)
    motor.set_raw_target(new_target)

    assert _wait_for(lambda: controller.stop_count == stops_before + 1)
    assert _wait_for(lambda: any(c.get("position") == 2.0 for c in controller.commands))
    time.sleep(0.05)
    assert controller.stop_count == stops_before + 1
    assert motor._target is new_target


def test_request_during_a_reset_stop_gets_its_own_stop(hardware: HardwareHarness,
                                                       monkeypatch: pytest.MonkeyPatch) -> None:
    """A reset requested while the previous reset's stop is running gets its own stop on the next cycle."""
    controller = hardware.moteus_controller
    motor = _start_motor()
    assert _wait_for(lambda: len(controller.commands) > 0)
    real_stop = controller.set_stop
    stops: list[int] = []

    async def stop_that_requests_another(**kwargs: Any) -> None:
        stops.append(1)
        if len(stops) == 1:
            motor.request_stop_sequence()
        await real_stop(**kwargs)
    monkeypatch.setattr(controller, "set_stop", stop_that_requests_another)

    motor.request_stop_sequence()
    assert _wait_for(lambda: len(stops) >= 2)
    time.sleep(0.05)
    assert len(stops) == 2


# -------------------- state readers --------------------

def test_state_is_stale_until_the_first_reply_then_mirrors_replies(hardware: HardwareHarness) -> None:
    """get_state().stale is True before any reply; after, the state and its getters carry the reply's values, stamped
    with time.monotonic()."""
    from moteus_thread import MoteusThread
    assert MoteusThread().get_state().stale

    controller = hardware.moteus_controller
    controller.position = -4.25
    controller.voltage = 22.2
    motor = _start_motor()
    assert _wait_for(lambda: not motor.get_state().stale)
    state = motor.get_state()
    assert 0.0 < state.timestamp <= time.monotonic()
    assert motor.get_rotary_position() == -4.25
    assert motor.get_battery_voltage() == pytest.approx(22.2)


def test_get_states_since_is_empty_when_nothing_is_newer(hardware: HardwareHarness) -> None:
    """get_states_since() returns an empty list when no reply arrived after the given time."""
    motor = _start_motor()
    assert _wait_for(lambda: len(motor.get_states_since(0.0)) > 0)
    assert motor.get_states_since(time.monotonic() + 10.0) == []


# -------------------- get_last_error / _motor_status --------------------

def test_motor_status_does_not_log_but_get_last_error_logs_the_reason(hardware: HardwareHarness, caplog: Any) -> None:
    """_motor_status() doesn't log; get_last_error() logs its reason for a fault or not following commands."""
    from moteus_thread import MoteusThread, MODE_FAULT, MODE_POSITION, MOTOR_RESPONSE_TOLERANCE_S
    thread = MoteusThread()  # never started
    now: float = time.monotonic()
    thread._state = dataclasses.replace(thread._state, stale=False, timestamp=now, mode=MODE_FAULT, fault=33)
    thread._last_error = ErrorCode.NORMAL_OPERATION
    thread._last_following_time = now

    caplog.clear()
    assert thread._motor_status()[0] == ErrorCode.ERROR_MOTOR_FAILURE
    assert caplog.records == []
    assert thread.get_last_error() == ErrorCode.ERROR_MOTOR_FAILURE
    assert any(r.levelno == logging.ERROR and "fault code 33" in r.getMessage() for r in caplog.records)

    thread._state = dataclasses.replace(thread._state, mode=MODE_POSITION)
    thread._last_following_time = now - 2.0 * MOTOR_RESPONSE_TOLERANCE_S
    caplog.clear()
    assert thread.get_last_error() == ErrorCode.ERROR_MOTOR_FAILURE
    assert "not following commands" in caplog.text
