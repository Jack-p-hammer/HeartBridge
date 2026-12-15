"""Tests for stepper.py that pin the behavior its comments and docstrings describe.

The fake pigpio's waves finish instantly (wave_tx_at() reports nothing playing). Tests that need chunks still playing
monkeypatch wave_tx_at() to report a queued wave as playing.
"""
import math

import pytest

from Enums.error_codes import ErrorCode


def _play_first_queued_chunk(stepper, monkeypatch) -> None:
    """Make the fake daemon report the oldest queued chunk as playing, so nothing ever finishes"""
    monkeypatch.setattr(stepper._pi, "wave_tx_at",
                        lambda: stepper.chunk_queue[0][0] if stepper.chunk_queue else 9998)


def _record_chunk_steps(stepper, monkeypatch) -> list[int]:
    """Record the signed steps of every chunk queued from now on"""
    chunk_steps: list[int] = []
    real_queue_next_chunk = stepper.queue_next_chunk

    def recording_queue_next_chunk() -> ErrorCode:
        error: ErrorCode = real_queue_next_chunk()
        if error == ErrorCode.NORMAL_OPERATION:
            chunk_steps.append(stepper.chunk_queue[-1][1])
        return error

    monkeypatch.setattr(stepper, "queue_next_chunk", recording_queue_next_chunk)
    return chunk_steps


def _run_to_target(stepper) -> None:
    """Update until the steppers reach their target on the instantly finishing fake daemon"""
    for _ in range(10_000):
        assert stepper.update() == ErrorCode.NORMAL_OPERATION
        if stepper.at_target():
            return
    raise AssertionError("Steppers never reached the target")


# -------------------- init / enable / disable --------------------

@pytest.mark.parametrize("active_low, enable_level", [(False, 1), (True, 0)])
def test_init_steppers_sets_pins_enables_drivers_and_resets_state(hardware, monkeypatch, active_low, enable_level):
    """init_steppers(): STEP/DIR/SLEEP outputs, STEP low, DIR down, drivers enabled per STEPPER_SLEEP_ACTIVE_LOW,
    and the position (startup is home), target, rate, queue and extended count all reset."""
    import pigpio
    import stepper
    monkeypatch.setattr(stepper, "STEPPER_SLEEP_ACTIVE_LOW", active_low)
    stepper.position_steps = 5
    stepper.target_steps = 7
    stepper.rate_steps_per_s = 3.0
    stepper.chunk_queue = [(0, 1)]
    stepper.extended_steps = 9

    assert stepper.init_steppers(hardware.pi) == ErrorCode.NORMAL_OPERATION

    for pin in (stepper.STEPPER_STEP_PIN, stepper.STEPPER_DIR_PIN, stepper.STEPPER_SLEEP_PIN):
        assert hardware.pi.modes[pin] == pigpio.OUTPUT
    assert (stepper.STEPPER_STEP_PIN, 0) in hardware.pi.writes
    assert (stepper.STEPPER_DIR_PIN, stepper.STEPPER_DIR_DOWN_LEVEL) in hardware.pi.writes
    assert (stepper.STEPPER_SLEEP_PIN, enable_level) in hardware.pi.writes
    assert (stepper.position_steps, stepper.target_steps, stepper.rate_steps_per_s) == (0, 0, 0.0)
    assert stepper.chunk_queue == [] and stepper.extended_steps == 0
    assert stepper.get_position() == 0.0 and stepper.get_setpoint() == 0.0


@pytest.mark.parametrize("active_low", [False, True])
def test_enable_and_disable_steppers_drive_the_sleep_pin(hardware, monkeypatch, active_low):
    """enable_steppers()/disable_steppers() take the SLEEP pin active/inactive, honoring STEPPER_SLEEP_ACTIVE_LOW."""
    import stepper
    monkeypatch.setattr(stepper, "STEPPER_SLEEP_ACTIVE_LOW", active_low)
    stepper.init_steppers(hardware.pi)
    enable_level: int = 0 if active_low else 1

    assert stepper.disable_steppers() == ErrorCode.NORMAL_OPERATION
    assert hardware.pi.writes[-1] == (stepper.STEPPER_SLEEP_PIN, 1 - enable_level)
    assert stepper.enable_steppers() == ErrorCode.NORMAL_OPERATION
    assert hardware.pi.writes[-1] == (stepper.STEPPER_SLEEP_PIN, enable_level)


@pytest.mark.parametrize("fn_name, log_text", [
    ("enable_steppers", "Failed to enable stepper drivers"),
    ("disable_steppers", "Failed to disable stepper drivers"),
])
def test_enable_and_disable_steppers_report_pigpio_failure(hardware, caplog, fn_name, log_text):
    """A pigpio failure in enable_steppers()/disable_steppers() is a motor failure, not an exception."""
    import stepper
    stepper.init_steppers(hardware.pi)
    hardware.pi.raise_on_write = RuntimeError("daemon gone")

    assert getattr(stepper, fn_name)() == ErrorCode.ERROR_MOTOR_FAILURE
    assert log_text in caplog.text


# -------------------- set_target / queueing --------------------

def test_set_target_is_only_picked_up_on_next_update(hardware):
    """set_target() only stores the setpoint; no steps are queued until update()."""
    import stepper
    stepper.init_steppers(hardware.pi)

    assert stepper.set_target(0.5 * stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    assert stepper.chunk_queue == [] and getattr(hardware.pi, "sent_waves", []) == []
    assert stepper.get_setpoint() == pytest.approx(0.5 * stepper.LEAD_SCREW_TRAVEL_M, abs=1.0 / stepper.STEPS_PER_M)

    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    assert stepper.chunk_queue


@pytest.mark.parametrize("position_m, velocity_mps", [("deep", 0.04), (0.01, None)])
def test_set_target_rejects_values_that_are_not_numbers(hardware, caplog, position_m, velocity_mps):
    """A target that can't be compared (e.g. not a number) is a motor failure, not an exception."""
    import stepper
    stepper.init_steppers(hardware.pi)

    assert stepper.set_target(position_m, velocity_mps) == ErrorCode.ERROR_MOTOR_FAILURE
    assert "Stepper target could not be checked" in caplog.text
    assert stepper.get_setpoint() == 0.0


def test_update_keeps_chunk_queue_depth_chunks_queued(hardware, monkeypatch):
    """update() tops the queue up to CHUNK_QUEUE_DEPTH chunks and no further while they're still playing."""
    import stepper
    monkeypatch.setattr(stepper, "CHUNK_QUEUE_DEPTH", 3)
    stepper.init_steppers(hardware.pi)
    _play_first_queued_chunk(stepper, monkeypatch)
    assert stepper.set_target(stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION

    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    assert len(stepper.chunk_queue) == 3
    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    assert len(stepper.chunk_queue) == 3
    assert len(hardware.pi.sent_waves) == 3


def test_steps_are_counted_only_once_their_chunk_has_finished(hardware, monkeypatch):
    """position_steps (get_position()) only counts chunks that have finished playing, not ones queued or playing."""
    import stepper
    stepper.init_steppers(hardware.pi)
    _play_first_queued_chunk(stepper, monkeypatch)
    assert stepper.set_target(stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION

    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    assert stepper.position_steps == 0 and stepper.get_position() == 0.0

    first_steps: int = stepper.chunk_queue[0][1]
    second_id: int = stepper.chunk_queue[1][0]
    monkeypatch.setattr(hardware.pi, "wave_tx_at", lambda: second_id)  # first chunk finished, second playing
    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    assert stepper.position_steps == first_steps


def test_finished_steps_are_counted_even_if_deleting_their_waveform_fails(hardware, monkeypatch):
    """Finished chunks are counted into the position before their waveforms are deleted."""
    import stepper
    stepper.init_steppers(hardware.pi)
    stepper.chunk_queue = [(0, 4)]  # finished (fake daemon reports nothing playing)

    def daemon_gone(wave_id: int) -> None:
        raise RuntimeError("daemon gone")

    monkeypatch.setattr(hardware.pi, "wave_delete", daemon_gone)
    assert stepper.update() == ErrorCode.ERROR_MOTOR_FAILURE
    assert stepper.position_steps == 4


def test_queued_steps_stay_between_position_and_setpoint(hardware, monkeypatch):
    """While chunks play, the carriage (anywhere up to the end of the queued chunks) stays between get_position()
    and get_setpoint(): chunks are never queued past the setpoint, in either direction."""
    import stepper
    stepper.init_steppers(hardware.pi)

    for target_m in (0.7 * stepper.LEAD_SCREW_TRAVEL_M, 0.2 * stepper.LEAD_SCREW_TRAVEL_M):
        assert stepper.set_target(target_m, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
        for _ in range(10_000):
            assert stepper.update() == ErrorCode.NORMAL_OPERATION
            low, high = sorted((stepper.position_steps, stepper.target_steps))
            assert low <= stepper.queued_end_steps() <= high
            if stepper.at_target():
                break
        assert stepper.position_steps == stepper.target_steps


def test_setpoint_moved_back_behind_queued_chunks_is_reached_after_they_play(hardware, monkeypatch):
    """Moving the setpoint back behind queued chunks leaves them queued past it (they can't be cancelled), then the
    steppers come back to the new setpoint."""
    import stepper
    stepper.init_steppers(hardware.pi)
    _play_first_queued_chunk(stepper, monkeypatch)
    assert stepper.set_target(stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    queued_end: int = stepper.queued_end_steps()

    assert stepper.set_target(0.0, stepper.RETRACT_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    assert stepper.queued_end_steps() == queued_end > stepper.target_steps

    monkeypatch.setattr(hardware.pi, "wave_tx_at", lambda: 9998)  # everything finishes from here
    _run_to_target(stepper)
    assert stepper.position_steps == 0


def test_rate_is_zero_once_the_queue_ends_at_the_target(hardware, monkeypatch):
    """rate_steps_per_s is the signed rate of the last queued chunk, and 0 once the queue ends at the target."""
    import stepper
    stepper.init_steppers(hardware.pi)
    assert stepper.set_target(stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    assert stepper.rate_steps_per_s > 0.0
    _run_to_target(stepper)
    assert stepper.rate_steps_per_s == 0.0

    assert stepper.set_target(0.0, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    assert stepper.rate_steps_per_s < 0.0
    _run_to_target(stepper)
    assert stepper.rate_steps_per_s == 0.0


# -------------------- ramp --------------------

def test_chunks_respect_velocity_acceleration_and_stopping_limits(hardware, monkeypatch):
    """Each chunk's rate is at most the velocity limit, at most one chunk of acceleration above the last, and slow
    enough to still stop at the target; the chunks add up to exactly the target."""
    import stepper
    stepper.init_steppers(hardware.pi)
    chunk_steps = _record_chunk_steps(stepper, monkeypatch)
    velocity_mps: float = 0.05
    target_steps: int = round(stepper.LEAD_SCREW_TRAVEL_M * stepper.STEPS_PER_M)
    accel_steps_per_s2: float = stepper.STEPPER_ACCEL_MPS2 * stepper.STEPS_PER_M
    dt: float = stepper.CHUNK_DURATION_S

    assert stepper.set_target(stepper.LEAD_SCREW_TRAVEL_M, velocity_mps) == ErrorCode.NORMAL_OPERATION
    _run_to_target(stepper)

    assert sum(chunk_steps) == target_steps
    assert max(chunk_steps) == int(velocity_mps * stepper.STEPS_PER_M * dt)  # reaches, but never passes, the limit
    previous: int = 0
    queued: int = 0
    for steps in chunk_steps:
        assert steps <= previous + math.ceil(accel_steps_per_s2 * dt * dt)
        assert steps <= max(1, int(math.sqrt(2 * accel_steps_per_s2 * (target_steps - queued)) * dt))
        previous = steps
        queued += steps


def test_first_chunk_from_rest_takes_at_least_one_step(hardware, monkeypatch):
    """A chunk always takes at least one step, so the ramp can start from rest even if the acceleration would round
    the first chunk down to zero steps."""
    import stepper
    monkeypatch.setattr(stepper, "STEPPER_ACCEL_MPS2", 1e-6)
    stepper.init_steppers(hardware.pi)
    chunk_steps = _record_chunk_steps(stepper, monkeypatch)

    assert stepper.set_target(stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    assert chunk_steps[0] == 1


def test_reversal_ramps_up_from_zero_in_the_new_direction(hardware, monkeypatch):
    """Reversing direction starts the new direction's ramp from zero rather than carrying the old speed over."""
    import stepper
    stepper.init_steppers(hardware.pi)
    chunk_steps = _record_chunk_steps(stepper, monkeypatch)
    velocity_mps: float = 0.05
    cruise_steps: int = int(velocity_mps * stepper.STEPS_PER_M * stepper.CHUNK_DURATION_S)
    assert stepper.set_target(stepper.LEAD_SCREW_TRAVEL_M, velocity_mps) == ErrorCode.NORMAL_OPERATION
    for _ in range(100):
        assert stepper.update() == ErrorCode.NORMAL_OPERATION
        if chunk_steps[-1] == cruise_steps:
            break
    assert chunk_steps[-1] == cruise_steps

    assert stepper.set_target(0.0, velocity_mps) == ErrorCode.NORMAL_OPERATION
    num_down_chunks: int = len(chunk_steps)
    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    first_up: int = chunk_steps[num_down_chunks]
    one_chunk_of_accel: int = int(stepper.STEPPER_ACCEL_MPS2 * stepper.STEPS_PER_M * stepper.CHUNK_DURATION_S ** 2)
    assert -max(1, one_chunk_of_accel) <= first_up < 0


def test_chunk_waveform_sets_dir_and_step_timing(hardware, monkeypatch):
    """Each chunk sets DIR in its own waveform (DIR_SETUP_US before the first step) rather than writing the pin, and
    every STEP pulse is high for STEP_PULSE_HIGH_US."""
    import stepper
    stepper.init_steppers(hardware.pi)
    writes_after_init: int = len(hardware.pi.writes)
    waveforms: list[list[tuple[int, int, int]]] = []
    real_wave_add_generic = hardware.pi.wave_add_generic
    monkeypatch.setattr(hardware.pi, "wave_add_generic",
                        lambda pulses: waveforms.append(list(pulses)) or real_wave_add_generic(pulses))
    dir_mask: int = 1 << stepper.STEPPER_DIR_PIN
    step_mask: int = 1 << stepper.STEPPER_STEP_PIN
    down_on_off: tuple[int, int] = (dir_mask, 0) if stepper.STEPPER_DIR_DOWN_LEVEL else (0, dir_mask)

    for target_m, dir_on_off in ((0.5 * stepper.LEAD_SCREW_TRAVEL_M, down_on_off), (0.0, down_on_off[::-1])):
        waveforms.clear()
        assert stepper.set_target(target_m, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
        assert stepper.update() == ErrorCode.NORMAL_OPERATION
        for pulses in waveforms:
            assert pulses[0] == (*dir_on_off, stepper.DIR_SETUP_US)
            highs = pulses[1::2]
            assert highs and all(pulse == (step_mask, 0, stepper.STEP_PULSE_HIGH_US) for pulse in highs)

    assert len(hardware.pi.writes) == writes_after_init  # DIR (or anything else) never written directly


# -------------------- halt / at_target / extended steps --------------------

def test_halt_stops_where_the_queued_chunks_end(hardware, monkeypatch):
    """halt() moves the setpoint to the end of the queued chunks (at most CHUNK_QUEUE_DEPTH chunks away), zeroes the
    rate, and no further chunks are queued."""
    import stepper
    stepper.init_steppers(hardware.pi)
    _play_first_queued_chunk(stepper, monkeypatch)
    assert stepper.set_target(stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    assert stepper.update() == ErrorCode.NORMAL_OPERATION
    queued_end: int = stepper.queued_end_steps()
    num_sent: int = len(hardware.pi.sent_waves)

    stepper.halt()
    assert stepper.target_steps == queued_end
    assert len(stepper.chunk_queue) <= stepper.CHUNK_QUEUE_DEPTH
    assert stepper.rate_steps_per_s == 0.0

    monkeypatch.setattr(hardware.pi, "wave_tx_at", lambda: 9998)
    _run_to_target(stepper)
    assert len(hardware.pi.sent_waves) == num_sent
    assert stepper.position_steps == queued_end


def test_at_target_waits_for_queued_chunks_to_play(hardware, monkeypatch):
    """at_target() is False while any chunk is still queued, even if the position already equals the target."""
    import stepper
    stepper.init_steppers(hardware.pi)
    assert stepper.at_target()

    stepper.chunk_queue = [(0, 0)]
    _play_first_queued_chunk(stepper, monkeypatch)
    assert stepper.position_steps == stepper.target_steps
    assert not stepper.at_target()


def test_extended_steps_count_when_queued_not_when_played(hardware, monkeypatch):
    """Downward steps count towards get_extended_distance() as soon as their chunk is queued."""
    import stepper
    stepper.init_steppers(hardware.pi)
    _play_first_queued_chunk(stepper, monkeypatch)
    assert stepper.set_target(stepper.LEAD_SCREW_TRAVEL_M, stepper.ZEROING_VELOCITY_MPS) == ErrorCode.NORMAL_OPERATION
    assert stepper.update() == ErrorCode.NORMAL_OPERATION

    assert stepper.position_steps == 0
    assert stepper.extended_steps == stepper.queued_end_steps() > 0
    assert stepper.get_extended_distance() == pytest.approx(stepper.extended_steps / stepper.STEPS_PER_M)


# -------------------- constants --------------------

def test_chunk_queue_outlasts_a_main_loop_tick(hardware, monkeypatch):
    """CHUNK_DURATION_S * CHUNK_QUEUE_DEPTH exceeds main.py's LOOP_TICK_SEC, so the queue doesn't run dry between
    ticks."""
    from conftest import install_fake_main_modules
    install_fake_main_modules(monkeypatch)
    import main
    import stepper

    assert stepper.CHUNK_DURATION_S * stepper.CHUNK_QUEUE_DEPTH > main.LOOP_TICK_SEC
