"""Tests for sensing.py: sensor init, reading/validation, zeroing, and battery check.

Most tests here pass a lightweight _FakeMotorController directly into
init_sensing() (conftest.py) instead of going through actuation.init_motor() and
the real MoteusThread. sensing.py only ever calls get_rotary_position()/
get_battery_voltage() on whatever object it's given, so this is equivalent
from sensing.py's point of view, and avoids the real MoteusThread's
background command-loop thread (and the small sleep needed for its state to
catch up) entirely. Exactly one test (test_init_sensors_integrates_with_real_
motor_controller) exercises the real actuation.init_motor() -> MoteusThread
path end to end, to prove the wiring genuinely works.
"""
from typing import TYPE_CHECKING, cast

import pytest

from Enums.error_codes import ErrorCode
from Enums.control_modes import ControlMode
from conftest import init_sensing

if TYPE_CHECKING:
    # Only needed for the cast() below -- importing the real module here would
    # pull in the real `moteus` package at test-collection time for no reason.
    from moteus_thread import MoteusThread


class _FakeMotorController:
    """Minimal stand-in for a MoteusThread, for tests that only need
    get_rotary_position()/get_battery_voltage() and don't care about the
    real motor command loop.
    """

    def __init__(self, position=0.0, voltage=24.0, raise_on_battery=None, raise_on_position=None):
        self.position = position
        self.voltage = voltage
        self.raise_on_battery = raise_on_battery
        self.raise_on_position = raise_on_position
        self.states: list = []  # MotorState replies, oldest first, for get_states_since()

    def get_states_since(self, timestamp):
        return [state for state in self.states if state.timestamp > timestamp]

    def get_rotary_position(self):
        if self.raise_on_position is not None:
            raise self.raise_on_position
        return self.position

    def get_battery_voltage(self):
        if self.raise_on_battery is not None:
            raise self.raise_on_battery
        return self.voltage


def _fake_controller(position=0.0, voltage=24.0, raise_on_battery=None) -> "MoteusThread":
    """Build a _FakeMotorController, typed as a MoteusThread for callers.

    sensing.init_sensors() is annotated to take a real MoteusThread; a duck-
    typed fake satisfies it at runtime but not for a nominal type checker
    like pyright, so this cast documents that the mismatch is intentional
    rather than sprinkling `# type: ignore` across every call site.
    """
    return cast("MoteusThread", _FakeMotorController(position, voltage, raise_on_battery))


# -------------------- init_sensors: failure paths --------------------

def test_init_sensors_fails_when_i2c_unavailable(hardware):
    hardware.i2c_connect_error = RuntimeError("i2c bus unavailable")
    import sensing

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.ERROR_INIT_FAILURE


def test_init_sensors_fails_when_imu_unavailable(hardware):
    hardware.imu_connect_error = RuntimeError("IMU not responding")
    import sensing

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.ERROR_INIT_FAILURE


def test_init_sensors_fails_when_rotary_encoder_unreadable(hardware, caplog):
    """The rotary encoder read for its absolute zero raising is an init failure, not an exception."""
    import sensing
    controller = _FakeMotorController(raise_on_position=RuntimeError("comm lost"))

    assert init_sensing(sensing, cast("MoteusThread", controller), hardware) == ErrorCode.ERROR_INIT_FAILURE
    assert "Rotary encoder absolute zeroing failed" in caplog.text


# -------------------- init_sensors: happy path --------------------

def test_init_sensors_captures_absolute_zero_position(hardware):
    """Startup should snapshot the rotary reading as both the absolute zero and the (not yet zeroed) zero."""
    import sensing

    error = init_sensing(sensing, _fake_controller(position=0.25), hardware)

    assert error == ErrorCode.NORMAL_OPERATION
    assert sensing.rotary_absolute_zero_position == 0.25
    assert sensing.rotary_zero_position == 0.25


def test_init_sensors_ignores_deprecated_tof_and_force_sensors(hardware):
    """The ToF sensor and the force sensor's ADC are DEPRICATED: init succeeds with neither present, and never
    reads the ADC."""
    hardware.tof_connect_error = RuntimeError("ToF sensor not responding")
    hardware.tof.raise_on_read = RuntimeError("device not found")
    hardware.i2c.raise_on_read = TimeoutError("i2c bus timeout")  # only the ADC reads the bus directly
    import sensing

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.NORMAL_OPERATION
    assert hardware.i2c.reads == []


# -------------------- init_sensors: IMU zeroing --------------------

def test_init_sensors_records_imu_zero_vector_for_a_tilted_board(hardware):
    """The at-rest reading's direction becomes imu_zero_vector, whatever axis the board has gravity along."""
    hardware.imu.acceleration = (0.0, 6.0, 8.0)  # 10 m/s^2, within 5% of 9.81
    import sensing

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.NORMAL_OPERATION
    assert sensing.imu_zero_vector == pytest.approx((0.0, 0.6, 0.8))


@pytest.mark.parametrize("accel", [
    (0.0, 0.0, 9.81 * 1.06),    # too strong
    (0.0, 0.0, 9.81 * 0.94),    # too weak
    (0.0, 0.0, 0.0),            # no reading yet
    (float("nan"), 0.0, 9.81),
])
def test_init_sensors_fails_when_imu_not_reading_gravity(hardware, caplog, accel):
    """At rest the IMU must read gravity to within 5%, otherwise init fails and the zero vector isn't changed."""
    hardware.imu.acceleration = accel
    import sensing
    sensing.imu_zero_vector = (1.0, 0.0, 0.0)

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.ERROR_INIT_FAILURE
    assert "IMU zeroing failed" in caplog.text
    assert sensing.imu_zero_vector == (1.0, 0.0, 0.0)


def test_init_sensors_averages_imu_zero_samples_one_per_report(hardware, monkeypatch):
    """IMU zeroing averages IMU_ZERO_SAMPLES reads, one report interval apart, so a single noisy read outside the
    tolerance doesn't fail init."""
    import sensing
    monkeypatch.setattr(sensing, "IMU_ZERO_SAMPLES", 3)
    samples = iter([(0.0, 0.0, 9.0), (0.0, 0.3, 10.62), (0.0, 0.0, 9.81)])  # first one is 8% low
    monkeypatch.setattr(sensing, "read_IMU", lambda: next(samples))
    sleeps: list[float] = []
    monkeypatch.setattr(sensing.time, "sleep", sleeps.append)

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.NORMAL_OPERATION
    assert sleeps == [sensing.IMU_REPORT_INTERVAL_US / 1e6] * 3
    average = (0.0, 0.1, 9.81)
    magnitude = sum(value * value for value in average) ** 0.5
    assert sensing.imu_zero_vector == pytest.approx(tuple(value / magnitude for value in average))


@pytest.mark.parametrize("raise_on_read, accel", [
    (RuntimeError("device not found"), (0.0, 0.0, 9.81)),
    (None, None),
])
def test_init_sensors_fails_when_imu_zeroing_read_fails(hardware, caplog, raise_on_read, accel):
    """An IMU read raising or returning None while zeroing is an init failure, not an exception."""
    hardware.imu.raise_on_read = raise_on_read
    hardware.imu.acceleration = accel
    import sensing

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.ERROR_INIT_FAILURE
    assert "IMU zeroing failed" in caplog.text


def test_init_sensors_integrates_with_real_motor_controller(hardware):
    """End-to-end check through the real actuation.init_motor() -> MoteusThread path.

    MoteusThread updates its state from a background command-loop thread, so
    a short sleep is needed after configuring the fake low-level controller
    for that state to actually propagate before init_sensors() reads it.
    """
    import time
    import actuation
    import sensing

    actuation.init_motor()
    hardware.moteus_controller.position = 0.5
    time.sleep(0.05)

    error = init_sensing(sensing, actuation.get_motor_controller(), hardware)

    assert error == ErrorCode.NORMAL_OPERATION
    assert sensing.rotary_absolute_zero_position == pytest.approx(0.5)


# -------------------- individual sensor reads --------------------

def test_read_imu_returns_configured_acceleration(hardware):
    hardware.imu.acceleration = (1.0, 2.0, 3.0)
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)

    assert sensing.read_IMU() == (1.0, 2.0, 3.0)


# -------------------- read_sensors: validation --------------------

@pytest.mark.parametrize("control_mode", [ControlMode.ZEROING, ControlMode.COMPRESSIONS, ControlMode.PAUSE_RETRACT])
def test_read_sensors_normal_operation_within_limits(hardware, control_mode):
    """Default harness state (0 position, 9.81 accel, no chest contact) is within every limit."""
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)

    assert sensing.read_sensors(control_mode) == ErrorCode.NORMAL_OPERATION


def test_read_sensors_detects_zeroing_finished(hardware, monkeypatch):
    """Chest contact should report ZEROING_FINISHED during a zeroing read."""
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)
    monkeypatch.setattr(sensing, "_chest_contact_detected", lambda: True)

    assert sensing.read_sensors(ControlMode.ZEROING) == ErrorCode.ZEROING_FINISHED


@pytest.mark.parametrize("control_mode", [ControlMode.COMPRESSIONS, ControlMode.PAUSE_RETRACT])
def test_read_sensors_ignores_chest_contact_outside_zeroing(hardware, monkeypatch, control_mode):
    """The plunger is on the chest throughout compressions, so contact only finishes zeroing, nothing else."""
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)
    monkeypatch.setattr(sensing, "_chest_contact_detected", lambda: True)

    assert sensing.read_sensors(control_mode) == ErrorCode.NORMAL_OPERATION


# -------------------- chest contact detection (motor current) --------------------

SAMPLE_PERIOD_S = 0.01  # 100 Hz, moteus_thread.COMMAND_RATE_HZ


def _contact_rig(hardware, monkeypatch, settle_s=0.1, baseline_s=0.1, threshold_a=0.5, spike_samples=3):
    """Sensing with a fake motor controller whose replies a test appends, and contact detection started.

    The detection constants are set here (not left at their defaults) so the tests check the logic against whatever
    values they're given. Returns the fake controller and a function that appends replies with the given |q current|s,
    SAMPLE_PERIOD_S apart, continuing from the last one. The first lands half a period after the descent starts, so no
    sample ever falls on a window edge: _samples_for(window) samples fill a window exactly."""
    import sensing
    from moteus_thread import MotorState
    monkeypatch.setattr(sensing, "ZEROING_SETTLE_SEC", settle_s)
    monkeypatch.setattr(sensing, "ZEROING_BASELINE_SEC", baseline_s)
    monkeypatch.setattr(sensing, "ZEROING_CURRENT_THRESHOLD_A", threshold_a)
    monkeypatch.setattr(sensing, "ZEROING_SPIKE_SAMPLES", spike_samples)
    controller = _FakeMotorController()
    init_sensing(sensing, cast("MoteusThread", controller), hardware)
    sensing.init_contact_detection()
    clock = {"t": sensing._descent_start_time - 0.5 * SAMPLE_PERIOD_S}

    def add_samples(*currents_a, sign=-1.0):
        for current_a in currents_a:
            clock["t"] += SAMPLE_PERIOD_S
            controller.states.append(MotorState(mode=10, fault=0, position=0.0, velocity=0.0, voltage=24.0,
                                                q_current=sign * current_a, stale=False, timestamp=clock["t"]))

    return sensing, controller, add_samples


def _samples_for(duration_s: float) -> int:
    """Samples in a window of this duration (windows are whole numbers of sample periods here)"""
    return round(duration_s / SAMPLE_PERIOD_S)


def test_chest_contact_not_detected_before_detection_starts(hardware):
    """Outside the descent (before init_contact_detection() or after reset_contact_detection()), nothing counts as contact,
    however high the current."""
    import sensing
    from moteus_thread import MotorState
    controller = _FakeMotorController()
    init_sensing(sensing, cast("MoteusThread", controller), hardware)
    controller.states = [MotorState(mode=10, fault=0, position=0.0, velocity=0.0, voltage=24.0, q_current=100.0,
                                    stale=False, timestamp=1e9)]

    assert sensing._chest_contact_detected() is False
    assert sensing.read_sensors(ControlMode.ZEROING) == ErrorCode.NORMAL_OPERATION
    sensing.init_contact_detection()
    sensing.reset_contact_detection()
    assert sensing._chest_contact_detected() is False


@pytest.mark.parametrize("threshold_a", [0.3, 0.5, 1.0, 2.5])
@pytest.mark.parametrize("spike_samples", [1, 3, 5])
def test_chest_contact_needs_spike_samples_in_a_row_over_threshold(hardware, monkeypatch, threshold_a, spike_samples):
    """Contact is ZEROING_SPIKE_SAMPLES samples in a row more than ZEROING_CURRENT_THRESHOLD_A over the baseline:
    one sample fewer isn't enough, a sample at or under the threshold restarts the count, and current right at the
    threshold doesn't count."""
    sensing, _, add_samples = _contact_rig(hardware, monkeypatch, threshold_a=threshold_a, spike_samples=spike_samples)
    baseline_a = 2.0
    add_samples(*[0.0] * _samples_for(sensing.ZEROING_SETTLE_SEC))  # ignored, settling
    add_samples(*[baseline_a] * _samples_for(sensing.ZEROING_BASELINE_SEC))

    spike_a = baseline_a + threshold_a + 0.05
    add_samples(*[spike_a] * (spike_samples - 1), baseline_a + threshold_a)  # one short, then exactly at the threshold
    assert sensing._chest_contact_detected() is False

    add_samples(*[spike_a] * (spike_samples - 1))
    assert sensing._chest_contact_detected() is False  # the count restarted
    add_samples(spike_a)
    assert sensing._chest_contact_detected() is True


@pytest.mark.parametrize("settle_s, baseline_s", [(0.05, 0.05), (0.1, 0.2), (0.5, 0.5)])
def test_chest_contact_ignores_settling_and_compares_to_baseline_average(hardware, monkeypatch, settle_s, baseline_s):
    """A current spike while the motor settles isn't contact, and the baseline is the average |q current| (either
    sign) over the baseline window, not just its last sample."""
    sensing, _, add_samples = _contact_rig(hardware, monkeypatch, settle_s=settle_s, baseline_s=baseline_s,
                                           threshold_a=0.5, spike_samples=2)
    add_samples(*[50.0] * _samples_for(settle_s))  # acceleration transient
    assert sensing._chest_contact_detected() is False

    # Alternating 1 A and 3 A, positive this time (the others are negative): the baseline is their average, which
    # neither the first (1 A) nor the last (1 A or 3 A) sample alone would give
    baseline_samples = [1.0 if i % 2 == 0 else 3.0 for i in range(_samples_for(baseline_s))]
    average_a = sum(baseline_samples) / len(baseline_samples)
    add_samples(*baseline_samples, sign=+1.0)
    add_samples(average_a + 0.4, average_a + 0.4)  # under the 0.5 A threshold
    assert sensing._chest_contact_detected() is False
    add_samples(average_a + 0.6, average_a + 0.6)
    assert sensing._chest_contact_detected() is True


def test_chest_contact_uses_every_sample_since_the_last_read(hardware, monkeypatch):
    """The main loop reads less often than the moteus replies, so all the samples since the last read are checked,
    not just the newest: a spike that's over by the time of the read still counts."""
    sensing, _, add_samples = _contact_rig(hardware, monkeypatch, threshold_a=0.5, spike_samples=3)
    add_samples(*[0.0] * _samples_for(sensing.ZEROING_SETTLE_SEC))
    add_samples(*[1.0] * _samples_for(sensing.ZEROING_BASELINE_SEC))
    assert sensing._chest_contact_detected() is False

    add_samples(5.0, 5.0, 5.0, 1.0, 1.0)  # spike already over by the next read

    assert sensing._chest_contact_detected() is True


def test_chest_contact_only_counts_samples_after_detection_starts(hardware, monkeypatch):
    """Replies from before init_contact_detection() (e.g. the end of an earlier descent) don't count."""
    sensing, controller, add_samples = _contact_rig(hardware, monkeypatch, spike_samples=1)
    from moteus_thread import MotorState
    controller.states = [MotorState(mode=10, fault=0, position=0.0, velocity=0.0, voltage=24.0, q_current=100.0,
                                    stale=False, timestamp=sensing._descent_start_time - t) for t in (0.3, 0.2, 0.1)]

    assert sensing._chest_contact_detected() is False
    assert sensing._baseline_count == 0


def test_chest_contact_never_detected_without_a_baseline(hardware, monkeypatch):
    """No replies during the baseline window means nothing to compare against, so no contact (the motor not
    replying is reported as a motor failure instead)."""
    sensing, _, add_samples = _contact_rig(hardware, monkeypatch, spike_samples=1)
    add_samples(*[0.0] * _samples_for(sensing.ZEROING_SETTLE_SEC))
    sensing._chest_contact_detected()
    sensing._descent_start_time -= 10.0  # the next samples land well after the baseline window

    add_samples(100.0, 100.0)

    assert sensing._chest_contact_detected() is False


def test_chest_contact_stays_latched_until_detection_restarts(hardware, monkeypatch):
    """Once seen, contact stays reported (zero_position() reads the sensors again right after zeroing finishes),
    until the next zeroing starts detection over."""
    sensing, controller, add_samples = _contact_rig(hardware, monkeypatch, spike_samples=1)
    add_samples(*[0.0] * _samples_for(sensing.ZEROING_SETTLE_SEC))
    add_samples(*[1.0] * _samples_for(sensing.ZEROING_BASELINE_SEC))
    add_samples(5.0)
    assert sensing._chest_contact_detected() is True

    controller.states.clear()  # no new samples at all
    assert sensing._chest_contact_detected() is True
    assert sensing.read_sensors(ControlMode.ZEROING) == ErrorCode.ZEROING_FINISHED
    assert sensing.zero_position() == ErrorCode.NORMAL_OPERATION

    sensing.init_contact_detection()
    assert sensing._chest_contact_detected() is False


def test_read_sensors_ignores_deprecated_tof_and_force_sensors(hardware):
    """The DEPRICATED ToF and force sensors are never read: both failing doesn't affect read_sensors()."""
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)
    hardware.tof.raise_on_read = RuntimeError("device not found")
    hardware.i2c.raise_on_read = TimeoutError("i2c bus timeout")

    for control_mode in (ControlMode.ZEROING, ControlMode.COMPRESSIONS, ControlMode.PAUSE_RETRACT):
        assert sensing.read_sensors(control_mode) == ErrorCode.NORMAL_OPERATION
    assert hardware.i2c.reads == []


def test_read_sensors_accel_within_tolerance_is_normal_operation(hardware):
    """IMU shift detection: an orientation within the tolerance band is not a fault."""
    hardware.imu.acceleration = (0.0, 0.0, 9.0)  # under the 9.81 compression limit
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.NORMAL_OPERATION


def test_read_sensors_detects_accel_over_limit(hardware, monkeypatch):
    """IMU shift detection: an orientation beyond the tolerance band is a kneel
    failure specifically, not the generic ERROR_SENSOR_FAILURE (contrast with
    test_read_sensors_detects_imu_disconnect_mid_operation below, a non-kneel failure)."""
    hardware.imu.acceleration = (0.0, 0.0, 20.0)  # exceeds the 9.81 compression limit
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware)

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.ERROR_IMU_KNEEL_FAILURE


def test_read_sensors_chest_contact_outranks_kneel_failure_like_before(hardware, monkeypatch):
    """Same precedence the force sensor had: a zeroing read with chest contact reports ZEROING_FINISHED even
    if the IMU is out of range. Pinned here so a change to that precedence is a deliberate one."""
    hardware.imu.acceleration = (0.0, 0.0, 20.0)
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware)
    monkeypatch.setattr(sensing, "_chest_contact_detected", lambda: True)

    assert sensing.read_sensors(ControlMode.ZEROING) == ErrorCode.ZEROING_FINISHED


def test_read_sensors_rejects_invalid_control_mode(hardware):
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)

    assert sensing.read_sensors(ControlMode.HOLD_POSITION) == ErrorCode.ERROR_SENSOR_FAILURE


def test_read_sensors_detects_rotary_encoder_failure_mid_operation(hardware, caplog):
    """The rotary encoder read raising after a previously successful init is a sensor failure."""
    import sensing
    controller = _FakeMotorController()
    init_sensing(sensing, cast("MoteusThread", controller), hardware)
    controller.raise_on_position = RuntimeError("comm lost")

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.ERROR_SENSOR_FAILURE
    assert "Rotary encoder read failed" in caplog.text


def test_read_sensors_detects_imu_disconnect_mid_operation(hardware):
    """The IMU failing after a previously successful init is a sensor failure."""
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)
    hardware.imu.raise_on_read = RuntimeError("device not found")

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.ERROR_SENSOR_FAILURE


# -------------------- IMU log and the log-only kneel check --------------------

def _read_imu_log(path) -> list[list[str]]:
    """The IMU log's rows, header first."""
    import csv
    with open(path, newline="") as log_file:
        return list(csv.reader(log_file))


def test_imu_log_writes_header_then_one_row_per_read(hardware, tmp_path):
    hardware.imu.acceleration = (0.0, 0.0, 9.5)  # within the placeholder limits
    import sensing
    log_path = tmp_path / "imu.csv"
    init_sensing(sensing, _fake_controller(), hardware, log_path)

    for control_mode in (ControlMode.ZEROING, ControlMode.COMPRESSIONS, ControlMode.PAUSE_RETRACT):
        assert sensing.read_sensors(control_mode) == ErrorCode.NORMAL_OPERATION
    sensing.close_imu_log()

    header, *rows = _read_imu_log(log_path)
    assert header == sensing.IMU_LOG_COLUMNS
    assert all(len(row) == len(header) for row in rows)
    values = [dict(zip(header, row)) for row in rows]
    assert [row["mode"] for row in values] == ["ZEROING", "COMPRESSIONS", "PAUSE_RETRACT"]
    assert all(row["kneel_check"] == "pass" for row in values)
    assert (float(values[0]["ax"]), float(values[0]["ay"]), float(values[0]["az"])) == pytest.approx((0.0, 0.0, 9.5))
    t_mono = [float(row["t_mono"]) for row in values]
    assert t_mono == sorted(t_mono)
    float(values[0]["t_unix"])  # parses


def test_imu_log_rows_carry_motor_position(hardware, tmp_path):
    """motor_pos_m is plunger travel down from the startup position, same as actuation.py's position."""
    import moteus_thread
    import sensing
    controller = _FakeMotorController(position=2.0)
    init_sensing(sensing, cast("MoteusThread", controller), hardware, tmp_path / "imu.csv")
    controller.position = 2.0 + 0.01 * moteus_thread.BLDC_ROTATIONS_PER_M  # 1 cm down

    sensing.read_sensors(ControlMode.COMPRESSIONS)
    sensing.close_imu_log()

    header, row = _read_imu_log(tmp_path / "imu.csv")
    values = dict(zip(header, row))
    assert float(values["motor_pos_m"]) == pytest.approx(0.01)
    assert values["motor_iq_a"] == ""  # this fake controller has no get_motor_current()


def test_imu_log_has_motor_current_from_a_real_motor_controller(hardware, tmp_path):
    import actuation
    import sensing
    actuation.init_motor()
    init_sensing(sensing, actuation.get_motor_controller(), hardware, tmp_path / "imu.csv")

    sensing.read_sensors(ControlMode.COMPRESSIONS)
    sensing.close_imu_log()

    header, row = _read_imu_log(tmp_path / "imu.csv")
    float(dict(zip(header, row))["motor_iq_a"])  # a number, not blank


def test_log_only_kneel_check_records_failure_but_returns_normal_operation(hardware, tmp_path, monkeypatch):
    hardware.imu.acceleration = (0.5, 0.0, 9.5)  # x over its 0.0 limit
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", False)
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.NORMAL_OPERATION
    sensing.close_imu_log()

    header, row = _read_imu_log(tmp_path / "imu.csv")
    values = dict(zip(header, row))
    assert values["kneel_check"] == "fail"
    assert values["kneel_enforced"] == "0"
    assert float(values["ax"]) == pytest.approx(0.5)


def test_enforced_kneel_check_records_failure_and_returns_kneel_failure(hardware, tmp_path, monkeypatch):
    hardware.imu.acceleration = (0.5, 0.0, 9.5)
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.ERROR_IMU_KNEEL_FAILURE
    sensing.close_imu_log()

    header, row = _read_imu_log(tmp_path / "imu.csv")
    values = dict(zip(header, row))
    assert values["kneel_check"] == "fail"
    assert values["kneel_enforced"] == "1"


def test_imu_log_keeps_kneel_failure_when_chest_contact_wins(hardware, tmp_path, monkeypatch):
    """A zeroing read with chest contact returns ZEROING_FINISHED, but the log still has the kneel check failing."""
    hardware.imu.acceleration = (0.5, 0.0, 9.5)
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")
    monkeypatch.setattr(sensing, "_chest_contact_detected", lambda: True)

    assert sensing.read_sensors(ControlMode.ZEROING) == ErrorCode.ZEROING_FINISHED
    sensing.close_imu_log()

    header, row = _read_imu_log(tmp_path / "imu.csv")
    assert dict(zip(header, row))["kneel_check"] == "fail"


def test_log_only_kneel_check_logs_each_change_once(hardware, monkeypatch, caplog):
    """While only logging, a stretch of failing reads is one log line, not one per read."""
    import logging
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", False)
    init_sensing(sensing, _fake_controller(), hardware)
    caplog.clear()
    caplog.set_level(logging.INFO)

    for acceleration, reads in (((0.5, 0.0, 9.5), 3), ((0.0, 0.0, 9.5), 3), ((0.5, 0.0, 9.5), 2)):
        hardware.imu.acceleration = acceleration
        for _ in range(reads):
            sensing.read_sensors(ControlMode.COMPRESSIONS)

    messages = [record.getMessage() for record in caplog.records if "IMU kneel check" in record.getMessage()]
    assert len(messages) == 3
    assert messages[0].startswith("IMU kneel check failing (log only")
    assert messages[1].startswith("IMU kneel check passing again")
    assert messages[2].startswith("IMU kneel check failing (log only")


def test_enforced_kneel_check_logs_every_failure(hardware, monkeypatch, caplog):
    """With the check on, each failure stops compressions, so each one is logged."""
    hardware.imu.acceleration = (0.5, 0.0, 9.5)
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware)

    for _ in range(3):
        sensing.read_sensors(ControlMode.COMPRESSIONS)

    assert sum("IMU kneel check failed" in record.getMessage() for record in caplog.records) == 3


def test_imu_log_saved_to_disk_on_mode_change_and_new_kneel_failure(hardware, tmp_path, monkeypatch):
    import sensing
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")
    monkeypatch.setattr(sensing, "IMU_LOG_FSYNC_SEC", 1e9)  # only the event-driven saves
    saves: list[bool] = []
    monkeypatch.setattr(sensing, "_request_imu_log_fsync", lambda: saves.append(True))

    reads = [
        ((0.0, 0.0, 9.5), ControlMode.ZEROING),       # first row: save
        ((0.0, 0.0, 9.5), ControlMode.ZEROING),
        ((0.0, 0.0, 9.5), ControlMode.COMPRESSIONS),  # mode change: save
        ((0.5, 0.0, 9.5), ControlMode.COMPRESSIONS),  # kneel check starts failing: save
        ((0.5, 0.0, 9.5), ControlMode.COMPRESSIONS),
    ]
    for acceleration, control_mode in reads:
        hardware.imu.acceleration = acceleration
        sensing.read_sensors(control_mode)

    assert len(saves) == 3


def test_imu_log_saved_to_disk_every_fsync_interval(hardware, tmp_path, monkeypatch):
    import sensing
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")
    monkeypatch.setattr(sensing, "IMU_LOG_FSYNC_SEC", 0.0)  # every row is past the interval
    saves: list[bool] = []
    monkeypatch.setattr(sensing, "_request_imu_log_fsync", lambda: saves.append(True))

    for _ in range(4):
        sensing.read_sensors(ControlMode.COMPRESSIONS)

    assert len(saves) == 4


def test_no_imu_log_without_a_path(hardware):
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.NORMAL_OPERATION
    assert sensing._imu_log_file is None


def test_imu_log_write_failure_stops_logging_not_the_machine(hardware, tmp_path, caplog):
    import sensing
    log_path = tmp_path / "imu.csv"
    init_sensing(sensing, _fake_controller(), hardware, log_path)

    class _BrokenWriter:
        def writerow(self, row):
            raise OSError("No space left on device")

    setattr(sensing, "_imu_log_writer", _BrokenWriter())

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.NORMAL_OPERATION
    assert "IMU log write failed" in caplog.text
    assert sensing._imu_log_file is None
    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.NORMAL_OPERATION
    assert _read_imu_log(log_path) == [sensing.IMU_LOG_COLUMNS]  # the header from before the failure was kept


def test_imu_log_that_cant_be_opened_doesnt_fail_init(hardware, tmp_path, caplog):
    import sensing
    not_a_folder = tmp_path / "not_a_folder"
    not_a_folder.write_text("")

    assert init_sensing(sensing, _fake_controller(), hardware, not_a_folder / "imu.csv") == ErrorCode.NORMAL_OPERATION
    assert "Couldn't open the IMU log" in caplog.text
    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.NORMAL_OPERATION


def test_repeat_init_starts_a_new_imu_log(hardware, tmp_path):
    import sensing
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "first.csv")
    sensing.read_sensors(ControlMode.COMPRESSIONS)
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "second.csv")
    sensing.read_sensors(ControlMode.COMPRESSIONS)
    sensing.read_sensors(ControlMode.COMPRESSIONS)
    sensing.close_imu_log()

    assert len(_read_imu_log(tmp_path / "first.csv")) == 2  # header + 1 row
    assert len(_read_imu_log(tmp_path / "second.csv")) == 3  # header + 2 rows


def test_close_imu_log_is_safe_to_repeat(hardware, tmp_path):
    import sensing
    sensing.close_imu_log()  # nothing open yet
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")
    sensing.close_imu_log()
    sensing.close_imu_log()

    assert _read_imu_log(tmp_path / "imu.csv") == [sensing.IMU_LOG_COLUMNS]


def test_imu_log_creates_its_folder(hardware, tmp_path):
    import sensing
    log_path = tmp_path / "Logs" / "nested" / "imu.csv"

    assert init_sensing(sensing, _fake_controller(), hardware, log_path) == ErrorCode.NORMAL_OPERATION
    assert log_path.exists()


def test_imu_log_rows_reach_the_file_before_close(hardware, tmp_path):
    """The log is line buffered, so a crash before close_imu_log() still leaves every row in the file."""
    import sensing
    log_path = tmp_path / "imu.csv"
    init_sensing(sensing, _fake_controller(), hardware, log_path)
    sensing.read_sensors(ControlMode.COMPRESSIONS)

    assert len(_read_imu_log(log_path)) == 2  # header + 1 row, without closing


def test_imu_log_close_registered_with_atexit_once(hardware, tmp_path, monkeypatch):
    """close_imu_log() runs on a normal exit (including sys.exit()), registered once however many logs are opened."""
    import sensing
    registered: list = []
    monkeypatch.setattr(sensing.atexit, "register", registered.append)
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "first.csv")
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "second.csv")

    assert registered == [sensing.close_imu_log]


class _FakeFsyncThread:
    """Stands in for a background save, alive until told otherwise."""
    def __init__(self):
        self.alive = True

    def is_alive(self):
        return self.alive


def test_imu_log_save_skipped_while_last_one_runs(hardware, tmp_path):
    import sensing
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")
    running = _FakeFsyncThread()
    setattr(sensing, "_imu_log_fsync_thread", running)

    sensing._request_imu_log_fsync()
    assert sensing._imu_log_fsync_thread is running  # no second save started

    running.alive = False
    sensing._request_imu_log_fsync()
    assert sensing._imu_log_fsync_thread is not running  # the next one starts once it's done


def test_background_imu_log_save_ignores_errors(hardware, tmp_path):
    """A failed background save is ignored, close_imu_log() does a last save itself."""
    import os
    import sensing
    fd = os.open(tmp_path / "closed.csv", os.O_CREAT | os.O_WRONLY)
    os.close(fd)

    sensing._fsync_quietly(fd)  # file already closed, doesn't raise


def test_close_imu_log_waits_for_a_background_save(hardware, tmp_path):
    import threading
    import time
    import sensing
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")
    save = threading.Thread(target=time.sleep, args=(0.1,))
    save.start()
    setattr(sensing, "_imu_log_fsync_thread", save)

    sensing.close_imu_log()

    assert not save.is_alive()
    assert sensing._imu_log_fsync_thread is None


def test_imu_report_interval_shorter_than_main_loop_tick(hardware):
    """Each main loop read must get a fresh IMU sample, so the IMU has to report faster than the loop ticks."""
    import main
    import sensing

    assert sensing.IMU_REPORT_INTERVAL_US / 1e6 < main.LOOP_TICK_SEC


def test_imu_accelerometer_enabled_at_report_interval(hardware):
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)

    assert hardware.imu.report_intervals == {"accel": sensing.IMU_REPORT_INTERVAL_US}


def test_old_bno08x_library_without_report_interval_still_inits(hardware, caplog):
    """adafruit-circuitpython-bno08x 1.2.0 and other older versions have no report_interval argument."""
    hardware.imu.reject_report_interval = True
    import sensing

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.NORMAL_OPERATION
    assert hardware.imu.enabled_features == ["accel"]
    assert "no report_interval" in caplog.text


# -------------------- zero_position --------------------

def test_zero_position_captures_current_position_once_zeroing_finishes(hardware, monkeypatch):
    import sensing
    controller = _FakeMotorController(position=0.0)
    init_sensing(sensing, cast("MoteusThread", controller), hardware)
    controller.position = 1.0  # the plunger has moved since startup
    monkeypatch.setattr(sensing, "_chest_contact_detected", lambda: True)

    assert sensing.zero_position() == ErrorCode.NORMAL_OPERATION
    assert sensing.rotary_zero_position == pytest.approx(1.0)
    assert sensing.get_rotary_zero_position() == pytest.approx(1.0)
    assert sensing.get_rotary_absolute_zero_position() == pytest.approx(0.0)  # the startup position is kept


def test_zero_position_fails_when_zeroing_not_finished(hardware):
    """With no chest contact detected, zeroing hasn't finished yet."""
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)

    assert sensing.zero_position() == ErrorCode.ERROR_SENSOR_FAILURE


def test_zero_rotary_encoder_reports_read_failure(hardware, caplog):
    """zero_rotary_encoder() reports a read that raises as a sensor failure rather than raising."""
    import sensing
    controller = _FakeMotorController()
    init_sensing(sensing, cast("MoteusThread", controller), hardware)
    controller.raise_on_position = RuntimeError("comm lost")

    assert sensing.zero_rotary_encoder() == ErrorCode.ERROR_SENSOR_FAILURE
    assert "Failed to zero rotary encoder" in caplog.text


# -------------------- battery_check --------------------

def test_battery_check_normal_operation(hardware):
    import sensing
    init_sensing(sensing, _fake_controller(voltage=24.0), hardware)

    assert sensing.battery_check() == ErrorCode.NORMAL_OPERATION


def test_battery_check_reports_low_battery(hardware):
    import sensing
    init_sensing(sensing, _fake_controller(voltage=20.0), hardware)  # under the 21.6V threshold

    assert sensing.battery_check() == ErrorCode.ERROR_LOW_BATTERY


def test_battery_check_reports_motor_failure_when_read_fails(hardware):
    import sensing
    init_sensing(sensing, _fake_controller(raise_on_battery=RuntimeError("comm lost")), hardware)

    assert sensing.battery_check() == ErrorCode.ERROR_MOTOR_FAILURE


# -------------------- check_lead_screw_position --------------------

def test_check_lead_screw_position_within_tolerance(hardware):
    import sensing

    assert sensing.check_lead_screw_position(0.010, 0.010, (0.0105, 0.0102)) == ErrorCode.NORMAL_OPERATION


def test_check_lead_screw_position_accepts_anywhere_between_position_and_setpoint(hardware):
    """While steps are playing out, the encoders can be anywhere between the position and setpoint, in either direction."""
    import sensing

    assert sensing.check_lead_screw_position(0.010, 0.020, (0.015, 0.015)) == ErrorCode.NORMAL_OPERATION
    assert sensing.check_lead_screw_position(0.020, 0.010, (0.015, 0.015)) == ErrorCode.NORMAL_OPERATION


def test_check_lead_screw_position_detects_missed_steps(hardware):
    """Both encoders lagging the position (stall/missed steps) is a failure, at rest or moving."""
    import sensing

    assert sensing.check_lead_screw_position(0.010, 0.010, (0.0, 0.0)) == ErrorCode.ERROR_MOTOR_FAILURE
    assert sensing.check_lead_screw_position(0.010, 0.050, (0.005, 0.005)) == ErrorCode.ERROR_MOTOR_FAILURE


def test_check_lead_screw_position_detects_screws_out_of_sync(hardware):
    """Each screw within tolerance of the command, but too far from each other (racking), is a failure."""
    import sensing
    offset = sensing.STEPPER_POSITION_TOLERANCE_M * 0.9

    assert sensing.check_lead_screw_position(0.010, 0.010, (0.010 - offset, 0.010 + offset)) == ErrorCode.ERROR_MOTOR_FAILURE


def test_check_lead_screw_position_reports_unusable_readings(hardware, caplog):
    """No encoder readings at all is a sensor failure, not an exception."""
    import sensing

    assert sensing.check_lead_screw_position(0.010, 0.010, ()) == ErrorCode.ERROR_SENSOR_FAILURE
    assert "Lead screw encoder spread could not be computed" in caplog.text
