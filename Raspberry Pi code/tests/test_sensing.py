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
from conftest import LEVEL_ACCEL, init_sensing, level_baseline, tilted_accel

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


def test_read_sensors_tilt_within_limit_is_normal_operation(hardware, monkeypatch, instant_tilt):
    """IMU shift detection: tipping less than the limit since the baseline is not a fault."""
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware)
    sensing.read_sensors(ControlMode.COMPRESSIONS)  # level baseline
    hardware.imu.acceleration = tilted_accel(sensing.compression_limits.tilt_x_deg - 1.0)

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.NORMAL_OPERATION


def test_read_sensors_detects_tilt_over_limit(hardware, monkeypatch, instant_tilt):
    """IMU shift detection: tipping past the limit since the baseline is a kneel failure specifically, not the generic
    ERROR_SENSOR_FAILURE (contrast with test_read_sensors_detects_imu_disconnect_mid_operation below)."""
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware)
    sensing.read_sensors(ControlMode.COMPRESSIONS)  # level baseline
    hardware.imu.acceleration = tilted_accel(sensing.compression_limits.tilt_x_deg + 1.0)

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.ERROR_IMU_KNEEL_FAILURE


def test_read_sensors_chest_contact_outranks_kneel_failure_like_before(hardware, monkeypatch, instant_tilt):
    """Same precedence the force sensor had: a zeroing read with chest contact reports ZEROING_FINISHED even
    if the frame has tipped too far. Pinned here so a change to that precedence is a deliberate one."""
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware)
    sensing.read_sensors(ControlMode.ZEROING)  # level baseline
    hardware.imu.acceleration = tilted_accel(10.0)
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


# -------------------- IMU mount calibration and tilt --------------------

# The real calibration (imu_mount.json, 2026-12-03): the IMU sits about 8 degrees off, with -Y up and +Z to the right
_REAL_MOUNT: dict = {
    "device_x": [-0.9899, 0.132, 0.05179],
    "device_y": [-0.13315, -0.99091, -0.01929],
    "device_z": [0.04877, -0.02599, 0.99847],
    "axes_version": 2,
}
# The same calibration as saved before the axes were renamed: device_y across (left), device_z up, no axes_version
_OLD_NAMES_MOUNT: dict = {
    "device_x": [-0.9899, 0.132, 0.05179],
    "device_y": [-0.04877, 0.02599, -0.99847],
    "device_z": [-0.13315, -0.99091, -0.01929],
}


def _use_mount(sensing, path, mount) -> None:
    """Point sensing at a mount calibration file with these contents."""
    import json
    path.write_text(json.dumps(mount))
    sensing.IMU_MOUNT_FILE = path


def _in_imu_axes(mount: dict, device_reading) -> tuple:
    """A reading given in device axes, as the IMU on this mount would read it."""
    axes = [mount[name] for name in ("device_x", "device_y", "device_z")]
    return tuple(sum(device_reading[k] * axes[k][i] for k in range(3)) for i in range(3))


def test_init_sensors_fails_without_imu_mount_calibration(hardware, tmp_path, caplog):
    import sensing
    sensing.IMU_MOUNT_FILE = tmp_path / "missing.json"

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.ERROR_INIT_FAILURE
    assert "imu_mount_calibrate.py" in caplog.text


@pytest.mark.parametrize("mount", [
    {"device_x": [1.1, 0, 0], "device_y": [0, 1, 0], "device_z": [0, 0, 1], "axes_version": 2},     # not unit length
    {"device_x": [1, 0, 0], "device_y": [1, 0, 0], "device_z": [0, 0, 1], "axes_version": 2},       # not perpendicular
    {"device_x": [1, 0, 0], "device_y": [0, 1, 0], "device_z": [0, 0, -1], "axes_version": 2},      # left-handed
    {"device_x": [1, 0, 0], "device_y": [0, 1, 0], "axes_version": 2},                              # an axis missing
    {"device_x": [1, 0], "device_y": [0, 1, 0], "device_z": [0, 0, 1], "axes_version": 2},          # too few values
    {"device_x": ["nan", 0, 0], "device_y": [0, 1, 0], "device_z": [0, 0, 1], "axes_version": 2},   # NaN
    {"device_x": ["one", 0, 0], "device_y": [0, 1, 0], "device_z": [0, 0, 1], "axes_version": 2},   # not a number
])
def test_init_sensors_rejects_a_bad_imu_mount_calibration(hardware, tmp_path, caplog, mount):
    import sensing
    _use_mount(sensing, tmp_path / "imu_mount.json", mount)

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.ERROR_INIT_FAILURE
    assert "imu_mount_calibrate.py" in caplog.text


def test_init_sensors_rejects_a_mount_calibration_with_the_old_axis_names(hardware, tmp_path, caplog):
    """A file from before device_y meant up would pass every axis check with the wrong meanings, so it's refused."""
    import sensing
    _use_mount(sensing, tmp_path / "imu_mount.json", _OLD_NAMES_MOUNT)

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.ERROR_INIT_FAILURE
    assert "old axis names" in caplog.text and "imu_mount_calibrate.py" in caplog.text


def test_init_sensors_rejects_an_unreadable_imu_mount_file(hardware, tmp_path, caplog):
    import sensing
    sensing.IMU_MOUNT_FILE = tmp_path / "imu_mount.json"
    sensing.IMU_MOUNT_FILE.write_text("not json")

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.ERROR_INIT_FAILURE


def test_committed_imu_mount_calibration_loads(hardware):
    """imu_mount.json in the repo, if there is one, is a valid calibration."""
    import sensing
    from conftest import ROOT
    path = ROOT / "imu_mount.json"
    if not path.exists():
        pytest.skip("no imu_mount.json in the repo")
    sensing.IMU_MOUNT_FILE = path

    assert sensing._load_imu_mount() == ErrorCode.NORMAL_OPERATION


def test_real_mount_calibration_turns_readings_into_device_axes(hardware, tmp_path):
    import sensing
    _use_mount(sensing, tmp_path / "imu_mount.json", _REAL_MOUNT)
    hardware.imu.acceleration = _in_imu_axes(_REAL_MOUNT, LEVEL_ACCEL)

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.NORMAL_OPERATION
    assert sensing._to_device_axes(_in_imu_axes(_REAL_MOUNT, (0.0, 9.81, 0.0))) == pytest.approx((0, 9.81, 0), abs=1e-3)
    assert sensing._to_device_axes(_in_imu_axes(_REAL_MOUNT, (2.0, 0.0, -1.0))) == pytest.approx((2, 0, -1), abs=1e-3)
    # The IMU's -Y is up and its +Z is to the right, each about 8 and 3 degrees off
    assert sensing._to_device_axes((0.0, -9.81, 0.0))[1] == pytest.approx(9.81, abs=0.2)
    assert sensing._to_device_axes((0.0, 0.0, 1.0))[2] == pytest.approx(1.0, abs=0.01)


def test_tilt_uses_the_mount_calibration(hardware, tmp_path, instant_tilt):
    """With the real, 8 degree off mount, tipping the frame 10 degrees toward end A reads as 10 degrees along
    device_x, not split across the IMU's axes."""
    sensing = instant_tilt
    _use_mount(sensing, tmp_path / "imu_mount.json", _REAL_MOUNT)
    hardware.imu.acceleration = _in_imu_axes(_REAL_MOUNT, LEVEL_ACCEL)
    init_sensing(sensing, _fake_controller(), hardware)

    assert sensing._update_tilt(_in_imu_axes(_REAL_MOUNT, LEVEL_ACCEL), 0.0) == pytest.approx((0, 0), abs=1e-6)
    assert sensing._update_tilt(_in_imu_axes(_REAL_MOUNT, tilted_accel(10.0)), 0.02) == pytest.approx(
        (10.0, 0.0), abs=0.1)


@pytest.mark.parametrize("tilt", [(8.0, 0.0), (-8.0, 0.0), (0.0, 6.0), (0.0, -6.0), (4.0, -3.0)])
def test_tilt_has_the_sign_of_the_lean(hardware, instant_tilt, tilt):
    """Positive along device_x when the top leans toward end A, along device_z when it leans to the right of end A."""
    import time
    sensing = instant_tilt
    init_sensing(sensing, _fake_controller(), hardware)
    level_baseline(sensing)

    assert sensing._update_tilt(tilted_accel(*tilt), time.monotonic()) == pytest.approx(tilt, abs=1e-6)


@pytest.mark.parametrize("tilt_x, tilt_z, tripped", [
    (6.0, 0.0, True), (-6.0, 0.0, True), (0.0, 6.0, True), (0.0, -6.0, True),
    (4.0, 0.0, False), (-4.0, 4.0, False),
])
def test_tilt_limits_apply_both_ways_along_both_axes(hardware, monkeypatch, instant_tilt, tilt_x, tilt_z, tripped):
    """The frame works either way round, so each limit applies to tipping toward either end, and either side."""
    sensing = instant_tilt
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    monkeypatch.setattr(sensing, "compression_limits", sensing.SensorLimits(tilt_x_deg=5.0, tilt_z_deg=5.0))
    init_sensing(sensing, _fake_controller(), hardware)
    sensing.read_sensors(ControlMode.COMPRESSIONS)  # level baseline
    hardware.imu.acceleration = tilted_accel(tilt_x, tilt_z)

    expected = ErrorCode.ERROR_IMU_KNEEL_FAILURE if tripped else ErrorCode.NORMAL_OPERATION
    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == expected


def test_tilt_limits_follow_the_control_mode(hardware, monkeypatch, instant_tilt):
    """Zeroing has its own limits. Pause uses the compression limits."""
    sensing = instant_tilt
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    monkeypatch.setattr(sensing, "zeroing_limits", sensing.SensorLimits(tilt_x_deg=3.0, tilt_z_deg=3.0))
    monkeypatch.setattr(sensing, "compression_limits", sensing.SensorLimits(tilt_x_deg=8.0, tilt_z_deg=8.0))
    init_sensing(sensing, _fake_controller(), hardware)
    sensing.read_sensors(ControlMode.ZEROING)  # level baseline
    hardware.imu.acceleration = tilted_accel(5.0)

    assert sensing.read_sensors(ControlMode.ZEROING) == ErrorCode.ERROR_IMU_KNEEL_FAILURE
    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.NORMAL_OPERATION
    assert sensing.read_sensors(ControlMode.PAUSE_RETRACT) == ErrorCode.NORMAL_OPERATION


def test_tilt_is_measured_from_where_the_frame_was_placed(hardware, monkeypatch, instant_tilt):
    """On a sloped chest the frame starts out tipped. That's the baseline, so only tipping further counts."""
    sensing = instant_tilt
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    hardware.imu.acceleration = tilted_accel(12.0)
    init_sensing(sensing, _fake_controller(), hardware)

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.NORMAL_OPERATION  # the baseline
    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.NORMAL_OPERATION  # still where it was placed
    hardware.imu.acceleration = tilted_accel(12.0 + sensing.compression_limits.tilt_x_deg + 1.0)
    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.ERROR_IMU_KNEEL_FAILURE


def test_tilt_baseline_averages_the_first_reads(hardware):
    """No tilt until TILT_BASELINE_SEC of reads are in. The baseline is their average, not one noisy read."""
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)
    step_sec = sensing.TILT_BASELINE_SEC / 10

    for step in range(10):  # leaning 2 degrees one way, then the other
        assert sensing._update_tilt(tilted_accel(2.0 if step % 2 else -2.0), step * step_sec) is None
    tilt = sensing._update_tilt(LEVEL_ACCEL, sensing.TILT_BASELINE_SEC * 1.01)

    assert sensing._tilt_baseline_deg == pytest.approx((0.0, 0.0), abs=0.05)
    assert tilt == pytest.approx((0.0, 0.0), abs=0.05)


def test_tilt_averages_out_compression_shaking(hardware):
    """Compressions shake the frame on every stroke. A single read can look like a 10 degree tilt, but TILT_AVERAGE_SEC
    is a whole number of compressions, so averaged over it the shaking cancels out."""
    import math
    import actuation
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)
    t = 0.0
    while t <= sensing.TILT_BASELINE_SEC:  # level baseline
        sensing._update_tilt(LEVEL_ACCEL, t)
        t += 0.02

    compressions_per_sec = actuation.COMPRESSIONS_PER_MIN / 60.0
    assert sensing.TILT_AVERAGE_SEC * compressions_per_sec == pytest.approx(round(sensing.TILT_AVERAGE_SEC
                                                                                  * compressions_per_sec))
    tilt = None
    for _ in range(round(2 * sensing.TILT_AVERAGE_SEC / 0.02)):  # read every 20 ms, like main.py
        phase = math.sin(2 * math.pi * compressions_per_sec * t)
        tilt = sensing._update_tilt((3.0 * phase, 9.81 + 6.0 * phase, 1.0 * phase), t)
        t += 0.02

    assert abs(math.degrees(math.atan2(3.0, 9.81 + 6.0))) > sensing.compression_limits.tilt_x_deg  # one read alone
    assert tilt is not None
    assert abs(tilt[0]) < 1.0 and abs(tilt[1]) < 1.0


def test_tilt_carries_on_across_a_wait_between_reads(hardware):
    """After a wait with no reads (COMPRESSION_PREP, a pause), the average carries on from the last reads, so the first
    shaken read after it doesn't look like a tilt on its own."""
    import math
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)
    t = 0.0
    while t <= sensing.TILT_BASELINE_SEC + sensing.TILT_AVERAGE_SEC:  # level, through the baseline and a full window
        sensing._update_tilt(LEVEL_ACCEL, t)
        t += 0.02

    t += 2.0  # nothing read for 2 s
    shaken = (3.0, 9.81 + 6.0, 1.0)  # one read at the peak of a stroke

    assert abs(math.degrees(math.atan2(3.0, 9.81 + 6.0))) > sensing.compression_limits.tilt_x_deg  # alone, a big tilt
    tilt = sensing._update_tilt(shaken, t)
    assert tilt is not None
    assert abs(tilt[0]) < 1.0 and abs(tilt[1]) < 1.0


def test_reset_tilt_baseline_starts_over(hardware, instant_tilt):
    """A new placement (zeroing again after a kneel failure) takes a new baseline."""
    import time
    sensing = instant_tilt
    init_sensing(sensing, _fake_controller(), hardware)
    level_baseline(sensing)
    assert sensing._update_tilt(tilted_accel(10.0), time.monotonic()) == pytest.approx((10.0, 0.0), abs=1e-6)

    sensing.reset_tilt_baseline()

    assert sensing._update_tilt(tilted_accel(10.0), time.monotonic()) == pytest.approx((0.0, 0.0), abs=1e-6)


# -------------------- Shove check --------------------
READ_SEC = 0.02  # main.py's tick


def _pushed(push_x: float = 0.0, push_z: float = 0.0) -> tuple[float, float, float]:
    """A level read while the frame accelerates along the floor (the test mount's device axes are the IMU axes)."""
    return (LEVEL_ACCEL[0] + push_x, LEVEL_ACCEL[1], LEVEL_ACCEL[2] + push_z)


def _feed(sensing, reading, t: float, seconds: float) -> tuple[float, list]:
    """Reads of reading every READ_SEC for seconds from t, through _update_tilt() then _shove_mps2(), like
    read_sensors(). Returns the time after the last read and each read's shove."""
    shoves = []
    for _ in range(round(seconds / READ_SEC)):
        sensing._update_tilt(reading, t)
        shoves.append(sensing._shove_mps2())
        t += READ_SEC
    return t, shoves


def _settled(sensing) -> float:
    """Level through the tilt baseline and a full tilt window. Returns the time after the last read."""
    t, _ = _feed(sensing, LEVEL_ACCEL, 0.0, sensing.TILT_BASELINE_SEC + sensing.TILT_AVERAGE_SEC + 0.1)
    return t


def test_no_shove_while_the_tilt_baseline_is_taken(hardware):
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)

    _t, shoves = _feed(sensing, LEVEL_ACCEL, 0.0, sensing.TILT_BASELINE_SEC / 2)

    assert shoves and all(shove is None for shove in shoves)
    assert not sensing.shove_detected(sensing.compression_limits, None)


def test_a_still_frame_has_no_shove(hardware):
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)
    t = _settled(sensing)

    _t, shoves = _feed(sensing, LEVEL_ACCEL, t, 0.2)

    assert all(shove == pytest.approx((0.0, 0.0), abs=1e-9) for shove in shoves)


def test_a_shove_reads_the_push_then_the_stop(hardware):
    """Pushed toward end A, the frame speeds up (+) and then stops (-). Once it's still again, there's no shove."""
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)
    t = _settled(sensing)

    t, push = _feed(sensing, _pushed(push_x=3.0), t, 0.16)
    t, stop = _feed(sensing, _pushed(push_x=-3.0), t, 0.16)
    _t, after = _feed(sensing, LEVEL_ACCEL, t, sensing.TILT_AVERAGE_SEC + 0.1)

    limit = sensing.compression_limits.shove_x_mps2
    assert max(shove[0] for shove in push) > limit
    assert min(shove[0] for shove in stop) < -limit
    assert all(abs(shove[1]) < 1e-9 for shove in push + stop)
    assert after[-1] == pytest.approx((0.0, 0.0), abs=1e-9)


def test_a_slow_lean_is_not_a_shove(hardware):
    """Leaning 8 degrees over a second (a knee coming up slowly) is the kneel check's job, not a shove."""
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)
    t = _settled(sensing)

    shoves = []
    for step in range(50):
        sensing._update_tilt(tilted_accel(8.0 * (step + 1) / 50), t)
        shoves.append(sensing._shove_mps2())
        t += READ_SEC
    _t, held = _feed(sensing, tilted_accel(8.0), t, sensing.TILT_AVERAGE_SEC)

    assert max(abs(shove[0]) for shove in shoves + held) < 0.8
    assert not any(sensing.shove_detected(sensing.compression_limits, shove) for shove in shoves + held)


@pytest.mark.parametrize("shove, detected", [
    ((1.4, -1.4), False),
    ((1.6, 0.0), True),   # toward end A
    ((-1.6, 0.0), True),  # toward the other end, the same once the frame is turned round
    ((0.0, 1.6), True),
    ((0.0, -1.6), True),
    ((float("nan"), 0.0), True),
])
def test_shove_limits_apply_both_ways_along_both_axes(hardware, shove, detected):
    import sensing
    limits = sensing.SensorLimits(tilt_x_deg=5.0, tilt_z_deg=5.0, shove_x_mps2=1.5, shove_z_mps2=1.5)
    assert sensing.shove_detected(limits, shove) is detected


def test_no_shove_limits_turns_the_shove_check_off(hardware):
    import sensing
    assert not sensing.shove_detected(sensing.SensorLimits(tilt_x_deg=5.0, tilt_z_deg=5.0), (50.0, -50.0))


def test_reset_tilt_baseline_waits_again_for_the_shove(hardware):
    import sensing
    init_sensing(sensing, _fake_controller(), hardware)
    t = _settled(sensing)
    assert sensing._shove_mps2() is not None

    sensing.reset_tilt_baseline()

    _t, shoves = _feed(sensing, LEVEL_ACCEL, t, READ_SEC)
    assert shoves == [None]


def test_read_sensors_logs_one_shove_and_keeps_compressing(hardware, tmp_path, monkeypatch, caplog):
    """A push and its stop are one shove in the log (see SHOVE_MERGE_SEC), and the shove check is log only."""
    import logging
    import time
    import types
    import sensing
    monkeypatch.setattr(sensing, "SHOVE_CHECK_ENABLED", False)
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")
    now = [0.0]
    monkeypatch.setattr(sensing, "time", types.SimpleNamespace(monotonic=lambda: now[0], time=time.time,
                                                               sleep=time.sleep))
    caplog.set_level(logging.INFO)

    def reads(reading, seconds):
        hardware.imu.acceleration = reading
        for _ in range(round(seconds / READ_SEC)):
            assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.NORMAL_OPERATION
            now[0] += READ_SEC

    reads(LEVEL_ACCEL, sensing.TILT_BASELINE_SEC + sensing.TILT_AVERAGE_SEC + 0.1)
    reads(_pushed(push_x=3.0), 0.16)
    reads(_pushed(push_x=-3.0), 0.16)
    reads(LEVEL_ACCEL, sensing.SHOVE_MERGE_SEC + 0.1)
    sensing.close_imu_log()

    messages = [record.getMessage() for record in caplog.records
                if record.getMessage().startswith(("IMU shove detected", "IMU shove over"))]
    assert len(messages) == 2
    assert messages[0].startswith("IMU shove detected (log only")
    assert messages[1].startswith("IMU shove over")
    assert "peak -" in messages[1] or "peak +" in messages[1]

    header, *rows = _read_imu_log(tmp_path / "imu.csv")
    values = [dict(zip(header, row)) for row in rows]
    assert values[0]["shove_check"] == "wait" and values[0]["shove_x_mps2"] == ""
    assert all((row["shove_check"] == "wait") == (row["shove_x_mps2"] == "") for row in values)
    failing = [row for row in values if row["shove_check"] == "fail"]
    assert failing and all(abs(float(row["shove_x_mps2"])) > sensing.compression_limits.shove_x_mps2
                           for row in failing)
    assert all(row["shove_enforced"] == "0" for row in values)


SHOVE = (-5.0, 0.0)  # a hard shove away from end A, for a patched _shove_mps2()


@pytest.mark.parametrize("enforced, expected", [(True, ErrorCode.ERROR_IMU_SHOVE), (False, ErrorCode.NORMAL_OPERATION)])
@pytest.mark.parametrize("control_mode", [ControlMode.ZEROING, ControlMode.COMPRESSIONS, ControlMode.PAUSE_RETRACT])
def test_read_sensors_reports_a_shove_only_with_the_shove_check_on(hardware, tmp_path, monkeypatch, instant_tilt,
                                                                    enforced, expected, control_mode):
    """With SHOVE_CHECK_ENABLED, a shove is returned for main.py to handle like a kneel failure. Off, it's only logged."""
    sensing = instant_tilt
    monkeypatch.setattr(sensing, "SHOVE_CHECK_ENABLED", enforced)
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")
    sensing.read_sensors(control_mode)  # level baseline
    monkeypatch.setattr(sensing, "_shove_mps2", lambda: SHOVE)

    assert sensing.read_sensors(control_mode) == expected
    sensing.close_imu_log()

    header, _baseline_row, row = _read_imu_log(tmp_path / "imu.csv")
    values = dict(zip(header, row))
    assert values["shove_check"] == "fail"
    assert values["shove_enforced"] == ("1" if enforced else "0")


def test_a_kneel_failure_is_reported_over_a_shove_on_the_same_read(hardware, monkeypatch, instant_tilt):
    """Both end up in the KNEEL_FAILURE state, and the kneel failure is the one the error code names."""
    sensing = instant_tilt
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    monkeypatch.setattr(sensing, "SHOVE_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware)
    sensing.read_sensors(ControlMode.COMPRESSIONS)  # level baseline
    monkeypatch.setattr(sensing, "_shove_mps2", lambda: SHOVE)
    hardware.imu.acceleration = tilted_accel(10.0)

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.ERROR_IMU_KNEEL_FAILURE


def test_chest_contact_outranks_a_shove_while_zeroing(hardware, monkeypatch, instant_tilt):
    sensing = instant_tilt
    monkeypatch.setattr(sensing, "SHOVE_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware)
    sensing.read_sensors(ControlMode.ZEROING)  # level baseline
    monkeypatch.setattr(sensing, "_shove_mps2", lambda: SHOVE)
    monkeypatch.setattr(sensing, "_chest_contact_detected", lambda: True)

    assert sensing.read_sensors(ControlMode.ZEROING) == ErrorCode.ZEROING_FINISHED


def test_enforced_shove_check_logs_each_shove_as_an_error(hardware, monkeypatch, caplog, instant_tilt):
    import logging
    sensing = instant_tilt
    monkeypatch.setattr(sensing, "SHOVE_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware)
    sensing.read_sensors(ControlMode.COMPRESSIONS)  # level baseline
    monkeypatch.setattr(sensing, "_shove_mps2", lambda: SHOVE)
    caplog.clear()

    for _ in range(3):
        sensing.read_sensors(ControlMode.COMPRESSIONS)

    shoves = [record for record in caplog.records if record.getMessage().startswith("IMU shove detected")]
    assert len(shoves) == 1  # one shove, however many reads it lasts
    assert shoves[0].levelno == logging.ERROR and "log only" not in shoves[0].getMessage()


@pytest.mark.parametrize("enforced", [True, False])
def test_init_sensors_warns_while_the_shove_check_is_off(hardware, monkeypatch, caplog, enforced):
    import sensing
    monkeypatch.setattr(sensing, "SHOVE_CHECK_ENABLED", enforced)

    assert init_sensing(sensing, _fake_controller(), hardware) == ErrorCode.NORMAL_OPERATION
    assert ("IMU shove check is OFF" in caplog.text) == (not enforced)


# -------------------- IMU log and the log-only kneel check --------------------

def _read_imu_log(path) -> list[list[str]]:
    """The IMU log's rows, header first."""
    import csv
    with open(path, newline="") as log_file:
        return list(csv.reader(log_file))


def test_imu_log_writes_header_then_one_row_per_read(hardware, tmp_path):
    """Reads right after init are inside the TILT_BASELINE_SEC baseline, so they have no tilt yet ("wait")."""
    hardware.imu.acceleration = (0.0, 0.0, 9.5)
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
    assert all(row["kneel_check"] == "wait" and row["shove_check"] == "wait" for row in values)
    assert all(row["tilt_x_deg"] == "" and row["tilt_z_deg"] == "" for row in values)
    assert all(row["shove_x_mps2"] == "" and row["shove_z_mps2"] == "" for row in values)
    assert (float(values[0]["ax"]), float(values[0]["ay"]), float(values[0]["az"])) == pytest.approx((0.0, 0.0, 9.5))
    # The test mount's device axes are the IMU axes
    assert (float(values[0]["dev_x"]), float(values[0]["dev_y"]), float(values[0]["dev_z"])) == pytest.approx(
        (0.0, 0.0, 9.5))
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


def test_log_only_kneel_check_records_failure_but_returns_normal_operation(hardware, tmp_path, monkeypatch,
                                                                           instant_tilt):
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", False)
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")
    sensing.read_sensors(ControlMode.COMPRESSIONS)  # level baseline
    hardware.imu.acceleration = tilted_accel(10.0, -3.0)

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.NORMAL_OPERATION
    sensing.close_imu_log()

    header, baseline_row, row = _read_imu_log(tmp_path / "imu.csv")
    assert dict(zip(header, baseline_row))["kneel_check"] == "pass"
    values = dict(zip(header, row))
    assert values["kneel_check"] == "fail"
    assert values["kneel_enforced"] == "0"
    assert (float(values["tilt_x_deg"]), float(values["tilt_z_deg"])) == pytest.approx((10.0, -3.0), abs=1e-3)


def test_enforced_kneel_check_records_failure_and_returns_kneel_failure(hardware, tmp_path, monkeypatch,
                                                                         instant_tilt):
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")
    sensing.read_sensors(ControlMode.COMPRESSIONS)  # level baseline
    hardware.imu.acceleration = tilted_accel(10.0)

    assert sensing.read_sensors(ControlMode.COMPRESSIONS) == ErrorCode.ERROR_IMU_KNEEL_FAILURE
    sensing.close_imu_log()

    header, _baseline_row, row = _read_imu_log(tmp_path / "imu.csv")
    values = dict(zip(header, row))
    assert values["kneel_check"] == "fail"
    assert values["kneel_enforced"] == "1"


def test_imu_log_keeps_kneel_failure_when_chest_contact_wins(hardware, tmp_path, monkeypatch, instant_tilt):
    """A zeroing read with chest contact returns ZEROING_FINISHED, but the log still has the kneel check failing."""
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")
    sensing.read_sensors(ControlMode.ZEROING)  # level baseline
    hardware.imu.acceleration = tilted_accel(10.0)
    monkeypatch.setattr(sensing, "_chest_contact_detected", lambda: True)

    assert sensing.read_sensors(ControlMode.ZEROING) == ErrorCode.ZEROING_FINISHED
    sensing.close_imu_log()

    header, _baseline_row, row = _read_imu_log(tmp_path / "imu.csv")
    assert dict(zip(header, row))["kneel_check"] == "fail"


def test_log_only_kneel_check_logs_each_change_once(hardware, monkeypatch, caplog, instant_tilt):
    """While only logging, a stretch of failing reads is one log line, not one per read."""
    import logging
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", False)
    init_sensing(sensing, _fake_controller(), hardware)
    sensing.read_sensors(ControlMode.COMPRESSIONS)  # level baseline
    caplog.clear()
    caplog.set_level(logging.INFO)

    for acceleration, reads in ((tilted_accel(10.0), 3), (LEVEL_ACCEL, 3), (tilted_accel(-10.0), 2)):
        hardware.imu.acceleration = acceleration
        for _ in range(reads):
            sensing.read_sensors(ControlMode.COMPRESSIONS)

    messages = [record.getMessage() for record in caplog.records if "IMU kneel check" in record.getMessage()]
    assert len(messages) == 3
    assert messages[0].startswith("IMU kneel check failing (log only")
    assert messages[1].startswith("IMU kneel check passing again")
    assert messages[2].startswith("IMU kneel check failing (log only")


def test_enforced_kneel_check_logs_every_failure(hardware, monkeypatch, caplog, instant_tilt):
    """With the check on, each failure stops compressions, so each one is logged."""
    import sensing
    monkeypatch.setattr(sensing, "KNEEL_CHECK_ENABLED", True)
    init_sensing(sensing, _fake_controller(), hardware)
    sensing.read_sensors(ControlMode.COMPRESSIONS)  # level baseline
    hardware.imu.acceleration = tilted_accel(10.0)

    for _ in range(3):
        sensing.read_sensors(ControlMode.COMPRESSIONS)

    assert sum("IMU kneel check failed" in record.getMessage() for record in caplog.records) == 3


def test_imu_log_saved_to_disk_on_mode_change_and_new_kneel_failure(hardware, tmp_path, monkeypatch, instant_tilt):
    import sensing
    init_sensing(sensing, _fake_controller(), hardware, tmp_path / "imu.csv")
    monkeypatch.setattr(sensing, "IMU_LOG_FSYNC_SEC", 1e9)  # only the event-driven saves
    saves: list[bool] = []
    monkeypatch.setattr(sensing, "_request_imu_log_fsync", lambda: saves.append(True))

    reads = [
        (LEVEL_ACCEL, ControlMode.ZEROING),             # first row, the baseline: save
        (LEVEL_ACCEL, ControlMode.ZEROING),
        (LEVEL_ACCEL, ControlMode.COMPRESSIONS),        # mode change: save
        (tilted_accel(10.0), ControlMode.COMPRESSIONS),  # kneel check starts failing: save
        (tilted_accel(10.0), ControlMode.COMPRESSIONS),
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
