"""
One-time BNO085 calibration. Run with the IMU on its final board, then the result is saved to the IMU's own flash and
loads by itself at every power-up, so src/sensing.py needs no changes. With --mount it measures how the IMU sits in the
frame instead, see measure_mount().

The setup follows what the BNO085 needs: begin_calibration() first, then the accelerometer, the game rotation vector
(accelerometer + gyroscope) and the magnetometer all reporting, since begin_calibration() calibrates all three sensors.
The accelerometer only calibrates once it's been held still in several orientations, so this walks through all 6 faces
(each axis pointing up, then down), holding each for HOLD_SEC. Then it watches the calibration status, and once it has
reached Medium or High for STABLE_SEC, offers to save.

The library only reports the magnetometer's calibration accuracy (calibration_status), so that's the status shown and
the one saving waits for. If it stays Low or Unreliable, slowly turn the board about each of its axes.
For the accelerometer, the check is the gravity reading: before and after, it prints the magnitude of the accelerometer
reading, which should be close to 9.81 m/s^2 at rest. It also prints each face's average reading. A face reads about
+9.81 on the axis pointing up. If every face reads low by the same amount, the error is in the scale; if the up and down
faces of an axis read different sizes, it's an offset on that axis.

A failed I2C read (e.g. Errno 5 when the cable flexes as the board is turned) is skipped. Only MAX_READ_ERRORS in a
row stop the script: reconnecting would reset the IMU and lose the calibration so far.

Keep the board still while each face is held. Ctrl+C before saving stops without saving anything.

Usage (from the Raspberry Pi code folder, on the Pi, with nothing else using the IMU):
    python scripts/imu_calibrate.py           the sensor's own calibration
    python scripts/imu_calibrate.py --mount   the mount: prints sensing.IMU_DEVICE_AXES to paste into src/sensing.py
"""

import math
import statistics
import sys
import time
from typing import Callable, TypeVar

import board
import busio
import adafruit_bno08x
from adafruit_bno08x.i2c import BNO08X_I2C

GRAVITY_MPS2: float = 9.81  # what the accelerometer magnitude should read at rest
HOLD_SEC: float = 5.0  # seconds to hold the board still on each face
MEASURE_SEC: float = 2.0  # seconds averaged for the before and after gravity readings
SAMPLE_PERIOD_SEC: float = 0.05  # seconds between accelerometer reads, same as main.py's loop tick
STATUS_PERIOD_SEC: float = 0.1  # seconds between calibration status reads while waiting to save
STABLE_SEC: float = 5.0  # seconds after the status first reaches GOOD_STATUS before offering to save
GOOD_STATUS: int = 2  # calibration_status at or above this (Medium = 2, High = 3) is good enough to save
MAX_READ_ERRORS: int = 20  # failed IMU reads in a row before giving up, about 1 s of reads
# --mount: each pose is averaged over MOUNT_MEASURE_SEC and must be still, its magnitude within STILL_TOLERANCE of
# gravity and varying by at most STILL_SPREAD_MPS2
MOUNT_MEASURE_SEC: float = 3.0
STILL_TOLERANCE: float = 0.05  # fraction of GRAVITY_MPS2
STILL_SPREAD_MPS2: float = 0.1  # standard deviation of the magnitude while measuring
MIN_TILT_DEG: float = 5.0  # less tilt and device_x drowns in sensor noise
MAX_TILT_DEG: float = 30.0  # more and the frame may slip off the block
CHECK_OPPOSITE_MIN_DEG: float = 150.0  # the check pose must tip at least this far from pose 2's direction (180 = exact)
# Each face, in the order they're held: (axis name, axis index, sign of the reading when that side points up)
FACES: list[tuple[str, int, float]] = [
    ("+X", 0, 1.0), ("-X", 0, -1.0),
    ("+Y", 1, 1.0), ("-Y", 1, -1.0),
    ("+Z", 2, 1.0), ("-Z", 2, -1.0),
]
# Reports turned on after begin_calibration(): the accelerometer for the readings here, plus the game rotation vector
# and the magnetometer so the gyroscope and magnetometer are running for their calibration too
REPORTS: list[int] = [
    adafruit_bno08x.BNO_REPORT_ACCELEROMETER,
    adafruit_bno08x.BNO_REPORT_GAME_ROTATION_VECTOR,
    adafruit_bno08x.BNO_REPORT_MAGNETOMETER,
]

_bno: BNO08X_I2C
_read_errors: int = 0  # failed IMU reads in a row, see _read()
_saved: bool = False

T = TypeVar("T")
Vector = tuple[float, float, float]


def setup(calibrate: bool = True) -> None:
    """Connect to the IMU, start its calibration, then turn on the reports it calibrates from. Same I2C bus and
    address as src/sensing.py. The bus speed comes from dtparam=i2c_arm_baudrate in /boot/firmware/config.txt; on
    Linux, Blinka ignores a frequency passed to busio.I2C.

    Args:
        calibrate (bool): False only turns on the accelerometer, for --mount
    """
    global _bno
    try:
        i2c: busio.I2C = busio.I2C(board.SCL, board.SDA)
        _bno = BNO08X_I2C(i2c)
        if calibrate:
            _bno.begin_calibration()
            for report in REPORTS:
                _bno.enable_feature(report)
        else:
            _bno.enable_feature(adafruit_bno08x.BNO_REPORT_ACCELEROMETER)
    except Exception as e:
        print(f"Failed to initialize the BNO085 IMU: {e}")
        print("If this keeps happening, make sure nothing else is using the IMU, then power-cycle it")
        sys.exit(1)
    print("IMU initialized" + (", calibration running" if calibrate else ""))


def _read(read: Callable[[], T]) -> T | None:
    """Do one IMU read, skipping it (None) if it fails. Exits after MAX_READ_ERRORS failures in a row.

    Args:
        read (Callable[[], T]): The read, e.g. lambda: _bno.acceleration

    Returns:
        T | None: What the read returned, or None if it failed
    """
    global _read_errors
    try:
        value: T = read()
    except (OSError, RuntimeError, KeyError) as e:
        _read_errors += 1
        if _read_errors >= MAX_READ_ERRORS:
            print(f"\n{_read_errors} IMU reads in a row failed (last: {e!r}). Check the I2C cable, then run again")
            sys.exit(1)
        return None
    _read_errors = 0
    return value


def status_text() -> str:
    """The calibration status, as text for printing, e.g. "Medium Accuracy (2)"."""
    status: int | None = _read(lambda: _bno.calibration_status)
    if status is None:
        return "unread"
    return f"{adafruit_bno08x.REPORT_ACCURACY_STATUS[status]} ({status})"


def average_accel(duration_sec: float) -> tuple[float, float, float]:
    """Average the accelerometer over a stretch of time, skipping failed reads. Reading it also keeps the IMU's reports
    flowing, which the background calibration runs on.

    Args:
        duration_sec (float): How long to average over, in seconds

    Returns:
        tuple[float, float, float]: Average accelerometer reading in m/s^2 (x, y, z)
    """
    totals: list[float] = [0.0, 0.0, 0.0]
    count: int = 0
    skipped: int = 0
    end_time: float = time.monotonic() + duration_sec
    while time.monotonic() < end_time:
        reading: tuple[float, float, float] | None = _read(lambda: _bno.acceleration)
        if reading is not None:
            for axis in range(3):
                totals[axis] += reading[axis]
            count += 1
        else:
            skipped += 1
        time.sleep(SAMPLE_PERIOD_SEC)
    if count == 0:
        print("No accelerometer readings came back from the IMU")
        sys.exit(1)
    if skipped:
        print(f"  ({skipped} failed IMU reads skipped)")
    return totals[0] / count, totals[1] / count, totals[2] / count


def print_gravity(label: str, accel: tuple[float, float, float]) -> None:
    """Print an accelerometer reading and its magnitude compared to gravity.

    Args:
        label (str): What the reading is, e.g. "Before"
        accel (tuple[float, float, float]): Accelerometer reading in m/s^2 (x, y, z)
    """
    magnitude: float = math.sqrt(sum(value * value for value in accel))
    error_pct: float = 100.0 * (magnitude - GRAVITY_MPS2) / GRAVITY_MPS2
    print(f"{label}: X={accel[0]:7.3f} Y={accel[1]:7.3f} Z={accel[2]:7.3f} m/s^2 | "
          f"magnitude {magnitude:.3f} m/s^2 ({error_pct:+.1f}% vs {GRAVITY_MPS2})")


def wait_and_save() -> None:
    """Watch the calibration status every STATUS_PERIOD_SEC. Once it has reached GOOD_STATUS for STABLE_SEC, ask
    whether to save. Anything but 'S', or a save that fails, keeps calibrating and asks again later.
    """
    global _saved
    print(f"\nWaiting for the calibration status to reach Medium or High, then {STABLE_SEC:.0f} s more. "
          "If it stays Low or Unreliable, slowly turn the board about each of its axes.")
    good_since: float | None = None
    while True:
        time.sleep(STATUS_PERIOD_SEC)
        accel: tuple[float, float, float] | None = _read(lambda: _bno.acceleration)
        status: int | None = _read(lambda: _bno.calibration_status)
        if accel is None or status is None:
            continue
        magnitude: float = math.sqrt(sum(value * value for value in accel))
        print(f"\r  Accel magnitude {magnitude:6.3f} m/s^2 | Status: "
              f"{adafruit_bno08x.REPORT_ACCURACY_STATUS[status]} ({status})        ", end="", flush=True)

        if good_since is None and status >= GOOD_STATUS:
            good_since = time.monotonic()
        if good_since is None or time.monotonic() - good_since < STABLE_SEC:
            continue

        choice: str = input("\nStatus reached Medium or High. Enter 'S' to save to the IMU's flash, or anything else "
                            "to keep calibrating: ")
        good_since = None
        if choice.strip().lower() != "s":
            continue
        try:
            _bno.save_calibration_data()
        except RuntimeError as e:
            print(f"Saving the calibration failed: {e}. Still calibrating, it will offer to save again")
            continue
        _saved = True
        print("Calibration saved to the IMU's flash")
        return


def main() -> None:
    setup()

    # The calibration only changes once the board is turned onto its faces, so this still shows the saved calibration
    input("Rest the board still in any position, then press Enter to take a reading before calibrating...")
    print_gravity("Before", average_accel(MEASURE_SEC))

    print(f"Hold the board still on each face for {HOLD_SEC:.0f} s when prompted.")
    for axis_name, axis_index, up_sign in FACES:
        input(f"Place the board with its {axis_name} axis pointing straight up, then press Enter...")
        accel: tuple[float, float, float] = average_accel(HOLD_SEC)
        print_gravity(f"  {axis_name} up", accel)
        # The up axis should carry nearly all of gravity. If it doesn't, the board was likely on the wrong face
        if up_sign * accel[axis_index] < 0.8 * GRAVITY_MPS2:
            print(f"  Warning: {axis_name} read {accel[axis_index]:.3f} m/s^2, not close to "
                  f"{up_sign * GRAVITY_MPS2:+.2f}. Was the board on the right face and still?")
        print(f"  Calibration status: {status_text()}")

    wait_and_save()

    input("Rest the board still in any position, then press Enter to check the result...")
    print_gravity("After", average_accel(MEASURE_SEC))


# --- Mount (--mount) --------------------------------------------------------------------------------------------------
# Finds the device axes (sensing.IMU_DEVICE_AXES), fixed to the frame, not the patient:
#     device_x  along the body, toward the end of the frame marked "A"
#     device_y  straight up out of the frame
#     device_z  across the body, to the right when standing at the plunger facing end A
# Gravity alone only gives device_y, so the frame is measured flat, then tipped toward end A (a block under the two pads
# at the other end), whose reading's horizontal part points away from end A and gives device_x. A check pose tipped the
# other way has to come out opposite. Nothing is saved: it prints the constant to paste into src/sensing.py.

def dot(a: Vector, b: Vector) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: Vector, b: Vector) -> Vector:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def scale(a: Vector, k: float) -> Vector:
    return (a[0] * k, a[1] * k, a[2] * k)


def norm(a: Vector) -> float:
    return math.sqrt(dot(a, a))


def unit(a: Vector) -> Vector:
    return scale(a, 1.0 / norm(a))


def angle_deg(a: Vector, b: Vector) -> float:
    """Angle between two vectors, in degrees."""
    cosine: float = dot(a, b) / (norm(a) * norm(b))
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def horizontal(up: Vector, reading: Vector) -> Vector:
    """The part of a reading perpendicular to up: which way a tipped frame's gravity reading has shifted."""
    along_up: Vector = scale(up, dot(reading, up))
    return (reading[0] - along_up[0], reading[1] - along_up[1], reading[2] - along_up[2])


def compute_mount(flat_reading: Vector, end_a_tip_reading: Vector) -> tuple[Vector, Vector, Vector, float]:
    """Device axes, in IMU axes, from the flat pose and the pose tipped toward end A.

    Returns:
        tuple[Vector, Vector, Vector, float]: device_x, device_y, device_z (unit vectors), and the tilt between the
        two poses in degrees
    """
    device_y: Vector = unit(flat_reading)
    tipped: Vector = unit(end_a_tip_reading)
    # Leaning the top toward end A shifts the measured up away from end A, so toward end A is the opposite way
    device_x: Vector = unit(scale(horizontal(device_y, tipped), -1.0))
    # x cross y = z keeps them right-handed, and is already unit length since x and y are perpendicular units
    device_z: Vector = cross(device_x, device_y)
    return device_x, device_y, device_z, angle_deg(device_y, tipped)


def describe_axis(direction: Vector) -> str:
    """The IMU axis a direction is closest to and how far off it is, e.g. "-Y (7.8 deg off)"."""
    index: int = max(range(3), key=lambda i: abs(direction[i]))
    axis: list[float] = [0.0, 0.0, 0.0]
    axis[index] = math.copysign(1.0, direction[index])
    sign: str = "+" if direction[index] > 0 else "-"
    return f"{sign}{'XYZ'[index]} ({angle_deg(direction, (axis[0], axis[1], axis[2])):.1f} deg off)"


def measure_still(label: str) -> Vector:
    """Average the accelerometer over MOUNT_MEASURE_SEC, measuring again until the frame was still.

    Args:
        label (str): What the pose is, for printing, e.g. "Flat"

    Returns:
        Vector: Average accelerometer reading in m/s^2 (x, y, z)
    """
    while True:
        readings: list[Vector] = []
        end_time: float = time.monotonic() + MOUNT_MEASURE_SEC
        while time.monotonic() < end_time:
            reading: Vector | None = _read(lambda: _bno.acceleration)
            if reading is not None:
                readings.append(reading)
            time.sleep(SAMPLE_PERIOD_SEC)

        problems: list[str] = []
        if len(readings) < 0.5 * MOUNT_MEASURE_SEC / SAMPLE_PERIOD_SEC:
            problems.append(f"only {len(readings)} readings came back")
        else:
            mean: Vector = (statistics.fmean(r[0] for r in readings), statistics.fmean(r[1] for r in readings),
                            statistics.fmean(r[2] for r in readings))
            spread: float = statistics.pstdev(norm(r) for r in readings)
            print_gravity(f"  {label}", mean)
            print(f"  spread {spread:.3f} m/s^2")
            # Written so NaN fails too
            if not abs(norm(mean) - GRAVITY_MPS2) <= STILL_TOLERANCE * GRAVITY_MPS2:
                problems.append(f"the magnitude isn't within {STILL_TOLERANCE:.0%} of gravity")
            if not spread <= STILL_SPREAD_MPS2:
                problems.append("the reading changed while measuring")
            if not problems:
                return mean
        input(f"  Not still: {', and '.join(problems)}. Make sure nothing is touching the frame, then press Enter "
              "to measure again...")


def measure_mount() -> None:
    """Walk through the poses and print the device axes as sensing.IMU_DEVICE_AXES, to paste into src/sensing.py."""
    setup(calibrate=False)
    print('Mark one end of the frame "A" (along the body), if it isn\'t marked already. Keep everyone off the frame '
          f"while it measures, {MOUNT_MEASURE_SEC:.0f} s per pose.")

    input("\nPose 1: stand the frame flat on a level floor, then press Enter...")
    flat: Vector = measure_still("Flat")
    print(f"  device_y (up) is the IMU's {describe_axis(unit(flat))}")

    while True:
        input("\nPose 2: put a block under the two pads at the end OPPOSITE end A, so the top of the frame leans "
              f"toward end A. Aim for {MIN_TILT_DEG:.0f}-{MAX_TILT_DEG:.0f} deg of tilt (a block about a quarter of "
              "the distance between the two ends' pads), then press Enter...")
        tipped: Vector = measure_still("Tipped toward end A")
        device_x, device_y, device_z, tilt = compute_mount(flat, tipped)
        if tilt < MIN_TILT_DEG:
            print(f"  Only {tilt:.1f} deg of tilt, it needs at least {MIN_TILT_DEG:.0f}. Use a thicker block")
        elif tilt > MAX_TILT_DEG:
            print(f"  {tilt:.1f} deg of tilt, more than {MAX_TILT_DEG:.0f}. Use a thinner block")
        else:
            print(f"  Tilt {tilt:.1f} deg")
            break

    input("\nCheck: move the block under end A's two pads instead, so the top leans away from end A, then press "
          "Enter...")
    check: Vector = measure_still("Tipped away from end A")
    check_tilt: float = angle_deg(device_y, check)
    # The two tipped poses should have shifted gravity in opposite horizontal directions
    check_opposite: float = angle_deg(horizontal(device_y, unit(tipped)), horizontal(device_y, unit(check)))
    passed: bool = check_tilt >= MIN_TILT_DEG and check_opposite >= CHECK_OPPOSITE_MIN_DEG
    print(f"  Tilt {check_tilt:.1f} deg, {check_opposite:.1f} deg from pose 2's direction "
          f"(180 is exactly opposite, needs at least {CHECK_OPPOSITE_MIN_DEG:.0f}): {'passed' if passed else 'FAILED'}")

    print("\nDevice axes, in IMU axes:")
    for name, axis, meaning in (("device_x", device_x, "toward end A"),
                                ("device_y", device_y, "up"),
                                ("device_z", device_z, "right, facing end A")):
        print(f"  {name}  ({axis[0]:+.4f}, {axis[1]:+.4f}, {axis[2]:+.4f})  {meaning:<18}  IMU {describe_axis(axis)}")
    if not passed:
        print("\nThe check didn't come out tipped the opposite way. Was the block under end A's pads, and the frame "
              "still? Measure again before using these axes.")
        return

    print("\nPaste this over IMU_DEVICE_AXES in src/sensing.py, and update the date in the comment above it:\n")
    print("IMU_DEVICE_AXES: tuple[tuple[float, float, float], tuple[float, float, float], tuple[float, float, float]] = (")
    for axis in (device_x, device_y, device_z):
        print(f"    ({axis[0]:.5f}, {axis[1]:.5f}, {axis[2]:.5f}),")
    print(")")


if __name__ == "__main__":
    mount: bool = "--mount" in sys.argv[1:]
    try:
        if mount:
            measure_mount()
        else:
            main()
    except KeyboardInterrupt:
        print("\nStopped. " + ("" if mount else "The calibration was saved." if _saved else "Nothing was saved."))
