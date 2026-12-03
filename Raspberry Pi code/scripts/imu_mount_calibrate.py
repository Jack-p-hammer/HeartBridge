"""
One-time IMU mount calibration: finds which way the IMU's axes point inside the frame and saves it to imu_mount.json,
in the Raspberry Pi code folder. Run it once the IMU is fixed in its final place, and again whenever it's remounted.
It changes nothing on the IMU itself (scripts/imu_calibrate.py is the sensor's own calibration).

The device axes are fixed to the frame, not the patient, since the frame works either way round on a patient:
    device_x  along the body, toward the end of the frame marked "A"
    device_y  straight up out of the frame
    device_z  across the body, to the right when standing at the plunger facing end A
They're right-handed (device_x x device_y = device_z). Which end of the patient end A faces changes from run to run, so
checks along device_x or device_z should treat both directions alike.

Gravity alone only gives device_y, so the frame is measured in two poses:
    1. Flat: the reading's direction is device_y.
    2. Tipped toward end A: a block under the two pads at the other end leans the top of the frame toward end A. The
       reading's horizontal part then points the opposite way, away from end A, which gives device_x.
Then a check pose, with the block under end A's two pads instead, has to come out tipped the opposite way.

Saved as unit vectors in IMU axes. They're the rows of the rotation from IMU axes to device axes: for an IMU reading a,
the reading in device axes is (device_x . a, device_y . a, device_z . a).

Each pose is averaged over MEASURE_SEC and must be still: the magnitude within STILL_TOLERANCE of gravity, and not
varying by more than STILL_SPREAD_MPS2 while measuring. Ctrl+C at any point quits without saving.

Usage (from the Raspberry Pi code folder, on the Pi, with nothing else using the IMU):
    python scripts/imu_mount_calibrate.py
"""

import json
import math
import statistics
import sys
import time
from datetime import datetime
from pathlib import Path
from typing import Callable, TypeVar

import board
import busio
import adafruit_bno08x
from adafruit_bno08x.i2c import BNO08X_I2C

MOUNT_FILE: Path = Path(__file__).resolve().parent.parent / "imu_mount.json"
# Which axis names the file uses: 2 is device_y up and device_z right. Must match sensing.IMU_MOUNT_AXES_VERSION, which
# refuses files from before (device_y across and left, device_z up)
AXES_VERSION: int = 2
GRAVITY_MPS2: float = 9.81  # same as src/sensing.py
STILL_TOLERANCE: float = 0.05  # fraction of GRAVITY_MPS2 a still reading may be off by, same as sensing.IMU_ZERO_TOLERANCE
STILL_SPREAD_MPS2: float = 0.1  # most the magnitude may vary (standard deviation) while measuring a still pose
MEASURE_SEC: float = 3.0  # seconds averaged for each pose
SAMPLE_PERIOD_SEC: float = 0.05  # seconds between accelerometer reads
MIN_TILT_DEG: float = 5.0  # less tilt and device_x drowns in sensor noise
MAX_TILT_DEG: float = 30.0  # more and the frame may slip off the block
CHECK_OPPOSITE_MIN_DEG: float = 150.0  # the check pose must tip at least this far from pose 2's direction (180 = exact)
MAX_READ_ERRORS: int = 20  # failed IMU reads in a row before giving up, about 1 s of reads

Vector = tuple[float, float, float]
T = TypeVar("T")

_bno: BNO08X_I2C
_read_errors: int = 0  # failed IMU reads in a row, see _read()
_saved: bool = False


# --- Vector math -----------------------------------------------------------------------------------------------------

def dot(a: Vector, b: Vector) -> float:
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


def cross(a: Vector, b: Vector) -> Vector:
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def scale(a: Vector, k: float) -> Vector:
    return (a[0] * k, a[1] * k, a[2] * k)


def subtract(a: Vector, b: Vector) -> Vector:
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def norm(a: Vector) -> float:
    return math.sqrt(dot(a, a))


def unit(a: Vector) -> Vector:
    return scale(a, 1.0 / norm(a))


def angle_deg(a: Vector, b: Vector) -> float:
    """Angle between two vectors, in degrees."""
    cosine: float = dot(a, b) / (norm(a) * norm(b))
    return math.degrees(math.acos(max(-1.0, min(1.0, cosine))))


def horizontal(up: Vector, reading: Vector) -> Vector:
    """The part of a reading perpendicular to up, i.e. which way a tipped frame's gravity reading has shifted."""
    return subtract(reading, scale(up, dot(reading, up)))


def compute_mount(flat_reading: Vector, end_a_tip_reading: Vector) -> tuple[Vector, Vector, Vector, float]:
    """Device axes, in IMU axes, from the flat pose and the pose tipped toward end A.

    Args:
        flat_reading (Vector): Average accelerometer reading with the frame flat, m/s^2
        end_a_tip_reading (Vector): Average reading with the top of the frame leaning toward end A, m/s^2

    Returns:
        tuple[Vector, Vector, Vector, float]: device_x, device_y, device_z (unit vectors), and the tilt between the
        two poses in degrees
    """
    device_y: Vector = unit(flat_reading)
    tipped: Vector = unit(end_a_tip_reading)
    # Leaning the top toward end A shifts the measured up away from end A, so toward end A is the opposite way
    device_x: Vector = unit(scale(horizontal(device_y, tipped), -1.0))
    # x x y = z keeps the axes right-handed. Already a unit vector, since device_x and device_y are perpendicular units
    device_z: Vector = cross(device_x, device_y)
    return device_x, device_y, device_z, angle_deg(device_y, tipped)


def describe_axis(direction: Vector) -> str:
    """The IMU axis a direction is closest to and how far off it is, e.g. "-Y (7.8 deg off)"."""
    index: int = max(range(3), key=lambda i: abs(direction[i]))
    axis: list[float] = [0.0, 0.0, 0.0]
    axis[index] = math.copysign(1.0, direction[index])
    sign: str = "+" if direction[index] > 0 else "-"
    return f"{sign}{'XYZ'[index]} ({angle_deg(direction, (axis[0], axis[1], axis[2])):.1f} deg off)"


# --- IMU -------------------------------------------------------------------------------------------------------------

def setup() -> None:
    """Connect to the IMU and turn on its accelerometer report. Same I2C bus and address as src/sensing.py."""
    global _bno
    try:
        i2c: busio.I2C = busio.I2C(board.SCL, board.SDA)
        _bno = BNO08X_I2C(i2c)
        _bno.enable_feature(adafruit_bno08x.BNO_REPORT_ACCELEROMETER)
    except Exception as e:
        print(f"Failed to initialize the BNO085 IMU: {e}")
        print("If this keeps happening, make sure nothing else is using the IMU, then power-cycle it")
        sys.exit(1)
    print("IMU initialized")


def _read(read: Callable[[], T]) -> T | None:
    """Do one IMU read, skipping it (None) if it fails, e.g. Errno 5 when the cable flexes. Exits after
    MAX_READ_ERRORS failures in a row.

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


def measure_still(label: str) -> Vector:
    """Average the accelerometer over MEASURE_SEC, measuring again until the frame was still.

    Args:
        label (str): What the pose is, for printing, e.g. "Flat"

    Returns:
        Vector: Average accelerometer reading in m/s^2 (x, y, z)
    """
    while True:
        readings: list[Vector] = []
        end_time: float = time.monotonic() + MEASURE_SEC
        while time.monotonic() < end_time:
            reading: Vector | None = _read(lambda: _bno.acceleration)
            if reading is not None:
                readings.append(reading)
            time.sleep(SAMPLE_PERIOD_SEC)

        problems: list[str] = []
        if len(readings) < 0.5 * MEASURE_SEC / SAMPLE_PERIOD_SEC:
            problems.append(f"only {len(readings)} readings came back")
        else:
            mean: Vector = (statistics.fmean(r[0] for r in readings), statistics.fmean(r[1] for r in readings),
                            statistics.fmean(r[2] for r in readings))
            magnitude: float = norm(mean)
            spread: float = statistics.pstdev(norm(r) for r in readings)
            print(f"  {label}: X={mean[0]:7.3f} Y={mean[1]:7.3f} Z={mean[2]:7.3f} m/s^2 | magnitude {magnitude:.3f} "
                  f"({100.0 * (magnitude - GRAVITY_MPS2) / GRAVITY_MPS2:+.1f}% vs {GRAVITY_MPS2}), spread {spread:.3f}")
            # Written so NaN fails too
            if not abs(magnitude - GRAVITY_MPS2) <= STILL_TOLERANCE * GRAVITY_MPS2:
                problems.append(f"the magnitude isn't within {STILL_TOLERANCE:.0%} of gravity")
            if not spread <= STILL_SPREAD_MPS2:
                problems.append("the reading changed while measuring")
            if not problems:
                return mean
        input(f"  Not still: {', and '.join(problems)}. Make sure nothing is touching the frame, then press Enter "
              "to measure again...")


# --- Calibration -----------------------------------------------------------------------------------------------------

def save(device_x: Vector, device_y: Vector, device_z: Vector, details: dict) -> bool:
    """Write imu_mount.json, asking first if one already exists.

    Returns:
        bool: True if it was written
    """
    global _saved
    if MOUNT_FILE.exists():
        answer: str = input(f"{MOUNT_FILE.name} already exists. Overwrite it? (y/N): ")
        if answer.strip().lower() != "y":
            print("Not saved")
            return False
    data: dict = {
        "device_x": [round(value, 5) for value in device_x],
        "device_y": [round(value, 5) for value in device_y],
        "device_z": [round(value, 5) for value in device_z],
        "axes_version": AXES_VERSION,
        **details,
        "created": datetime.now().isoformat(timespec="seconds"),
        "note": "Unit vectors in IMU axes, written by scripts/imu_mount_calibrate.py. device_x: toward end A, device_y: "
                "up, device_z: right when facing end A. For an IMU reading a, the reading in device axes is "
                "(device_x . a, device_y . a, device_z . a)",
    }
    MOUNT_FILE.write_text(json.dumps(data, indent=2) + "\n")
    _saved = True
    print(f"Saved to {MOUNT_FILE}")
    return True


def main() -> None:
    setup()
    print('Mark one end of the frame "A" (along the body), if it isn\'t marked already. Keep everyone off the frame '
          f"while it measures, {MEASURE_SEC:.0f} s per pose.")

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
              "still? Run again before trusting these axes.")
        if input("Save anyway? (y/N): ").strip().lower() != "y":
            print("Not saved")
            return

    save(device_x, device_y, device_z, {
        "tilt_deg": round(tilt, 2),
        "check_tilt_deg": round(check_tilt, 2),
        "check_opposite_deg": round(check_opposite, 2),
        "check_passed": passed,
        "flat_magnitude_mps2": round(norm(flat), 4),
    })


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped. " + ("imu_mount.json was saved." if _saved else "Nothing was saved."))
