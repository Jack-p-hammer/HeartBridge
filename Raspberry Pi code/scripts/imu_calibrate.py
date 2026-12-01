"""
One-time BNO085 accelerometer calibration. Run with the IMU on its final board, then the result is saved to the IMU's
own flash and loads by itself at every power-up, so src/sensing.py needs no changes.

The BNO085 calibrates itself in the background, but the accelerometer only does so once it's been held still in
several different orientations. This walks through all 6 faces (each axis pointing up, then down), holds each for
HOLD_SEC, then saves the calibration.

The library can't report the accelerometer's calibration status (calibration_status is the magnetometer's), so the
check is the gravity reading: before and after, it prints the magnitude of the accelerometer reading, which should be
close to 9.81 m/s^2 at rest. It also prints each face's average reading. A face reads about +9.81 on the axis pointing
up. If every face reads low by the same amount, the error is in the scale; if the up and down faces of an axis read
different sizes, it's an offset on that axis.

Keep the board still while each face is held. Ctrl+C before the save step stops without this script saving anything.

Usage (from the Raspberry Pi code folder, on the Pi):
    python scripts/imu_calibrate.py
"""

import math
import sys
import time

import board
import busio
import adafruit_bno08x
from adafruit_bno08x.i2c import BNO08X_I2C

GRAVITY_MPS2: float = 9.81  # what the accelerometer magnitude should read at rest, same as src/sensing.py's limits
HOLD_SEC: float = 5.0  # seconds to hold the board still on each face
MEASURE_SEC: float = 2.0  # seconds averaged for the before and after gravity readings
SAMPLE_PERIOD_SEC: float = 0.05  # seconds between accelerometer reads, same as main.py's loop tick
# Each face, in the order they're held: (axis name, axis index, sign of the reading when that side points up)
FACES: list[tuple[str, int, float]] = [
    ("+X", 0, 1.0), ("-X", 0, -1.0),
    ("+Y", 1, 1.0), ("-Y", 1, -1.0),
    ("+Z", 2, 1.0), ("-Z", 2, -1.0),
]

_bno: BNO08X_I2C


def setup() -> None:
    """Connect to the IMU and turn on its accelerometer report. Same I2C setup and address as src/sensing.py."""
    global _bno
    try:
        i2c: busio.I2C = busio.I2C(board.SCL, board.SDA)
        _bno = BNO08X_I2C(i2c)
        _bno.enable_feature(adafruit_bno08x.BNO_REPORT_ACCELEROMETER)
    except Exception as e:
        print(f"Failed to initialize the BNO085 IMU: {e}")
        sys.exit(1)
    print("IMU initialized")


def average_accel(duration_sec: float) -> tuple[float, float, float]:
    """Average the accelerometer over a stretch of time. Reading it also keeps the IMU's reports flowing, which the
    background calibration runs on.

    Args:
        duration_sec (float): How long to average over, in seconds

    Returns:
        tuple[float, float, float]: Average accelerometer reading in m/s^2 (x, y, z)
    """
    global _bno
    totals: list[float] = [0.0, 0.0, 0.0]
    count: int = 0
    end_time: float = time.monotonic() + duration_sec
    while time.monotonic() < end_time:
        reading: tuple[float, float, float] | None = _bno.acceleration
        if reading is not None:
            for axis in range(3):
                totals[axis] += reading[axis]
            count += 1
        time.sleep(SAMPLE_PERIOD_SEC)
    if count == 0:
        print("No accelerometer readings came back from the IMU")
        sys.exit(1)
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


def main() -> None:
    global _bno
    setup()

    input("Rest the board still in any position, then press Enter to take a reading before calibrating...")
    print_gravity("Before", average_accel(MEASURE_SEC))

    _bno.begin_calibration()
    print(f"Calibration started. Hold the board still on each face for {HOLD_SEC:.0f} s when prompted.")

    for axis_name, axis_index, up_sign in FACES:
        input(f"Place the board with its {axis_name} axis pointing straight up, then press Enter...")
        accel: tuple[float, float, float] = average_accel(HOLD_SEC)
        print_gravity(f"  {axis_name} up", accel)
        # The up axis should carry nearly all of gravity. If it doesn't, the board was likely on the wrong face
        if up_sign * accel[axis_index] < 0.8 * GRAVITY_MPS2:
            print(f"  Warning: {axis_name} read {accel[axis_index]:.3f} m/s^2, not close to "
                  f"{up_sign * GRAVITY_MPS2:+.2f}. Was the board on the right face and still?")

    try:
        _bno.save_calibration_data()
    except RuntimeError as e:
        print(f"Saving the calibration failed: {e}")
        sys.exit(1)
    print("Calibration saved to the IMU's flash")

    input("Rest the board still in any position, then press Enter to check the result...")
    print_gravity("After", average_accel(MEASURE_SEC))


if __name__ == "__main__":
    main()
