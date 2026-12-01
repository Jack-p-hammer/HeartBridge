"""
One-time BNO085 calibration. Run with the IMU on its final board, then the result is saved to the IMU's own flash and
loads by itself at every power-up, so src/sensing.py needs no changes.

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

Usage (from the Raspberry Pi code folder, on the Pi):
    python scripts/imu_calibrate.py
"""

import math
import sys
import time
from typing import Callable, TypeVar

import board
import busio
import adafruit_bno08x
from adafruit_bno08x.i2c import BNO08X_I2C

GRAVITY_MPS2: float = 9.81  # what the accelerometer magnitude should read at rest, same as src/sensing.py's limits
HOLD_SEC: float = 5.0  # seconds to hold the board still on each face
MEASURE_SEC: float = 2.0  # seconds averaged for the before and after gravity readings
SAMPLE_PERIOD_SEC: float = 0.05  # seconds between accelerometer reads, same as main.py's loop tick
STATUS_PERIOD_SEC: float = 0.1  # seconds between calibration status reads while waiting to save
STABLE_SEC: float = 5.0  # seconds after the status first reaches GOOD_STATUS before offering to save
GOOD_STATUS: int = 2  # calibration_status at or above this (Medium = 2, High = 3) is good enough to save
MAX_READ_ERRORS: int = 20  # failed IMU reads in a row before giving up, about 1 s of reads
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


def setup() -> None:
    """Connect to the IMU, start its calibration, then turn on the reports it calibrates from. Same I2C bus and
    address as src/sensing.py. The bus speed comes from dtparam=i2c_arm_baudrate in /boot/firmware/config.txt; on
    Linux, Blinka ignores a frequency passed to busio.I2C."""
    global _bno
    try:
        i2c: busio.I2C = busio.I2C(board.SCL, board.SDA)
        _bno = BNO08X_I2C(i2c)
        _bno.begin_calibration()
        for report in REPORTS:
            _bno.enable_feature(report)
    except Exception as e:
        print(f"Failed to initialize the BNO085 IMU: {e}")
        print("If this keeps happening, make sure nothing else is using the IMU, then power-cycle it")
        sys.exit(1)
    print("IMU initialized, calibration running")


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


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nStopped. " + ("The calibration was saved." if _saved else "Nothing was saved."))
