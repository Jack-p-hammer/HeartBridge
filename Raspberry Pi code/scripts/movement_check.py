"""
Run the IMU's movement checks on their own, without the state machine, motor or steppers: the tilt check and the shove
check, either of which failing is a kneel failure. Uses src/sensing.py's real code: the device axes
(sensing.IMU_DEVICE_AXES), the BNO085's game rotation vector (a quaternion) for tilt and its accelerometer for shoves,
the tilt baseline, the averaging and the compression limits.

    1. Sets up the IMU, checks the device axes, and checks up from the quaternion agrees with up from the accelerometer
       (the frame has to be still for this).
    2. Waits for Enter: press it once the frame is placed, to simulate compressions starting. That starts the tilt
       baseline, the same as zeroing does in src/main.py. Both checks wait for it (about a second).
    3. Reads the IMU every LOOP_TICK_SEC, like main.py, and prints a line every PRINT_SEC: the game rotation vector
       (i, j, k, real) and the accelerometer reading in device axes, the tilt since the baseline (from the quaternion,
       in any direction) with the tilt check's verdict, and the shove (from the accelerometer) with the shove check's
       verdict.
       A tilt check failure and the start of a shove are printed straight away, and so is the end of each shove (once the
       shove check has passed for SHOVE_MERGE_SEC, so a push and its stop count as one), with its peak.
    4. Ctrl+C stops it and prints the largest tilt and shove seen.

Device axes: x along the body toward end A, y up, z across the body to the right when facing end A. Tilt is in degrees
since the baseline, in any direction. Shove is in m/s^2, positive while the frame speeds up toward end A (x) / to the
right (z): a push reads one sign, then the other as it stops.
The verdicts are shown whatever KNEEL_FAILURE_ENFORCED is set to; nothing is stopped here. Every
read also goes to Logs/imu_movement_check_<timestamp>.csv, which scripts/plot_imu_log.py plots (its motor columns are
blank or 0, there's no motor here).

Usage (from the Raspberry Pi code folder, on the Pi, with src/main.py not running):
    python scripts/movement_check.py
    python scripts/movement_check.py --tilt 4                     # another tilt limit, degrees
    python scripts/movement_check.py --shove-x 2 --shove-z 2.5    # other shove limits, m/s^2
    python scripts/movement_check.py --no-log                     # don't write the CSV
"""

import argparse
import logging
import sys
import time
from datetime import datetime
from pathlib import Path

import board
import busio
from adafruit_bno08x.i2c import BNO08X_I2C

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))

import sensing  # noqa: E402  (after the sys.path change)
from Enums.control_modes import ControlMode  # noqa: E402
from Enums.error_codes import ErrorCode  # noqa: E402

LOOP_TICK_SEC: float = 0.02  # seconds between reads, same as main.py's LOOP_TICK_SEC
PRINT_SEC: float = 0.2  # seconds between printed lines
MAX_READ_ERRORS: int = 20  # failed IMU reads in a row before giving up
# With the frame still, up from the quaternion should be up from the accelerometer to within this. If not, the
# quaternion isn't what sensing.py expects and tilt can't be trusted
ORIENTATION_AGREE_DEG: float = 10.0
# Failing stretches closer than this are one shove (a push and its stop), same as scripts/plot_imu_log.py
SHOVE_MERGE_SEC: float = 0.3
LOG_DIR: Path = Path(__file__).resolve().parent.parent / "Logs"

Pair = tuple[float, float]


def setup(log: bool) -> Path | None:
    """Connect to the IMU the way sensing.init_sensors() does, load the mount calibration, and open the CSV log.

    Returns:
        Path | None: The CSV log's path, or None without one
    """
    try:
        sensing._i2c = busio.I2C(board.SCL, board.SDA)
        sensing._bno = BNO08X_I2C(sensing._i2c)
        sensing._enable_imu_reports()
    except Exception as e:
        print(f"Failed to initialize the BNO085 IMU: {e}")
        print("Make sure nothing else is using the IMU (src/main.py), then power-cycle it if this keeps happening")
        sys.exit(1)
    if sensing._check_imu_device_axes() != ErrorCode.NORMAL_OPERATION:
        sys.exit(1)  # sensing has logged why
    print("IMU initialized, device axes checked")

    # With the frame still, up from the quaternion is up from the accelerometer. Either way up counts: tilt compares up
    # with up, so a world with z down doesn't matter
    try:
        reading = sensing.read_IMU()
        if reading is None:
            raise RuntimeError("IMU read returned None")
        accel, quaternion = reading
        angle: float = sensing._angle_deg(sensing._up_from_quaternion(quaternion), accel)
    except Exception as e:
        print(f"Couldn't check the IMU's orientation: {e}")
        sys.exit(1)
    disagree_deg: float = min(angle, 180.0 - angle)
    verdict: str = ("ok" if disagree_deg <= ORIENTATION_AGREE_DEG else
                    f"FAILED, more than {ORIENTATION_AGREE_DEG:g}: tilt can't be trusted. Was the frame moving? If "
                    f"not, the quaternion isn't in the convention sensing.py expects")
    print(f"Orientation check: up from the quaternion is {disagree_deg:.1f} deg from up from the accelerometer ({verdict})")

    if not log:
        return None
    log_path: Path = LOG_DIR / f"imu_movement_check_{datetime.now():%Y-%m-%d_%H-%M-%S}.csv"
    sensing._open_imu_log(log_path)
    return log_path


def tilt_text(tilt_deg: float | None) -> str:
    """8 characters: the tilt, or a placeholder while the tilt baseline is taken."""
    return f"{'(base)':^8}" if tilt_deg is None else f"{tilt_deg:8.2f}"


def pair_text(pair: Pair | None) -> str:
    """15 characters: the pair, or a placeholder while the tilt baseline is taken."""
    return f"{'(baseline)':^15}" if pair is None else f"{pair[0]:+7.2f} {pair[1]:+7.2f}"


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the tilt and shove checks on their own and print what "
                                                 "they see.")
    parser.add_argument("--tilt", type=float, help="tilt limit in any direction, degrees (default: sensing.py's)")
    parser.add_argument("--shove-x", type=float, help="shove limit along device_x, m/s^2 (default: sensing.py's)")
    parser.add_argument("--shove-z", type=float, help="shove limit along device_z, m/s^2 (default: sensing.py's)")
    parser.add_argument("--no-log", action="store_true", help="don't write the CSV log")
    args = parser.parse_args()

    # sensing logs the baseline and the calibration as INFO, show those alongside the printed lines
    logging.basicConfig(level=logging.INFO, format="  [sensing] %(message)s")
    defaults: sensing.SensorLimits = sensing.compression_limits
    limits = sensing.SensorLimits(
        tilt_deg=args.tilt if args.tilt is not None else defaults.tilt_deg,
        shove_x_mps2=args.shove_x if args.shove_x is not None else defaults.shove_x_mps2,
        shove_z_mps2=args.shove_z if args.shove_z is not None else defaults.shove_z_mps2,
    )

    log_path: Path | None = setup(not args.no_log)
    if log_path is not None:
        print(f"Logging every read to {log_path}")
    print(f"Tilt check: tilt limit {limits.tilt_deg:g} deg in any direction. Baseline: the first "
          f"{sensing.TILT_BASELINE_SEC:g} s, then tilt from each read's quaternion")
    print(f"Shove check: limits +-{limits.shove_x_mps2:g} m/s^2 along device_x, +-{limits.shove_z_mps2:g} m/s^2 along "
          f"device_z. The last {sensing.SHOVE_RECENT_WINDOW_SEC:g} s of accelerometer reads minus their average over "
          f"{sensing.SHOVE_GRAVITY_WINDOW_SEC:.2f} s")
    input("\nPlace the frame, then press Enter to simulate compressions starting (Ctrl+C stops)...")

    sensing.reset_kneel_failure_checks()
    start: float = time.monotonic()
    next_print: float = start
    reads: int = 0
    read_errors: int = 0
    tilt_failed_reads: int = 0
    max_tilt: float = 0.0
    max_shove: list[float] = [0.0, 0.0]
    was_failing: bool | None = None  # the tilt check's last verdict, None before the baseline
    shoves: int = 0
    shove_active: bool = False  # a shove is under way, see SHOVE_MERGE_SEC
    shove_start: float = 0.0
    shove_last_seen: float = 0.0
    shove_peak: list[float] = [0.0, 0.0]  # the current shove's largest reading, signed

    print(f"\n{'time':>7}  {'quaternion i/j/k/real':^27}  {'accel x/y/z m/s^2':^20}  {'tilt deg':^8}  tilt   "
          f"{'shove x/z m/s^2':^15}  shove")
    try:
        while True:
            tick_start: float = time.monotonic()
            try:
                reading = sensing.read_IMU()
                if reading is None:
                    raise RuntimeError("IMU read returned None")
                accel, quaternion = reading
            except Exception as e:
                read_errors += 1
                print(f"  IMU read failed ({read_errors} in a row): {e}")
                if read_errors >= MAX_READ_ERRORS:
                    print("Too many failed reads in a row. Check the I2C cable, then run again")
                    break
                time.sleep(LOOP_TICK_SEC)
                continue
            read_errors = 0

            # The same steps as sensing.read_sensors(ControlMode.COMPRESSIONS), minus the motor
            tilt_deg: float | None = sensing._update_tilt(quaternion, tick_start)
            sensing._update_shove(accel, tick_start)
            shove: Pair | None = sensing._shove_mps2()
            tilt_failing: bool = sensing.tilt_exceeded(limits, tilt_deg)
            shoving: bool = sensing.shove_detected(limits, shove)
            sensing._log_imu_row(ControlMode.COMPRESSIONS, limits, accel, quaternion, 0.0, tilt_deg, shove)
            reads += 1
            tilt_failed_reads += tilt_failing
            if tilt_deg is not None:
                max_tilt = max(max_tilt, tilt_deg)
            if shove is not None:
                max_shove = [max(max_shove[0], abs(shove[0])), max(max_shove[1], abs(shove[1]))]

            # What changed this read, noted at the end of the line
            notes: list[str] = []
            if tilt_deg is not None and tilt_failing != was_failing:
                if tilt_failing:
                    notes.append("tilt check failed")
                elif was_failing:
                    notes.append("tilt check passing again")
                was_failing = tilt_failing
            if shoving and shove is not None:
                if not shove_active:
                    shove_active = True
                    shoves += 1
                    shove_start = tick_start
                    shove_peak = [0.0, 0.0]
                    notes.append("shove")
                shove_last_seen = tick_start
                shove_peak = [shove[axis] if abs(shove[axis]) > abs(shove_peak[axis]) else shove_peak[axis]
                              for axis in range(2)]
            elif shove_active and tick_start - shove_last_seen >= SHOVE_MERGE_SEC:
                shove_active = False
                notes.append(f"shove over: past the limits for {shove_last_seen - shove_start:.2f} s, peak "
                             f"{shove_peak[0]:+.2f} along device_x, {shove_peak[1]:+.2f} along device_z")

            if tick_start >= next_print or notes:
                device = sensing._to_device_axes(accel)
                tilt_verdict: str = "wait" if tilt_deg is None else ("FAIL" if tilt_failing else "pass")
                shove_verdict: str = "wait" if shove is None else ("SHOVE" if shoving else "pass")
                print(f"{tick_start - start:6.2f}s  {quaternion[0]:+6.3f} {quaternion[1]:+6.3f} {quaternion[2]:+6.3f} "
                      f"{quaternion[3]:+6.3f}  {device[0]:+6.2f} {device[1]:+6.2f} {device[2]:+6.2f}  "
                      f"{tilt_text(tilt_deg)}  {tilt_verdict:<5}  "
                      f"{pair_text(shove)}  {shove_verdict:<5}" + (f"  <- {'; '.join(notes)}" if notes else ""))
                next_print = tick_start + PRINT_SEC

            time.sleep(max(0.0, LOOP_TICK_SEC - (time.monotonic() - tick_start)))
    except KeyboardInterrupt:
        pass
    finally:
        sensing.close_imu_log()

    elapsed: float = time.monotonic() - start
    print(f"\nStopped after {elapsed:.1f} s, {reads} reads ({reads / elapsed if elapsed > 0 else 0:.0f} a second).")
    print(f"  Tilt:  largest {max_tilt:.2f} deg. {tilt_failed_reads} reads failed the tilt check")
    print(f"  Shove: largest {max_shove[0]:.2f} m/s^2 along device_x, {max_shove[1]:.2f} m/s^2 along device_z. "
          f"{shoves} shove{'' if shoves == 1 else 's'} past the limits")
    if log_path is not None:
        print(f"Log: {log_path} (plot it with python scripts/plot_imu_log.py {log_path.relative_to(LOG_DIR.parent)})")


if __name__ == "__main__":
    main()
