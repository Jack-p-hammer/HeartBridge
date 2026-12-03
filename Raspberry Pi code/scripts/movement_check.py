"""
Run the IMU's movement checks on their own, without the state machine, motor or steppers: the kneel (tilt) check and the
shove check. Uses src/sensing.py's real code: the IMU mount calibration (imu_mount.json), the tilt baseline, the
averaging and the compression limits.

    1. Sets up the IMU and loads imu_mount.json.
    2. Waits for Enter: press it once the frame is placed, to simulate compressions starting. That starts the tilt
       baseline, the same as zeroing does in src/main.py. Both checks wait for it (about a second).
    3. Reads the IMU every LOOP_TICK_SEC, like main.py, and prints a line every PRINT_SEC: the reading in IMU and device
       axes, the tilt since the baseline with the kneel check's verdict, and the shove with the shove check's verdict.
       A kneel failure and the start of a shove are printed straight away, and so is the end of each shove (once the
       shove check has passed for sensing.SHOVE_MERGE_SEC, so a push and its stop count as one), with its peak.
    4. Ctrl+C stops it and prints the largest tilt and shove seen.

Device axes: x along the body toward end A, y up, z across the body to the right when facing end A. Tilt is in degrees
since the baseline, positive when the top leans toward end A (x) / to the right (z). Shove is in m/s^2, positive while
the frame speeds up toward end A (x) / to the right (z): a push reads one sign, then the other as it stops.
The verdicts are shown whatever KNEEL_CHECK_ENABLED and SHOVE_CHECK_ENABLED are set to; nothing is stopped here. Every
read also goes to Logs/imu_movement_check_<timestamp>.csv, which scripts/plot_imu_log.py plots (its motor columns are
blank or 0, there's no motor here).

Usage (from the Raspberry Pi code folder, on the Pi, with src/main.py not running):
    python scripts/movement_check.py
    python scripts/movement_check.py --tilt-x 4 --tilt-z 6        # other tilt limits, degrees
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
        sensing._enable_imu_accelerometer()
    except Exception as e:
        print(f"Failed to initialize the BNO085 IMU: {e}")
        print("Make sure nothing else is using the IMU (src/main.py), then power-cycle it if this keeps happening")
        sys.exit(1)
    if sensing._load_imu_mount() != ErrorCode.NORMAL_OPERATION:
        sys.exit(1)  # sensing has logged why
    print("IMU initialized, mount calibration loaded")

    if not log:
        return None
    log_path: Path = LOG_DIR / f"imu_movement_check_{datetime.now():%Y-%m-%d_%H-%M-%S}.csv"
    sensing._open_imu_log(log_path)
    return log_path


def pair_text(pair: Pair | None) -> str:
    """15 characters: the pair, or a placeholder while the tilt baseline is taken."""
    return f"{'(baseline)':^15}" if pair is None else f"{pair[0]:+7.2f} {pair[1]:+7.2f}"


def main() -> None:
    parser = argparse.ArgumentParser(description="Run the kneel (tilt) and shove checks on their own and print what "
                                                 "they see.")
    parser.add_argument("--tilt-x", type=float, help="tilt limit along device_x, degrees (default: sensing.py's)")
    parser.add_argument("--tilt-z", type=float, help="tilt limit along device_z, degrees (default: sensing.py's)")
    parser.add_argument("--shove-x", type=float, help="shove limit along device_x, m/s^2 (default: sensing.py's)")
    parser.add_argument("--shove-z", type=float, help="shove limit along device_z, m/s^2 (default: sensing.py's)")
    parser.add_argument("--no-log", action="store_true", help="don't write the CSV log")
    args = parser.parse_args()

    # sensing logs the baseline and the calibration as INFO, show those alongside the printed lines
    logging.basicConfig(level=logging.INFO, format="  [sensing] %(message)s")
    defaults: sensing.SensorLimits = sensing.compression_limits
    limits = sensing.SensorLimits(
        tilt_x_deg=args.tilt_x if args.tilt_x is not None else defaults.tilt_x_deg,
        tilt_z_deg=args.tilt_z if args.tilt_z is not None else defaults.tilt_z_deg,
        shove_x_mps2=args.shove_x if args.shove_x is not None else defaults.shove_x_mps2,
        shove_z_mps2=args.shove_z if args.shove_z is not None else defaults.shove_z_mps2,
    )

    log_path: Path | None = setup(not args.no_log)
    if log_path is not None:
        print(f"Logging every read to {log_path}")
    print(f"Kneel check: tilt limits +-{limits.tilt_x_deg:g} deg along device_x, +-{limits.tilt_z_deg:g} deg along "
          f"device_z. Baseline: the first {sensing.TILT_BASELINE_SEC:g} s, tilt averaged over the last "
          f"{sensing.TILT_AVERAGE_SEC:.2f} s")
    print(f"Shove check: limits +-{limits.shove_x_mps2:g} m/s^2 along device_x, +-{limits.shove_z_mps2:g} m/s^2 along "
          f"device_z. The last {sensing.SHOVE_AVERAGE_SEC:g} s of reads minus the tilt average")
    input("\nPlace the frame, then press Enter to simulate compressions starting (Ctrl+C stops)...")

    sensing.reset_tilt_baseline()
    start: float = time.monotonic()
    next_print: float = start
    reads: int = 0
    read_errors: int = 0
    kneel_failed_reads: int = 0
    max_tilt: list[float] = [0.0, 0.0]
    max_shove: list[float] = [0.0, 0.0]
    was_failing: bool | None = None  # the kneel check's last verdict, None before the baseline
    shoves: int = 0
    shove_active: bool = False  # a shove is under way, see sensing.SHOVE_MERGE_SEC
    shove_start: float = 0.0
    shove_last_seen: float = 0.0
    shove_peak: list[float] = [0.0, 0.0]  # the current shove's largest reading, signed

    print(f"\n{'time':>7}  {'IMU x/y/z m/s^2':^20}  {'device x/y/z m/s^2':^20}  {'tilt x/z deg':^15}  kneel  "
          f"{'shove x/z m/s^2':^15}  shove")
    try:
        while True:
            tick_start: float = time.monotonic()
            try:
                accel: tuple[float, float, float] | None = sensing.read_IMU()
                if accel is None:
                    raise RuntimeError("IMU read returned None")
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
            tilt: Pair | None = sensing._update_tilt(accel, tick_start)
            shove: Pair | None = sensing._shove_mps2()
            kneel_failing: bool = sensing.check_sensor_error(limits, tilt) == ErrorCode.ERROR_IMU_KNEEL_FAILURE
            shoving: bool = sensing.shove_detected(limits, shove)
            sensing._log_imu_row(ControlMode.COMPRESSIONS, accel, tilt, kneel_failing, 0.0, shove, shoving)
            reads += 1
            kneel_failed_reads += kneel_failing
            if tilt is not None:
                max_tilt = [max(max_tilt[0], abs(tilt[0])), max(max_tilt[1], abs(tilt[1]))]
            if shove is not None:
                max_shove = [max(max_shove[0], abs(shove[0])), max(max_shove[1], abs(shove[1]))]

            # What changed this read, noted at the end of the line
            notes: list[str] = []
            if tilt is not None and kneel_failing != was_failing:
                if kneel_failing:
                    notes.append("kneel failure")
                elif was_failing:
                    notes.append("kneel passing again")
                was_failing = kneel_failing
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
            elif shove_active and tick_start - shove_last_seen >= sensing.SHOVE_MERGE_SEC:
                shove_active = False
                notes.append(f"shove over: past the limits for {shove_last_seen - shove_start:.2f} s, peak "
                             f"{shove_peak[0]:+.2f} along device_x, {shove_peak[1]:+.2f} along device_z")

            if tick_start >= next_print or notes:
                device = sensing._to_device_axes(accel)
                kneel_verdict: str = "wait" if tilt is None else ("FAIL" if kneel_failing else "pass")
                shove_verdict: str = "wait" if shove is None else ("SHOVE" if shoving else "pass")
                print(f"{tick_start - start:6.2f}s  {accel[0]:+6.2f} {accel[1]:+6.2f} {accel[2]:+6.2f}  "
                      f"{device[0]:+6.2f} {device[1]:+6.2f} {device[2]:+6.2f}  {pair_text(tilt)}  {kneel_verdict:<5}  "
                      f"{pair_text(shove)}  {shove_verdict:<5}" + (f"  <- {'; '.join(notes)}" if notes else ""))
                next_print = tick_start + PRINT_SEC

            time.sleep(max(0.0, LOOP_TICK_SEC - (time.monotonic() - tick_start)))
    except KeyboardInterrupt:
        pass
    finally:
        sensing.close_imu_log()

    elapsed: float = time.monotonic() - start
    print(f"\nStopped after {elapsed:.1f} s, {reads} reads ({reads / elapsed if elapsed > 0 else 0:.0f} a second).")
    print(f"  Tilt:  largest {max_tilt[0]:.2f} deg along device_x, {max_tilt[1]:.2f} deg along device_z. "
          f"{kneel_failed_reads} reads failed the kneel check")
    print(f"  Shove: largest {max_shove[0]:.2f} m/s^2 along device_x, {max_shove[1]:.2f} m/s^2 along device_z. "
          f"{shoves} shove{'' if shoves == 1 else 's'} past the limits")
    if log_path is not None:
        print(f"Log: {log_path} (plot it with python scripts/plot_imu_log.py {log_path.relative_to(LOG_DIR.parent)})")


if __name__ == "__main__":
    main()
