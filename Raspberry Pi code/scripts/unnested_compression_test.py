"""
Bench compression test for the plunger. Runs on any computer the fdcanusb is plugged into (your Mac or the Pi).

Runs the same trapezoidal compression profile as src/actuation.py (computeCompressionSetpoint) and sends it to the
moteus the same way src/moteus_thread.py sends COMPRESSIONS targets (position only, 100 Hz, same torque limit), but
without the state machine, steppers, screen or sensors. Depth and rate can be scaled down to start gently.

Standalone on purpose, like slow_jog.py -- it talks to the moteus directly instead of importing src/, so it runs
without pigpio, I2C or the sensor suite. The constants below are copied from src/ and must be kept in sync by hand.

Before running:
    - The plunger must be at the TOP of its ball screw travel. The startup position is taken as the top, like sensing.py
    - Nothing under the plunger unless you mean it
    - If set_position_limits.py was run with its defaults, those limits can block downward travel (the 1:1 gear train
      makes "down" negative motor rotations). The script warns if they would. Clear them with:
          python scripts/set_position_limits.py --min nan --max nan

Sequence (each step is one press of Enter):
    1st Enter: lower the plunger to the zero position, BALL_SCREW_TOP_CLEARANCE_M below the top (where zeroing leaves it)
    2nd Enter: start compressions from there, printing one summary line per compression
    3rd Enter: retract to the top and stop the motor
Ctrl+C stops the motor immediately, without retracting.

Usage (from "Raspberry Pi code/"):
    python scripts/unnested_compression_test.py                          # 2 cm deep, 60 per minute (gentle start)
    python scripts/unnested_compression_test.py --depth-cm 7 --rate 107  # full profile, same as actuation.py
    python scripts/unnested_compression_test.py --cycles 20 --csv        # stop after 20, log every sample to Logs/
"""

import argparse
import asyncio
import csv
import math
import sys
import threading
import time
from datetime import datetime
from pathlib import Path
from typing import Optional, TextIO

import moteus

# --- Copied from src/ (keep in sync by hand) --------------------------------------------------------------------
CONTROLLER_ID: int = 1  # same as moteus_thread.py
BALL_SCREW_LEAD_M: float = 0.0254 * 0.5  # PLACEHOLDER, same as moteus_thread.py, meters of plunger travel per ball screw revolution
BLDC_GEAR_RATIO: float = -1.0  # same as moteus_thread.py, the 1:1 gear train reverses rotation
BLDC_ROTATIONS_PER_M: float = BLDC_GEAR_RATIO / BALL_SCREW_LEAD_M  # motor rotations per meter of plunger travel, signed
BALL_SCREW_TOP_CLEARANCE_M: float = 0.01  # same as moteus_thread.py, where the plunger sits after zeroing
BALL_SCREW_TRAVEL_M: float = 0.12  # same as moteus_thread.py, usable travel down from the top
MAX_PLUNGER_FORCE_N: float = 500.0  # same as moteus_thread.py
TORQUE_LIMIT_NM: float = MAX_PLUNGER_FORCE_N * BALL_SCREW_LEAD_M / (2 * math.pi * abs(BLDC_GEAR_RATIO))
RETRACT_VELOCITY_MPS: float = 0.08  # same as moteus_thread.py
COMMAND_RATE_HZ: float = 100.0  # same as moteus_thread.py
REPLY_TIMEOUT_S: float = 0.05  # same as moteus_thread.py, give up on a reply well before the ~0.1 s watchdog

# actuation.computeCompressionSetpoint(): seconds into its 0.56 s cycle
PROFILE_PERIOD_S: float = 0.56
PROFILE_DOWN_START_S: float = 0.12  # hold at the top until here
PROFILE_DOWN_END_S: float = 0.24  # ramp down to full depth by here
PROFILE_UP_START_S: float = 0.323  # hold at the bottom until here, then ramp back up until PROFILE_PERIOD_S
FULL_DEPTH_CM: float = 7.0  # actuation.COMPRESSION_DEPTH_CM
FULL_RATE_CPM: float = 60.0 / PROFILE_PERIOD_S  # ~107 compressions per minute

# --- Bench test settings ------------------------------------------------------------------------------------------
DEFAULT_DEPTH_CM: float = 2.0  # gentle start, raise toward FULL_DEPTH_CM once it looks right
DEFAULT_RATE_CPM: float = 60.0  # gentle start, raise toward FULL_RATE_CPM once it looks right
MAX_RATE_CPM: float = 120.0  # top of the AHA 100-120 per minute range
LOWER_VELOCITY_MPS: float = 0.02  # speed of the first move down to the zero position
ARRIVED_TOLERANCE_M: float = 0.0005  # within this of a target counts as arrived
RETRACT_TIMEOUT_S: float = 5.0  # give up on the retract after this long and stop anyway
MAX_MISSED_IN_A_ROW: int = 10  # replies lost in a row before giving up (the moteus watchdog stops it anyway)
STARTUP_ATTEMPTS: int = 5  # tries at the first stop command; the first reply after connecting is often lost
STARTUP_TIMEOUT_S: float = 0.2  # per try
STATUS_PERIOD_S: float = 0.5  # status line period while lowering and retracting
TORQUE_CAP_FRACTION: float = 0.95  # peak torque at or above this fraction of the cap is flagged as torque-limited

LOG_DIR: Path = Path(__file__).resolve().parent.parent / "Logs"  # same Logs/ folder as src/main.py


class StopTest(Exception):
    """Raised to end the test early (fault, watchdog timeout, lost contact). The message says why."""


class EnterPresses:
    """Counts presses of Enter on a daemon thread, so a pending prompt never blocks the script from exiting."""

    def __init__(self, loop: asyncio.AbstractEventLoop) -> None:
        self.count: int = 0
        self._loop = loop
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self) -> None:
        for _ in sys.stdin:
            try:
                self._loop.call_soon_threadsafe(self._increment)
            except RuntimeError:  # loop already closed
                return

    def _increment(self) -> None:
        self.count += 1


def profile(t_s: float, depth_m: float, period_s: float) -> tuple[float, float]:
    """actuation.computeCompressionSetpoint(), with the depth and the cycle time scaled.

    Args:
        t_s: seconds since compressions started
        depth_m: compression depth in meters
        period_s: seconds per compression

    Returns:
        (setpoint, velocity): meters below the zero position and meters per second, positive down
    """
    scale: float = PROFILE_PERIOD_S / period_s  # profile seconds per real second
    c: float = (t_s % period_s) * scale  # time into the original 0.56 s cycle
    if c < PROFILE_DOWN_START_S:
        return 0.0, 0.0
    if c < PROFILE_DOWN_END_S:
        span: float = PROFILE_DOWN_END_S - PROFILE_DOWN_START_S
        return depth_m * (c - PROFILE_DOWN_START_S) / span, depth_m / span * scale
    if c < PROFILE_UP_START_S:
        return depth_m, 0.0
    span = PROFILE_PERIOD_S - PROFILE_UP_START_S
    return depth_m * (1.0 - (c - PROFILE_UP_START_S) / span), -depth_m / span * scale


class Bench:
    """One moteus, the startup reference, and the bookkeeping shared by every phase of the test."""

    def __init__(self, controller: moteus.Controller, csv_file: Optional[TextIO]) -> None:
        self.controller = controller
        self.start_rev: float = 0.0  # motor rotations at startup, the top of ball screw travel
        self.missed_total: int = 0
        self._missed_in_a_row: int = 0
        self._csv = csv.writer(csv_file) if csv_file else None
        self._csv_file = csv_file
        self._t0: float = time.monotonic()
        if self._csv:
            self._csv.writerow(["phase", "time_s", "target_m", "travel_m", "velocity_mps", "torque_nm", "voltage_v",
                                "mode", "fault"])

    def travel_m(self, position_rev: float) -> float:
        """Plunger travel below the top, in meters, positive down"""
        return (position_rev - self.start_rev) / BLDC_ROTATIONS_PER_M

    def rev(self, travel_m: float) -> float:
        """Motor position in rotations for a plunger travel below the top"""
        return self.start_rev + travel_m * BLDC_ROTATIONS_PER_M

    async def connect(self) -> None:
        """Clear any latched fault or watchdog timeout and record the startup position as the top of travel."""
        for _ in range(STARTUP_ATTEMPTS):
            try:
                result = await asyncio.wait_for(self.controller.set_stop(query=True), timeout=STARTUP_TIMEOUT_S)
            except asyncio.TimeoutError:
                continue
            if result.values[moteus.Register.MODE] == 1:
                raise StopTest(f"moteus is faulted (fault {result.values[moteus.Register.FAULT]}). "
                               "Power-cycle it and try again")
            self.start_rev = result.values[moteus.Register.POSITION]
            return
        raise StopTest("No reply from the moteus. Is it powered, and is the fdcanusb plugged in?")

    async def send(self, phase: str, target_m: float, **kwargs: float) -> Optional[moteus.Result]:
        """Send one position command and check the reply.

        Args:
            phase: label for the CSV
            target_m: commanded travel below the top, in meters
            kwargs: velocity, velocity_limit, maximum_torque for set_position()

        Returns:
            The reply, or None if it was lost (the next tick sends the target again)
        """
        try:
            result = await asyncio.wait_for(self.controller.set_position(position=self.rev(target_m), query=True,
                                                                         **kwargs), timeout=REPLY_TIMEOUT_S)
        except asyncio.TimeoutError:
            self.missed_total += 1
            self._missed_in_a_row += 1
            if self._missed_in_a_row >= MAX_MISSED_IN_A_ROW:
                raise StopTest(f"{self._missed_in_a_row} replies lost in a row, lost contact with the moteus")
            return None
        self._missed_in_a_row = 0

        mode: int = result.values[moteus.Register.MODE]
        fault: int = result.values[moteus.Register.FAULT]
        if self._csv:
            self._csv.writerow([phase, f"{time.monotonic() - self._t0:.4f}", f"{target_m:.5f}",
                                f"{self.travel_m(result.values[moteus.Register.POSITION]):.5f}",
                                f"{result.values[moteus.Register.VELOCITY] / BLDC_ROTATIONS_PER_M:.4f}",
                                f"{result.values[moteus.Register.TORQUE]:.3f}",
                                f"{result.values[moteus.Register.VOLTAGE]:.2f}", mode, fault])
        # Mode 1 = fault, 11 = watchdog timeout. In a running mode the fault register holds a limit code instead
        # (96-103, e.g. torque limited), which is informational
        if mode == 1:
            raise StopTest(f"moteus fault {fault}")
        if mode == 11:
            raise StopTest("moteus watchdog timeout (mode 11), commands stopped arriving")
        return result

    async def move_to(self, phase: str, target_m: float, velocity_mps: float, presses: EnterPresses,
                      stop_on_press: Optional[int], timeout_s: float = math.inf) -> bool:
        """Move to target_m with a velocity limit and hold there.

        Args:
            phase: label for status lines and the CSV
            target_m: travel below the top, in meters
            velocity_mps: velocity limit for the move
            presses: Enter counter
            stop_on_press: return once arrived and presses.count reaches this. None returns as soon as it arrives
            timeout_s: give up after this long

        Returns:
            True if it arrived, False on timeout
        """
        period_s: float = 1.0 / COMMAND_RATE_HZ
        start: float = time.monotonic()
        last_status: float = 0.0
        arrived: bool = False
        travel: float = math.nan
        warned: bool = False
        while time.monotonic() - start < timeout_s:
            tick: float = time.monotonic()
            result = await self.send(phase, target_m, velocity=0.0,
                                     velocity_limit=velocity_mps * abs(BLDC_ROTATIONS_PER_M),
                                     maximum_torque=TORQUE_LIMIT_NM)
            if result is not None:
                travel = self.travel_m(result.values[moteus.Register.POSITION])
                arrived = abs(travel - target_m) < ARRIVED_TOLERANCE_M
                if tick - last_status >= STATUS_PERIOD_S:
                    last_status = tick
                    print(f"[{phase}] {travel * 100:6.2f} cm  (target {target_m * 100:.2f} cm)  "
                          f"{result.values[moteus.Register.VOLTAGE]:.1f} V")
            if stop_on_press is None or presses.count >= stop_on_press:
                if arrived:
                    return True
                if stop_on_press is not None and not warned:
                    warned = True
                    print(f"Not at the target yet ({travel * 100:.2f} of {target_m * 100:.2f} cm), still waiting. "
                          "If it never gets there, the position limits may be blocking it. Ctrl+C stops.")
            await asyncio.sleep(max(0.0, period_s - (time.monotonic() - tick)))
        return False

    async def compress(self, depth_m: float, rate_cpm: float, max_torque_nm: float, feedforward: bool,
                       cycles: int, presses: EnterPresses, stop_on_press: int) -> int:
        """Run compressions below the zero position until Enter, the cycle count, or a StopTest.

        Returns:
            Number of complete compressions
        """
        period_s: float = 60.0 / rate_cpm
        tick_s: float = 1.0 / COMMAND_RATE_HZ
        t0: float = time.monotonic()
        cycle: int = 0

        # Per-compression stats, reset at each cycle boundary
        deepest_m: float = 0.0
        worst_lag_m: float = 0.0
        peak_torque_nm: float = 0.0
        voltage_v: float = math.nan
        worst_shortfall_m: float = 0.0
        worst_lag_total_m: float = 0.0
        peak_torque_total_nm: float = 0.0

        while presses.count < stop_on_press:
            tick: float = time.monotonic()
            t: float = tick - t0
            now_cycle: int = int(t // period_s)
            if now_cycle != cycle:
                # Previous compression finished, report it
                capped: str = "  TORQUE LIMITED" if peak_torque_nm >= TORQUE_CAP_FRACTION * max_torque_nm else ""
                print(f"#{cycle + 1:<4d} depth {deepest_m * 100:5.2f}/{depth_m * 100:.2f} cm   "
                      f"max lag {worst_lag_m * 1000:5.1f} mm   peak torque {peak_torque_nm:4.2f} Nm   "
                      f"{voltage_v:.1f} V{capped}")
                worst_shortfall_m = max(worst_shortfall_m, depth_m - deepest_m)
                worst_lag_total_m = max(worst_lag_total_m, worst_lag_m)
                peak_torque_total_nm = max(peak_torque_total_nm, peak_torque_nm)
                deepest_m, worst_lag_m, peak_torque_nm = 0.0, 0.0, 0.0
                cycle = now_cycle
                if cycles and cycle >= cycles:
                    break

            setpoint_m, velocity_mps = profile(t, depth_m, period_s)
            target_m: float = BALL_SCREW_TOP_CLEARANCE_M + setpoint_m
            # moteus_thread.py sends velocity NaN for compressions; --feedforward sends the profile's velocity instead
            velocity_rps: float = velocity_mps * BLDC_ROTATIONS_PER_M if feedforward else math.nan
            result = await self.send("compress", target_m, velocity=velocity_rps, velocity_limit=math.nan,
                                     maximum_torque=max_torque_nm)
            if result is not None:
                travel: float = self.travel_m(result.values[moteus.Register.POSITION])
                deepest_m = max(deepest_m, travel - BALL_SCREW_TOP_CLEARANCE_M)
                worst_lag_m = max(worst_lag_m, abs(travel - target_m))
                peak_torque_nm = max(peak_torque_nm, abs(result.values[moteus.Register.TORQUE]))
                voltage_v = result.values[moteus.Register.VOLTAGE]
            await asyncio.sleep(max(0.0, tick_s - (time.monotonic() - tick)))

        if cycle:
            print(f"\n{cycle} compressions. Shallowest was {worst_shortfall_m * 1000:.1f} mm short of "
                  f"{depth_m * 100:.2f} cm, worst lag {worst_lag_total_m * 1000:.1f} mm, "
                  f"peak torque {peak_torque_total_nm:.2f} of {max_torque_nm:.2f} Nm allowed")
        return cycle


async def read_position_limits(controller: moteus.Controller) -> Optional[tuple[float, float]]:
    """Read servopos.position_min/max (rotations, NaN = no limit), like set_position_limits.py. None if unreadable."""
    try:
        stream = moteus.Stream(controller)
        limits: list[float] = []
        for key in ("servopos.position_min", "servopos.position_max"):
            reply = await asyncio.wait_for(stream.command(f"conf get {key}".encode()), timeout=1.0)
            limits.append(float(reply.decode().strip()))
        return limits[0], limits[1]
    except Exception:
        return None


def warn_if_limited(bench: Bench, limits: Optional[tuple[float, float]], depth_m: float) -> None:
    """Print a warning if the moteus position limits would clip the planned motion."""
    if limits is None:
        print("Could not read the moteus position limits. If the plunger stops short, check them "
              "(python scripts/set_position_limits.py --min nan --max nan clears them)")
        return
    ends = (bench.rev(0.0), bench.rev(BALL_SCREW_TOP_CLEARANCE_M + depth_m))
    low, high = min(ends), max(ends)
    position_min, position_max = limits
    if (not math.isnan(position_min) and low < position_min) or (not math.isnan(position_max) and high > position_max):
        print(f"WARNING: the moteus position limits ({position_min} to {position_max} rev) don't cover the planned "
              f"motion ({low:.2f} to {high:.2f} rev), so the plunger will stop short. Clear them with:\n"
              "    python scripts/set_position_limits.py --min nan --max nan")


async def run(args: argparse.Namespace) -> None:
    depth_m: float = args.depth_cm / 100.0
    transport = moteus.Fdcanusb(args.fdcanusb) if args.fdcanusb else None
    controller = moteus.Controller(id=CONTROLLER_ID, transport=transport)

    csv_file: Optional[TextIO] = None
    if args.csv:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        csv_path: Path = LOG_DIR / f"unnested_compression_test_{datetime.now().strftime('%Y-%m-%d_%H-%M-%S')}.csv"
        csv_file = open(csv_path, "w", newline="")
        print(f"Logging every sample to {csv_path}")

    bench = Bench(controller, csv_file)
    presses = EnterPresses(asyncio.get_running_loop())
    moving: bool = False
    try:
        await bench.connect()
        warn_if_limited(bench, await read_position_limits(controller), depth_m)
        print(f"Top of travel (startup position): {bench.start_rev:.3f} rev")
        print(f"Plan: {args.depth_cm:.1f} cm at {args.rate:.0f}/min, torque cap {args.max_torque:.2f} Nm, "
              f"starting {BALL_SCREW_TOP_CLEARANCE_M * 100:.0f} cm below the top"
              f"{', ' + str(args.cycles) + ' compressions' if args.cycles else ''}")

        print("\nPress Enter to lower the plunger to the zero position...")
        while presses.count < 1:
            await asyncio.sleep(0.05)
        moving = True
        print("Lowering. Press Enter to start compressions.")
        await bench.move_to("lower", BALL_SCREW_TOP_CLEARANCE_M, LOWER_VELOCITY_MPS, presses, stop_on_press=2)

        print("Compressing. Press Enter to stop.\n")
        await bench.compress(depth_m, args.rate, args.max_torque, args.feedforward, args.cycles, presses,
                             stop_on_press=3)

        print("Retracting to the top...")
        if not await bench.move_to("retract", 0.0, RETRACT_VELOCITY_MPS, presses, stop_on_press=None,
                                   timeout_s=RETRACT_TIMEOUT_S):
            print(f"Retract did not finish within {RETRACT_TIMEOUT_S} s")
    except StopTest as e:
        print(f"\nStopped: {e}")
    finally:
        # Stop (coast) mode. Queried with retries, since a lost stop would leave the motor holding until the watchdog
        if moving:
            for _ in range(STARTUP_ATTEMPTS):
                try:
                    await asyncio.wait_for(controller.set_stop(query=True), timeout=STARTUP_TIMEOUT_S)
                    break
                except Exception:
                    continue
            print("Motor stopped.")
        if bench.missed_total:
            print(f"{bench.missed_total} replies were lost during the run")
        if csv_file:
            csv_file.close()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--depth-cm", type=float, default=DEFAULT_DEPTH_CM,
                        help=f"compression depth (default {DEFAULT_DEPTH_CM}, full profile {FULL_DEPTH_CM})")
    parser.add_argument("--rate", type=float, default=DEFAULT_RATE_CPM,
                        help=f"compressions per minute (default {DEFAULT_RATE_CPM:.0f}, full profile {FULL_RATE_CPM:.0f})")
    parser.add_argument("--max-torque", type=float, default=TORQUE_LIMIT_NM,
                        help=f"Nm (default and maximum {TORQUE_LIMIT_NM:.2f}, the {MAX_PLUNGER_FORCE_N:.0f} N limit)")
    parser.add_argument("--cycles", type=int, default=0, help="stop after this many compressions (default: until Enter)")
    parser.add_argument("--feedforward", action="store_true",
                        help="send the profile's velocity too (moteus_thread.py sends NaN)")
    parser.add_argument("--csv", action="store_true", help="log every sample to Logs/unnested_compression_test_<time>.csv")
    parser.add_argument("--fdcanusb", help="fdcanusb device path, if autodetect doesn't find it")
    args = parser.parse_args()

    max_depth_cm: float = (BALL_SCREW_TRAVEL_M - BALL_SCREW_TOP_CLEARANCE_M) * 100
    if not 0 < args.depth_cm <= max_depth_cm:
        parser.error(f"--depth-cm must be above 0 and at most {max_depth_cm:.0f} (ball screw travel)")
    if not 0 < args.rate <= MAX_RATE_CPM:
        parser.error(f"--rate must be above 0 and at most {MAX_RATE_CPM:.0f}")
    if not 0 < args.max_torque <= TORQUE_LIMIT_NM:
        parser.error(f"--max-torque must be above 0 and at most {TORQUE_LIMIT_NM:.2f}")
    if args.cycles < 0:
        parser.error("--cycles can't be negative")

    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        print("\nInterrupted.")


if __name__ == "__main__":
    main()
