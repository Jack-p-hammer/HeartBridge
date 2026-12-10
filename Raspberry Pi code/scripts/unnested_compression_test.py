"""
Bench compression test for the plunger. Runs on any computer the fdcanusb is plugged into (your Mac or the Pi).

By default, runs compressions the way code-In-Progress's src/actuation.py and src/moteus_thread.py do: the moteus is
only sent the extreme of the current stroke (the bottom for the first half of each compression, then the top), with
a speed cap and an acceleration cap sized so each stroke speeds up, cruises and slows down to stop at the extreme just
as the target flips. Both caps are sent with every command, so the moteus's saved servo.default_accel_limit doesn't
matter. No state machine, sensors or screen.

--streamed runs the older method instead (deprecated in src/): the trapezoid profile streamed one position at a time.

Standalone on purpose, like slow_jog.py -- it talks to the moteus directly instead of importing src/, so it runs
without pigpio, I2C or the sensor suite. The constants below are copied from src/ and must be kept in sync by hand.

Before running:
    - The plunger must be at the TOP of its ball screw travel. The startup position is taken as the top, like sensing.py
    - Nothing under the plunger unless you mean it
    - If the position limits on the moteus don't cover the motion, the plunger stops short. Clear them with:
          python scripts/set_position_limits.py --min nan --max nan

Sequence (each step is one press of Enter):
    1st Enter: lower the plunger to the start position, --start-cm below the top (default BALL_SCREW_TOP_CLEARANCE_M,
               where zeroing leaves it). Set it so the plunger just touches the chest or manikin there
    2nd Enter: start compressions from there, printing one summary line per compression
    3rd Enter: retract to the top and stop the motor
With --find-chest, the 1st Enter lowers the plunger to --start-cm and then keeps descending slowly, like the main code's
zeroing, until the motor current rises on contact. Compressions then start from where the chest was found.
Ctrl+C stops the motor immediately, without retracting. The test also stops itself if the plunger goes more than
OVERSHOOT_STOP_M past the commanded depth.

Usage (from "Raspberry Pi code/"):
    python scripts/unnested_compression_test.py                             # 2 cm deep, 60 per minute (gentle start)
    python scripts/unnested_compression_test.py --depth-cm 5.08 --rate 110  # same depth and rate as the main code
    python scripts/unnested_compression_test.py --cycles 20 --csv           # stop after 20, log every sample to Logs/
    python scripts/unnested_compression_test.py --start-cm 4                # start compressions 4 cm below the top
    python scripts/unnested_compression_test.py --find-chest                # find the chest by motor current first
"""

# Type hints stay unevaluated strings, so naming moteus types that a given moteus version doesn't export can't break it
from __future__ import annotations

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

# --- Copied from src/ on code-In-Progress (keep in sync by hand) ------------------------------------------------
CONTROLLER_ID: int = 1  # same as moteus_thread.py
BALL_SCREW_LEAD_M: float = 0.0254 * 0.5  # PLACEHOLDER, same as moteus_thread.py, meters of plunger travel per ball screw revolution
BLDC_GEAR_RATIO: float = 1.0  # motor revolutions per ball screw revolution. Its sign sets which way is down: flip it if the plunger moves the wrong way
BLDC_ROTATIONS_PER_M: float = BLDC_GEAR_RATIO / BALL_SCREW_LEAD_M  # motor rotations per meter of plunger travel, signed
BALL_SCREW_TOP_CLEARANCE_M: float = 0.01  # same as moteus_thread.py, where the plunger sits before compressions
BALL_SCREW_TRAVEL_M: float = 0.0254 * 10  # 10 in, measured on the device, usable travel down from the top. moteus_thread.py still says 0.12
MAX_PLUNGER_FORCE_N: float = 500.0  # same as moteus_thread.py
TORQUE_LIMIT_NM: float = MAX_PLUNGER_FORCE_N * BALL_SCREW_LEAD_M / (2 * math.pi * abs(BLDC_GEAR_RATIO))
RETRACT_VELOCITY_MPS: float = 0.08  # same as moteus_thread.py
COMMAND_RATE_HZ: float = 100.0  # same as moteus_thread.py
REPLY_TIMEOUT_S: float = 0.05  # same as moteus_thread.py, give up on a reply well before the ~0.1 s watchdog
MAIN_DEPTH_CM: float = 5.08  # actuation.COMPRESSION_DEPTH_CM
MAIN_RATE_CPM: float = 110.0  # moteus_thread.COMPRESSIONS_PER_MIN
# actuation.py: each stroke is a third speeding up, a third cruising and a third slowing down, which needs these caps
COMPRESSION_SPEED_FACTOR: float = 1.5  # speed cap = 1.5 * depth / stroke time
COMPRESSION_ACCEL_FACTOR: float = 4.5  # acceleration cap = 4.5 * depth / stroke time^2

# --find-chest: the main code's zeroing descent (actuation.py) and contact check (sensing.py)
DESCENT_VELOCITY_MPS: float = 0.02  # actuation.ZEROING_DESCENT_VELOCITY_MPS
DESCENT_MAX_FORCE_N: float = 50.0  # actuation.ZEROING_DESCENT_MAX_FORCE_N, force cap while descending
CONTACT_SETTLE_S: float = 0.5  # sensing.CONTACT_SETTLE_SEC, current ignored this long while the motor speeds up
CONTACT_BASELINE_S: float = 0.5  # sensing.CONTACT_BASELINE_SEC, then averaged this long into the free-running baseline
CONTACT_THRESHOLD_A: float = 0.5  # sensing.CONTACT_THRESHOLD_A, rise over the baseline that counts as contact
CONTACT_SPIKE_SAMPLES: int = 3  # sensing.CONTACT_SPIKE_SAMPLES, samples in a row over the threshold

# --streamed only: the old trapezoid from actuation.computeCompressionSetpoint(), seconds into its 0.56 s cycle
PROFILE_PERIOD_S: float = 0.56
PROFILE_DOWN_START_S: float = 0.12  # hold at the top until here
PROFILE_DOWN_END_S: float = 0.24  # ramp down to full depth by here
PROFILE_UP_START_S: float = 0.323  # hold at the bottom until here, then ramp back up until PROFILE_PERIOD_S

# --- Bench test settings ------------------------------------------------------------------------------------------
DEFAULT_DEPTH_CM: float = 2.0  # gentle start, raise toward MAIN_DEPTH_CM once it looks right
DEFAULT_RATE_CPM: float = 60.0  # gentle start, raise toward MAIN_RATE_CPM once it looks right
MAX_RATE_CPM: float = 120.0  # top of the AHA 100-120 per minute range
LOWER_VELOCITY_MPS: float = 0.02  # speed of the first move down to the start position
MOVE_ACCEL_MPS2: float = 0.5  # acceleration cap for the lowering and retract moves, sent so the saved default doesn't apply
ARRIVED_TOLERANCE_M: float = 0.0005  # within this of a target counts as arrived
RETRACT_TIMEOUT_S: float = 5.0  # give up on the retract after this long and stop anyway
OVERSHOOT_FLAG_M: float = 0.002  # a stroke this far past the commanded depth is flagged OVERSHOOT
OVERSHOOT_STOP_M: float = 0.01  # the test stops if the plunger goes this far past the commanded depth, or above the top
MAX_MISSED_IN_A_ROW: int = 10  # replies lost in a row before giving up (the moteus watchdog stops it anyway)
STARTUP_ATTEMPTS: int = 5  # tries at the first stop command; the first reply after connecting is often lost
STARTUP_TIMEOUT_S: float = 0.2  # per try
STATUS_PERIOD_S: float = 0.5  # status line period while lowering and retracting
TORQUE_CAP_FRACTION: float = 0.95  # peak torque at or above this fraction of the cap is flagged as torque-limited

LOG_DIR: Path = Path(__file__).resolve().parent.parent / "Logs"  # same Logs/ folder as src/main.py


class StopTest(Exception):
    """Raised to end the test early (fault, watchdog timeout, lost contact, overshoot). The message says why."""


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


def streamed_profile(t_s: float, depth_m: float, period_s: float) -> tuple[float, float]:
    """--streamed only: the old actuation.computeCompressionSetpoint(), with the depth and the cycle time scaled.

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
        self._t0: float = time.monotonic()
        if self._csv:
            self._csv.writerow(["phase", "time_s", "target_m", "travel_m", "velocity_mps", "torque_nm", "voltage_v",
                                "mode", "fault", "q_current_a"])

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
            except RuntimeError as e:  # moteus couldn't open a transport, e.g. "No fdcanusb detected"
                raise StopTest(f"Couldn't reach the fdcanusb ({e}). Is it plugged in? "
                               "If so, pass its path with --fdcanusb")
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
            target_m: commanded travel below the top, in meters. NaN sends no position (velocity control)
            kwargs: velocity, velocity_limit, accel_limit, maximum_torque for set_position()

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
                                f"{result.values[moteus.Register.VOLTAGE]:.2f}", mode, fault,
                                f"{result.values[moteus.Register.Q_CURRENT]:.3f}"])
        # Mode 1 = fault, 11 = watchdog timeout. In a running mode the fault register holds a limit code instead
        # (96-103, e.g. torque limited), which is informational
        if mode == 1:
            raise StopTest(f"moteus fault {fault}")
        if mode == 11:
            raise StopTest("moteus watchdog timeout (mode 11), commands stopped arriving")
        return result

    async def move_to(self, phase: str, target_m: float, velocity_mps: float, presses: EnterPresses,
                      stop_on_press: Optional[int], timeout_s: float = math.inf) -> bool:
        """Move to target_m with speed and acceleration caps, and hold there.

        Args:
            phase: label for status lines and the CSV
            target_m: travel below the top, in meters
            velocity_mps: speed cap for the move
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
                                     accel_limit=MOVE_ACCEL_MPS2 * abs(BLDC_ROTATIONS_PER_M),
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

    async def find_chest(self, start_m: float, limit_m: float, contact_a: float) -> float:
        """Descend from start_m at DESCENT_VELOCITY_MPS until the motor current rises on contact, like the main code's
        zeroing: ignore the current for CONTACT_SETTLE_S, average it for CONTACT_BASELINE_S, then contact once
        |q current| is more than contact_a over that baseline for CONTACT_SPIKE_SAMPLES samples in a row.

        Args:
            start_m: where the descent starts, meters below the top
            limit_m: deepest the chest may be found, meters below the top, leaving room for a full compression below it
            contact_a: rise over the baseline that counts as contact, in amps

        Returns:
            Plunger travel below the top where contact was found, in meters
        """
        tick_s: float = 1.0 / COMMAND_RATE_HZ
        velocity_rps: float = DESCENT_VELOCITY_MPS * BLDC_ROTATIONS_PER_M  # signed by the gear train, so always down
        max_torque_nm: float = DESCENT_MAX_FORCE_N * TORQUE_LIMIT_NM / MAX_PLUNGER_FORCE_N
        timeout_s: float = CONTACT_SETTLE_S + CONTACT_BASELINE_S + 1.5 * (limit_m - start_m) / DESCENT_VELOCITY_MPS
        t0: float = time.monotonic()
        baseline_sum_a: float = 0.0
        baseline_count: int = 0
        baseline_a: Optional[float] = None
        spike_run: int = 0
        last_status: float = 0.0
        while True:
            tick: float = time.monotonic()
            t: float = tick - t0
            if t > timeout_s:
                raise StopTest(f"No chest contact within {timeout_s:.0f} s. If the plunger is resting on something, "
                               "the contact may have started before the baseline was taken: start the search higher")
            # Position NaN: pure velocity control down, force capped, same as moteus_thread.py ZEROING_DESCENT
            result = await self.send("search", math.nan, velocity=velocity_rps,
                                     accel_limit=MOVE_ACCEL_MPS2 * abs(BLDC_ROTATIONS_PER_M),
                                     maximum_torque=max_torque_nm)
            if result is not None:
                travel: float = self.travel_m(result.values[moteus.Register.POSITION])
                current_a: float = abs(result.values[moteus.Register.Q_CURRENT])  # sign follows direction
                if travel >= limit_m:
                    raise StopTest(f"No chest found by {limit_m * 100:.1f} cm from the top (the deepest that still "
                                   "leaves room for a full compression)")
                if t >= CONTACT_SETTLE_S + CONTACT_BASELINE_S:
                    if baseline_a is None:
                        if not baseline_count:
                            raise StopTest("No motor replies while taking the current baseline")
                        baseline_a = baseline_sum_a / baseline_count
                        print(f"Free-running current {baseline_a:.2f} A, contact at {baseline_a + contact_a:.2f} A")
                    spike_run = spike_run + 1 if current_a - baseline_a > contact_a else 0
                    if spike_run >= CONTACT_SPIKE_SAMPLES:
                        print(f"Chest found at {travel * 100:.2f} cm from the top: {current_a:.2f} A vs baseline "
                              f"{baseline_a:.2f} A, {t:.1f} s into the search")
                        return travel
                elif t >= CONTACT_SETTLE_S:
                    baseline_sum_a += current_a
                    baseline_count += 1
                if tick - last_status >= STATUS_PERIOD_S:
                    last_status = tick
                    print(f"[search] {travel * 100:6.2f} cm  {current_a:5.2f} A  "
                          f"{result.values[moteus.Register.VOLTAGE]:.1f} V")
            await asyncio.sleep(max(0.0, tick_s - (time.monotonic() - tick)))

    async def compress(self, start_m: float, depth_m: float, rate_cpm: float, max_torque_nm: float, streamed: bool,
                       feedforward: bool, cycles: int, presses: EnterPresses, stop_on_press: int) -> int:
        """Run compressions below start_m (the zero position, meters below the top) until Enter, the cycle count, or a
        StopTest.

        Returns:
            Number of complete compressions
        """
        period_s: float = 60.0 / rate_cpm
        stroke_s: float = period_s / 2.0  # one direction, half a compression
        # actuation.COMPRESSION_SPEED_MPS / COMPRESSION_ACCEL_MPS2, converted to motor units the way moteus_thread.py does
        speed_cap_rps: float = COMPRESSION_SPEED_FACTOR * depth_m / stroke_s * abs(BLDC_ROTATIONS_PER_M)
        accel_cap_rps2: float = COMPRESSION_ACCEL_FACTOR * depth_m / stroke_s ** 2 * abs(BLDC_ROTATIONS_PER_M)
        tick_s: float = 1.0 / COMMAND_RATE_HZ
        t0: float = time.monotonic()
        cycle: int = 0

        # Per-compression stats in meters below the zero position, reset at each cycle boundary
        bottom_m: float = -math.inf  # deepest point
        top_m: float = math.inf  # highest point on the way back up, should come back to ~0
        worst_lag_m: float = 0.0  # --streamed only, distance from the streamed target
        peak_torque_nm: float = 0.0
        voltage_v: float = math.nan
        # Whole-run stats
        bottoms: list[float] = []
        worst_top_m: float = 0.0
        worst_lag_total_m: float = 0.0
        peak_torque_total_nm: float = 0.0

        while presses.count < stop_on_press:
            tick: float = time.monotonic()
            t: float = tick - t0
            now_cycle: int = int(t // period_s)
            if now_cycle != cycle:
                # Previous compression finished, report it
                flags: str = ""
                if bottom_m > depth_m + OVERSHOOT_FLAG_M:
                    flags += "  OVERSHOOT"
                if peak_torque_nm >= TORQUE_CAP_FRACTION * max_torque_nm:
                    flags += "  TORQUE LIMITED"
                lag: str = f"   max lag {worst_lag_m * 1000:5.1f} mm" if streamed else ""
                print(f"#{cycle + 1:<4d} bottom {bottom_m * 100:5.2f}/{depth_m * 100:.2f} cm   "
                      f"top {round(top_m * 100, 2) + 0.0:5.2f} cm{lag}   peak torque {peak_torque_nm:4.2f} Nm   {voltage_v:.1f} V{flags}")
                bottoms.append(bottom_m)
                worst_top_m = max(worst_top_m, abs(top_m))
                worst_lag_total_m = max(worst_lag_total_m, worst_lag_m)
                peak_torque_total_nm = max(peak_torque_total_nm, peak_torque_nm)
                bottom_m, top_m, worst_lag_m, peak_torque_nm = -math.inf, math.inf, 0.0, 0.0
                cycle = now_cycle
                if cycles and cycle >= cycles:
                    break

            going_up: bool = (t % period_s) >= stroke_s
            if streamed:
                setpoint_m, velocity_mps = streamed_profile(t, depth_m, period_s)
                # The old moteus_thread.py sent velocity NaN; --feedforward sends the profile's velocity instead.
                # No accel_limit, so the moteus's saved servo.default_accel_limit applies, same as the old main code
                command = dict(velocity=velocity_mps * BLDC_ROTATIONS_PER_M if feedforward else math.nan,
                               velocity_limit=math.nan)
            else:
                # actuation.compute_compression_setpoint(): the bottom for the first half of each cycle, then the top.
                # moteus_thread.py COMPRESSIONS: stop at the extreme, within the speed and acceleration caps
                setpoint_m = 0.0 if going_up else depth_m
                command = dict(velocity=0.0, velocity_limit=speed_cap_rps, accel_limit=accel_cap_rps2)
            target_m: float = start_m + setpoint_m
            result = await self.send("compress", target_m, maximum_torque=max_torque_nm, **command)
            if result is not None:
                travel: float = self.travel_m(result.values[moteus.Register.POSITION])
                below_zero_m: float = travel - start_m
                if below_zero_m > depth_m + OVERSHOOT_STOP_M or travel < -OVERSHOOT_STOP_M:
                    raise StopTest(f"plunger at {travel * 100:.2f} cm from the top, more than "
                                   f"{OVERSHOOT_STOP_M * 100:.0f} cm outside the commanded stroke")
                bottom_m = max(bottom_m, below_zero_m)
                if going_up:
                    top_m = min(top_m, below_zero_m)
                if streamed:
                    worst_lag_m = max(worst_lag_m, abs(travel - target_m))
                peak_torque_nm = max(peak_torque_nm, abs(result.values[moteus.Register.TORQUE]))
                voltage_v = result.values[moteus.Register.VOLTAGE]
            await asyncio.sleep(max(0.0, tick_s - (time.monotonic() - tick)))

        if bottoms:
            lag_total: str = f", worst lag {worst_lag_total_m * 1000:.1f} mm" if streamed else ""
            print(f"\n{len(bottoms)} compressions. Bottom {min(bottoms) * 100:.2f} to {max(bottoms) * 100:.2f} cm "
                  f"(target {depth_m * 100:.2f}), top back within {worst_top_m * 1000:.1f} mm of the start{lag_total}, "
                  f"peak torque {peak_torque_total_nm:.2f} of {max_torque_nm:.2f} Nm allowed")
        return len(bottoms)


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


def warn_if_limited(bench: Bench, limits: Optional[tuple[float, float]], start_m: float, depth_m: float) -> None:
    """Print a warning if the moteus position limits would clip the planned motion."""
    if limits is None:
        print("Could not read the moteus position limits. If the plunger stops short, check them "
              "(python scripts/set_position_limits.py --min nan --max nan clears them)")
        return
    ends = (bench.rev(0.0), bench.rev(start_m + depth_m))
    low, high = min(ends), max(ends)
    position_min, position_max = limits
    if (not math.isnan(position_min) and low < position_min) or (not math.isnan(position_max) and high > position_max):
        print(f"WARNING: the moteus position limits ({position_min} to {position_max} rev) don't cover the planned "
              f"motion ({low:.2f} to {high:.2f} rev), so the plunger will stop short. Clear them with:\n"
              "    python scripts/set_position_limits.py --min nan --max nan")


async def run(args: argparse.Namespace) -> None:
    depth_m: float = args.depth_cm / 100.0
    start_m: float = args.start_cm / 100.0
    transport = moteus.Fdcanusb(args.fdcanusb) if args.fdcanusb else None
    # Q current isn't in the default query, so ask for it (same as moteus_thread.py)
    query_resolution = moteus.QueryResolution()
    query_resolution.q_current = moteus.F32
    controller = moteus.Controller(id=CONTROLLER_ID, transport=transport, query_resolution=query_resolution)
    # --find-chest: deepest the chest may be found, leaving room for a full compression and the overshoot margin
    search_limit_m: float = BALL_SCREW_TRAVEL_M - OVERSHOOT_STOP_M - depth_m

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
        warn_if_limited(bench, await read_position_limits(controller), search_limit_m if args.find_chest else start_m,
                        depth_m)
        print(f"Top of travel (startup position): {bench.start_rev:.3f} rev")
        stroke_s: float = 30.0 / args.rate
        if args.streamed:
            method: str = f"streamed trapezoid{', velocity feedforward' if args.feedforward else ''}"
        else:
            method = (f"capped strokes, {COMPRESSION_SPEED_FACTOR * depth_m / stroke_s:.3f} m/s and "
                      f"{COMPRESSION_ACCEL_FACTOR * depth_m / stroke_s ** 2:.2f} m/s^2")
        if args.find_chest:
            where: str = (f"searching for the chest from {args.start_cm:.2f} to {search_limit_m * 100:.2f} cm "
                          "below the top")
        else:
            where = f"starting {args.start_cm:.2f} cm below the top"
        print(f"Plan: {args.depth_cm:.2f} cm at {args.rate:.0f}/min ({method}), torque cap {args.max_torque:.2f} Nm, "
              f"{where}{', ' + str(args.cycles) + ' compressions' if args.cycles else ''}")

        if args.find_chest:
            print(f"\nPress Enter to lower the plunger {args.start_cm:.2f} cm and search for the chest...")
        else:
            print(f"\nPress Enter to lower the plunger {args.start_cm:.2f} cm to the start position...")
        while presses.count < 1:
            await asyncio.sleep(0.05)
        moving = True
        if args.find_chest:
            print("Lowering to the search start.")
            await bench.move_to("lower", start_m, LOWER_VELOCITY_MPS, presses, stop_on_press=None)
            print(f"Searching for the chest at {DESCENT_VELOCITY_MPS * 100:.0f} cm/s, force capped at "
                  f"{DESCENT_MAX_FORCE_N:.0f} N.")
            start_m = await bench.find_chest(start_m, search_limit_m, args.contact_a)
            print("Holding at the chest. Press Enter to start compressions.")
            await bench.move_to("hold", start_m, LOWER_VELOCITY_MPS, presses, stop_on_press=2)
        else:
            print("Lowering. Press Enter to start compressions.")
            await bench.move_to("lower", start_m, LOWER_VELOCITY_MPS, presses, stop_on_press=2)

        print("Compressing. Press Enter to stop.\n")
        await bench.compress(start_m, depth_m, args.rate, args.max_torque, args.streamed, args.feedforward, args.cycles,
                             presses, stop_on_press=3)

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
                        help=f"compression depth (default {DEFAULT_DEPTH_CM}, main code {MAIN_DEPTH_CM})")
    parser.add_argument("--rate", type=float, default=DEFAULT_RATE_CPM,
                        help=f"compressions per minute (default {DEFAULT_RATE_CPM:.0f}, main code {MAIN_RATE_CPM:.0f})")
    parser.add_argument("--max-torque", type=float, default=TORQUE_LIMIT_NM,
                        help=f"Nm (default and maximum {TORQUE_LIMIT_NM:.2f}, the {MAX_PLUNGER_FORCE_N:.0f} N limit)")
    parser.add_argument("--start-cm", type=float, default=BALL_SCREW_TOP_CLEARANCE_M * 100,
                        help=f"how far below the top the plunger goes before compressing, where it should just touch the "
                             f"chest or manikin (default {BALL_SCREW_TOP_CLEARANCE_M * 100:.0f}, where zeroing leaves it)")
    parser.add_argument("--find-chest", action="store_true",
                        help="after lowering to --start-cm, descend slowly until the motor current rises on contact "
                             "(like the main code's zeroing) and compress from there")
    parser.add_argument("--contact-a", type=float, default=None,
                        help=f"with --find-chest: current rise over the free-running baseline that counts as contact "
                             f"(default {CONTACT_THRESHOLD_A}, sensing.CONTACT_THRESHOLD_A)")
    parser.add_argument("--cycles", type=int, default=0, help="stop after this many compressions (default: until Enter)")
    parser.add_argument("--streamed", action="store_true",
                        help="old method: stream the trapezoid one position at a time (deprecated in src/)")
    parser.add_argument("--feedforward", action="store_true",
                        help="with --streamed: send the profile's velocity too (the old moteus_thread.py sent NaN)")
    parser.add_argument("--csv", action="store_true",
                        help="log every sample to Logs/unnested_compression_test_<time>.csv")
    parser.add_argument("--fdcanusb", help="fdcanusb device path, if autodetect doesn't find it")
    args = parser.parse_args()

    if args.start_cm < 0:
        parser.error("--start-cm can't be negative")
    max_depth_cm: float = (BALL_SCREW_TRAVEL_M - OVERSHOOT_STOP_M) * 100 - args.start_cm
    if not 0 < args.depth_cm <= max_depth_cm:
        parser.error(f"--start-cm {args.start_cm:g} plus --depth-cm {args.depth_cm:g} doesn't fit in the "
                     f"{BALL_SCREW_TRAVEL_M * 100:.0f} cm of ball screw travel (BALL_SCREW_TRAVEL_M) with a "
                     f"{OVERSHOOT_STOP_M * 100:.0f} cm overshoot margin. Most --depth-cm can be at this start: "
                     f"{max(max_depth_cm, 0):.2f}")
    if not 0 < args.rate <= MAX_RATE_CPM:
        parser.error(f"--rate must be above 0 and at most {MAX_RATE_CPM:.0f}")
    if not 0 < args.max_torque <= TORQUE_LIMIT_NM:
        parser.error(f"--max-torque must be above 0 and at most {TORQUE_LIMIT_NM:.2f}")
    if args.cycles < 0:
        parser.error("--cycles can't be negative")
    if args.contact_a is not None and not args.find_chest:
        parser.error("--contact-a only applies with --find-chest")
    if args.contact_a is None:
        args.contact_a = CONTACT_THRESHOLD_A
    if not args.contact_a > 0:
        parser.error("--contact-a must be above 0")
    if args.find_chest and args.start_cm / 100.0 >= BALL_SCREW_TRAVEL_M - OVERSHOOT_STOP_M - args.depth_cm / 100.0:
        parser.error(f"With --find-chest, --start-cm must be above the deepest the chest may be found: "
                     f"{(BALL_SCREW_TRAVEL_M - OVERSHOOT_STOP_M) * 100 - args.depth_cm:.2f} cm for this --depth-cm")
    if args.feedforward and not args.streamed:
        parser.error("--feedforward only applies with --streamed")

    try:
        asyncio.run(run(args))
    except KeyboardInterrupt:
        print("\nInterrupted.")


if __name__ == "__main__":
    main()
