"""
Drive the carriage (the lead screw steppers) up and down with the Next and Pause buttons.

    Hold Next:   carriage goes down (towards the patient)
    Hold Pause:  carriage goes up
    Let go, or hold both: it stops
    Ctrl+C:      stop and exit

Pins, direction, steps per meter, speed and acceleration all come from src/stepper.py, so this moves exactly the way the
main code does. It sends the step pulses itself instead of using stepper.set_target() / stepper.update(), because:
  - set_target() only accepts 0..LEAD_SCREW_TRAVEL_M from wherever the program started, so it can't drive the carriage
    above its startup position (e.g. to bring it home after a run left it part way down)
  - stepper.py sends its chunks with WAVE_MODE_ONE_SHOT_SYNC, which can make pigpio replay a chunk forever when a move
    starts after the queue has emptied. Jogging starts and stops constantly, so this runs each move as one wave_chain()
    and ends it with wave_tx_stop(), which never links onto an old waveform.

There are NO travel limits: the carriage moves for as long as a button is held, so watch the end stops.
Positions are estimated from the step timing, in mm from where the carriage was when the script started, positive down.
The stepper drivers stay enabled (holding torque) while the script runs and are put to sleep when it exits.

Don't run this while src/main.py or demo/main.py is running: they use the same buttons, pins and pigpio waveforms.

Usage (the pigpio daemon must be running: sudo pigpiod):
    python3 scripts/driver_steppers.py              # retract speed from stepper.py
    python3 scripts/driver_steppers.py --speed 5    # mm/s
"""

import argparse
import bisect
import math
import sys
import time
from pathlib import Path

import pigpio

# Constants only: none of stepper.py's motion functions are used (see above)
sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "src"))
import stepper  # noqa: E402

# Same as src/HMI.py (importing HMI would pull in pygame). The buttons are active low, and each one shares its ground with
# its LED, so a button only registers a press while its enable (LED) pin is high
NEXT_BTN_PIN: int = 23
PAUSE_BTN_PIN: int = 25
NEXT_ENABLE_PIN: int = 24
PAUSE_ENABLE_PIN: int = 26

DOWN: int = 1  # positive is down, same as stepper.py
UP: int = -1

POLL_PERIOD_S: float = 0.002  # how often the buttons are read
DEBOUNCE_S: float = 0.02  # a button has to read steady this long before a press or release counts
REVERSE_DWELL_S: float = 0.1  # pause before reversing straight from one direction to the other, so no steps get skipped
DRIVER_WAKE_S: float = 0.002  # drivers need ~1.2 ms after waking before they take steps
STATUS_PERIOD_S: float = 0.25  # how often the position is reprinted while moving
MAX_RAMP_STEPS: int = 5000  # caps the ramp waveform's size at very high speeds


class Button:
    """Debounced, active-low button."""

    def __init__(self, pin: int) -> None:
        self.pin: int = pin
        self.held: bool = False  # debounced state
        self._raw: bool = False  # last raw reading
        self._changed: float = time.monotonic()  # when the raw reading last changed

    def update(self, bank: int, now: float) -> None:
        raw: bool = ((bank >> self.pin) & 1) == 0  # pressed pulls the pin low
        if raw != self._raw:
            self._raw = raw
            self._changed = now
        elif raw != self.held and now - self._changed >= DEBOUNCE_S:
            self.held = raw


class Jog:
    """One move in a fixed direction: ramp up at stepper.STEPPER_ACCEL_MPS2, then step at the cruise rate until stopped.
    The waveforms are built once and reused for every move; DIR sets the direction."""

    def __init__(self, pi: pigpio.pi, speed_mps: float) -> None:
        self.pi: pigpio.pi = pi
        cruise_rate: float = speed_mps * stepper.STEPS_PER_M  # steps/s
        accel: float = stepper.STEPPER_ACCEL_MPS2 * stepper.STEPS_PER_M  # steps/s^2
        high_us: int = stepper.STEP_PULSE_HIGH_US

        # Ramp: from rest, step n happens at t = sqrt(2n / accel). Keep stepping on that curve until the step rate reaches
        # the cruise rate
        ramp_periods_us: list[int] = []
        n: int = 0
        while len(ramp_periods_us) < MAX_RAMP_STEPS:
            period_s: float = math.sqrt(2 * (n + 1) / accel) - math.sqrt(2 * n / accel)
            if 1.0 / period_s >= cruise_rate:
                break
            ramp_periods_us.append(max(2 * high_us, round(period_s * 1e6)))
            n += 1
        self.cruise_period_us: int = max(2 * high_us, round(1e6 / cruise_rate))

        # Start time of each ramp step (its rising edge), in seconds from the start of the move, for counting steps
        self.ramp_edges_s: list[float] = []
        t: float = 0.0
        for period_us in ramp_periods_us:
            self.ramp_edges_s.append(t)
            t += period_us * 1e-6
        self.ramp_duration_s: float = t

        step_mask: int = 1 << stepper.STEPPER_STEP_PIN

        def pulses(period_us: int) -> list:
            return [pigpio.pulse(step_mask, 0, high_us), pigpio.pulse(0, step_mask, period_us - high_us)]

        pi.wave_clear()
        self.chain: list[int] = []
        if ramp_periods_us:
            pi.wave_add_generic([p for period_us in ramp_periods_us for p in pulses(period_us)])
            self.chain.append(pi.wave_create())
        pi.wave_add_generic(pulses(self.cruise_period_us))
        cruise_id: int = pi.wave_create()
        self.chain += [255, 0, cruise_id, 255, 3]  # after the ramp, repeat one cruise step forever

        self.direction: int = 0  # direction of the current move, 0 while stopped
        self.start_time: float = 0.0
        print(f"Speed {speed_mps * 1000:.1f} mm/s ({cruise_rate:.0f} steps/s), "
              f"{len(ramp_periods_us)} step ramp ({self.ramp_duration_s * 1000:.0f} ms)")

    def steps_since_start(self, elapsed_s: float) -> int:
        """Steps sent after elapsed_s seconds of the current move"""
        if elapsed_s < self.ramp_duration_s:
            return bisect.bisect_right(self.ramp_edges_s, elapsed_s)
        return len(self.ramp_edges_s) + int((elapsed_s - self.ramp_duration_s) / (self.cruise_period_us * 1e-6)) + 1

    def moved_steps(self) -> int:
        """Signed steps of the current move so far, positive down"""
        if self.direction == 0:
            return 0
        return self.direction * self.steps_since_start(time.monotonic() - self.start_time)

    def start(self, direction: int) -> None:
        dir_level: int = stepper.STEPPER_DIR_DOWN_LEVEL if direction == DOWN else 1 - stepper.STEPPER_DIR_DOWN_LEVEL
        self.pi.write(stepper.STEPPER_DIR_PIN, dir_level)
        self.pi.wave_chain(self.chain)
        self.start_time = time.monotonic()
        self.direction = direction

    def stop(self) -> int:
        """Stop the current move (no deceleration ramp, same as stepper.halt()). Returns its signed steps"""
        if self.direction == 0:
            return 0
        steps: int = self.moved_steps()
        self.pi.wave_tx_stop()
        self.pi.write(stepper.STEPPER_STEP_PIN, 0)  # in case the stop landed mid-pulse
        self.direction = 0
        return steps


def mm(steps: int) -> float:
    return steps / stepper.STEPS_PER_M * 1000


def run(speed_mps: float) -> None:
    pi = pigpio.pi()
    if not pi.connected:
        sys.exit("Can't connect to the pigpio daemon. Start it with: sudo pigpiod")

    awake: int = 0 if stepper.STEPPER_SLEEP_ACTIVE_LOW else 1
    jog: Jog | None = None
    try:
        for pin in (NEXT_BTN_PIN, PAUSE_BTN_PIN):
            pi.set_mode(pin, pigpio.INPUT)
            pi.set_pull_up_down(pin, pigpio.PUD_UP)
        for pin in (NEXT_ENABLE_PIN, PAUSE_ENABLE_PIN):
            pi.set_mode(pin, pigpio.OUTPUT)
            pi.write(pin, 1)  # LEDs on, which is also what lets the buttons register
        for pin in (stepper.STEPPER_STEP_PIN, stepper.STEPPER_DIR_PIN, stepper.STEPPER_SLEEP_PIN):
            pi.set_mode(pin, pigpio.OUTPUT)
        pi.write(stepper.STEPPER_STEP_PIN, 0)
        pi.write(stepper.STEPPER_SLEEP_PIN, awake)
        time.sleep(DRIVER_WAKE_S)

        jog = Jog(pi, speed_mps)
        print(f"Usable carriage travel per stepper.py: {stepper.LEAD_SCREW_TRAVEL_M * 1000:.1f} mm. No limits are enforced.")
        print("Hold Next = down, hold Pause = up. Ctrl+C to exit.")

        next_btn, pause_btn = Button(NEXT_BTN_PIN), Button(PAUSE_BTN_PIN)
        position_steps: int = 0  # from the start of the script, positive down
        last_status: float = 0.0

        while True:
            now: float = time.monotonic()
            bank: int = pi.read_bank_1()
            next_btn.update(bank, now)
            pause_btn.update(bank, now)

            wanted: int = 0
            if next_btn.held and not pause_btn.held:
                wanted = DOWN
            elif pause_btn.held and not next_btn.held:
                wanted = UP

            if wanted != jog.direction:
                if jog.direction != 0:
                    moved: int = jog.stop()
                    position_steps += moved
                    print(f"\rStopped at {mm(position_steps):+7.2f} mm (moved {mm(moved):+.2f} mm)      ")
                    if wanted != 0:
                        time.sleep(REVERSE_DWELL_S)
                if wanted != 0:
                    jog.start(wanted)
                    print("Down..." if wanted == DOWN else "Up...")
                    last_status = now
            elif jog.direction != 0 and now - last_status >= STATUS_PERIOD_S:
                print(f"\r  {mm(position_steps + jog.moved_steps()):+7.2f} mm", end="", flush=True)
                last_status = now

            time.sleep(POLL_PERIOD_S)

    except KeyboardInterrupt:
        print()
    finally:
        # Stop first; each step is guarded so one failure doesn't skip the rest
        for cleanup in (
            lambda: jog.stop() if jog is not None else None,
            pi.wave_tx_stop,
            lambda: pi.write(stepper.STEPPER_STEP_PIN, 0),
            pi.wave_clear,
            lambda: pi.write(stepper.STEPPER_SLEEP_PIN, 1 - awake),
            lambda: pi.write(NEXT_ENABLE_PIN, 0),
            lambda: pi.write(PAUSE_ENABLE_PIN, 0),
        ):
            try:
                cleanup()
            except Exception as e:
                print(f"Cleanup step failed: {e}")
        pi.stop()
        print("Steppers stopped and drivers asleep.")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--speed", type=float, default=stepper.RETRACT_VELOCITY_MPS * 1000,
                        help="carriage speed in mm/s (default: stepper.RETRACT_VELOCITY_MPS)")
    args = parser.parse_args()
    if not args.speed > 0:
        parser.error("--speed must be positive")
    run(args.speed / 1000)


if __name__ == "__main__":
    main()
