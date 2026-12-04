# HeartBridge Raspberry Pi code

The Python controller for HeartBridge. `src/main.py` runs the CPR state machine; `sensing.py`, `actuation.py` and `HMI.py` handle the sensors, the moteus motor controller, and the screen, audio, buttons and lasers.

All commands below are run from inside this folder (`Raspberry Pi code/`). The folder name has spaces, so quote it when you `cd` into it:

```bash
cd "Raspberry Pi code"
```

## Code writing notes

Use `logging.debug/.warning/.error` instead of `print` statements. That way messages land in the HeartBridge log files, not just the console.

---

## First-time setup

Do this once per machine (the Pi or a laptop).

### 1. Raspberry Pi only: system setup

1. Enable I2C (used by the time-of-flight and IMU sensors): `sudo raspi-config` → Interface Options → I2C → Enable, then reboot.
2. Install the pigpio daemon, which the code uses for buttons, LEDs and lasers:
   ```bash
   sudo apt install pigpio
   ```
3. Optional: start the daemon automatically on every boot, so you don't have to run `sudo pigpiod` each time:
   ```bash
   sudo systemctl enable --now pigpiod
   ```

This should all be done aready.

### 2. Create the virtual environment

Create the environment:

```bash
python -m venv .venv
```

Activate it:

- **Raspberry Pi / Linux / macOS:** `source .venv/bin/activate`
- **Windows (PowerShell):** `.venv\Scripts\Activate.ps1`
- **Windows (Git Bash):** `source .venv/Scripts/activate`

Your prompt should now start with `(.venv)`.

### 3. Install the requirements

```bash
pip install -r requirements.txt
```

### 4. Run code tests

```bash
python -m pytest -q
```

The tests use fake hardware, so they run on a laptop too. See [tests/README_TESTING.md](tests/README_TESTING.md).

---

## When `requirements.txt` changes

After pulling changes that touch `requirements.txt`, activate the environment (step 2 above) and reinstall:

```bash
pip install -r requirements.txt
```

This installs anything new and upgrades anything whose version changed. It does **not** remove packages that were taken out of `requirements.txt`.

---

## Running the machine (on the Pi)

1. Make sure the pigpio daemon is running. If it wasn't enabled at boot, run `sudo pigpiod`.
2. Activate the environment.
3. Start the controller:
   ```bash
   python src/main.py
   ```

Running over SSH works: if no display is set, the screen and audio are sent to the Pi's own desktop. Each run writes a log to `Logs/heartBridge_<timestamp>.log`, and every IMU read to `Logs/imu_<timestamp>.csv` (see [IMU logs](#imu-logs)).

### Demo mode

`python demo/main.py` runs a copy of the state machine in `src/main.py`, with `demo/sensing.py` and `demo/actuation.py` in place of the `src/` versions. The force sensor, ToF sensor and IMU aren't used. STARTUP lowers the carriage `STARTUP_LOWER_M` (1 inch) from fully retracted, and zeroing drives it to the hardcoded `DEMO_ZERO_POSITION_M` (both set in `demo/actuation.py`). The motor and steppers still move. Press Esc or Q to stop the motor and exit. Demo runs log to `Logs/heartBridge_demo_<timestamp>.log`.

## IMU logs

Each run of `src/main.py` writes every IMU read during zeroing, compressions and pause to `Logs/imu_<timestamp>.csv`, with the same timestamp as that run's `heartBridge_<timestamp>.log`. A row is one read, one per main loop tick (about 50 a second): the time, the mode, the tilt check's verdict (`tilt_check`), the accelerometer reading in the IMU's axes (`ax`, `ay`, `az`) and in the frame's axes (`dev_x`, `dev_y`, `dev_z`, see [IMU mount calibration](#imu-mount-calibration)), the BNO085's game rotation vector (`quat_i`, `quat_j`, `quat_k`, `quat_real`, what tilt is worked out from), the tilt since the frame was placed, in any direction (`tilt_deg`), the shove check's verdict and reading (`shove_check`, `shove_x_mps2`, `shove_z_mps2`, see [Shove check](#shove-check)), and the plunger position and motor current at that moment. Demo runs don't write one.

To look at a run:

```bash
python scripts/plot_imu_log.py                         # newest log
python scripts/plot_imu_log.py Logs/imu_<timestamp>.csv
python scripts/plot_imu_log.py --start 30 --end 45     # zoom in on 30-45 s after the first read
python scripts/plot_imu_log.py --tilt-limit 5 --shove-limit 1.5   # mark the limits on the tilt and shove panels
python scripts/plot_imu_log.py --summary               # summary only, no plot
```

It prints a summary (rate, gaps, tilt check failures and shoves, and the tilt, shove and accelerometer readings' mean, spread and range in each mode, which is what to set the checks' limits from) and plots the three axes, the tilt, the shove and the plunger position against time. The summary runs on the Pi as is. Plotting needs matplotlib, `pip install -r requirements-dev.txt`. Over SSH with no display, the plot is saved as a PNG next to the CSV instead. To look at logs on a laptop, copy the `Logs/` folder off the Pi first.

### IMU mount calibration

The shove check and the IMU log's `dev_*` columns work in the frame's own axes, not the IMU's, so it doesn't matter how the IMU is mounted (the tilt check doesn't need them at all, see below):

- `device_x`: along the body, toward the end of the frame marked "A"
- `device_y`: up
- `device_z`: across the body, to the right when standing at the plunger facing end A

They're right-handed. With the IMU as it's mounted now, they're close to the IMU's own −X, −Y and +Z.

These axes are the `IMU_DEVICE_AXES` constant in `src/sensing.py`. `src/main.py` doesn't start if they aren't unit length, perpendicular and right-handed, which catches a mistyped paste. Remeasure them whenever the IMU or its board is remounted, with `python scripts/imu_calibrate.py --mount`: it walks through standing the frame flat and tipping it each way, then prints a new `IMU_DEVICE_AXES` to paste into `src/sensing.py`. It doesn't save anything.

The frame works either way round on a patient, so end A can face the head or the feet. Everything along `device_x` and `device_z` treats both directions alike.

### Tilt check: tilt since the frame was placed

The tilt check watches how far the frame tips once it's on the patient. Tilt comes from the BNO085's game rotation vector (`BNO_REPORT_GAME_ROTATION_VECTOR`): an orientation quaternion that the chip fuses from its accelerometer and gyro. So compressions' shaking and shoves barely move it, and a lean shows straight away; the raw accelerometer alone can't tell a shove from a lean. Its pitch and roll are held to gravity, but its heading has no reference and drifts, so only which way is up is taken from it, and heading drift can't show up as tilt. The math is in the Tilt Detection section of `src/sensing.py`.

1. When zeroing starts (frame placed, rescuers on the knee pads), up over the first `TILT_BASELINE_SEC` of reads is averaged into a baseline. The `tilt_check` column reads `wait` until then.
2. On every read after that, the tilt is the angle between the baseline's up and this read's up: how far the frame has tipped since it was placed, in any direction. There's no averaging; the chip's fusion already smooths it. An angle between two vectors is the same in any axes, so this doesn't need the mount calibration, and it's the same whichever way round the frame is.
3. Tilt past the limit fails the check. The limit is `tilt_deg`, in degrees, per mode: `zeroing_limits` and `compression_limits` in `src/sensing.py` (pause uses the compression limits).

The limit (5°) was checked on the bench with `scripts/movement_check.py`, which doesn't run compressions, back when it was 5° along `device_x` and `device_z` separately. One limit in any direction is stricter on a diagonal lean. It still needs checking against compressions on a manikin, from the `tilt_deg` column of the IMU log, with the frame both ways round. That run should also show that the chip's fusion keeps the shaking out of the quaternion (a flat `tilt_deg` while compressing).

`init_sensors()` only needs one good IMU read, not a still frame, so the machine starts even while it's being carried. `scripts/movement_check.py` checks at its start that up from the quaternion agrees with up from the accelerometer (the frame still) to within 10°. Run it after any change to the IMU, its mounting or its library.

### Turning the checks on and off

Either check failing is a kneel failure: the frame has moved, so the rescuers kneeling on it aren't holding it in place. `KNEEL_FAILURE_ENFORCED` in `src/sensing.py` decides whether a kneel failure stops compressions. Both checks always run and their verdicts go in the IMU log (the `tilt_check` and `shove_check` columns, with `kneel_enforced` saying whether they were stopping compressions). When it's `False`, neither stops compressions and each run logs a warning at startup. **While it's off, only run on the bench or a manikin, with someone on the Pause button.**

### Shove check

The shove check looks for the frame being pushed along the floor. On every read, once the tilt baseline is taken:

1. The raw accelerometer reading averaged over the last `SHOVE_RECENT_WINDOW_SEC` (0.1 s), minus its average over `SHOVE_GRAVITY_WINDOW_SEC` (two compressions, so their shaking cancels out; this stands for gravity plus any slow lean), along `device_x` and `device_z`, is the shove in m/s². A wait between reads (e.g. a pause) counts as at most `SHOVE_MAX_GAP_SEC`, so that average carries on from the last reads. A push reads one sign while the frame speeds up, then the other as it stops. Positive is toward end A / to the right of end A.
2. Either shove past its limit, in either direction, counts. The limits are `shove_x_mps2` and `shove_z_mps2` in `zeroing_limits` and `compression_limits`, 2 m/s², checked on the bench like the tilt limits and still to check against compressions on a manikin.
3. Like the tilt check, the run's log gets one line each time the shove check's verdict changes (failing, then passing again). A push and its stop can pass for a read or two in between as the shove crosses zero, so one shove can show up as more than one failure. `scripts/plot_imu_log.py` merges them back into one shove and reports how long it lasted and its peak.

With `KNEEL_FAILURE_ENFORCED` on, a failed tilt or shove check returns `ERROR_IMU_KNEEL_FAILURE`, and the run's log names which check failed. `src/main.py`'s KNEEL_FAILURE state pauses compressions, plays the kneel failure prompt and waits for Next, then goes back to ALIGNMENT and on through zeroing, which takes a new tilt baseline.

What it can't see: a slow slide (it barely accelerates). And since it uses the raw accelerometer, a quick change of lean reads as a shove for a moment (the tilt, from the quaternion, doesn't have the opposite problem). `python scripts/movement_check.py` shows both checks live.

## Bench and bring-up scripts

Run these the same way, e.g. `python3 scripts/slow_jog.py`.

- `scripts/`: bench tools
  - `slow_jog.py`: slow jog test for the plunger motor
  - `spin_test.py`: spin the motor a set number of turns and back
  - `driver_steppers.py`: drive the carriage with the buttons, hold Next to go down and Pause to go up. No travel limits
  - `set_position_limits.py`: set the moteus position limits and save them to flash
  - `lasers.py`, `laser_toggle.py`: toggle the alignment lasers
  - `I2C_scanner.py`: list devices on the I2C bus
  - `imu_calibrate.py`: one-time BNO085 accelerometer calibration, saved to the IMU's flash. Holds the board on each of its 6 faces, and prints the gravity reading before and after. `--mount` instead measures how the IMU sits in the frame and prints `IMU_DEVICE_AXES` for `src/sensing.py`, see [IMU mount calibration](#imu-mount-calibration)
  - `movement_check.py`: runs the tilt and shove checks on their own, without the state machine or motor. Press Enter to simulate compressions starting, then it prints the IMU reading, the tilt and the shove, and both checks' verdicts until Ctrl+C. `--tilt` and `--shove-x`/`--shove-z` try other limits. Logs to `Logs/imu_movement_check_<timestamp>.csv`
  - `plot_imu_log.py`: summarize and plot an IMU log, see [IMU logs](#imu-logs)
- `PCB validation/`: board validation checks for the buttons, force sensor and lasers