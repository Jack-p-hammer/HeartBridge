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

Each run of `src/main.py` writes every IMU read during zeroing, compressions and pause to `Logs/imu_<timestamp>.csv`, with the same timestamp as that run's `heartBridge_<timestamp>.log`. A row is one read, one per main loop tick (about 50 a second): the time, the mode, the kneel check's verdict, the accelerometer reading in the IMU's axes (`ax`, `ay`, `az`) and in the frame's axes (`dev_x`, `dev_y`, `dev_z`, see [IMU mount calibration](#imu-mount-calibration)), the tilt since the frame was placed (`tilt_x_deg`, `tilt_z_deg`), the shove check's verdict and reading (`shove_check`, `shove_enforced`, `shove_x_mps2`, `shove_z_mps2`, see [Shove check](#shove-check)), and the plunger position and motor current at that moment. Demo runs don't write one.

To look at a run:

```bash
python scripts/plot_imu_log.py                         # newest log
python scripts/plot_imu_log.py Logs/imu_<timestamp>.csv
python scripts/plot_imu_log.py --start 30 --end 45     # zoom in on 30-45 s after the first read
python scripts/plot_imu_log.py --tilt-limit 5 --shove-limit 1.5   # mark the limits on the tilt and shove panels
python scripts/plot_imu_log.py --summary               # summary only, no plot
```

It prints a summary (rate, gaps, kneel check failures and shoves, and the tilt, shove and accelerometer readings' mean, spread and range in each mode, which is what to set the checks' limits from) and plots the three axes, the tilt, the shove and the plunger position against time. The summary runs on the Pi as is. Plotting needs matplotlib, `pip install -r requirements-dev.txt`. Over SSH with no display, the plot is saved as a PNG next to the CSV instead. To look at logs on a laptop, copy the `Logs/` folder off the Pi first.

### IMU mount calibration

The code works in the frame's own axes, not the IMU's, so it doesn't matter how the IMU is mounted:

- `device_x`: along the body, toward the end of the frame marked "A"
- `device_y`: up
- `device_z`: across the body, to the right when standing at the plunger facing end A

They're right-handed. With the IMU as it's mounted now, they're close to the IMU's own −X, −Y and +Z.

`imu_mount.json` holds these axes as measured by `python scripts/imu_mount_calibrate.py`, which walks through standing the frame flat and tipping it each way. `src/main.py` doesn't start without a valid `imu_mount.json`. Run the calibration again whenever the IMU or its board is remounted, and commit the new file. Files from before the axes were renamed (when `device_y` was across and `device_z` up) have no `axes_version` and are refused, since their axes would load with the wrong meanings.

The frame works either way round on a patient, so end A can face the head or the feet. Everything along `device_x` and `device_z` treats both directions alike.

### Kneel check: tilt since the frame was placed

The kneel check watches how far the frame tips once it's on the patient:

1. When zeroing starts (frame placed, rescuers on the knee pads), the first `TILT_BASELINE_SEC` of reads are averaged into a baseline. The `kneel_check` column reads `wait` until then.
2. On every read after that, the reading averaged over the last `TILT_AVERAGE_SEC` is compared with the baseline: the tilt along `device_x` (toward either end) and along `device_z` (toward either side). `TILT_AVERAGE_SEC` is exactly two compressions at 110 a minute, so the compressions' shaking cancels out of the average; keep it a whole number of compressions if the rate changes. A wait between reads (COMPRESSION_PREP, a pause) counts as at most `TILT_MAX_STEP_SEC`, so the average carries on from the last reads instead of starting over from a few shaken ones.
3. Either tilt past its limit, in either direction, is a kneel failure. The limits are in degrees, per mode: `zeroing_limits` and `compression_limits` in `src/sensing.py` (pause uses the compression limits).

The limits (5°) are checked on the bench with `scripts/movement_check.py`, which doesn't run compressions. They still need checking against compressions on a manikin, from the `tilt_x_deg` and `tilt_z_deg` columns of the IMU log, with the frame both ways round.

### Kneel check: log only for now

`KNEEL_CHECK_ENABLED` in `src/sensing.py` is `False`. The kneel check still runs on every read and its verdict goes in the IMU log (the `kneel_check` column), but a failure doesn't stop compressions. This lets runs get far enough to collect the data the real limits come from. Each run logs a warning at startup while it's off.

**While it's off, only run on the bench or a manikin, with someone on the Pause button.** Set it to `True` once real limits are set.

### Shove check

The shove check looks for the frame being pushed along the floor. On every read, once the tilt baseline is taken:

1. The reading averaged over the last `SHOVE_AVERAGE_SEC` (0.1 s), minus the tilt average over `TILT_AVERAGE_SEC` (gravity plus any slow lean), along `device_x` and `device_z`, is the shove in m/s². A push reads one sign while the frame speeds up, then the other as it stops. Positive is toward end A / to the right of end A.
2. Either shove past its limit, in either direction, counts. The limits are `shove_x_mps2` and `shove_z_mps2` in `zeroing_limits` and `compression_limits`, 1.5 m/s², checked on the bench like the tilt limits and still to check against compressions on a manikin.
3. Each shove is one line in the run's log when it starts and one when it's over (after `SHOVE_MERGE_SEC` of passing reads, so a push and its stop are one shove), with how long it lasted and its peak.

With `SHOVE_CHECK_ENABLED` in `src/sensing.py` set to `True`, a shove returns `ERROR_IMU_SHOVE`, which `src/main.py` handles like a kneel failure: the KNEEL_FAILURE state pauses compressions, plays the kneel failure prompt and waits for Next, then goes back to ALIGNMENT and on through zeroing, which takes a new tilt baseline. If a kneel failure and a shove show up on the same read, the kneel failure is the one reported. `SHOVE_CHECK_ENABLED` is `False` for now, like `KNEEL_CHECK_ENABLED`: shoves are only logged (the `shove_enforced` column says which), and each run logs a warning at startup. **While it's off, only run on the bench or a manikin, with someone on the Pause button.**

What it can't see: a slow slide (it barely accelerates). And an accelerometer can't tell a quick change of lean from a shove, nor a hard shove from a lean until the stop cancels it, so either check can briefly react to the other's movement. `python scripts/movement_check.py` shows both checks live.

## Bench and bring-up scripts

Run these the same way, e.g. `python3 scripts/slow_jog.py`.

- `scripts/`: bench tools
  - `slow_jog.py`: slow jog test for the plunger motor
  - `spin_test.py`: spin the motor a set number of turns and back
  - `driver_steppers.py`: drive the carriage with the buttons, hold Next to go down and Pause to go up. No travel limits
  - `set_position_limits.py`: set the moteus position limits and save them to flash
  - `lasers.py`, `laser_toggle.py`: toggle the alignment lasers
  - `I2C_scanner.py`: list devices on the I2C bus
  - `imu_calibrate.py`: one-time BNO085 accelerometer calibration, saved to the IMU's flash. Holds the board on each of its 6 faces, and prints the gravity reading before and after
  - `imu_mount_calibrate.py`: measures how the IMU sits in the frame and saves it to `imu_mount.json`, see [IMU mount calibration](#imu-mount-calibration)
  - `movement_check.py`: runs the kneel (tilt) and shove checks on their own, without the state machine or motor. Press Enter to simulate compressions starting, then it prints the IMU reading, the tilt and the shove, and both checks' verdicts until Ctrl+C. `--tilt-x`/`--tilt-z` and `--shove-x`/`--shove-z` try other limits. Logs to `Logs/imu_movement_check_<timestamp>.csv`
  - `plot_imu_log.py`: summarize and plot an IMU log, see [IMU logs](#imu-logs)
- `PCB validation/`: board validation checks for the buttons, force sensor and lasers