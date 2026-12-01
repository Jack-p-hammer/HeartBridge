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

Each run of `src/main.py` writes every IMU read during zeroing, compressions and pause to `Logs/imu_<timestamp>.csv`, with the same timestamp as that run's `heartBridge_<timestamp>.log`. A row is one read, about 20 a second: the time, the mode, the kneel check's verdict, the accelerometer x, y and z in m/s², and the plunger position and motor current at that moment. Demo runs don't write one.

To look at a run:

```bash
python scripts/plot_imu_log.py                         # newest log
python scripts/plot_imu_log.py Logs/imu_<timestamp>.csv
python scripts/plot_imu_log.py --start 30 --end 45     # zoom in on 30-45 s after the first read
python scripts/plot_imu_log.py --summary               # summary only, no plot
```

It prints a summary (rate, gaps, kneel check failures, and the accelerometer's mean, spread and range in each mode, which is what to set the kneel check's limits from) and plots the three axes and the plunger position against time. The summary runs on the Pi as is. Plotting needs matplotlib, `pip install -r requirements-dev.txt`. Over SSH with no display, the plot is saved as a PNG next to the CSV instead. To look at logs on a laptop, copy the `Logs/` folder off the Pi first.

### Kneel check: log only for now

`KNEEL_CHECK_ENABLED` in `src/sensing.py` is `False`. The kneel check still runs on every read and its verdict goes in the IMU log (the `kneel_check` column), but a failure doesn't stop compressions. The placeholder limits fail on any real reading, so this lets runs get far enough to collect the data the real limits come from. Each run logs a warning at startup while it's off.

**While it's off, only run on the bench or a manikin, with someone on the Pause button.** Set it to `True` once real limits are set.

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
  - `plot_imu_log.py`: summarize and plot an IMU log, see [IMU logs](#imu-logs)
- `PCB validation/`: board validation checks for the buttons, force sensor and lasers