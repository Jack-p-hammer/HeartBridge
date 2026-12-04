# CPR Machine Code Tests
This folder contains simple tests for the parts of the project that can be checked without the real hardware attached.

## Why these tests exist
The machine depends on sensors, buttons, LEDs, and a motor controller. Those pieces are hard to test on a laptop, so these tests use small fake versions of the hardware interfaces instead.

## How to run the tests
From the `Raspberry Pi code/` folder, with its virtual environment active, run:

```bash
python -m pytest -q
```

If you only want to run the tests in this folder, that same command will do it.

## Notes for future contributors
- These tests use fake hardware.
- If new hardware logic is added, add or update tests in this folder.


## Current test inventory
Format: `case -> result`.

### HMI tests
- init_Pi(): pigpio daemon connected -> NORMAL_OPERATION, get_pi() returns
  the shared instance. daemon unavailable -> ERROR_INIT_FAILURE.
- init_HMI(): healthy GPIO -> pins configured (Next/Pause input+pullup,
  LED/laser output+pulldown), laser PWM off. pygame/mixer failure ->
  ERROR_PYGAME_INIT_FAILURE. display failure -> ERROR_INIT_FAILURE. button/
  LED GPIO failure -> ERROR_INIT_FAILURE. laser PWM init failure ->
  ERROR_PI_DAEMON_FAILURE.
- enable/disable_next/pause_button(): writes HIGH/LOW to LED pin. Repeated
  call -> idempotent. pigpio write exception -> ERROR_PI_DAEMON_FAILURE.
- next/pause_button_pressed(): active low, pin LOW/HIGH -> True/False. press
  within BUTTON_TIMEOUT_SEC of the last accepted press (either button) ->
  False, accepted again once the timeout elapses. Both pins LOW -> first read
  True, second locked out. pigpio read exception -> ERROR_PI_DAEMON_FAILURE,
  False.
- enable/disable_lasers(): writes nonzero/zero duty cycle to laser pin.
  LASER_PWM_DUTY_CYCLE in {0, 0.25, 0.5, 1.0} -> raw value DUTY_CYCLE *
  SCALE, NORMAL_OPERATION. LASER_PWM_DUTY_CYCLE in {-0.1, 1.5} (real pigpio
  rejects via a negative return code) -> ERROR_PI_DAEMON_FAILURE. pigpio
  exception (e.g. daemon/socket failure) -> ERROR_PI_DAEMON_FAILURE /
  ERROR_INIT_FAILURE, never raises. repeated enable or repeated disable ->
  idempotent, same PWM call each time.
- pump_events(): healthy pygame -> NORMAL_OPERATION. broken event queue ->
  WARNING_PYGAME_PUMP_FAILURE.
- set_image()/set_audio()/set_image_audio(): valid prompt -> plays looped.
  pygame load failure (real missing file) or Channel.play() failure ->
  ERROR_UNKNOWN_IMAGE / ERROR_PYGAME_FAILURE. image failure -> audio not
  attempted. image succeeds, audio fails -> audio's error code propagated,
  not silently NORMAL_OPERATION. no audio configured (empty-path stand-in
  prompt, since every real prompt has a file) -> playback stopped, NORMAL_OPERATION, not a distinct
  ERROR_UNKNOWN_AUDIO code. same prompt set twice -> playback restarted both
  times, but Sound loaded from disk only once (cached, not reloaded on
  repeat).
- audio_finished(): elapsed < prompt length -> False. elapsed >= length ->
  True. audio-less state -> True. no prompt ever played -> True.

### Sensing tests
- init_sensors(): I2C/IMU unavailable -> ERROR_INIT_FAILURE. rotary
  absolute-zero read raises -> ERROR_INIT_FAILURE. healthy hardware ->
  NORMAL_OPERATION, rotary absolute zero captured. the DEPRICATED ToF and
  force sensor (ADC) missing or failing -> still NORMAL_OPERATION, ADC never read.
  accelerometer and game rotation vector reports enabled at
  IMU_REPORT_INTERVAL_US. the first IMU read raises or returns None ->
  ERROR_INIT_FAILURE. the frame moving (accel well off gravity) -> still
  NORMAL_OPERATION, there's no IMU zeroing. an older
  bno08x library without report_interval -> falls back to its default for
  both, still NORMAL_OPERATION.
  IMU mount calibration missing, unreadable, or not unit length, perpendicular
  and right-handed axes (or NaN) -> ERROR_INIT_FAILURE. a file with the old axis
  names (no axes_version, device_y across) -> ERROR_INIT_FAILURE. imu_mount.json
  in the repo, if any -> loads. tests use tests/imu_mount_identity.json (device
  axes = IMU axes, so device_y is up), set by conftest.py.
- read_IMU(): (IMU accel, game rotation vector) -> same values. either read None
  -> None. the fake IMU's game rotation vector
  follows its acceleration (an orientation with that as up, a frame at rest)
  unless a test sets it apart (a shove, heading drift).
- read_sensors(): within limits, in every mode -> NORMAL_OPERATION. chest
  contact (sensing._chest_contact_detected(), patched) while zeroing ->
  ZEROING_FINISHED, even tipped past the limit; outside zeroing -> ignored.
  tipped past the limit since the baseline -> ERROR_IMU_KNEEL_FAILURE with
  KNEEL_CHECK_ENABLED on, NORMAL_OPERATION while it's only logging. invalid mode, or rotary/IMU raises mid-operation
  -> ERROR_SENSOR_FAILURE. ToF/ADC failing -> ignored, ADC never read.
- IMU log (CSVs in pytest's tmp_path, never Logs/): header of
  IMU_LOG_COLUMNS, then one row per read_sensors() call with its mode, kneel
  check verdict, accel, game rotation vector, plunger travel from the startup position and motor
  current (blank if the controller has none). the kneel check's own verdict is
  logged even when chest contact makes the read return ZEROING_FINISHED. no
  path -> no log. a write that fails -> logged, logging stops, read_sensors()
  result unchanged. a log that can't be opened -> logged, init still
  NORMAL_OPERATION. a repeat init_sensors() starts a new file. close_imu_log()
  safe to repeat. saved to disk (fsync) on the first row, every mode change,
  every new kneel failure, and every IMU_LOG_FSYNC_SEC.
- kneel check logging: a stretch of failures is one log line (a warning
  while only logging, an error enforced), and passing again is one more.
  after reset_tilt_baseline(), the next failure is logged again.
- tilt detection: up from the game rotation vector, no turn -> the IMU's z,
  the test mount level -> the IMU's y; the heading (15, -40, 170 degrees) or
  the quaternion's sign -> same up. angle between two vectors: 0, 90 and 180
  degrees, any length, 0.001 degrees accurately, NaN in -> NaN. no tilt until
  TILT_BASELINE_SEC of reads, the baseline is their average (leaning 2 degrees
  each way -> level). tilt is the angle in any direction (hypot of the two
  leans), on the next read with no averaging. heading drift on a frame placed
  on a slope -> no tilt, and leaning further or sideways still reads right. a
  z-down world -> same tilt. NaN quaternion -> NaN tilt.
- tilt through read_sensors() (instant_tilt fixture: the first read is the
  baseline): the real, 8 degree off mount calibration doesn't change the tilt.
  one limit in any direction: toward either end, either side, or on a diagonal
  (4 and 4 -> 5.7 degrees) trips it, under it passes. tilt_exceeded(): at the
  limit passes, NaN trips, no tilt yet passes. zeroing limits while zeroing,
  compression limits in compressions and pause. a frame placed already tipped
  (sloped chest) -> that's the baseline, only further tipping counts. tilt
  comes from the quaternion: compression-sized shaking in the accelerometer
  (one read ~10 degrees) with a level quaternion -> no tilt.
- shove (reads every 20 ms through imu_read() then _shove_mps2()): none
  ("wait" in the log, blank columns) until the tilt baseline is taken, and none
  again after reset_tilt_baseline(). a still frame -> 0. a push toward end A
  reads + past the limit, its stop - past it, still again -> 0. an 8 degree lean
  over a second stays under 0.8 m/s^2. a shove (accelerometer pushed,
  quaternion level) doesn't move the tilt. after a 2 s wait with no reads, the
  shove's gravity average carries on (MOTION_MAX_STEP_SEC). each limit trips both ways along both
  axes, NaN trips, under it passes, SensorLimits without shove limits never
  trips. through read_sensors() (patched sensing.time.monotonic): a push and
  its stop are one "shove detected" and one "shove over" log line, rows past
  the limit are "fail" in shove_check, the kneel check never fails, and reads
  still return NORMAL_OPERATION (KNEEL_CHECK_ENABLED off). KNEEL_CHECK_ENABLED
  on (patched _shove_mps2) -> ERROR_IMU_SHOVE in zeroing, compressions and
  pause, kneel_enforced 1 in the log; off -> NORMAL_OPERATION, kneel_enforced
  0. a kneel failure on the same read ->
  ERROR_IMU_KNEEL_FAILURE. chest contact while zeroing -> ZEROING_FINISHED.
  enforced, a shove is one ERROR log line. init warns while the checks are off.
  reset_tilt_baseline() -> the next read is the new baseline.
- zero_position(): zeroing finished -> rotary position captured, absolute
  zero kept, NORMAL_OPERATION. no chest contact -> ERROR_SENSOR_FAILURE.
- zero_rotary_encoder(): read raises -> ERROR_SENSOR_FAILURE, never raises.
- chest contact detection (motor current, fake replies 10 ms apart, detection
  constants varied): before init_contact_detection() or after
  reset_contact_detection() -> never contact. samples while settling ignored,
  even large ones. baseline = average |q current| over its window (either
  sign). contact = ZEROING_SPIKE_SAMPLES in a row strictly over baseline +
  ZEROING_CURRENT_THRESHOLD_A; one fewer, or a sample at the threshold,
  restarts the count. every sample since the last read is checked, so a spike
  that's over by the read still counts. replies from before the descent
  started don't count. no baseline samples -> never contact. contact latches
  (read_sensors() and zero_position() still see it) until detection restarts.
- battery_check(): healthy/low/unreadable voltage -> NORMAL_OPERATION /
  ERROR_LOW_BATTERY / ERROR_MOTOR_FAILURE.
- check_lead_screw_position(): encoders within tolerance of the command, or
  anywhere between the position and setpoint -> NORMAL_OPERATION. encoders
  lagging the position (missed steps) or screws too far apart from each other
  (racking) -> ERROR_MOTOR_FAILURE. no encoder readings -> ERROR_SENSOR_FAILURE.

### Actuation tests
- init_motor()/get_motor_controller(): healthy moteus construction ->
  NORMAL_OPERATION, same instance on later calls. failing construction ->
  ERROR_INIT_FAILURE. command loop with no controller -> ERROR_INIT_FAILURE,
  returns without raising.
- init_steppers(): any one pigpio setup call (pin mode, STEP/DIR/EN write,
  waveform clear) raises -> ERROR_INIT_FAILURE.
- init_zeroing()/init_compressions(): records start time. init_compressions()
  also returns it. init_zeroing() starts a new tilt baseline.
- zeroing(), stages CARRIAGE (STEPPER_ZEROING only) -> PLUNGER_READY ->
  DESCENT: motor error -> ERROR_MOTOR_FAILURE. pigpio failure while lowering
  the carriage -> ERROR_MOTOR_FAILURE, steppers halted. healthy sensors ->
  NORMAL_OPERATION.
  - CARRIAGE: target is LEAD_SCREW_TRAVEL_M less 0.5 in. lowers to whatever
    EXTENSION_STROKE_LIMIT_M is with the plunger held at its descent start,
    then PLUNGER_READY (reaching it is not a failure).
  - PLUNGER_READY: descent starts only once the plunger is within the
    tolerance (varied) of BALL_SCREW_TOP_CLEARANCE_M, from above or below,
    with contact detection starting with it. without STEPPER_ZEROING, zeroing
    starts here and the steppers are never touched.
  - DESCENT: pure velocity control down at actuation.ZEROING_DESCENT_VELOCITY_MPS
    (varied; a ZEROING_DESCENT target without a positive speed is refused),
    torque capped at actuation.ZEROING_DESCENT_MAX_FORCE_N's (varied, scales
    with the force; well under MAX_PLUNGER_FORCE_N; a cap that's missing, not
    above 0, or over MAX_PLUNGER_FORCE_N is refused). at ZEROING_PLUNGER_TRAVEL_LIMIT_M ->
    ERROR_ZEROING_FAILURE, plunger held; 1 mm short -> keeps descending.
    chest contact -> ZEROING_FINISHED, plunger held, steppers untouched.
  - each stage times out on its own timeout from its own start; just inside
    it carries on. a timeout or sensor/kneel failure stops that stage's
    motion: steppers halted in CARRIAGE, plunger held in DESCENT.
  - limits come from the ball screw and compression constants: travel limit
    leaves a full compression stroke (plus coast margin) in the ball screw,
    descent timeout 1.5x the longest descent at the descent speed; both
    recomputed for varied ball screw travels. a ball screw too short to descend at
    all, or a descent shorter than the carriage standoff -> ValueError at import.
  - end to end through the real moteus thread, with and without steppers:
    ready, descend, q current spike -> ZEROING_FINISHED, plunger held,
    zero_position() takes the contact position. init_zeroing() again clears
    the last contact and restarts from the first stage.
- MoteusThread.get_states_since(): every reply after the given time, oldest
  first, only the last STATE_HISTORY_LENGTH kept.
- stepper.update(): pigpio rejects a waveform, or any one pigpio call (read
  playing wave, delete wave, DIR write, add pulses, create wave, send wave)
  raises -> ERROR_MOTOR_FAILURE.
- computeCompressionSetpoint(): the extreme of the current stroke, the bottom
  for the first STROKE_SEC of each cycle and the top for the second, repeating.
  init_compressions() (every COMPRESSION entry, including a resume) restarts
  it at the start of a down stroke, wherever the previous run was.
- speed and acceleration caps: each stroke takes exactly STROKE_SEC. a
  COMPRESSIONS target without both caps -> ERROR_MOTOR_FAILURE.
- computeCompressionSetpoint_streamed_deprecated(): thirds trapezoid down and
  up, continuous, velocity matches the position's rate of change.
- compressions()/pause_compressions(): healthy / sensor failure / motor
  failure -> NORMAL_OPERATION / ERROR_SENSOR_FAILURE / ERROR_MOTOR_FAILURE.
  IMU kneel failure (tipped past the limit, KNEEL_CHECK_ENABLED on) -> passed through unchanged, not
  ERROR_SENSOR_FAILURE.
  ERROR_IMU_SHOVE from read_sensors() -> passed through unchanged by
  compressions(), the deprecated streamed one and pause_compressions(), and by
  zeroing() in each stage, which stops that stage's motion.
  pigpio failure in the stepper update -> ERROR_MOTOR_FAILURE.
- abort_compressions(): no sensing init needed -> NORMAL_OPERATION.
- stepper.set_target(): out of travel, NaN, non-positive velocity, or wrong
  type -> ERROR_MOTOR_FAILURE, previous setpoint kept, never raises.
- retract_carriage(): pigpio failure -> ERROR_MOTOR_FAILURE, never raises.

### Main-state tests
- ERROR_STATE_MAP: each recoverable error -> ABORT, except IMU kneel and
  shove -> KNEEL_FAILURE. FATAL_ERRORS = {EXIT_UNKNOWN, ERROR_PYGAME_INIT_FAILURE,
  ERROR_PI_DAEMON_FAILURE, ERROR_UNKNOWN_IMAGE}, disjoint from
  ERROR_STATE_MAP.
- Fatal fast exit: HMI init failure / unknown image / pigpio daemon failure
  in STARTUP -> motor aborted (each of the three verifies abort_compressions()
  was called), SystemExit(1). the IMU log is closed after the motor abort.
- IMU log path: init_sensors() gets Logs/imu_<RUN_TIMESTAMP>.csv, next to and
  with the same timestamp as the run's heartBridge_<RUN_TIMESTAMP>.log.
- State chain, Next held: STARTUP -> UNFOLD_CUT_CLOTHES -> ALIGNMENT ->
  ZEROING_PREP -> ZEROING. zeroing finished -> COMPRESSION_PREP, else stays.
  zeroing finished but sensing.zero_position() fails -> ABORT, not
  COMPRESSION_PREP. audio finished -> COMPRESSION, else stays.
- Pause button (not Next) -> COMPRESSION to PAUSE. Next -> PAUSE to
  COMPRESSION_PREP. Next -> KNEEL_FAILURE to ALIGNMENT.
- Error routing: battery failure in STARTUP; zeroing or sensor failure in
  ZEROING; sensor failure in COMPRESSION/PAUSE -> ABORT. clear_screen()
  failure in WAIT -> ABORT. IMU kneel in ZEROING/COMPRESSION/PAUSE ->
  KNEEL_FAILURE. a shove in ZEROING/COMPRESSION -> KNEEL_FAILURE, not ABORT.
- PAUSE: pause_compressions() once in setup, abort_compressions() never
  (plunger holds at the zeroed position, not the top of the ball screw).
- COMPRESSION: every entry, including a resume from PAUSE, calls
  init_compressions() (waveform restarts at the top of the stroke).
- WAIT: clear_screen() on every entry, at power-up and after a reset.
- KNEEL_FAILURE setup: repeated IMU kneel or shove from pause_compressions()
  -> screen still shown, no loop, Next -> ALIGNMENT. any other error -> ABORT.
- KNEEL_FAILURE loop: no Next press -> stays put, no ALIGNMENT transition,
  pause_compressions() not called again (only user acknowledgement is
  needed, no ongoing sensor/actuation monitoring).
- pump_events() called once per main loop tick, in every state. a
  WARNING_PYGAME_PUMP_FAILURE from it doesn't disrupt state routing.
- ABORT is terminal: once entered, stays entered exactly once even as the
  loop keeps ticking. retract_carriage() failing in ABORT's loop -> setup
  still runs only once, retract keeps being retried every tick.