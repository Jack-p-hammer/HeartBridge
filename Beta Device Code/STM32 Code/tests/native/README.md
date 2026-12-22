# STM32 unit tests (native, on this computer)

These are the port of the Pi's pytest suite (`Raspberry Pi code/tests/`). They run the firmware's logic on this computer, against fake hardware, so they need no board. They are separate from the real-hardware tests in `tests/real_hw/` (see [../README_TESTING.md](../README_TESTING.md)), which run on the MCU board over the ST-LINK.

## How to run them

From `Beta Device Code/STM32 Code/`:

```bash
pio test -e native                                          # every suite
pio test -e native -f "native/t0_*/*"                       # every tier 0 suite
pio test -e native -f native/t0_drivers/test_01_motor       # one suite
```

They need a host GCC on the PATH. On Windows that's MinGW-w64 (WinLibs, UCRT), installed at `C:\mingw64` with `C:\mingw64\bin` on the user PATH. Open a new terminal after installing it, so the PATH change is picked up. `gcc --version` should answer.

If Windows reports `An Application Control policy has blocked this file`, Smart App Control is blocking the unsigned test programs. It's turned off on the development PC: Windows Security → App & browser control → Smart App Control.

## Tiers

The suites are named like the real-hardware tests: `native/t<N>_<tier name>/test_<NN>_<what>/`, numbered in the order they run. Each tier builds on the one before it, so when several fail, fix the lowest tier first.

| Tier | Folder | What's real | Suites |
|---|---|---|---|
| 0 | `t0_drivers/` | One `src/` module, straight on the fake hardware | `test_00_system_clock`, `test_01_motor`, `test_02_screens`, `test_03_pmm` |
| 1 | `t1_modules/` | One `src/` module on the real tier 0 modules, over the fake hardware | `test_04_sensing` (on motor), `test_05_actuation` (on sensing and motor), `test_06_hmi` (on screens), `test_08_sensing_imus_off` (sensing with the IMUs off, see `SKIP_IMUS`) |
| 2 | `t2_state_machine/` | `main.cpp`, with the modules faked whole | `test_07_main` |

## How they work

Each suite is one `test_main.cpp` that `#include`s the `src/` files it tests. That makes the modules' file-local state reachable, so a test can set it up and check it the way the Pi's tests reach into module globals.

| Folder | What's in it |
|---|---|
| `fakes/` | Header-only stand-ins for the hardware libraries: `Arduino.h` (a fake millisecond clock, pins, PWM, the console), the USART2 registers the screens use, the clock controller (`fake_rcc.h`: the clock setup's HAL calls, the clock tree's frequencies worked out from them, and the STM32G431's limits in `fake::clock_problems()`), the moteus over FDCAN (`MoteusStm32Fdcan.h`), `Wire.h` (the PMM's SMBus), and the LSM6DSV16X IMUs. All of their state is in `namespace fake`. |
| `support/native_test.h` | Unity, the fakes, `reset_fakes()`, `count_logs()`, and `TEST_ASSERT_ERROR()` (prints the `ErrorCode` names). |
| `support/with_<module>.h` | The real module on the fakes, with a `reset_<module>()` that puts its state back to power-up, and helpers to run it for some fake milliseconds. They build on each other (`with_actuation.h` includes `with_sensing.h`, which includes `with_motor.h`). |
| `support/measured_air_current.h` | The q current of a real descent in air (test_27_air_descent's trace of 2026-12-15, 10 ms apart), for checking chest contact detection against the motor's real ripple. |
| `support/with_main.h` | The real `main.cpp` on whole-module fakes, like the Pi's `install_fake_main_modules()`. The test defines the actuation, HMI, sensing, and motor functions itself; each records its call and returns what its `std::function` in `fake::modules` says. |

Some notes:

- **Time** is `fake::now_ms`. Nothing waits for real. Functions that busy-wait (screens' init) set `fake::ms_per_millis_call` so each `millis()` call moves the clock on.
- **The motor** is a fake moteus that replies to each command with the position, velocity, and current the test sets. `with_actuation.h`'s `run_plant_ms()` makes it a simple plant: a position target is reached straight away, a velocity moves the plunger, and the current goes up once the plunger is past the chest.
- **A refused motor command.** Zeroing, abort, and retract can't make `motor::set_target()` fail with real inputs. `with_actuation.h` routes actuation's calls through `motor::forced_set_target_error`, the native version of the Pi tests' monkeypatch.
- **main.cpp's loop never returns.** The fake `motor::update()` is called on every pass and is the clock: 1 ms per pass. `run_main_ms()` stops the loop by throwing once its time is up. Every `run_main_ms()` call starts the state machine again from INIT_STARTUP, so a test steers one run with fakes that change over time or with their call count. The states come from the console's `State: X` lines.
- **constexpr settings.** Settings that are `constexpr` can't be switched per test (`KNEEL_FAILURE_ENFORCED`, `pmm::WRITE_CONFIG`). The tests cover the value that's built in, and reach the other path through the module's internals where there is one.

## When you change the firmware

- Add or update the tests for any logic you change here, like the Pi's suite.
- A new suite goes in the lowest tier whose modules it needs, as `test_<NN>_<what>/` with the next free number. Its `test_main.cpp` starts with `// test_<NN>_<what>`, then `// Tier <N> (...): ` and what it tests, like the real-hardware tests.
- A new hardware call needs its fake in `fakes/`, and reset in `reset_fakes()`.
- New module state needs resetting in its `reset_<module>()`. Otherwise it leaks from one test into the next.

## Current test inventory

418 tests. Format: `case -> result`. In suite order. Where a suite matches a Pi test file, it says which.

### t0_drivers/test_00_system_clock (15), new: the clock setup (`system_clock.cpp`)
- Clock tree: SYSCLK 170 MHz from the PLL on the 8 MHz crystal, the buses at SYSCLK, SystemCoreClock updated. PLL input, VCO, and outputs within their limits. Nothing breaks the STM32G431's limits. Boost mode set before the switch to 170 MHz, four flash wait states.
- What the rest of the firmware assumes: millis() ticks exactly every millisecond. FDCAN from PCLK1 gives motor.cpp's timing exactly 1 Mbps and 5 Mbps. The console (USART1) and the screens' bus (USART2) within 1% of 115200 baud.
- USB from HSI48, trimmed by the CRS from the host's start-of-frame packets (CRS clock on first, reload and error limit the HAL defaults). HSI48 starts at the middle of its trim (64).
- Failures: a crystal that doesn't start, or any failing HAL step -> Error_Handler(), with nothing after it run.

### t0_drivers/test_01_motor (43), from `test_moteus_thread.py`
- Timing constants: command period, watchdog, and lost-reply gaps fit together. Torque limit = the ideal ball screw conversion of the plunger force limit. Retracting is faster than the zeroing descent.
- init: FDCAN starts at the bit timing -> NORMAL_OPERATION. FDCAN fails to start -> ERROR_CAN_INIT_FAILED, and nothing goes out on it afterwards. Startup stop sent and its reply waited for. No reply -> carries on.
- update() before init -> nothing sent. Each call reads no more than the RX FIFO's 3 frames, so a busy bus can't hold it up.
- set_target(): passed straight through and resent every cycle. Command contents per mode. No mode commands more than the plunger force limit. Position outside the ball screw travel, invalid mode, DESCENT without a positive speed or with a force cap out of range, COMPRESSIONS without both caps -> rejected, not raised. Gear ratio sign sets the direction.
- Position-timeout mode -> cleared with a stop. Stuck in position-timeout -> ERROR_MOTOR_NOT_ENABLED.
- Stop sequence: retries then carries on, stops retrying once one succeeds. request_stop_sequence() resets the target then stops next cycle. A request during a reset stop gets its own stop (the bug fix in `motor.cpp`).
- Replies: state is stale until the first reply, then mirrors replies. Other controllers' frames skipped. A lost reply is tolerated. No reply yet, or lost replies past the tolerance -> ERROR_MOTOR_NO_REPLY. Replying but not following past it -> ERROR_MOTOR_NOT_ENABLED. A fault is reported straight away, under-voltage, over-voltage, and over-temperature by name, the rest as ERROR_MOTOR_FAULT_OTHER. The main loop held up -> ERROR_LOOP_STALLED, only past the moteus's watchdog, only if it made the difference, and not if a reply came after it. The tolerance starts at the command loop's first command, not at init()'s stop reply, so main's blocking inits in between don't trip it. The status check doesn't log. get_last_error() logs the reason.
- get_states_since(): empty when nothing is newer, newer replies oldest first, only the last STATE_HISTORY_LENGTH kept, works across millis() wrapping.

### t0_drivers/test_02_screens (42), new: the RS485 link to the smart screens ([SCREEN_PROTOCOL.md](../../../SCREEN_PROTOCOL.md))
- Framing: checksums and framing match the protocol's examples. The checksum counts no more than a frame's 72 characters.
- Queue: send to all reaches both screens in order, one command at a time, each waiting for its reply. A full queue refuses the command whole. The queue works as it wraps. A long body is cut to fit. A command for no screen, or with no body -> not queued, INTERNAL_ERROR. update() reads no more than the UART's 256-character buffer a call.
- Sequence numbers: each new command gets the next one, a retry keeps it, wraps after 255.
- Unanswered -> retried, then that screen's no-reply error. A reply to a retry succeeds. Replies for other commands, or with nothing in flight -> ignored. `\r` ignored, a reply can arrive in pieces, an overlong line is dropped whole.
- ERR replies: IMG NOFILE -> ERROR_UNKNOWN_IMAGE, BADCMD -> ERROR_SCREEN_BAD_COMMAND, other audio failures -> ERROR_SCREEN_AUDIO_FAILED, the rest -> ERROR_SCREEN_DRAW_FAILED. The first error is kept until read, then cleared, except that a later ERROR_UNKNOWN_IMAGE (fatal) replaces another.
- AUD replies carry the prompt length and start time. A failed AUD never counts as replied, and nor does the reply for a screen index that isn't there.
- init(): USART2 with hardware DE. Each screen pinged once when both answer. Waits for a slow-booting screen, alternating pings between screens that haven't answered. A screen that never answers -> its no-reply error, even with millis() stuck (it stops after its most polls). A screen answering its ping with ERR -> that error, returned and not left latched, and not hidden by the ping timeouts before it.
- One screen alone (use_only(), for `run_bench.py --screen`): both in use by default, 1 or 2 picks one, 0 both, any other address -> INTERNAL_ERROR with the choice kept. count_in_use() follows each choice, 0 if none. No screen in use (can't happen, checked anyway) -> init() and send_to_all() refuse, nothing sent. init() pings only that screen (a warning names the other), waits for it while it boots, its no-reply error if it never answers. send_to_all() reaches only it, and a full queue holds one copy per command.

### t0_drivers/test_03_pmm (56), new: the PMM35 battery module over SMBus
The fake PMM35 (`support/with_pmm.h`'s `pmm35`) comes from the Spec and the boards, not from pmm.cpp: factory defaults (InputCurrentLimit 8000 mA, CustomChargingCurrent off), the full ChargerStatus() word (Level 3, polling, Power Fail when unplugged), on the PMM port's real bus (the IMUs' I2C3), and only the codes the STM32 core's Wire returns (3 for any NACK, 4 for a timeout or lost arbitration, reads whole or nothing).
- Board: the PMM port is wired to I2C3 (PC9/PC8) and PMM_RST to PC11. The PMM's and battery's addresses don't clash with the IMUs' (0x6A, 0x6B).
- init(): update() before it -> nothing. Uses I2C3 as it is (not restarted or reclocked, no pins driven), reset left high-impedance. Waits out the battery authentication after boot before its first transaction, or probes straight away when init is later. Polling starts a slot after. A second init starts over.
- init()'s reads: the PMM's ChargerSpecInfo(), then the battery's Voltage() (kept, for battery_check(), and stale on time like a polled one). Either not answering (NACK or a failed read) -> ERROR_PMM_NO_REPLY or ERROR_BATTERY_NO_REPLY after its attempts, a retry period apart, and nothing more on the bus. A lost arbitration or two, with either -> ridden out. Unexpected spec info -> carries on.
- Polling: charger status every other slot, the rest in turn, one transaction per slot. Values converted, charge capped at 100%, empty until read (the voltage read by init()), kept until stale. A silent battery drops its values and keeps the wall flag.
- Wall flag (wall_connected): follows AC present after three reads in a row, a glitch doesn't change it, empty when charger status stops. A long steady AC present stops counting, and a change still debounces after it. battery_present follows charger status. Only their own bits count (not Power Fail, Level 3, or polling).
- Error() bits named when set and cleared, every bit has a name. Bus status names.
- ERROR_PMM_NO_REPLY and ERROR_BATTERY_NO_REPLY: the failure limit of PMM transactions failed in a row (about 2 s of silence), or of battery transactions (about 3.3 s), counted apart -> latched (the first, so a dead bus is the PMM's) for get_last_error() until read, and again on every failure after; printed once, and once when it answers again. Fewer -> nothing. A failed read -> failed transaction. A lost arbitration (the PMM and battery are bus masters too) -> just retried, nothing printed. A second init clears it.
- Settings: a match allows rounding down to its step only, constants in range. Not ready() until they're checked. Already matching -> left. Off -> written, then verified a slot later. Doesn't take -> reported. Gives up after its attempts (and failing transactions count towards ERROR_PMM_NO_REPLY). From the factory defaults -> writes only those two settings, never the LED/alert pin, pull-ups, reset, low power, power path, or address registers. WRITE_CONFIG on -> init() writes them before polling starts, and a reboot with them already in flash writes nothing.
- Against the PMM35 Specification Rev D: pmm.cpp's addresses and command codes (Tables 5, 6, 7, 10), ChargerStatus() and Error() bits (Tables 9, 11), flash setting steps, and the 20 ms flash wait pinned to the Spec's numbers. Bytes on the wire match the Spec's examples: writing CustomChargingCurrent() 2000 mA -> `66 60 D0 07`, a Read Word of InputVoltage() -> `12 3E 13 3E 49` = 18.75 V. Every poll is a Read Word to the Spec's address bytes. A read without its repeated start -> nothing read (the fake bus answers only a proper Read Word).

### t1_modules/test_04_sensing (96), from `test_sensing.py`
- init_i2c3_bus(): I2C3 started within the PMM35's 10 to 100 kHz (the PMM port shares it), no IMU touched yet. Wire's wait per call on it (`platformio.ini`'s `[i2c3]`, I2C_TIMEOUT_TICK, which this env shares) is under Wire's 100 ms default, longer than an SMBus slave may stretch one message (25 ms) plus the longest call, and short enough that a transaction's two calls and a command period fit inside the moteus's 100 ms watchdog. init_sensors(): both IMUs started, the bus not restarted or reclocked, absolute zero captured. IMU missing -> its no-reply error. IMU configuration or first read failure -> ERROR_IMU_SETUP_FAILED. Setup stops at an IMU's first failed startup or configuration call, says which, and makes no more calls to it. An IMU index that isn't there -> refused by every IMU function. No motor reply -> ERROR_MOTOR_NO_REPLY. IMU rates faster than the main loop tick: accelerometer and gyro at IMU_ODR_HZ, the game rotation vector at SFLP_ODR_HZ, one the SFLP runs at and no faster than the others.
- `test_08_sensing_imus_off` (12): built with the bench-only `SKIP_IMUS` (sensing.h), as `platformio.ini` can build the firmware. The IMUs are never started or read (init passes with both silent, lying flat or shaking, without waiting or leveling), init warns that they're off, no tilt or shove ever fails however they move, and I2C3 still starts for the PMM. The rotary encoder's absolute zero (and its failure without a motor reply), the control mode check, and chest contact work as with the IMUs on. Every other suite builds sensing without it, both IMUs on.
- IMU device axes: the nominal mount has device_y along the IMUs' -Y (the board vertical with KiCad's -Y up, the footprints turned 180 degrees), and the fake IMUs power up reading that. Bad axes fail the check.
- Startup leveling: device_y goes on the measured up for leans in any direction, the smallest turn keeps the nominal heading, readings go into device axes and back. More than LEVELING_MAX_TILT_DEG off vertical in any direction, lying flat, or upside down -> ERROR_IMU_NOT_VERTICAL with the nominal mount kept. An IMU moving (any axis spanning more than LEVELING_STILL_MPS2), or an average off gravity's length by more than it -> ERROR_IMU_MOVED. The IMUs disagreeing by more than LEVELING_IMU_AGREEMENT_DEG -> ERROR_IMU_DISAGREE. Just under each limit passes. The two IMUs' ups are averaged. Reads for LEVELING_SEC with a fresh sample each read. A read failing -> that IMU's no-reply error, axes kept. A shove on a leaning mount reads as on an upright one.
- read_imu(): acceleration and the latest quaternion. Any read failing -> failure. FIFO: a backlog up to IMU_FIFO_BACKLOG_SAMPLES (what comes in over SHOVE_MAX_GAP_SEC) is drained. A bigger one is emptied unread (bypass, then stream again) and the quaternion goes stale, so tilt waits for a fresh game rotation vector and the stale one isn't in the baseline. None within IMU_FIRST_READ_TIMEOUT_MS of emptying -> the IMU's no-reply error. A full FIFO (511) is emptied, a level past it or emptying failing -> failure.
- Tilt maths: up is the world's z in the IMU's axes, independent of heading and quaternion sign. Angle between vectors, NaN -> NaN.
- Tilt: baseline is the average of the first reads, angle in any direction, heading drift ignored, z-down world works, NaN quaternion -> NaN tilt, _tilt_exceeded() thresholds. Measured from where the frame was placed, from the quaternion, not the accelerometer.
- read_sensors(): NORMAL_OPERATION within limits in every mode. Invalid mode -> INTERNAL_ERROR. IMU failure mid-operation -> its no-reply error. Tilt limit in every direction on either IMU -> ERROR_IMU_KNEEL_FAILURE, limits per control mode.
- Shove: none while the baseline is taken or when still. A shove reads the push then the stop, across the body along device z. A slow lean isn't a shove. A shove doesn't move the tilt. The average carries on across a wait. Limits both ways along both axes. A corrupted shove window starts over from the latest read.
- reset_kneel_failure_checks() starts over. Each check change is logged once, and again after a reset. A tilt and a shove on one read log both.
- Chest contact: not before detection starts. Ignores settling. The baseline is the signed push current (push_current_a(), by the gear train's sign) averaged over one motor revolution, as a running sum, and starts over on a motor restart before it's taken. Checking for a restart without the replies does nothing. Contact is CONTACT_SPIKE_SAMPLES averages of CONTACT_AVERAGE_REPLIES replies (two cycles of the 14-per-revolution ripple) in a row over the baseline by CONTACT_THRESHOLD_A: a sustained rise trips it within one average and run, a short spike or braking (current against the push) never does, at the threshold isn't over it. find_contact() for any settings, NaN starts the average over, invalid arguments -> INTERNAL_ERROR. On the free-running current recorded by test_27_air_descent (`support/measured_air_current.h`), single replies trip at 0.5 A and the averages don't at 0.3, 0.5, or 0.8 A, and neither does the whole detection. Uses every kept sample, only samples after detection starts. No baseline -> never. Stays reported until detection restarts. read_sensors() reports contact only while zeroing, and not over a kneel failure (the failure wins).
- zero_position(): captures the position. No motor reply -> ERROR_MOTOR_NO_REPLY.
- battery_check(): the battery's voltage through the PMM (on the fake PMM35), not the moteus's. Threshold and above -> NORMAL_OPERATION, below -> ERROR_BATTERY_LOW. No reading (before pmm::init(), or the battery silent until it's stale) -> ERROR_BATTERY_NO_REPLY. get_battery_voltage(): the same reading in volts, following each new poll, and the same ERROR_BATTERY_NO_REPLY (with 0) without one. off_wall_power(): follows the PMM's wall flag (unknown and connected -> false, disconnected -> true), including from power-up on battery. check_hinges() (placeholder) -> NORMAL_OPERATION.

### t1_modules/test_05_actuation (42), from `test_actuation.py`
- init_motor(): starts the motor. Failure -> the motor's error. check_motor(): the motor's error, passed on as it is.
- init_zeroing() starts the timeout, chest contact detection, and the kneel checks over. init_compressions() returns its start time and restarts the waveform at the down stroke.
- Zeroing descent: from the top on the first tick, constant velocity with a force cap well under the plunger limit. Plunger travel limit -> ERROR_ZEROING_NO_CONTACT and hold. Limits come from the ball screw and compression constants. Chest contact -> ZEROING_FINISHED and hold. End to end on the plant, the chest is found by the current spike, also through the measured free-running ripple (stopping within 3 mm of the chest). A restart clears earlier contact.
- Zeroing timeout: 1.5x the longest descent -> ERROR_ZEROING_TIMEOUT and hold.
- Zeroing failures: motor error, refused command, sensor failure, or kneel failure -> passed through. Each stops the descent. A stop that fails -> its motor error, over why zeroing stopped.
- Compressions: 5.08 cm (2 in) of plunger travel (not chest depth, which only a manikin can check), at a rate within the AHA guidelines. The caps make each stroke take STROKE_SEC. The setpoint flips between stroke ends and carries on across millis() wrapping. Each tick sends the stroke extreme with its caps. Sensor, motor, or refused command -> its failure. Kneel failure passed through.
- pause_compressions(): returns to the zeroed position. Sensor, motor, or refused command -> its failure.
- abort_compressions(): needs no sensing init, reads no sensors, goes to the top. Refused command -> the motor's error.
- retract_plunger(): home -> (NORMAL_OPERATION, true) without logging. Away -> retracts to the top, logs once each way. Refused command -> failure. End to end, the plunger gets home.

### t1_modules/test_06_hmi (43), from `test_HMI.py`
- init_HMI(): buttons, LEDs, and lasers, then the screens. A screen that doesn't answer -> its no-reply error.
- enable/disable_next/pause_button(): write their LED pins.
- Buttons trip on release, not press. The first press after power-up isn't locked out. A release inside the lockout -> ignored. Lockout works across millis() wrapping. disable forgets a held button, enable doesn't.
- both_buttons_pressed(): released together -> only the first read trips. Trips on press, not release. Held -> doesn't retrip after the lockout. Held inside the lockout -> trips when it ends. Shares the lockout with the single buttons.
- Lasers: PWM on PB14 at 25 kHz with the duty, off when disabled, idempotent, constants in range. They come back on after every disable (the core's setPWM() regression).
- Screen commands: each image's file, every image and prompt is on the screens' SD card (`Smart Screen Code/src/`), clear, voltage, timer in whole seconds. An error code's name without its `ERROR_` and the state it happened in, every pair sent whole in a form the screens take. set_audio() sends the prompt and repeat delay (NaN or negative -> 0), restarts even for the same prompt. A delay past the screens' 10 minutes -> INTERNAL_ERROR. An image or prompt not in the lists -> INTERNAL_ERROR, nothing sent, and a refused prompt doesn't count as playing. A voltage of any size is sent whole, one that isn't a number -> INTERNAL_ERROR. stop_audio() -> finished.
- set_image_audio(): image then audio. Image failure -> audio not sent. Audio failure -> propagated. A full queue -> ERROR_SCREEN_QUEUE_FULL.
- check_screens(): a screen failure reported once.
- audio_finished(): elapsed time against the prompt length, waits for the slowest screen, never while a screen hasn't replied, straight away for a prompt shorter than the trailing silence, true before any prompt, a new prompt not finished until its own replies. With one screen (screens::use_only()), waits for that screen alone. The trailing silence is under every prompt waited on, measured from the screens' files (below -50 dBFS), and within 10 ms of the shortest (`kneelFailure.wav`, 100 ms).

### t2_state_machine/test_07_main (69), from `test_main.py`
- ERROR_STATE_MAP routes every error to ABORT, but a kneel failure to KNEEL_FAILURE. FATAL_ERRORS holds the terminal codes. An error with no route -> ABORT, not overwritten.
- INIT_STARTUP: init_motor, init_HMI, init_i2c3_bus, pmm::init (on sensing's I2C3, before the IMUs), init_sensors, battery_check in order, then WAIT. Each init failure -> ABORT.
- ABORT: retracts, shows ABORT, fault LED on, terminal. Draws the name of the error that caused it and the state it happened in over the image, kept when others follow; a failed draw is tried again. A kneel failure draws none. Retracts again every tick after a failure. Motor, screen, and PMM checks skipped in INIT_STARTUP and ABORT. A fatal error in its setup, or an unknown image -> run_state_machine() returns it.
- setup(): a fatal error aborts the motor, then stops servicing it. A failed motor abort is reported.
- Motor, screen, or PMM failure -> ABORT from any state.
- WAIT: clears the screen, read off_wall_power() every tick until it's off the wall, then STARTUP. Stays on the wall whatever the buttons do (Pause stays off). Neither leaving nor Next waits for audio. Next toggles the battery voltage: shown on the black screen, erased on the next press, the battery read only while it shows, redrawn only when the shown tenth changes. Coming off the wall wins over a Next on the same tick. Entering WAIT again starts with it hidden. Clear, off-wall, battery read, voltage draw or erase, or Next enable failure -> ABORT.
- Full flow: WAIT, STARTUP, UNFOLD_CUT_CLOTHES, ALIGNMENT, KNEELING, ZEROING, COMPRESSION, PAUSE. STARTUP waits for its audio. UNFOLD checks the hinges on Next (sensor failure -> ABORT), cycles the animation frames without restarting the audio. ALIGNMENT turns the lasers on at entry, off on Next. Buttons wait for audio before enabling (but Next in WAIT). Every state change disables both buttons.
- ZEROING: stays while not finished. Finished -> zero_position() then COMPRESSION. Failures route by their error (kneel failure -> KNEEL_FAILURE).
- COMPRESSION: Pause -> PAUSE, Next alone doesn't, no audio lockout on Pause. The waveform restarts on every entry. Failures route by their error.
- PAUSE: holds at the zeroed position. After the audio, Next resumes and Pause toggles the lasers (never resumes); the press that paused can't toggle them. Leaving PAUSE by any route (Next, dual press, error) turns the lasers off. Dual press -> RESET_DEVICE, which stays until the plunger is home, then WAIT. Failures, laser toggles included, route by their error.
- KNEEL_FAILURE: retracts the plunger to the top every tick (so the next zeroing starts there), Next -> ALIGNMENT only once it's home, stays without Next, no ongoing monitoring. A retract failure -> ABORT.
- CPR timer: holds while paused and resumes from the total, redraws only when the second changes, holds through a kneel failure and resumes, RESET_DEVICE zeroes it.
- Loop timing: waits out each 50 ms tick, no wait after a tick that overran. With millis() stuck, a tick still ends after its most services. The status LED blinks while the loop runs. Motor, screens, and PMM serviced on every pass.
