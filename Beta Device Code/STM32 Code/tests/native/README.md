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
| 1 | `t1_modules/` | One `src/` module on the real tier 0 modules, over the fake hardware | `test_04_sensing` (on motor), `test_05_actuation` (on sensing and motor), `test_06_hmi` (on screens) |
| 2 | `t2_state_machine/` | `main.cpp`, with the modules faked whole | `test_07_main` |

## How they work

Each suite is one `test_main.cpp` that `#include`s the `src/` files it tests. That makes the modules' file-local state reachable, so a test can set it up and check it the way the Pi's tests reach into module globals.

| Folder | What's in it |
|---|---|
| `fakes/` | Header-only stand-ins for the hardware libraries: `Arduino.h` (a fake millisecond clock, pins, PWM, the console), the USART2 registers the screens use, the clock controller (`fake_rcc.h`: the clock setup's HAL calls, the clock tree's frequencies worked out from them, and the STM32G431's limits in `fake::clock_problems()`), the moteus over FDCAN (`MoteusStm32Fdcan.h`), `Wire.h` (the PMM's SMBus) and the LSM6DSV16X IMUs. All of their state is in `namespace fake`. |
| `support/native_test.h` | Unity, the fakes, `reset_fakes()`, `count_logs()` and `TEST_ASSERT_ERROR()` (prints the `ErrorCode` names). |
| `support/with_<module>.h` | The real module on the fakes, with a `reset_<module>()` that puts its state back to power-up, and helpers to run it for some fake milliseconds. They build on each other (`with_actuation.h` includes `with_sensing.h`, which includes `with_motor.h`). |
| `support/with_main.h` | The real `main.cpp` on whole-module fakes, like the Pi's `install_fake_main_modules()`. The test defines the actuation, HMI, sensing and motor functions itself; each records its call and returns what its `std::function` in `fake::modules` says. |

Some notes:

- **Time** is `fake::now_ms`. Nothing waits for real. Functions that busy-wait (screens' init) set `fake::ms_per_millis_call` so each `millis()` call moves the clock on.
- **The motor** is a fake moteus that replies to each command with the position, velocity and current the test sets. `with_actuation.h`'s `run_plant_ms()` makes it a simple plant: a position target is reached straight away, a velocity moves the plunger, and the current goes up once the plunger is past the chest.
- **A refused motor command.** Zeroing, abort and retract can't make `motor::set_target()` fail with real inputs. `with_actuation.h` routes actuation's calls through `motor::forced_set_target_error`, the native version of the Pi tests' monkeypatch.
- **main.cpp's loop never returns.** The fake `motor::update()` is called on every pass and is the clock: 1 ms per pass. `run_main_ms()` stops the loop by throwing once its time is up. Every `run_main_ms()` call starts the state machine again from INIT_STARTUP, so a test steers one run with fakes that change over time or with their call count. The states come from the console's `State: X` lines.
- **constexpr settings.** Settings that are `constexpr` can't be switched per test (`KNEEL_FAILURE_ENFORCED`, `pmm::WRITE_CONFIG`). The tests cover the value that's built in, and reach the other path through the module's internals where there is one.

## When you change the firmware

- Add or update the tests for any logic you change here, like the Pi's suite.
- A new suite goes in the lowest tier whose modules it needs, as `test_<NN>_<what>/` with the next free number. Its `test_main.cpp` starts with `// test_<NN>_<what>`, then `// Tier <N> (...): ` and what it tests, like the real-hardware tests.
- A new hardware call needs its fake in `fakes/`, and reset in `reset_fakes()`.
- New module state needs resetting in its `reset_<module>()`. Otherwise it leaks from one test into the next.

## Current test inventory

299 tests. Format: `case -> result`. In suite order. Where a suite matches a Pi test file, it says which.

### t0_drivers/test_00_system_clock (15), new: the clock setup (`system_clock.cpp`)
- Clock tree: SYSCLK 170 MHz from the PLL on the 8 MHz crystal, the buses at SYSCLK, SystemCoreClock updated. PLL input, VCO and outputs within their limits. Nothing breaks the STM32G431's limits. Boost mode set before the switch to 170 MHz, four flash wait states.
- What the rest of the firmware assumes: millis() ticks exactly every millisecond. FDCAN from PCLK1 gives motor.cpp's timing exactly 1 Mbps and 5 Mbps. The console (USART1) and the screens' bus (USART2) within 1% of 115200 baud.
- USB from HSI48, trimmed by the CRS from the host's start-of-frame packets (CRS clock on first, reload and error limit the HAL defaults). HSI48 starts at the middle of its trim (64).
- Failures: a crystal that doesn't start, or any failing HAL step -> Error_Handler(), with nothing after it run.

### t0_drivers/test_01_motor (35), from `test_moteus_thread.py`
- Timing constants: command period, watchdog and lost-reply gaps fit together. Torque limit = the ideal ball screw conversion of the plunger force limit. Retracting is faster than the zeroing descent.
- init: FDCAN starts at the bit timing -> NORMAL_OPERATION. FDCAN fails to start -> ERROR_INIT_FAILURE. Startup stop sent and its reply waited for. No reply -> carries on.
- update() before init -> nothing sent.
- set_target(): passed straight through and resent every cycle. Command contents per mode. No mode commands more than the plunger force limit. Position outside the ball screw travel, invalid mode, DESCENT without a positive speed or with a force cap out of range, COMPRESSIONS without both caps -> rejected, not raised. Gear ratio sign sets the direction.
- Position-timeout mode -> cleared with a stop. Stuck in position-timeout -> ERROR_MOTOR_FAILURE.
- Stop sequence: retries then carries on, stops retrying once one succeeds. request_stop_sequence() resets the target then stops next cycle. A request during a reset stop gets its own stop (the bug fix in `motor.cpp`).
- Replies: state is stale until the first reply, then mirrors replies. Other controllers' frames skipped. A lost reply is tolerated. Lost replies past the tolerance, a fault, or replying but not following past the tolerance -> ERROR_MOTOR_FAILURE. A fault is reported straight away. The status check doesn't log. get_last_error() logs the reason.
- get_states_since(): empty when nothing is newer, newer replies oldest first, only the last STATE_HISTORY_LENGTH kept, works across millis() wrapping.

### t0_drivers/test_02_screens (24), new: the RS485 link to the smart screens ([SCREEN_PROTOCOL.md](../../../SCREEN_PROTOCOL.md))
- Framing: checksums and framing match the protocol's examples.
- Queue: send to all reaches both screens in order, one command at a time, each waiting for its reply. A full queue refuses the command whole. The queue works as it wraps. A long body is cut to fit.
- Sequence numbers: each new command gets the next one, a retry keeps it, wraps after 255.
- Unanswered -> retried, then ERROR_SCREEN_FAILURE. A reply to a retry succeeds. Replies for other commands, or with nothing in flight -> ignored. `\r` ignored, a reply can arrive in pieces, an overlong line is dropped whole.
- ERR replies: IMG NOFILE -> ERROR_UNKNOWN_IMAGE, others -> ERROR_SCREEN_FAILURE. The first error is kept until read, then cleared.
- AUD replies carry the prompt length and start time. A failed AUD never counts as replied.
- init(): USART2 with hardware DE. Each screen pinged once when both answer. Waits for a slow-booting screen, alternating pings between screens that haven't answered. A screen that never answers -> ERROR_INIT_FAILURE.

### t0_drivers/test_03_pmm (48), new: the PMM35 battery module over SMBus
The fake PMM35 (`support/with_pmm.h`'s `pmm35`) comes from the Spec and the boards, not from pmm.cpp: factory defaults (InputCurrentLimit 8000 mA, CustomChargingCurrent off), the full ChargerStatus() word (Level 3, polling, Power Fail when unplugged), on J11's real bus (the IMUs' I2C3), and only the codes the STM32 core's Wire returns (3 for any NACK, 4 for a timeout or lost arbitration, reads whole or nothing).
- Board: J11 is wired to I2C3 (PC9/PC8) and PMM_RST to PC11. The PMM's and battery's addresses don't clash with the IMUs' (0x6A, 0x6B).
- init(): update() before it -> nothing. Uses I2C3 as it is (not restarted or reclocked, no pins driven), reset left high-impedance. No SMBus traffic during the battery authentication wait after boot, or straight away when init is later. A second init starts over.
- Probe: retries every second until the PMM answers, warns once. Unexpected spec info -> carries on.
- Polling: charger status every other slot, the rest in turn, one transaction per slot. Values converted, charge capped at 100%, empty until read, kept until stale. A silent battery drops its values and keeps the wall flag.
- Wall flag: follows AC present after three reads in a row, a glitch doesn't change it, unknown when charger status stops. battery_present follows charger status. Only their own bits count (not Power Fail, Level 3 or polling).
- Power source: follows the wall and the battery current (-100 mA threshold). Unknown until the wall flag is known.
- Prints: error bits named when set and cleared, every bit has a name. Input voltage disagreeing with AC present twice in a row -> printed once, not compared without charger status. Failures printed when they start and stop, fewer than the print count not printed. A failed read -> failed transaction. A lost arbitration (the PMM and battery are bus masters too) -> just retried, nothing printed. Bus status and enum names.
- Settings: a match allows rounding down to its step only, constants in range. Already matching -> left. Off -> written, then verified a slot later. Doesn't take -> reported. Gives up after its attempts. From the factory defaults -> writes only those two settings, never the LED/alert pin, pull-ups, reset, low power, power path or address registers. WRITE_CONFIG false -> the flash is never written.
- Against the PMM35 Specification Rev D: pmm.cpp's addresses and command codes (Tables 5, 6, 7, 10), ChargerStatus() and Error() bits (Tables 9, 11), flash setting steps, the 20 ms flash wait and the 12 V wall threshold pinned to the Spec's numbers. Bytes on the wire match the Spec's examples: writing CustomChargingCurrent() 2000 mA -> `66 60 D0 07`, reading InputVoltage() -> `12 3E 13 3E 49` = 18.75 V. Every poll is a Read Word to the Spec's address bytes. A read without its repeated start -> nothing read (the fake bus answers only a proper Read Word).

### t1_modules/test_04_sensing (53), from `test_sensing.py`
- init_sensors(): both IMUs started on I2C3 within the PMM35's 10 to 100 kHz (J11 shares it), absolute zero captured. IMU missing, IMU configuration failure, first read failure, no motor reply -> ERROR_SENSOR_FAILURE. Doesn't need the frame still. IMU rate faster than the main loop tick and equal to the SFLP's.
- IMU device axes: bad axes fail the check, sensing's are valid, the real mount turns readings into device axes.
- read_imu(): acceleration and the latest quaternion. Any read failing -> failure.
- Tilt maths: up is the world's z in the IMU's axes, independent of heading and quaternion sign. Angle between vectors, NaN -> NaN.
- Tilt: baseline is the average of the first reads, angle in any direction, heading drift ignored, z-down world works, NaN quaternion -> NaN tilt, tilt_exceeded() thresholds. Measured from where the frame was placed, from the quaternion, not the accelerometer.
- read_sensors(): NORMAL_OPERATION within limits in every mode. Invalid mode -> rejected. IMU failure mid-operation -> ERROR_SENSOR_FAILURE. Tilt limit in every direction on either IMU -> ERROR_IMU_KNEEL_FAILURE, limits per control mode.
- Shove: none while the baseline is taken or when still. A shove reads the push then the stop, across the body along device z. A slow lean isn't a shove. A shove doesn't move the tilt. The average carries on across a wait. Limits both ways along both axes.
- reset_kneel_failure_checks() starts over. Each check change is logged once, and again after a reset. A tilt and a shove on one read log both.
- Chest contact: not before detection starts. Ignores settling, compares to the baseline average, needs spike samples in a row, uses every kept sample, only samples after detection starts. No baseline -> never. Stays reported until detection restarts. read_sensors() reports contact only while zeroing, also over a kneel failure.
- zero_position(): captures the position. No motor reply -> ERROR_SENSOR_FAILURE.
- battery_check(), check_hinges() (placeholder) -> NORMAL_OPERATION.

### t1_modules/test_05_actuation (40), from `test_actuation.py`
- init_motor(): starts the motor. Failure -> ERROR_INIT_FAILURE. check_motor(): any motor error -> ERROR_MOTOR_FAILURE.
- init_zeroing() starts the timeout, chest contact detection and the kneel checks over. init_compressions() returns its start time and restarts the waveform at the down stroke.
- Zeroing descent: from the top on the first tick, constant velocity with a force cap well under the plunger limit. Plunger travel limit -> ERROR_ZEROING_FAILURE and hold. Limits come from the ball screw and compression constants. Chest contact -> ZEROING_FINISHED and hold. End to end on the plant, the chest is found by the current spike. A restart clears earlier contact.
- Zeroing timeout: 1.5x the longest descent -> ERROR_ZEROING_FAILURE and hold.
- Zeroing failures: motor error or refused command -> ERROR_MOTOR_FAILURE. Sensor failure -> ERROR_SENSOR_FAILURE. Kneel failure passed through. Each stops the descent.
- Compressions: constants follow the AHA guidelines. The caps make each stroke take STROKE_SEC. The setpoint flips between stroke ends and carries on across millis() wrapping. Each tick sends the stroke extreme with its caps. Sensor, motor or refused command -> its failure. Kneel failure passed through.
- pause_compressions(): returns to the zeroed position. Sensor, motor or refused command -> its failure.
- abort_compressions(): needs no sensing init, reads no sensors, goes to the top. Refused command -> ERROR_MOTOR_FAILURE.
- retract_plunger(): home -> (NORMAL_OPERATION, true) without logging. Away -> retracts to the top, logs once each way. Refused command -> failure. End to end, the plunger gets home.

### t1_modules/test_06_hmi (35), from `test_HMI.py`
- init_HMI(): buttons, LEDs and lasers, then the screens. A screen that doesn't answer -> ERROR_INIT_FAILURE.
- enable/disable_next/pause_button(): write their LED pins.
- Buttons trip on release, not press. The first press after power-up isn't locked out. A release inside the lockout -> ignored. Lockout works across millis() wrapping. disable forgets a held button, enable doesn't.
- both_buttons_pressed(): released together -> only the first read trips. Trips on press, not release. Held -> doesn't retrip after the lockout. Held inside the lockout -> trips when it ends. Shares the lockout with the single buttons.
- Lasers: PWM on PB14 at 25 kHz with the duty, off when disabled, idempotent, constants in range.
- Screen commands: each image's file, every image and prompt is on the screens' SD card (`Smart Screen Code/src/`), clear, voltage, timer in whole seconds. set_audio() sends the prompt and repeat delay (NaN or negative -> 0), restarts even for the same prompt. stop_audio() -> finished.
- set_image_audio(): image then audio. Image failure -> audio not sent. Audio failure -> propagated. A full queue -> ERROR_SCREEN_FAILURE.
- check_screens(): a screen failure reported once.
- audio_finished(): elapsed time against the prompt length, waits for the slowest screen, never while a screen hasn't replied, straight away for a prompt shorter than the trailing silence, true before any prompt, a new prompt not finished until its own replies. The trailing silence is under every prompt waited on.

### t2_state_machine/test_07_main (49), from `test_main.py`
- ERROR_STATE_MAP routes each error to its state. FATAL_ERRORS holds the terminal codes.
- INIT_STARTUP: init_motor, init_HMI, init_sensors, battery_check in order, then WAIT. Each init failure -> ABORT.
- ABORT: retracts, shows ABORT, fault LED on, terminal. Retracts again every tick after a failure. Motor and screen checks skipped in INIT_STARTUP and ABORT. A fatal error in its setup, or an unknown image -> run_state_machine() returns it.
- setup(): a fatal error aborts the motor, then stops servicing it. A failed motor abort is reported.
- Motor or screen failure -> ABORT from any state.
- WAIT: clears the screen, waits for a dual press (Pause lit every tick), buttons wait for audio. Clear failure -> ABORT.
- Full flow: WAIT, STARTUP, UNFOLD_CUT_CLOTHES, ALIGNMENT, KNEELING, ZEROING, COMPRESSION, PAUSE. STARTUP waits for its audio. UNFOLD checks the hinges on Next (sensor failure -> ABORT), cycles the animation frames without restarting the audio. ALIGNMENT turns the lasers on at entry, off on Next. Buttons wait for audio before enabling. Every state change disables both buttons.
- ZEROING: stays while not finished. Finished -> zero_position() then COMPRESSION. Failures route by their error (kneel failure -> KNEEL_FAILURE).
- COMPRESSION: Pause -> PAUSE, Next alone doesn't, no audio lockout on Pause. The waveform restarts on every entry. Failures route by their error.
- PAUSE: holds at the zeroed position, Pause resumes after the audio, Next alone doesn't. Dual press -> RESET_DEVICE, which stays until the plunger is home, then WAIT. Failures route by their error.
- KNEEL_FAILURE: retracts the plunger to the top every tick (so the next zeroing starts there), Next -> ALIGNMENT only once it's home, stays without Next, no ongoing monitoring. A retract failure -> ABORT.
- CPR timer: holds while paused and resumes from the total, redraws only when the second changes, holds through a kneel failure and resumes, RESET_DEVICE zeroes it.
- Loop timing: waits out each 20 ms tick, no wait after a tick that overran. The status LED blinks while the loop runs. Motor and screens serviced on every pass.
