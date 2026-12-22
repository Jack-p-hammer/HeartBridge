# HeartBridge beta device: STM32 firmware

The firmware for the MCU board's STM32G431VBT6. It runs the device's state machine, drives the moteus motor controller over CAN-FD, commands the two smart screens over RS485, and watches the IMUs, buttons, and battery.

It's a port of the Raspberry Pi prototype's Python code (`Raspberry Pi code/src`), so comments in the source sometimes refer to "the Pi".

Related documents:

- [Beta Device Code overview](../README.md): how the two firmware projects fit together, and the state machine
- [PINOUT.md](PINOUT.md): every pin
- [SCREEN_PROTOCOL.md](../SCREEN_PROTOCOL.md): the messages between the MCU and the screens
- [Main board](../../hardware/pcb/main-board/README.md) and [MCU board](../../hardware/pcb/mcu-board/README.md): the hardware it runs on
- [Real-hardware tests](tests/README_TESTING.md) and [unit tests](tests/native/README.md)

> **The firmware is set up for the bench, not for serious testing.** The IMUs are off, and several constants are placeholders. See [Before real use](#before-real-use).

## Build, flash, console

It's a PlatformIO project (Arduino framework, stm32duino core). Run these from the folder this README is in:

```
pio run                       # build
pio run -t upload             # flash over an ST-LINK on the MCU board's DEBUG1 connector
pio device monitor            # console, over the ST-LINK's virtual COM port at 115200
pio test -e native            # unit tests on this computer, on fake hardware
python tests/host/run_bench.py --tier 0   # real-hardware tests, over the ST-LINK
```

- **Power:** the MCU board must be seated on a powered main board. Neither the ST-LINK nor USB-C powers it.
- **Console:** the MCU has no SD card, so its only record is what it prints. To turn every print off, set `-D DEBUG_PRINT=0` in `platformio.ini`.
- **USB-C console:** to print over the MCU board's USB-C port instead of the ST-LINK, build and flash `-e mcu_usb_console`

Each PlatformIO environment is explained where it's defined, in `platformio.ini`.

## Code structure

```mermaid
flowchart TD
    main["main.cpp<br/>state machine"] --> actuation["actuation<br/>zeroing, compressions, retraction"]
    main --> sensing["sensing<br/>IMUs, chest contact, battery check"]
    main --> hmi["HMI<br/>images, audio, buttons, lasers"]
    actuation --> motor["motor<br/>moteus over CAN-FD"]
    actuation --> sensing
    sensing --> motor
    sensing --> pmm["pmm<br/>power module and battery"]
    hmi --> screens["screens<br/>RS485 link"]
    main -. "per-tick services and init only" .-> motor
    main -.-> pmm
```

| File | What it does |
|---|---|
| `src/main.cpp` | The state machine and the main loop |
| `src/actuation.*` | What the end effector does: zeroing, compressions, pause, abort, retraction |
| `src/sensing.*` | IMU tilt and shove checks, chest contact detection, battery check, and the I2C3 bus. Any other sensors added (hinge limit switches, etc.) will be handled here as well. |
| `src/HMI.*` | The screens' images and prompts, the buttons and their LEDs, the lasers |
| `src/motor.*` | The moteus: sends commands at 100 Hz and collects the replies |
| `src/pmm.*` | The RRC PMM35 and its battery over SMBus: whether the device is on wall power, and the battery's charge, voltage, and current |
| `src/screens.*` | The RS485 link: a command queue with replies, retries, and errors |
| `src/Enums/` | `ErrorCode`, `CPRState`, and `ControlMode`, with names for the prints |
| `src/pins.h` | Every pin |
| `src/debug_print.h` | `LOG_DEBUG()` to `LOG_CRITICAL()` |
| `src/system_clock.cpp` | 170 MHz from the 8 MHz crystal |
| `boards/`, `scripts/` | The board definition, and build scripts |
| `lib/bench/` | Shared by the real-hardware tests: console output, timing, crash reports |
| `tests/` | Unit tests (`native/`) and real-hardware tests (`real_hw/`, run by `host/`) |

Conventions:

- **No classes.** Each module is a namespace of free functions, with its state and helpers private to its `.cpp` file.
- **Every function that can fail returns an `ErrorCode`,** and every caller checks it.
- **Three tiers.** `main` calls `actuation`, `sensing`, and `HMI`, which call `motor`, `screens`, and `pmm`. `main` skips a tier only to service or start a component.
- **No threads or RTOS.** Drivers don't block. Each has an `update()` that the main loop calls often.

## Main loop

The state machine ticks every 50 ms (20 Hz). Between ticks, the loop keeps calling the drivers' `update()` functions, about every 100 us, so the moteus gets a command every 10 ms whatever the state is doing.

Each tick:

1. If the last tick ended in an error, switch to the state that error leads to.
2. Check that the motor, the screens, and the PMM and battery are still answering.
3. On a state change, turn both buttons off.
4. Run the state's function. On the first error it stops, and the error goes to step 1.

**Nothing in the loop may block for 100 ms.** The moteus stops the motor if it hears nothing for that long, and the motion then starts again from rest.

## Errors

- **Routing:** `ERROR_STATE_MAP` in `main.cpp` gives each error the state it leads to. A kneel failure goes to `KNEEL_FAILURE` and everything else to `ABORT`. An error missing from the map also aborts, so none can be lost.
- **Errors are passed up unchanged.** A module returns a lower module's error as it is, so the abort screen can name the actual cause.
- **Fatal errors** leave the loop: `ERROR_UNKNOWN_IMAGE` (a screen's SD card is missing an image) and `EXIT_UNKNOWN`. The MCU stops the state machine but keeps commanding the retract, with the red LED on.
- **The abort screen** shows the error's name and the state it happened in. What each name means is in `src/Enums/error_codes.h`.

## How each part works, and why

### Motor and plunger

- **One axis.** The plunger rides one long ball screw driven directly by the moteus's motor. It's assumed to be at the top of its travel at power-up. Positive distance is down, into the chest.
- **Units:** `actuation` works in meters. `motor.cpp` converts to the moteus's units (revolutions).
- **Limits:** plunger force is capped at 500 N, and at 50 N while searching for the chest. A target beyond either end of the ball screw is refused.
- **CAN-FD:** frames go out at 1 Mbps without bit rate switching. The 5 Mbps data phase is still set up, so replies that use it can be read.

### Zeroing

The plunger descends at 2 cm/s until the motor current rises, which means it's found something.

- **Current averaging:** In air, the current ripples by about 0.7 A, 14 times per motor revolution (measured by `test_27_air_descent`), so a single reading can't be compared with a threshold. The firmware takes a baseline over one whole revolution, then compares averages over two ripple cycles with it.
- **Contact** is three averages in a row more than 0.8 A above the baseline.
- **It fails** if the plunger reaches its travel limit (`ERROR_ZEROING_NO_CONTACT`) or takes too long (`ERROR_ZEROING_TIMEOUT`). The limit is the ball screw's travel minus compression travel, so there's always room for a full compression into the chest.

### Compressions

110 per minute, with 5.08 cm (2 in) of plunger travel. The American Heart Association recommends 100 to 120 per minute and a chest depth of 5 to 6 cm.

- **The travel isn't the chest depth.** Padding and flex take up some of it, so the chest moves less. How much less this currently is hasn't been measured. Future design iterations will reduce the need to account for this.
- **Waveform:** the firmware sends only the end point of each stroke, with speed and acceleration limits that make the plunger speed up, cruise, and slow down for a third of the stroke each. In the future, more should be done to ensure this is the best waveform to use.
- **Pause** returns the plunger to where it found the chest. Abort, reset, and kneel failure retract it to the startup position.

### Tilt and shove checks

Rescuers kneel on the frame to hold it in place. If the frame moves under them, compressions could land in the wrong place. Two checks run on each of the two IMUs, and any one failing is a kneel failure:

- **Tilt:** the frame has tilted more than 5 degrees since it was placed on the patient.
- **Shove:** the frame is pushed along the floor at more than 2 m/s². The pull of gravity and the shaking from compressions are averaged out first.

The IMUs level themselves to gravity at power-up, so **the device must stand vertical and still as it powers up**, or startup fails. The checks run during zeroing and compressions, and once on entering PAUSE. In the future, they will run continuously in every state downstream of ALIGNMENT.

### Screens and audio

- **Screen commands report back later.** A command is queued and its function returns at once. `HMI::check_screens()` reports any failure on a later tick.
- **Buttons wait for the prompt.** A state turns its button on only after its audio prompt has played once. The exceptions are Pause during compressions, which must work immediately, and Next in WAIT, which has no prompt.
- **Prompt lengths come from the screens,** which reply with each file's length, so changing an audio file needs no firmware change.

### Power module and battery

- **WAIT ends when the device leaves the wall.** It hangs in its wall storage like a fire extinguisher, and taking it out is the start signal. This will require a charging connection that disconnects cleanly, likely magnetic. The PMM's "on wall power" reading is debounced first.
- **If the PMM or battery stops answering, the device aborts,** because they keep it powered.
- **The battery's voltage is checked once, at startup:** below 25.2 V (3.6 V per cell) the device aborts. A battery that runs low later isn't detected. This will change in the future.
- **Two PMM settings are written at startup:** the input current limit (4080 mA; 80% of a 24 V, 5 A wall brick) and a charging current cap. They're kept in the PMM's flash, so they're written only if existing flash differs.

### I2C3

The IMUs, PMM, and battery share this bus. Its settings are unusual, for these reasons:

| Setting | Value | Why |
|---|---|---|
| Speed | 50 kHz | The bus's pull-ups are too weak for 100 kHz. The stm32duino library can't be asked for less than 100 kHz, so `platformio.ini` sets the timing register directly (`I2C_TIMING_SM`) |
| Wait per call | 30 ms, not 100 ms | A stuck bus blocks the main loop, and at 100 ms the moteus would stop. 30 ms is still longer than an SMBus device may hold the clock (25 ms) |
| Startup order | PMM before IMUs | The PMM checks the battery's identity after power-up and needs a quiet bus while it does |

With the IMUs on, a stuck bus can still block for longer, because reading them takes many calls. For the next iteration of the main board, the PMM will have its own SMBus port, and these issues can be avoided.

## Before real use

**Safety features that are switched off for the bench:**

| Setting | Where | Now | Needed |
|---|---|---|---|
| `SKIP_IMUS` | `platformio.ini` | `1`: both IMUs off, so no tilt or shove checks | `0`. It's off because the IMUs' traffic disturbs the PMM's on I2C3, and because U6 has stopped answering |
| `KNEEL_FAILURE_ENFORCED` | `sensing.cpp` | `false`: a kneel failure is only printed | `true` |

**Placeholders and values to calibrate:**

| Value | Where | What it needs |
|---|---|---|
| `COMPRESSION_DEPTH_CM` | `actuation.cpp` | A check on a manikin that the chest moves 5 to 6 cm at this compression depth |
| `CONTACT_THRESHOLD_A` (0.8 A) | `sensing.h` | A test that contact at the 50 N cap will result in a large enough spike |
| Tilt and shove limits | `sensing.cpp` | Refinement tests |
| `LEVELING_*` limits | `sensing.cpp` | Tuning on the wall mount |
| `MOTOR_WATCHDOG_MS` (100 ms) | `motor.h` | A check against the moteus's own configuration. It's assumed to be the default |

**Not built yet:**

- **Hinge switches:** `sensing::check_hinges()` always passes, because the switches aren't fitted.
- **Kneel failure while paused:** the checks run only once, on entering PAUSE.
- **Battery monitoring during use:** see [Power module and battery](#power-module-and-battery).

**Not confirmed on hardware:**

- CAN-FD replies that use bit rate switching.
- The tests marked as failed or not run in [tests/README_TESTING.md](tests/README_TESTING.md).

Most of these have a `TODO` or `PLACEHOLDER` comment in the source, next to a fuller explanation. To list them, run `git grep --no-index -n "TODO\|PLACEHOLDER" src`.

## Differences from the Pi code

For anyone comparing the two:

- **No steppers.** One ball screw does the zeroing and the compressions. `retract_plunger()` replaces `retract_carriage()`.
- **Two IMUs** (LSM6DSV16X) instead of one BNO085.
- **WAIT ends on leaving the wall supply** instead of both buttons being pressed together. Pressing both now only resets the device, from PAUSE. In WAIT, Next shows or hides the battery voltage.
- **The PMM and battery are new.** The battery check reads the battery's own voltage through the PMM, not the moteus's supply voltage.
- **Screen errors arrive on a later tick,** because the screens are separate devices.
- **Fatal errors halt** the MCU instead of ending the program.
- **Console prints replace log files.**
- **Dropped:** the IMU log, streamed compressions and the old waveform, `COMPRESSION_PREP`, the time-of-flight and force sensors, and `reset_motor()` and `set_raw_target()`, which only the demo used.
