# HeartBridge beta device: STM32 firmware

This is the port of the Raspberry Pi code (`Raspberry Pi code/src`) to the main board's STM32G431VBT6. The MCU runs the state machine and the GPIO. It drives the moteus over CAN-FD and commands the two smart screens over RS485 (see [SCREEN_PROTOCOL.md](../SCREEN_PROTOCOL.md)).

## Build, flash, console

It's a PlatformIO project (Arduino framework, stm32duino core):

```
pio run                       # build
pio run -t upload             # flash over the ST-LINK on the MCU board's DEBUG1 connector
pio device monitor            # console, over the ST-LINK's virtual COM port at 115200
pio test -e native            # unit tests on this computer, on fake hardware, see tests/native/README.md
python tests/host/run_bench.py --tier 0   # real-hardware tests over the ST-LINK, see tests/README_TESTING.md
```

- **Console prints** replace the Pi's log files, since there's no SD card on the MCU. To turn every print off, set `-D DEBUG_PRINT=0` in `platformio.ini`.
- **USB-C console:** to print over the MCU board's USB-C port instead of the ST-LINK, build and flash `-e mcu_usb_console`.
- **Smart App Control:** where Windows blocks the toolchain's unsigned `objcopy.exe`, `scripts/use_elf_to_bin.py` builds the `.bin` in Python instead (`scripts/elf_to_bin.py`). The output is the same.

## Layout

The modules match the Pi's. Each is a namespace of free functions with file-local state, and every function that can fail returns an `ErrorCode`.

| File | Pi equivalent | What it does |
|---|---|---|
| `src/main.cpp` | `main.py` | The state machine, ticking at 20 Hz. Each pass of the loop also services the motor and screens. |
| `src/actuation.*` | `actuation.py` | Zeroing, compressions, pause, abort, retraction. |
| `src/sensing.*` | `sensing.py` | IMU tilt and shove checks (kneel failure), chest contact by motor current, battery check (the battery's voltage, through `pmm.*`), I2C3. |
| `src/motor.*` | `moteus_thread.py` | The moteus over FDCAN1. The command loop is `motor::update()`, since there are no threads. |
| `src/pmm.*` | | The RRC PMM35 battery module over SMBus: the "connected to wall" flag, and the battery's charge, voltage and current. |
| `src/HMI.*` | `HMI.py` | Screens' images and audio, buttons, lasers. |
| `src/screens.*` | (pygame) | The RS485 link to the screens: a command queue with replies, retries and errors. |
| `src/Enums/` | `Enums/` | `ErrorCode`, `CPRState`, `ControlMode`, with names for the prints. |
| `src/pins.h` | the `*_PIN` constants | Every pin, see [PINOUT.md](PINOUT.md). |
| `src/debug_print.h` | `logging` | `LOG_DEBUG()` ... `LOG_CRITICAL()`. |
| `src/system_clock.cpp` | | 170 MHz from the 8 MHz crystal, with FDCAN clocked from PCLK1. |
| `tests/native/` | `tests/` | Unit tests: the port of the Pi's pytest suite, run on this computer against fake hardware with `pio test -e native` (needs a host GCC). See [tests/native/README.md](tests/native/README.md). |
| `tests/real_hw/`, `tests/host/` | `PCB validation/` | Real-hardware tests, flashed and run over the ST-LINK by `tests/host/run_bench.py`, in tiers from the bare MCU board to the full system. See [tests/README_TESTING.md](tests/README_TESTING.md). |
| `lib/bench/` | | Shared by the tests: console lines for `run_bench.py`, timing, the board's ID, and HardFault and `Error_Handler()` reports instead of endless loops. |

## Differences from the Pi code

- **No steppers.** The plunger rides one long ball screw on the moteus. Zeroing is one moteus descent: the plunger starts at the top of the ball screw and descends until the motor current, averaged over its ripple, rises on chest contact (sensing.h's Chest Contact Detection), the travel limit (the ball screw's travel less one compression), or a timeout. `retract_plunger()` takes the place of `retract_carriage()`.
- **Two IMUs** (LSM6DSV16X, U5 and U6), where the Pi had one BNO085. Each IMU runs the tilt and shove checks, and any check failing on either IMU is a kneel failure. Tilt uses the chip's game rotation vector (SFLP). Both sit on the main board turned the same way, so they share one set of device axes, leveled to gravity at power-up: the device must stand vertical and still as it powers up, or INIT_STARTUP fails (see Startup Leveling in `sensing.cpp`). For the bench, `platformio.ini`'s `SKIP_IMUS=1` turns both IMUs off: no leveling and no tilt or shove check (so no kneel failure), and I2C3 carries only the PMM's SMBus.
- **The screens reply later.** A screen command is queued and the function returns. `HMI::check_screens()`, called every tick like `check_motor()`, reports a failed command on a later tick. A missing image (`ERROR_UNKNOWN_IMAGE`) is fatal, as on the Pi. Any other screen failure aborts.
- **The PMM35 and battery abort too.** In INIT_STARTUP, `sensing::init_i2c3_bus()` starts I2C3, then `pmm::init()` runs before the IMUs are started (its wait for the PMM's battery authentication keeps the whole bus quiet). It fails if the PMM or the battery doesn't answer. Afterwards `pmm::get_last_error()`, checked every tick with `check_motor()` and `check_screens()`, reports `ERROR_PMM_NO_REPLY` or `ERROR_BATTERY_NO_REPLY` once one stops answering. Both abort. The Pi had no PMM.
- **WAIT ends when the device comes off the wall supply**, not on a dual press. It hangs on the wall like a fire extinguisher, the PMM keeping the battery topped up. Once the PMM's debounced wall flag reads disconnected (`sensing::off_wall_power()`), it goes on to STARTUP, straight away if it's already off the wall (powered up on battery, or reset to WAIT in use). Leaving WAIT doesn't wait for audio: STARTUP's prompt cuts off whatever was playing. The dual press now only resets from PAUSE. Until then, Next shows or hides the battery voltage (`sensing::get_battery_voltage()`) on the black screen (`HMI::draw_voltage()`, the screens' `VLT`), redrawn only when the shown tenth of a volt changes. WAIT has no audio prompt, so Next works from the start, without waiting for whatever was last playing. Entering WAIT hides the voltage.
- **Code tiers:** `main.cpp` calls the middle tier (`actuation`, `sensing`, `HMI`), which calls the component libraries (`motor`, `screens`, `pmm`). Main calls a component library directly only for per-tick servicing and checks, and initialization (`motor::update()`, `pmm::init()`, `pmm::update()`, `pmm::get_last_error()`).
- **Battery check** (`sensing::battery_check()`): the battery's own Voltage() through the PMM (`sensing::get_battery_voltage()`), not the moteus's supply voltage. No recent reading -> `ERROR_BATTERY_NO_REPLY`.
- **The DEVICE ERROR screen names the error** that caused the abort and the state it happened in. The names and what each means are in `src/Enums/error_codes.h`.
- **Errors reach main as they are.** Modules pass a lower module's error on instead of collapsing it into their own code, and an error main has no route for aborts rather than being overwritten by the next tick's checks.
- **Audio timing** comes from the prompt length each screen replies with.
- **Fatal errors** halt rather than exit. The MCU keeps commanding the abort retract, with the red LED on. The green LED blinks while the loop runs.
- **Dropped:** the IMU log, the deprecated streamed compressions and old waveform, `COMPRESSION_PREP`, the ToF and force sensor, and `reset_motor()` / `set_raw_target()` (used only by the demo).

## Not done yet (TODOs in the code)

- **IMU heading** (`sensing.cpp`, `IMU_NOMINAL_DEVICE_AXES`): `init_sensors()` levels the IMUs' device axes to gravity at power-up, so up is measured. Which way the board faces about the vertical can't be measured from gravity: device_x and device_z are placeholders, assuming the IMUs' +X (KiCad's -X) points toward end A. The shove check splits along-body from across-body with them. The leveling limits (`LEVELING_*`) need tuning on the wall mount.
- **Kneel failure limits** are carried over from the BNO085. Check them with these IMUs.
- **IMUs off** (`platformio.ini`, `SKIP_IMUS=1`): set for the bench while the IMUs' traffic gets in the PMM's way on I2C3 and U6 doesn't answer. Set it to 0 before the device is used on anyone.
- **Ball screw constants** (`motor.h`) are still the Pi's placeholders. Set `BALL_SCREW_TRAVEL_M` for the long ball screw.
- **Chest contact threshold** (`sensing.h`, `CONTACT_THRESHOLD_A`, 0.8 A): set above the free-running current recorded by `test_27_air_descent`. Check that the current on contact, up to the zeroing force cap (`actuation.cpp`'s `ZEROING_DESCENT_MAX_FORCE_N`), gets above the baseline by more than it. The baseline window and the average follow the motor's revolution, so they follow `BALL_SCREW_LEAD_M` too.
- **Hinge limit switches:** `sensing::check_hinges()` is a placeholder that always passes. It's called when Next is pressed in UNFOLD_CUT_CLOTHES.
- **RRC PMM35** (SMBus on J11): `src/pmm.*` runs from `main.cpp`. It watches the PMM and battery (aborting if either stops answering) and gives `sensing::battery_check()` the battery's voltage. The threshold (`BATTERY_THRESHOLD_V`, 25.2 V) is the moteus check's 3.6 V a cell, for the RRC3570's 7 cells (full is 29.4 V): calibrate it against the battery. The wall flag starts the device (WAIT). The charge isn't used yet. J11 is wired to the IMUs' I2C3, so `pmm::init()` takes sensing.cpp's bus (`sensing::get_i2c3_bus()`). sensing.cpp runs I2C3 at 50 kHz, within the PMM35's 10 to 100 kHz (Spec 3.5) and slow enough for the pull-ups (the main board's 22k R16 and R22, with the PMM35's own 10k): the PMM35 and battery sit on the bus whenever J11 is plugged in. The core's Wire can't run below 100 kHz by itself, so `platformio.ini`'s `I2C_TIMING_SM` sets the timing. Wire blocks the main loop while the bus hangs, and past the moteus's 0.1 s watchdog the motor stops and starts over from rest (which once read as chest contact), so `platformio.ini`'s `[i2c3]` cuts each Wire call's wait from 100 ms to 30 ms (`I2C_TIMEOUT_TICK`, checked in `sensing.cpp`). With the IMUs on, a hang during `read_sensors()` still blocks for that long per IMU call, and the IMU library makes many.
- **CAN-FD:** frames go out without bit rate switching, at 1 Mbps. The data phase is set up for 5 Mbps, so replies with BRS are read too. This is untested on the hardware.
