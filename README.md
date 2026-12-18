# HeartBridge

Software, electronics, mechanical parts and simulation for HeartBridge, an automated CPR machine. The project started as MIT 2.009 Green Team's 2025 class project and has continued since.

The current work is the **beta device**: new boards and firmware that replace the Raspberry Pi prototype. The device hangs on the wall on its charger, starts when it's taken off, and walks the user through setup on two screens before a ball screw on a moteus motor delivers compressions.

## Repository layout

| Folder | Contents |
|---|---|
| [`Beta Device Code/`](Beta%20Device%20Code/) | The beta device's firmware, ported from the Pi code. Two PlatformIO projects: [`STM32 Code/`](Beta%20Device%20Code/STM32%20Code/README.md) for the main board's MCU, and [`Smart Screen Code/`](Beta%20Device%20Code/Smart%20Screen%20Code/README.md) for the two screens. The MCU commands the screens using the protocol in [`SCREEN_PROTOCOL.md`](Beta%20Device%20Code/SCREEN_PROTOCOL.md). |
| [`Raspberry Pi code/`](Raspberry%20Pi%20code/) | The earlier Python controller for the Raspberry Pi. It's frozen as the reference the beta firmware was ported from, and isn't in active development. See its [README](Raspberry%20Pi%20code/README.md). |
| `hardware/pcb/main-board/` | KiCad project for the main board, plus its fab outputs in `production/` |
| `hardware/pcb/mcu-board/` | KiCad project for the MCU board, which seats on the main board |
| `hardware/pcb/contactor-board/` | KiCad project for the contactor board |
| `hardware/pcb/single-pager-legacy/` | An earlier single-sheet version of the main board, kept for reference |
| `hardware/mechanical/` | 3D-print sources (`.step`, `.3mf`) for the current HeartBridge iteration |
| `simulation/` | Simulink model (`Heartbridge.slx`) and supporting MATLAB scripts. `legacy-m4/` holds the force sensor calibration from the class project. |
| [`CLAUDE.md`](CLAUDE.md) | The project's coding rules (safety-critical rules, structure, error handling, naming, testing) and confirmed hardware facts. They apply to everyone, not only Claude. |

## The beta device

```mermaid
flowchart LR
    batt["7S RRC battery"] --> pmm["RRC PMM35<br/>power module"]
    wall["Wall supply<br/>24 V 5 A"] --> pmm
    pmm -- "power" --> main
    subgraph main["Main board"]
        mcu["MCU board<br/>STM32G431VBT6"]
        imus["IMUs U5, U6<br/>LSM6DSV16X"]
        rs485["RS485 transceiver U7<br/>THVD1439"]
    end
    pmm -- "SMBus on I2C3 (50 kHz)" --- mcu
    imus -- "I2C3" --- mcu
    mcu -- "CAN-FD (FDCAN1)" --> moteus["moteus"] --> screw["Ball screw<br/>and plunger"]
    mcu -- "USART2" --> rs485
    rs485 -- "Y-split, J15 / J16" --> s1["Screen 1<br/>ESP32-P4, 7 inch"]
    rs485 --> s2["Screen 2<br/>ESP32-P4, 7 inch"]
    mcu --- hmi["Next and Pause buttons,<br/>lasers"]
```

- **The MCU board** carries the STM32G431VBT6 and seats on the main board through the 50-pin J2 connector. It runs the state machine, drives the moteus over CAN-FD, and commands the screens over RS485. The pins are in [`PINOUT.md`](Beta%20Device%20Code/STM32%20Code/PINOUT.md).
- **Actuation** is a single long ball screw on the moteus, with no steppers or gear trains. The plunger starts at the top of the ball screw and descends until it finds the chest (a rise in motor current), reaches the end of its travel, or times out. Positive distance is down, into the chest. Moteus quantities stay in the moteus's own units (revolutions).
- **Power** comes from a 7S RRC battery behind an RRC PMM35, which the MCU reads over SMBus on I2C3. I2C3 is shared with the IMUs. At startup the MCU writes two limits to the PMM's flash: the input current limit, set for a 24 V 5 A wall supply, and a charging current cap. It writes a setting only when it differs, so the flash doesn't wear.
- **Two IMUs** run the tilt and shove checks. A check failing on either IMU is a kneel failure. They level themselves to gravity at power-up, so the device must stand vertical and still while it powers up.
- **Two screens** (Waveshare ESP32-P4 7", 1024x600) share one RS485 bus. The MCU is the only bus master, and each screen replies to every command, so a failed draw or a missing file reaches the MCU as an error. Each screen keeps its images and audio prompts on its own microSD card. The device isn't symmetric: the buttons face one user, so the screen on that side gets different images under the same file names.
- **No logs:** the MCU has no SD card, so its record is console prints over the ST-LINK's virtual COM port, or over USB-C with the `mcu_usb_console` build.

### State machine

`STM32 Code/src/main.cpp` ticks at 20 Hz. Each state is mostly calls into the middle-tier modules:

```mermaid
stateDiagram-v2
    [*] --> INIT_STARTUP
    INIT_STARTUP --> WAIT
    WAIT --> STARTUP: off the wall supply
    STARTUP --> UNFOLD_CUT_CLOTHES
    UNFOLD_CUT_CLOTHES --> ALIGNMENT
    ALIGNMENT --> KNEELING
    KNEELING --> ZEROING
    ZEROING --> COMPRESSION
    COMPRESSION --> PAUSE: Pause
    PAUSE --> COMPRESSION: Next
    PAUSE --> RESET_DEVICE: Next and Pause together
    RESET_DEVICE --> WAIT: plunger home
    KNEEL_FAILURE --> ALIGNMENT: plunger home, then Next
    ABORT --> [*]: power cycle only
```

- Errors don't appear in the diagram. Every function returns an `ErrorCode`, and `main` routes each one through `ERROR_STATE_MAP`. A kneel failure goes to `KNEEL_FAILURE`, and every other error goes to `ABORT`, including one with no route. The aborts include:
  - the moteus, a screen, the PMM or the battery stops answering
  - a screen fails a command
  - a low battery
  - an IMU fault
  - zeroing finding no chest or timing out
- **ABORT** retracts the plunger and lights the red LED. The abort screen names the error and the state it happened in. Only a power cycle leaves ABORT.
- **Fatal errors** end the loop instead, as with a screen that's missing an image. The MCU then keeps commanding the abort retract, with the red LED on.
- **WAIT** ends when the PMM's debounced wall flag reads disconnected. Until then, Next shows or hides the battery voltage.

The differences from the Pi's state machine are listed in the [STM32 README](Beta%20Device%20Code/STM32%20Code/README.md#differences-from-the-pi-code).

### Code structure

Both firmware projects follow [`CLAUDE.md`](CLAUDE.md):

- **Three tiers:** `main` (the state machine) calls `actuation`, `sensing` and `HMI`. Those call the component libraries: `motor`, `pmm` and `screens`. `main` calls a component library directly only to service it each tick (`motor::update()`, `pmm::update()`) and to initialize it.
- **No OOP or threads:** each module is a namespace of free functions. Its file-local state lives in an anonymous namespace. Timing goes to the hardware, and each driver has a non-blocking `update()` called every main-loop tick.
- **Errors:** every function that can fail returns an `ErrorCode` (`src/Enums/error_codes.h`). Errors are passed up unchanged and are never overwritten or dropped.
- **Safety-critical rules** (adapted from *The Power of 10*):
  - every loop has a fixed upper bound
  - functions stay under about 60 lines
  - there are about two checks per function, and parameters used as indexes are range-checked
  - every return value is checked, or cast to `(void)` when ignored on purpose
  - no recursion and no function pointers
- **Warnings:** both projects build with `-Wall -Wextra -Wpedantic` on their own code and must build with no warnings. `STM32 Code/scripts/quiet_libraries.py` turns off the warnings from the Arduino core and the libraries, so the strict flags apply only to the project's own files.

## Getting started

- **Firmware tools:** both projects are PlatformIO projects. If `pio` isn't on PATH, run it as `~/.platformio/penv/Scripts/pio.exe`.
  - **Main board:** [`STM32 Code/README.md`](Beta%20Device%20Code/STM32%20Code/README.md) covers building, flashing over the ST-LINK, and the console.
  - **Screens:** [`Smart Screen Code/README.md`](Beta%20Device%20Code/Smart%20Screen%20Code/README.md) covers flashing each screen's address (`-e screen1`, `-e screen2`) and setting up the SD cards.
- **Windows:**
  - Where Smart App Control blocks unsigned toolchain programs, both projects have scripts that do those steps in Python.
  - ESP-IDF can't build from a path with spaces, so the screen project keeps its packages and build output in `C:/pio-esp`.
- **Unit tests** need no board. They run the firmware on this computer against fake hardware with `pio test -e native`, and need a host GCC (MinGW-w64 on Windows). See each project's `tests/native/README.md`.
- **Real-hardware tests:**
  - They run in tiers, from the bare MCU board or screen up to the whole system, through each project's `tests/host/run_bench.py`.
  - The script pauses before each test so only that test's hardware is plugged in.
  - See [`STM32 Code/tests/README_TESTING.md`](Beta%20Device%20Code/STM32%20Code/tests/README_TESTING.md) and [`Smart Screen Code/tests/README_TESTING.md`](Beta%20Device%20Code/Smart%20Screen%20Code/tests/README_TESTING.md).
- **Testing one screen from a PC:** `Smart Screen Code/scripts/screen_test.py` plays the MCU's part through a USB-RS485 adapter.
- **Pi controller (reference only):** [`Raspberry Pi code/README.md`](Raspberry%20Pi%20code/README.md).
- **PCBs:** open the `.kicad_pro` file in a board's folder with KiCad. Each board folder holds its own symbol and footprint libraries, referenced by paths relative to that folder. DRC follows JLCPCB's recommendations. JLC assembles the MCU board, and the main boards are assembled in-house.
- **Simulation:** in MATLAB, run `simulinkSetup.m` then open `Heartbridge.slx`.

## Before the device is used on anyone

The firmware is currently set up for the bench. These settings and placeholders must change first:

- **IMUs off:** `platformio.ini`'s `SKIP_IMUS=1` leaves both IMUs out (no leveling, tilt or shove check), while their traffic gets in the PMM's way on I2C3 and U6 doesn't answer. Set it to 0.
- **Kneel failure off:** `sensing.cpp`'s `KNEEL_FAILURE_ENFORCED = false` lets the tilt and shove checks run and print, but a failure doesn't stop compressions. The firmware prints a warning at startup while it's off. Set it to `true`, then check the limits carried over from the Pi's BNO085 with these IMUs.
- **Placeholders and calibration:**

  | Setting | Where | What it needs |
  |---|---|---|
  | Ball screw constants, including `BALL_SCREW_TRAVEL_M` | `motor.h` | The long ball screw's real values |
  | Chest contact threshold, `CONTACT_THRESHOLD_A` | `sensing.h` | Tuning against real contact current |
  | Battery threshold, `BATTERY_THRESHOLD_V` | `sensing.cpp` | Calibrating against the battery |
  | Charging current cap, `CUSTOM_CHARGING_CURRENT_MA` | `pmm.h` | The battery's real value |
  | IMU heading axes | `sensing.cpp` | Checking against how the board is mounted |
  | Hinge limit switches, `sensing::check_hinges()` | `sensing.cpp` | The switches, once they're fitted |

The full list is in the STM32 README's [Not done yet](Beta%20Device%20Code/STM32%20Code/README.md#not-done-yet-todos-in-the-code). Some hardware tests haven't run yet, and some failed on their last run. Each project's testing README lists the status of each tier.

## Hardware notes

The assembled boards differ from the KiCad files on `main` in a few places that the firmware depends on:

- **R16 and R22, the I2C3 pull-ups, are 22k and fitted,** although the KiCad files mark them DNP. Together with the PMM35's own 10k, those edges are too slow for 100 kHz, so I2C3 runs at 50 kHz (`I2C_TIMING_SM` in `platformio.ini`).
- **R20, the pull-up on the RS485 direction line, is removed.** R19 alone holds U7 in receive until the MCU drives the line.
- **R27, the main board's RS485 terminator, is DNP.** The two screens terminate the bus at its ends, so both must be plugged in whenever the bus is used.
- **U7's pin 1 is easy to misread.** The THVD1439 has a line on top and a dot underneath, at opposite ends. Fitting it 180 degrees round leaves the bus dead. `test_14_rs485_transceiver` catches it.
- **J2 pins 7 (`Force_AIn`) and 15 (`Chest_Switch`) are unused on purpose.** They're routed on the MCU board and left unconnected on the main board.

## History

The repository was reorganized out of its class-project layout (`M3`–`M6`, `CPR Machine`, etc.) in October 2026. Older work is kept in tags rather than folders:

- `pre-restructure`: the last commit before the reorganization
- `archive/final`, `archive/integration`, `archive/zeroing`, `archive/hmi_v2`: class-era branches

To look at one, run `git checkout <tag>`. To keep working from one, create a branch: `git switch -c <name> <tag>`.

Since then the work has moved to the beta device. The beta firmware is a port of the Pi code (`Raspberry Pi code/src`) to the new boards, and the Pi code is now frozen. The firmware has also been through a pass against the safety-critical rules in [`CLAUDE.md`](CLAUDE.md), which bounded every loop, split the long functions, and added parameter and return-value checks.
