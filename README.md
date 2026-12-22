# HeartBridge

Software, electronics, mechanical parts, and simulation for HeartBridge, an automated CPR machine. The project started as MIT 2.009 Green Team's 2025 class project and has continued since.

The current work is the **beta device**: new boards and firmware that replace the Raspberry Pi prototype. The device hangs on the wall on its charger, starts when it's taken off, and walks the user through setup on two screens before a ball screw on a moteus motor delivers compressions.

## Repository layout

| Folder | Contents |
|---|---|
| [`Beta Device Code/`](Beta%20Device%20Code/) | The beta device's firmware, ported from the Pi code. Start with its [README](Beta%20Device%20Code/README.md). Two PlatformIO projects: [`STM32 Code/`](Beta%20Device%20Code/STM32%20Code/README.md) for the main board's MCU, and [`Smart Screen Code/`](Beta%20Device%20Code/Smart%20Screen%20Code/README.md) for the two screens. The MCU commands the screens using the protocol in [`SCREEN_PROTOCOL.md`](Beta%20Device%20Code/SCREEN_PROTOCOL.md). |
| [`Raspberry Pi code/`](Raspberry%20Pi%20code/) | The earlier Python controller for the Raspberry Pi. It's frozen as the reference the beta firmware was ported from, and isn't in active development. See its [README](Raspberry%20Pi%20code/README.md). |
| [`hardware/pcb/main-board/`](hardware/pcb/main-board/README.md) | KiCad project for the main board, plus its fab outputs in `production/`. Its README covers the circuits, connectors, and design decisions. |
| [`hardware/pcb/mcu-board/`](hardware/pcb/mcu-board/README.md) | KiCad project for the MCU board, which seats on the main board. Its README covers the same. |
| [`hardware/pcb/contactor-board/`](hardware/pcb/contactor-board/README.md) | KiCad project for the contactor board, which switches power to the main board and the moteus. Its README covers the same. |
| `hardware/pcb/single-pager-legacy/` | An earlier single-sheet version of the main board, kept for reference |
| `hardware/mechanical/` | 3D-print sources (`.step`, `.3mf`) for the current HeartBridge iteration |
| `simulation/` | Simulink model (`Heartbridge.slx`) and supporting MATLAB scripts. `legacy-m4/` holds the force sensor calibration from the class project. |

## The beta device

```mermaid
flowchart LR
    batt["7S RRC battery"] --> pmm["RRC PMM35<br/>power module"]
    wall["Wall supply<br/>24 V 5 A"] --> pmm
    pmm -- "power" --> cont["Contactor board"]
    cont --> main
    cont -- "motor power" --> moteus
    subgraph main["Main board"]
        mcu["MCU board<br/>STM32G431VBT6"]
        imus["IMUs U5, U6<br/>LSM6DSV16X"]
        rs485["RS485 transceiver U7<br/>THVD1439"]
    end
    pmm -- "SMBus on I2C3 (50 kHz)" --- mcu
    imus -- "I2C3" --- mcu
    mcu -- "CAN-FD (FDCAN1)" --> moteus["moteus"] --> screw["Ball screw<br/>and plunger"]
    mcu -- "USART2" --> rs485
    rs485 --> s1["Screen 1<br/>ESP32-P4, 7 inch"]
    rs485 --> s2["Screen 2<br/>ESP32-P4, 7 inch"]
    mcu --- hmi["Next and Pause buttons,<br/>lasers"]
```

- **The MCU board** carries the STM32G431VBT6 and seats on the main board through the 50-pin J2 connector. It runs the state machine, drives the moteus over CAN-FD, and commands the screens over RS485. The pins are in [`PINOUT.md`](Beta%20Device%20Code/STM32%20Code/PINOUT.md).
- **Actuation** is a single long ball screw on the moteus, with no steppers or gear trains. The plunger starts at the top of the ball screw and descends until it finds the chest (a rise in motor current), reaches the end of its travel, or times out. Positive distance is down, into the chest. Moteus quantities stay in the moteus's own units (revolutions).
- **Power** comes from a 7S RRC battery or the wall supply, through an RRC PMM35. The PMM35's output feeds the contactor board, which switches it to the main board and, separately, to the moteus. So the motor's current doesn't pass through the main board. An external switch works the contactor. The firmware can't. The MCU reads the PMM35 and battery over SMBus on I2C3, which is shared with the IMUs. At startup the MCU writes two limits to the PMM's flash: the input current limit, set for a 24 V 5 A wall supply, and a charging current cap. It writes a setting only when it differs, so the flash doesn't wear.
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
    ZEROING --> KNEEL_FAILURE: frame moved
    COMPRESSION --> KNEEL_FAILURE: frame moved
    KNEEL_FAILURE --> ALIGNMENT: plunger home, then Next
    ABORT --> [*]: power cycle only
```

- Aborts don't appear in the diagram. Every function returns an `ErrorCode`, and `main` routes each one through `ERROR_STATE_MAP`. A kneel failure goes to `KNEEL_FAILURE`, and every other error goes to `ABORT`, including one with no route. The aborts include:
  - the moteus, a screen, the PMM, or the battery stops answering
  - a screen fails a command
  - a low battery at startup (it isn't checked again later)
  - an IMU fault
  - zeroing finding no chest or timing out
- **ABORT** retracts the plunger and lights the red LED. The abort screen names the error and the state it happened in. Only a power cycle leaves ABORT.
- **Fatal errors** end the loop instead, as with a screen that's missing an image. The MCU then keeps commanding the abort retract, with the red LED on.
- **WAIT** ends when the PMM's debounced wall flag reads disconnected. Until then, Next shows or hides the battery voltage.

What each state does is in the [Beta Device Code README](Beta%20Device%20Code/README.md#state-machine), and the differences from the Pi's state machine are in the [STM32 README](Beta%20Device%20Code/STM32%20Code/README.md#differences-from-the-pi-code).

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
- **PCBs:** open the `.kicad_pro` file in a board's folder with KiCad. The symbol and footprint libraries are referenced by relative paths. The MCU board uses some of the main board's, so keep the two folders side by side. DRC follows JLCPCB's recommendations. JLC assembles the MCU board, and the main boards are assembled in-house.
- **Simulation:** in MATLAB, run `simulinkSetup.m` then open `Heartbridge.slx`.

## Before the device is used on anyone

The firmware is currently set up for the bench. These settings and placeholders must change first:

- **IMUs off:** `platformio.ini`'s `SKIP_IMUS=1` leaves both IMUs out (no leveling, tilt, or shove check), while their traffic gets in the PMM's way on I2C3 and U6 doesn't answer. Set it to 0.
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

The full list is in the STM32 README, under [Before use on anyone](Beta%20Device%20Code/STM32%20Code/README.md#before-use-on-anyone). Some hardware tests haven't run yet, and some failed on their last run. Each project's testing README lists the status of each tier.

## Hardware notes

Things about the assembled boards that the firmware depends on. The [main board README](hardware/pcb/main-board/README.md#assembled-boards-vs-these-files) lists where they differ from the KiCad files, and which parts are deliberately not fitted:

- **R16 and R22, the I2C3 pull-ups, are 22k and fitted,** although the KiCad files mark them DNP. Together with the PMM35's own 10k, those edges are too slow for 100 kHz, so I2C3 runs at 50 kHz (`I2C_TIMING_SM` in `platformio.ini`).
- **R20, the pull-up on the RS485 direction line, is fitted, and R19, the pull-down, isn't.** So U7 drives the bus from power-up until the MCU takes over the line.
- **R27, the main board's RS485 terminator, is DNP.** The two screens terminate the bus at its ends, so both must be plugged in whenever the bus is used.
- **U7's pin 1 is easy to misread.** The THVD1439 has a line on top and a dot underneath, at opposite ends. Fitting it 180 degrees round leaves the bus dead. `test_14_rs485_transceiver` catches it.
- **J2 pins 7 (`Force_AIn`) and 15 (`Chest_Switch`) are unused on purpose.** They're routed on the MCU board and left unconnected on the main board.

## History

The repository was reorganized out of its class-project layout (`M3`–`M6`, `CPR Machine`, etc.) in October 2026. Older work is kept in tags rather than folders:

- `pre-restructure`: the last commit before the reorganization
- `archive/final`, `archive/integration`, `archive/zeroing`, `archive/hmi_v2`: class-era branches

To look at one, run `git checkout <tag>`. To keep working from one, create a branch: `git switch -c <name> <tag>`.

Since then the work has moved to the beta device. The beta firmware is a port of the Pi code (`Raspberry Pi code/src`) to the new boards, and the Pi code is now frozen. The firmware has also been through a pass against the safety-critical rules in [`CLAUDE.md`](CLAUDE.md), which bounded every loop, split the long functions, and added parameter and return-value checks.
