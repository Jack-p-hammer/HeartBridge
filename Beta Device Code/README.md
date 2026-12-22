# Beta Device Code

The firmware for the HeartBridge beta device. Two firmware projects run on three processors: one on the main board's MCU, and one on each of the two screens.

| Project | Runs on | Role |
|---|---|---|
| [`STM32 Code/`](STM32%20Code/README.md) | STM32G431VBT6 on the [MCU board](../hardware/pcb/mcu-board/README.md) | Makes every decision: the state machine, motor, sensors, buttons, and battery |
| [`Smart Screen Code/`](Smart%20Screen%20Code/README.md) | Two Waveshare ESP32-P4 7" screens | Shows images and plays audio prompts when told to |

[`SCREEN_PROTOCOL.md`](SCREEN_PROTOCOL.md) defines the messages between them.

## Connections

```mermaid
flowchart LR
    subgraph mcu["STM32: one main loop"]
        sm["State machine<br/>20 Hz"]
    end
    sm -- "CAN-FD, 100 Hz<br/>position, speed and force limits" --> moteus["moteus"]
    moteus -- "position, current, faults" --> sm
    sm -- "RS485<br/>show image, play prompt" --> scr["Screens 1 and 2"]
    scr -- "OK or an error" --> sm
    imu["2 IMUs"] -- "I2C3" --> sm
    pmm["PMM and battery"] -- "I2C3 (SMBus)" --> sm
    btn["Next and Pause buttons"] --> sm
    sm --> las["Lasers"]
```

## State machine

```mermaid
stateDiagram-v2
    [*] --> INIT_STARTUP
    INIT_STARTUP --> WAIT
    WAIT --> STARTUP: swap to battery power
    STARTUP --> UNFOLD_CUT_CLOTHES: prompt finished
    UNFOLD_CUT_CLOTHES --> ALIGNMENT: Next
    ALIGNMENT --> KNEELING: Next
    KNEELING --> ZEROING: Next
    ZEROING --> COMPRESSION: chest found
    COMPRESSION --> PAUSE: Pause
    PAUSE --> COMPRESSION: Next
    PAUSE --> RESET_DEVICE: Next and Pause together
    RESET_DEVICE --> WAIT: plunger home
    ZEROING --> KNEEL_FAILURE: device moved
    COMPRESSION --> KNEEL_FAILURE: device moved
    KNEEL_FAILURE --> ALIGNMENT: plunger home, then Next
    ABORT --> [*]: power cycle only
```

Any state can also go to `ABORT`, which the diagram leaves out. Note that, currently, an extra state RESET_DEVICE is used to facilitate user testing. In a commercial version, it and its connections will not exist. In the future, KNEELING and PAUSE will also track device movement.

| State | What happens |
|---|---|
| `INIT_STARTUP` | Initializes the motor, screens, power module, and sensors, in that order. Then, checks the battery. The device must be vertical and still when the IMUs are initialized (i.e. in wall storage) |
| `WAIT` | The device hangs on its charger with black screens. Next shows or hides the battery voltage (user testing convenience). In use, this will be the machine's state for months or years straight, and thus will periodically run self-evaluations. |
| `STARTUP` | Plays the opening instructions |
| `UNFOLD_CUT_CLOTHES` | Shows how to unfold the frame |
| `ALIGNMENT` | Lasers enabled, plays instructions for aligning device to chest |
| `KNEELING` | Tells rescuers to kneel on the frame, holding it in place |
| `ZEROING` | The plunger descends until it finds the chest |
| `COMPRESSION` | Delivers compressions and shows the total CPR time. |
| `PAUSE` | The plunger returns to the chest's surface. Pause turns the lasers on or off (User testing convenience) |
| `KNEEL_FAILURE` | The frame moved. The plunger retracts, and sends the device back to ALIGNMENT |
| `RESET_DEVICE` | The plunger retracts and the CPR timer clears (User testing convenience) |
| `ABORT` | Unrecoverable error detected in any other state. The plunger retracts, the red LED lights, and the screens name the error (Prototyping convenience). Only a power cycle leaves it |

With the current bench settings the IMUs are off, so `KNEEL_FAILURE` can't happen. This is a result of the current main board version, and will be fixed in the future (See [main board README](../hardware/pcb/main-board/README.md)).

## Design decisions

- **One processor decides everything.** There's only one place where the device's behavior is defined, and only one state to reason about.
- **Any lost connection stops the device.** If the motor, a screen, the power module, or the battery stops answering, the device aborts and retracts, rather than continuing without it.
- **Every failure has a name.** Each function that can fail returns an `ErrorCode`. The error reaches the state machine unchanged, and the abort screen shows it unless it is recoverable, wherein it maps to the appropriate recovery state.
- **Images and audio are on the screens' SD cards,** so only short commands cross the bus, and the content can change without new firmware.
- **The two screens show different images under the same file names.** The buttons face only one user, so each side needs its own instruction images. The MCU sends both screens the same command.

## Things that must match between the projects

The two projects share no code, so these have to be changed on both sides:

| What | MCU side | Screen side |
|---|---|---|
| Commands and frame format | `src/screens.cpp` | `src/bus.cpp` |
| Image and audio file names | `src/HMI.h` | The files in `src/images/` and `src/audio/`, and each SD card |
| Reply time | Waits 500 ms (`REPLY_TIMEOUT_MS`) | Every command must finish within that |
| Screen addresses, 1 and 2 | `src/screens.cpp` | `SCREEN_ADDRESS`, set by the build environment |

## Testing

| Kind | Needs | Run it with | Details |
|---|---|---|---|
| Unit tests | A computer with GCC | `pio test -e native`, in either project | [STM32](STM32%20Code/tests/native/README.md), [screens](Smart%20Screen%20Code/tests/native/README.md) |
| Real-hardware tests | The boards | `python tests/host/run_bench.py`, in either project | [STM32](STM32%20Code/tests/README_TESTING.md), [screens](Smart%20Screen%20Code/tests/README_TESTING.md) |

The real-hardware tests go in tiers, from one bare board up to the whole device. Each project's testing README gives every tier's latest result, including the tests that failed or haven't been run.
