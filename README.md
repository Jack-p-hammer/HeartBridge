# HeartBridge

Software, electronics, mechanical parts and simulation for HeartBridge, an automated CPR machine. The project started as MIT 2.009 Green Team's 2025 class project and has continued since.

## Repository layout

| Folder | Contents |
|---|---|
| [`Beta Device Code/`](Beta%20Device%20Code/) | The beta device's firmware, ported from the Pi code: [`STM32 Code/`](Beta%20Device%20Code/STM32%20Code/README.md) for the main board's MCU (state machine, moteus over CAN-FD, PMM, IMUs) and [`Smart Screen Code/`](Beta%20Device%20Code/Smart%20Screen%20Code/README.md) for the two screens, which it commands over RS485 ([`SCREEN_PROTOCOL.md`](Beta%20Device%20Code/SCREEN_PROTOCOL.md)). PlatformIO projects. |
| [`Raspberry Pi code/`](Raspberry%20Pi%20code/) | The earlier Python controller for the Raspberry Pi, kept as the reference the beta firmware was ported from. Not in active development. See its [README](Raspberry%20Pi%20code/README.md) for setup. |
| `hardware/pcb/main-board/` | KiCad project for the main CPR machine board, plus its fab outputs in `production/` |
| `hardware/pcb/mcu-board/` | KiCad project for the MCU board |
| `hardware/pcb/contactor-board/` | KiCad project for the contactor board |
| `hardware/pcb/single-pager-legacy/` | Earlier single-sheet version of main board, kept for reference |
| `hardware/mechanical/` | 3D-print sources (`.step`, `.3mf`) for the current HeartBridge iteration |
| `simulation/` | Simulink model (`Heartbridge.slx`) and supporting MATLAB scripts. `legacy-m4/` holds the force sensor calibration from the class project. |
| `docs/` | Project documentation |

## Getting started

- **Firmware:** follow [`Beta Device Code/STM32 Code/README.md`](Beta%20Device%20Code/STM32%20Code/README.md) for the main board and [`Beta Device Code/Smart Screen Code/README.md`](Beta%20Device%20Code/Smart%20Screen%20Code/README.md) for the screens. The real-hardware tests are in [`STM32 Code/tests/README_TESTING.md`](Beta%20Device%20Code/STM32%20Code/tests/README_TESTING.md).
- **Pi controller (reference only):** [`Raspberry Pi code/README.md`](Raspberry%20Pi%20code/README.md).
- **PCBs:** open the `.kicad_pro` file in a board's folder with KiCad. Custom symbol and footprint libraries live inside each board folder and are referenced relative to it.
- **Simulation:** in MATLAB, run `simulinkSetup.m` then open `Heartbridge.slx`.

## History

The repository was reorganized out of its class-project layout (`M3`–`M6`, `CPR Machine`, etc.) in October 2026. Older work is kept in tags rather than folders:

- `pre-restructure`: the last commit before the reorganization
- `archive/final`, `archive/integration`, `archive/zeroing`, `archive/hmi_v2`: class-era branches

To look at one, run `git checkout <tag>`. To keep working from one, create a branch: `git switch -c <name> <tag>`.
