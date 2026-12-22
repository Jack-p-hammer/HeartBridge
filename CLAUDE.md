# CLAUDE.md

Guidance for Claude (and other contributors) working in this repo. These are rules the user has stated directly, plus project facts confirmed during earlier sessions.

## Scope

- **The active codebase is `Beta Device Code`**: the PlatformIO C++ firmware in `STM32 Code` (main board MCU) and `Smart Screen Code` (the two screens). All the coding, structure, error-handling, naming and testing guidelines below apply to it first. Where a guideline was first stated for the Python code, apply its intent to the C++ firmware.
- **`Raspberry Pi code` is frozen.** It's the reference the beta firmware was ported from, not a place for new work. Don't survey it, and don't change it unless the user explicitly asks. The rules for working there when asked are in the "Raspberry Pi code (frozen)" section at the end.

## Session start

At the start of each new session, read through the relevant parts of the codebase before taking on the task. That usually means the README, this file, and the structure and key modules of `Beta Device Code` and `hardware`. The goal is to recognize errors, disagreements between modules (constants, pin assignments, `ErrorCode` usage, and so on) and redundant or duplicated code. Raise any you find, even if they're outside the current task.

- `Raspberry Pi code` is **frozen**: don't survey it (see Scope).
- `simulation` is covered only when the user asks about it directly.
- Include other folders only when the task touches them.

## Working with the user

- **Re-read before you edit.** The user often edits, saves, pulls or switches branches between messages. Re-read any file before changing it or suggesting changes based on it, and don't trust a copy from earlier in the conversation.
- **Keep the blast radius small.** Exhaust local changes first. Change unrelated functions only when it's unavoidable, and don't make sweeping changes (for example, to what units existing functions return). If the request seems to need changes to existing code, look for a way to avoid that first.
  - Treat existing code as the style reference. Apply new conventions to the code you write, not to old code, unless you're asked to do a cleanup pass.
- **Reuse existing functionality.** Before adding a flag, state variable or safeguard, list what the code already does (transition checks, lockouts, hardware gating, monotonic conditions) and build on that. If a gap still remains, describe it and ask before adding anything that overlaps.
- **Say when something can't be done** with the current architecture instead of forcing it.
- **Fixing tests:** when the user asks you to update or fix tests, assume the code is correct and change the tests. Flag anything that looks like a real code bug instead of quietly changing the code.
- **Scripts and demos** (`scripts/`, standalone test or demo programs) should reuse `src/` code where possible, but don't change `src/` to make them work. Keep any test or calibration script in `scripts/`.
- When explaining a circuit or system, draw a diagram rather than ASCII art.

## Safety-critical coding rules

The code and hardware in this repo are for a CPR device. All code follows these rules, adapted from *The Power of 10: Rules for Developing Safety-Critical Code*:

1. **Simple control flow only.** Don't use goto statements, setjmp/longjmp, or recursion of any kind.
2. **Minimize dynamic memory allocation** in languages that make you manage it directly. In Python or C++, control allocation explicitly only when it poses a significant safety risk. Otherwise, don't define allocation behavior explicitly.
3. **Keep functions short.** A function should fit on one printed page in a standard format, with one line per statement and one per declaration. That's usually about 60 lines at most. Split code into helper functions when needed, but don't make them needlessly short: avoid one-line functions except getters and setters.
4. **Use at least two assertions per function on average.**
   - Assertions check for anomalous conditions that should never happen in real-life runs.
   - They must be Boolean tests with no side effects.
   - When an assertion fails, the code must take an explicit recovery action, such as returning an error condition to the caller.
   - An assertion that a static checking tool can prove always holds, or never holds, breaks this rule.
   - You don't have to call `assert()` directly, as long as the check follows this rule and is easy to read.
5. **Declare all data objects at the smallest possible scope.** This includes flags (state and status booleans, mode variables and the like): keep them local to a function wherever possible. The codebase has no classes (see "Avoid OOP" below), so state that has to outlive a function call lives in a module global (Python) or file-static variable in a namespace (C++). Globals that truly need to be global are fine, but keep them to a minimum: before adding one, check whether a local, a parameter or a return value would do. For example, a value that matters only in one state belongs to that state's handling, not to `main`, and don't add "initialized" flags: the state machine aborts at once if any initialization fails.
6. **Check return values and parameters.** Every caller checks the return value of each non-void function it calls, and every function checks that each parameter from its caller is valid. This is currently done through `ErrorCode` (`error_codes.h` in C++). When a return value is ignored on purpose, cast the call to `(void)` so it's clear the value wasn't overlooked.
7. **Restrict pointers.** Use no more than one level of dereference. Don't hide pointer dereferences in macros or typedefs. Function pointers aren't allowed.
8. **Compile with all warnings on.** From the first day of development, compile all code with every compiler warning enabled at the most pedantic setting available. All code must compile without warnings.
9. All loops must have a fixed upper-bound. It must be trivially possible for a checking tool to prove statically that a preset upper-bound on the number of iterations of a loop cannot be exceeded. If the loop-bound cannot be proven statically, the rule is considered violated. The only exception is the loop wrapping the main state machine.

## Code structure

These apply to the beta firmware first (see Scope).

- **Avoid OOP** unless a framework requires it. Follow the existing modules (`sensing`, `HMI`, `actuation`, `pmm`, `screens`, `motor`): free functions in a module namespace (e.g. `sensing::`), with constants, state and private helpers in an anonymous namespace inside it and constants at the top. Functions return `ErrorCode` (`error_codes.h`).
  - New hardware drivers are modules (e.g. `motor::init()`, `motor::update()`), not classes. Placeholder hardware reads are module functions, not injected callables.
- **Don't add multithreading** (threads or RTOS tasks) unless it's absolutely necessary. For a new driver, expose a non-blocking `update()` that is called each main-loop tick, and hand timing off to hardware (DMA, peripherals) rather than a background thread or task.
- **No "utils" functions.** A function that would fit in a "utils" bucket (`meters_to_rotations()`, `steps_to_meters()`, etc.) shouldn't exist. Put a conversion-factor constant next to the hardware constants (e.g. `STEPS_PER_M`, `BLDC_ROTATIONS_PER_M`) and multiply or divide inline. Don't change what units existing functions return just to avoid conversions. Rotary readings (e.g. moteus rotary position) stay in rotations.
- **The state machine is mostly function calls**, with very little logic directly in `main`.
- **Three tiers (beta firmware):** `main` (state machine) → `actuation` / `sensing` / `HMI` → component libraries (`pmm`, `screens`, `motor`). `main` calls the middle tier, and the middle tier calls the component libraries. `main` may skip a tier only when there's a good reason, such as per-tick services (`motor::update`, `pmm::update`) or initializations. Higher-level checks (e.g. the battery check) stay in the middle tier rather than moving into a component library.
- **Put code where it's used.** A function that's only referenced from other files is probably in the wrong file. Sensor tolerances and sensor implementation code belong in `sensing`. Splitting a module into its own file is fine when merging would make a file balloon.
- **Tunable or unknown quantities are named constants**, such as placeholders, timeouts and thresholds. Derive related values from one another (e.g. retract velocity is a constant multiple of zeroing velocity), and gather direction signs into a single constant so they're easy to flip.

## Error handling

- **Nothing may crash the program.** Every call that can fault feeds into the existing `ErrorCode` system and reaches `main` for decoding. Never overwrite an error, and never drop one on the way up. Overwriting a pending error is acceptable only for errors that a timeout could cause.
- **Comms loss is an abort.** If the motor stops responding or comms fail with a component (moteus, PMM, screens), the system must go to abort. A missing image on a screen is fatal.
- **Check each fallible call on its own.** Check the result of each individual call that can fail, rather than one check around a block of code. Merge the handling of neighboring calls only when both the message and the error code would be identical.
- Separate transient noise from real faults: downgrade recoverable glitches (e.g. a single lost moteus frame) to warnings, but make sure a real fault is still logged as an error and still returns its error code.

## Naming and comments

- Use `snake_case` for functions, variables and parameters. Names should be clear but short. Don't use overlapping names for different things (e.g. `get_position` beside `get_queued_position`); if a value is a setpoint, call it one.
- Name things at the level they're used. For example, a shove or tilt is one check inside a kneel failure, so code above the individual checks calls it `KNEEL_FAILURE` and doesn't mention shove or tilt.
- Keep comments concise and current. Leave out stale or irrelevant context. Describe behavior so it still makes sense months later (e.g. "the moteus caps velocity while the setpoint sits at the stroke extreme" instead of "jog mode").
- Label placeholder values as placeholders, and never write a comment that treats one as a real value.
- Any behavior a comment asserts should have a test.

## Git

- **Never commit or push.** Do not run `git commit`, `git push`, or anything that creates commits or pushes (merge commits, stash-and-commit flows, opening PRs). Don't offer to commit or push at the end of a task either.
  - The user manages git history themselves, partly through GitHub Desktop.
  - Leave every change uncommitted in the working tree. Staging with `git add` is fine only when it's needed to resolve a merge or stash conflict.
  - When work is done, say what changed. Don't point out that it's uncommitted; that's always the default.

## Testing

- **Test behavior that's already correct, not just bugs.** If a coverage gap turns out to be intentional or already-correct behavior, still write the test, framed as a regression/invariant test. A test that passes today exists to catch a future regression.
  - Example: `test_main_flow_kneel_failure_stays_without_next_and_has_no_ongoing_monitoring` (Raspberry Pi code) locks in that `KNEEL_FAILURE` only waits for a Next-button press and does no ongoing sensor monitoring. That's by design.
- **Test constants by varying them.** When behavior depends on a module-level constant (a threshold, scale factor, duty cycle, etc.) and no function takes that value as an argument, don't just assert the formula against the constant's current value. Use `monkeypatch.setattr(module, "CONST_NAME", value)` with `pytest.mark.parametrize` over several values, including boundary and out-of-range ones, and assert the relationship holds for each one.
  - Why: a check against one hardcoded value can pass by coincidence, and varying the constant is the only way to exercise out-of-range input when there's no parameterized function to call.
  - Example: `HMI.py`'s `enable_lasers()` reads `LASER_PWM_DUTY_CYCLE` with no validation. Testing `[0.0, 0.25, 0.5, 1.0, -0.1, 1.5]` showed that out-of-range values reach `hardware_PWM()` unclamped.
  - If a parametrized test fails for every value except the current one, the implementation or the test needs a closer look.
- **Test every failure path.** For every call that can raise or fail, a test checks that the program doesn't crash and the failure routes through the error codes.
- **Tests encode the hardware, not the current code.** Base expectations on datasheets and the boards (bus speeds, protocols, pinouts), and check that a mismatch would actually make the test fail.
- The examples above come from the frozen Pi suite. Apply the same principles to the PlatformIO suites.
- **Unit tests are abstracted** (fakes, `pio test -e native`), like the Python suite was. Real-hardware tests are separate.
- **Real-hardware tests** follow the `tests/README_TESTING.md` in each PlatformIO project (tiers 0–2, existing naming scheme).
  - Pause before each test so the user can plug or unplug things, and require only the hardware that test needs.
  - Refer to ports by function, not by device ID.

## Beta device (`Beta Device Code`)

This firmware ports the Raspberry Pi system to the new boards. Keep the Python code's methodology: every function returns an error code, the state machine is function calls, there's no OOP and there are no threads.

- **STM32 Code:** PlatformIO, Arduino framework, moteus Arduino library over the G4's FDCAN. The MCU is the **STM32G431VBT6** (JLC only had it; the MCU board BoM's STM32G441VBT6 is out of date). Pinout notes are in `STM32 Code/PINOUT.md`.
- **Smart Screen Code:** two Waveshare ESP32-P4 7" screens on one Y-split RS485 bus, powered from the main board's two USB-C ports. The MCU is the only bus master and talks to them with the protocol in `SCREEN_PROTOCOL.md`. Comms are two-way, so failed draws and the like are reported back, like the Pi's ErrorCodes. Images and audio live on each screen's SD card. The device isn't symmetric: the buttons face one user, so the button-side screen has different images under the same file names.
- **Actuation:** no steppers. One long ball screw on the moteus starts at the top of its travel and descends until it detects the chest (motor current spike), reaches the travel limit, or times out. The overextension and timeout checks use total travel minus compression travel. The distance has no extra margin (the 9 in travel is already an underestimate). The timeout may add margin, e.g. for the acceleration ramp. Stepper-era code doesn't carry over.
- **Power:** the battery is a **7S** RRC pack (not 6S) behind an RRC PMM35 on SMBus/I2C (I2C3, shared with the IMUs, run at 50 kHz for the slow edges of the pull-ups below; the PMM35 takes 10 to 100 kHz). If the PMM doesn't respond, that's a PMM error and the system aborts.
- **No logs:** the MCU has no SD card. Use console prints over USB/debug serial, behind a toggle flag.
- Knee/Hip/Pad inputs are future hinge limit switches. Ignore them or leave a placeholder.
- Buttons close directly to ground (active low, no external pull-down).
- Sign convention: positive distance is down, into the chest. Moteus quantities use the moteus's own units (revolutions, not radians). There are no gear trains between motor and screw.

## Hardware (PCB review)

- The current board files are under `hardware/pcb` on `main`. Other branches may carry older copies, so check which branch you're reviewing.
- **J2 pins 7 (`Force_AIn`) and 15 (`Chest_Switch`) are unused on purpose.** On the CPR machine boards (`hardware/pcb/main-board` and `mcu-board`), these are routed on the MCU board but left unconnected on the main board. The user confirmed on 2026-11-25 that both signals are unused, so skip them in ERC/DRC and board-to-board connectivity reviews.
- **R16/R22 (I2C3 pull-ups) are 22k, fitted on the assembled main board** (user decided 2026-12-14, replacing the 2.2k first fitted), though the KiCad files on `main` mark them DNP. They're I2C3's only pull-ups when the PMM is unplugged, and `test_11_i2c3_bus` requires them. The PMM35 adds its own 10k on each line while it's powered, and RRC's low-power SMBus wants no less than 6.8k in all (PMM35 Spec 6.3): 22k in parallel with 10k is 6.9k. Those edges are too slow for 100 kHz, so I2C3 runs at 50 kHz (set by `platformio.ini`'s `I2C_TIMING_SM`, since stm32duino's Wire can't go below 100 kHz by itself).
- **R27 (RS485 termination on the main board) is DNP** (noted in `PINOUT.md`).
- **R20 (10k pull-up on `Screen_Data_Dir`, U7's DE and /RE) is fitted, and R19 (10k pull-down) is DNP** on the assembled board (user confirmed 2026-12-22). With both fitted, the line idled at 1.65 V. So U7 drives the bus until the MCU drives PD4 (noted in `PINOUT.md`).
- **The board files on `main` describe the boards as assembled,** not changes planned for a later revision.
- **`*_HandSolder` footprints on the main board are relics** of earlier revisions, not deliberate. A HandSolder part excluded from the BoM but still on the board is a missed BoM entry, and its footprint probably needs updating to the current package. Boards are stencilled and reflowed, so parts don't need to be sized for hand soldering.
- DRC rules follow JLCPCB's recommendations. JLC assembles the MCU board; the main boards are assembled in-house.
- **U7 (THVD1439, RS485) pin 1 is easy to misread.** The parts have no top-side dot. They have a line on top and a dot on the underside, at opposite ends. The first main boards were built using the underside dot as pin 1, which put U7 on 180 degrees round. That left RS485_A following USART_TX, RS485_B stuck near 0.4 V and nothing on the bus. `test_14_rs485_transceiver`'s driver-off check catches it. Check pin 1 from the electrical result, not the markings.
- When sourcing parts, give the manufacturer part number, not a distributor's product number.

## Environment

- The user works on Windows, in VS Code with Pylance. Windows Smart App Control can block unsigned toolchain executables.
- `pio` isn't on PATH. Use `~/.platformio/penv/Scripts/pio.exe`.
- The Raspberry Pi is reached over SSH, and the user pulls logs back with `scp`.

## Raspberry Pi code (frozen)

Only when the user explicitly asks you to work here:

- `demo/` is a hardware-proven backup and is **functionality-locked**. Don't change its behavior, and don't propose bug fixes there, even when `src/` gets a fix that would also apply. Make behavior changes in `src/` only.
- `demo/` imports `src/`'s HMI, stepper, moteus_thread and most of actuation (via `_src`). When you rename something in `src/` that `demo/` uses, carry the rename into `demo/`. Changing the signature or return type of a `src/` function that `demo/` calls is a functional change, so ask first.
- `demo/` has **no sensing** and must stay that way: no force/ToF/IMU reads and no current-spike zeroing. Demo zeroing stops at a fixed distance, `DEMO_ZERO_POSITION_M`, read from the moteus rotary position. When `src/sensing.py` gains a public function that actuation calls, `demo/sensing.py` gets a no-op stub (e.g. `init_zeroing()` returning `NORMAL_OPERATION`) and nothing more. Don't offer to switch the demo to `src/` sensing.
- `src/` uses the steppers (`src/stepper.py`, `actuation.STEPPER_ZEROING`): the carriage lowers first, then the moteus current-spike zeroing finds the chest. The steps are open loop, so the software can't see steps lost under compression load.
- Module style: module-level functions, module globals declared with `global`, constants at the top, a `# -------- PRIVATE FUNCTIONS --------` section, and functions that return `ErrorCode`. `MoteusThread` is the only class and the only thread, because moteus's asyncio API forces it. Timing goes to hardware (pigpio DMA waveforms).
- **try/except blocks are narrow:** wrap just the individual call that can raise, and keep code that can't raise out of the `try`. Merge neighboring handlers only when both the log message and the error code would be identical.
- New code must pass Pylance/pyright (standard mode) with no errors and match the typing conventions of the rest of the codebase:
  - Annotate function signatures (arguments and return, including `-> None`) and module globals (`_x: Type`). Annotate `X | None` locals that start as `None`.
  - Narrow Optionals before using them (e.g. `if spec is None or spec.loader is None`). Don't leave "possibly unbound" or Optional-operator errors.
  - Use `setattr(module, "NAME", value)` to assign to dynamically loaded or fake modules (the tests do this). Use `# pyright: ignore[rule]` only for a deliberate exception.
  - Check with pyright using `Raspberry Pi code/pyrightconfig.json`.
- Tests run with `python -m pytest -q` from `Raspberry Pi code` (via `pytest.ini`).
