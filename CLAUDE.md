# CLAUDE.md

Guidance for Claude (and other contributors) working in this repo. These are rules the user has stated directly, plus project facts confirmed during earlier sessions.

## Session start

At the start of each new session, read through the relevant parts of the codebase before taking on the task. That usually means the README, this file, and the structure and key modules of `Beta Device Code` and `hardware`. The goal is to recognize errors, disagreements between modules (constants, pin assignments, `ErrorCode` usage, and so on) and redundant or duplicated code. Raise any you find, even if they're outside the current task.

- `Raspberry Pi code` is **frozen**. Don't survey it, and don't change it unless asked.
- `simulation` is covered only when the user asks about it directly.
- Include other folders only when the task touches them.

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
5. **Declare all data objects at the smallest possible scope.** This includes flags (state and status booleans, mode variables and the like): keep them local to the function, or to the class that owns them, rather than module-level or global.
6. **Check return values and parameters.** Every caller checks the return value of each non-void function it calls, and every function checks that each parameter from its caller is valid. This is currently done through `ErrorCode`.
7. **Restrict pointers.** Use no more than one level of dereference. Don't hide pointer dereferences in macros or typedefs. Function pointers aren't allowed.
8. **Compile with all warnings on.** From the first day of development, compile all code with every compiler warning enabled at the most pedantic setting available. All code must compile without warnings.

## Git

- **Never commit or push.** Do not run `git commit`, `git push`, or anything that creates commits or pushes (merge commits, stash-and-commit flows, opening PRs). Don't offer to commit or push at the end of a task either.
  - The user manages git history themselves, partly through GitHub Desktop.
  - Leave every change uncommitted in the working tree. Staging with `git add` is fine only when it's needed to resolve a merge or stash conflict.
  - When work is done, say what changed. Don't point out that it's uncommitted; that's always the default.

## Testing

- **Test behavior that's already correct, not just bugs.** If a coverage gap turns out to be intentional or already-correct behavior, still write the test, framed as a regression/invariant test. A test that passes today exists to catch a future regression.
  - Example: `test_main_flow_kneel_failure_stays_without_next_and_has_no_ongoing_monitoring` (CPR Machine VPython) locks in that `KNEEL_FAILURE` only waits for a Next-button press and does no ongoing sensor monitoring. That's by design.
- **Test constants by varying them.** When behavior depends on a module-level constant (a threshold, scale factor, duty cycle, etc.) and no function takes that value as an argument, don't just assert the formula against the constant's current value. Use `monkeypatch.setattr(module, "CONST_NAME", value)` with `pytest.mark.parametrize` over several values, including boundary and out-of-range ones, and assert the relationship holds for each one.
  - Why: a check against one hardcoded value can pass by coincidence, and varying the constant is the only way to exercise out-of-range input when there's no parameterized function to call.
  - Example: `HMI.py`'s `enable_lasers()` reads `LASER_PWM_DUTY_CYCLE` with no validation. Testing `[0.0, 0.25, 0.5, 1.0, -0.1, 1.5]` showed that out-of-range values reach `hardware_PWM()` unclamped.
  - If a parametrized test fails for every value except the current one, the implementation or the test needs a closer look.

## Hardware (PCB review)

- **J2 pins 7 (`Force_AIn`) and 15 (`Chest_Switch`) are unused on purpose.** On the CPR machine boards (`hardware/pcb/main-board` and `mcu-board`), these are routed on the MCU board but left unconnected on the main board. The user confirmed on 2026-11-25 that both signals are unused, so skip them in ERC/DRC and board-to-board connectivity reviews.
- **R16/R22 (I2C pull-ups) are DNP on purpose**, because the RRC PMM35 provides the SMBus pull-ups. This is also noted in the schematic.
