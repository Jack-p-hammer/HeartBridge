# STM32 real-hardware tests

> The unit tests, the port of the Pi's pytest suite, are separate: they run on this computer against fake hardware, with no board (`pio test -e native`). See [native/README.md](native/README.md). This file is only about the real-hardware tests.

These tests run on the MCU board itself, flashed over the ST-LINK. Each test is a small firmware image that checks one part of the hardware, prints its measurements, and reports pass or fail. There are no fakes here: if a test passes, that part of the board works.

## Tiers

Each tier needs the one before it to pass on the same board.

| Tier | Folder | What's plugged in | PlatformIO env | Status |
|---|---|---|---|---|
| 0 | `real_hw/t0_mcu/` | The MCU board on the main board (its only power), nothing plugged into the main board's ports, and the ST-LINK | `real_hw_t0` (`real_hw_t0_usb` for `test_08`) | All passed (2026-12-11) |
| 1 | `real_hw/t1_mainboard/` | The MCU board on the main board, nothing plugged into the main board's connectors | `real_hw` | `test_10` to `test_13` passed (2026-12-11). `test_14` failed with U7 fitted 180 degrees round (2026-12-14); no run since has finished. `test_15`: no recorded run |
| 2 | `real_hw/t2_system/` | One external device at a time (buttons, lasers, moteus, screens, PMM), then everything together | `real_hw` | Passed: `test_21` and `test_22` (2026-12-10), `test_24` and `test_25` (2026-12-14, with `SKIP_IMUS`). Failed on their last run (2026-12-14): `test_20` (both buttons held never reported) and `test_26` (U6 doesn't answer). `test_27` ran on 2026-12-15 (its trace is in the unit tests). `test_23` and `test_28`: no recorded run |

The statuses come from the bench logs (`tests/host/results/logs/`, up to 2026-12-14) and `test_27`'s recorded trace, before later firmware changes. A run on another computer may be missing from them.

`real_hw_t0` builds only `src/system_clock.cpp` from the firmware, so tier 0 still works when the rest of the firmware is broken. `real_hw` builds all of `src/` except `main.cpp`, so tier 1 and 2 tests can call the firmware's modules (`motor`, `sensing`, `HMI`, `screens`, `pmm`) from their own `setup()`.

## Setup

- An STLINK-V3 on the MCU board's DEBUG1 connector (14-pin 1.27 mm STDC14 cable). It flashes the board and carries the console (its virtual COM port).
- **Power for the MCU board.** The ST-LINK doesn't power it, and neither does its USB-C port: USB VBUS only goes to the protection diode D1. The board's 3.3 V regulator runs from the MCU connector's +5 V (pins 2 and 4), the 50-pin header that seats it on the main board. So every tier runs with the MCU board seated on the main board, the main board powered on its Battery IN connector (see Tier 1 tests). The green LED1 lights when the 3.3 V rail is up.
- PlatformIO. The first build downloads the toolchain and libraries (a few minutes).
- pyserial for `run_bench.py`. PlatformIO's own Python already has it, so the simplest is to run the script with `~/.platformio/penv/bin/python` (on Windows, `%USERPROFILE%\.platformio\penv\Scripts\python`).

From tier 1 on, `run_bench.py` pauses before each test, shows what that test needs plugged in, and waits for Enter. In tier 0 it pauses only before `test_08`, for its USB cable. Plug in only that: each test needs only its own hardware, so you swap hardware between tests rather than setting up the whole device first.

## Tier 0 tests

The MCU board seated on the main board, powered as for tier 1, with nothing plugged into the main board's ports or the MCU board's GPIO header. `test_08` also needs the board's USB-C plugged into the computer. The whole tier takes about 4 min, plus a few seconds for each question.

| Test | What it checks | Needs you to |
|---|---|---|
| `test_00_identity` | Chip family, flash size, package, option bytes (readout protection, BOOT0 from the button, software watchdog) | |
| `test_01_clocks` | 170 MHz from the PLL and the 8 MHz crystal, bus and peripheral clocks, the crystal's restart time, the internal 16 MHz and 32 kHz oscillators measured against the crystal (HSI16 is on PA8, the MCU connector's pin 11, at 1 MHz while it runs) | |
| `test_02_power_adc` | The 3.3 V rail from the internal reference, the same rail through VBAT (pin 6), ADC noise, the die temperature | |
| `test_03_memory` | All free RAM (data bus, address, and March C- tests), and a CRC of the flash checked against the firmware that was flashed | |
| `test_04_faults` | The independent watchdog (reloads keep it quiet, its timeout matches the LSI) and a deliberate HardFault and its record. Resets the board twice on purpose: run it with `run_bench.py` only | |
| `test_05_pins` | Solder bridges and stuck pins: the 59 pins with nothing on them here (the GPIO header's, those going nowhere, and the MCU connector's that the main board leaves open or runs only to an empty port), each driven against all the others. Then the status and fault LEDs | Answer 2 questions about the LEDs |
| `test_06_fdcan` | FDCAN1 in internal loopback at motor.cpp's 1 Mbps / 5 Mbps timing: 3 x 3,000 frames (classic, FD, FD with bit rate switching), and that the 5 Mbps data phase really runs | |
| `test_07_pwm` | The lasers' PWM on PB14 (TIM15) at 25 kHz: frequency and duty at 25, 50, and 75%, steady high at 100%, steady low when off | |
| `test_08_usb_cdc` | The board's USB-C as a USB serial port: enumeration, a 64 KB echo checked byte for byte, the USB clock trimmed by the host | Plug the MCU board's USB-C into the computer |

`test_05` leaves out the 14 pins the main board's circuits hold (transceivers, pull-ups and pull-downs, the buttons' capacitors, PGOOD): tier 1 checks those. `test_07`'s PWM also drives the lasers' switch (Q4), so keep the Laser port empty.

## Tier 1 tests

The MCU board seated on the main board, the main board powered on its Battery IN connector from a bench supply at about 26 V (the 7S battery's range is 21 to 29.4 V, the PMM35's wall supply 19 to 24 V), and the ST-LINK on the MCU board. Nothing plugged into the main board's ports. `test_14` and `test_15` also need a multimeter on the RS485 test points. About 1.5 min (`test_12` leaves the IMUs' FIFOs unread for 20 s), plus a few seconds for each of their questions.

| Test | What it checks | Needs you to |
|---|---|---|
| `test_10_board_signals` | Each main-board signal's idle level: the enables', laser's, and RS485 driver enable's 10k pull-downs (R26, R17, R30, R19), the buttons' 0.1 uF filter capacitors (timed charging), the 12 hinge inputs and PMM_RST free of shorts, the 5 V buck's PGOOD, the CAN transceiver driving RXD. **The test expects R19 (pull-down on PD4), but the assembled boards have R20 (pull-up) instead, so its pull-down check should fail on them** | |
| `test_11_i2c3_bus` | I2C3's pull-ups (R16, R22, 22k) and rise times, its clock from TIMINGR (at most 50 kHz, for the pull-ups' slow edges), a scan that finds the two IMUs and nothing else, and a hung bus (SCL held low): Wire must give up after `platformio.ini`'s `I2C_TIMEOUT_TICK` (30 ms), well inside the moteus's watchdog, and work again once restarted | |
| `test_12_imus` | Both LSM6DSV16X IMUs set up as `sensing.cpp` does: WHO_AM_I, the game rotation vector, 1 g at rest, the gyro's offset, no failed reads. Then the FIFO backlog that `sensing.cpp` empties after a state that doesn't read the IMUs: its 30 Hz build-up, draining's cost a sample, emptying it unread (bypass, then stream mode) and a fresh game rotation vector within 200 ms, and the level of a full FIFO (20 s unread) within 511 | Leave the board still |
| `test_13_can_transceiver` | FDCAN1 through the CAN transceiver (U8) and back at 1 Mbps / 5 Mbps: with no other node every frame should reach the acknowledge slot intact, and none should in standby (PD3) | |
| `test_14_rs485_transceiver` | The screens' RS485 link up to the bus: USART2 and hardware DE as `screens.cpp` sets them up, one of its frames traced on TX (PD5) and DE (PD4) (bit time, DE high around the frame), then the transceiver (U7) driving A/B from GPIO. U7's DE and /RE are tied, so it can't read its own frames back | Read A - B on a multimeter (red on the RS485_A test point, black on RS485_B) and answer 3 questions |
| `test_15_rs485_drive` | The screens' RS485 transmit path on its own, without USART2: PD4 and PD5 held as plain outputs so U7 (THVD1439) drives the bus to each level and stays there. Driver off: A minus B about 0 V. Driver on, D low: negative. D high: positive. Checks PD4 to U7's DE, PD5 to its D, U7, and the bus on the RS485 ports. A quicker repeat of `test_14`'s last step | A multimeter on DC volts, red on the RS485_A test point, black on RS485_B. Answer 3 questions about what it reads |

## Tier 2 tests

Powered as for tier 1. Each test needs only the device it tests; `run_bench.py` says which before it starts (see each test's `// Needs:` line). The tier takes about 14 min, mostly answering questions and swapping hardware, plus `test_26`'s 3 min soak.

| Test | What it checks | Needs you to |
|---|---|---|
| `test_20_buttons` | The Go and Stop buttons through `HMI.cpp`: each LED lights only while enabled, a held button reads only while enabled, and HMI's readers see a release of each and both held | Answer 5 questions, hold and press the buttons |
| `test_21_lasers` | `HMI::enable_lasers()` and `disable_lasers()`, then a second enable | Answer 4 questions |
| `test_22_moteus` | `motor.cpp` with the real moteus: the startup stop, 5 s of the 100 Hz command loop (a reply to every command, position mode, holding still, no CAN errors), and the moteus's watchdog tripping when the loop stalls and `motor.cpp` recovering from it. The motor is energized but doesn't move | |
| `test_23_screens` | Both screens through `HMI.cpp`: the pings, every image and audio prompt in `HMI.h` on both SD cards, a missing image reported as `ERROR_UNKNOWN_IMAGE`. Each screen on its own (its card holds its side's images, its LCD, speaker, and RS485) is the screens' own tests, `Smart Screen Code/tests/README_TESTING.md`: run those first. With `--screen 1` or `2`, that screen alone (see Running) | Answer 6 questions about what the screens show and play, one about each screen showing its own side's images |
| `test_24_pmm` | The PMM35 and battery through `pmm.cpp` and `sensing.cpp`: `pmm::init()`, every status value, the battery check, and the wall flag following the wall supply | Unplug the PMM's wall supply and plug it back in |
| `test_25_full_startup` | Everything together: `main.cpp`'s INIT_STARTUP in its order, then I2C3's clock timed on SCL (10 to 50 kHz), then 15 s of its loop in WAIT with the per-tick checks and the IMUs read every tick (so they share I2C3 with the PMM as during CPR). No errors, and every tick's work done within its 50 ms | Plug in everything |
| `test_26_i2c3_soak` | Checks first that each IMU answers its WHO_AM_I (the IMU library's set-up reports OK whatever Wire returns). Then the IMUs read over I2C3 as `sensing.cpp` reads them, for 90 s with `pmm.cpp` polling the PMM35 and 90 s without, checking every one of Wire's results. Counts failed transactions by the I2C peripheral's error bits (lost arbitration, bus error, NACK, timeout; recorded, not judged: the PMM35 and the battery are bus masters too). A stuck bus is traced (which line is held low) and freed by waiting out the SMBus 35 ms timeout, then by restarting Wire; one neither frees fails it, as does bad data from transactions Wire called fine (NaN or too-long game rotation vectors, wrong FIFO tags, an accelerometer far from 1 g). Failures are printed up to 5 of each kind a phase. For `test_25`'s NaN tilt from U6. While `platformio.ini` sets `SKIP_IMUS` it leaves both IMUs out, as the firmware does: the polled phase soaks the PMM's SMBus alone and the unpolled one is ignored | Plug in the PMM35 with its battery and wall supply. Leave the board still |
| `test_27_air_descent` | The zeroing descent in air, as `main.cpp` runs it, from the top of the ball screw to its travel limit, recording every moteus reply. In air the chest contact detection must never trip: any contact found is counted and the descent goes on, so the trace covers the whole travel. Then the motor current, taken as the detection takes it (signed in the push-down direction, `sensing::push_current_a()`), against `sensing.h`'s `CONTACT_*` constants (the baseline over one motor revolution, the largest rise of the `CONTACT_AVERAGE_REPLIES` average held for `CONTACT_SPIKE_SAMPLES` averages, the margin to `CONTACT_THRESHOLD_A`), the plunger back to the top, and the trace saved as its own CSV for tuning. **The plunger moves** about 18 cm down and back | Clear the space under the plunger and start it at the top. Leave the board still. Answer 2 questions: whether it's clear, and whether it went down as far as the firmware says and came back |
| `test_28_zeroing_contact` | The zeroing descent onto an object, as `main.cpp` runs it, and nothing after it (no compressions). Contact has to be found on the object: not in air before it (`contact_in_air`), and soon after the plunger touches it (`past_touch_mm`, `pressed_s`). If the plunger presses on the object for 0.5 s without contact, the test stops the descent itself (`stalled_without_contact`: the current at the 50 N zeroing cap can't reach `CONTACT_THRESHOLD_A` above baseline). When the descent stops, a moteus stop replaces the hold `zeroing()` sets, which would push to the moteus's own position, run on below the object, at the full force cap. Then the plunger back to the top, and the trace saved as its own CSV, with a `stopping` column for the replies after the descent. **The plunger moves** down at 2 cm/s until it finds the object (at most about 18 cm), presses on it with up to 50 N, and comes back | Put a firm object under the plunger (a block, foam, the manikin), its top 3 to 17 cm below it, nothing else under it. Start the plunger at the top. Leave the board still. Answer 2 questions: whether the object is placed, and whether the plunger stopped as it touched it |

## Running

From `Beta Device Code/STM32 Code/`:

```bash
python tests/host/run_bench.py --list                    # the tests, by tier
python tests/host/run_bench.py --tier 0                  # every tier 0 test
python tests/host/run_bench.py --only test_00_identity   # one test (or several, comma-separated)
python tests/host/run_bench.py --tier 0 --port /dev/cu.usbmodem14203   # if it can't pick the ST-LINK's port
python tests/host/run_bench.py --tier 2                  # pauses before each test for its hardware
python tests/host/run_bench.py --only test_23_screens --screen 1   # talk to smart screen 1 only, both plugged in
```

`--screen 1` or `--screen 2` runs the screen tests (`test_23_screens`, `test_25_full_startup`) talking to that smart screen only, for when the other can't answer yet (not flashed, or its card not loaded). **Keep both screens plugged into the RS485 ports anyway:** each screen carries one of the bus's two 120 Ohm terminators (R27 on the main board is DNP), so with one unplugged the bus has only one. The other screen only has to be connected, not answering. It builds every test with `-D BENCH_SCREEN=<n>` (through `PLATFORMIO_BUILD_FLAGS`), and those tests call `screens::use_only(n)`: the firmware pings and commands that screen only. `test_23` then asks about that screen, and skips the pair's checks (both cards' prompts the same length). The results CSV gets a `setting,screen` row, and `test_23` a `screens_in_use` metric, so a one-screen run isn't mistaken for a two-screen one. Switching `--screen` on or off rebuilds everything once. Without it, both screens, as before.

`--list` also shows what each tier 1 and 2 test, and `test_08`, needs plugged in.

For each test, `run_bench.py` builds and flashes it, starts it, asks you any yes/no questions it has (e.g. "is the green LED blinking?"), and judges its measurements against `tests/host/limits.csv`. At the end it prints a summary and writes:

- `tests/host/results/<board uid>_<date>-<time>.csv`: every result and measurement, with the board's unique ID and the git commit. They stay on this computer: `tests/host/results/` is in the repo's `.gitignore`.
- `tests/host/results/<board uid>_<date>-<time>_<test>_trace.csv`: a test's trace, from its `TRACE` lines (`test_27_air_descent`'s and `test_28_zeroing_contact`'s every moteus reply).
- `tests/host/results/logs/`: each test's build output and raw serial log (gitignored).

It exits 0 if everything passed, 1 if anything failed.

Tests that don't ask questions also run under plain PlatformIO, without the limits or the record: `pio test -e real_hw_t0`. A bare `pio test` (the default `mcu` env) runs nothing. `pio test -e native` runs the unit tests instead (see [native/README.md](native/README.md)).

## Reading a failure

| `run_bench.py` says | Meaning |
|---|---|
| `FAIL: <test>: <message>` | A Unity assert failed on the board. The message says what was expected. |
| `FAIL: <metric> = <value>, limits ...` | A measurement is outside `limits.csv`. |
| `HARDFAULT: ...` | The test crashed. It names the reason (from the fault status registers) and the address of the faulting instruction. `arm-none-eabi-addr2line -e .pio/build/<env>/firmware.elf <pc>` gives the source line. Under `pio debug`, break on `bench_hard_fault`, or build with `-D BENCH_BKPT_ON_FAULT` to stop there by itself. |
| `HAL_ERROR: Error_Handler() called from <file>,<line>` | HAL setup failed, e.g. `system_clock.cpp` when the 8 MHz crystal doesn't start. |
| `the board's previous boot ended in a fault` | This test crashed on an earlier boot of its own (the details are kept in the RTC backup registers across the reset). A crash record found on a test's *first* boot is from before it was flashed (an earlier test or run): that's reported as a `note`, not a failure. A power cycle clears the record. |
| `flash CRC: board ..., firmware ...` | The flash doesn't hold what was programmed: a flash or programming fault. Reflash and rerun `test_03_memory`. |
| `no USB serial port from the board` | `test_08`: the MCU board's USB-C isn't plugged into this computer, or the board didn't enumerate. |
| `build/flash failed` with `target voltage may be too low` | The board isn't powered. See Power in Setup: USB-C doesn't power it. |
| `no output from the board after flashing` | Nothing came back at all: power, the ST-LINK cable, or the clock (it's set up before anything prints). |

After 3 faults in a row without a test finishing, the board stops resetting and repeats its fault report every second with the red LED blinking, until it's power-cycled.

## Writing a test

Make a folder `real_hw/t<N>_<tier name>/test_<NN>_<what>/` with a `test_main.cpp`:

```cpp
#include <Arduino.h>
#include <unity.h>

#include "bench.h"

void test_something() {
    const float vdda_v = 3.3f;  // measure something
    bench::metric("vdda_v", vdda_v, "V");     // judged by limits.csv
    TEST_ASSERT_TRUE_MESSAGE(vdda_v > 0.0f, "no supply");  // a hard fact, checked on the board
}

void setup() {
    bench::begin("test_NN_what");  // the folder name
    UNITY_BEGIN();
    RUN_TEST(test_something);
    UNITY_END();
    bench::end();
}

void loop() {}
```

- **Asserts or limits?** Use Unity asserts for facts that are simply right or wrong (a chip ID, a frame that came back). Print numbers with `bench::metric()` and put their pass range in `limits.csv`, so it can be tuned without reflashing. A metric with no row in `limits.csv` is recorded but not judged, which is the way to collect a baseline before choosing a limit.
- **What it needs plugged in** (tier 1 and up): a paragraph in the header comment starting `// Needs:`, ended by a blank `//` line, e.g. `// Needs: the moteus on the CAN-FD port, powered.` Name connectors by what they're for, as the boards label them (the PMM port, the CAN-FD port), not by reference (J11). `run_bench.py` shows it and waits before the test runs. List only what this test uses, so the operator plugs in nothing else.
- **Questions for the operator:** `bench::prompt_yes_no("id", "Is the red LED on?", 60000, answer)` returns false if nobody answered (e.g. under plain `pio test`).
- **Tests that reset the board** (watchdog, faults): keep the phase in `bench::keep_read()` / `keep_write()`, which survive a reset but not a power cycle. Call `bench::expect_fault()` before faulting on purpose, and read the record on the next boot with `bench::last_fault()` (see `test_04_faults`). `run_bench.py` sends the start byte on every boot.
- **Clocks:** `bench::measure_tim16_input_hz()` times an internal clock (LSI, HSE/32, MCO) against the crystal; `bench::measure_lsi_hz()` for the watchdog's clock.
- **Timing:** `bench::cycles()` and `bench::cycles_to_us()` use the core's cycle counter.
- Everything the board prints is one line per message. The formats are listed at the top of `lib/bench/bench.h`.

## How it fits together

| File | What it does |
|---|---|
| `platformio.ini` (`[env:real_hw_t0]`, `[env:real_hw_t0_usb]`, `[env:real_hw]`, `[bench]`) | The test builds. `[bench]` force-includes `lib/bench/bench_error.h`, so the core's `Error_Handler()` (an endless loop, since the core is built with `NDEBUG`) reports and resets instead. |
| `tests/unity_config.{h,cpp}` | Unity prints to `Serial`, the ST-LINK's virtual COM port. PlatformIO compiles these into every test. In the native unit tests they fall back to Unity's default, stdout. |
| `lib/bench/` | Shared by every test: the start handshake, `METRIC` and `PROMPT` lines, the cycle counter, the board's ID and reset cause, words kept across a reset, and the HardFault and `Error_Handler()` replacements. |
| `tests/host/run_bench.py` | Flashes and runs the tests, answers prompts, judges metrics, writes the results. Pauses before each tier 1 and 2 test, and `test_08`, for its hardware (its `// Needs:` paragraph). Also checks `test_03`'s flash CRC against the flashed firmware and runs `test_08`'s USB echo. |
| `tests/host/limits.csv` | Pass ranges for the metrics. |
