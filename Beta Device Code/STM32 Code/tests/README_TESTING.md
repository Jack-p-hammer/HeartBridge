# STM32 real-hardware tests

> The unit tests, the port of the Pi's pytest suite, are separate: they run on this computer against fake hardware, with no board (`pio test -e native`). See [native/README.md](native/README.md). This file is only about the real-hardware tests.

These tests run on the MCU board itself, flashed over the ST-LINK. Each test is a small firmware image that checks one part of the hardware, prints its measurements, and reports pass or fail. There are no fakes here: if a test passes, that part of the board works.

## Tiers

Each tier needs the one before it to pass on the same board.

| Tier | Folder | What's plugged in | PlatformIO env | Status |
|---|---|---|---|---|
| 0 | `real_hw/t0_mcu/` | The bare MCU board, powered through J2, and the ST-LINK | `real_hw_t0` (`real_hw_t0_usb` for `test_08`) | `test_00` to `test_08` written, not yet run on hardware |
| 1 | `real_hw/t1_mainboard/` | The MCU board on the main board, nothing external | `real_hw` | not started |
| 2 | `real_hw/t2_system/` | Full system: moteus, both screens, PMM | `real_hw` | not started |

`real_hw_t0` builds only `src/system_clock.cpp` from the firmware, so tier 0 still works when the rest of the firmware is broken. `real_hw` builds all of `src/` except `main.cpp`, so tier 1 and 2 tests can call the firmware's modules (`motor`, `sensing`, `HMI`, `screens`, `pmm`) from their own `setup()`.

## Setup

- An STLINK-V3 on the MCU board's DEBUG1 connector (14-pin 1.27 mm STDC14 cable). It flashes the board and carries the console (its virtual COM port).
- **Power for the MCU board.** The ST-LINK doesn't power it, and neither does its USB-C port: USB VBUS only goes to the protection diode D1. The board's 3.3 V regulator runs from J2's +5 V (pins 2 and 4). Either seat the MCU board on the main board and power that, or, for a bare board, feed 5 V from a bench supply (current limit about 100 mA) into J2 pin 2, with ground on J2 pin 6. The green LED1 lights when the 3.3 V rail is up.
- PlatformIO. The first build downloads the toolchain and libraries (a few minutes).
- pyserial for `run_bench.py`. PlatformIO's own Python already has it, so the simplest is to run the script with `~/.platformio/penv/bin/python` (on Windows, `%USERPROFILE%\.platformio\penv\Scripts\python`).

## Tier 0 tests

The bare MCU board: powered through J2 (see Setup), nothing else on J2 or J3. `test_08` also needs the board's USB-C plugged into the computer. The whole tier takes about 4 min, plus a few seconds for each question.

| Test | What it checks | Needs you to |
|---|---|---|
| `test_00_identity` | Chip family, flash size, package, option bytes (readout protection, BOOT0 from the button, software watchdog) | |
| `test_01_clocks` | 170 MHz from the PLL and the 8 MHz crystal, bus and peripheral clocks, the crystal's restart time, the internal 16 MHz and 32 kHz oscillators measured against the crystal (HSI16 is on PA8, J2 pin 11, at 1 MHz while it runs) | |
| `test_02_power_adc` | The 3.3 V rail from the internal reference, the same rail through VBAT (pin 6), ADC noise, the die temperature | |
| `test_03_memory` | All free RAM (data bus, address and March C- tests), and a CRC of the flash checked against the firmware that was flashed | |
| `test_04_faults` | The independent watchdog (reloads keep it quiet, its timeout matches the LSI) and a deliberate HardFault and its record. Resets the board twice on purpose: run it with `run_bench.py` only | |
| `test_05_pins` | Solder bridges and stuck pins: 73 pins that go only to J2, J3 or nowhere, each driven against all the others. Then the status and fault LEDs | Answer 2 questions about the LEDs |
| `test_06_fdcan` | FDCAN1 in internal loopback at motor.cpp's 1 Mbps / 5 Mbps timing: 3 x 3,000 frames (classic, FD, FD with bit rate switching), and that the 5 Mbps data phase really runs | |
| `test_07_pwm` | The lasers' PWM on PB14 (TIM15) at 25 kHz: frequency and duty at 25, 50 and 75%, steady high at 100%, steady low when off | |
| `test_08_usb_cdc` | The board's USB-C as a USB serial port: enumeration, a 64 KB echo checked byte for byte, the USB clock trimmed by the host | Plug the MCU board's USB-C into the computer |

`test_05` and `test_07` must run on the bare board: on the main board, J2's pins carry the main board's circuits (test_05 would report them as shorts) and PB14 drives the lasers.

## Running

From `Beta Device Code/STM32 Code/`:

```bash
python tests/host/run_bench.py --list                    # the tests, by tier
python tests/host/run_bench.py --tier 0                  # every tier 0 test
python tests/host/run_bench.py --only test_00_identity   # one test (or several, comma-separated)
python tests/host/run_bench.py --tier 0 --port /dev/cu.usbmodem14203   # if it can't pick the ST-LINK's port
```

For each test, `run_bench.py` builds and flashes it, starts it, asks you any yes/no questions it has (e.g. "is the green LED blinking?"), and judges its measurements against `tests/host/limits.csv`. At the end it prints a summary and writes:

- `tests/host/results/<board uid>_<date>-<time>.csv`: every result and measurement, with the board's unique ID and the git commit. Commit these: they're the board's test record.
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
| `tests/host/run_bench.py` | Flashes and runs the tests, answers prompts, judges metrics, writes the results. Also checks `test_03`'s flash CRC against the flashed firmware and runs `test_08`'s USB echo. |
| `tests/host/limits.csv` | Pass ranges for the metrics. |
