# Smart screen real-hardware tests

> The unit tests are separate: they run on this computer against fake ESP-IDF drivers, with no board (`pio test -e native`). See [native/README.md](native/README.md). This file is only about the real-hardware tests.

These tests run on one screen board (Waveshare ESP32-P4-WIFI6-Touch-LCD-7B), flashed through its "USB to UART" USB-C port. Each test is a small firmware image with its own `app_main()` that checks one part of the board, prints its measurements, and reports pass or fail. They work the same way as the main board's tests (`STM32 Code/tests/README_TESTING.md`): the same tiers, line formats, `limits.csv`, results, and pauses for hardware, with their own copy of `run_bench.py`.

## Tiers

Each tier needs the one before it to pass on the same board.

| Tier | Folder | What's plugged in | Status |
|---|---|---|---|
| 0 | `real_hw/t0_chip/` | The board alone, on USB | All passed (2026-12-11) |
| 1 | `real_hw/t1_board/` | The board with its own LCD and SD card, on USB. Nothing on its RS485 or speaker connectors | All passed (2026-12-11) |
| 2 | `real_hw/t2_system/` | The screen's outside connections, one at a time: the speaker, then RS485 | `test_20` passed (2026-12-11). `test_21`: no recorded run |

The statuses come from the bench logs (`tests/host/results/logs/`) up to 2026-12-11, before later firmware changes. A run on another computer may be missing from them.

A screen's only outside connections are its RS485 line and power from the main board, and its speaker; everything else (LCD, SD card, codec, transceiver) is on the board or in the screen. So most tests are tier 1. Every tier builds with `[env:real_hw]`, as the screen at address 1, with all of `src/`, so tests call the firmware's modules (`board`, `display`, `audio`, `bus`). The test's `app_main()` replaces `main.cpp`'s.

The two screens aren't the same: the one facing the buttons shows `src/images/`, the other `src/images/noButtonSide/`, under the same file names (see SD card in [../README.md](../README.md)). The boards are interchangeable; the SD card makes the side. `test_11_sd_files` checks which side's images a card holds and has the operator confirm the screen faces that way. Test each screen with its own card in.

Both screens together with the main board are the main board's `test_23_screens`.

## Setup

- The board's **"USB to UART"** USB-C into this computer (its CH343 USB-UART, not the other USB-C, "USB1.1 FS"). It powers the board, flashes it, and carries the console.
- PlatformIO, set up for this project (see [../README.md](../README.md)). The first test build compiles ESP-IDF (several minutes); later tests reuse it.
- pyserial for `run_bench.py`: PlatformIO's own Python has it (`%USERPROFILE%\.platformio\penv\Scripts\python` on Windows).
- For tier 1 and 2: the screen's SD card, loaded with its side's files.
- For `test_21_rs485`: a USB-RS485 adapter (as for `scripts/screen_test.py`), A to A, B to B, GND to GND on the screen's RS485 connector.

From tier 1 on, `run_bench.py` pauses before each test, shows what that test needs plugged in, and waits for Enter.

## Tier 0 tests

The board alone, on USB. About 2 min, after the first build.

| Test | What it checks | Needs you to |
|---|---|---|
| `test_00_identity` | An ESP32-P4 rev 3.x with two cores, the flash's size and ID, 32 MB of PSRAM, the CPU and crystal clocks | |
| `test_01_memory` | Every word of free PSRAM and of the biggest internal RAM block (address patterns, then their inverse), PSRAM speed | |
| `test_02_flash` | The running image passes ESP-IDF's own checksum and SHA-256 check, how full its partition is, flash read speed | |

## Tier 1 tests

The board with its LCD and SD card, on USB, nothing on the RS485 or speaker connectors. About 6 min, mostly looking at the screen.

| Test | What it checks | Needs you to |
|---|---|---|
| `test_10_sd_card` | The card mounts as the firmware mounts it, has `images/` and `audio/`, and reads every image fast enough for an `IMG` reply | |
| `test_11_sd_files` | Each file's size and CRC-32, checked by `run_bench.py` against `src/`: every image is one side's and every prompt is there and unchanged | Confirm which way the screen faces |
| `test_12_i2c_bus` | The I2C bus's pull-ups, and the ES8311 codec and ES7210 ADC answering on it | |
| `test_13_codec` | The ES8311's chip ID, and `audio::init()` starting I2S, the codec, and the amplifier | |
| `test_14_audio` | Every prompt on the card plays to its end through `audio::play()` and `audio::update()`, which never holds up the loop; a missing prompt is `NOFILE`. No speaker needed | |
| `test_15_lcd` | The LCD and backlight as `board::init_lcd()` starts them: solid colours, a one-pixel border, the backlight dimming | Answer 7 questions about the screen |
| `test_16_images` | Every image on the card through `display::show_image()` (the JPEG decoder) within the MCU's 500 ms, the timer, the voltage, and an error code drawn over them, a missing image is `NOFILE` | Answer 4 questions about the screen |
| `test_17_rs485_uart` | The RS485 UART and transceiver with nothing on the bus: a quiet bus stays quiet, and 4,096 bytes go out at 115200 baud without the board hearing them (its auto-direction transceiver turns its receiver off while it sends) | |

## Tier 2 tests

| Test | What it checks | Needs you to |
|---|---|---|
| `test_20_speaker` | Every prompt through the amplifier and speaker, one looping with its gap, and silence once stopped | Plug in the speaker, listen, answer 3 questions |
| `test_21_rs485` | The firmware's own start-up and loop, with `run_bench.py` as the main board through a USB-RS485 adapter: `scripts/screen_test.py`'s selftest (every command, the errors, the frames to ignore, a repeated SEQ, every reply within 500 ms) | Plug in the adapter; watch and listen. If there's more than one other serial port, say which is the adapter |

## Running

From `Beta Device Code/Smart Screen Code/`:

```bash
python tests/host/run_bench.py --list                    # the tests, by tier, and what each needs plugged in
python tests/host/run_bench.py --tier 0                  # every tier 0 test
python tests/host/run_bench.py --only test_11_sd_files   # one test (or several, comma-separated)
python tests/host/run_bench.py --tier 1 --port COM7      # if it can't pick the board's port
```

For each test, `run_bench.py` builds it, closes the console port while esptool flashes it through that port, then opens it again and resets the board (through the port's RTS line, as esptool does) so it sees the test from its first line. Then it starts the test, asks you its yes/no questions, and judges its measurements against `tests/host/limits.csv`. It writes:

- `tests/host/results/<board MAC>_<date>-<time>.csv`: every result, measurement, and check, with the board's MAC address and the git commit. They stay on this computer: `tests/host/results/` is in the repo's `.gitignore`.
- `tests/host/results/logs/`: each test's build output and raw serial log, with ESP-IDF's own log lines (gitignored).

It exits 0 if everything passed, 1 if anything failed.

## Reading a failure

| `run_bench.py` says | Meaning |
|---|---|
| `FAIL: <test>: <message>` | A Unity assert failed on the board. The message says what was expected. |
| `FAIL: <metric> = <value>, limits ...` | A measurement is outside `limits.csv`. |
| `FAIL: images/<name>: ...` or `audio/<name>: ...` | `test_11`: a file is missing from the card or isn't the project's copy. Recopy it from `src/`. |
| `FAIL: the card doesn't hold one side's images` | `test_11`: the card mixes the two sides' images. Recopy `images/` from one side's folder. |
| `PANIC: Guru Meditation Error ...` | The test crashed. The log has ESP-IDF's whole report; `pio device monitor` decodes its backtrace (the `esp32_exception_decoder` filter). |
| `the board's previous boot ended in a fault` | The board reset itself from a panic or a watchdog during the test, and started the test again. |
| `build/flash failed` with `Failed to connect` | esptool couldn't reach the chip: the cable is in the wrong port, or hold BOOT, press RESET, release BOOT, and run again. |
| `no output after flashing` | Nothing came back: the board's power, or the flash didn't finish. |

## Writing a test

Make a folder `real_hw/t<N>_<tier name>/test_<NN>_<what>/` with a `test_main.cpp`:

```cpp
// test_NN_what
// What it checks.
//
// Needs: the screen board, its "USB to UART" USB-C to this computer
//
#include <unity.h>

#include "bench.h"

void setUp() {}
void tearDown() {}

void test_something() {
    const double psram_mb = 32;                  // measure something
    bench::metric("psram_mb", psram_mb, "MB");    // judged by limits.csv
    TEST_ASSERT_TRUE_MESSAGE(psram_mb > 0, "no PSRAM");  // a hard fact, checked on the board
}

extern "C" void app_main(void) {
    bench::begin("test_NN_what");  // the folder name
    UNITY_BEGIN();
    RUN_TEST(test_something);
    UNITY_END();
    bench::end();
}
```

- **Asserts or limits?** As on the main board: Unity asserts for facts, `bench::metric()` and `limits.csv` for numbers. A metric with no row in `limits.csv` is recorded but not judged.
- **What it needs plugged in:** the `// Needs:` paragraph, ended by a blank `//` line. `run_bench.py` shows it before tier 1 and 2 tests.
- **Questions for the operator:** `bench::prompt_yes_no("id", "Is the screen red?", 120000, answer)` returns false if nobody answered.
- **The host's part of a test:** `bench::announce("WHAT")` prints `BENCH,WHAT,<test>`, and `bench::host_sent('G')` says whether `run_bench.py` has answered. `run_bench.py` needs a branch for the new line (see `BENCH,RS485_WAIT`).
- **Files on the card:** `bench::file(path, bytes, crc32)` prints a `BENCH,FILE` line for `run_bench.py` to check against `src/`.
- **A line printed every few seconds** in anything long, so `run_bench.py` doesn't take 30 s of silence for a hung board (`bench::info()`).
- The line formats are listed at the top of `lib/bench/bench.h`.

## How it fits together

| File | What it does |
|---|---|
| `platformio.ini` (`[env:real_hw]`) | The test build: the screens' settings, `-D SCREEN_ADDRESS=1`, Unity. `[env:native]` skips `lib/bench`, and the screens' own builds skip the tests. |
| `lib/bench/` | Shared by every test: the start handshake, `METRIC`, `PROMPT`, `INFO`, and `BENCH,FILE` lines, the board's MAC and reset reason, the host's part of a test. |
| `tests/host/run_bench.py` | Flashes and runs the tests, answers prompts, judges metrics, writes the results. Checks `test_11`'s files against `src/`, and runs `test_21`'s selftest through the USB-RS485 adapter. |
| `tests/host/limits.csv` | Pass ranges for the metrics. |
| `scripts/screen_test.py` | The main board's part over RS485, used by `test_21` (and on its own, see [../README.md](../README.md)). |
