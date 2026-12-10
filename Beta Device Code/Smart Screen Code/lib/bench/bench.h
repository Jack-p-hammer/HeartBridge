// bench.h
// Shared helpers for the real-hardware tests (tests/real_hw/), the screen's side of tests/host/run_bench.py. The same
// lines as the main board's tests print (STM32 Code/lib/bench/bench.h), plus BENCH,FILE and BENCH,RS485_WAIT:
//   BENCH,READY,<test>                       waiting for run_bench.py's start byte, see begin()
//   BENCH,BOOT,<test>,<uid>,<reset reason>   the board (its MAC address) and why it last reset
//   BENCH,LASTFAULT,<test>,reset=<reason>    the previous boot ended in a panic or a watchdog reset
//   BENCH,FILE,<test>,<path>,<bytes>,<crc32> one file on the SD card, checked by run_bench.py, see file()
//   BENCH,RS485_WAIT,<test>                  run_bench.py should run its RS485 selftest, see announce()
//   METRIC,<test>,<name>,<value>,<unit>      one measurement, judged against tests/host/limits.csv
//   PROMPT,<test>,<id>,<question>            a yes/no question for the operator, see prompt_yes_no()
//   INFO,<test>,<message>                    shown by run_bench.py, judged by nothing
//   BENCH,DONE,<test>                        the test finished, see end()
// plus Unity's own result lines (file:line:name:PASS / FAIL:message). A panic prints ESP-IDF's "Guru Meditation
// Error" report, which run_bench.py fails the test on.
//
// The console is UART0, the board's "USB to UART" USB-C port (its CH343 USB-UART), the port esptool flashes through.
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace bench {

constexpr int CONSOLE_BAUD = 115200;       // must match monitor_speed in platformio.ini
constexpr uint32_t HOST_WAIT_MS = 5000;    // begin() waits this long for run_bench.py's start byte
constexpr char HOST_START_BYTE = 'S';      // sent by run_bench.py once it's listening

// Start the console and wait up to HOST_WAIT_MS for run_bench.py's start byte, printing BENCH,READY while waiting.
// Then print BENCH,BOOT, and BENCH,LASTFAULT if the previous boot ended in a panic or a watchdog. Call first in
// app_main(). Without run_bench.py (plain `pio test`), the wait times out and the test runs anyway.
//   test_name: the test's folder name, e.g. "test_00_identity", used in every line this library prints
void begin(const char* test_name);

// Print BENCH,DONE. Call last in app_main(), after UNITY_END()
void end();

// Print one measurement: METRIC,<test>,<name>,<value>,<unit>. name has no commas or spaces, e.g. "psram_mb"
void metric(const char* name, double value, const char* unit);

// Print an informational line: INFO,<test>,<message>, printf-style
void info(const char* format, ...) __attribute__((format(printf, 1, 2)));

// Print one file's size and CRC-32: BENCH,FILE,<test>,<path>,<bytes>,<crc32 as 8 hex digits>. run_bench.py compares
// it with the project's copy (src/images/, src/images/noButtonSide/, src/audio/). crc32 is zlib's CRC-32, as
// esp_rom_crc32_le(0, ...) works it out
void file(const char* path, uint32_t bytes, uint32_t crc32);

// Ask the operator a yes/no question through run_bench.py: prints PROMPT,<test>,<id>,<question> and waits for 'y' or
// 'n'. Returns true and sets answer if they replied within timeout_ms, false if not (e.g. under plain `pio test`).
//   id: short name for the question, no commas, e.g. "red_screen"
bool prompt_yes_no(const char* id, const char* question, uint32_t timeout_ms, bool& answer);

// Print BENCH,<what>,<test>: ask run_bench.py to do its part of the test, e.g. announce("RS485_WAIT"). It sends a byte
// on the console when it's done, see host_sent()
void announce(const char* what);

// Whether run_bench.py has sent this byte on the console since the last call. Doesn't wait: other bytes are dropped
bool host_sent(char byte);

// The board's base MAC address as 12 hex digits, e.g. "30EDA0E1F2A4". Names the board in run_bench.py's results
const char* uid();

// Why the chip last reset, e.g. "POWERON", "EXT", "PANIC", "TASK_WDT". Read by begin()
const char* reset_reason();

}  // namespace bench
