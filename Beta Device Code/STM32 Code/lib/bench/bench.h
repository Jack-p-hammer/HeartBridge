// bench.h
// Shared helpers for the real-hardware tests (tests/real_hw/), the bench's side of tests/host/run_bench.py.
//
// Every line a test prints is one of these, so run_bench.py can read it back (see tests/README_TESTING.md):
//   BENCH,READY,<test>                       waiting for run_bench.py's start byte, see begin()
//   BENCH,BOOT,<test>,<uid>,<reset flags>    the board and why it last reset
//   BENCH,LASTFAULT,...                      the previous boot ended in a HardFault or HAL error, see below
//   BENCH,EXPECT_FAULT,<test>                the test is about to fault on purpose, see expect_fault()
//   BENCH,USB_WAIT,<test>                    run_bench.py should open the board's USB serial port and echo test it
//   METRIC,<test>,<name>,<value>,<unit>      one measurement, judged against tests/host/limits.csv
//   PROMPT,<test>,<id>,<question>            a yes/no question for the operator, see prompt_yes_no()
//   TRACE,<test>,<field>,<field>,...         one row of a test's trace, saved by run_bench.py to its own CSV. The
//                                            first is the header. Printed by the test itself (see test_27_air_descent)
//   BENCH,DONE,<test>                        the test finished, see end()
// plus Unity's own result lines (file:line:name:PASS / FAIL:message).
//
// Faults: linking this library replaces the core's HardFault handler and _Error_Handler(), which both loop forever
// without a word. Instead they print a BENCH,FAULT or BENCH,HAL_ERROR line straight to USART1 (the ST-LINK's virtual
// COM port), keep it in the RTC backup registers, and reset. The next boot reports it as BENCH,LASTFAULT. Under
// `pio debug`, break on bench_hard_fault(), or build with -D BENCH_BKPT_ON_FAULT to stop there by itself.
#pragma once

#include <Arduino.h>

// The console. Serial is USART1, the ST-LINK's virtual COM port, in every test build but the USB one, where Serial is
// the USB port and USART1 is Serial1 (see [env:real_hw_t0_usb] in platformio.ini)
#ifndef BENCH_SERIAL
#define BENCH_SERIAL Serial
#endif

namespace bench {

constexpr uint32_t CONSOLE_BAUD = 115200;     // must match monitor_speed in platformio.ini
constexpr uint32_t HOST_WAIT_MS = 5000;       // begin() waits this long for run_bench.py's start byte
constexpr char HOST_START_BYTE = 'S';         // sent by run_bench.py once it's listening
constexpr int KEEP_WORDS = 16;                // words kept across a reset for tests, see keep_read()

// Start the console and wait up to HOST_WAIT_MS for run_bench.py's start byte, printing BENCH,READY while waiting.
// Then print BENCH,BOOT, and BENCH,LASTFAULT if the previous boot ended in a fault. Call first in setup().
// Without run_bench.py (plain `pio test`), the wait times out and the test runs anyway.
//   test_name: the test's folder name, e.g. "test_00_identity", used in every line this library prints
void begin(const char* test_name);

// Print BENCH,DONE and wait for the console to drain. Call last in setup(), after UNITY_END()
void end();

// Start the console if it isn't yet. Safe to call more than once (unity_config.cpp calls it too)
void console_begin();

// Print one measurement: METRIC,<test>,<name>,<value>,<unit>. name has no commas or spaces, e.g. "vdda_v"
void metric(const char* name, double value, const char* unit);

// Print an informational line: INFO,<test>,<message>, printf-style
void info(const char* format, ...) __attribute__((format(printf, 1, 2)));

// Ask the operator a yes/no question through run_bench.py: prints PROMPT,<test>,<id>,<question> and waits for 'y' or
// 'n'. Returns true and sets answer if they replied within timeout_ms, false if not (e.g. under plain `pio test`).
//   id: short name for the question, no commas, e.g. "status_led"
bool prompt_yes_no(const char* id, const char* question, uint32_t timeout_ms, bool& answer);

// --- Timing: the Cortex-M4 cycle counter (DWT), started by begin() ---
uint32_t cycles();                    // core clock cycles, wraps every ~25 s at 170 MHz
float cycles_to_us(uint32_t cycles);  // a difference of cycles() in microseconds

// --- The board ---
// The 96-bit unique ID as 24 hex digits, e.g. "0034002B3133510637363832". Names the board in run_bench.py's results
const char* uid();
// Why the board last reset, as the RCC_CSR flags joined with '|', e.g. "PIN" or "IWDG|PIN". Read once by begin(),
// which then clears them, so a test that resets the board sees the flags of that reset on its next boot
const char* reset_flags();
uint32_t reset_flags_raw();  // the RCC_CSR value begin() read, for tests that check one flag

// --- Faults ---
// The previous boot's HardFault or HAL error, as begin() found it in the backup registers (before clearing them)
struct LastFault {
    bool present = false;
    bool hard_fault = false;  // a HardFault (pc..mmfar set), otherwise a HAL error (file, line set)
    uint32_t pc = 0;          // the faulting instruction
    uint32_t lr = 0;
    uint32_t psr = 0;
    uint32_t cfsr = 0;        // why: SCB->CFSR's bus, memory and usage fault bits
    uint32_t hfsr = 0;
    uint32_t bfar = 0;        // the bad address, when CFSR's BFARVALID is set
    uint32_t mmfar = 0;
    uint32_t line = 0;
    char file[17] = "";
};
const LastFault& last_fault();

// Print BENCH,EXPECT_FAULT before faulting on purpose, so run_bench.py records the fault (and the next boot's
// BENCH,LASTFAULT) instead of failing the test on it
void expect_fault();

// --- Clocks ---
// The frequency of an internal clock routed to TIM16's input 1, timed by TIM16 itself, which runs from the PLL and so
// from the 8 MHz crystal. Measures over `captures` captures of 8 periods each, with interrupts off. 0 if the clock
// never showed up.
//   ti1_source: LL_TIM_TIM16_TI1_RMP_LSI, LL_TIM_TIM16_TI1_RMP_HSE_32 or LL_TIM_TIM16_TI1_RMP_MCO
float measure_tim16_input_hz(uint32_t ti1_source, int captures);
// The internal 32 kHz oscillator (LSI), which clocks the independent watchdog. Starts it if it's off
float measure_lsi_hz();

// --- Words kept across a reset (not across a power cycle), for tests that run over more than one boot ---
// In the RTC backup registers 0 to KEEP_WORDS - 1. Out-of-range indexes read 0 and are ignored on write
uint32_t keep_read(int index);
void keep_write(int index, uint32_t value);
void keep_clear();  // zero all KEEP_WORDS, e.g. when a multi-boot test finishes

}  // namespace bench
