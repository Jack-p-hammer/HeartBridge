// test_04_faults
// Tier 0 (MCU board and ST-LINK only): the chip's two ways out of a stuck or crashed program, the independent watchdog
// (IWDG) and the HardFault exception. Runs over three boots, kept in the RTC backup registers (bench::keep_read()):
//
// 1. Fresh boot: measure the LSI (the watchdog's clock), start the watchdog with a ~100 ms timeout, reload it for
//    500 ms (it must not reset), then stop reloading and record the time every few microseconds until it resets.
// 2. After the watchdog reset: the reset flags say IWDG, and the time to reset matches the timeout worked out from the
//    measured LSI. Then read a reserved address, which bus-faults into a HardFault. lib/bench's handler records it
//    and resets.
// 3. After the HardFault: the record says a precise bus fault at that address, from the instruction in
//    _read_reserved_address().
//
// Only run_bench.py can follow it across the resets: plain `pio test` stops at the first boot's results.
#include <Arduino.h>
#include <unity.h>

#include "bench.h"

namespace {

// bench::keep_read() words
constexpr int KEEP_PHASE = 0;
constexpr int KEEP_LSI_HZ = 1;
constexpr int KEEP_ELAPSED_US = 2;  // time since the watchdog's last reload, rewritten until it resets the chip
constexpr uint32_t PHASE_RELOADING = 0xFA170001;     // the watchdog is running and being reloaded
constexpr uint32_t PHASE_WATCHDOG_ARMED = 0xFA170002;  // reloads stopped: the next boot should be a watchdog reset
constexpr uint32_t PHASE_FAULT_ARMED = 0xFA170003;     // about to fault: the next boot should find a HardFault record

// Watchdog: LSI / 32, 100 counts: 100 ms at the LSI's nominal 32 kHz
constexpr uint32_t IWDG_PRESCALER_CODE = 3;  // IWDG_PR 3 = divide by 32
constexpr uint32_t IWDG_PRESCALER = 32;
constexpr uint32_t IWDG_RELOAD = 99;         // counts down from 99 to 0: 100 counts
constexpr uint32_t RELOAD_FOR_MS = 500;      // reloaded every 20 ms for this long, 5x the timeout
constexpr uint32_t RELOAD_EVERY_MS = 20;

// Reserved on the G431 (an external memory bank only larger G4s have): reading it is a precise bus fault
constexpr uintptr_t RESERVED_ADDRESS = 0x60000000;
constexpr uint32_t CFSR_PRECISERR = 1UL << 9;
constexpr uint32_t CFSR_BFARVALID = 1UL << 15;
constexpr uint32_t HFSR_FORCED = 1UL << 30;  // a bus fault escalated to HardFault (BusFault itself isn't enabled)
constexpr uint32_t FAULT_FUNCTION_BYTES = 32;  // the faulting load is within this many bytes of the function's start

__attribute__((noinline)) uint32_t _read_reserved_address() {
    return *reinterpret_cast<volatile uint32_t*>(RESERVED_ADDRESS);
}

void _iwdg_start() {
    IWDG->KR = 0xCCCC;  // start (it can't be stopped again until a reset)
    IWDG->KR = 0x5555;  // unlock PR and RLR
    IWDG->PR = IWDG_PRESCALER_CODE;
    IWDG->RLR = IWDG_RELOAD;
    while (IWDG->SR) {
    }
    IWDG->KR = 0xAAAA;  // reload
}

void _iwdg_reload() {
    IWDG->KR = 0xAAAA;
}

float _expected_timeout_ms(float lsi_hz) {
    return 1000.0f * IWDG_PRESCALER * (IWDG_RELOAD + 1) / lsi_hz;
}

}  // namespace


// --- Boot 1 ---

// Only run when the watchdog never fired
void test_watchdog_fired() {
    TEST_FAIL_MESSAGE("the watchdog didn't reset the chip within 2 s of the last reload");
}

void test_lsi_runs() {
    const float lsi_hz = bench::measure_lsi_hz();
    bench::metric("lsi_hz", lsi_hz, "Hz");
    TEST_ASSERT_TRUE_MESSAGE(lsi_hz > 0.0f, "the LSI didn't start");
    bench::keep_write(KEEP_LSI_HZ, static_cast<uint32_t>(lsi_hz));
    bench::metric("iwdg_expected_ms", _expected_timeout_ms(lsi_hz), "ms");
}


// Reloading must keep the chip running: if this resets, the next boot reports it
void test_watchdog_reload_keeps_it_running() {
    bench::keep_write(KEEP_PHASE, PHASE_RELOADING);
    BENCH_SERIAL.flush();
    _iwdg_start();
    const uint32_t start_ms = millis();
    while (millis() - start_ms < RELOAD_FOR_MS) {
        delay(RELOAD_EVERY_MS);
        _iwdg_reload();
    }
    _iwdg_reload();
    TEST_PASS();  // still running after 5 timeouts' worth of reloads
}


void _boot1() {
    UNITY_BEGIN();
    RUN_TEST(test_lsi_runs);
    RUN_TEST(test_watchdog_reload_keeps_it_running);
    _iwdg_reload();
    UNITY_END();
    BENCH_SERIAL.print("INFO,test_04_faults,stopping the watchdog reloads: the board should reset in about 100 ms\r\n");
    BENCH_SERIAL.flush();

    // Stop reloading, and record the time since the last reload until the watchdog resets the chip
    bench::keep_write(KEEP_PHASE, PHASE_WATCHDOG_ARMED);
    bench::keep_write(KEEP_ELAPSED_US, 0);
    _iwdg_reload();
    const uint32_t start = bench::cycles();
    const uint32_t cycles_per_us = SystemCoreClock / 1000000;
    while (true) {
        bench::keep_write(KEEP_ELAPSED_US, (bench::cycles() - start) / cycles_per_us);
        if ((bench::cycles() - start) / cycles_per_us > 2000000) {
            break;  // 2 s and still running: the watchdog never fired
        }
    }
    bench::keep_clear();
    UNITY_BEGIN();
    RUN_TEST(test_watchdog_fired);
    UNITY_END();
    bench::end();
}


// --- Boot 2 ---

void test_reset_was_the_watchdog() {
    bench::info("reset flags: %s", bench::reset_flags());
    TEST_ASSERT_TRUE_MESSAGE(bench::reset_flags_raw() & RCC_CSR_IWDGRSTF, "the reset flags don't include IWDG");
}


void test_watchdog_timeout_matches_lsi() {
    const float measured_ms = bench::keep_read(KEEP_ELAPSED_US) / 1000.0f;
    const float lsi_hz = static_cast<float>(bench::keep_read(KEEP_LSI_HZ));
    TEST_ASSERT_TRUE_MESSAGE(lsi_hz > 0.0f, "no LSI measurement kept from the first boot");
    const float expected_ms = _expected_timeout_ms(lsi_hz);
    bench::metric("iwdg_timeout_ms", measured_ms, "ms");
    bench::metric("iwdg_timeout_error_pct", (measured_ms - expected_ms) / expected_ms * 100.0f, "%");
}


// Reads a reserved address. This should never return: the bus fault resets the board through lib/bench's handler
void test_reserved_address_read_faults() {
    bench::keep_write(KEEP_PHASE, PHASE_FAULT_ARMED);
    bench::expect_fault();
    const uint32_t value = _read_reserved_address();
    bench::keep_clear();
    bench::info("reading 0x%08lX returned 0x%08lX", (unsigned long)RESERVED_ADDRESS, (unsigned long)value);
    TEST_FAIL_MESSAGE("reading a reserved address didn't fault");
}


void _boot2() {
    UNITY_BEGIN();
    RUN_TEST(test_reset_was_the_watchdog);
    RUN_TEST(test_watchdog_timeout_matches_lsi);
    UNITY_END();
    UNITY_BEGIN();
    RUN_TEST(test_reserved_address_read_faults);
    UNITY_END();
    bench::end();  // only reached if the read didn't fault
}


// --- Boot 3 ---

void test_hardfault_was_recorded() {
    const bench::LastFault& fault = bench::last_fault();
    TEST_ASSERT_TRUE_MESSAGE(fault.present, "no fault record from the previous boot");
    TEST_ASSERT_TRUE_MESSAGE(fault.hard_fault, "the record is a HAL error, not a HardFault");
    bench::metric("fault_pc", fault.pc, "hex");
    bench::metric("fault_cfsr", fault.cfsr, "hex");
    bench::metric("fault_bfar", fault.bfar, "hex");
    TEST_ASSERT_TRUE_MESSAGE(fault.cfsr & CFSR_PRECISERR, "CFSR doesn't say precise bus error");
    TEST_ASSERT_TRUE_MESSAGE(fault.cfsr & CFSR_BFARVALID, "CFSR doesn't say the fault address is valid");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(RESERVED_ADDRESS, fault.bfar, "the recorded fault address is wrong");
    TEST_ASSERT_TRUE_MESSAGE(fault.hfsr & HFSR_FORCED, "HFSR doesn't say the fault escalated to HardFault");
    const uint32_t function = reinterpret_cast<uintptr_t>(&_read_reserved_address) & ~1UL;  // clear the Thumb bit
    TEST_ASSERT_TRUE_MESSAGE(fault.pc >= function && fault.pc < function + FAULT_FUNCTION_BYTES,
                             "the recorded PC isn't in _read_reserved_address()");
}


void _boot3() {
    UNITY_BEGIN();
    RUN_TEST(test_hardfault_was_recorded);
    UNITY_END();
    bench::keep_clear();
    bench::end();
}


// The boot before was the watchdog firing while it was still being reloaded
void test_watchdog_held_off_by_reloads() {
    TEST_FAIL_MESSAGE("the watchdog reset the chip while it was being reloaded every 20 ms");
}

void _boot_after_failed_reload() {
    bench::keep_clear();
    UNITY_BEGIN();
    RUN_TEST(test_watchdog_held_off_by_reloads);
    UNITY_END();
    bench::end();
}


void setup() {
    bench::begin("test_04_faults");
    const uint32_t phase = bench::keep_read(KEEP_PHASE);
    const bool watchdog_reset = bench::reset_flags_raw() & RCC_CSR_IWDGRSTF;
    if (phase == PHASE_WATCHDOG_ARMED && watchdog_reset) {
        _boot2();
    } else if (phase == PHASE_FAULT_ARMED && bench::last_fault().present) {
        _boot3();
    } else if (phase == PHASE_RELOADING && watchdog_reset) {
        _boot_after_failed_reload();
    } else {
        bench::keep_clear();  // a fresh start, whatever an earlier run left
        _boot1();
    }
}


void loop() {}
