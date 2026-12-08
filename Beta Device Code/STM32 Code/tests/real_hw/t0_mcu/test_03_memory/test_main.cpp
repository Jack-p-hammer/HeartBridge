// test_03_memory
// Tier 0 (MCU board and ST-LINK only): RAM and flash.
//
// - RAM: every free word (between the heap and the stack, about 25 KB of the 32 KB) gets a data-bus test, an
//   address test (each word holds its own address, which catches stuck or shorted address lines) and a March C- test
//   (catches stuck bits and coupling between cells). The rest of RAM holds this program, which is checked by it
//   running.
// - Flash: a CRC-32 of the programmed image. run_bench.py works out the same CRC from the firmware it flashed and
//   compares them. The chip's CRC unit is checked against the software CRC on the same data.
#include <Arduino.h>
#include <stdlib.h>
#include <unity.h>

#include "bench.h"

extern "C" {
extern uint32_t _sidata;  // where .data's initial values sit in flash: the end of the code (ldscript.ld)
extern uint32_t _sdata;
extern uint32_t _edata;
caddr_t _sbrk(int incr);   // the core's heap (syscalls.c); _sbrk(0) is its current end
}

namespace {

constexpr uint32_t STACK_MARGIN_BYTES = 1024;  // left below the stack pointer for interrupts while the test runs
constexpr size_t HEAP_RESERVE_BYTES = 4096;    // heap kept for printf and anything else after the free RAM is measured
constexpr uint32_t FLASH_START = FLASH_BASE;
constexpr uint32_t CRC32_POLY = 0x04C11DB7;    // the CRC unit's default: CRC-32 MPEG-2, words in MSB first

volatile uint32_t* _ram_start = nullptr;
size_t _ram_words = 0;

// The free RAM: from the heap's end to a margin below the stack pointer, word-aligned. The heap has to stop growing
// first: printf's float formatting (bench::metric()'s %g) allocates from it, and on the first run of this test those
// blocks landed in the tested RAM, were overwritten, and crashed the next print. So run the float formatting once, then
// grow the heap by HEAP_RESERVE_BYTES (malloc, then free: the memory stays in the heap for later allocations) before
// measuring. Returns false if the heap couldn't grow
bool _find_free_ram() {
    bench::metric("heap_reserve_bytes", HEAP_RESERVE_BYTES, "bytes");  // also runs printf's float formatting once
    void* volatile reserve = malloc(HEAP_RESERVE_BYTES);  // volatile, so the compiler can't drop the malloc and free
    const bool reserved = reserve != nullptr;
    free(reserve);

    const uintptr_t heap_end = reinterpret_cast<uintptr_t>(_sbrk(0));
    const uintptr_t start = (heap_end + 3) & ~static_cast<uintptr_t>(3);
    const uintptr_t end = (__get_MSP() - STACK_MARGIN_BYTES) & ~static_cast<uintptr_t>(3);
    _ram_start = reinterpret_cast<volatile uint32_t*>(start);
    _ram_words = end > start ? (end - start) / 4 : 0;
    return reserved;
}

uint32_t _crc32_software(const uint32_t* words, size_t count) {
    uint32_t crc = 0xFFFFFFFF;
    for (size_t i = 0; i < count; i++) {
        crc ^= words[i];
        for (int bit = 0; bit < 32; bit++) {
            crc = (crc & 0x80000000) ? (crc << 1) ^ CRC32_POLY : (crc << 1);
        }
    }
    return crc;
}

uint32_t _crc32_hardware(const uint32_t* words, size_t count) {
    __HAL_RCC_CRC_CLK_ENABLE();
    CRC->INIT = 0xFFFFFFFF;
    CRC->POL = CRC32_POLY;
    CRC->CR = CRC_CR_RESET;  // 32-bit polynomial, no bit reversal, and reload INIT
    for (size_t i = 0; i < count; i++) {
        CRC->DR = words[i];
    }
    const uint32_t crc = CRC->DR;
    __HAL_RCC_CRC_CLK_DISABLE();
    return crc;
}

}  // namespace


void test_free_ram_found() {
    TEST_ASSERT_TRUE_MESSAGE(_find_free_ram(), "couldn't reserve heap for printf before the RAM test");
    bench::metric("ram_tested_bytes", _ram_words * 4, "bytes");
    bench::info("testing RAM 0x%08lX to 0x%08lX", (unsigned long)reinterpret_cast<uintptr_t>(_ram_start),
                (unsigned long)reinterpret_cast<uintptr_t>(_ram_start + _ram_words));
    TEST_ASSERT_TRUE_MESSAGE(_ram_words > 1024, "less than 4 KB of free RAM to test");
}


// Walk a single 1 and a single 0 through all 32 bits of one word: a stuck or shorted data line fails here
void test_ram_data_bus() {
    TEST_ASSERT_NOT_NULL(_ram_start);
    volatile uint32_t* word = _ram_start;
    int errors = 0;
    for (int bit = 0; bit < 32; bit++) {
        const uint32_t one = 1UL << bit;
        *word = one;
        if (*word != one) errors++;
        *word = ~one;
        if (*word != ~one) errors++;
    }
    bench::metric("ram_data_bus_errors", errors, "count");
    TEST_ASSERT_EQUAL_INT(0, errors);
}


// Each word holds its own address: a stuck or shorted address line makes two words share a cell
void test_ram_address() {
    TEST_ASSERT_NOT_NULL(_ram_start);
    for (size_t i = 0; i < _ram_words; i++) {
        _ram_start[i] = reinterpret_cast<uintptr_t>(&_ram_start[i]);
    }
    size_t errors = 0;
    uintptr_t first_bad = 0;
    for (size_t i = 0; i < _ram_words; i++) {
        if (_ram_start[i] != reinterpret_cast<uintptr_t>(&_ram_start[i])) {
            if (!errors) first_bad = reinterpret_cast<uintptr_t>(&_ram_start[i]);
            errors++;
        }
    }
    bench::metric("ram_address_errors", errors, "count");
    if (errors) bench::info("first bad word at 0x%08lX", (unsigned long)first_bad);
    TEST_ASSERT_EQUAL_UINT32(0, errors);
}


// March C-: up(w0); up(r0,w1); up(r1,w0); down(r0,w1); down(r1,w0); down(r0), with all-0 and all-1 words
void test_ram_march_c() {
    TEST_ASSERT_NOT_NULL(_ram_start);
    constexpr uint32_t ZERO = 0x00000000;
    constexpr uint32_t ONE = 0xFFFFFFFF;
    volatile uint32_t* m = _ram_start;
    const size_t n = _ram_words;
    size_t errors = 0;
    uintptr_t first_bad = 0;
    auto check = [&](size_t i, uint32_t expected) {
        if (m[i] != expected) {
            if (!errors) first_bad = reinterpret_cast<uintptr_t>(&m[i]);
            errors++;
        }
    };
    const uint32_t start = bench::cycles();
    for (size_t i = 0; i < n; i++) { m[i] = ZERO; }
    for (size_t i = 0; i < n; i++) { check(i, ZERO); m[i] = ONE; }
    for (size_t i = 0; i < n; i++) { check(i, ONE); m[i] = ZERO; }
    for (size_t i = n; i-- > 0;) { check(i, ZERO); m[i] = ONE; }
    for (size_t i = n; i-- > 0;) { check(i, ONE); m[i] = ZERO; }
    for (size_t i = n; i-- > 0;) { check(i, ZERO); }
    bench::metric("ram_march_us", bench::cycles_to_us(bench::cycles() - start), "us");
    bench::metric("ram_march_errors", errors, "count");
    if (errors) bench::info("first bad word at 0x%08lX", (unsigned long)first_bad);
    TEST_ASSERT_EQUAL_UINT32(0, errors);
}


// The CRC of the flash image (code, then .data's initial values). run_bench.py checks it against the firmware it
// flashed, as flashed: each loadable ELF segment at its address, with any gaps left erased (0xFF)
void test_flash_crc() {
    const uint32_t image_end = reinterpret_cast<uint32_t>(&_sidata) +
                               (reinterpret_cast<uint32_t>(&_edata) - reinterpret_cast<uint32_t>(&_sdata));
    const uint32_t image_bytes = image_end - FLASH_START;
    const size_t words = (image_bytes + 3) / 4;  // a part-word at the end reads the erased (0xFF) bytes after it
    const uint32_t* flash = reinterpret_cast<const uint32_t*>(FLASH_START);

    const uint32_t start = bench::cycles();
    const uint32_t software = _crc32_software(flash, words);
    const float software_us = bench::cycles_to_us(bench::cycles() - start);
    const uint32_t hardware = _crc32_hardware(flash, words);

    bench::metric("flash_image_bytes", image_bytes, "bytes");
    bench::metric("flash_crc32", software, "hex");  // run_bench.py compares this with the flashed firmware
    bench::metric("flash_crc_us", software_us, "us");
    TEST_ASSERT_EQUAL_HEX32_MESSAGE(software, hardware, "the CRC unit disagrees with the software CRC");
}


void setup() {
    bench::begin("test_03_memory");
    UNITY_BEGIN();
    RUN_TEST(test_free_ram_found);
    RUN_TEST(test_ram_data_bus);
    RUN_TEST(test_ram_address);
    RUN_TEST(test_ram_march_c);
    RUN_TEST(test_flash_crc);
    UNITY_END();
    bench::end();
}


void loop() {}
