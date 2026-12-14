// test_01_memory
// Every word of the PSRAM the firmware can allocate, and of the biggest internal RAM block, holds what's written to it:
// each 32-bit word gets its own address mixed with a seed, then the inverse, so a stuck bit, a shorted address line or
// a bad PSRAM timing shows as a word that reads back wrong. Also how fast PSRAM writes and reads, since the frame buffer
// and the JPEG buffers live there.
//
// Needs: the screen board only, its "USB to UART" USB-C to this computer. No SD card, RS485 or speaker
//
#include <unity.h>

#include <stdint.h>
#include "bench.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"

namespace {

constexpr uint32_t SEED = 0xA5C3F00Fu;
constexpr size_t PSRAM_RESERVE_BYTES = 256 * 1024;  // left free for ESP-IDF while the test holds the rest
constexpr size_t INTERNAL_RESERVE_BYTES = 32 * 1024;

struct Pass {
    uint32_t errors;
    double write_mb_s;
    double read_mb_s;
};


// Write each word's address ^ pattern, then read every word back. Counts the words that differ
Pass _check(volatile uint32_t* words, size_t count, uint32_t pattern) {
    const int64_t write_start = esp_timer_get_time();
    for (size_t i = 0; i < count; i++) {
        words[i] = static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&words[i])) ^ pattern;
    }
    const int64_t read_start = esp_timer_get_time();
    uint32_t errors = 0;
    for (size_t i = 0; i < count; i++) {
        if (words[i] != (static_cast<uint32_t>(reinterpret_cast<uintptr_t>(&words[i])) ^ pattern)) {
            errors++;
        }
    }
    const int64_t end = esp_timer_get_time();
    const double mb = count * sizeof(uint32_t) / (1024.0 * 1024.0);
    return {errors, mb / ((read_start - write_start) / 1e6), mb / ((end - read_start) / 1e6)};
}


// The biggest block of this memory, less a reserve. nullptr if there isn't one
uint32_t* _biggest_block(uint32_t caps, size_t reserve, size_t* bytes) {
    const size_t largest = heap_caps_get_largest_free_block(caps);
    *bytes = largest > reserve ? (largest - reserve) & ~static_cast<size_t>(3) : 0;
    return *bytes ? static_cast<uint32_t*>(heap_caps_malloc(*bytes, caps)) : nullptr;
}

}  // namespace


void setUp() {}
void tearDown() {}


void test_psram_holds_every_word() {
    size_t bytes = 0;
    uint32_t* block = _biggest_block(MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT, PSRAM_RESERVE_BYTES, &bytes);
    TEST_ASSERT_NOT_NULL_MESSAGE(block, "no PSRAM to test");
    const Pass straight = _check(block, bytes / sizeof(uint32_t), SEED);
    const Pass inverse = _check(block, bytes / sizeof(uint32_t), ~SEED);
    heap_caps_free(block);
    bench::metric("psram_tested_mb", bytes / (1024.0 * 1024.0), "MB");
    bench::metric("psram_errors", straight.errors + inverse.errors, "words");
    bench::metric("psram_write_mb_s", straight.write_mb_s, "MB/s");
    bench::metric("psram_read_mb_s", straight.read_mb_s, "MB/s");
    TEST_ASSERT_EQUAL_UINT32(0, straight.errors + inverse.errors);
}


void test_internal_ram_holds_every_word() {
    size_t bytes = 0;
    uint32_t* block = _biggest_block(MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT, INTERNAL_RESERVE_BYTES, &bytes);
    TEST_ASSERT_NOT_NULL_MESSAGE(block, "no internal RAM to test");
    const Pass straight = _check(block, bytes / sizeof(uint32_t), SEED);
    const Pass inverse = _check(block, bytes / sizeof(uint32_t), ~SEED);
    heap_caps_free(block);
    bench::metric("internal_tested_kb", bytes / 1024.0, "KiB");
    bench::metric("internal_errors", straight.errors + inverse.errors, "words");
    TEST_ASSERT_EQUAL_UINT32(0, straight.errors + inverse.errors);
}


extern "C" void app_main(void) {
    bench::begin("test_01_memory");
    UNITY_BEGIN();
    RUN_TEST(test_psram_holds_every_word);
    RUN_TEST(test_internal_ram_holds_every_word);
    UNITY_END();
    bench::end();
}
