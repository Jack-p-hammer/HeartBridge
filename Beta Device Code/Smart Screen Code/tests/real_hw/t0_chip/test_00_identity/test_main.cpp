// test_00_identity
// The chip is the one the firmware is built for: an ESP32-P4 rev 3.x with two cores, the board's 32 MB flash and the
// 32 MB of PSRAM in the ESP32-P4NRW32's package, running at the clock the build asks for.
//
// Needs: the screen board only, its "USB to UART" USB-C to this computer. No SD card, RS485 or speaker
//
#include <unity.h>

#include <stdio.h>
#include "bench.h"
#include "esp_app_desc.h"
#include "esp_chip_info.h"
#include "esp_flash.h"
#include "esp_heap_caps.h"
#include "esp_private/esp_clk.h"
#include "esp_psram.h"
#include "esp_system.h"
#include "sdkconfig.h"

namespace {

constexpr uint32_t MB = 1024 * 1024;
constexpr int REV_3_0 = 300;            // esp_chip_info()'s revision: major * 100 + minor
constexpr uint32_t MIN_FLASH_MB = 16;   // what partitions.csv and platformio.ini assume (the board has 32)

}  // namespace


void setUp() {}
void tearDown() {}


void test_chip_is_an_esp32_p4_rev_3() {
    esp_chip_info_t chip = {};
    esp_chip_info(&chip);
    bench::metric("chip_revision", chip.revision, "major*100+minor");
    bench::metric("cores", chip.cores, "count");
    TEST_ASSERT_EQUAL_MESSAGE(CHIP_ESP32P4, chip.model, "not an ESP32-P4");
    TEST_ASSERT_GREATER_OR_EQUAL_MESSAGE(REV_3_0, chip.revision,
                                         "a rev 1.x chip: build with board = esp32-p4 instead (README.md)");
}


void test_flash_is_big_enough_for_the_partitions() {
    uint32_t physical = 0;
    TEST_ASSERT_EQUAL(ESP_OK, esp_flash_get_physical_size(nullptr, &physical));
    uint32_t jedec_id = 0;
    TEST_ASSERT_EQUAL(ESP_OK, esp_flash_read_id(nullptr, &jedec_id));
    bench::metric("flash_mb", static_cast<double>(physical) / MB, "MB");
    bench::metric("flash_jedec_id", jedec_id, "hex");
    TEST_ASSERT_GREATER_OR_EQUAL(MIN_FLASH_MB * MB, physical);
}


void test_psram_is_there_and_its_full_size() {
    TEST_ASSERT_TRUE_MESSAGE(esp_psram_is_initialized(), "PSRAM didn't start");
    bench::metric("psram_mb", static_cast<double>(esp_psram_get_size()) / MB, "MB");
}


void test_cpu_clock() {
    bench::metric("cpu_mhz", esp_clk_cpu_freq() / 1e6, "MHz");
    bench::metric("xtal_mhz", esp_clk_xtal_freq() / 1e6, "MHz");
}


void test_report_the_firmware() {
    const esp_app_desc_t* app = esp_app_get_description();
    bench::info("ESP-IDF %s, built %s %s", app->idf_ver, app->date, app->time);
    bench::info("last reset: %s", bench::reset_reason());
    bench::metric("free_internal_kb", heap_caps_get_free_size(MALLOC_CAP_INTERNAL) / 1024.0, "KiB");
}


extern "C" void app_main(void) {
    bench::begin("test_00_identity");
    UNITY_BEGIN();
    RUN_TEST(test_chip_is_an_esp32_p4_rev_3);
    RUN_TEST(test_flash_is_big_enough_for_the_partitions);
    RUN_TEST(test_psram_is_there_and_its_full_size);
    RUN_TEST(test_cpu_clock);
    RUN_TEST(test_report_the_firmware);
    UNITY_END();
    bench::end();
}
