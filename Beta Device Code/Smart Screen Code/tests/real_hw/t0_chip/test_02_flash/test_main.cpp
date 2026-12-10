// test_02_flash
// The firmware in flash is what was built: ESP-IDF's own image check (each segment's checksum and the SHA-256 appended
// to the image) passes on the running app. Also how fast the flash reads, and how big the image is against its
// partition (partitions.csv).
//
// Needs: the screen board only, its "USB to UART" USB-C to this computer. No SD card, RS485 or speaker
//
#include <unity.h>

#include <stdint.h>
#include "bench.h"
#include "esp_heap_caps.h"
#include "esp_image_format.h"
#include "esp_ota_ops.h"
#include "esp_partition.h"
#include "esp_timer.h"

namespace {

constexpr size_t READ_CHUNK_BYTES = 64 * 1024;

}  // namespace


void setUp() {}
void tearDown() {}


void test_running_image_passes_its_checksum_and_hash() {
    const esp_partition_t* running = esp_ota_get_running_partition();
    TEST_ASSERT_NOT_NULL(running);
    const esp_partition_pos_t position = {.offset = running->address, .size = running->size};
    esp_image_metadata_t image = {};
    const int64_t start = esp_timer_get_time();
    const esp_err_t error = esp_image_verify(ESP_IMAGE_VERIFY, &position, &image);
    bench::metric("verify_ms", (esp_timer_get_time() - start) / 1000.0, "ms");
    bench::metric("image_kb", image.image_len / 1024.0, "KiB");
    bench::metric("image_partition_used_pct", 100.0 * image.image_len / running->size, "%");
    TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, error, "the image in flash fails its checksum or SHA-256");
}


void test_flash_read_speed() {
    const esp_partition_t* running = esp_ota_get_running_partition();
    TEST_ASSERT_NOT_NULL(running);
    uint8_t* buffer = static_cast<uint8_t*>(heap_caps_malloc(READ_CHUNK_BYTES, MALLOC_CAP_INTERNAL | MALLOC_CAP_DMA));
    TEST_ASSERT_NOT_NULL(buffer);
    const size_t total = running->size < 2 * 1024 * 1024 ? running->size : 2 * 1024 * 1024;
    const int64_t start = esp_timer_get_time();
    esp_err_t error = ESP_OK;
    for (size_t offset = 0; offset < total && error == ESP_OK; offset += READ_CHUNK_BYTES) {
        error = esp_partition_read(running, offset, buffer, READ_CHUNK_BYTES);
    }
    const double seconds = (esp_timer_get_time() - start) / 1e6;
    heap_caps_free(buffer);
    TEST_ASSERT_EQUAL(ESP_OK, error);
    bench::metric("flash_read_mb_s", total / (1024.0 * 1024.0) / seconds, "MB/s");
}


extern "C" void app_main(void) {
    bench::begin("test_02_flash");
    UNITY_BEGIN();
    RUN_TEST(test_running_image_passes_its_checksum_and_hash);
    RUN_TEST(test_flash_read_speed);
    UNITY_END();
    bench::end();
}
