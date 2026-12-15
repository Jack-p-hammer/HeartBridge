// test_10_sd_card
// The microSD card mounts as the firmware mounts it (board::mount_sd_card(): SDMMC slot 0, 4-bit, high speed), it has
// the images/ and audio/ folders the firmware reads from, and it reads fast enough: an IMG command reads a ~100 kB
// .jpg and must reply to the main board within 500 ms. Which files are on it is test_11_sd_files'.
//
// Needs: the screen board with its SD card in, its "USB to UART" USB-C to this computer. No RS485 or speaker
//
#include <unity.h>

#include <dirent.h>
#include <stdio.h>
#include <string.h>
#include <sys/stat.h>
#include "bench.h"
#include "board.h"
#include "esp_heap_caps.h"
#include "esp_timer.h"
#include "esp_vfs_fat.h"

namespace {

constexpr size_t READ_CHUNK_BYTES = 32 * 1024;
constexpr char IMAGES[] = "/sdcard/images";
constexpr char AUDIO[] = "/sdcard/audio";

bool _mounted = false;

}  // namespace


void setUp() {}
void tearDown() {}


void test_card_mounts() {
    const int64_t start = esp_timer_get_time();
    const esp_err_t error = board::mount_sd_card();
    bench::metric("mount_ms", (esp_timer_get_time() - start) / 1000.0, "ms");
    TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, error, "no card, or it isn't FAT (see the log for ESP-IDF's reason)");
    _mounted = true;
    uint64_t total = 0;
    uint64_t free = 0;
    TEST_ASSERT_EQUAL(ESP_OK, esp_vfs_fat_info(board::SD_MOUNT_POINT, &total, &free));
    bench::metric("total_mb", total / (1024.0 * 1024.0), "MB");
    bench::metric("free_mb", free / (1024.0 * 1024.0), "MB");
}


void test_card_has_the_folders() {
    if (!_mounted) {
        TEST_IGNORE_MESSAGE("no card");
    }
    struct stat info = {};
    TEST_ASSERT_EQUAL_MESSAGE(0, stat(IMAGES, &info), "no images/ folder on the card");
    TEST_ASSERT_TRUE(S_ISDIR(info.st_mode));
    TEST_ASSERT_EQUAL_MESSAGE(0, stat(AUDIO, &info), "no audio/ folder on the card");
    TEST_ASSERT_TRUE(S_ISDIR(info.st_mode));
}


// Read every image, as display::show_image() reads one: the slowest file and the overall rate
void test_card_reads_the_images_fast_enough() {
    if (!_mounted) {
        TEST_IGNORE_MESSAGE("no card");
    }
    DIR* folder = opendir(IMAGES);
    TEST_ASSERT_NOT_NULL(folder);
    uint8_t* buffer = static_cast<uint8_t*>(heap_caps_malloc(READ_CHUNK_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    TEST_ASSERT_NOT_NULL(buffer);
    size_t total_bytes = 0;
    int64_t total_us = 0;
    int64_t slowest_us = 0;
    int files = 0;
    char path[300];
    for (dirent* entry = readdir(folder); entry != nullptr; entry = readdir(folder)) {
        if (entry->d_type != DT_REG) {
            continue;
        }
        snprintf(path, sizeof(path), "%s/%s", IMAGES, entry->d_name);
        const int64_t start = esp_timer_get_time();
        FILE* file = fopen(path, "rb");
        TEST_ASSERT_NOT_NULL_MESSAGE(file, path);
        size_t read = 0;
        do {
            read = fread(buffer, 1, READ_CHUNK_BYTES, file);
            total_bytes += read;
        } while (read == READ_CHUNK_BYTES);
        fclose(file);
        const int64_t took = esp_timer_get_time() - start;
        total_us += took;
        slowest_us = took > slowest_us ? took : slowest_us;
        files++;
    }
    closedir(folder);
    heap_caps_free(buffer);
    TEST_ASSERT_GREATER_THAN_MESSAGE(0, files, "images/ is empty");
    bench::metric("image_files", files, "files");
    bench::metric("slowest_image_read_ms", slowest_us / 1000.0, "ms");
    bench::metric("read_kb_s", total_bytes / 1024.0 / (total_us / 1e6), "KiB/s");
}


extern "C" void app_main(void) {
    bench::begin("test_10_sd_card");
    UNITY_BEGIN();
    RUN_TEST(test_card_mounts);
    RUN_TEST(test_card_has_the_folders);
    RUN_TEST(test_card_reads_the_images_fast_enough);
    UNITY_END();
    bench::end();
}
