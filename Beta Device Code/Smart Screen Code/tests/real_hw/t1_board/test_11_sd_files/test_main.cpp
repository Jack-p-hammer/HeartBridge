// test_11_sd_files
// The SD card holds the right files for the screen it goes in. The two screens aren't the same: the one facing the
// buttons shows src/images/, the other src/images/noButtonSide/, under the same file names, and both play
// src/audio/. This test prints each file in the card's images/ and audio/ folders with its size and CRC-32
// (BENCH,FILE lines); run_bench.py checks them against the project's copies, works out which side's images the card
// holds (all of them must be one side's), and asks the operator to confirm the screen faces that way.
//
// Needs: the screen board with its SD card in, its "USB to UART" USB-C to this computer. No RS485 or speaker
//
#include <unity.h>

#include <dirent.h>
#include <stdio.h>
#include "bench.h"
#include "board.h"
#include "esp_heap_caps.h"
#include "esp_rom_crc.h"

namespace {

constexpr size_t READ_CHUNK_BYTES = 32 * 1024;
const char* const FOLDERS[] = {"images", "audio"};

bool _mounted = false;


// Print a BENCH,FILE line for each file in the card's folder (not its subfolders). Returns how many
int _list(const char* folder_name, uint8_t* buffer) {
    char folder_path[64];
    snprintf(folder_path, sizeof(folder_path), "%s/%s", board::SD_MOUNT_POINT, folder_name);
    DIR* folder = opendir(folder_path);
    TEST_ASSERT_NOT_NULL_MESSAGE(folder, folder_path);
    int files = 0;
    char path[300];
    char card_path[300];
    for (dirent* entry = readdir(folder); entry != nullptr; entry = readdir(folder)) {
        if (entry->d_type == DT_DIR) {
            bench::info("%s/%s/ is a folder: the screen never reads it", folder_name, entry->d_name);
            continue;
        }
        snprintf(path, sizeof(path), "%s/%s", folder_path, entry->d_name);
        snprintf(card_path, sizeof(card_path), "%s/%s", folder_name, entry->d_name);
        FILE* file = fopen(path, "rb");
        TEST_ASSERT_NOT_NULL_MESSAGE(file, path);
        uint32_t crc = 0;
        uint32_t bytes = 0;
        size_t read = 0;
        do {
            read = fread(buffer, 1, READ_CHUNK_BYTES, file);
            crc = esp_rom_crc32_le(crc, buffer, read);
            bytes += read;
        } while (read == READ_CHUNK_BYTES);
        fclose(file);
        bench::file(card_path, bytes, crc);
        files++;
    }
    closedir(folder);
    return files;
}

}  // namespace


void setUp() {}
void tearDown() {}


void test_card_mounts() {
    TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, board::mount_sd_card(), "no card: see test_10_sd_card");
    _mounted = true;
}


void test_list_the_files() {
    if (!_mounted) {
        TEST_IGNORE_MESSAGE("no card");
    }
    uint8_t* buffer = static_cast<uint8_t*>(heap_caps_malloc(READ_CHUNK_BYTES, MALLOC_CAP_DMA | MALLOC_CAP_INTERNAL));
    TEST_ASSERT_NOT_NULL(buffer);
    for (const char* folder : FOLDERS) {
        const int files = _list(folder, buffer);
        char name[32];
        snprintf(name, sizeof(name), "%s_files", folder);
        bench::metric(name, files, "files");
    }
    heap_caps_free(buffer);
}


extern "C" void app_main(void) {
    bench::begin("test_11_sd_files");
    UNITY_BEGIN();
    RUN_TEST(test_card_mounts);
    RUN_TEST(test_list_the_files);
    UNITY_END();
    bench::end();
}
