// native_test.h
// Shared by every native test: Unity, the fakes, reset_fakes() to put the fake hardware back the way it powers up, and
// makers for the files a test puts on the fake SD card (.wav prompts, .jpg images). Each test's setUp() calls the reset
// of each src/ module it includes (with_*.h), then reset_fakes(), since a module's state outlives one test the way it
// would outlive one command. See tests/native/README.md
#pragma once

#include <unity.h>

#include <stdint.h>
#include <stdio.h>
#include <filesystem>
#include <string>
#include <vector>
#include "driver/i2c_master.h"
#include "driver/i2s_std.h"
#include "driver/jpeg_decode.h"
#include "driver/ledc.h"
#include "driver/sdmmc_host.h"
#include "driver/uart.h"
#include "esp_cache.h"
#include "esp_codec_dev_defaults.h"
#include "esp_err.h"
#include "esp_lcd_ek79007.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_ldo_regulator.h"
#include "esp_log.h"
#include "esp_vfs_fat.h"
#include "fake_board.h"
#include "fake_idf.h"
#include "fake_sd.h"
#include "freertos/task.h"
#include "status.h"

// The folder that stands for the SD card in a test: emptied by reset_fakes(), with images/ and audio/ in it
inline std::string test_sd_root() {
    return (std::filesystem::temp_directory_path() / "heartbridge_screen_tests_sd").string();
}

// The project's own src/, which holds images/ and audio/ as the card does. The tests run from the project's folder
constexpr char REAL_SD_ROOT[] = "src";

inline void reset_fakes() {
    fake::console.clear();
    fake::uart = fake::Uart();
    fake::i2s = fake::I2s();
    fake::codec = fake::Codec();
    fake::lcd = fake::Lcd();
    fake::cache = fake::Cache();
    fake::jpeg = fake::Jpeg();
    fake::rtos = fake::Rtos();
    fake::board = fake::Board();
    fake::idf = fake::Idf();
    fake::ldo = fake::Ldo();
    fake::sdmmc = fake::Sdmmc();
    fake::ledc = fake::Ledc();
    fake::panel = fake::Panel();
    fake::i2c = fake::I2c();
    fake::sd = fake::Sd();
    fake::sd.mounted = true;  // as main.cpp leaves it when the card is there
    fake::sd.root = test_sd_root();
    std::error_code error;  // not an exception: a file a module left open would end the whole run
    std::filesystem::remove_all(fake::sd.root, error);
    std::filesystem::create_directories(fake::sd.root + "/images");
    std::filesystem::create_directories(fake::sd.root + "/audio");
}

// How many console lines at a level ('E', 'W', 'I') contain text
inline int count_logs(char level, const char* text) {
    int count = 0;
    size_t start = 0;
    while (start < fake::console.size()) {
        size_t end = fake::console.find('\n', start);
        if (end == std::string::npos) {
            end = fake::console.size();
        }
        const std::string line = fake::console.substr(start, end - start);
        if (line[0] == level && line.find(text) != std::string::npos) {
            count++;
        }
        start = end + 1;
    }
    return count;
}

// Unity assert for a Status, printing its reason
#define TEST_ASSERT_STATUS(expected, actual)                                                                   \
    do {                                                                                                       \
        const Status expected_status_ = (expected);                                                            \
        const Status actual_status_ = (actual);                                                                \
        if (expected_status_ != actual_status_) {                                                              \
            char message_[64];                                                                                 \
            snprintf(message_, sizeof(message_), "expected %s, got %s", status_name(expected_status_),         \
                     status_name(actual_status_));                                                             \
            TEST_FAIL_MESSAGE(message_);                                                                       \
        }                                                                                                      \
    } while (0)

inline const char* status_name(Status status) {
    return status == Status::OK ? "OK" : status_reason(status);
}

// --- Files on the fake SD card ---

// Write bytes to path under the card, e.g. "audio/beep.wav"
inline void sd_write(const std::string& path, const std::vector<uint8_t>& bytes) {
    FILE* file = fopen((fake::sd.root + "/" + path).c_str(), "wb");
    TEST_ASSERT_NOT_NULL_MESSAGE(file, path.c_str());
    if (!bytes.empty()) {
        fwrite(bytes.data(), 1, bytes.size(), file);
    }
    fclose(file);
}

inline std::vector<uint8_t> read_file(const std::string& path) {
    std::vector<uint8_t> bytes;
    FILE* file = fopen(path.c_str(), "rb");
    if (file == nullptr) {
        return bytes;
    }
    uint8_t buffer[4096];
    size_t read = 0;
    while ((read = fread(buffer, 1, sizeof(buffer), file)) > 0) {
        bytes.insert(bytes.end(), buffer, buffer + read);
    }
    fclose(file);
    return bytes;
}

inline void put_le16(std::vector<uint8_t>& bytes, uint32_t value) {
    bytes.push_back(static_cast<uint8_t>(value));
    bytes.push_back(static_cast<uint8_t>(value >> 8));
}

inline void put_le32(std::vector<uint8_t>& bytes, uint32_t value) {
    put_le16(bytes, value & 0xFFFF);
    put_le16(bytes, value >> 16);
}

inline void put_tag(std::vector<uint8_t>& bytes, const char* tag) {
    bytes.insert(bytes.end(), tag, tag + 4);
}

// A .wav file to make, 16-bit PCM by default. The other fields make the variants a .wav can come in
struct Wav {
    uint32_t rate = 8000;
    uint16_t channels = 1;
    uint32_t frames = 800;  // 100 ms at 8 kHz
    uint16_t bits = 16;
    uint16_t format = 1;          // 1 PCM, 0xFFFE extensible, 3 float
    uint32_t fmt_size = 16;       // 18 and 40 have extra fields after the 16 read
    bool list_chunk = false;      // an odd-sized LIST chunk (with its pad byte) before fmt, to skip
    bool tags_after_data = false;  // LIST and id3 chunks after the samples, as Audacity writes them
    bool data_before_fmt = false;
    bool no_data = false;
    int64_t data_size = -1;       // the data chunk's size field, if not the samples' size
    uint32_t extra_data_bytes = 0;  // bytes after the samples that aren't a whole frame
};

// Sample of frame i in a channel: never 0, so samples and silence can be told apart
inline int16_t wav_sample(uint32_t frame, uint16_t channel) {
    return static_cast<int16_t>((frame * 37 + channel * 1001) % 20000 + 1);
}

// The samples of one play, as I2S gets them: little-endian, frames interleaved
inline std::vector<uint8_t> wav_samples(const Wav& wav) {
    std::vector<uint8_t> bytes;
    for (uint32_t frame = 0; frame < wav.frames; frame++) {
        for (uint16_t channel = 0; channel < wav.channels; channel++) {
            put_le16(bytes, static_cast<uint16_t>(wav_sample(frame, channel)));
        }
    }
    return bytes;
}

inline std::vector<uint8_t> wav_bytes(const Wav& wav) {
    std::vector<uint8_t> fmt;
    put_tag(fmt, "fmt ");
    put_le32(fmt, wav.fmt_size);
    put_le16(fmt, wav.format);
    put_le16(fmt, wav.channels);
    put_le32(fmt, wav.rate);
    put_le32(fmt, wav.rate * wav.channels * wav.bits / 8);
    put_le16(fmt, wav.channels * wav.bits / 8);
    put_le16(fmt, wav.bits);
    for (uint32_t i = 16; i < wav.fmt_size; i++) {
        fmt.push_back(0);
    }
    std::vector<uint8_t> samples = wav_samples(wav);
    for (uint32_t i = 0; i < wav.extra_data_bytes; i++) {
        samples.push_back(0x55);
    }
    std::vector<uint8_t> data;
    if (!wav.no_data) {
        put_tag(data, "data");
        put_le32(data, wav.data_size >= 0 ? static_cast<uint32_t>(wav.data_size) : samples.size());
        data.insert(data.end(), samples.begin(), samples.end());
    }
    std::vector<uint8_t> body;
    put_tag(body, "WAVE");
    if (wav.list_chunk) {
        put_tag(body, "LIST");
        put_le32(body, 3);
        body.insert(body.end(), {'a', 'b', 'c', 0});  // 3 bytes and the pad to an even size
    }
    if (wav.data_before_fmt) {
        body.insert(body.end(), data.begin(), data.end());
        body.insert(body.end(), fmt.begin(), fmt.end());
    } else {
        body.insert(body.end(), fmt.begin(), fmt.end());
        body.insert(body.end(), data.begin(), data.end());
    }
    if (wav.tags_after_data) {
        put_tag(body, "LIST");
        put_le32(body, 12);
        body.insert(body.end(), {'I', 'N', 'F', 'O', 'I', 'N', 'A', 'M', 0, 0, 0, 0});
        put_tag(body, "id3 ");
        put_le32(body, 10);
        body.insert(body.end(), {'I', 'D', '3', 4, 0, 0, 0, 0, 0, 0});
    }
    std::vector<uint8_t> bytes;
    put_tag(bytes, "RIFF");
    put_le32(bytes, body.size());
    bytes.insert(bytes.end(), body.begin(), body.end());
    return bytes;
}

inline void sd_write_wav(const std::string& file, const Wav& wav) {
    sd_write("audio/" + file, wav_bytes(wav));
}

// A .jpg file's headers as the decoder reads them: SOI, APP0, SOF0 (SOF2 if progressive) with the size, SOS, some
// scan bytes (tag, so two images of one size differ), EOI. The fake decoder makes the pixels, see jpeg_decode.h
inline std::vector<uint8_t> jpeg_bytes(uint16_t width, uint16_t height, const std::string& tag = "",
                                       bool progressive = false, bool grey = false) {
    std::vector<uint8_t> bytes = {0xFF, 0xD8, 0xFF, 0xE0, 0x00, 0x10, 'J', 'F', 'I', 'F', 0, 1, 1, 0, 0, 1, 0, 1, 0, 0};
    const uint8_t sof[] = {0xFF,
                           static_cast<uint8_t>(progressive ? 0xC2 : 0xC0),
                           0x00,
                           0x11,
                           8,
                           static_cast<uint8_t>(height >> 8),
                           static_cast<uint8_t>(height),
                           static_cast<uint8_t>(width >> 8),
                           static_cast<uint8_t>(width),
                           3,
                           1, 0x22, 0, 2, 0x11, 1, 3, 0x11, 1};
    // A greyscale JPEG has the one component, Y
    const uint8_t grey_sof[] = {0xFF, 0xC0, 0x00, 0x0B, 8, sof[5], sof[6], sof[7], sof[8], 1, 1, 0x11, 0};
    if (grey) {
        bytes.insert(bytes.end(), grey_sof, grey_sof + sizeof(grey_sof));
    } else {
        bytes.insert(bytes.end(), sof, sof + sizeof(sof));
    }
    const uint8_t sos[] = {0xFF, 0xDA, 0x00, 0x0C, 3, 1, 0, 2, 0x11, 3, 0x11, 0, 0x3F, 0};
    const uint8_t grey_sos[] = {0xFF, 0xDA, 0x00, 0x08, 1, 1, 0, 0, 0x3F, 0};
    if (grey) {
        bytes.insert(bytes.end(), grey_sos, grey_sos + sizeof(grey_sos));
    } else {
        bytes.insert(bytes.end(), sos, sos + sizeof(sos));
    }
    bytes.insert(bytes.end(), tag.begin(), tag.end());
    for (int i = 0; i < 64; i++) {
        bytes.push_back(static_cast<uint8_t>(i * 7));
    }
    bytes.push_back(0xFF);
    bytes.push_back(0xD9);
    return bytes;
}

inline std::vector<uint8_t> sd_write_jpeg(const std::string& file, uint16_t width, uint16_t height,
                                          const std::string& tag = "", bool progressive = false, bool grey = false) {
    std::vector<uint8_t> bytes = jpeg_bytes(width, height, tag.empty() ? file : tag, progressive, grey);
    sd_write("images/" + file, bytes);
    return bytes;
}

// The pixel the fake decoder gives at (x, y) of the image in these file bytes
inline uint16_t image_pixel(const std::vector<uint8_t>& bytes, uint32_t x, uint32_t y) {
    return fake::jpeg_pixel(fake::jpeg_seed(bytes.data(), bytes.size()), x, y);
}
