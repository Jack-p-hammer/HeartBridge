// driver/jpeg_decode.h
// Native test fake of the ESP32-P4's hardware JPEG decoder driver. It doesn't decode: it reads the header the way the
// real jpeg_decoder_get_info() does (only a baseline SOF0 gives the size: a progressive JPEG has none, so it fails),
// then fills the image with fake::jpeg_pixel(), a pattern seeded from the file's bytes, so a test knows every pixel to
// expect. A greyscale JPEG (one component) decodes, as on the real one, only to greyscale, a byte a pixel
// (fake::jpeg_grey()), and a colour one only to colour. Like the real decoder it writes whole 16 x 16 blocks, so the
// output is padded to a multiple of 16 pixels each way. The padding is magenta (fake::JPEG_PADDING), so a test can
// tell if it ever reaches the screen. The real checks on the output buffer are kept: it must come from
// jpeg_alloc_decoder_mem() and hold the padded image
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <stdlib.h>
#include <functional>
#include <set>
#include "esp_err.h"

typedef enum {
    JPEG_DECODE_OUT_FORMAT_RGB888,
    JPEG_DECODE_OUT_FORMAT_RGB565,
    JPEG_DECODE_OUT_FORMAT_GRAY,
} jpeg_dec_output_format_t;
typedef enum { JPEG_DEC_RGB_ELEMENT_ORDER_RGB, JPEG_DEC_RGB_ELEMENT_ORDER_BGR } jpeg_dec_rgb_element_order_t;
typedef enum { JPEG_YUV_RGB_CONV_STD_BT601, JPEG_YUV_RGB_CONV_STD_BT709 } jpeg_yuv_rgb_conv_std_t;
typedef enum { JPEG_DEC_ALLOC_INPUT_BUFFER, JPEG_DEC_ALLOC_OUTPUT_BUFFER } jpeg_dec_buffer_alloc_direction_t;
typedef enum {
    JPEG_DOWN_SAMPLING_YUV444,
    JPEG_DOWN_SAMPLING_YUV422,
    JPEG_DOWN_SAMPLING_YUV420,
    JPEG_DOWN_SAMPLING_GRAY,
} jpeg_down_sampling_type_t;

typedef struct {
    jpeg_dec_output_format_t output_format;
    jpeg_dec_rgb_element_order_t rgb_order;
    jpeg_yuv_rgb_conv_std_t conv_std;
} jpeg_decode_cfg_t;

typedef struct {
    int intr_priority;
    int timeout_ms;
    struct {
        uint32_t allow_pd : 1;
    } flags;
} jpeg_decode_engine_cfg_t;

typedef struct {
    jpeg_dec_buffer_alloc_direction_t buffer_direction;
} jpeg_decode_memory_alloc_cfg_t;

typedef struct {
    uint32_t width;
    uint32_t height;
    jpeg_down_sampling_type_t sample_method;
} jpeg_decode_picture_info_t;

struct fake_jpeg_engine {};
typedef fake_jpeg_engine* jpeg_decoder_handle_t;

namespace fake {

constexpr uint16_t JPEG_PADDING = 0xF81F;  // magenta
constexpr size_t JPEG_BUFFER_ALIGN = 64;   // the P4's PSRAM cache line

struct Jpeg {
    fake_jpeg_engine engine;
    bool engine_made = false;
    jpeg_decode_engine_cfg_t engine_cfg = {};
    esp_err_t new_engine_error = ESP_OK;
    int alloc_calls = 0;
    int fail_alloc_call = -1;  // the jpeg_alloc_decoder_mem() call (counting from 0) that returns nullptr
    std::set<void*> buffers;   // from jpeg_alloc_decoder_mem(), not yet freed
    bool process_fails = false;  // jpeg_decoder_process() fails partway, having overwritten half the output
    int decodes = 0;
    jpeg_decode_cfg_t last_cfg = {};
    std::function<void()> on_decode;  // called in each decode: the time it takes the hardware, for a test to fill
};
inline Jpeg jpeg;

// FNV-1a over the file: the seed for its pixels
inline uint32_t jpeg_seed(const uint8_t* bytes, size_t size) {
    uint32_t hash = 2166136261u;
    for (size_t i = 0; i < size; i++) {
        hash = (hash ^ bytes[i]) * 16777619u;
    }
    return hash;
}

// The pixel at (x, y) of the image whose file has this seed. Never magenta
inline uint16_t jpeg_pixel(uint32_t seed, uint32_t x, uint32_t y) {
    const uint16_t pixel = static_cast<uint16_t>(((x * 2654435761u) ^ (y * 40503u) ^ seed) >> 7);
    return pixel == JPEG_PADDING ? 0 : pixel;
}

// The grey level at (x, y) of a greyscale image whose file has this seed
inline uint8_t jpeg_grey(uint32_t seed, uint32_t x, uint32_t y) {
    return static_cast<uint8_t>(jpeg_pixel(seed, x, y));
}

inline uint32_t jpeg_round_up(uint32_t value) {
    return (value + 15) / 16 * 16;
}

}  // namespace fake

// As the real one (jpeg_decode.c): scan for markers, SOF0 gives the size and the components (one is greyscale), an SOS
// before it or no SOF0 is an error
inline esp_err_t jpeg_decoder_get_info(const uint8_t* bit_stream, uint32_t stream_size,
                                       jpeg_decode_picture_info_t* picture_info) {
    if (bit_stream == nullptr || stream_size == 0 || picture_info == nullptr) {
        return ESP_ERR_INVALID_ARG;
    }
    uint32_t i = 0;
    while (i + 1 < stream_size) {
        if (bit_stream[i] != 0xFF) {
            i++;
            continue;
        }
        uint32_t j = i + 1;
        while (j < stream_size && bit_stream[j] == 0xFF) {
            j++;
        }
        if (j >= stream_size) {
            break;
        }
        const uint8_t marker = bit_stream[j];
        i = j + 1;
        if (marker == 0x00) {
            continue;
        }
        if (marker == 0xC0) {
            if (stream_size - i < 11) {
                return ESP_ERR_INVALID_SIZE;
            }
            picture_info->height = static_cast<uint32_t>(bit_stream[i + 3] << 8 | bit_stream[i + 4]);
            picture_info->width = static_cast<uint32_t>(bit_stream[i + 5] << 8 | bit_stream[i + 6]);
            picture_info->sample_method = bit_stream[i + 7] == 1 ? JPEG_DOWN_SAMPLING_GRAY : JPEG_DOWN_SAMPLING_YUV420;
            return ESP_OK;
        }
        if (marker == 0xDA || marker == 0xD9) {
            return ESP_ERR_INVALID_STATE;  // SOS (or the end) before SOF0
        }
    }
    return ESP_ERR_INVALID_STATE;  // no SOF0
}

inline esp_err_t jpeg_new_decoder_engine(const jpeg_decode_engine_cfg_t* dec_eng_cfg,
                                         jpeg_decoder_handle_t* ret_decoder) {
    if (fake::jpeg.new_engine_error != ESP_OK) {
        return fake::jpeg.new_engine_error;
    }
    fake::jpeg.engine_made = true;
    fake::jpeg.engine_cfg = *dec_eng_cfg;
    *ret_decoder = &fake::jpeg.engine;
    return ESP_OK;
}

// Rounded up to the cache line and zeroed, like the real one. Free it with free()
inline void* jpeg_alloc_decoder_mem(size_t size, const jpeg_decode_memory_alloc_cfg_t* mem_cfg,
                                    size_t* allocated_size) {
    (void)mem_cfg;
    const int call = fake::jpeg.alloc_calls++;
    size = (size + fake::JPEG_BUFFER_ALIGN - 1) / fake::JPEG_BUFFER_ALIGN * fake::JPEG_BUFFER_ALIGN;
    *allocated_size = size;
    if (call == fake::jpeg.fail_alloc_call) {
        return nullptr;
    }
    void* buffer = calloc(1, size);
    fake::jpeg.buffers.insert(buffer);
    return buffer;
}

inline esp_err_t jpeg_decoder_process(jpeg_decoder_handle_t decoder_engine, const jpeg_decode_cfg_t* decode_cfg,
                                      const uint8_t* bit_stream, uint32_t stream_size, uint8_t* decode_outbuf,
                                      uint32_t outbuf_size, uint32_t* out_size) {
    if (decoder_engine != &fake::jpeg.engine || decode_outbuf == nullptr || outbuf_size == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    // The real driver's DMA needs a buffer from jpeg_alloc_decoder_mem(), with its size a whole number of cache lines
    if (fake::jpeg.buffers.count(decode_outbuf) == 0 || outbuf_size % fake::JPEG_BUFFER_ALIGN != 0) {
        return ESP_ERR_INVALID_ARG;
    }
    jpeg_decode_picture_info_t info = {};
    const esp_err_t error = jpeg_decoder_get_info(bit_stream, stream_size, &info);
    if (error != ESP_OK) {
        return error;
    }
    // The real driver refuses greyscale output from a colour image, and anything else from a greyscale one
    const bool grey = decode_cfg->output_format == JPEG_DECODE_OUT_FORMAT_GRAY;
    if (grey != (info.sample_method == JPEG_DOWN_SAMPLING_GRAY)) {
        return ESP_ERR_INVALID_STATE;
    }
    const uint32_t width = fake::jpeg_round_up(info.width);
    const uint32_t height = fake::jpeg_round_up(info.height);
    const uint64_t real_size = static_cast<uint64_t>(width) * height * (grey ? 1 : sizeof(uint16_t));
    if (real_size > outbuf_size) {
        return ESP_ERR_INVALID_ARG;
    }
    fake::jpeg.last_cfg = *decode_cfg;
    if (fake::jpeg.on_decode) {
        fake::jpeg.on_decode();
    }
    uint16_t* pixels = reinterpret_cast<uint16_t*>(decode_outbuf);
    if (fake::jpeg.process_fails) {
        for (uint32_t i = 0; i < width * height / 2; i++) {
            pixels[i] = 0x1234;  // garbage, as a decode that stops partway leaves
        }
        return ESP_FAIL;
    }
    const uint32_t seed = fake::jpeg_seed(bit_stream, stream_size);
    for (uint32_t y = 0; grey && y < height; y++) {
        for (uint32_t x = 0; x < width; x++) {
            decode_outbuf[y * width + x] = x < info.width && y < info.height ? fake::jpeg_grey(seed, x, y) : 0xFF;
        }
    }
    for (uint32_t y = 0; !grey && y < height; y++) {
        for (uint32_t x = 0; x < width; x++) {
            pixels[y * width + x] =
                x < info.width && y < info.height ? fake::jpeg_pixel(seed, x, y) : fake::JPEG_PADDING;
        }
    }
    fake::jpeg.decodes++;
    if (out_size != nullptr) {
        *out_size = static_cast<uint32_t>(real_size);
    }
    return ESP_OK;
}
