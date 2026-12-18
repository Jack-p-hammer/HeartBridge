// driver/i2s_std.h
// Native test fake of ESP-IDF's I2S driver in standard (Philips) mode: one TX channel to the codec, with its DMA
// buffer as a ring of dma_desc_num x dma_frame_num frames. Its states follow the real driver's (i2s_common.h):
// - preload_data, reconfig_std_clock and reconfig_std_slot only while the channel is READY (made, not enabled);
// - enable only from READY, disable only while RUNNING, write only while RUNNING;
// - preload fills the ring from its start until it's full; write fills what has played, without blocking here.
// Playing is the test's: fake::i2s_play_ms() plays the ring as the hardware would, into fake::i2s.played. With
// auto_clear, each byte played is zeroed in the ring, so an empty ring plays silence. Bytes queued but not played when
// the channel is disabled stay in the ring (stale) until overwritten, as in the real DMA buffers
#pragma once

#include <stddef.h>
#include <stdint.h>
#include <vector>
#include "driver/gpio.h"
#include "esp_err.h"

typedef enum { I2S_NUM_0 = 0, I2S_NUM_1 = 1, I2S_NUM_2 = 2, I2S_NUM_AUTO = 3 } i2s_port_t;
typedef enum { I2S_ROLE_MASTER = 0, I2S_ROLE_SLAVE = 1 } i2s_role_t;
typedef enum { I2S_DATA_BIT_WIDTH_8BIT = 8, I2S_DATA_BIT_WIDTH_16BIT = 16, I2S_DATA_BIT_WIDTH_32BIT = 32 } i2s_data_bit_width_t;
typedef enum { I2S_SLOT_MODE_MONO = 1, I2S_SLOT_MODE_STEREO = 2 } i2s_slot_mode_t;
#define I2S_GPIO_UNUSED GPIO_NUM_NC

typedef struct {
    i2s_port_t id;
    i2s_role_t role;
    uint32_t dma_desc_num;
    uint32_t dma_frame_num;
    bool auto_clear;
} i2s_chan_config_t;

#define I2S_CHANNEL_DEFAULT_CONFIG(i2s_num, i2s_role) \
    {.id = i2s_num, .role = i2s_role, .dma_desc_num = 6, .dma_frame_num = 240, .auto_clear = false}

typedef struct {
    uint32_t sample_rate_hz;
    int clk_src;
    int mclk_multiple;
} i2s_std_clk_config_t;

#define I2S_STD_CLK_DEFAULT_CONFIG(rate) {.sample_rate_hz = rate, .clk_src = 0, .mclk_multiple = 256}

typedef struct {
    i2s_data_bit_width_t data_bit_width;
    i2s_slot_mode_t slot_mode;
    bool philips;
} i2s_std_slot_config_t;

#define I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(bits_per_sample, mono_or_stereo) \
    {.data_bit_width = bits_per_sample, .slot_mode = mono_or_stereo, .philips = true}

typedef struct {
    gpio_num_t mclk;
    gpio_num_t bclk;
    gpio_num_t ws;
    gpio_num_t dout;
    gpio_num_t din;
    struct {
        uint32_t mclk_inv : 1;
        uint32_t bclk_inv : 1;
        uint32_t ws_inv : 1;
    } invert_flags;
} i2s_std_gpio_config_t;

typedef struct {
    i2s_std_clk_config_t clk_cfg;
    i2s_std_slot_config_t slot_cfg;
    i2s_std_gpio_config_t gpio_cfg;
} i2s_std_config_t;

struct fake_i2s_channel {};
typedef fake_i2s_channel* i2s_chan_handle_t;

namespace fake {

struct I2s {
    fake_i2s_channel handle;
    // Setup, as the firmware called it
    bool created = false;
    i2s_chan_config_t chan = {};
    bool std_mode = false;
    i2s_std_config_t std = {};
    bool enabled = false;  // RUNNING, else READY
    int clock_changes = 0;  // reconfig_std_clock() calls that succeeded
    int slot_changes = 0;
    // What each call returns
    esp_err_t new_channel_error = ESP_OK;
    esp_err_t init_std_error = ESP_OK;
    esp_err_t enable_error = ESP_OK;
    esp_err_t reconfig_clock_error = ESP_OK;
    esp_err_t reconfig_slot_error = ESP_OK;
    esp_err_t write_error = ESP_OK;  // i2s_channel_write() fails with it, writing nothing

    // The DMA buffer: a ring, playing from play_pos, with pending bytes queued after it
    std::vector<uint8_t> ring;
    size_t play_pos = 0;
    size_t pending = 0;
    std::vector<uint8_t> played;  // everything played, in order
    size_t underrun_bytes = 0;  // bytes played with nothing queued: silence, or stale samples
    double frames_owed = 0;  // fractions of a frame not yet played by i2s_play_ms()
};
inline I2s i2s;

inline size_t i2s_frame_bytes() {
    return (i2s.std.slot_cfg.data_bit_width / 8) * (i2s.std.slot_cfg.slot_mode == I2S_SLOT_MODE_STEREO ? 2 : 1);
}

inline size_t i2s_capacity() {
    return i2s.ring.size();
}

// The DMA buffers are made again for the slot setting, empty, as the real driver does when their size changes
inline void i2s_make_ring() {
    i2s.ring.assign(static_cast<size_t>(i2s.chan.dma_desc_num) * i2s.chan.dma_frame_num * i2s_frame_bytes(), 0);
    i2s.play_pos = 0;
    i2s.pending = 0;
}

// Play bytes from the ring, as the hardware does while the channel runs. Nothing plays while it's stopped
inline void i2s_play_bytes(size_t bytes) {
    if (!i2s.enabled || i2s.ring.empty()) {
        return;
    }
    for (size_t i = 0; i < bytes; i++) {
        i2s.played.push_back(i2s.ring[i2s.play_pos]);
        if (i2s.chan.auto_clear) {
            i2s.ring[i2s.play_pos] = 0;
        }
        i2s.play_pos = (i2s.play_pos + 1) % i2s.ring.size();
        if (i2s.pending > 0) {
            i2s.pending--;
        } else {
            i2s.underrun_bytes++;
        }
    }
}

// Play ms of audio at the channel's sample rate and frame size
inline void i2s_play_ms(double ms) {
    i2s.frames_owed += ms * i2s.std.clk_cfg.sample_rate_hz / 1000.0;
    const size_t frames = static_cast<size_t>(i2s.frames_owed);
    i2s.frames_owed -= frames;
    i2s_play_bytes(frames * i2s_frame_bytes());
}

inline size_t i2s_queue(const void* src, size_t size) {
    const uint8_t* bytes = static_cast<const uint8_t*>(src);
    const size_t space = i2s.ring.size() - i2s.pending;
    const size_t count = size < space ? size : space;
    for (size_t i = 0; i < count; i++) {
        i2s.ring[(i2s.play_pos + i2s.pending) % i2s.ring.size()] = bytes[i];
        i2s.pending++;
    }
    return count;
}

}  // namespace fake

inline esp_err_t i2s_new_channel(const i2s_chan_config_t* chan_cfg, i2s_chan_handle_t* ret_tx_handle,
                                 i2s_chan_handle_t* ret_rx_handle) {
    if (fake::i2s.new_channel_error != ESP_OK) {
        return fake::i2s.new_channel_error;
    }
    if (ret_rx_handle != nullptr) {
        return ESP_ERR_NOT_SUPPORTED;  // the fake has a TX channel only
    }
    fake::i2s.created = true;
    fake::i2s.chan = *chan_cfg;
    *ret_tx_handle = &fake::i2s.handle;
    return ESP_OK;
}

inline esp_err_t i2s_channel_init_std_mode(i2s_chan_handle_t handle, const i2s_std_config_t* std_cfg) {
    if (handle != &fake::i2s.handle || !fake::i2s.created) {
        return ESP_ERR_INVALID_ARG;
    }
    if (fake::i2s.init_std_error != ESP_OK) {
        return fake::i2s.init_std_error;
    }
    fake::i2s.std_mode = true;
    fake::i2s.std = *std_cfg;
    fake::i2s_make_ring();
    return ESP_OK;
}

inline esp_err_t i2s_channel_reconfig_std_clock(i2s_chan_handle_t handle, const i2s_std_clk_config_t* clk_cfg) {
    if (handle != &fake::i2s.handle || !fake::i2s.std_mode || fake::i2s.enabled) {
        return ESP_ERR_INVALID_STATE;
    }
    if (fake::i2s.reconfig_clock_error != ESP_OK) {
        return fake::i2s.reconfig_clock_error;
    }
    fake::i2s.std.clk_cfg = *clk_cfg;
    fake::i2s.clock_changes++;
    return ESP_OK;
}

inline esp_err_t i2s_channel_reconfig_std_slot(i2s_chan_handle_t handle, const i2s_std_slot_config_t* slot_cfg) {
    if (handle != &fake::i2s.handle || !fake::i2s.std_mode || fake::i2s.enabled) {
        return ESP_ERR_INVALID_STATE;
    }
    if (fake::i2s.reconfig_slot_error != ESP_OK) {
        return fake::i2s.reconfig_slot_error;
    }
    const size_t old_frame_bytes = fake::i2s_frame_bytes();
    fake::i2s.std.slot_cfg = *slot_cfg;
    if (fake::i2s_frame_bytes() != old_frame_bytes) {
        fake::i2s_make_ring();
    }
    fake::i2s.slot_changes++;
    return ESP_OK;
}

inline esp_err_t i2s_channel_preload_data(i2s_chan_handle_t tx_handle, const void* src, size_t size,
                                          size_t* bytes_loaded) {
    *bytes_loaded = 0;
    if (tx_handle != &fake::i2s.handle || !fake::i2s.std_mode || fake::i2s.enabled) {
        return ESP_ERR_INVALID_STATE;
    }
    *bytes_loaded = fake::i2s_queue(src, size);
    return ESP_OK;
}

inline esp_err_t i2s_channel_enable(i2s_chan_handle_t handle) {
    if (handle != &fake::i2s.handle || !fake::i2s.std_mode || fake::i2s.enabled) {
        return ESP_ERR_INVALID_STATE;
    }
    if (fake::i2s.enable_error != ESP_OK) {
        return fake::i2s.enable_error;
    }
    fake::i2s.enabled = true;
    return ESP_OK;
}

// Stops the channel. The DMA starts from its first buffer again on the next enable, so what was queued and not played
// is dropped (but stays in the ring until overwritten)
inline esp_err_t i2s_channel_disable(i2s_chan_handle_t handle) {
    if (handle != &fake::i2s.handle || !fake::i2s.enabled) {
        return ESP_ERR_INVALID_STATE;
    }
    fake::i2s.enabled = false;
    fake::i2s.play_pos = 0;
    fake::i2s.pending = 0;
    return ESP_OK;
}

// With timeout_ms 0, writes what fits and returns ESP_ERR_TIMEOUT if not everything did
inline esp_err_t i2s_channel_write(i2s_chan_handle_t handle, const void* src, size_t size, size_t* bytes_written,
                                   uint32_t timeout_ms) {
    (void)timeout_ms;
    *bytes_written = 0;
    if (handle != &fake::i2s.handle || !fake::i2s.enabled) {
        return ESP_ERR_INVALID_STATE;
    }
    if (fake::i2s.write_error != ESP_OK) {
        return fake::i2s.write_error;
    }
    *bytes_written = fake::i2s_queue(src, size);
    return *bytes_written == size ? ESP_OK : ESP_ERR_TIMEOUT;
}
