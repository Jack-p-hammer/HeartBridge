// esp_codec_dev_defaults.h
// Native test fake of esp_codec_dev's ES8311 driver (Espressif's registry component), with the real types' names and
// fields: the codec's I2C control, its GPIO (the amplifier's enable pin) and the codec interface the firmware calls.
// fake::codec records how it was set up and what it's set to, and each step can be made to fail
#pragma once

#include <stdint.h>
#include <vector>

#define ESP_CODEC_DEV_OK 0
#define ESP_CODEC_DEV_DRV_ERR (-1)
#define ES8311_CODEC_DEFAULT_ADDR (0x30)

typedef struct {
    uint8_t bits_per_sample;
    uint8_t channel;
    uint16_t channel_mask;
    uint32_t sample_rate;
    int mclk_multiple;
} esp_codec_dev_sample_info_t;

typedef struct audio_codec_if_t audio_codec_if_t;
struct audio_codec_if_t {
    int (*enable)(const audio_codec_if_t* h, bool enable);
    int (*set_fs)(const audio_codec_if_t* h, esp_codec_dev_sample_info_t* fs);
    int (*set_vol)(const audio_codec_if_t* h, float db);
};

typedef struct {
    int fake_id;
} audio_codec_ctrl_if_t;

typedef struct {
    int fake_id;
} audio_codec_gpio_if_t;

typedef struct {
    uint8_t port;
    uint8_t addr;
    void* bus_handle;
} audio_codec_i2c_cfg_t;

typedef enum {
    ESP_CODEC_DEV_WORK_MODE_NONE,
    ESP_CODEC_DEV_WORK_MODE_ADC,
    ESP_CODEC_DEV_WORK_MODE_DAC,
    ESP_CODEC_DEV_WORK_MODE_BOTH,
} esp_codec_dev_work_mode_t;

typedef struct {
    float pa_voltage;
    float codec_dac_voltage;
    float pa_gain;
} esp_codec_dev_hw_gain_t;

typedef struct {
    const audio_codec_ctrl_if_t* ctrl_if;
    const audio_codec_gpio_if_t* gpio_if;
    esp_codec_dev_work_mode_t codec_mode;
    int16_t pa_pin;
    bool pa_reverted;
    bool master_mode;
    bool use_mclk;
    bool digital_mic;
    bool invert_mclk;
    bool invert_sclk;
    esp_codec_dev_hw_gain_t hw_gain;
} es8311_codec_cfg_t;

namespace fake {

struct Codec {
    // Setup, as the firmware called it
    bool have_i2c_cfg = false;
    audio_codec_i2c_cfg_t i2c_cfg = {};
    bool made = false;
    es8311_codec_cfg_t cfg = {};
    // What it's set to
    bool enabled = false;
    float volume_db = -100.0f;
    std::vector<esp_codec_dev_sample_info_t> formats;  // every set_fs(), in order
    // Failures
    bool ctrl_fails = false;  // audio_codec_new_i2c_ctrl() returns nullptr
    bool gpio_fails = false;
    bool new_fails = false;   // es8311_codec_new() returns nullptr
    int set_fs_result = ESP_CODEC_DEV_OK;
    int enable_result = ESP_CODEC_DEV_OK;
    int set_vol_result = ESP_CODEC_DEV_OK;
};
inline Codec codec;

inline int codec_enable(const audio_codec_if_t* h, bool enable) {
    (void)h;
    if (codec.enable_result == ESP_CODEC_DEV_OK) {
        codec.enabled = enable;
    }
    return codec.enable_result;
}

inline int codec_set_fs(const audio_codec_if_t* h, esp_codec_dev_sample_info_t* fs) {
    (void)h;
    if (codec.set_fs_result == ESP_CODEC_DEV_OK) {
        codec.formats.push_back(*fs);
    }
    return codec.set_fs_result;
}

inline int codec_set_vol(const audio_codec_if_t* h, float db) {
    (void)h;
    if (codec.set_vol_result == ESP_CODEC_DEV_OK) {
        codec.volume_db = db;
    }
    return codec.set_vol_result;
}

inline const audio_codec_ctrl_if_t codec_ctrl = {1};
inline const audio_codec_gpio_if_t codec_gpio = {2};
inline const audio_codec_if_t codec_if = {codec_enable, codec_set_fs, codec_set_vol};

}  // namespace fake

inline const audio_codec_ctrl_if_t* audio_codec_new_i2c_ctrl(audio_codec_i2c_cfg_t* i2c_cfg) {
    if (fake::codec.ctrl_fails) {
        return nullptr;
    }
    fake::codec.have_i2c_cfg = true;
    fake::codec.i2c_cfg = *i2c_cfg;
    return &fake::codec_ctrl;
}

inline const audio_codec_gpio_if_t* audio_codec_new_gpio(void) {
    return fake::codec.gpio_fails ? nullptr : &fake::codec_gpio;
}

inline const audio_codec_if_t* es8311_codec_new(es8311_codec_cfg_t* codec_cfg) {
    if (fake::codec.new_fails || codec_cfg->ctrl_if == nullptr || codec_cfg->gpio_if == nullptr) {
        return nullptr;
    }
    fake::codec.made = true;
    fake::codec.cfg = *codec_cfg;
    return &fake::codec_if;
}
