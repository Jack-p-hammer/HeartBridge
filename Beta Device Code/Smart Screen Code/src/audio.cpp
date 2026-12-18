// audio.cpp
// This file owns the I2S channel to the ES8311 (rather than the BSP's), for a DMA buffer big enough that the main loop
// can top it up between commands without a task of its own. The codec's registers are set through esp_codec_dev's
// ES8311 driver, which also switches the NS4150B amplifier.
#include "audio.h"

#include <stdio.h>
#include <string.h>
#include "board.h"
#include "driver/i2s_std.h"
#include "esp_codec_dev_defaults.h"
#include "esp_log.h"
#include "display.h"

namespace audio {
namespace {

const char* const TAG = "audio";

constexpr char AUDIO_FOLDER[] = "/audio/";  // on the SD card
// Speaker volume, in dB from full scale. The Pi played the prompts at full volume
constexpr float VOLUME_DB = 0.0f;
// I2S DMA buffer: 8 x 1023 frames, 371 ms of the 22.05 kHz prompts (186 ms at 44.1 kHz). update() must top it up within
// that, so it covers the longest command (an IMG, tens of ms). 1023 frames is the most a descriptor holds in stereo
constexpr uint32_t DMA_DESCRIPTORS = 8;
constexpr uint32_t DMA_FRAMES = 1023;
constexpr size_t CHUNK_BYTES = 4096;  // read from the file at a time. A multiple of every frame size (2 or 4 bytes)
constexpr uint32_t MIN_FRAME_BYTES = 2;  // 16-bit mono
constexpr uint32_t MAX_FRAME_BYTES = 4;  // 16-bit stereo
constexpr uint32_t DMA_BUFFER_BYTES = DMA_DESCRIPTORS * DMA_FRAMES * MAX_FRAME_BYTES;  // the most it holds
// The most chunks that fill the DMA buffer: every chunk holds at least a frame. Filling it stops there, and update()
// writes the rest
constexpr uint32_t DMA_FILL_CHUNKS = DMA_BUFFER_BYTES / MIN_FRAME_BYTES + 1;
// The most chunks before a .wav's samples: "fmt ", then a few of metadata (LIST, fact and the like) in a usual file
constexpr int MAX_WAV_CHUNKS = 16;
// The biggest chunk fseek() can skip, with its padding: its offset is a long, 32 bits on the ESP32-P4
constexpr uint32_t MAX_WAV_CHUNK_BYTES = INT32_MAX - 1;
constexpr uint32_t MIN_SAMPLE_RATE = 8000;
constexpr uint32_t MAX_SAMPLE_RATE = 48000;
constexpr uint32_t START_SAMPLE_RATE = 22050;  // what the I2S clock starts at, the prompts' rate
constexpr uint16_t WAV_FORMAT_PCM = 1;
constexpr uint16_t WAV_FORMAT_EXTENSIBLE = 0xFFFE;

bool _ready = false;  // init() succeeded
i2s_chan_handle_t _tx = nullptr;
const audio_codec_if_t* _codec = nullptr;
uint32_t _sample_rate = 0;  // what I2S and the codec are set to
uint16_t _channels = 0;

// The prompt playing
bool _playing = false;
FILE* _file = nullptr;
long _data_start = 0;  // the samples' offset in the file
uint32_t _data_bytes = 0;  // bytes of samples, whole frames
uint32_t _silence_bytes = 0;  // bytes of silence between plays
uint32_t _data_left = 0;  // bytes of the file still to play this time through
uint32_t _silence_left = 0;  // bytes of silence still to play before the next play

// The chunk going into the DMA buffer
uint8_t _chunk[CHUNK_BYTES];
size_t _chunk_length = 0;
size_t _chunk_sent = 0;

struct WavFormat {
    uint32_t sample_rate;
    uint16_t channels;
    long data_start;
    uint32_t data_bytes;
};


uint16_t _le16(const uint8_t* bytes) {
    return static_cast<uint16_t>(bytes[0] | (bytes[1] << 8));
}


uint32_t _le32(const uint8_t* bytes) {
    return bytes[0] | (bytes[1] << 8) | (bytes[2] << 16) | (static_cast<uint32_t>(bytes[3]) << 24);
}


// Read a .wav's "fmt " chunk of size bytes, from just after its header, leaving the file at the next chunk. Returns OK,
// or AUDIO if it isn't 16-bit PCM the codec takes
Status _read_fmt_chunk(FILE* file, uint32_t size, WavFormat* format) {
    uint8_t fmt[16];
    if (size < sizeof(fmt) || fread(fmt, 1, sizeof(fmt), file) != sizeof(fmt)) {
        return Status::AUDIO;
    }
    const uint16_t encoding = _le16(fmt);
    format->channels = _le16(fmt + 2);
    format->sample_rate = _le32(fmt + 4);
    const uint16_t bits = _le16(fmt + 14);
    if ((encoding != WAV_FORMAT_PCM && encoding != WAV_FORMAT_EXTENSIBLE) || bits != 16 ||
        format->channels < 1 || format->channels > 2 || format->sample_rate < MIN_SAMPLE_RATE ||
        format->sample_rate > MAX_SAMPLE_RATE) {
        ESP_LOGE(TAG, "Unsupported .wav: format %u, %u-bit, %u channels, %lu Hz. It must be 16-bit PCM, mono "
                 "or stereo, %lu to %lu Hz", encoding, bits, format->channels,
                 static_cast<unsigned long>(format->sample_rate), static_cast<unsigned long>(MIN_SAMPLE_RATE),
                 static_cast<unsigned long>(MAX_SAMPLE_RATE));
        return Status::AUDIO;
    }
    if (fseek(file, (size - sizeof(fmt)) + (size & 1), SEEK_CUR) != 0) {
        return Status::AUDIO;
    }
    return Status::OK;
}


// Find the samples of a .wav's "data" chunk of size bytes, from just after its header: the file's position, and whole
// frames of the format's channels, but no more than the file holds, in case the header's size is wrong. Returns OK, or
// AUDIO if there are none
Status _read_data_chunk(FILE* file, uint32_t size, WavFormat* format) {
    format->data_start = ftell(file);
    if (format->data_start < 0 || fseek(file, 0, SEEK_END) != 0) {
        return Status::AUDIO;
    }
    const long file_bytes = ftell(file);
    const uint32_t available = file_bytes > format->data_start ? file_bytes - format->data_start : 0;
    const uint32_t data_bytes = size < available ? size : available;
    const uint32_t frame_bytes = format->channels * 2;
    format->data_bytes = data_bytes - data_bytes % frame_bytes;
    if (format->data_bytes == 0) {
        ESP_LOGE(TAG, "No samples in the .wav");
        return Status::AUDIO;
    }
    return Status::OK;
}


// Read a .wav file's header, finding its samples (data_start and data_bytes). Returns OK, or AUDIO if it isn't 16-bit PCM the codec
// takes
Status _read_wav_header(FILE* file, WavFormat* format) {
    uint8_t header[12];
    if (fread(header, 1, sizeof(header), file) != sizeof(header) || memcmp(header, "RIFF", 4) != 0 ||
        memcmp(header + 8, "WAVE", 4) != 0) {
        ESP_LOGE(TAG, "Not a .wav file");
        return Status::AUDIO;
    }
    bool have_format = false;
    for (int chunk = 0; chunk < MAX_WAV_CHUNKS; chunk++) {
        uint8_t chunk_header[8];
        if (fread(chunk_header, 1, sizeof(chunk_header), file) != sizeof(chunk_header)) {
            ESP_LOGE(TAG, "No samples in the .wav");
            return Status::AUDIO;
        }
        const uint32_t size = _le32(chunk_header + 4);
        if (size > MAX_WAV_CHUNK_BYTES) {
            ESP_LOGE(TAG, "Corrupt .wav: a chunk of %lu bytes", static_cast<unsigned long>(size));
            return Status::AUDIO;
        }
        if (memcmp(chunk_header, "fmt ", 4) == 0 && size >= 16) {
            const Status status = _read_fmt_chunk(file, size, format);
            if (status != Status::OK) {
                return status;
            }
            have_format = true;
        } else if (memcmp(chunk_header, "data", 4) == 0) {
            if (!have_format) {
                ESP_LOGE(TAG, "No format before the samples in the .wav");
                return Status::AUDIO;
            }
            return _read_data_chunk(file, size, format);
        } else if (fseek(file, size + (size & 1), SEEK_CUR) != 0) {  // chunks are padded to even sizes
            return Status::AUDIO;
        }
    }
    ESP_LOGE(TAG, "No samples in the .wav's first %d chunks", MAX_WAV_CHUNKS);
    return Status::AUDIO;
}


// Set I2S and the codec to a sample rate and channel count. The I2S channel must be disabled. Returns OK or AUDIO
Status _set_format(uint32_t sample_rate, uint16_t channels) {
    if (sample_rate == _sample_rate && channels == _channels) {
        return Status::OK;
    }
    const i2s_std_clk_config_t clock = I2S_STD_CLK_DEFAULT_CONFIG(sample_rate);
    const i2s_std_slot_config_t slot = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(
        I2S_DATA_BIT_WIDTH_16BIT, channels == 1 ? I2S_SLOT_MODE_MONO : I2S_SLOT_MODE_STEREO);
    esp_codec_dev_sample_info_t codec_format = {};
    codec_format.bits_per_sample = 16;
    codec_format.channel = static_cast<uint8_t>(channels);
    codec_format.sample_rate = sample_rate;
    if (i2s_channel_reconfig_std_clock(_tx, &clock) != ESP_OK || i2s_channel_reconfig_std_slot(_tx, &slot) != ESP_OK ||
        _codec->set_fs(_codec, &codec_format) != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "Can't set the audio to %lu Hz, %u channels", static_cast<unsigned long>(sample_rate), channels);
        _sample_rate = 0;  // unknown, so the next call sets it again
        return Status::AUDIO;
    }
    _sample_rate = sample_rate;
    _channels = channels;
    return Status::OK;
}


// Fill _chunk with what plays next: the file, or the silence after it. Returns its length, 0 if the file can't be
// read
size_t _fill_chunk() {
    if (_data_left == 0 && _silence_left == 0) {
        // The next play, from the start
        if (fseek(_file, _data_start, SEEK_SET) != 0) {
            return 0;
        }
        _data_left = _data_bytes;
    }
    if (_data_left > 0) {
        const size_t read = fread(_chunk, 1, _data_left < CHUNK_BYTES ? _data_left : CHUNK_BYTES, _file);
        _data_left -= read;
        if (_data_left == 0) {
            _silence_left = _silence_bytes;
        }
        return read;
    }
    const size_t length = _silence_left < CHUNK_BYTES ? _silence_left : CHUNK_BYTES;
    memset(_chunk, 0, length);
    _silence_left -= length;
    return length;
}


// Stop the prompt, if any, and close its file. The I2S channel is left disabled
void _stop_playing() {
    if (_tx != nullptr) {
        (void)i2s_channel_disable(_tx);  // fails harmlessly if it's already disabled
    }
    if (_file != nullptr) {
        (void)fclose(_file);  // read only: nothing to lose
        _file = nullptr;
    }
    _playing = false;
    _chunk_length = 0;
    _chunk_sent = 0;
}


// Fill the whole (disabled) DMA buffer with silence, then start I2S, so the codec keeps its clocks and the stale
// samples left in the buffer don't play. Returns false if I2S didn't start
bool _start_silence() {
    memset(_chunk, 0, sizeof(_chunk));
    size_t loaded = sizeof(_chunk);
    for (uint32_t chunk = 0; chunk < DMA_FILL_CHUNKS && loaded == sizeof(_chunk); chunk++) {
        if (i2s_channel_preload_data(_tx, _chunk, sizeof(_chunk), &loaded) != ESP_OK) {
            break;
        }
    }
    if (i2s_channel_enable(_tx) != ESP_OK) {
        ESP_LOGE(TAG, "I2S failed to start: the codec has no clock until the next prompt");
        return false;
    }
    return true;
}


// I2S to the codec, Philips 16-bit at START_SAMPLE_RATE, as Waveshare's board support package sets it up. Left
// disabled. Returns false if it failed
bool _init_i2s() {
    i2s_chan_config_t channel_config = I2S_CHANNEL_DEFAULT_CONFIG(I2S_NUM_AUTO, I2S_ROLE_MASTER);
    channel_config.dma_desc_num = DMA_DESCRIPTORS;
    channel_config.dma_frame_num = DMA_FRAMES;
    channel_config.auto_clear = true;  // silence if update() ever falls behind, rather than the old samples again
    i2s_std_config_t std_config = {
        .clk_cfg = I2S_STD_CLK_DEFAULT_CONFIG(START_SAMPLE_RATE),
        .slot_cfg = I2S_STD_PHILIPS_SLOT_DEFAULT_CONFIG(I2S_DATA_BIT_WIDTH_16BIT, I2S_SLOT_MODE_MONO),
        .gpio_cfg = {
            .mclk = board::I2S_MCLK_PIN,
            .bclk = board::I2S_BCLK_PIN,
            .ws = board::I2S_WS_PIN,
            .dout = board::I2S_DOUT_PIN,
            .din = I2S_GPIO_UNUSED,  // the microphones' codec, unused
            .invert_flags = {.mclk_inv = false, .bclk_inv = false, .ws_inv = false},
        },
    };
    esp_err_t error = i2s_new_channel(&channel_config, &_tx, nullptr);
    if (error == ESP_OK) {
        error = i2s_channel_init_std_mode(_tx, &std_config);
    }
    if (error != ESP_OK) {
        ESP_LOGE(TAG, "I2S failed to start: %s", esp_err_to_name(error));
        return false;
    }
    return true;
}


// The ES8311 codec over I2C at START_SAMPLE_RATE, mono, and the amplifier's enable pin, as Waveshare's board support
// package sets them up. Returns false if it failed
bool _init_codec() {
    i2c_master_bus_handle_t i2c_bus = nullptr;
    const esp_err_t error = board::init_i2c(&i2c_bus);
    if (error != ESP_OK) {
        ESP_LOGE(TAG, "I2C failed to start: %s", esp_err_to_name(error));
        return false;
    }
    audio_codec_i2c_cfg_t i2c_config = {};
    i2c_config.port = board::I2C_PORT;
    i2c_config.addr = ES8311_CODEC_DEFAULT_ADDR;
    i2c_config.bus_handle = i2c_bus;
    es8311_codec_cfg_t codec_config = {};
    codec_config.ctrl_if = audio_codec_new_i2c_ctrl(&i2c_config);
    codec_config.gpio_if = audio_codec_new_gpio();
    codec_config.codec_mode = ESP_CODEC_DEV_WORK_MODE_DAC;
    codec_config.pa_pin = board::POWER_AMP_PIN;
    codec_config.pa_reverted = false;
    codec_config.master_mode = false;
    codec_config.use_mclk = true;
    codec_config.hw_gain.pa_voltage = 5.0f;
    codec_config.hw_gain.codec_dac_voltage = 3.3f;
    if (codec_config.ctrl_if != nullptr && codec_config.gpio_if != nullptr) {
        _codec = es8311_codec_new(&codec_config);
    }
    esp_codec_dev_sample_info_t codec_format = {};
    codec_format.bits_per_sample = 16;
    codec_format.channel = 1;
    codec_format.sample_rate = START_SAMPLE_RATE;
    if (_codec == nullptr || _codec->set_fs(_codec, &codec_format) != ESP_CODEC_DEV_OK ||
        _codec->enable(_codec, true) != ESP_CODEC_DEV_OK || _codec->set_vol(_codec, VOLUME_DB) != ESP_CODEC_DEV_OK) {
        ESP_LOGE(TAG, "ES8311 codec failed to start");
        return false;
    }
    return true;
}


// Fill the whole (disabled) DMA buffer with the prompt from its start, so it starts as soon as I2S does and none of the
// last one is left in the buffer. Returns false if the file can't be read
bool _preload_prompt() {
    for (uint32_t chunk = 0; chunk < DMA_FILL_CHUNKS; chunk++) {
        if (_chunk_sent == _chunk_length) {
            _chunk_length = _fill_chunk();
            _chunk_sent = 0;
            if (_chunk_length == 0) {
                return false;
            }
        }
        size_t loaded = 0;
        if (i2s_channel_preload_data(_tx, _chunk + _chunk_sent, _chunk_length - _chunk_sent, &loaded) != ESP_OK) {
            break;
        }
        _chunk_sent += loaded;
        if (_chunk_sent < _chunk_length) {
            break;  // the DMA buffer is full
        }
    }
    return true;
}

}  // namespace


Status init() {
    if (!_init_i2s()) {
        return Status::AUDIO;
    }
    _sample_rate = START_SAMPLE_RATE;
    _channels = 1;
    if (!_start_silence()) {  // the codec is set up with its clock running, as in the BSP
        return Status::AUDIO;
    }
    if (!_init_codec()) {
        return Status::AUDIO;
    }
    _ready = true;
    ESP_LOGI(TAG, "Audio ready");
    return Status::OK;
}


Status play(const char* file, uint32_t repeat_ms, uint32_t* length_ms) {
    if (!_ready) {
        return Status::AUDIO;
    }
    _stop_playing();

    char path[sizeof(board::SD_MOUNT_POINT) + sizeof(AUDIO_FOLDER) + display::FILE_NAME_CHARS];
    const int length = snprintf(path, sizeof(path), "%s%s%s", board::SD_MOUNT_POINT, AUDIO_FOLDER, file);
    if (length < 0 || static_cast<size_t>(length) >= sizeof(path)) {
        ESP_LOGE(TAG, "File name too long: %s", file);
        (void)_start_silence();  // logs its own failure, and NOFILE is the reply
        return Status::NOFILE;
    }
    _file = fopen(path, "rb");
    if (_file == nullptr) {
        (void)_start_silence();  // logs its own failure, and NOFILE is the reply
        return Status::NOFILE;
    }
    WavFormat format = {};
    Status status = _read_wav_header(_file, &format);
    if (status == Status::OK) {
        status = _set_format(format.sample_rate, format.channels);
    }
    if (status != Status::OK) {
        _stop_playing();
        (void)_start_silence();  // logs its own failure, and status is the reply
        return status;
    }

    const uint32_t frame_bytes = format.channels * 2;
    _data_start = format.data_start;
    _data_bytes = format.data_bytes;
    _silence_bytes = static_cast<uint32_t>(static_cast<uint64_t>(repeat_ms) * format.sample_rate / 1000) * frame_bytes;
    _data_left = 0;
    _silence_left = 0;
    *length_ms = static_cast<uint32_t>(static_cast<uint64_t>(_data_bytes / frame_bytes) * 1000 / format.sample_rate);

    // Starts now, as the reply goes out
    if (!_preload_prompt()) {
        ESP_LOGE(TAG, "%s: read failed", path);
        _stop_playing();
        (void)_start_silence();  // logs its own failure
        return Status::AUDIO;
    }
    if (i2s_channel_enable(_tx) != ESP_OK) {
        _stop_playing();
        return Status::AUDIO;
    }
    _playing = true;
    return Status::OK;
}


void stop() {
    if (_playing) {
        _stop_playing();
        (void)_start_silence();  // logs its own failure. The next prompt starts I2S again, checked
    }
}


void update() {
    for (uint32_t chunk = 0; chunk < DMA_FILL_CHUNKS && _playing; chunk++) {
        if (_chunk_sent == _chunk_length) {
            _chunk_length = _fill_chunk();
            _chunk_sent = 0;
            if (_chunk_length == 0) {
                ESP_LOGE(TAG, "Reading the prompt failed, stopped it");
                stop();
                return;
            }
        }
        // Without waiting: a timeout is the DMA buffer being full, with what fitted written
        size_t written = 0;
        const esp_err_t error = i2s_channel_write(_tx, _chunk + _chunk_sent, _chunk_length - _chunk_sent, &written, 0);
        if (error != ESP_OK && error != ESP_ERR_TIMEOUT) {
            ESP_LOGE(TAG, "I2S write failed: %s, stopped the prompt", esp_err_to_name(error));
            stop();
            return;
        }
        _chunk_sent += written;
        if (_chunk_sent < _chunk_length) {
            return;  // the DMA buffer is full
        }
    }
}

}  // namespace audio
