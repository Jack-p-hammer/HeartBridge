// with_audio.h
// The real audio.cpp, on the fake I2S channel and ES8311 codec, with its prompts on the fake SD card (fake_sd.h).
// reset_audio() puts it back the way it is at power-up, before audio::init(), closing any prompt it had open
#pragma once

#include <algorithm>
#include "native_test.h"

#define fopen fake_sd_fopen
#define fread fake_sd_fread
#define fclose fake_sd_fclose
#include "audio.cpp"
#undef fopen
#undef fread
#undef fclose

inline void reset_audio() {
    if (audio::_file != nullptr) {
        fclose(audio::_file);
    }
    audio::_ready = false;
    audio::_tx = nullptr;
    audio::_codec = nullptr;
    audio::_sample_rate = 0;
    audio::_channels = 0;
    audio::_playing = false;
    audio::_file = nullptr;
    audio::_data_start = 0;
    audio::_data_bytes = 0;
    audio::_silence_bytes = 0;
    audio::_data_left = 0;
    audio::_silence_left = 0;
    audio::_chunk_length = 0;
    audio::_chunk_sent = 0;
}

// Play ms of audio while the main loop runs, calling audio::update() every update_ms, as main.cpp's loop does
inline void run_audio_ms(double ms, double update_ms = 1.0) {
    for (double done = 0; done < ms; done += update_ms) {
        fake::i2s_play_ms(update_ms);
        audio::update();
    }
}

// The bytes played from index start on
inline std::vector<uint8_t> played_from(size_t start) {
    if (start >= fake::i2s.played.size()) {
        return {};
    }
    return std::vector<uint8_t>(fake::i2s.played.begin() + start, fake::i2s.played.end());
}

// Whether bytes starts with prefix
inline bool starts_with(const std::vector<uint8_t>& bytes, const std::vector<uint8_t>& prefix) {
    return bytes.size() >= prefix.size() && std::equal(prefix.begin(), prefix.end(), bytes.begin());
}

// The play a prompt makes: its samples, then repeat_ms of silence, at its rate and frame size
inline std::vector<uint8_t> one_play(const Wav& wav, uint32_t repeat_ms) {
    std::vector<uint8_t> bytes = wav_samples(wav);
    const size_t silence = static_cast<size_t>(static_cast<uint64_t>(repeat_ms) * wav.rate / 1000) * wav.channels * 2;
    bytes.insert(bytes.end(), silence, 0);
    return bytes;
}
