// audio.h
// The audio prompts: .wav files from the SD card, looped through the ES8311 codec and the NS4150B amplifier to the
// speaker. See the AUD and AUDSTOP commands in ../../SCREEN_PROTOCOL.md. Playback runs from update() in the main loop,
// with the I2S DMA buffer holding enough to cover a command (such as drawing an image) in between.
#pragma once

#include <stdint.h>
#include "status.h"

namespace audio {

constexpr uint32_t MAX_REPEAT_MS = 600000;  // longest silence AUD takes between plays (10 minutes)

// Start the codec, the amplifier and I2S. Returns OK, or AUDIO if any of it failed (every later AUD then fails with
// AUDIO)
Status init();

// Play audio/<file> on loop from its start, with repeat_ms of silence between plays, replacing whatever was playing.
// The file must be 16-bit PCM, mono or stereo, at any rate the codec takes (8 to 48 kHz). length_ms gets the length of
// one play without the silence. Returns OK, NOFILE if the file isn't there, or AUDIO if it won't play
Status play(const char* file, uint32_t repeat_ms, uint32_t* length_ms);

// Stop the prompt playing, if any
void stop();

// Keep the prompt playing: refill the I2S buffer from the file, or with the silence between plays. Non-blocking. Call
// on every pass of the main loop
void update();

}  // namespace audio
