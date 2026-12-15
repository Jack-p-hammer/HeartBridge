// HMI.h
// Human-Machine Interface (HMI): the two smart screens' images and audio prompts (through screens.cpp), the buttons and
// their LEDs, and the alignment lasers.
//
// The screens report how each command went a little later (an image is drawn after its command goes out), so a screen
// function returns NORMAL_OPERATION once its command is queued, and check_screens() reports any failure on a later
// tick.
#pragma once

#include <Arduino.h>
#include <optional>
#include <utility>
#include "Enums/error_codes.h"
#include "Enums/states.h"

namespace HMI {

// Each image, and its file on the screens' SD cards (images/)
#define IMAGE_LIST(X) \
    X(STARTUP, "StartUp.jpg") \
    /* 4-frame unfold animation, cycled by main.cpp */ \
    X(UNFOLD_1, "unfold_1.jpg") \
    X(UNFOLD_2, "unfold_2.jpg") \
    X(UNFOLD_3, "unfold_3.jpg") \
    X(UNFOLD_4, "unfold_4.jpg") \
    X(ALIGNMENT, "alignment.jpg") \
    X(KNEELING, "zeroingPrep.jpg") \
    X(ZEROING, "zeroing.jpg") \
    X(COMPRESSION, "compressions.jpg") \
    X(PAUSE, "paused.jpg") \
    X(ABORT, "abort.jpg") \
    X(KNEEL_FAILURE, "kneelFailure.jpg")

// Each audio prompt, and its file on the screens' SD cards (audio/)
#define AUDIO_PROMPT_LIST(X) \
    X(STARTUP, "startup.wav") \
    X(UNFOLD, "unfoldExpose.wav") \
    X(ALIGNMENT, "alignment.wav") \
    X(KNEELING, "zeroingPrep.wav") \
    X(ZEROING, "zeroing.wav") \
    X(COMPRESSION, "compressions.wav") \
    X(PAUSE, "paused.wav") \
    X(ABORT, "abort.wav") \
    X(KNEEL_FAILURE, "kneelFailure.wav")

enum class Image {
#define X(name, file) name,
    IMAGE_LIST(X)
#undef X
};

enum class AudioPrompt {
#define X(name, file) name,
    AUDIO_PROMPT_LIST(X)
#undef X
};

constexpr float DEFAULT_AUDIO_REPEAT_DELAY_SEC = 1.0f;  // for prompts that don't have a specific one

// Set up the buttons, their LEDs and the lasers (all off), then start the screens (see screens::init(), which waits
// for both to answer, or for the one screens::use_only() picked). Returns NORMAL_OPERATION if successful,
// ERROR_SCREEN1_NO_REPLY or ERROR_SCREEN2_NO_REPLY if a screen didn't answer
ErrorCode init_HMI();

// Service the screens' link. Non-blocking: call on every pass of the main loop, including while it waits out a tick
void update();

// Whether the screens have failed a command since the last call. Call every tick once the HMI is up, so a screen
// failure aborts from any state. Returns NORMAL_OPERATION, ERROR_UNKNOWN_IMAGE (fatal) or
// another of screens::get_last_error()'s errors
ErrorCode check_screens();

// Show an image fullscreen on both screens, replacing any text drawn over the last one. Returns
// NORMAL_OPERATION, or ERROR_SCREEN_QUEUE_FULL if it couldn't be queued
ErrorCode set_image(Image image);

// Fill both screens with black, removing the current image and any text drawn over it. Returns
// NORMAL_OPERATION, or ERROR_SCREEN_QUEUE_FULL if it couldn't be queued
ErrorCode clear_screen();

// Draw the battery voltage in the middle of the black screen (clear_screen()), or erase it. Only redraw when the
// displayed value changes. Use only on the black screen, not over an image.
//   voltage_v: Battery voltage to show, in volts, or none to erase it
// Returns NORMAL_OPERATION, or ERROR_SCREEN_QUEUE_FULL if it couldn't be queued
ErrorCode draw_voltage(std::optional<float> voltage_v);

// Stop the audio prompt that's playing, if any. audio_finished() then reports true. Returns NORMAL_OPERATION, or
// ERROR_SCREEN_QUEUE_FULL if it couldn't be queued
ErrorCode stop_audio();

// Draw elapsed CPR time (MM:SS, or H:MM:SS past an hour) in the bottom right corner over the current image. Only
// redraw when the displayed second changes. Returns NORMAL_OPERATION, or ERROR_SCREEN_QUEUE_FULL if it couldn't be queued
ErrorCode draw_timer(uint32_t elapsed_sec);

// Draw an error's name without its "ERROR_" (e.g. "MOTOR_NO_REPLY") over the ABORT image, centered under its
// "DEVICE ERROR", and under that the state it happened in (e.g. "in ZEROING"). Returns NORMAL_OPERATION, or ERROR_SCREEN_QUEUE_FULL if it couldn't be queued
ErrorCode draw_error_code(ErrorCode error, CPRState state);

// Play an audio prompt on loop. Call once on state entry; restarts from the beginning even for the same prompt.
//   prompt: Audio prompt for the current state
//   repeat_delay_sec: Silence in seconds between repeats; zero, negative or NaN for none
// Returns NORMAL_OPERATION, or ERROR_SCREEN_QUEUE_FULL if it couldn't be queued
ErrorCode set_audio(AudioPrompt prompt, float repeat_delay_sec);

// Set both image and audio prompt for the current state. Call once on state entry. Audio is skipped if the image
// fails. Returns NORMAL_OPERATION, or ERROR_SCREEN_QUEUE_FULL if either couldn't be queued
ErrorCode set_image_audio(Image image, AudioPrompt prompt, float repeat_delay_sec = DEFAULT_AUDIO_REPEAT_DELAY_SEC);

// Enable alignment lasers (PWM at LASER_PWM_FREQUENCY_HZ and LASER_PWM_DUTY_PERCENT). Returns NORMAL_OPERATION
ErrorCode enable_lasers();

// Disable alignment lasers: stop the PWM and drive the laser pin low. Returns NORMAL_OPERATION
ErrorCode disable_lasers();

// Whether the current prompt's speech has played once on every screen in use, ignoring its file's trailing silence
// (AUDIO_TRAILING_SILENCE_SEC). Only reports elapsed time; playback keeps looping. False until the screens reply to the
// prompt's command. True if no audio is playing (none set or stopped)
bool audio_finished();

// Each button shares its ground with its LED, so a button only registers while its LED is enabled. Enable a button
// before expecting input from it and disable it otherwise. Disabling also forgets a held press, so it can't trip on
// release later; enabling doesn't (main.cpp enables every tick). Each returns NORMAL_OPERATION
ErrorCode enable_next_button();
ErrorCode disable_next_button();
ErrorCode enable_pause_button();
ErrorCode disable_pause_button();

// Whether the Next button was just released (trips on release, not press). Non-blocking. Returns NORMAL_OPERATION,
// and true only on the read where the button is released
std::pair<ErrorCode, bool> next_button_pressed();

// Whether the Pause button was just released (trips on release, not press). Non-blocking. Returns NORMAL_OPERATION,
// and true only on the read where the button is released
std::pair<ErrorCode, bool> pause_button_pressed();

// Whether Next and Pause just became held together. Non-blocking. Unlike the single-button readers, trips on press, as
// soon as both are held. Both buttons must be enabled. Trips once per dual hold: one must be let go before it can trip
// again. Shares the lockout. Returns NORMAL_OPERATION, and true only on the read where both buttons become held
std::pair<ErrorCode, bool> both_buttons_pressed();

}  // namespace HMI
