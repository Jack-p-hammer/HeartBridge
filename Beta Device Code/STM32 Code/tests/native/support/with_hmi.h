// with_hmi.h
// The real HMI.cpp, on the real screens.cpp and the fake smart screens (with_screens.h), compiled into the test.
// reset_hmi() puts its file-local state back the way it is at power-up
#pragma once

#include "with_screens.h"
#include "HMI.cpp"

inline void reset_hmi() {
    HMI::_audio_playing = false;
    HMI::_last_press_ms = 0;
    HMI::_lockout_started = false;
    HMI::_next_held = false;
    HMI::_pause_held = false;
    HMI::_both_held = false;
}

// Run the HMI for ms milliseconds of fake time, calling HMI::update() every millisecond like the main loop does
inline void run_hmi_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        fake::now_ms++;
        HMI::update();
    }
}

// HMI::init_HMI(), which waits for the screens (see init_screens())
inline ErrorCode init_hmi() {
    fake::ms_per_millis_call = 1;
    const ErrorCode error = HMI::init_HMI();
    fake::ms_per_millis_call = 0;
    return error;
}
