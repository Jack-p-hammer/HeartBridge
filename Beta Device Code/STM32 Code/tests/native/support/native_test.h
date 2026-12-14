// native_test.h
// Shared by every native test: Unity, the fakes, and reset_fakes() to put the fake hardware back the way it powers up.
// Each test's setUp() calls reset_fakes() and the reset of each src/ module it includes (with_*.h), since a module's
// state outlives one test the way it would outlive one tick. See tests/native/README.md
#pragma once

#include <Arduino.h>
#include <LSM6DSV16XSensor.h>
#include <MoteusStm32Fdcan.h>
#include <Wire.h>
#include <pinmap.h>
#include <unity.h>

#include "Enums/error_codes.h"

inline void reset_fakes() {
    fake::now_ms = 0;
    fake::extra_us = 0;
    fake::ms_per_millis_call = 0;
    fake::pin_modes.clear();
    fake::pin_levels.clear();
    fake::pin_inputs.clear();
    fake::pin_writes.clear();
    fake::read_hook = nullptr;
    fake::console.clear();
    fake::console_begun = false;
    fake::pwm = fake::Pwm();
    fake::screen_bus = fake::ScreenBus();
    fake::fdcan = fake::Fdcan();
    fake_usart2 = USART_TypeDef{};
    fake::pin_functions.clear();
    fake::moteus = fake::Moteus();
    fake::smbus = fake::Smbus();
    for (fake::Imu& imu : fake::imus) {
        imu = fake::Imu();
    }
    fake::rcc = fake::Rcc();
}

// How many console lines at a level ("ERROR", "WARNING", ...) contain text
inline int count_logs(const char* level, const char* text) {
    int count = 0;
    const std::string level_marker = std::string(" - ") + level + " - ";
    size_t start = 0;
    while (start < fake::console.size()) {
        size_t end = fake::console.find('\n', start);
        if (end == std::string::npos) {
            end = fake::console.size();
        }
        const std::string line = fake::console.substr(start, end - start);
        if (line.find(level_marker) != std::string::npos && line.find(text) != std::string::npos) {
            count++;
        }
        start = end + 1;
    }
    return count;
}

// Unity assert for an ErrorCode, printing names
#define TEST_ASSERT_ERROR(expected, actual)                                                                    \
    do {                                                                                                       \
        const ErrorCode expected_code_ = (expected);                                                           \
        const ErrorCode actual_code_ = (actual);                                                               \
        if (expected_code_ != actual_code_) {                                                                  \
            char message_[96];                                                                                 \
            snprintf(message_, sizeof(message_), "expected %s, got %s", error_name(expected_code_),            \
                     error_name(actual_code_));                                                                \
            TEST_FAIL_MESSAGE(message_);                                                                       \
        }                                                                                                      \
    } while (0)
