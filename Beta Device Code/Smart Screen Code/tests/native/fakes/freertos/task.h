// freertos/task.h
// Native test fake of vTaskDelay(): it records each delay and calls fake::rtos.on_delay, which is how a test runs
// main.cpp's loop that never returns one pass at a time (the hook throws to stop it)
#pragma once

#include <functional>
#include <vector>
#include "freertos/FreeRTOS.h"

namespace fake {

struct Rtos {
    std::vector<TickType_t> delays;  // every vTaskDelay(), in order
    std::function<void()> on_delay;  // called after recording each one
};
inline Rtos rtos;

}  // namespace fake

inline void vTaskDelay(TickType_t ticks) {
    fake::rtos.delays.push_back(ticks);
    if (fake::rtos.on_delay) {
        fake::rtos.on_delay();
    }
}
