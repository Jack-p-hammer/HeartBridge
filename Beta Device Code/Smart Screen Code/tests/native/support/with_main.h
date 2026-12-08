// with_main.h
// The real main.cpp with every real module (with_board.h, with_bus.h): the whole screen firmware, on the fakes.
// app_main() never returns, so run_app() runs it for a number of passes of its loop: each pass's vTaskDelay(1) is one
// 1 ms tick, in which the fake I2S plays 1 ms of audio, then the test's each_pass() can send the next frames. After the
// last pass the fake vTaskDelay() throws, which ends app_main()
#pragma once

#include <functional>
#include "with_board.h"
#include "with_bus.h"

#include "main.cpp"

struct LoopStopped {};

// Every module back to power-up, before app_main(). Call before reset_fakes(), which needs the files closed
inline void reset_main() {
    reset_bus();
    reset_audio();
    reset_display();
}

// Run app_main() for passes passes of its loop. each_pass(pass) is called at the end of each, counting from 1
inline void run_app(int passes, const std::function<void(int)>& each_pass = nullptr) {
    int pass = 0;
    fake::rtos.on_delay = [&]() {
        pass++;
        fake::i2s_play_ms(1);
        if (each_pass) {
            each_pass(pass);
        }
        if (pass >= passes) {
            throw LoopStopped();
        }
    };
    try {
        app_main();
    } catch (const LoopStopped&) {
    }
    fake::rtos.on_delay = nullptr;
}
