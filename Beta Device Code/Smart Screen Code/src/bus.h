// bus.h
// The RS485 link to the main board's MCU, see ../../SCREEN_PROTOCOL.md. Reads command frames, runs the ones addressed
// to this screen (display.h, audio.h) and replies to them. The MCU is the only master: this screen transmits only to
// reply.
#pragma once

#include "esp_err.h"

namespace bus {

// Start the RS485 UART. Returns ESP_OK, or the UART driver's error
esp_err_t init();

// Read whatever has come in and handle each complete line: run a command addressed to this screen, then reply.
// Non-blocking apart from the command itself (an IMG takes until the image is drawn). Call on every pass of the main
// loop
void update();

}  // namespace bus
