// display.h
// The 7" 1024x600 MIPI-DSI LCD: fullscreen images from the SD card, and the CPR timer, battery voltage and error code
// drawn over them. See the IMG, CLR, TMR, VLT and CODE commands in ../../SCREEN_PROTOCOL.md
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "status.h"

namespace display {

constexpr size_t FILE_NAME_CHARS = 64;  // longest file name under images/ or audio/, with its '\0'
constexpr size_t ERROR_CODE_CHARS = 24;  // longest name and state draw_error_code() takes, without their '\0'

// Start the LCD, its backlight and the hardware JPEG decoder, and fill the screen with black. Returns OK, or DRAW if
// any of it failed (every later display command then fails with DRAW)
Status init();

// Draw images/<file> fullscreen, scaled to the screen if it isn't 1024x600, replacing any text over it. Returns
// once it's on the screen: OK, NOFILE if the file isn't there, DRAW if it won't decode or draw
Status show_image(const char* file);

// Fill the screen with black, replacing the image and any text over it. Returns OK, or DRAW
Status clear();

// Draw the CPR timer, MM:SS (H:MM:SS past an hour), in the bottom-right corner over the current image, restoring the
// image under the timer drawn before. Returns OK, or DRAW
Status draw_timer(uint32_t elapsed_sec);

// Draw "Battery: <volts> V" in the middle of the screen, over the black of clear(), restoring what was under the
// voltage drawn before. nullptr only erases it. Returns OK, or DRAW
Status draw_voltage(const float* volts);

// Draw an error code's name (e.g. "MOTOR_NO_REPLY") over abort.jpg, centered under its "DEVICE ERROR", at half the
// timer's size, and under it "in <state>", the state it happened in (e.g. "ZEROING"), at a third. Restores the image
// under the ones drawn before. Returns OK, or DRAW
Status draw_error_code(const char* name, const char* state);

}  // namespace display
