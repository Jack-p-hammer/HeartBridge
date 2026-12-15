// debug_print.h
// Console prints, the beta device's stand-in for the Pi's logging (there's no SD card to log to). Each line is
// "<seconds since power-up> - <LEVEL> - <message>", e.g. "12.345 - INFO - Sensors initialized", with printf-style
// formatting.
//
// Printed over Serial: the ST-LINK's virtual COM port (USART1), or the MCU board's USB-C port when built with the
// mcu_usb_console environment (see platformio.ini). Build with -D DEBUG_PRINT=0 to turn every print off.
#pragma once

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>

#ifndef DEBUG_PRINT
#define DEBUG_PRINT 1
#endif

constexpr uint32_t DEBUG_PRINT_BAUD = 115200;  // must match monitor_speed in platformio.ini
constexpr size_t DEBUG_PRINT_LINE_CHARS = 200;  // longer messages are cut short

// Start the console. Call once, before anything prints
inline void debug_print_begin() {
#if DEBUG_PRINT
    Serial.begin(DEBUG_PRINT_BAUD);
#endif
}

// Print one line at a level ("DEBUG", "INFO", ...). Use the LOG_* macros below rather than calling this
inline void debug_print(const char* level, const char* format, ...) {
#if DEBUG_PRINT
    char message[DEBUG_PRINT_LINE_CHARS];
    va_list args;
    va_start(args, format);
    vsnprintf(message, sizeof(message), format, args);
    va_end(args);
    const unsigned long now_ms = millis();
    Serial.printf("%lu.%03lu - %s - %s\r\n", now_ms / 1000UL, now_ms % 1000UL, level, message);
#else
    (void)level;
    (void)format;
#endif
}

#define LOG_DEBUG(...) debug_print("DEBUG", __VA_ARGS__)
#define LOG_INFO(...) debug_print("INFO", __VA_ARGS__)
#define LOG_WARNING(...) debug_print("WARNING", __VA_ARGS__)
#define LOG_ERROR(...) debug_print("ERROR", __VA_ARGS__)
#define LOG_CRITICAL(...) debug_print("CRITICAL", __VA_ARGS__)
