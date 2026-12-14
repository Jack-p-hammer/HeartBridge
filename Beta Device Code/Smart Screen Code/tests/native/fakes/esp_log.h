// esp_log.h
// Native test fake of ESP-IDF's logging: each ESP_LOGx() line goes to fake::console as "E bus: message\n" (the level's
// letter, the tag, the message), where a test can count it. The format is checked like the real macros' (printf)
#pragma once

#include <stdarg.h>
#include <stdio.h>
#include <string>

namespace fake {

inline std::string console;

__attribute__((format(printf, 3, 4))) inline void log(char level, const char* tag, const char* format, ...) {
    char message[512];
    va_list args;
    va_start(args, format);
    vsnprintf(message, sizeof(message), format, args);
    va_end(args);
    console += std::string(1, level) + " " + tag + ": " + message + "\n";
}

}  // namespace fake

#define ESP_LOGE(tag, format, ...) fake::log('E', tag, format, ##__VA_ARGS__)
#define ESP_LOGW(tag, format, ...) fake::log('W', tag, format, ##__VA_ARGS__)
#define ESP_LOGI(tag, format, ...) fake::log('I', tag, format, ##__VA_ARGS__)
#define ESP_LOGD(tag, format, ...) fake::log('D', tag, format, ##__VA_ARGS__)
