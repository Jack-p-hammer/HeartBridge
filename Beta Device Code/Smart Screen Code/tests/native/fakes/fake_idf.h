// fake_idf.h
// Shared by the fakes of the ESP-IDF calls board.cpp makes (LDO, SDMMC and FAT, LEDC, MIPI-DSI and the EK79007 panel,
// I2C): each records its call in fake::idf.calls, in order, and returns the error a test put in fake::idf.errors under
// its name, if any. So one test can fail any step of the board's bring-up
#pragma once

#include <map>
#include <string>
#include <vector>
#include "esp_err.h"

namespace fake {

struct Idf {
    std::vector<std::string> calls;  // every call, by function name, in order
    std::map<std::string, esp_err_t> errors;  // function name -> what it returns instead of doing its work
};
inline Idf idf;

// Record a call to function. Returns the error a test set for it, or ESP_OK
inline esp_err_t idf_call(const char* function) {
    idf.calls.push_back(function);
    const auto error = idf.errors.find(function);
    return error == idf.errors.end() ? ESP_OK : error->second;
}

}  // namespace fake
