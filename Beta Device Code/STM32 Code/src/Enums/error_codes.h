// error_codes.h
#pragma once

// Every function that can fail returns one of these. The list is also turned into names for the console prints, see
// error_name()
#define ERROR_CODE_LIST(X) \
    X(EXIT_UNKNOWN) \
    X(ERROR_INIT_FAILURE) \
    X(ERROR_UNKNOWN_IMAGE)      /* a screen doesn't have the image. Fatal, unlike ERROR_SCREEN_FAILURE */ \
    X(ERROR_SCREEN_FAILURE)     /* a screen failed a command or stopped replying, see SCREEN_PROTOCOL.md */ \
    X(ERROR_SENSOR_FAILURE) \
    X(ERROR_IMU_KNEEL_FAILURE)  /* the frame moved under the rescuers kneeling on it, see sensing::check_sensor_error() */ \
    X(ERROR_MOTOR_FAILURE) \
    X(ERROR_ZEROING_FAILURE) \
    X(ERROR_LOW_BATTERY) \
    X(ERROR_PMM_FAILURE)        /* the PMM35 stopped answering on SMBus, see pmm::get_last_error() */ \
    X(ZEROING_FINISHED)

enum class ErrorCode {
#define X(name) name,
    ERROR_CODE_LIST(X)
#undef X
    NORMAL_OPERATION = 0x7F
};

// The code's name, e.g. "ERROR_MOTOR_FAILURE", for the console prints
inline const char* error_name(ErrorCode error) {
    switch (error) {
#define X(name) case ErrorCode::name: return #name;
        ERROR_CODE_LIST(X)
#undef X
        case ErrorCode::NORMAL_OPERATION: return "NORMAL_OPERATION";
    }
    return "UNKNOWN_ERROR_CODE";
}
