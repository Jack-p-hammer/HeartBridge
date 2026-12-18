// error_codes.h
#pragma once

// Every function that can fail returns one of these, the most specific that fits: the DEVICE ERROR screen shows its name
// without "ERROR_" (HMI::draw_error_code()), which must be 1 to 24 of A-Z, 0-9 and _ (SCREEN_PROTOCOL.md). The list is
// also turned into names for the console prints, see error_name(). Each needs a route in main.cpp's ERROR_STATE_MAP
#define ERROR_CODE_LIST(X) \
    X(EXIT_UNKNOWN) \
    X(INTERNAL_ERROR)             /* only a bug in this firmware (or corrupted memory) can cause it */ \
    /* Motor, see motor::get_last_error() */ \
    X(ERROR_CAN_INIT_FAILED)      /* the MCU's own CAN-FD peripheral didn't start */ \
    X(ERROR_MOTOR_NO_REPLY)       /* no replies from the moteus: its power, the CAN wiring, or the moteus */ \
    X(ERROR_MOTOR_NOT_ENABLED)    /* the moteus replies, but isn't in position mode */ \
    X(ERROR_LOOP_STALLED)         /* the main loop was held up, so the moteus got no commands */ \
    X(ERROR_MOTOR_UNDERVOLTAGE)   /* a moteus fault, as are the next three */ \
    X(ERROR_MOTOR_OVERVOLTAGE) \
    X(ERROR_MOTOR_OVERTEMP) \
    X(ERROR_MOTOR_FAULT_OTHER)    /* the console print has its fault code */ \
    X(ERROR_MOTOR_BAD_TARGET)     /* a position past either end of the ball screw, refused */ \
    /* Screens, see SCREEN_PROTOCOL.md */ \
    X(ERROR_UNKNOWN_IMAGE)        /* a screen doesn't have the image. Fatal, unlike the others */ \
    X(ERROR_SCREEN1_NO_REPLY) \
    X(ERROR_SCREEN2_NO_REPLY) \
    X(ERROR_SCREEN_DRAW_FAILED)   /* a screen couldn't draw something */ \
    X(ERROR_SCREEN_AUDIO_FAILED)  /* a screen couldn't play a prompt, or doesn't have it */ \
    X(ERROR_SCREEN_BAD_COMMAND)   /* a screen didn't understand a command: its firmware may be older */ \
    X(ERROR_SCREEN_QUEUE_FULL)    /* too many commands waiting to go out */ \
    /* Power, see pmm::get_last_error() and sensing::battery_check() */ \
    X(ERROR_PMM_NO_REPLY) \
    X(ERROR_BATTERY_NO_REPLY) \
    X(ERROR_BATTERY_LOW) \
    /* IMUs, see sensing::init_sensors() and sensing::read_sensors() */ \
    X(ERROR_IMU_U5_NO_REPLY) \
    X(ERROR_IMU_U6_NO_REPLY) \
    X(ERROR_IMU_SETUP_FAILED)     /* an IMU answers, but couldn't be configured or gives no orientation */ \
    X(ERROR_IMU_MOVED)            /* the device wasn't at rest as it powered up */ \
    X(ERROR_IMU_NOT_VERTICAL)     /* the device wasn't standing vertical as it powered up */ \
    X(ERROR_IMU_DISAGREE)         /* the two IMUs measured different verticals */ \
    X(ERROR_IMU_KNEEL_FAILURE)    /* the frame moved under the rescuers kneeling on it, see sensing::_check_sensor_error() */ \
    /* Zeroing, see actuation::zeroing() */ \
    X(ERROR_ZEROING_NO_CONTACT)   /* the plunger reached its travel limit without finding the chest */ \
    X(ERROR_ZEROING_TIMEOUT) \
    X(ZEROING_FINISHED)

enum class ErrorCode {
#define X(name) name,
    ERROR_CODE_LIST(X)
#undef X
    NORMAL_OPERATION = 0x7F
};

// The code's name, e.g. "ERROR_MOTOR_NO_REPLY", for the console prints
inline const char* error_name(ErrorCode error) {
    switch (error) {
#define X(name) case ErrorCode::name: return #name;
        ERROR_CODE_LIST(X)
#undef X
        case ErrorCode::NORMAL_OPERATION: return "NORMAL_OPERATION";
    }
    return "UNKNOWN_ERROR_CODE";
}
