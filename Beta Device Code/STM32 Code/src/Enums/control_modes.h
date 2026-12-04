// control_modes.h
#pragma once

// What the plunger should be doing, see motor::set_target(). The list is also turned into names for the console
// prints, see control_mode_name()
#define CONTROL_MODE_LIST(X) \
    X(ZEROING)          /* hold just below the top of the ball screw, where the descent starts */ \
    X(ZEROING_DESCENT)  /* constant-velocity, force-capped descent until sensing sees the chest-contact current spike */ \
    X(COMPRESSIONS) \
    X(HOLD_POSITION) \
    X(PAUSE_RETRACT) \
    X(ABORT_RETRACT)

enum class ControlMode {
#define X(name) name,
    CONTROL_MODE_LIST(X)
#undef X
};

// The mode's name, e.g. "COMPRESSIONS", for the console prints
inline const char* control_mode_name(ControlMode mode) {
    switch (mode) {
#define X(name) case ControlMode::name: return #name;
        CONTROL_MODE_LIST(X)
#undef X
    }
    return "UNKNOWN_CONTROL_MODE";
}
