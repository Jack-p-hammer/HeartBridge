// states.h
#pragma once

// The state machine's states (main.cpp). The list is also turned into names for the console prints, see state_name()
#define CPR_STATE_LIST(X) \
    X(INIT_STARTUP) \
    X(WAIT) \
    X(STARTUP) \
    X(UNFOLD_CUT_CLOTHES) \
    X(ALIGNMENT) \
    X(KNEELING) \
    X(ZEROING) \
    X(COMPRESSION) \
    X(PAUSE) \
    X(ABORT) \
    X(KNEEL_FAILURE) \
    X(RESET_DEVICE)

enum class CPRState {
#define X(name) name,
    CPR_STATE_LIST(X)
#undef X
};

// The state's name, e.g. "ZEROING", for the console prints
inline const char* state_name(CPRState state) {
    switch (state) {
#define X(name) case CPRState::name: return #name;
        CPR_STATE_LIST(X)
#undef X
    }
    return "UNKNOWN_STATE";
}
