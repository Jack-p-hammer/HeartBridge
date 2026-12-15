// pinmap.h
// Native test fake of the stm32duino core's pinmap.h: pin_function(), which screens.cpp uses to hand PD4 to USART2's
// hardware DE. See Arduino.h
#pragma once

#include <Arduino.h>

#define STM_MODE_AF_PP 0x02
// The core packs a pin's mode, pull and alternate function into one int. Kept apart here, so a test can read them back
#define STM_PIN_DATA(mode, pull, afnum) (((mode) << 16) | ((pull) << 8) | (afnum))

namespace fake {
inline std::map<int, int> pin_functions;  // PinName -> its STM_PIN_DATA
}

inline void pin_function(PinName pin, int function) {
    fake::pin_functions[pin] = function;
}
