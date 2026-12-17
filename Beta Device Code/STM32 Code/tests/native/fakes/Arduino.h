// Arduino.h
// Native test fake of the stm32duino core: only what src/ uses, run on the computer instead of the MCU. The firmware's
// sources compile against these headers unchanged, and each fake keeps its state in namespace fake so a test can set
// up what the hardware does and check what the firmware did. reset_fakes() (native_test.h) puts it all back.
//
// The fakes are header-only (inline functions and variables), since each test is one translation unit that includes
// the src/ files it tests, see tests/native/README.md
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdarg>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <functional>
#include <map>
#include <optional>
#include <string>
#include <tuple>
#include <utility>
#include <vector>
#include <math.h>
#include <string.h>

#include "fake_hal.h"

// The core's C++ min() and max() are std's
using std::max;
using std::min;

#define HIGH 0x1
#define LOW 0x0
#define INPUT 0x0
#define OUTPUT 0x1
#define INPUT_PULLUP 0x2
#define INPUT_PULLDOWN 0x3
#define OUTPUT_OPEN_DRAIN 0x4

#ifndef PI
#define PI 3.1415926535897932384626433832795
#endif
#define RAD_TO_DEG 57.295779513082320876798154814105
#define degrees(rad) ((rad) * RAD_TO_DEG)

// MinGW's C library has no strsep() (newlib, the MCU's, does)
#if defined(_WIN32)
inline char* strsep(char** stringp, const char* delim) {
    char* start = *stringp;
    if (start == nullptr) {
        return nullptr;
    }
    char* end = start + strcspn(start, delim);
    if (*end != '\0') {
        *end = '\0';
        *stringp = end + 1;
    } else {
        *stringp = nullptr;
    }
    return start;
}
#endif

// --- Pins: Arduino pin numbers, 16 per port ---
#define FAKE_PORT_PINS(port, base) \
    constexpr uint32_t P##port##0 = (base) + 0, P##port##1 = (base) + 1, P##port##2 = (base) + 2, \
        P##port##3 = (base) + 3, P##port##4 = (base) + 4, P##port##5 = (base) + 5, P##port##6 = (base) + 6, \
        P##port##7 = (base) + 7, P##port##8 = (base) + 8, P##port##9 = (base) + 9, P##port##10 = (base) + 10, \
        P##port##11 = (base) + 11, P##port##12 = (base) + 12, P##port##13 = (base) + 13, P##port##14 = (base) + 14, \
        P##port##15 = (base) + 15;
FAKE_PORT_PINS(A, 0)
FAKE_PORT_PINS(B, 16)
FAKE_PORT_PINS(C, 32)
FAKE_PORT_PINS(D, 48)
FAKE_PORT_PINS(E, 64)
#undef FAKE_PORT_PINS

// The core's PinName: a pin and which of its alternate functions. Only the ones src/ names
constexpr int PIN_NAME_ALT1 = 0x1000;  // added to a pin's number for its first alternate PinName
enum PinName : int {
    NC = -1,
    PB_14_ALT1 = PIN_NAME_ALT1 + 30,  // PB14 as TIM15_CH1
};

inline PinName digitalPinToPinName(uint32_t pin) {
    return static_cast<PinName>(pin);
}

// The core's timer channel modes. Only the ones src/ uses
enum TimerModes_t {
    TIMER_OUTPUT_DISABLED,
    TIMER_OUTPUT_COMPARE_PWM1,
};

namespace fake {

// --- HardwareTimer: only the lasers' PWM (TIM15), see the class below ---
struct Pwm {
    bool running = false;   // between setPWM() and pause()
    uint32_t channel = 0;
    PinName pin = NC;  // the pin setPWM() was given
    // The pin the timer drives: set when setMode() hands it to the timer, NC again once pinMode() makes it a GPIO
    PinName routed_pin = NC;
    TimerModes_t mode = TIMER_OUTPUT_DISABLED;  // the channel's mode, which pause() leaves alone, like the core's
    uint32_t frequency_hz = 0;
    uint32_t duty_percent = 0;
    int set_calls = 0;
    int pause_calls = 0;
};
inline Pwm pwm;

// --- Clock ---
inline uint32_t now_ms = 0;   // millis()
inline uint32_t extra_us = 0;  // microseconds on top of now_ms, from delayMicroseconds()
// Added to the clock after every millis() call, for code that busy-waits on millis() (screens::init()).
// 0 leaves the clock to the test
inline uint32_t ms_per_millis_call = 0;

// --- GPIO ---
inline std::map<uint32_t, int> pin_modes;   // pin -> last pinMode()
inline std::map<uint32_t, int> pin_levels;  // pin -> last digitalWrite()
inline std::map<uint32_t, int> pin_inputs;  // pin -> what digitalRead() returns. Unset pins read their last write, or HIGH
inline std::vector<std::pair<uint32_t, int>> pin_writes;  // every digitalWrite(), in order
inline std::function<int(uint32_t)> read_hook;  // when set, digitalRead() returns this instead

// --- Console (Serial, where debug_print.h prints) ---
inline std::string console;
inline bool console_begun = false;

}  // namespace fake

inline uint32_t millis() {
    const uint32_t now = fake::now_ms;
    fake::now_ms += fake::ms_per_millis_call;
    return now;
}

inline uint32_t micros() {
    return fake::now_ms * 1000u + fake::extra_us;
}

inline void delay(uint32_t ms) {
    fake::now_ms += ms;
}

inline void delayMicroseconds(uint32_t us) {
    fake::extra_us += us;
}

// Like the core's, also takes the pin off a timer that drove it
inline void pinMode(uint32_t pin, uint32_t mode) {
    fake::pin_modes[pin] = static_cast<int>(mode);
    if (fake::pwm.routed_pin != NC && static_cast<uint32_t>(fake::pwm.routed_pin % PIN_NAME_ALT1) == pin) {
        fake::pwm.routed_pin = NC;
    }
}

inline void digitalWrite(uint32_t pin, uint32_t level) {
    fake::pin_levels[pin] = static_cast<int>(level);
    fake::pin_writes.emplace_back(pin, static_cast<int>(level));
}

inline int digitalRead(uint32_t pin) {
    if (fake::read_hook) {
        return fake::read_hook(pin);
    }
    const auto input = fake::pin_inputs.find(pin);
    if (input != fake::pin_inputs.end()) {
        return input->second;
    }
    const auto level = fake::pin_levels.find(pin);
    return level != fake::pin_levels.end() ? level->second : HIGH;
}

// --- Serial: the console. Everything printed lands in fake::console ---
class FakeSerial {
public:
    void begin(unsigned long baud) {
        (void)baud;
        fake::console_begun = true;
    }

    int printf(const char* format, ...) __attribute__((format(printf, 2, 3))) {
        char text[512];
        va_list args;
        va_start(args, format);
        const int length = vsnprintf(text, sizeof(text), format, args);
        va_end(args);
        fake::console += text;
        return length;
    }

    size_t write(char c) {
        fake::console += c;
        return 1;
    }

    void flush() {}
};
inline FakeSerial Serial;

// --- HardwareTimer: only the lasers' PWM (TIM15) ---
struct TIM_TypeDef {
    int number;
};
inline TIM_TypeDef fake_tim15{15};
#define TIM15 (&fake_tim15)

// The fake keeps its state in fake::pwm (above, for pinMode())
class HardwareTimer {
public:
    explicit HardwareTimer(TIM_TypeDef* instance) {
        (void)instance;
    }

    // Like the core's: hands the pin to the timer, unless the mode is disabled or the pin NC
    void setMode(uint32_t channel, TimerModes_t mode, PinName pin = NC) {
        fake::pwm.channel = channel;
        fake::pwm.mode = mode;
        if (mode != TIMER_OUTPUT_DISABLED && pin != NC) {
            fake::pwm.routed_pin = pin;
        }
    }

    // Like the core's (4.30100), only calls setMode(), and so only hands the pin to the timer, when the channel isn't
    // already in PWM mode
    void setPWM(uint32_t channel, PinName pin, uint32_t frequency, uint32_t dutycycle) {
        if (fake::pwm.mode != TIMER_OUTPUT_COMPARE_PWM1) {
            setMode(channel, TIMER_OUTPUT_COMPARE_PWM1, pin);
        }
        fake::pwm.running = true;
        fake::pwm.channel = channel;
        fake::pwm.pin = pin;
        fake::pwm.frequency_hz = frequency;
        fake::pwm.duty_percent = dutycycle;
        fake::pwm.set_calls++;
    }

    void pause() {
        fake::pwm.running = false;
        fake::pwm.pause_calls++;
    }
};

// --- Uart: only the screens' RS485 link (USART2). What the firmware writes lands in fake::screen_bus.tx, a line at a
// time in fake::screen_bus.lines; bytes queued in fake::screen_bus.rx are what it reads ---
namespace fake {
struct ScreenBus {
    bool begun = false;
    uint32_t baud = 0;
    std::string tx;  // everything written
    std::vector<std::string> lines;  // each complete line written, without its "\n"
    std::deque<char> rx;  // waiting to be read
    // Called with each complete line written (without its "\n"), e.g. to queue a screen's reply in rx
    std::function<void(const std::string&)> responder;
};
inline ScreenBus screen_bus;
}  // namespace fake

class Uart {
public:
    Uart(uint32_t rx_pin, uint32_t tx_pin) {
        (void)rx_pin;
        (void)tx_pin;
    }

    void begin(unsigned long baud) {
        fake::screen_bus.begun = true;
        fake::screen_bus.baud = baud;
    }

    size_t write(const char* text) {
        const size_t length = strlen(text);
        for (size_t i = 0; i < length; i++) {
            fake::screen_bus.tx += text[i];
            if (text[i] == '\n') {
                fake::screen_bus.lines.push_back(_line);
                const std::string line = _line;
                _line.clear();
                if (fake::screen_bus.responder) {
                    fake::screen_bus.responder(line);
                }
            } else {
                _line += text[i];
            }
        }
        return length;
    }

    int available() {
        return static_cast<int>(fake::screen_bus.rx.size());
    }

    int read() {
        if (fake::screen_bus.rx.empty()) {
            return -1;
        }
        const char c = fake::screen_bus.rx.front();
        fake::screen_bus.rx.pop_front();
        return static_cast<unsigned char>(c);
    }

private:
    std::string _line;
};
