// unity_config.cpp
// See unity_config.h. The console (BENCH_SERIAL) is shared with bench.h, which starts it in bench::begin(). Only for the
// real-hardware tests: the native unit tests (no ARDUINO) use Unity's own output
#ifdef ARDUINO

#include <Arduino.h>

#include "bench.h"
#include "unity_config.h"

extern "C" {

void unityOutputStart(unsigned long baudrate) {
    (void)baudrate;  // bench::CONSOLE_BAUD, the same
    bench::console_begin();
}

void unityOutputChar(unsigned int c) {
    BENCH_SERIAL.write(static_cast<char>(c));
}

void unityOutputFlush(void) {
    BENCH_SERIAL.flush();
}

void unityOutputComplete(void) {
    BENCH_SERIAL.flush();
}

}  // extern "C"

#endif  // ARDUINO
