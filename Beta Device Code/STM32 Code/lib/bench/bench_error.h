// bench_error.h
// Force-included into every file of the test builds (see build_flags in platformio.ini), so the core's Error_Handler()
// reports and resets instead of looping forever. The core is built with NDEBUG, which turns Error_Handler() into an
// inline endless loop unless it's defined first. See bench_error_handler() in bench.cpp
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

void bench_error_handler(const char* file, int line) __attribute__((noreturn));

#ifdef __cplusplus
}
#endif
