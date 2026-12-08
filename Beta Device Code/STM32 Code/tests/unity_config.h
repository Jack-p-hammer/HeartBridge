// unity_config.h
// Unity's output for the real-hardware tests: Serial, the ST-LINK's virtual COM port, which run_bench.py and
// `pio test` read. PlatformIO compiles this folder's top-level files into every test. The native unit tests
// (tests/native/, no ARDUINO) keep Unity's own output, to the console
#ifndef UNITY_CONFIG_H
#define UNITY_CONFIG_H

#ifdef ARDUINO

#ifdef __cplusplus
extern "C" {
#endif

void unityOutputStart(unsigned long baudrate);
void unityOutputChar(unsigned int c);
void unityOutputFlush(void);
void unityOutputComplete(void);

#ifdef __cplusplus
}
#endif

#define UNITY_OUTPUT_START() unityOutputStart(115200UL)
#define UNITY_OUTPUT_CHAR(c) unityOutputChar(c)
#define UNITY_OUTPUT_FLUSH() unityOutputFlush()
#define UNITY_OUTPUT_COMPLETE() unityOutputComplete()

#endif  // ARDUINO

#endif  // UNITY_CONFIG_H
