// test_08_usb_cdc
// Tier 0 (MCU board and ST-LINK, plus a USB-C cable from the MCU board to the computer running run_bench.py): the
// board's USB-C port as a USB serial device, the mcu_usb_console build's console.
//
// Built by [env:real_hw_t0_usb] in platformio.ini, with USB CDC on. There `Serial` is the USB port, so the bench's
// console moves to Serial1, the same USART1 and ST-LINK port as every other test (BENCH_SERIAL).
//
// The board prints BENCH,USB_WAIT. run_bench.py then finds the board's USB serial port (STMicroelectronics VID 0x0483,
// PID 0x5740), opens it, and sends ECHO_BYTES, which the board echoes back. run_bench.py checks every byte and records
// the throughput. The USB clock (HSI48) trimmed by the host's start-of-frame packets (CRS) is checked too.
//
// The USB-C cable carries data only here: the MCU board takes its power from the MCU connector.
//
// Needs: the MCU board's USB-C plugged into this computer (a data cable, not a charge-only one), on top of tier 0's
// setup: the main board powered, nothing in its ports.
#include <Arduino.h>
#include <unity.h>

#include "bench.h"

namespace {

constexpr uint32_t HOST_OPEN_TIMEOUT_MS = 20000;  // for the computer to enumerate the board and run_bench.py to open it
constexpr uint32_t ECHO_BYTES = 65536;            // must match run_bench.py's USB_ECHO_BYTES
constexpr uint32_t ECHO_TIMEOUT_MS = 20000;
constexpr uint32_t CRS_SETTLE_MS = 200;           // the CRS trims from the host's 1 kHz start-of-frame packets

bool _host_opened = false;

}  // namespace


void test_usb_host_opens_the_port() {
    SerialUSB.begin();
    BENCH_SERIAL.print("BENCH,USB_WAIT,test_08_usb_cdc\r\n");
    BENCH_SERIAL.flush();
    const uint32_t start_ms = millis();
    while (millis() - start_ms < HOST_OPEN_TIMEOUT_MS) {
        if (SerialUSB) {  // the host has opened the port (DTR set)
            _host_opened = true;
            break;
        }
    }
    bench::metric("usb_open_ms", millis() - start_ms, "ms");
    TEST_ASSERT_TRUE_MESSAGE(_host_opened,
                             "the computer never opened the board's USB serial port: is the MCU board's USB-C plugged "
                             "into it?");
}


void test_usb_echo() {
    if (!_host_opened) {
        TEST_IGNORE_MESSAGE("no USB connection");
    }
    uint8_t buffer[256];
    uint32_t echoed = 0;
    const uint32_t start_ms = millis();
    while (echoed < ECHO_BYTES && millis() - start_ms < ECHO_TIMEOUT_MS) {
        const int available = SerialUSB.available();
        if (available <= 0) {
            continue;
        }
        const size_t n = SerialUSB.readBytes(buffer, min(static_cast<size_t>(available), sizeof(buffer)));
        size_t written = 0;
        while (written < n && millis() - start_ms < ECHO_TIMEOUT_MS) {
            written += SerialUSB.write(buffer + written, n - written);
        }
        echoed += n;
    }
    SerialUSB.flush();
    bench::metric("usb_bytes_echoed", echoed, "bytes");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(ECHO_BYTES, echoed, "the board didn't receive all the bytes run_bench.py sent");
}


// HSI48 clocks USB. The CRS (clock recovery system) trims it from the host's start-of-frame packets: once USB is up
// it must report sync OK, with no sync errors or misses
void test_usb_clock_trimmed() {
    if (!_host_opened) {
        TEST_IGNORE_MESSAGE("no USB connection");
    }
    CRS->ICR = CRS_ICR_SYNCOKC | CRS_ICR_SYNCWARNC | CRS_ICR_ERRC | CRS_ICR_ESYNCC;
    delay(CRS_SETTLE_MS);
    const uint32_t isr = CRS->ISR;
    const uint32_t trim = (CRS->CR & CRS_CR_TRIM) >> CRS_CR_TRIM_Pos;
    bench::metric("crs_trim", trim, "code");
    bench::metric("crs_sync_ok", (isr & CRS_ISR_SYNCOKF) ? 1 : 0, "bit");
    bench::metric("crs_sync_errors", (isr & (CRS_ISR_SYNCERR | CRS_ISR_SYNCMISS)) ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(isr & CRS_ISR_SYNCOKF, "the CRS never synced to the host's start-of-frame packets");
    TEST_ASSERT_FALSE_MESSAGE(isr & (CRS_ISR_SYNCERR | CRS_ISR_SYNCMISS), "CRS sync errors");
}


void setup() {
    bench::begin("test_08_usb_cdc");
    UNITY_BEGIN();
    RUN_TEST(test_usb_host_opens_the_port);
    RUN_TEST(test_usb_echo);
    RUN_TEST(test_usb_clock_trimmed);
    UNITY_END();
    bench::end();
}


void loop() {}
