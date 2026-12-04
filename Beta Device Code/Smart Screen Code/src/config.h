// config.h
// This screen's address and the RS485 link's settings, see ../../SCREEN_PROTOCOL.md
#pragma once

#include "driver/uart.h"

// The address this screen answers to: 1 or 2. Set by the build environment, `pio run -e screen1` or `-e screen2`
// (platformio.ini)
#ifndef SCREEN_ADDRESS
#error "SCREEN_ADDRESS isn't set: build with -e screen1 or -e screen2"
#endif
static_assert(SCREEN_ADDRESS == 1 || SCREEN_ADDRESS == 2, "SCREEN_ADDRESS must be 1 or 2");

// RS485, through the board's transceiver, which switches direction by itself. Pins from Waveshare's RS485 example for
// this board (examples/esp-idf/13_rs485_test)
constexpr uart_port_t UART_PORT = UART_NUM_1;
constexpr int RS485_TX_PIN = 27;  // to the transceiver's DI (schematic net 485_RXD)
constexpr int RS485_RX_PIN = 26;  // from the transceiver's RO (schematic net 485_TXD)
constexpr int BAUD = 115200;
