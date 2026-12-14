// pins.h
// The STM32G431VBT6's pins, as wired on the MCU board and the main board. See PINOUT.md for where each one goes.
#pragma once

#include <Arduino.h>

// --- Moteus, CAN-FD (main board U8 ATA6563), see motor.cpp ---
constexpr uint32_t CAN_RX_PIN = PD0;       // FDCAN1_RX, AF9
constexpr uint32_t CAN_TX_PIN = PD1;       // FDCAN1_TX, AF9
constexpr uint32_t CAN_STANDBY_PIN = PD3;  // low = normal, high = standby

// --- Smart screens, RS485 (main board U7 THVD1439), see screens.cpp ---
constexpr uint32_t SCREEN_RX_PIN = PD6;  // USART2_RX
constexpr uint32_t SCREEN_TX_PIN = PD5;  // USART2_TX
constexpr uint32_t SCREEN_DE_PIN = PD4;  // USART2_DE (AF7), driven by the UART itself: high = transmit. The main
                                         // board's R19 pulls it low (receive) until then

// --- IMUs, I2C3 (main board U5 and U6, LSM6DSV16X), see sensing.cpp ---
constexpr uint32_t IMU_SDA_PIN = PC9;
constexpr uint32_t IMU_SCL_PIN = PC8;

// --- Buttons and their LEDs (main board J12 Go, J10 Stop), see HMI.cpp ---
// Each enable switches its button's and LED's ground (Q3, Q2), so a button only reads while it's enabled
constexpr uint32_t NEXT_BTN_PIN = PD8;      // Go_Button, active low
constexpr uint32_t PAUSE_BTN_PIN = PD9;     // Stop_Button, active low
constexpr uint32_t NEXT_ENABLE_PIN = PB12;  // Go_Enable, high = LED on and button live
constexpr uint32_t PAUSE_ENABLE_PIN = PB13; // Stop_Enable, likewise

// --- Alignment lasers (main board Q4, J13), see HMI.cpp ---
constexpr uint32_t LASER_PIN = PB14;  // Laser_PWM, high = lasers on
// The same pin as TIM15_CH1, so the PWM comes from a plain channel rather than TIM1's complementary one
constexpr PinName LASER_PWM_PIN = PB_14_ALT1;

// --- MCU board LEDs, see main.cpp ---
constexpr uint32_t STATUS_LED_PIN = PB0;  // green, high = on
constexpr uint32_t FAULT_LED_PIN = PB1;   // red, high = on

// --- RRC PMM35 battery module on the main board's J11 (PMM Port), see pmm.cpp ---
// J11's SMBus is the IMUs' I2C3 above: J11 pin 2 is SDA and pin 3 SCL, each through a 33 ohm resistor (R21, R18) with
// the main board's 2.2k pull-ups to 3.3 V (R22, R16). J11 pin 5 drives the main board's LED5, not the MCU
constexpr uint32_t PMM_RST_PIN = PC11;  // J2 pin 24 to J11 pin 4, the PMM's NRST. No pull on either board. Leave
                                        // high-impedance: low resets the PMM

// --- Hinge limit switches (main board J7 Knee, J9 Hip, J8 Pad), switches to GND. See sensing::check_hinges() ---
constexpr uint32_t HINGE_SWITCH_PINS[] = {
    PA3, PD13, PC7, PD12,   // Knee 1-4
    PD10, PD11, PE0, PD2,   // Hip 1 1, Hip 1 2, Hip 2 1, Hip 2 2
    PD14, PC6, PC1, PA5,    // Pad 1-4
};

// --- Not used yet ---
// PE4: PGOOD from the main board's 5 V buck (U4), input
// PA1: Force_AIn and PB15: Chest_Switch, not connected on the main board
// PB7 and PA15 (I2C1 SDA and SCL): J2 pins 48 and 47, not connected on the main board
