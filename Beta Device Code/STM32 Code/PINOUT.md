# STM32 pinout

The MCU board's STM32G431VBT6 (LQFP100) and where each pin goes on the main board. The circuits behind the signals are explained in the [main board](../../hardware/pcb/main-board/README.md) and [MCU board](../../hardware/pcb/mcu-board/README.md) READMEs. The firmware's copy of this table is `src/pins.h`.

The pins were read from the KiCad netlists on `main` (MCU board at `3d97bd6`, main board at `0916a93`). Where the assembled boards differ from the KiCad files, this file describes the assembled boards.

The board is built with the **STM32G431VBT6** (JLC's stock). The MCU board's schematic and exported BoM still say STM32G441VBT6, which is pin-compatible and only adds the AES block. Alternate functions (AF) are from the STM32G4 datasheet: check them in CubeMX before relying on them.

## Main board signals (through the 2x25 board-to-board connector J2)

| Signal | MCU pin | Peripheral (AF) | J2 pin | Main board | Notes |
|---|---|---|---|---|---|
| RX_CAN | PD0 (82) | FDCAN1_RX (AF9) | 19 | U8 ATA6563 RXD | moteus CAN-FD |
| TX_CAN | PD1 (83) | FDCAN1_TX (AF9) | 21 | U8 ATA6563 TXD | |
| CAN Standby | PD3 (85) | GPIO out | 23 | U8 STBY | low = normal, high = standby |
| USART_TX | PD5 (87) | USART2_TX (AF7) | 33 | U7 THVD1439 D | RS485 to both screens (J15, J16 in parallel) |
| USART_RX | PD6 (88) | USART2_RX (AF7) | 40 | U7 THVD1439 R | |
| Screen_Data_Dir | PD4 (86) | USART2_RTS_DE (AF7), or GPIO | 26 | U7 DE and /RE (tied) | high = transmit. Hardware DE can drive it. R19 (10k) pulls it low, so U7 listens until the MCU drives the pin. R20 (10k pull-up) is DNP: with both fitted the line idled at 1.65 V |
| I2C_SCL | PC8 (67) | I2C3_SCL (AF8) | 5 | U5, U6 LSM6DSV16X; J11 PMM port pin 3 (33 Ohm) | |
| I2C_SDA | PC9 (68) | I2C3_SDA (AF8) | 3 | U5, U6 LSM6DSV16X; J11 PMM port pin 2 (33 Ohm) | U5 at 0x6B (SA0 high), U6 at 0x6A (SA0 low) |
| Go_Button | PD8 (55) | GPIO in | 16 | J12 pin 3, 0.1 uF to GND | the "Next" button |
| Go_Enable | PB12 (51) | GPIO out | 18 | Q3 gate (10k pull-down): switches the button's and LED's ground | high = LED on and button live |
| Stop_Button | PD9 (56) | GPIO in | 22 | J10 pin 3, 0.1 uF to GND | the "Pause" button |
| Stop_Enable | PB13 (52) | GPIO out | 37 | Q2 gate (10k pull-down), same as Go | |
| Laser_PWM | PB14 (53) | TIM15_CH1 (AF1) or TIM1_CH2N (AF6) | 32 | Q4 gate (10k pull-down), low-side switch for J13 (+3.3 V through R31 0 Ohm) | |
| PGOOD | PE4 (3) | GPIO in | 41 | U4 MAX42406 5 V buck PGOOD (R4 pull-up) | |
| PMM_RST | PC11 (80) | GPIO | 24 | J11 PMM port pin 4 | J11: 2 SDA, 3 SCL, 4 PMM_RST, 5 LED5 (through R14), 6 GND |
| Knee 1-4 | PA3 (25), PD13 (60), PC7 (66), PD12 (59) | GPIO in | 28, 29, 31, 35 | J7 pins 8, 6, 4, 2 (each next to a GND pin) | switch inputs to GND |
| Hip 1 1, 1 2, 2 1, 2 2 | PD10 (57), PD11 (58), PE0 (97), PD2 (84) | GPIO in | 8, 10, 12, 13 | J9 pins 8, 6, 4, 2 | switch inputs to GND |
| Pad 1-4 | PD14 (61), PC6 (65), PC1 (16), PA5 (27) | GPIO in | 36, 38, 43, 44 | J8 pins 8, 6, 4, 2 | switch inputs to GND |
| Force_AIn | PA1 (21) | ADC12_IN2 | 7 | **not connected on the main board** | |
| Chest_Switch | PB15 (54) | GPIO in | 15 | **not connected on the main board** | |
| spare_PA2, PA8, PA15, PB7, PB10, PB11, PC0, PC10 | | | 27, 11, 47, 48, 45, 46, 42, 17 | not connected | spare |

J2 power:

- **Pins 2 and 4:** +5 V, from the main board to the MCU board.
- **Pin 1:** +3.3 V from the MCU board's regulator. The main board doesn't connect it: it makes its own 3.3 V.
- **GND:** pins 6, 9, 14, 20, 25, 30, 34 and 39. Pins 49 and 50 are also GND on the MCU board, but the main board leaves them open.

`Force_AIn` and `Chest_Switch` are left open on purpose: neither is used. The hinge and pad inputs (Knee, Hip, Pad) are for switches that aren't fitted yet, and the firmware doesn't read them.

## MCU board only

| Signal | MCU pin | Peripheral (AF) | Notes |
|---|---|---|---|
| LED_STATUS | PB0 (32) | GPIO out | green, high = on |
| LED_FAULT | PB1 (33) | GPIO out | red, high = on |
| VCP_TX / VCP_RX | PA9 (70) / PA10 (71) | USART1 (AF7) | the console: on the debug connector, through the STLINK-V3's virtual COM port |
| USB_DN / USB_DP | PA11 (72) / PA12 (73) | USB FS device | USB-C (USB0), Rd pull-downs on CC |
| SWDIO / SWCLK / SWO | PA13 / PA14 / PB3 | SWD | DEBUG1 (ST 14-pin STDC14) |
| NRST, BOOT0 | PG10 (14), PB8 (95) | | BOOT0 button |
| HSE_IN / HSE_OUT | PF0 (12) / PF1 (13) | HSE | 8 MHz crystal |
| GPIO header J3 | PC2, PC3, PA4, PA6, PA7, PC4, PC5, PE7-PE15 | | pins 3-18, in this order; 1, 2 = +3.3 V; 19, 20 = GND |

## Smart screens (Waveshare ESP32-P4-WIFI6-Touch-LCD-7B)

- RS485 uses a THVD1406 or MAX13487 transceiver. Both switch direction automatically, so the screen has no DE pin to drive.
- **Termination: R27 is DNP** (not fitted), although the KiCad files show it fitted. It's 120 Ohm across A-B on the main board, and each screen board already has its own 120 Ohm terminator.
  - The MCU sits at the junction of the Y-split, so the two screens are the ends of the bus. The ends are the only places a terminator belongs.
  - With R27 fitted, the bus would have three 120 Ohm terminators, 40 Ohm in all. That's below the 54 Ohm the RS485 spec sizes drivers for, so U7 draws extra current and the signal swing between A and B shrinks.
  - At 115200 baud over short cables, reflections don't matter either way.
- **Bias: leave R_Opt1 and R_Opt2 unfitted.** They're 10k from B to GND and from A to GND. Pulling both lines down doesn't fail-safe bias the bus (that needs A pulled up and B pulled down). The THVD1439 and the screens' transceivers already handle an idle bus by themselves.
- Audio: ES8311 codec, NS4150B amp, ES7210 mic ADC. MicroSD slot. An ESP32-C6 handles Wi-Fi.
