# MCU board

The MCU board carries the beta device's microcontroller, an STM32G431VBT6, with its clock, 3.3 V regulator, debug connector, and USB-C port. It plugs into the [main board](../main-board/README.md), which has the power input and all the circuits the MCU controls. The firmware is in [`STM32 Code`](../../../Beta%20Device%20Code/STM32%20Code/README.md).

| | |
|---|---|
| Size | 89.4 x 41.8 mm, 1.6 mm thick |
| Layers | 4: signals and ground pour, ground, 3.3 V, signals and ground pour |
| Design tool | KiCad 10. Open `CPR Machine MCU Board.kicad_pro` |
| Assembly | JLCPCB, except J2 and J3, which aren't in its BoM and are fitted separately |

> **The board needs the main board for power.** Neither its USB-C port nor an ST-LINK powers it.

## Block diagram

```mermaid
flowchart LR
    j2p["J2 pins 2, 4<br/>+5 V from the main board"] --> ldo["LDO0<br/>3.3 V regulator"] --> |"F1 250 mA"| v33["+3.3 V"]
    v33 --> mcu["MCU0<br/>STM32G431VBT6"]
    v33 --> fb["FB1 ferrite"] --> vdda["+3.3VA<br/>analog supply"] --> mcu
    y1["Y1 8 MHz crystal"] --> mcu
    dbg["DEBUG1<br/>ST-LINK, console"] --- mcu
    usb["USB0 USB-C<br/>data only"] --- mcu
    boot["BOOT0 button"] --> mcu
    mcu --- leds["LED2 status,<br/>LED3 fault"]
    mcu --- j2s["J2 signals<br/>to the main board"]
    mcu --- j3["J3 spare GPIO"]
```

## How it joins the main board

The two boards join through J2, a 2x25 connector: a socket on the underside of this board and a pin header on the main board. The three mounting holes line up with H2, H3, and H4 on the main board.

Having the MCU on its own board means JLCPCB can assemble its fine-pitch parts while the main board is assembled in-house, and either board can be replaced without the other. This is a prototyping measure, and this board will be merged with the main board for the next revision of the main board.

## Connectors, button, and LEDs

| Ref | What it is | Purpose |
|---|---|---|
| J2 | 2x25 socket, 2.54 mm, on the underside | Power in and every signal to the main board. The pinout is in the [main board's README](../main-board/README.md#j2-mcu-board) |
| J3 | 2x10 header, 2.54 mm | 16 spare GPIO pins, for expansion |
| DEBUG1 | 14-pin 1.27 mm STDC14 | An STLINK-V3: flashing, debugging, trace output (SWO), reset, and the console on its virtual COM port. For now, used as the external USB port |
| USB0 | USB-C | USB 2.0 full-speed data. An alternative console |
| BOOT0 | Push button | Hold it during a reset to start ST's built-in bootloader instead of the firmware |
| LED1 | Green | 3.3 V present |
| LED2 | Green, PB0 | Status. Blinks while the firmware's main loop runs |
| LED3 | Red, PB1 | Fault. On after an abort or a fatal error |

**J3's pins:**

| Pin | Signal | Pin | Signal |
|---|---|---|---|
| 1 | 3.3 V | 2 | 3.3 V |
| 3 | PC2 | 4 | PC3 |
| 5 | PA4 | 6 | PA6 |
| 7 | PA7 | 8 | PC4 |
| 9 | PC5 | 10 | PE7 |
| 11 | PE8 | 12 | PE9 |
| 13 | PE10 | 14 | PE11 |
| 15 | PE12 | 16 | PE13 |
| 17 | PE14 | 18 | PE15 |
| 19 | GND | 20 | GND |

J2 carries more spares: PA2, PA8, PA15, PB7, PB10, PB11, PC0, and PC10 reach the main board but connect to nothing there. The MCU pin behind every signal, with its peripheral, is in [`PINOUT.md`](../../../Beta%20Device%20Code/STM32%20Code/PINOUT.md).

## Circuits and design decisions

### Microcontroller (MCU0)

- **Peripherals the design uses:** FDCAN for the moteus (CAN-FD), a USART with hardware driver enable for RS485, I2C for the IMUs and PMM, a timer channel for the lasers, and USB.
- **STM32G431 instead of STM32G441.** The schematic, PCB, and exported BoM name the STM32G441VBT6. JLCPCB had none in stock, so the boards are built with the STM32G431VBT6. It's pin-compatible, and only lacks the AES encryption block, which the firmware doesn't use. All future boards will use the G431.
- **`VBAT` is tied to 3.3 V,** so there's no battery-backed clock or memory.

### Power

- **Regulator:** LDO0 (LDK130, 3.3 V, 300 mA) runs from the main board's 5 V, through F1 (250 mA). The main board also has a 250 mA fuse (F7) on this board's 5 V. This is redundant and will be resolved in the future.
- **3.3 V stays on this board.** J2 pin 1 carries it out, but the main board leaves that pin unused and makes its own 3.3 V.
- **USB doesn't power the board.** The USB-C port's 5 V goes only to a protection diode (D1). A schematic note lists combining it with the main board's 5 V as still to do. Until then, a board on USB alone appears dead.
- **Analog supply:** FB1 and its capacitors filter 3.3 V into `+3.3VA`, which feeds both the analog supply and the ADC's reference.

### Clock (Y1)

- **Crystal:** 8 MHz, ECS-80-10-33-CGN-TR3. The firmware multiplies it to 170 MHz. A crystal is used because the internal oscillator is only just accurate enough for CAN-FD.
- **The firmware must be told the crystal's frequency.** The STM32 core's default for this family is 24 MHz, so `platformio.ini` sets `HSE_VALUE=8000000U`. Without it, every baud rate and timer is wrong by a factor of three.
- **Load capacitors:** C8 and C9 are 15 pF, for the crystal's 10 pF load and about 3 pF of stray capacitance: 2 x (10 - 3) = 14 pF.
- **R9 (0 Ω)** is there to limit the crystal's drive level. Increase it only if a measurement shows the drive level is above the crystal's maximum.
- **USB** uses the MCU's internal 48 MHz oscillator, trimmed from the USB host's timing, so it doesn't depend on the crystal.

### USB-C (USB0)

R2 and R3 (5.1k) on the CC pins make the port a USB device, so it works with C-to-C cables. D0 (TPD4E1U06) protects the data and CC lines against static.

### Boot and reset

R7 and R8 (10k) hold BOOT0 low, so the firmware starts unless the button is pressed. There's no reset button: reset comes from the ST-LINK or a power cycle.

## Checking a board

1. Seat it on the main board and power the main board's J1. LED1 should light.
2. Plug an STLINK-V3 into DEBUG1.
3. Run the firmware's [tier 0 tests](../../../Beta%20Device%20Code/STM32%20Code/tests/README_TESTING.md#tier-0-tests), which check the chip, clocks, supply, memory, pins, CAN peripheral, PWM, and USB.

## Files

| File | Contents |
|---|---|
| `CPR Machine MCU Board.kicad_pro`, `.kicad_sch`, `.kicad_pcb` | The project, its one schematic sheet, and the board |
| `CPR Machine MCU Board.kicad_dru` | Custom design rules, following JLCPCB's recommendations |
| `CPR Machine MCU Board.csv` | BoM exported from the schematic |
| `CPR Machine MCU Board.step` | 3D model |
| `MCU_Board_Parts.kicad_sym`, `lib/` | This board's own symbols and footprints |
| `production/CPR_Machine_MCU_Board.zip` | Gerbers (made 2026-11-25) |
| `production/CPR_Machine_MCU_JLC_BOM.csv` | The BoM JLCPCB builds from, with LCSC part numbers and the substitutions |
| `production/bom.csv`, `positions.csv`, `designators.csv` | The exported BoM and placement files |

Keep this folder next to `main-board/`: the project uses some of that board's symbols and footprints through relative paths.

