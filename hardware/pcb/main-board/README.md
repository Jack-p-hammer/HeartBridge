# Main board

The main board is the beta device's carrier board. It takes battery power, makes 5 V and 3.3 V, and connects the [MCU board](../mcu-board/README.md) to everything else: the moteus motor controller, the two smart screens, the battery's power module, the IMUs, the buttons, and the lasers. It has no processor of its own. The MCU board plugs into it and runs the firmware in [`Beta Device Code\STM32 Code`](../../../Beta%20Device%20Code/STM32%20Code/README.md).

| | |
|---|---|
| Revision | V4  |
| Size | 148.2 x 64.2 mm, 1.6 mm thick |
| Layers | 6, ENIG finish |
| Design tool | KiCad 10. Open `CPR Machine Schematic.kicad_pro` |
| Assembly | In-house, stencilled and reflowed |

> **Read [Assembled boards vs these files](#assembled-boards-vs-these-files).** Two resistors differ from KiCad.

## Block diagram

```mermaid
flowchart LR
    j1["J1 battery input<br/>XT30"] --> prot["F2 fuse,<br/>Q1 + U2 ideal diode"] --> buck["U4 buck<br/>5 V"] --> reg["U1 converter<br/>3.3 V"]
    buck --> usbc["J5, J6 USB-C<br/>power to the screens"]
    buck --> j2["J2, 50 pins<br/>MCU board header"]
    j2 --- can["U8 CAN-FD transceiver"] --- j14["J14 moteus port"]
    j2 --- rs485["U7 RS485 transceiver"] --- j15["J15, J16 screen ports"]
    j2 --- i2c["MCU I2C3 bus"]
    i2c --- imus["U5, U6 IMUs"]
    i2c --- j11["J11 PMM35 SMBus port"]
    j2 --- btn["Q2, Q3 switches"] --- j10["J10 Stop button port, J12 Go button port"]
    j2 --- las["Q4 switch"] --- j13["J13 laser port"]
    j2 --- sw["J7 Knee, J8 Pads, J9 Hip<br/>(futureproofing)"]
```

## Power

```mermaid
flowchart TD
    batt["J1, from the PMM35<br/>7S Battery or <br/> 24 V wall supply"] -->|"F2 1 A"| q1["Q1 + U2<br/>ideal diode"]
    q1 --> rail["Battery rail<br/>(net +22.2V)"]
    rail -->|"F1 1 A"| j4b["J4 Spare Headers"]
    rail --> u4["U4 MAX42406 buck"] --> v5["+5 V"]
    v5 -->|"F5 1.5 A"| j5["J5 screen"]
    v5 -->|"F6 1.5 A"| j6["J6 screen"]
    v5 -->|"F7 0.25 A"| j2["J2 pins 2, 4<br/>MCU board"]
    v5 -->|"F4 1 A"| j4a["J4 Spare Headers"]
    v5 --> u8["U8 CAN transceiver,<br/>button LEDs"]
    v5 --> u1["U1 TSR 1-2433"] --> v33["+3.3 V"]
    v33 --> loads["U5, U6, U7, U8,<br/>lasers"]
    v33 -->|"F3 1.5 A"| j4c["J4 Spare Headers"]
```

- **The battery rail's net is named `+22.2V`, but it isn't 22.2 V.** The name dates from an earlier 6S battery supply. The battery is now 7S: 25.2 V nominal, 29.4 V full.
- **The motor's power doesn't pass through this board.** The [contactor board](#how-it-connects-to-the-rest-of-the-device) feeds the main board and moteus motor controller.
- **Reverse Polarity protection:** U2 (LM74700) drives Q1 (DMT6007LFG-7, an N-channel MOSFET) as an ideal diode.
- **5 V:** U4 (MAX42406AFOB+) is a synchronous buck converter rated for 6 A and 36 V input, in its 1.5 MHz adjustable-output configuration. R10 and R8 (49.9k and 9.31k, 0.1%) set the output to about 5.09 V from its 0.8 V reference.
- **3.3 V:** U1 is a TRACO TSR 1-2433 1A buck module, fed from 5 V.
- **The MCU board makes its own 3.3 V** LDO'ed from J2's 5 V. Its 3.3 V output on J2 pin 1 isn't connected here, so the two boards' 3.3 V rails are separate and only share ground.
- **Each output has its own fuse.** The external 5 V outputs also have a TVS diode (D4 to D6, SMAJ6.0A), and J4's 3.3 V has D3 (ESD321).
- **Power budget:** See the [Systems Diagram](https://occam-inventions-inc.github.io/system-board/).

### Power indicators

| LED | Shows |
|---|---|
| LED1, green | Battery rail present |
| LED2, green | 5 V present |
| LED3, green | 3.3 V present |
| LED4, red/green | 5V Sag indication: red if output is sagging, green otherwise |
| LED5, green | Status LED for the PMM35. The MCU doesn't control it. |

LED1 to LED4 and test points TP2 to TP4 are under the MCU board when it's seated. Will be resolved when MCU board and main board are merged.

## Connectors

| Ref | Connector | Purpose | Pins/Notes |
|---|---|---|---|
| J1 | XT30, right angle | Battery input | 1 GND, 2 battery + |
| J2 | 2x25 pin header, 2.54 mm | MCU board | See [the J2 table](#j2-mcu-board) |
| J3 | 1x10 header | Spare grounds | All GND |
| J4 | 1x10 header | Spare supplies | 1 to 5: 5 V. 6 to 8: 3.3 V. 9, 10: battery rail |
| J5, J6 | USB-C | Power for the two screens | Power only, no data |
| J7 | 8-position terminal block | Knee switches (not used yet) | 8, 6, 4, 2: Knee 1 to 4. Odd pins: GND |
| J8 | 8-position terminal block | Pad switches (not used yet) | 8, 6, 4, 2: Pad 1 to 4. Odd pins: GND |
| J9 | 8-position terminal block | Hip switches (not used yet) | 8, 6, 4, 2: Hip 1 1, 1 2, 2 1, 2 2. Odd pins: GND |
| J10 | 1x3 header | Stop button, "Pause" in the firmware | 1 switched GND, 2 LED power, 3 button signal |
| J11 | JST PH, 6-pin | PMM (RRC PMM35) SMBus | 1 not connected, 2 SDA, 3 SCL, 4 PMM_RST, 5 LED5, 6 GND |
| J12 | 1x3 header | Go button, "Next" in the firmware | As J10 |
| J13 | 2-position terminal block | Alignment lasers | 1 switched GND, 2 3.3 V |
| J14 | JST PH, 3-pin | CAN-FD to the moteus | 1 CANH, 2 CANL, 3 GND |
| J15, J16 | JST PH, 4-pin, right angle | RS485 to the screens, wired in parallel | 1 GND, 2 not connected, 3 A, 4 B |

Test points: TP1 GND, TP2 3.3 V, TP3 5 V, TP4 battery rail, TP5 SDA, TP6 SCL, TP7 CANH, TP10 CANL, TP8 RS485_B, TP9 RS485_A.

### J2 (MCU board)

| Pin | Signal | Pin | Signal |
|---|---|---|---|
| 1 | 3.3 V from the MCU board, not connected here | 2 | +5 V to the MCU board |
| 3 | I2C_SDA | 4 | +5 V to the MCU board |
| 5 | I2C_SCL | 6 | GND |
| 7 | Force_AIn, **not connected here** | 8 | Hip 1 1 |
| 9 | GND | 10 | Hip 1 2 |
| 11 | PA8, spare | 12 | Hip 2 1 |
| 13 | Hip 2 2 | 14 | GND |
| 15 | Chest_Switch, **not connected here** | 16 | Go_Button |
| 17 | PC10, spare | 18 | Go_Enable |
| 19 | RX_CAN | 20 | GND |
| 21 | TX_CAN | 22 | Stop_Button |
| 23 | CAN Standby | 24 | PMM_RST |
| 25 | GND | 26 | Screen_Data_Dir |
| 27 | PA2, spare | 28 | Knee 1 |
| 29 | Knee 2 | 30 | GND |
| 31 | Knee 3 | 32 | Laser_PWM |
| 33 | USART_TX | 34 | GND |
| 35 | Knee 4 | 36 | Pad 1 |
| 37 | Stop_Enable | 38 | Pad 2 |
| 39 | GND | 40 | USART_RX |
| 41 | PGOOD | 42 | PC0, spare |
| 43 | Pad 3 | 44 | Pad 4 |
| 45 | PB10, spare | 46 | PB11, spare |
| 47 | PA15, spare | 48 | PB7, spare |
| 49 | GND on the MCU board, not connected here | 50 | GND on the MCU board, not connected here |

The MCU pin behind each signal is in [`PINOUT.md`](../../../Beta%20Device%20Code/STM32%20Code/PINOUT.md).

## Circuits and design decisions

### CAN-FD to the moteus (U8, J14)

U8 (ATA6563) has a separate logic supply pin, so its bus side runs from 5 V while its MCU side runs at 3.3 V. The bus end is terminated with two 60.4 Ω resistors in series (R28, R32) and 4.7 nF from their midpoint to ground (C19). This split termination gives the usual 120 Ω and also filters common-mode noise, such as a motor drive makes. C20 and C21 (47 pF) and the MMBZ27 diodes (D10, D11) protect and filter each line.

This entire CAN-FDcircuit is pulled from the [MIKROE MCP2518FD Click board](https://www.mikroe.com/mcp2518fd-click), which has been pre-tested with the Arduino library version of the moteus control library.

The MCU holds `CAN Standby` low for normal operation.

### RS485 to the screens (U7, J15, J16)

- **One pair serves both screens.** This is to ensure screens never desync, as they both get the same messages at the same time. RS485 is differential, which helps it reject the motor's electrical noise.
- **Direction:** the MCU drives DE and /RE together through `Screen_Data_Dir`: high transmits, low receives.
- **At power-up U7 transmits.** R20 (10k) pulls the line high until the firmware sets up the RS485 link, so U7 holds the bus until then. The screens only send replies, so they normally have nothing to say yet, but if the MCU resets while a screen is replying, both drive the bus at once. This will be changed for the next board iteration.
- **Termination is on the screens, not here.** Each screen has its own 120 Ω terminator, and the two screens are the ends of the bus, with this board at the junction. A third terminator (R27) would load the bus to 40 Ω, below the 54 Ω that RS485 drivers are specified for. R27 stays unfitted, and both screens must be plugged in whenever the bus is used.
- **U7's pin 1 is easy to misread.** The part has a line on top and a dot underneath, at opposite ends, and no dot on top. The first boards were built using the underside dot, which put U7 on 180 degrees round and left the bus dead. Follow the line instead.

### I2C3: IMUs and the PMM (U5, U6, J11)

- **The bus is shared** by the two IMUs (U5 at 0x6B, U6 at 0x6A) and, through J11, the PMM35 (0x09, 0x33) and its battery (0x0B). The addresses don't clash, but the PMM35 and the battery are bus masters too, so the firmware has to tolerate an occasional lost transaction. This is, unfortunately, awful (see below) and the PMM35 will have its own SMBus port for the next board iteration.
- **Pull-ups:** R16 and R22 are 22k on the assembled boards. RRC asks for at least 6.8k in total, and the PMM35 adds 10k of its own on each line while powered: 22k in parallel with 10k is 6.9k. They're also the bus's only pull-ups when the PMM is unplugged. This was a bodge to get PMM communications working.
- **Speed:** those pull-ups give edges too slow for 100 kHz, so the firmware runs the bus at 50 kHz. The PMM35 accepts 10 to 100 kHz.
- **IMU placement:** U5 and U6 sit 7 mm apart, turned the same way, so their axes match and the firmware can treat them as mounted identically and compare one against the other. Their interrupt pins aren't connected, so the firmware polls them.

### Buttons (J10, J12)

Each button has an LED, and one MOSFET (Q2 or Q3) switches the ground of both it and the switch. A button, therefore, works only while its LED is lit, so the user can't press a button that isn't offered. 0.1 uF debouncing capacitors (C10, C14) help reduce dependence on software-side debouncing. 10k pull-downs (R17, R26) keep both buttons off until the MCU drives them. The LEDs are fed from 5 V through 49.9 Ω (R13, R24).

### Lasers (J13)

Q4 switches the lasers' ground, with R30 (10k) holding them off until the MCU drives it. The supply is 3.3 V through R31 (0 Ω), a place to add series resistance if other lasers need it. The firmware uses a 25 kHz PWM signal, currently at 100% duty. This is only present in case, in the future, lasers are chosen that require dimming.

### Screen power (J5, J6)

The ports act as simple USB-C sources: a 22k pull-up to 5 V on each CC pin advertises 1.5 A, matching each port's 1.5 A fuse. 5 V is always on, whether or not anything is plugged in, so use these ports only for the screens.

### Hinge and pad switches (J7, J8, J9)

These 12 inputs are for future limit switches that close to ground. Each signal sits next to a ground pin, so a switch wires to one adjacent pair. The board has no pull-ups for them: the MCU's internal ones are intended. The MCU pins were chosen so that every switch input, both buttons, and PGOOD have their own EXTI interrupt line, though the firmware currently polls instead.

J7 to J9 list a 2-position part on an 8-position footprint. That's intentional: four 2-position blocks join to make each connector, so one board needs 12, plus one for J13.

## How it connects to the rest of the device

```mermaid
flowchart LR
    src["RRC PMM35<br/>battery or wall power"] --> xt60["XT60 'Battery'"]
    subgraph contactor["Contactor board"]
        xt60 --> f["20 A fuse"] --> k["Contactor<br/>AEV20E-BP"]
        k --> md["XT30 'Motor Driver'"]
        k --> mb["XT30 'Main Board'"]
        f --> sw["XT30 'Switch'"] --> coil["12 V module<br/>for the coil"] --> k
    end
    md --> moteus["moteus"]
    mb --> j1["Main board J1"]
```

The PMM35's power output feeds the contactor board's "Battery" input. The contactor board then switches it to both the moteus and this board. A switch on its "Switch" connector powers the contactor's coil. For more detailed information, see the [Systems Diagram](https://occam-inventions-inc.github.io/system-board/).

## Assembled boards vs these files

The firmware and its tests expect the assembled boards, except `test_10_board_signals`, which still expects R19 in place of R20. The schematic matches them except for one pair of parts:

| Part | KiCad files | Assembled boards | Why |
|---|---|---|---|
| R16, R22 (I2C3 pull-ups) | 10k, not fitted | **22k, fitted** | See [I2C3](#i2c3-imus-and-the-pmm-u5-u6-j11) |

These parts are in the design but deliberately not fitted, in the schematic and on the boards:

| Part | Why it isn't fitted |
|---|---|
| R19 (10k pull-down on `Screen_Data_Dir`) | R20, the 10k pull-up on the same line, is fitted. With both, the line sits neither high nor low. Fit only one |
| R27 (120 Ω RS485 terminator) | The screens terminate the bus |
| D1, D2 (battery rail TVS diodes, SMCJ28A and SMCJ28CA) | The RRC battery's voltage is too high for them: 29.4 V when full, above their 28 V standoff voltage |

Without D1 and D2, the battery input has no transient clamp. A replacement would need a standoff voltage above 29.4 V. This will be fixed in the next iteration.

## Files

| File | Contents |
|---|---|
| `CPR Machine Schematic.kicad_pro`, `.kicad_sch`, `.kicad_pcb` | The project, its top sheet, and the board |
| `Power.kicad_sch` | Input protection, 5 V, 3.3 V, LEDs, screen power, spare headers |
| `HMI_Raspi.kicad_sch` | Buttons, lasers, RS485 |
| `Sensing.kicad_sch` | IMUs, PMM port, hinge and pad switches |
| `motors.kicad_sch` | CAN-FD. Also the old stepper drivers |
| `Raspi.kicad_sch` | The MCU connector (J2) and its pin map |
| `encoder.kicad_sch` | Old encoder inputs, nothing fitted |
| `CPR Machine Schematic.kicad_dru` | Custom design rules, following JLCPCB's recommendations |
| `CPR Machine Schematic.csv` | BoM exported from the schematic |
| `production/CPR_Machine_V4*` | V4 gerbers (made 2026-11-25), and the BoM and placement files exported with them |
| `production/CPR_Machine_JLC_BOM.csv` | LCSC part numbers and sourcing notes |
| `production/CPR_Machine_V3*`, `production/backups/` | The previous revision |

What to ignore:

- **Which parts `production/` lists as fitted.** Those files were used to order bare boards only. The schematic says which parts to fit, apart from R16 and R22 (above).
- **"Raspi" in names** is historical. This board used to connect to a Raspberry Pi.
- **Sheets not in the design:** `HMI.kicad_sch`, `HMI_No_Raspi.kicad_sch`, `HMI_Teensy.kicad_sch`, `Microcontroller.kicad_sch`, and `MotorControl.kicad_sch` are left from earlier versions. The top sheet doesn't use them.
- **Circuits drawn but not on the board:** the stepper drivers (200-series references), the encoder inputs (300-series), and the Raspberry Pi backdrive protection (Q501, Q502, and the parts around them) are excluded from the board and BoM. The device no longer has steppers.
- **`CPR Machine Schematic.pdf` and `.zip`** hold files from March 2026, long before V4. Plot a new PDF from KiCad instead.

