# Contactor board

The contactor board is the beta device's main power switch. It takes power from the RRC PMM35 and delivers it to the [main board](../main-board/README.md) and the moteus motor controller. A small external switch operates a contactor, so the switch itself never carries the motor's current.

| | |
|---|---|
| Revision | v1 |
| Size | 57.7 x 44.5 mm, 1.67 mm thick |
| Layers | 2, with 2 oz copper |
| Design tool | KiCad 10. Open `Contactor Board Schematic.kicad_pro` |
| Assembly | In-house, stencilled and reflowed |

## Block diagram

```mermaid
flowchart LR
    pmm["PMM35 output<br/>7S battery or<br/>24 V wall supply"] --> bat["J_EXT2 'Battery'<br/>XT60"] --> f1["F1<br/>20 A fuse"]
    f1 --> k["Contactor1<br/>main contacts"]
    k --> mb["J_EXT1 'Main Board'<br/>XT30"] --> main["Main board J1"]
    k --> md["J_EXT3 'Motor'<br/>XT30"] --> moteus["moteus"]
    f1 --> sw["J_EXT4 'Switch'<br/>XT30, external switch"] --> u1["U1<br/>12 V converter"] -- "coil" --> k
```

## How it works

1. **Switch open:** U1 has no input, so the coil is off and the contactor is open. The main board and the moteus have no power.
2. **Switch closed:** U1 makes 12 V for the coil, and the contactor closes within 30 ms. The main board and the moteus get power together.

The switch in this circuit may be replaced with an emergency stop button in the future. What this means for the rest of the device:

- **Opening the switch turns off everything after this board,** including the MCU and the screens. The firmware gets no warning.
- **The switch doesn't isolate the battery.** The PMM35, F1, and one pin of the "Switch" connector stay live. 
- **Losing power opens the contactor.** Its contacts are normally open, so if U1 or F1 fails open, or the switch's cable comes off, the outputs turn off.

## Connectors

| Ref | Label on the board | Connector | Pins |
|---|---|---|---|
| J_EXT2 | Battery | XT60 | 1 GND, 2 supply + from the PMM35 |
| J_EXT1 | Main Board | XT30 | 1 GND, 2 switched supply + |
| J_EXT3 | Motor | XT30 | 1 GND, 2 switched supply + |
| J_EXT4 | Switch | XT30 | 1 fused supply +, **always live**. 2 return from the switch, to U1 |

**The three XT30s are the same connector, so a cable fits any of them.** Instead, the main board and motor have opposite ports, so the moteus cable can't plug into the main board and vice versa.

Ground isn't switched. It's common to every connector except "Switch", and to the four mounting holes (2.7 mm), so metal standoffs are grounded too.

## Circuits and design decisions

### Fuse (F1)

F1 (Bel 0685H9200-01, 20 A, 1206) comes straight after the input, so it protects everything on the board, including the switch's circuit. Its DC rating is 32 V, just above the battery's 29.4 V full charge, so a replacement needs at least that rating. 20 A also matches the contactor's continuous rating and the PMM35's maximum output current.

- **F1 is soldered down.** Replacing it means rework.
- **F1 is the only fuse for the switch and its wiring.** They normally carry less than 0.2 A, but a short could draw 20 A or more until F1 blows.

### Contactor (Contactor1)

- **Rating:** the AEV20E-BP switches 20 A continuously, and 30 A for up to an hour. It's rated for 820 V DC, far more than this device needs, but no other contactor met the current requirements and sourcing requirements.
- **The contacts are polarized.** Supply + goes to the "+" terminal (pad 1). The ratings aren't guaranteed with the load reversed. The coil has no polarity.
- **Coil:** 12 V, 48 Ω, 3 W, so 0.25 A for as long as the device is on. It closes at 9 V or less.
- **No precharge:** closing the contactor connects the moteus's and the main board's input capacitors straight to the supply, so each switch-on has a short inrush of current.

### Coil supply (U1, Flyback1)

- **U1** (TRACO TSR 1-24120) is a 1 A, 12 V switching module, so the coil's voltage stays the same as the battery discharges. It needs 15 to 36 V in, which covers the battery (21 to 29.4 V) and the 24 V wall supply.
- **Flyback1** (US1M) gives the coil's current a path when U1 turns off, so its voltage spike doesn't reach U1. 

### Surge protection (D1, D2, D3)

All three are fitted on the assembled boards, as KiCad shows.

| Ref | Part | Protects |
|---|---|---|
| D2 | SMCJ28A | The fused supply, before the contactor |
| D1 | SMCJ28A | U1's input, after the switch |
| D3 | SMCJ28CA (bidirectional) | The switched supply to the main board and the moteus |

- **Their 28 V standoff voltage is below the battery's 29.4 V full charge.** They start to conduct at 31.1 V or more, so a full battery doesn't make them clamp, but it leaves less than 2 V of margin and is outside the range they're meant to idle in. The main board's TVS diodes are the same types, and were [removed for this reason](../main-board/README.md#assembled-boards-vs-these-files). A replacement would need a standoff voltage above 29.4 V. This will be fixed when this board gets its next revision.
- **D2 is also the reverse polarity protection.** If the input is connected backwards, D2 conducts and F1 should blow. **Don't remove D2 without replacing it.** The main board has its own reverse polarity protection, but the moteus doesn't: [mjbots says](https://mjbots.github.io/moteus/guides/electrical-setup) its power input has none, and that reversing it can cause permanent damage.

### Layout

The supply runs through wide copper areas on both sides, with 3.2 mm and 6.4 mm tracks between them. The gerbers don't state the copper weight, so **choose 2 oz when ordering**.

D3 and Flyback1 are on the underside and are soldered by hand. Everything else is on top.

## Files

| File | Contents |
|---|---|
| `Contactor Board Schematic.kicad_pro`, `.kicad_sch`, `.kicad_pcb` | The project, its one schematic sheet, and the board |
| `SamacSys_Parts.*` | The contactor's symbol, footprint, and 3D model |
| `production/Contactor_Board_v1.zip` | Gerbers for the ordered boards (made 2026-11-03) |
| `production/__bom.csv`, `__positions.csv`, `__designators.csv` | The BoM and placement files exported with them. The BoM has no supplier part numbers |

What to ignore:

- **Two datasheet links in the schematic.** D3's and J_EXT2's are for other parts.
- **"XT60 plug to EC5 Connector"** beside the battery input in the schematic describes a cable, not a part on this board. An EC5 is only used if a 6S LiPo battery is used instead of the PMM.

## Checking a board

Use a current-limited 24 V supply on "Battery", with nothing plugged into "Main Board" or "Motor":

1. **With the supply off,** check for shorts between + and GND on "Battery", "Main Board", and "Motor".
2. **Supply on, switch open:** both outputs should read 0 V, and the supply's current should be close to zero.
3. **Switch closed:** the contactor should click, both outputs should read the supply's voltage, and the current should be about 0.15 A, for the coil.
4. **Switch open again:** the contactor should click and both outputs should fall to 0 V.
