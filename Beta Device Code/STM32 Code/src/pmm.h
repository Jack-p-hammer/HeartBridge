// pmm.h
// The RRC PMM35 power management module and its RRC3570 smart battery, over SMBus through the main board's PMM port
// (J11). The PMM does the power work by itself: while the wall supply is plugged in it runs the device from it and
// charges the battery, and when it's unplugged it switches the device to the battery in about 100 us (Spec 1, 4.2).
// This module only watches it: get_status() has the "connected to wall" flag and the battery's charge, voltage and
// current.
//
// Like motor.cpp: init() once (blocking, it waits for the PMM to answer), then update() on every pass of the main loop.
// update() makes at most one SMBus transaction per call (about 1 ms at 50 kHz), at most one every SLOT_MS.
// The PMM and battery are what keep the device powered, so losing either aborts: init() fails if one doesn't answer,
// and once one stops answering, get_last_error() reports ERROR_PMM_NO_REPLY or ERROR_BATTERY_NO_REPLY (main checks it
// every tick). The PMM's own Error() bits only show in get_status(), which sensing::battery_check() reads the battery's voltage from.
//
// The bus: J11's SMBus is wired to the IMUs' I2C3 (pins.h), so the PMM35 and the battery share sensing.cpp's bus
// with the two IMUs (0x6A, 0x6B; no clash with 0x09, 0x0B, 0x33). main runs init() before the IMUs start, so its wait
// for the battery authentication keeps the whole bus quiet. The PMM35 and the battery are bus masters too (a
// Level 3 charger polls the battery, Spec 5.1), so a transaction can lose arbitration and fail now and then.
// The PMM35's SMBus runs at 10 to 100 kHz (Spec 3.5).
//
// The polling doesn't retry a failed read: the next scheduled read is the retry, and values go stale on time instead
// (see pmm.cpp)
//
// References are to the PMM35 Specification Rev D (Spec) and the PMM35 Design-in Guidelines Rev A (Guide), by section.
#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <optional>
#include "Enums/error_codes.h"

namespace pmm {

// --- Settings kept in the PMM's flash (Spec 5.1, 5.2) ---
// When true, init() is followed by reading each setting back and writing it only if it differs, so reboots don't
// wear the flash
constexpr bool WRITE_CONFIG = true;
// Input current limit, mA: the most the PMM draws from the wall supply. It slows charging to stay under it, but it
// can't limit the device's own draw. 3205 to 20000 in 240 mA steps, factory default 8000 (Spec 5.1).
// For a 24 V 5 A wall supply (the top of the PMM35's 19 to 24 V input): 98 W, 80% of its rating, a whole number of
// steps (17)
constexpr uint16_t INPUT_CURRENT_LIMIT_MA = 4080;
// Charging current cap, mA, below what the battery asks for. 0 turns the cap off, otherwise 612 to 6000 in 48 mA steps
// (Spec 5.2). PLACEHOLDER: 3 A, per RRC's distributor for the PS100
constexpr uint16_t CUSTOM_CHARGING_CURRENT_MA = 3000;

// Everything read from the PMM and the battery. Each value is empty until it's read, and again once it hasn't been
// read for a while (pmm.cpp's WALL_STALE_MS for the ChargerStatus() flags, VALUE_STALE_MS for the rest)
struct PowerStatus {
    // The "connected to wall" flag: ChargerStatus() AC_PRESENT, debounced. For ~4 s after the wall supply is plugged
    // in, the battery still runs the device while the PMM switches back to the wall (Spec 3.5): battery_ma is
    // negative until then
    std::optional<bool> wall_connected;
    uint32_t wall_since_ms = 0;  // millis() when wall_connected last changed: keep the last value seen to spot a change
    std::optional<bool> battery_present;  // ChargerStatus() BATTERY_PRESENT
    std::optional<uint8_t> soc_pct;       // battery RelativeStateOfCharge(), percent of its full charge capacity
    std::optional<float> battery_v;       // battery Voltage()
    std::optional<int16_t> battery_ma;    // battery Current(): positive charging, negative discharging
    std::optional<uint16_t> errors;       // PMM Error(), raw (Spec 5.2, Table 11)
};

// Start watching the PMM on bus: the IMUs' I2C3, already started by sensing::init_i2c3_bus() (sensing::get_i2c3_bus(),
// one TwoWire per I2C peripheral). Used as it is: it must run at 100 kHz or less. Call before the IMUs start, once
// (again to start over). Blocking: first waits until QUIET_AFTER_BOOT_MS after power-up, while the PMM authenticates
// the battery, then reads the PMM's ChargerSpecInfo() and the battery's Voltage() (for sensing::battery_check()), a few tries
// each a short way apart (pmm.cpp's INIT_READ_ATTEMPTS).
// Returns NORMAL_OPERATION once both answer, ERROR_PMM_NO_REPLY or ERROR_BATTERY_NO_REPLY if one doesn't
ErrorCode init(TwoWire& bus);

// Do the next SMBus transaction if one is due. Non-blocking (one transaction, about 1 ms at 50 kHz): call on every pass of the main
// loop. Does nothing before init() has found the PMM
void update();

// ERROR_PMM_NO_REPLY if the PMM has stopped answering (pmm.cpp's FAILURE_LIMIT failed transactions in a row), or
// ERROR_BATTERY_NO_REPLY the battery, since the last call, then cleared. If both have, the first. The PMM's count fills
// sooner, so a dead bus is ERROR_PMM_NO_REPLY. Latched until read, so it isn't missed. NORMAL_OPERATION otherwise. Call every tick
ErrorCode get_last_error();

// Whether init() found the PMM and the module is polling it (the settings written if WRITE_CONFIG)
bool ready();

// Everything read so far. See PowerStatus
PowerStatus get_status();

}  // namespace pmm
