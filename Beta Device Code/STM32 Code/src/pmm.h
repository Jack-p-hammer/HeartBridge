// pmm.h
// The RRC PMM35 power management module and its RRC3570 smart battery, over SMBus through the main board's PMM port
// (J11). The PMM does the power work by itself: while the wall supply is plugged in it runs the device from it and
// charges the battery, and when it's unplugged it switches the device to the battery in about 100 us (Spec 1, 4.2).
// This module only watches it: wall_state() is the "connected to wall" flag, and get_status() has the battery's
// charge, voltage and current.
//
// Non-blocking, like motor.cpp: init() once, then update() on every pass of the main loop. update() makes at most one
// SMBus transaction per call (about 0.5 ms at 100 kHz), at most one every SLOT_MS. Nothing here can abort CPR: a
// missing or silent PMM only makes wall_state() UNKNOWN.
//
// TODO: Requests the rest of the firmware sends to the PMM (none yet: everything here is background polling) should
// retry a fixed number of times before returning a fault ErrorCode. The polling doesn't retry: the next scheduled read
// is the retry, and values go stale on time instead (see pmm.cpp)
//
// References are to the PMM35 Specification Rev D (Spec) and the PMM35 Design-in Guidelines Rev A (Guide), by section.
#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <optional>

namespace pmm {

// --- Settings kept in the PMM's flash (Spec 5.1, 5.2). Off until the wall supply is chosen ---
// When true, init's CONFIGURE phase reads each setting back and writes it only if it differs, so reboots don't wear
// the flash
constexpr bool WRITE_CONFIG = false;
// Input current limit, mA: the most the PMM draws from the wall supply. It slows charging to stay under it, but it
// can't limit the device's own draw. 3205 to 20000 in 240 mA steps, factory default 8000 (Spec 5.1).
// PLACEHOLDER: RRC's PS100 (100 W) supply, per RRC's distributor
constexpr uint16_t INPUT_CURRENT_LIMIT_MA = 5000;
// Charging current cap, mA, below what the battery asks for. 0 turns the cap off, otherwise 612 to 6000 in 48 mA steps
// (Spec 5.2). PLACEHOLDER: 3 A, per RRC's distributor for the PS100
constexpr uint16_t CUSTOM_CHARGING_CURRENT_MA = 3000;

// The "connected to wall" flag: the PMM's ChargerStatus() AC_PRESENT bit, debounced
enum class WallState {
    UNKNOWN,       // the PMM hasn't answered yet, or hasn't for a while (see pmm.cpp's WALL_STALE_MS)
    CONNECTED,
    DISCONNECTED,
};

// What's actually powering the device. It differs from WallState for the ~4 s after the wall supply is plugged in,
// while the PMM switches back to it and the battery still runs the device (Spec 3.5)
enum class PowerSource {
    UNKNOWN,
    WALL,
    BATTERY,
};

// Everything read from the PMM and the battery
struct PowerStatus {
    WallState wall = WallState::UNKNOWN;
    uint32_t wall_since_ms = 0;  // millis() when wall last changed: keep the last value seen to spot a change
    PowerSource source = PowerSource::UNKNOWN;
    bool battery_present = false;  // ChargerStatus() BATTERY_PRESENT. False while wall is UNKNOWN
    // Each value below is empty until it's read, and again once it hasn't been read for a while (pmm.cpp's
    // VALUE_STALE_MS)
    std::optional<uint8_t> soc_pct;          // battery RelativeStateOfCharge(), percent of its full charge capacity
    std::optional<float> battery_v;          // battery Voltage()
    std::optional<int16_t> battery_ma;       // battery Current(): positive charging, negative discharging
    std::optional<float> input_v;            // PMM InputVoltage(): the wall supply at the PMM's input
    std::optional<uint16_t> charger_status;  // PMM ChargerStatus(), raw (Spec 5.1, Table 9)
    std::optional<uint16_t> errors;          // PMM Error(), raw (Spec 5.2, Table 11)
};

// Start watching the PMM. Call once. Can't fail: a missing or silent PMM shows up as WallState::UNKNOWN.
// - shared_bus == nullptr: the PMM has its own bus (PMM_SDA_PIN, PMM_SCL_PIN in pins.h). init() frees it if a device
//   is stuck holding it, then starts it at 100 kHz.
// - Otherwise the PMM shares that bus (today's board: the IMUs' I2C3). It must already be started, at 100 kHz or less.
// No SMBus traffic goes out until QUIET_AFTER_BOOT_MS after power-up, while the PMM authenticates the battery
void init(TwoWire* shared_bus = nullptr);

// Do the next SMBus transaction if one is due. Non-blocking (one transaction, ~0.5 ms): call on every pass of the main
// loop. Does nothing before init()
void update();

// Whether the PMM has answered and the module is polling it (past the boot wait, and the settings written if
// WRITE_CONFIG)
bool ready();

// The "connected to wall" flag. See WallState
WallState wall_state();

// Everything read so far. See PowerStatus
const PowerStatus& get_status();

// Names for the console prints, e.g. "CONNECTED"
const char* wall_state_name(WallState state);
const char* power_source_name(PowerSource source);

}  // namespace pmm
