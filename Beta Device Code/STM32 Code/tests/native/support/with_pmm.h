// with_pmm.h
// The real pmm.cpp, on the fake SMBus (Wire.h), compiled into the test so its file-local state can be set up and
// checked. reset_pmm() puts it back the way it is at power-up, before pmm::init()
#pragma once

#include "native_test.h"
#include "pmm.cpp"

inline void reset_pmm() {
    pmm::_bus = nullptr;
    pmm::_own_bus.begun = false;
    pmm::_own_bus.clock_hz = 0;
    pmm::_phase = pmm::Phase::OFF;
    pmm::_status = pmm::PowerStatus{};
    pmm::_next_slot_ms = 0;
    pmm::_ac_candidate = false;
    pmm::_ac_candidate_reads = 0;
    pmm::_charger_status_ms = 0;
    for (uint32_t& poll_ms : pmm::_poll_ms) {
        poll_ms = 0;
    }
    pmm::_next_poll = 0;
    pmm::_even_slot = true;
    pmm::_setting_index = 0;
    pmm::_setting_step = pmm::SettingStep::READ;
    pmm::_setting_attempts = 0;
    pmm::_pmm_failures = 0;
    pmm::_last_bus_status = 0;
    pmm::_probe_warned = false;
    pmm::_input_disagreements = 0;
}

// A healthy PMM35 and battery on the fake SMBus: the wall supply plugged in (or not), the battery present and charging
// (discharging when unplugged)
inline void set_healthy_pmm(bool wall_connected = true) {
    std::map<uint8_t, uint16_t>& charger = fake::smbus.words[pmm::CHARGER_ADDRESS];
    charger[pmm::CMD_CHARGER_SPEC_INFO] = pmm::CHARGER_SPEC_INFO_PMM35;
    charger[pmm::CMD_CHARGER_STATUS] = pmm::STATUS_BATTERY_PRESENT | (wall_connected ? pmm::STATUS_AC_PRESENT : 0);
    charger[pmm::CMD_INPUT_VOLTAGE] = wall_connected ? 24000 : 0;  // mV
    charger[pmm::CMD_INPUT_CURRENT_LIMIT] = pmm::INPUT_CURRENT_LIMIT_MA;
    std::map<uint8_t, uint16_t>& extended = fake::smbus.words[pmm::EXTENDED_ADDRESS];
    extended[pmm::CMD_CUSTOM_CHARGING_CURRENT] = pmm::CUSTOM_CHARGING_CURRENT_MA;
    extended[pmm::CMD_ERROR] = 0;
    std::map<uint8_t, uint16_t>& battery = fake::smbus.words[pmm::BATTERY_ADDRESS];
    battery[pmm::CMD_BATTERY_RSOC] = 80;  // percent
    battery[pmm::CMD_BATTERY_VOLTAGE] = 25200;  // mV
    battery[pmm::CMD_BATTERY_CURRENT] = static_cast<uint16_t>(wall_connected ? 500 : -1500);  // mA
}

// Run the PMM's polling for ms milliseconds of fake time, calling pmm::update() every millisecond like the main loop
inline void run_pmm_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        fake::now_ms++;
        pmm::update();
    }
}

// pmm::init() on its own bus at power-up, then until it's polling
inline void init_pmm_ready() {
    pmm::init();
    run_pmm_ms(pmm::QUIET_AFTER_BOOT_MS);
    TEST_ASSERT_TRUE(pmm::ready());
}
