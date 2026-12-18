// with_pmm.h
// The real pmm.cpp, on the fake SMBus (Wire.h), compiled into the test so its file-local state can be set up and
// checked. reset_pmm() puts it back the way it is at power-up, before pmm::init().
//
// The fake PMM35 here is built from its Specification Rev D and the boards, not from pmm.cpp's constants, so a wrong
// address, command code or bit in pmm.cpp fails the tests instead of agreeing with itself
#pragma once

#include "native_test.h"
#include "pmm.cpp"

// The PMM35 and its smart battery, as the Spec (and the Smart Battery Data Specification, for the battery) has them
namespace pmm35 {

// SMBus addresses, 7-bit (Spec 5, Table 5)
constexpr uint8_t CHARGER = 0x09;
constexpr uint8_t BATTERY = 0x0B;
constexpr uint8_t EXTENDED = 0x33;  // factory default

// Standard charger registers (Spec 5.1, Table 6)
constexpr uint8_t CHARGER_SPEC_INFO = 0x11;
constexpr uint8_t CHARGER_STATUS = 0x13;
constexpr uint8_t EXT_CONFIG_ADDRESS = 0x3C;
constexpr uint8_t INPUT_VOLTAGE = 0x3E;        // mV, the Spec's Read Word example (Spec 6.5)
constexpr uint8_t INPUT_CURRENT_LIMIT = 0x3F;  // mA, flash

// Extended registers (Spec 5.2, Table 10)
constexpr uint8_t CUSTOM_CHARGING_CURRENT = 0x60;  // mA, flash
constexpr uint8_t ENABLE_PULLUPS = 0x63;
constexpr uint8_t ERROR = 0x64;
constexpr uint8_t RESET = 0x66;
constexpr uint8_t LOW_POWER_CONSUMPTION_MODE = 0x67;
constexpr uint8_t SWITCH_SMBUS_ALERT = 0x68;  // PMM port pin 5: LED5 on the main board, so it must stay an LED output
constexpr uint8_t POWER_PATH_CONTROL = 0x70;

// Smart battery registers
constexpr uint8_t BATTERY_VOLTAGE = 0x09;  // mV
constexpr uint8_t BATTERY_CURRENT = 0x0A;  // mA, signed, positive charging
constexpr uint8_t BATTERY_RSOC = 0x0D;     // percent

// ChargerStatus() bits (Spec 5.1, Table 9)
constexpr uint16_t AC_PRESENT = 1u << 15;
constexpr uint16_t BATTERY_PRESENT = 1u << 14;
constexpr uint16_t POWER_FAIL = 1u << 13;          // input too low to charge
constexpr uint16_t LEVEL_3 = (1u << 5) | (1u << 4);  // always set: "inherently a Level 3 charger"
constexpr uint16_t POLLING_ENABLED = 1u << 1;      // the power-on default (Spec 5.1, Table 8)

// Factory defaults (Spec 5.1, 5.2): what a PMM35 reads before anything's written to its flash
constexpr uint16_t CHARGER_SPEC_INFO_VALUE = 0x0003;  // "will always respond with the value 0x0003"
constexpr uint16_t INPUT_CURRENT_LIMIT_DEFAULT_MA = 8000;
constexpr uint16_t CUSTOM_CHARGING_CURRENT_DEFAULT_MA = 0;  // off

// ChargerStatus() as a PMM35 reads it: always Level 3 with polling on, and Power Fail without the wall supply
inline uint16_t charger_status(bool ac_present, bool battery_present = true) {
    return LEVEL_3 | POLLING_ENABLED | (ac_present ? AC_PRESENT : POWER_FAIL) | (battery_present ? BATTERY_PRESENT : 0);
}

}  // namespace pmm35

// The PMM port's SMBus on today's main board: the IMUs' I2C3, started by sensing.cpp before pmm::init()
inline TwoWire i2c3_bus(IMU_SDA_PIN, IMU_SCL_PIN);
constexpr uint32_t I2C3_TEST_CLOCK_HZ = 100000;  // the PMM35's most (Spec 3.5)

inline void reset_pmm() {
    i2c3_bus.begun = false;
    i2c3_bus.clock_hz = 0;
    i2c3_bus.begin_calls = 0;
    i2c3_bus.set_clock_calls = 0;
    pmm::_bus = nullptr;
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
    pmm::_setting_index = pmm::SETTING_COUNT;
    pmm::_setting_step = pmm::SettingStep::READ;
    pmm::_setting_attempts = 0;
    pmm::_pmm_failures = 0;
    pmm::_battery_failures = 0;
    pmm::_last_bus_status = 0;
    pmm::_last_error = ErrorCode::NORMAL_OPERATION;
}

// A healthy PMM35 straight from the factory, with its battery: the wall supply plugged in (or not), the battery
// present and charging (discharging when unplugged)
inline void set_healthy_pmm(bool wall_connected = true) {
    std::map<uint8_t, uint16_t>& charger = fake::smbus.words[pmm35::CHARGER];
    charger[pmm35::CHARGER_SPEC_INFO] = pmm35::CHARGER_SPEC_INFO_VALUE;
    charger[pmm35::CHARGER_STATUS] = pmm35::charger_status(wall_connected);
    charger[pmm35::INPUT_VOLTAGE] = wall_connected ? 24000 : 0;  // mV
    charger[pmm35::INPUT_CURRENT_LIMIT] = pmm35::INPUT_CURRENT_LIMIT_DEFAULT_MA;
    std::map<uint8_t, uint16_t>& extended = fake::smbus.words[pmm35::EXTENDED];
    extended[pmm35::CUSTOM_CHARGING_CURRENT] = pmm35::CUSTOM_CHARGING_CURRENT_DEFAULT_MA;
    extended[pmm35::ERROR] = 0;
    std::map<uint8_t, uint16_t>& battery = fake::smbus.words[pmm35::BATTERY];
    battery[pmm35::BATTERY_RSOC] = 80;  // percent
    battery[pmm35::BATTERY_VOLTAGE] = 29400;  // mV, the RRC3570 (7S) full
    battery[pmm35::BATTERY_CURRENT] = static_cast<uint16_t>(wall_connected ? 500 : -1500);  // mA
}

// Run the PMM's polling for ms milliseconds of fake time, calling pmm::update() every millisecond like the main loop
inline void run_pmm_ms(uint32_t ms) {
    for (uint32_t i = 0; i < ms; i++) {
        fake::now_ms++;
        pmm::update();
    }
}

// I2C3 started as sensing.cpp starts it, then pmm::init() on it. Returns init()'s result
inline ErrorCode init_pmm() {
    i2c3_bus.begin();
    i2c3_bus.setClock(I2C3_TEST_CLOCK_HZ);
    return pmm::init(i2c3_bus);
}

// Run the PMM's polling until its flash settings are checked (written if WRITE_CONFIG), so it's polling
inline void run_pmm_until_ready() {
    for (int ms = 0; ms < 60000 && !pmm::ready(); ms++) {
        run_pmm_ms(1);
    }
    TEST_ASSERT_TRUE(pmm::ready());
}

// pmm::init() at power-up, finding the PMM, then its flash settings checked, so it's polling
inline void init_pmm_ready() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_pmm());
    run_pmm_until_ready();
}
