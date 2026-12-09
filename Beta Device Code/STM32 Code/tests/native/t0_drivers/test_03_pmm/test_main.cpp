// test_03_pmm
// Tier 0 (the module on the fake hardware): pmm.cpp, the RRC PMM35 power management module and its battery over SMBus,
// on the fake SMBus. New with the beta device (the Pi had no PMM), so there's no Pi test to port. WRITE_CONFIG is off
// (a constexpr), so the flash settings are checked by putting the module in its CONFIGURE phase directly.
//
// The fake bus is the hardware as it is: J11 (the PMM port) wired to the IMUs' I2C3 on the main board, a PMM35 that
// reads its factory defaults and full ChargerStatus() word (with_pmm.h's pmm35), and only the codes the STM32 core's
// Wire returns (fakes/Wire.h)
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include <algorithm>
#include <cstring>
#include <set>
#include "with_pmm.h"

using pmm::PowerSource;
using pmm::WallState;

namespace {

constexpr uint8_t CHARGER = pmm35::CHARGER;
constexpr uint8_t BATTERY = pmm35::BATTERY;
constexpr uint8_t EXTENDED = pmm35::EXTENDED;

size_t count_transactions(uint8_t address, uint8_t command) {
    size_t count = 0;
    for (const fake::SmbusTransaction& transaction : fake::smbus.log) {
        count += transaction.address == address && transaction.command == command ? 1 : 0;
    }
    return count;
}

// Run until reads more transactions with address and command have happened (failed ones too)
void run_until_reads(uint8_t address, uint8_t command, size_t reads = 1) {
    const size_t target = count_transactions(address, command) + reads;
    for (int ms = 0; ms < 60000 && count_transactions(address, command) < target; ms++) {
        run_pmm_ms(1);
    }
    TEST_ASSERT_EQUAL(target, count_transactions(address, command));
}

void run_until_charger_status_reads(size_t reads) {
    run_until_reads(CHARGER, pmm35::CHARGER_STATUS, reads);
}

void set_charger_status(bool ac_present, bool battery_present = true) {
    fake::smbus.words[CHARGER][pmm35::CHARGER_STATUS] = pmm35::charger_status(ac_present, battery_present);
}

// A PMM35 whose flash already has our settings
void set_pmm_configured() {
    fake::smbus.words[CHARGER][pmm35::INPUT_CURRENT_LIMIT] = pmm::INPUT_CURRENT_LIMIT_MA;
    fake::smbus.words[EXTENDED][pmm35::CUSTOM_CHARGING_CURRENT] = pmm::CUSTOM_CHARGING_CURRENT_MA;
}

size_t count_writes_to(uint8_t address, uint8_t command) {
    size_t count = 0;
    for (const fake::SmbusTransaction& transaction : fake::smbus.log) {
        count += transaction.write && transaction.address == address && transaction.command == command ? 1 : 0;
    }
    return count;
}

// Healthy, polling, and the wall flag settled
void init_pmm_settled(bool wall_connected = true) {
    set_healthy_pmm(wall_connected);
    init_pmm_ready();
    run_until_charger_status_reads(pmm::WALL_DEBOUNCE_READS);
    TEST_ASSERT_TRUE(pmm::wall_state() == (wall_connected ? WallState::CONNECTED : WallState::DISCONNECTED));
}

size_t count_writes(uint32_t pin, int level) {
    size_t count = 0;
    for (const auto& write : fake::pin_writes) {
        count += write.first == pin && write.second == level ? 1 : 0;
    }
    return count;
}

// CONFIGURE from its first setting, as WRITE_CONFIG would start it after the probe
void start_configure() {
    pmm::_phase = pmm::Phase::CONFIGURE;
    pmm::_setting_index = 0;
    pmm::_setting_step = pmm::SettingStep::READ;
    pmm::_setting_attempts = 0;
    fake::smbus.log.clear();
}

void run_slot() {
    run_pmm_ms(pmm::SLOT_MS);
}

}  // namespace

void setUp() {
    reset_fakes();
    reset_pmm();
}

void tearDown() {}

// --- init() ---

void test_update_does_nothing_before_init() {
    set_healthy_pmm();
    run_pmm_ms(5000);
    TEST_ASSERT_TRUE(fake::smbus.log.empty());
    TEST_ASSERT_FALSE(pmm::ready());
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::UNKNOWN);
}

void test_j11_is_wired_to_i2c3_and_pc11() {
    // The boards' netlists: J11 pin 2 (SDA) and pin 3 (SCL), through R21 and R18 (33 ohm), are the IMUs' I2C_SDA and
    // I2C_SCL, J2 pins 3 and 5, the MCU's pins 68 and 67. J11 pin 4 (the PMM's NRST) is J2 pin 24, the MCU's pin 80
    TEST_ASSERT_EQUAL_UINT32(PC9, IMU_SDA_PIN);
    TEST_ASSERT_EQUAL_UINT32(PC8, IMU_SCL_PIN);
    TEST_ASSERT_EQUAL_UINT32(PC11, PMM_RST_PIN);
}

void test_init_uses_i2c3_as_it_is_and_leaves_reset_alone() {
    set_healthy_pmm();
    init_pmm();
    TEST_ASSERT_TRUE(pmm::_bus == &i2c3_bus);
    // sensing.cpp's bus: not restarted or reclocked (only init_pmm()'s own begin() and setClock(), as sensing.cpp's)
    TEST_ASSERT_EQUAL(1, i2c3_bus.begin_calls);
    TEST_ASSERT_EQUAL(1, i2c3_bus.set_clock_calls);
    TEST_ASSERT_EQUAL_UINT32(I2C3_TEST_CLOCK_HZ, i2c3_bus.clock_hz);
    // Nothing on either board pulls NRST, so the PMM holds it up itself: high-impedance, never driven low
    TEST_ASSERT_EQUAL(INPUT, fake::pin_modes[PMM_RST_PIN]);
    TEST_ASSERT_EQUAL(0, count_writes(PMM_RST_PIN, LOW));
    // I2C3's pins are the bus's own: nothing bit-banged on them
    TEST_ASSERT_TRUE(fake::pin_writes.empty());
    run_pmm_ms(pmm::QUIET_AFTER_BOOT_MS);
    TEST_ASSERT_TRUE(pmm::ready());
}

void test_the_pmm_and_battery_addresses_dont_clash_with_the_imus() {
    // I2C3 also has the two LSM6DSV16X (U5, SA0 high: 0x6B; U6, SA0 low: 0x6A). The library takes 8-bit addresses
    const uint8_t imu_addresses[] = {LSM6DSV16X_I2C_ADD_H >> 1, LSM6DSV16X_I2C_ADD_L >> 1};
    TEST_ASSERT_EQUAL_HEX8(0x6B, imu_addresses[0]);
    TEST_ASSERT_EQUAL_HEX8(0x6A, imu_addresses[1]);
    for (uint8_t pmm_address : {pmm35::CHARGER, pmm35::BATTERY, pmm35::EXTENDED}) {
        for (uint8_t imu_address : imu_addresses) {
            TEST_ASSERT_NOT_EQUAL(imu_address, pmm_address);
        }
    }
}

void test_no_smbus_traffic_while_the_pmm_authenticates_the_battery() {
    set_healthy_pmm();
    init_pmm();
    run_pmm_ms(pmm::QUIET_AFTER_BOOT_MS - 1);
    TEST_ASSERT_TRUE(fake::smbus.log.empty());
    TEST_ASSERT_FALSE(pmm::ready());
    run_pmm_ms(1);
    TEST_ASSERT_EQUAL(1, fake::smbus.log.size());
    TEST_ASSERT_TRUE(pmm::ready());
}

void test_init_later_than_the_boot_wait_probes_straight_away() {
    set_healthy_pmm();
    fake::now_ms = 60000;
    init_pmm();
    run_pmm_ms(1);
    TEST_ASSERT_TRUE(pmm::ready());
}

void test_a_second_init_starts_over() {
    init_pmm_settled();
    pmm::init(i2c3_bus);
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::UNKNOWN);
    TEST_ASSERT_FALSE(pmm::get_status().soc_pct.has_value());
    TEST_ASSERT_FALSE(pmm::ready());
    TEST_ASSERT_EQUAL_UINT32(fake::now_ms, pmm::get_status().wall_since_ms);
    run_pmm_ms(1);
    TEST_ASSERT_TRUE(pmm::ready());
}

// --- Probe ---

void test_probe_retries_every_second_until_the_pmm_answers() {
    set_healthy_pmm();
    fake::smbus.status[CHARGER] = 3;  // not there: the STM32 core reports its address NACK as 3
    init_pmm();
    run_pmm_ms(pmm::QUIET_AFTER_BOOT_MS + 3 * pmm::PROBE_RETRY_MS);

    TEST_ASSERT_EQUAL(4, count_transactions(CHARGER, pmm35::CHARGER_SPEC_INFO));
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "No reply from the PMM35 (NACK), retrying every 1000 ms"));
    TEST_ASSERT_FALSE(pmm::ready());
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::UNKNOWN);

    fake::smbus.status.erase(CHARGER);
    run_pmm_ms(pmm::PROBE_RETRY_MS);
    TEST_ASSERT_TRUE(pmm::ready());
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "PMM35 found"));
}

void test_probe_carries_on_with_an_unexpected_spec_info() {
    set_healthy_pmm();
    fake::smbus.words[CHARGER][pmm35::CHARGER_SPEC_INFO] = 0x0001;
    init_pmm_ready();
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "ChargerSpecInfo() is 0x0001, a PMM35 reads 0x0003"));
}

void test_without_write_config_the_flash_is_never_written() {
    TEST_ASSERT_FALSE(pmm::WRITE_CONFIG);
    set_healthy_pmm();  // the factory defaults, not ours
    init_pmm_ready();
    run_pmm_ms(10000);
    for (const fake::SmbusTransaction& transaction : fake::smbus.log) {
        TEST_ASSERT_FALSE(transaction.write);
    }
    TEST_ASSERT_EQUAL(0, count_transactions(CHARGER, pmm35::INPUT_CURRENT_LIMIT));
}

// --- Polling ---

void test_poll_reads_charger_status_every_other_slot_and_the_rest_in_turn() {
    set_healthy_pmm();
    init_pmm_ready();
    fake::smbus.log.clear();
    run_pmm_ms(10 * pmm::SLOT_MS);

    const std::pair<uint8_t, uint8_t> expected[] = {
        {CHARGER, pmm35::CHARGER_STATUS}, {BATTERY, pmm35::BATTERY_RSOC},
        {CHARGER, pmm35::CHARGER_STATUS}, {BATTERY, pmm35::BATTERY_VOLTAGE},
        {CHARGER, pmm35::CHARGER_STATUS}, {BATTERY, pmm35::BATTERY_CURRENT},
        {CHARGER, pmm35::CHARGER_STATUS}, {EXTENDED, pmm35::ERROR},
        {CHARGER, pmm35::CHARGER_STATUS}, {CHARGER, pmm35::INPUT_VOLTAGE},
    };
    TEST_ASSERT_EQUAL(10, fake::smbus.log.size());
    for (size_t i = 0; i < 10; i++) {
        TEST_ASSERT_EQUAL_HEX8(expected[i].first, fake::smbus.log[i].address);
        TEST_ASSERT_EQUAL_HEX8(expected[i].second, fake::smbus.log[i].command);
        TEST_ASSERT_FALSE(fake::smbus.log[i].write);
    }
    // Then round again
    run_pmm_ms(2 * pmm::SLOT_MS);
    TEST_ASSERT_EQUAL_HEX8(pmm35::BATTERY_RSOC, fake::smbus.log[11].command);
}

void test_one_transaction_per_slot() {
    set_healthy_pmm();
    init_pmm_ready();
    fake::smbus.log.clear();
    run_pmm_ms(pmm::SLOT_MS - 1);
    TEST_ASSERT_EQUAL(0, fake::smbus.log.size());
    run_pmm_ms(1);
    TEST_ASSERT_EQUAL(1, fake::smbus.log.size());
    run_pmm_ms(pmm::SLOT_MS - 1);
    TEST_ASSERT_EQUAL(1, fake::smbus.log.size());
}

void test_status_values_are_converted() {
    set_healthy_pmm();
    fake::smbus.words[BATTERY][pmm35::BATTERY_RSOC] = 64;
    fake::smbus.words[BATTERY][pmm35::BATTERY_VOLTAGE] = 25234;
    fake::smbus.words[BATTERY][pmm35::BATTERY_CURRENT] = static_cast<uint16_t>(-1234);
    fake::smbus.words[CHARGER][pmm35::INPUT_VOLTAGE] = 24120;
    fake::smbus.words[EXTENDED][pmm35::ERROR] = 0x4000;  // reserved bit: kept raw, not named
    init_pmm_ready();
    run_pmm_ms(10 * pmm::SLOT_MS);

    const pmm::PowerStatus& status = pmm::get_status();
    TEST_ASSERT_EQUAL_UINT8(64, *status.soc_pct);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 25.234f, *status.battery_v);
    TEST_ASSERT_EQUAL_INT16(-1234, *status.battery_ma);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 24.12f, *status.input_v);
    TEST_ASSERT_EQUAL_HEX16(0xC032, *status.charger_status);  // raw: AC, battery, Level 3, polling
    TEST_ASSERT_EQUAL_HEX16(0x4000, *status.errors);
    TEST_ASSERT_TRUE(status.battery_present);
    TEST_ASSERT_EQUAL(0, count_logs("WARNING", "PMM error"));
}

void test_state_of_charge_is_capped_at_100() {
    set_healthy_pmm();
    fake::smbus.words[BATTERY][pmm35::BATTERY_RSOC] = 105;
    init_pmm_ready();
    run_until_reads(BATTERY, pmm35::BATTERY_RSOC);
    TEST_ASSERT_EQUAL_UINT8(100, *pmm::get_status().soc_pct);
}

void test_values_are_empty_until_read() {
    set_healthy_pmm();
    init_pmm_ready();
    const pmm::PowerStatus& status = pmm::get_status();
    TEST_ASSERT_FALSE(status.soc_pct.has_value());
    TEST_ASSERT_FALSE(status.battery_v.has_value());
    TEST_ASSERT_FALSE(status.battery_ma.has_value());
    TEST_ASSERT_FALSE(status.input_v.has_value());
    TEST_ASSERT_FALSE(status.charger_status.has_value());
    TEST_ASSERT_FALSE(status.errors.has_value());
    TEST_ASSERT_FALSE(status.battery_present);
}

// --- The wall flag ---

void test_wall_flag_follows_ac_present_after_three_reads_in_a_row() {
    set_healthy_pmm();
    init_pmm_ready();
    run_until_charger_status_reads(pmm::WALL_DEBOUNCE_READS - 1);
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::UNKNOWN);
    run_until_charger_status_reads(1);
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::CONNECTED);
    TEST_ASSERT_EQUAL_UINT32(fake::now_ms, pmm::get_status().wall_since_ms);
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Wall power: CONNECTED (was UNKNOWN)"));

    // Unplugged
    const uint32_t connected_ms = fake::now_ms;
    set_charger_status(false);
    run_until_charger_status_reads(pmm::WALL_DEBOUNCE_READS - 1);
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::CONNECTED);
    TEST_ASSERT_EQUAL_UINT32(connected_ms, pmm::get_status().wall_since_ms);
    run_until_charger_status_reads(1);
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::DISCONNECTED);
    TEST_ASSERT_EQUAL_UINT32(fake::now_ms, pmm::get_status().wall_since_ms);
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Wall power: DISCONNECTED (was CONNECTED)"));
}

void test_a_glitch_in_ac_present_doesnt_change_the_wall_flag() {
    init_pmm_settled();
    for (int glitch_reads = 1; glitch_reads < pmm::WALL_DEBOUNCE_READS; glitch_reads++) {
        set_charger_status(false);
        run_until_charger_status_reads(glitch_reads);
        set_charger_status(true);
        run_until_charger_status_reads(1);
        TEST_ASSERT_TRUE(pmm::wall_state() == WallState::CONNECTED);
    }
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Wall power"));
}

void test_wall_flag_goes_unknown_when_charger_status_stops_coming() {
    init_pmm_settled();
    fake::smbus.status[CHARGER] = 4;  // timeout
    fake::smbus.status[EXTENDED] = 4;
    const uint32_t last_read_ms = pmm::_charger_status_ms;

    run_pmm_ms(last_read_ms + pmm::WALL_STALE_MS - fake::now_ms);
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::CONNECTED);
    run_pmm_ms(1);
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::UNKNOWN);
    TEST_ASSERT_TRUE(pmm::get_status().source == PowerSource::UNKNOWN);
    TEST_ASSERT_FALSE(pmm::get_status().charger_status.has_value());
    TEST_ASSERT_FALSE(pmm::get_status().battery_present);
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "No ChargerStatus() from the PMM35"));

    // Once only, and back again (debounced afresh) when the PMM answers
    run_pmm_ms(5000);
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "No ChargerStatus() from the PMM35"));
    fake::smbus.status.clear();
    run_until_charger_status_reads(pmm::WALL_DEBOUNCE_READS - 1);
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::UNKNOWN);
    run_until_charger_status_reads(1);
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::CONNECTED);
}

void test_battery_present_follows_charger_status() {
    init_pmm_settled();
    TEST_ASSERT_TRUE(pmm::get_status().battery_present);
    set_charger_status(true, false);
    run_until_charger_status_reads(1);  // not debounced
    TEST_ASSERT_FALSE(pmm::get_status().battery_present);
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Battery not present"));
}

// --- Power source ---

void test_power_source_follows_the_wall_and_the_battery_current() {
    init_pmm_settled(false);
    TEST_ASSERT_TRUE(pmm::get_status().source == PowerSource::BATTERY);

    // Plugged in: the battery still runs the device until the PMM switches over
    set_charger_status(true);
    run_until_charger_status_reads(pmm::WALL_DEBOUNCE_READS);
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::CONNECTED);
    TEST_ASSERT_TRUE(pmm::get_status().source == PowerSource::BATTERY);  // still discharging at -1500 mA

    // Switched over: the battery charging, or idle within its noise
    const int16_t wall_currents[] = {500, 0, -50};
    for (int16_t current_ma : wall_currents) {
        fake::smbus.words[BATTERY][pmm35::BATTERY_CURRENT] = static_cast<uint16_t>(current_ma);
        run_until_reads(BATTERY, pmm35::BATTERY_CURRENT);
        TEST_ASSERT_TRUE(pmm::get_status().source == PowerSource::WALL);
    }
    fake::smbus.words[BATTERY][pmm35::BATTERY_CURRENT] = static_cast<uint16_t>(-150);
    run_until_reads(BATTERY, pmm35::BATTERY_CURRENT);
    TEST_ASSERT_TRUE(pmm::get_status().source == PowerSource::BATTERY);
}

void test_power_source_is_unknown_until_the_wall_flag_is_known() {
    set_healthy_pmm();
    init_pmm_ready();
    // A battery current read before the wall flag settles (it's read after three ChargerStatus() reads, so set here)
    for (int16_t current_ma : {static_cast<int16_t>(-1500), static_cast<int16_t>(500)}) {
        pmm::_status.battery_ma = current_ma;
        pmm::_update_source();
        TEST_ASSERT_TRUE(pmm::wall_state() == WallState::UNKNOWN);
        TEST_ASSERT_TRUE(pmm::get_status().source == PowerSource::UNKNOWN);
    }
}

// --- Staleness ---

void test_a_silent_battery_drops_its_values_and_keeps_the_wall_flag() {
    init_pmm_settled();
    run_pmm_ms(10 * pmm::SLOT_MS);  // every value read
    TEST_ASSERT_TRUE(pmm::get_status().soc_pct.has_value());
    fake::smbus.status[BATTERY] = 3;

    run_pmm_ms(pmm::VALUE_STALE_MS + 10 * pmm::SLOT_MS);
    const pmm::PowerStatus& status = pmm::get_status();
    TEST_ASSERT_FALSE(status.soc_pct.has_value());
    TEST_ASSERT_FALSE(status.battery_v.has_value());
    TEST_ASSERT_FALSE(status.battery_ma.has_value());
    // The PMM's own values and the wall flag stay
    TEST_ASSERT_TRUE(status.input_v.has_value());
    TEST_ASSERT_TRUE(status.errors.has_value());
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::CONNECTED);
    TEST_ASSERT_TRUE(status.source == PowerSource::WALL);  // no current to say otherwise
    // A silent battery is absent or asleep, not a PMM failure
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "PMM35 not answering"));
}

void test_a_value_is_kept_until_it_goes_stale() {
    init_pmm_settled();
    run_until_reads(BATTERY, pmm35::BATTERY_RSOC);
    const uint32_t read_ms = fake::now_ms;
    fake::smbus.status[BATTERY] = 3;
    run_pmm_ms(read_ms + pmm::VALUE_STALE_MS - fake::now_ms);
    TEST_ASSERT_TRUE(pmm::get_status().soc_pct.has_value());
    run_pmm_ms(1);
    TEST_ASSERT_FALSE(pmm::get_status().soc_pct.has_value());
}

// --- Error() and InputVoltage() ---

void test_error_bits_are_named_when_set_and_when_cleared() {
    init_pmm_settled();
    fake::smbus.words[EXTENDED][pmm35::ERROR] = (1u << 4) | (1u << 13);
    run_until_reads(EXTENDED, pmm35::ERROR);
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "PMM error: charging power reduced, PMM hot (>= 75 C) (Error() bit 4)"));
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "PMM error: battery not authentic, won't charge (Error() bit 13)"));

    // Still set: not printed again
    run_until_reads(EXTENDED, pmm35::ERROR);
    TEST_ASSERT_EQUAL(2, count_logs("WARNING", "PMM error"));

    fake::smbus.words[EXTENDED][pmm35::ERROR] = 1u << 13;
    run_until_reads(EXTENDED, pmm35::ERROR);
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "PMM error cleared: charging power reduced, PMM hot (>= 75 C) (Error() bit 4)"));
    TEST_ASSERT_EQUAL(2, count_logs("WARNING", "PMM error"));
}

void test_every_defined_error_bit_has_a_name() {
    TEST_ASSERT_EQUAL(14, pmm::ERROR_BIT_COUNT);  // bits 14 and 15 are reserved
    TEST_ASSERT_EQUAL_STRING(pmm::ERROR_BIT_NAMES[6], pmm::ERROR_BIT_NAMES[7]);  // both corrupted flash
}

void test_input_voltage_disagreeing_with_ac_present_twice_in_a_row_is_printed_once() {
    init_pmm_settled();
    fake::smbus.words[CHARGER][pmm35::INPUT_VOLTAGE] = 5000;  // below the PMM's 12 V, but AC_PRESENT
    run_until_reads(CHARGER, pmm35::INPUT_VOLTAGE);
    TEST_ASSERT_EQUAL(0, count_logs("WARNING", "PMM input"));
    run_until_reads(CHARGER, pmm35::INPUT_VOLTAGE, 3);
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "PMM input at 5.0 V, but its ChargerStatus() says the wall supply is present"));

    // Agreeing again starts the count over
    fake::smbus.words[CHARGER][pmm35::INPUT_VOLTAGE] = 24000;
    run_until_reads(CHARGER, pmm35::INPUT_VOLTAGE);
    fake::smbus.words[CHARGER][pmm35::INPUT_VOLTAGE] = 5000;
    run_until_reads(CHARGER, pmm35::INPUT_VOLTAGE);
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "PMM input"));
}

void test_input_voltage_with_no_charger_status_isnt_compared() {
    set_healthy_pmm();
    init_pmm_ready();  // no ChargerStatus() read yet
    pmm::_on_input_voltage(5.0f);
    pmm::_on_input_voltage(5.0f);
    TEST_ASSERT_EQUAL(0, count_logs("WARNING", "PMM input"));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 5.0f, *pmm::get_status().input_v);
}

// --- Failure prints ---

void test_pmm_failures_are_printed_once_when_they_start_and_when_they_stop() {
    init_pmm_settled();
    fake::smbus.status[CHARGER] = 3;  // NACK
    fake::smbus.status[EXTENDED] = 3;
    run_pmm_ms(30 * pmm::SLOT_MS);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "PMM35 not answering: 10 failed transactions in a row, last: NACK"));

    fake::smbus.status.clear();
    run_pmm_ms(2 * pmm::SLOT_MS);
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "PMM35 answering again after"));
    TEST_ASSERT_EQUAL(0, pmm::_pmm_failures);
}

void test_fewer_failures_than_the_print_count_arent_printed() {
    init_pmm_settled();
    fake::smbus.status[CHARGER] = 3;
    run_until_charger_status_reads(pmm::FAILURE_LOG_COUNT - 3);
    fake::smbus.status.clear();
    run_pmm_ms(10 * pmm::SLOT_MS);
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "PMM35 not answering"));
    TEST_ASSERT_EQUAL(0, count_logs("INFO", "PMM35 answering again"));
}

void test_a_failed_read_is_a_failed_transaction() {
    init_pmm_settled();
    fake::smbus.failed_reads.insert(CHARGER);
    fake::smbus.failed_reads.insert(EXTENDED);
    run_pmm_ms(30 * pmm::SLOT_MS);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR",
                                    "PMM35 not answering: 10 failed transactions in a row, last: bus error or timeout"));
}

void test_a_lost_arbitration_is_just_retried() {
    // The PMM35 polls the battery (a Level 3 charger, polling on) and the battery talks to it, both as bus masters,
    // so now and then a transaction of ours loses arbitration: the core's code 4. The next read is the retry
    init_pmm_settled();
    fake::smbus.status[CHARGER] = 4;
    run_until_charger_status_reads(1);
    fake::smbus.status.clear();
    run_until_charger_status_reads(1);
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::CONNECTED);
    TEST_ASSERT_EQUAL(0, pmm::_pmm_failures);
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "PMM35"));
    TEST_ASSERT_EQUAL(0, count_logs("WARNING", "PMM35"));
}

void test_the_wall_and_battery_flags_read_only_their_bits() {
    // Unplugged, a PMM35 also sets Power Fail, and always Level 3 and polling: none of those is the wall or battery
    init_pmm_settled(false);
    TEST_ASSERT_TRUE(pmm::get_status().battery_present);
    TEST_ASSERT_EQUAL_HEX16(0x6032, *pmm::get_status().charger_status);
    set_charger_status(true, false);
    run_until_charger_status_reads(pmm::WALL_DEBOUNCE_READS);
    TEST_ASSERT_TRUE(pmm::wall_state() == WallState::CONNECTED);
    TEST_ASSERT_FALSE(pmm::get_status().battery_present);
}

void test_bus_status_names() {
    const char* const names[] = {"OK", "data too long", "NACK on address", "NACK", "bus error or timeout", "timeout"};
    for (uint8_t status = 0; status < 6; status++) {
        TEST_ASSERT_EQUAL_STRING(names[status], pmm::_bus_status_name(status));
    }
    TEST_ASSERT_EQUAL_STRING("unknown error", pmm::_bus_status_name(9));
}

// --- Flash settings (CONFIGURE) ---

void test_setting_matches_allows_rounding_down_to_its_step_only() {
    const pmm::Setting limit = {"InputCurrentLimit", CHARGER, pmm35::INPUT_CURRENT_LIMIT, 5000, 240};
    TEST_ASSERT_TRUE(pmm::_setting_matches(limit, 5000));
    TEST_ASSERT_TRUE(pmm::_setting_matches(limit, 5000 - 239));
    TEST_ASSERT_FALSE(pmm::_setting_matches(limit, 5000 - 240));
    TEST_ASSERT_FALSE(pmm::_setting_matches(limit, 5001));  // never rounded up
    TEST_ASSERT_FALSE(pmm::_setting_matches(limit, 8000));

    const pmm::Setting off = {"CustomChargingCurrent", EXTENDED, pmm35::CUSTOM_CHARGING_CURRENT, 0, 48};
    TEST_ASSERT_TRUE(pmm::_setting_matches(off, 0));
    TEST_ASSERT_FALSE(pmm::_setting_matches(off, 47));
}

void test_settings_are_the_header_constants_in_range() {
    TEST_ASSERT_EQUAL(2, pmm::SETTING_COUNT);
    TEST_ASSERT_EQUAL_UINT16(pmm::INPUT_CURRENT_LIMIT_MA, pmm::SETTINGS[0].target_ma);
    TEST_ASSERT_EQUAL_UINT16(pmm::CUSTOM_CHARGING_CURRENT_MA, pmm::SETTINGS[1].target_ma);
    TEST_ASSERT_TRUE(pmm::INPUT_CURRENT_LIMIT_MA >= 3205 && pmm::INPUT_CURRENT_LIMIT_MA <= 20000);
    TEST_ASSERT_TRUE(pmm::CUSTOM_CHARGING_CURRENT_MA == 0 ||
                     (pmm::CUSTOM_CHARGING_CURRENT_MA >= 612 && pmm::CUSTOM_CHARGING_CURRENT_MA <= 6000));
    TEST_ASSERT_TRUE(pmm::SLOT_MS >= pmm::FLASH_WRITE_SETTLE_MS);
}

void test_configure_leaves_settings_that_already_match() {
    set_healthy_pmm();
    set_pmm_configured();
    init_pmm_ready();
    start_configure();

    run_slot();
    run_slot();
    TEST_ASSERT_TRUE(pmm::ready());
    TEST_ASSERT_EQUAL(2, fake::smbus.log.size());
    for (const fake::SmbusTransaction& transaction : fake::smbus.log) {
        TEST_ASSERT_FALSE(transaction.write);
    }
    TEST_ASSERT_EQUAL(1, count_logs("DEBUG", "PMM35 InputCurrentLimit already 5000 mA"));
    TEST_ASSERT_EQUAL(1, count_logs("DEBUG", "PMM35 CustomChargingCurrent already 3000 mA"));
}

void test_configure_writes_a_setting_thats_off_then_verifies_it_a_slot_later() {
    set_healthy_pmm();
    set_pmm_configured();
    fake::smbus.words[CHARGER][pmm35::INPUT_CURRENT_LIMIT] = pmm35::INPUT_CURRENT_LIMIT_DEFAULT_MA;
    init_pmm_ready();
    start_configure();

    run_slot();  // read
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "PMM35 InputCurrentLimit is 8000 mA, writing 5000 mA to its flash"));
    run_slot();  // write
    const fake::SmbusTransaction& write = fake::smbus.log.back();
    TEST_ASSERT_TRUE(write.write);
    TEST_ASSERT_EQUAL_HEX8(CHARGER, write.address);
    TEST_ASSERT_EQUAL_HEX8(pmm35::INPUT_CURRENT_LIMIT, write.command);
    TEST_ASSERT_EQUAL_UINT16(5000, write.value);
    // The PMM rounds it down to its 240 mA step
    fake::smbus.words[CHARGER][pmm35::INPUT_CURRENT_LIMIT] = 4925;
    run_slot();  // verify
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "PMM35 InputCurrentLimit set to 4925 mA (asked for 5000)"));
    run_slot();  // the next setting, already right
    TEST_ASSERT_TRUE(pmm::ready());
    TEST_ASSERT_EQUAL(1, int(std::count_if(fake::smbus.log.begin(), fake::smbus.log.end(),
                                           [](const fake::SmbusTransaction& t) { return t.write; })));
}

void test_configure_reports_a_setting_that_doesnt_take() {
    set_healthy_pmm();
    set_pmm_configured();
    fake::smbus.words[EXTENDED][pmm35::CUSTOM_CHARGING_CURRENT] = pmm35::CUSTOM_CHARGING_CURRENT_DEFAULT_MA;
    init_pmm_ready();
    start_configure();

    run_slot();  // InputCurrentLimit already right
    run_slot();  // CustomChargingCurrent read
    run_slot();  // write
    fake::smbus.words[EXTENDED][pmm35::CUSTOM_CHARGING_CURRENT] = 0;  // didn't take
    run_slot();  // verify
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "PMM35 CustomChargingCurrent reads 0 mA after writing 3000 mA, leaving it"));
    TEST_ASSERT_TRUE(pmm::ready());
}

void test_configure_gives_up_on_a_setting_after_its_attempts() {
    set_healthy_pmm();  // the factory defaults: both off
    init_pmm_ready();
    start_configure();

    run_slot();  // read: off
    fake::smbus.status[CHARGER] = 3;  // the writes fail
    for (int attempt = 0; attempt < pmm::CONFIG_ATTEMPTS; attempt++) {
        TEST_ASSERT_EQUAL(0, pmm::_setting_index);
        run_slot();
    }
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "PMM35 InputCurrentLimit: couldn't write it (NACK), leaving it"));
    TEST_ASSERT_EQUAL(1, pmm::_setting_index);  // on to the next

    // A read that keeps failing gives up the same way
    fake::smbus.status.clear();
    fake::smbus.status[EXTENDED] = 4;
    run_pmm_ms(pmm::CONFIG_ATTEMPTS * pmm::SLOT_MS);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR",
                                    "PMM35 CustomChargingCurrent: couldn't read it (bus error or timeout), leaving it"));
    TEST_ASSERT_TRUE(pmm::ready());
}

void test_configure_from_the_factory_defaults_writes_only_the_two_settings() {
    // Never the registers that would change the hardware: SwitchSMBusAlert() (J11 pin 5 drives LED5, which the MCU
    // can't read as an alert), EnablePullups(), Reset(), the low power mode, PowerPathControl() or ExtConfigAddress()
    set_healthy_pmm();
    init_pmm_ready();
    start_configure();
    run_pmm_ms(10 * pmm::SLOT_MS);
    TEST_ASSERT_TRUE(pmm::ready());
    TEST_ASSERT_EQUAL(1, count_writes_to(CHARGER, pmm35::INPUT_CURRENT_LIMIT));
    TEST_ASSERT_EQUAL(1, count_writes_to(EXTENDED, pmm35::CUSTOM_CHARGING_CURRENT));
    TEST_ASSERT_EQUAL(2, int(std::count_if(fake::smbus.log.begin(), fake::smbus.log.end(),
                                           [](const fake::SmbusTransaction& t) { return t.write; })));
    for (uint8_t command : {pmm35::SWITCH_SMBUS_ALERT, pmm35::ENABLE_PULLUPS, pmm35::RESET,
                            pmm35::LOW_POWER_CONSUMPTION_MODE, pmm35::POWER_PATH_CONTROL}) {
        TEST_ASSERT_EQUAL(0, count_writes_to(EXTENDED, command));
    }
    TEST_ASSERT_EQUAL(0, count_writes_to(CHARGER, pmm35::EXT_CONFIG_ADDRESS));
}

// --- Against the PMM35 Specification Rev D ---
// The tests above run pmm.cpp against a PMM35 built from the Spec (with_pmm.h). These also pin pmm.cpp's own constants
// to the numbers printed in the Spec, and check the bytes on the wire against its examples (Spec 6)

// A transaction's bytes on the wire, as hex like the Spec's examples: "12 3E 13 3E 49"
std::string wire_hex(const std::vector<uint8_t>& bytes) {
    std::string hex;
    char byte_hex[4];
    for (uint8_t byte : bytes) {
        snprintf(byte_hex, sizeof(byte_hex), hex.empty() ? "%02X" : " %02X", byte);
        hex += byte_hex;
    }
    return hex;
}

void test_addresses_and_command_codes_are_the_specs() {
    // Spec 5, Table 5
    TEST_ASSERT_EQUAL_HEX8(0x09, pmm::CHARGER_ADDRESS);
    TEST_ASSERT_EQUAL_HEX8(0x0B, pmm::BATTERY_ADDRESS);
    TEST_ASSERT_EQUAL_HEX8(0x33, pmm::EXTENDED_ADDRESS);  // the factory default
    // Spec 5.1, Tables 6 and 7
    TEST_ASSERT_EQUAL_HEX8(0x11, pmm::CMD_CHARGER_SPEC_INFO);
    TEST_ASSERT_EQUAL_HEX8(0x13, pmm::CMD_CHARGER_STATUS);
    TEST_ASSERT_EQUAL_HEX8(0x3E, pmm::CMD_INPUT_VOLTAGE);
    TEST_ASSERT_EQUAL_HEX8(0x3F, pmm::CMD_INPUT_CURRENT_LIMIT);
    TEST_ASSERT_EQUAL_HEX16(0x0003, pmm::CHARGER_SPEC_INFO_PMM35);  // "will always respond with the value 0x0003"
    // Spec 5.2, Table 10
    TEST_ASSERT_EQUAL_HEX8(0x60, pmm::CMD_CUSTOM_CHARGING_CURRENT);
    TEST_ASSERT_EQUAL_HEX8(0x64, pmm::CMD_ERROR);
    // The battery's: not in the Spec, but the Smart Battery Data Specification's Voltage(), Current() and
    // RelativeStateOfCharge(), which the Spec's CustomChargingLimit() also calls 0x0D
    TEST_ASSERT_EQUAL_HEX8(0x09, pmm::CMD_BATTERY_VOLTAGE);
    TEST_ASSERT_EQUAL_HEX8(0x0A, pmm::CMD_BATTERY_CURRENT);
    TEST_ASSERT_EQUAL_HEX8(0x0D, pmm::CMD_BATTERY_RSOC);
}

void test_status_and_error_bits_are_the_specs() {
    // Spec 5.1, Table 9
    TEST_ASSERT_EQUAL_HEX16(0x8000, pmm::STATUS_AC_PRESENT);       // bit 15
    TEST_ASSERT_EQUAL_HEX16(0x4000, pmm::STATUS_BATTERY_PRESENT);  // bit 14
    // Spec 5.2, Table 11: each name is in its bit's place
    const struct {
        int bit;
        const char* words;
    } bits[] = {
        {0, "measured by the battery"}, {1, "measured by the charger"}, {2, "power loss"},
        {3, "rejected"},                {4, "reduced"},                 {5, "115 C"},
        {6, "corrupted flash"},         {7, "corrupted flash"},         {8, "24 h"},
        {9, "wake-up"},                 {10, "communication"},          {11, "current measurement"},
        {12, "flash write"},            {13, "not authentic"},
    };
    TEST_ASSERT_EQUAL(14, pmm::ERROR_BIT_COUNT);  // bits 14 and 15 are reserved
    for (const auto& bit : bits) {
        TEST_ASSERT_NOT_NULL_MESSAGE(strstr(pmm::ERROR_BIT_NAMES[bit.bit], bit.words), bit.words);
    }
}

void test_flash_settings_and_timing_are_the_specs() {
    // InputCurrentLimit(): Spec 5.1, 240 mA steps. CustomChargingCurrent(): Spec 5.2, 48 mA steps
    TEST_ASSERT_EQUAL_HEX8(0x09, pmm::SETTINGS[0].address);
    TEST_ASSERT_EQUAL_HEX8(0x3F, pmm::SETTINGS[0].command);
    TEST_ASSERT_EQUAL(240, pmm::SETTINGS[0].step_ma);
    TEST_ASSERT_EQUAL_HEX8(0x33, pmm::SETTINGS[1].address);
    TEST_ASSERT_EQUAL_HEX8(0x60, pmm::SETTINGS[1].command);
    TEST_ASSERT_EQUAL(48, pmm::SETTINGS[1].step_ma);
    // "wait 20 ms before sending the next SMBus command" after a flash write
    TEST_ASSERT_EQUAL(20, pmm::FLASH_WRITE_SETTLE_MS);
    // Spec 3.6.2: the PMM counts the wall supply as unplugged below 12 V
    TEST_ASSERT_EQUAL_FLOAT(12.0f, pmm::WALL_PRESENT_INPUT_V);
}

void test_write_word_is_the_specs_example() {
    // Spec 6: setting CustomChargingCurrent() to 2000 mA is S 0x66 A 0x60 A 0xD0 A 0x07 A P
    set_healthy_pmm();
    init_pmm_ready();
    fake::smbus.log.clear();
    TEST_ASSERT_TRUE(pmm::_write_word(pmm35::EXTENDED, pmm35::CUSTOM_CHARGING_CURRENT, 2000));
    TEST_ASSERT_EQUAL(1, fake::smbus.log.size());
    TEST_ASSERT_EQUAL_STRING("66 60 D0 07", wire_hex(fake::smbus.log[0].wire).c_str());
}

void test_reading_input_voltage_is_the_specs_example() {
    // Spec 6.5: InputVoltage() returning 18.75 V is S 0x12 A 0x3E A S 0x13 A 0x3E A 0x49 /A P
    set_healthy_pmm();
    fake::smbus.words[CHARGER][pmm35::INPUT_VOLTAGE] = 18750;
    init_pmm_ready();
    run_until_reads(CHARGER, pmm35::INPUT_VOLTAGE);
    const fake::SmbusTransaction& read = fake::smbus.log.back();
    TEST_ASSERT_EQUAL_STRING("12 3E 13 3E 49", wire_hex(read.wire).c_str());
    TEST_ASSERT_TRUE(pmm::get_status().input_v.has_value());
    TEST_ASSERT_FLOAT_WITHIN(0.001f, 18.75f, *pmm::get_status().input_v);
}

void test_every_poll_is_a_read_word_to_the_specs_addresses() {
    // Spec 5, Table 5's write and read address bytes, and Spec 6.5's Read Word: the write address byte and the command
    // code, a repeated start, the read address byte, then the word low byte first
    const std::map<uint8_t, std::pair<uint8_t, uint8_t>> address_bytes = {
        {0x09, {0x12, 0x13}}, {0x0B, {0x16, 0x17}}, {0x33, {0x66, 0x67}}};
    init_pmm_settled();
    fake::smbus.log.clear();
    run_pmm_ms(20 * pmm::SLOT_MS);  // every register, more than once
    std::set<uint8_t> addresses;
    for (const fake::SmbusTransaction& transaction : fake::smbus.log) {
        TEST_ASSERT_TRUE(address_bytes.count(transaction.address) == 1);
        const std::pair<uint8_t, uint8_t>& bytes = address_bytes.at(transaction.address);
        const std::vector<uint8_t> expected = {bytes.first, transaction.command, bytes.second,
                                               static_cast<uint8_t>(transaction.value & 0xFF),
                                               static_cast<uint8_t>(transaction.value >> 8)};
        TEST_ASSERT_EQUAL_STRING(wire_hex(expected).c_str(), wire_hex(transaction.wire).c_str());
        addresses.insert(transaction.address);
    }
    TEST_ASSERT_EQUAL(3, addresses.size());
}

void test_a_read_word_without_its_repeated_start_reads_nothing() {
    // The fake bus answers only a proper Read Word, so a read sent any other way fails these tests
    set_healthy_pmm();
    init_pmm_ready();
    pmm::_bus->beginTransmission(pmm35::CHARGER);
    pmm::_bus->write(pmm35::CHARGER_STATUS);
    TEST_ASSERT_EQUAL(0, pmm::_bus->endTransmission());  // a stop, not a repeated start
    TEST_ASSERT_EQUAL(0, pmm::_bus->requestFrom(pmm35::CHARGER, static_cast<uint8_t>(2)));
    TEST_ASSERT_TRUE(pmm::_read_word(pmm35::CHARGER, pmm35::CHARGER_STATUS).has_value());
}

// --- Names ---

void test_names_for_the_prints() {
    TEST_ASSERT_EQUAL_STRING("UNKNOWN", pmm::wall_state_name(WallState::UNKNOWN));
    TEST_ASSERT_EQUAL_STRING("CONNECTED", pmm::wall_state_name(WallState::CONNECTED));
    TEST_ASSERT_EQUAL_STRING("DISCONNECTED", pmm::wall_state_name(WallState::DISCONNECTED));
    TEST_ASSERT_EQUAL_STRING("UNKNOWN_WALL_STATE", pmm::wall_state_name(static_cast<WallState>(99)));
    TEST_ASSERT_EQUAL_STRING("UNKNOWN", pmm::power_source_name(PowerSource::UNKNOWN));
    TEST_ASSERT_EQUAL_STRING("WALL", pmm::power_source_name(PowerSource::WALL));
    TEST_ASSERT_EQUAL_STRING("BATTERY", pmm::power_source_name(PowerSource::BATTERY));
    TEST_ASSERT_EQUAL_STRING("UNKNOWN_POWER_SOURCE", pmm::power_source_name(static_cast<PowerSource>(99)));
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_update_does_nothing_before_init);
    RUN_TEST(test_j11_is_wired_to_i2c3_and_pc11);
    RUN_TEST(test_init_uses_i2c3_as_it_is_and_leaves_reset_alone);
    RUN_TEST(test_the_pmm_and_battery_addresses_dont_clash_with_the_imus);
    RUN_TEST(test_no_smbus_traffic_while_the_pmm_authenticates_the_battery);
    RUN_TEST(test_init_later_than_the_boot_wait_probes_straight_away);
    RUN_TEST(test_a_second_init_starts_over);
    RUN_TEST(test_probe_retries_every_second_until_the_pmm_answers);
    RUN_TEST(test_probe_carries_on_with_an_unexpected_spec_info);
    RUN_TEST(test_without_write_config_the_flash_is_never_written);
    RUN_TEST(test_poll_reads_charger_status_every_other_slot_and_the_rest_in_turn);
    RUN_TEST(test_one_transaction_per_slot);
    RUN_TEST(test_status_values_are_converted);
    RUN_TEST(test_state_of_charge_is_capped_at_100);
    RUN_TEST(test_values_are_empty_until_read);
    RUN_TEST(test_wall_flag_follows_ac_present_after_three_reads_in_a_row);
    RUN_TEST(test_a_glitch_in_ac_present_doesnt_change_the_wall_flag);
    RUN_TEST(test_wall_flag_goes_unknown_when_charger_status_stops_coming);
    RUN_TEST(test_battery_present_follows_charger_status);
    RUN_TEST(test_power_source_follows_the_wall_and_the_battery_current);
    RUN_TEST(test_power_source_is_unknown_until_the_wall_flag_is_known);
    RUN_TEST(test_a_silent_battery_drops_its_values_and_keeps_the_wall_flag);
    RUN_TEST(test_a_value_is_kept_until_it_goes_stale);
    RUN_TEST(test_error_bits_are_named_when_set_and_when_cleared);
    RUN_TEST(test_every_defined_error_bit_has_a_name);
    RUN_TEST(test_input_voltage_disagreeing_with_ac_present_twice_in_a_row_is_printed_once);
    RUN_TEST(test_input_voltage_with_no_charger_status_isnt_compared);
    RUN_TEST(test_pmm_failures_are_printed_once_when_they_start_and_when_they_stop);
    RUN_TEST(test_fewer_failures_than_the_print_count_arent_printed);
    RUN_TEST(test_a_failed_read_is_a_failed_transaction);
    RUN_TEST(test_a_lost_arbitration_is_just_retried);
    RUN_TEST(test_the_wall_and_battery_flags_read_only_their_bits);
    RUN_TEST(test_bus_status_names);
    RUN_TEST(test_setting_matches_allows_rounding_down_to_its_step_only);
    RUN_TEST(test_settings_are_the_header_constants_in_range);
    RUN_TEST(test_configure_leaves_settings_that_already_match);
    RUN_TEST(test_configure_writes_a_setting_thats_off_then_verifies_it_a_slot_later);
    RUN_TEST(test_configure_reports_a_setting_that_doesnt_take);
    RUN_TEST(test_configure_gives_up_on_a_setting_after_its_attempts);
    RUN_TEST(test_configure_from_the_factory_defaults_writes_only_the_two_settings);
    RUN_TEST(test_addresses_and_command_codes_are_the_specs);
    RUN_TEST(test_status_and_error_bits_are_the_specs);
    RUN_TEST(test_flash_settings_and_timing_are_the_specs);
    RUN_TEST(test_write_word_is_the_specs_example);
    RUN_TEST(test_reading_input_voltage_is_the_specs_example);
    RUN_TEST(test_every_poll_is_a_read_word_to_the_specs_addresses);
    RUN_TEST(test_a_read_word_without_its_repeated_start_reads_nothing);
    RUN_TEST(test_names_for_the_prints);
    return UNITY_END();
}
