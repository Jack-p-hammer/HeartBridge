// pmm.cpp
#include "pmm.h"

#include "debug_print.h"
#include "pins.h"

namespace pmm {
namespace {

// --- SMBus addresses, 7-bit (Spec 5, Table 5) ---
constexpr uint8_t CHARGER_ADDRESS = 0x09;   // the PMM's standard smart charger registers
constexpr uint8_t BATTERY_ADDRESS = 0x0B;   // the smart battery
constexpr uint8_t EXTENDED_ADDRESS = 0x33;  // the PMM's extended registers (factory default address)

// --- PMM standard registers, at CHARGER_ADDRESS (Spec 5.1, Tables 6 and 7) ---
constexpr uint8_t CMD_CHARGER_SPEC_INFO = 0x11;    // always 0x0003 on a PMM35
constexpr uint8_t CMD_CHARGER_STATUS = 0x13;
constexpr uint8_t CMD_INPUT_CURRENT_LIMIT = 0x3F;  // mA, flash

// --- PMM extended registers, at EXTENDED_ADDRESS (Spec 5.2, Table 10) ---
constexpr uint8_t CMD_CUSTOM_CHARGING_CURRENT = 0x60;  // mA, flash
constexpr uint8_t CMD_ERROR = 0x64;

// --- Smart battery registers, at BATTERY_ADDRESS (RRC3570 Guide 9.4, Table 7) ---
constexpr uint8_t CMD_BATTERY_VOLTAGE = 0x09;  // mV
constexpr uint8_t CMD_BATTERY_CURRENT = 0x0A;  // mA, signed: positive charging
constexpr uint8_t CMD_BATTERY_RSOC = 0x0D;     // percent of full charge capacity
constexpr float V_PER_MV = 1e-3f;  // the battery's Voltage() reads in mV

constexpr uint16_t CHARGER_SPEC_INFO_PMM35 = 0x0003;

// --- ChargerStatus() bits (Spec 5.1, Table 9) ---
constexpr uint16_t STATUS_AC_PRESENT = 1u << 15;       // 1: charge power (the wall supply) is available
constexpr uint16_t STATUS_BATTERY_PRESENT = 1u << 14;

// Error() bit names (Spec 5.2, Table 11), for the prints. Bits 6 and 7 both mean corrupted flash; 14 and 15 are
// reserved
const char* const ERROR_BIT_NAMES[] = {
    "no charge current measured by the battery",  // 0
    "no charge current measured by the charger",  // 1
    "high power loss between PMM and battery",    // 2
    "charging parameters rejected",               // 3
    "charging power reduced, PMM hot (>= 75 C)",  // 4
    "charger too hot (>= 115 C), not charging",   // 5
    "corrupted flash",                            // 6
    "corrupted flash",                            // 7
    "charging timeout (24 h)",                    // 8
    "battery wake-up timeout (210 s)",            // 9
    "battery communication failure",              // 10
    "faulty current measurement",                 // 11
    "flash write error",                          // 12
    "battery not authentic, won't charge",        // 13
};
constexpr int ERROR_BIT_COUNT = sizeof(ERROR_BIT_NAMES) / sizeof(ERROR_BIT_NAMES[0]);

// --- Timing ---
// No SMBus traffic this long after power-up: the PMM authenticates the battery for ~2 s after it powers on, resets or
// gets a battery, and other traffic can make that fail, so it won't charge (Guide 3). The PMM is usually up long
// before the MCU, but not when they power on together
constexpr uint32_t QUIET_AFTER_BOOT_MS = 2500;
// One SMBus transaction per slot. Also keeps the 20 ms the PMM needs after a flash setting is written (Spec 5.1)
constexpr uint32_t SLOT_MS = 125;
constexpr uint32_t FLASH_WRITE_SETTLE_MS = 20;
static_assert(SLOT_MS >= FLASH_WRITE_SETTLE_MS, "a slot must outlast the PMM's flash write");
constexpr uint32_t PROBE_RETRY_MS = 1000;  // until the PMM first answers
// The wall flag changes once this many ChargerStatus() reads in a row agree. ChargerStatus() is every other slot, so
// a change shows up 0.5 to 0.75 s after the PMM sees it
constexpr int WALL_DEBOUNCE_READS = 3;
constexpr uint32_t WALL_STALE_MS = 2000;   // no ChargerStatus() read this long: its flags are dropped
constexpr uint32_t VALUE_STALE_MS = 5000;  // a PowerStatus value not read this long is dropped
constexpr int FAILURE_LOG_COUNT = 10;      // failed PMM transactions in a row before an error is printed
constexpr int CONFIG_ATTEMPTS = 5;         // tries at each setting before giving up on it

// A flash setting, checked (and written if WRITE_CONFIG) once the PMM is found
struct Setting {
    const char* name;
    uint8_t address;
    uint8_t command;
    uint16_t target_ma;
    uint16_t step_ma;  // the PMM rounds a setting down to its step, so the read-back can be up to step - 1 lower
};
const Setting SETTINGS[] = {
    {"InputCurrentLimit", CHARGER_ADDRESS, CMD_INPUT_CURRENT_LIMIT, INPUT_CURRENT_LIMIT_MA, 240},
    {"CustomChargingCurrent", EXTENDED_ADDRESS, CMD_CUSTOM_CHARGING_CURRENT, CUSTOM_CHARGING_CURRENT_MA, 48},
};
constexpr int SETTING_COUNT = sizeof(SETTINGS) / sizeof(SETTINGS[0]);
static_assert(INPUT_CURRENT_LIMIT_MA >= 3205 && INPUT_CURRENT_LIMIT_MA <= 20000,
              "INPUT_CURRENT_LIMIT_MA is outside the PMM's 3205 to 20000 mA");
static_assert(CUSTOM_CHARGING_CURRENT_MA == 0 ||
                  (CUSTOM_CHARGING_CURRENT_MA >= 612 && CUSTOM_CHARGING_CURRENT_MA <= 6000),
              "CUSTOM_CHARGING_CURRENT_MA must be 0 (off) or 612 to 6000 mA");

// What the polling reads in the odd slots, in turn. The even slots are all ChargerStatus(), for the wall flag. With 4
// here, each is read every second
enum class Poll { BATTERY_RSOC, BATTERY_VOLTAGE, BATTERY_CURRENT, PMM_ERROR, COUNT };

TwoWire* _bus = nullptr;  // the IMUs' I2C3, see init(). nullptr before init(), so update() does nothing
// Where the module is: waiting out QUIET_AFTER_BOOT_MS, then reading ChargerSpecInfo() until the PMM answers
// (_pmm_found), then checking each flash setting (_setting_index up to SETTING_COUNT), then polling
bool _pmm_found = false;
PowerStatus _status;
uint32_t _next_slot_ms = 0;  // millis() of the next transaction

// Wall flag debounce
bool _ac_candidate = false;
int _ac_candidate_reads = 0;
uint32_t _charger_status_ms = 0;  // millis() of the last ChargerStatus() read

// When each PowerStatus value was last read, for dropping stale ones
uint32_t _poll_ms[static_cast<int>(Poll::COUNT)] = {};
int _next_poll = 0;
bool _even_slot = true;

// Flash setting progress: each setting is read, written only if it's off, then read back, a slot apart. SETTING_COUNT
// once they're done, or straight away without WRITE_CONFIG
enum class SettingStep { READ, WRITE, VERIFY };
int _setting_index = SETTING_COUNT;
SettingStep _setting_step = SettingStep::READ;
int _setting_attempts = 0;

// Failure tracking, for the prints. Only PMM transactions count: a battery that doesn't answer is just absent or
// asleep, and ChargerStatus() BATTERY_PRESENT already says so
int _pmm_failures = 0;
uint8_t _last_bus_status = 0;  // Wire's code for the last failed transaction
bool _probe_warned = false;


// Wire's endTransmission() codes, as the STM32 core returns them for these transactions: a device that isn't there
// NACKs its address, but the core reports every NACK as 3, and a timeout, a busy bus or lost arbitration as 4
const char* _bus_status_name(uint8_t status) {
    switch (status) {
        case 0: return "OK";
        case 1: return "data too long";
        case 3: return "NACK";
        case 4: return "bus error or timeout";
        default: return "unknown error";
    }
}


// --- SMBus transactions ---------------------------------------------------------------------------------------------

// SMBus Read Word (RRC3570 Guide 9.2.1): the command code, a repeated start, then the word, low byte first. Empty if
// the transaction failed, with Wire's code in _last_bus_status
std::optional<uint16_t> _read_word(uint8_t address, uint8_t command) {
    _bus->beginTransmission(address);
    _bus->write(command);
    const uint8_t status = _bus->endTransmission(false);  // no stop: the read follows with a repeated start
    if (status != 0) {
        _last_bus_status = status;
        return std::nullopt;
    }
    if (_bus->requestFrom(address, static_cast<uint8_t>(2)) != 2) {
        while (_bus->available()) {
            _bus->read();
        }
        _last_bus_status = 4;
        return std::nullopt;
    }
    const uint8_t low = static_cast<uint8_t>(_bus->read());
    const uint8_t high = static_cast<uint8_t>(_bus->read());
    return static_cast<uint16_t>(low | (high << 8));
}


// SMBus Write Word: the command code, then the word, low byte first. False if the transaction failed
bool _write_word(uint8_t address, uint8_t command, uint16_t value) {
    _bus->beginTransmission(address);
    _bus->write(command);
    _bus->write(static_cast<uint8_t>(value & 0xFF));
    _bus->write(static_cast<uint8_t>(value >> 8));
    const uint8_t status = _bus->endTransmission();
    if (status != 0) {
        _last_bus_status = status;
        return false;
    }
    return true;
}


// Count a PMM transaction's outcome, printing once when they start failing and once when they recover
void _note_pmm_transaction(bool ok) {
    if (ok) {
        if (_pmm_failures >= FAILURE_LOG_COUNT) {
            LOG_INFO("PMM35 answering again after %d failed transactions", _pmm_failures);
        }
        _pmm_failures = 0;
        return;
    }
    _pmm_failures++;
    if (_pmm_failures == FAILURE_LOG_COUNT) {
        LOG_ERROR("PMM35 not answering: %d failed transactions in a row, last: %s", _pmm_failures,
                  _bus_status_name(_last_bus_status));
    }
}


// --- Status ---------------------------------------------------------------------------------------------------------

// For the prints
const char* _wall_name(std::optional<bool> wall_connected) {
    return !wall_connected ? "unknown" : *wall_connected ? "connected" : "disconnected";
}


void _set_wall(std::optional<bool> wall_connected, uint32_t now_ms) {
    if (wall_connected == _status.wall_connected) {
        return;
    }
    LOG_INFO("Wall power: %s (was %s)", _wall_name(wall_connected), _wall_name(_status.wall_connected));
    _status.wall_connected = wall_connected;
    _status.wall_since_ms = now_ms;
}


void _on_charger_status(uint16_t charger_status, uint32_t now_ms) {
    _charger_status_ms = now_ms;

    const bool battery_present = charger_status & STATUS_BATTERY_PRESENT;
    if (battery_present != _status.battery_present) {
        LOG_INFO("Battery %s", battery_present ? "present" : "not present");
        _status.battery_present = battery_present;
    }

    // Debounce: the flag follows AC_PRESENT once WALL_DEBOUNCE_READS reads in a row agree
    const bool ac_present = charger_status & STATUS_AC_PRESENT;
    if (ac_present == _ac_candidate) {
        _ac_candidate_reads++;
    } else {
        _ac_candidate = ac_present;
        _ac_candidate_reads = 1;
    }
    if (_ac_candidate_reads >= WALL_DEBOUNCE_READS) {
        _set_wall(_ac_candidate, now_ms);
    }
}


void _on_errors(uint16_t errors) {
    const uint16_t previous = _status.errors.value_or(0);
    const uint16_t changed = errors ^ previous;
    for (int bit = 0; bit < ERROR_BIT_COUNT; bit++) {
        if (changed & (1u << bit)) {
            if (errors & (1u << bit)) {
                LOG_WARNING("PMM error: %s (Error() bit %d)", ERROR_BIT_NAMES[bit], bit);
            } else {
                LOG_INFO("PMM error cleared: %s (Error() bit %d)", ERROR_BIT_NAMES[bit], bit);
            }
        }
    }
    _status.errors = errors;
}


// Drop values that haven't been read for a while, and the ChargerStatus() flags if it hasn't
void _expire_stale(uint32_t now_ms) {
    const bool status_known = _status.battery_present.has_value() || _status.wall_connected.has_value();
    if (status_known && now_ms - _charger_status_ms > WALL_STALE_MS) {
        LOG_WARNING("No ChargerStatus() from the PMM35 for %lu ms", (unsigned long)(now_ms - _charger_status_ms));
        _set_wall(std::nullopt, now_ms);
        _status.battery_present.reset();
        _ac_candidate_reads = 0;
    }
    auto expired = [&](Poll poll) {
        return now_ms - _poll_ms[static_cast<int>(poll)] > VALUE_STALE_MS;
    };
    if (_status.soc_pct && expired(Poll::BATTERY_RSOC)) _status.soc_pct.reset();
    if (_status.battery_v && expired(Poll::BATTERY_VOLTAGE)) _status.battery_v.reset();
    if (_status.battery_ma && expired(Poll::BATTERY_CURRENT)) _status.battery_ma.reset();
    if (_status.errors && expired(Poll::PMM_ERROR)) _status.errors.reset();
}


// --- Probe, flash settings, polling ---------------------------------------------------------------------------------------------------------

void _probe(uint32_t now_ms) {
    const std::optional<uint16_t> spec_info = _read_word(CHARGER_ADDRESS, CMD_CHARGER_SPEC_INFO);
    if (!spec_info) {
        if (!_probe_warned) {
            LOG_WARNING("No reply from the PMM35 (%s), retrying every %lu ms", _bus_status_name(_last_bus_status),
                        (unsigned long)PROBE_RETRY_MS);
            _probe_warned = true;
        }
        _next_slot_ms = now_ms + PROBE_RETRY_MS;
        return;
    }
    if (*spec_info != CHARGER_SPEC_INFO_PMM35) {
        LOG_WARNING("ChargerSpecInfo() is 0x%04X, a PMM35 reads 0x%04X. Carrying on", *spec_info,
                    CHARGER_SPEC_INFO_PMM35);
    }
    LOG_INFO("PMM35 found");
    _pmm_found = true;
}


// Whether a setting's read-back matches its target. The PMM rounds down to its step, never up (Spec 5.1, 5.2)
bool _setting_matches(const Setting& setting, uint16_t read_back) {
    if (setting.target_ma == 0) {
        return read_back == 0;
    }
    return read_back <= setting.target_ma && read_back + setting.step_ma > setting.target_ma;
}


void _next_setting() {
    _setting_index++;
    _setting_step = SettingStep::READ;
    _setting_attempts = 0;
}


// A failed flash setting transaction: try again next slot, up to CONFIG_ATTEMPTS
void _setting_failed(const Setting& setting, const char* action) {
    if (++_setting_attempts >= CONFIG_ATTEMPTS) {
        LOG_ERROR("PMM35 %s: couldn't %s it (%s), leaving it", setting.name, action, _bus_status_name(_last_bus_status));
        _next_setting();
    }
}


// One transaction of the flash settings: READ the setting; WRITE it if it's off; then VERIFY it by reading it back. The PMM
// needs FLASH_WRITE_SETTLE_MS after a write before the next command, and VERIFY is a slot later
void _configure() {
    const Setting& setting = SETTINGS[_setting_index];

    if (_setting_step == SettingStep::WRITE) {
        const bool written = _write_word(setting.address, setting.command, setting.target_ma);
        _note_pmm_transaction(written);
        if (!written) {
            _setting_failed(setting, "write");
            return;
        }
        _setting_step = SettingStep::VERIFY;
        _setting_attempts = 0;
        return;
    }

    const std::optional<uint16_t> read_back = _read_word(setting.address, setting.command);
    _note_pmm_transaction(read_back.has_value());
    if (!read_back) {
        _setting_failed(setting, "read");
        return;
    }
    const bool matches = _setting_matches(setting, *read_back);
    if (_setting_step == SettingStep::VERIFY) {
        if (matches) {
            LOG_INFO("PMM35 %s set to %u mA (asked for %u)", setting.name, *read_back, setting.target_ma);
        } else {
            LOG_ERROR("PMM35 %s reads %u mA after writing %u mA, leaving it", setting.name, *read_back,
                      setting.target_ma);
        }
        _next_setting();
        return;
    }
    if (matches) {
        LOG_DEBUG("PMM35 %s already %u mA", setting.name, *read_back);
        _next_setting();
        return;
    }
    LOG_INFO("PMM35 %s is %u mA, writing %u mA to its flash", setting.name, *read_back, setting.target_ma);
    _setting_step = SettingStep::WRITE;
}


// One transaction of the polling: ChargerStatus() in the even slots, the next Poll in the odd ones
void _poll(uint32_t now_ms) {
    if (_even_slot) {
        _even_slot = false;
        const std::optional<uint16_t> charger_status = _read_word(CHARGER_ADDRESS, CMD_CHARGER_STATUS);
        _note_pmm_transaction(charger_status.has_value());
        if (charger_status) {
            _on_charger_status(*charger_status, now_ms);
        }
        return;
    }
    _even_slot = true;

    const Poll poll = static_cast<Poll>(_next_poll);
    _next_poll = (_next_poll + 1) % static_cast<int>(Poll::COUNT);
    switch (poll) {
        case Poll::BATTERY_RSOC:
            if (const auto value = _read_word(BATTERY_ADDRESS, CMD_BATTERY_RSOC)) {
                _status.soc_pct = static_cast<uint8_t>(*value > 100 ? 100 : *value);
                _poll_ms[static_cast<int>(poll)] = now_ms;
            }
            break;
        case Poll::BATTERY_VOLTAGE:
            if (const auto value = _read_word(BATTERY_ADDRESS, CMD_BATTERY_VOLTAGE)) {
                _status.battery_v = *value * V_PER_MV;
                _poll_ms[static_cast<int>(poll)] = now_ms;
            }
            break;
        case Poll::BATTERY_CURRENT:
            if (const auto value = _read_word(BATTERY_ADDRESS, CMD_BATTERY_CURRENT)) {
                _status.battery_ma = static_cast<int16_t>(*value);
                _poll_ms[static_cast<int>(poll)] = now_ms;
            }
            break;
        case Poll::PMM_ERROR: {
            const auto value = _read_word(EXTENDED_ADDRESS, CMD_ERROR);
            _note_pmm_transaction(value.has_value());
            if (value) {
                _on_errors(*value);
                _poll_ms[static_cast<int>(poll)] = now_ms;
            }
            break;
        }
        case Poll::COUNT:
            break;
    }
}

}  // namespace


void init(TwoWire& bus) {
    // PMM_RST stays high-impedance: the PMM holds its own NRST up, and pulling it low resets the PMM
    pinMode(PMM_RST_PIN, INPUT);

    _bus = &bus;
    // Everything starts over, so a second init() is a clean restart
    _pmm_found = false;
    _status = PowerStatus{};
    _status.wall_since_ms = millis();
    _next_slot_ms = millis();
    _ac_candidate = false;
    _ac_candidate_reads = 0;
    _charger_status_ms = 0;
    for (uint32_t& poll_ms : _poll_ms) {
        poll_ms = 0;
    }
    _next_poll = 0;
    _even_slot = true;
    _setting_index = WRITE_CONFIG ? 0 : SETTING_COUNT;
    _setting_step = SettingStep::READ;
    _setting_attempts = 0;
    _pmm_failures = 0;
    _probe_warned = false;
    LOG_DEBUG("PMM35: first SMBus transaction %lu ms after power-up", (unsigned long)QUIET_AFTER_BOOT_MS);
}


void update() {
    // Nothing to do before init()
    if (_bus == nullptr) {
        return;
    }
    const uint32_t now_ms = millis();
    _expire_stale(now_ms);

    // No SMBus traffic while the PMM authenticates the battery after power-up
    if (!_pmm_found && now_ms < QUIET_AFTER_BOOT_MS) {
        return;
    }
    // Signed, so it still works across millis() wrapping
    if (static_cast<int32_t>(now_ms - _next_slot_ms) < 0) {
        return;
    }
    _next_slot_ms = now_ms + SLOT_MS;

    if (!_pmm_found) {
        _probe(now_ms);
    } else if (_setting_index < SETTING_COUNT) {
        _configure();
    } else {
        _poll(now_ms);
    }
}


bool ready() {
    return _pmm_found && _setting_index >= SETTING_COUNT;
}


PowerStatus get_status() {
    return _status;
}

}  // namespace pmm
