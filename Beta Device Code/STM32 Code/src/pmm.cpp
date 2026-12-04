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
constexpr uint8_t CMD_INPUT_VOLTAGE = 0x3E;        // mV
constexpr uint8_t CMD_INPUT_CURRENT_LIMIT = 0x3F;  // mA, flash

// --- PMM extended registers, at EXTENDED_ADDRESS (Spec 5.2, Table 10) ---
constexpr uint8_t CMD_CUSTOM_CHARGING_CURRENT = 0x60;  // mA, flash
constexpr uint8_t CMD_ERROR = 0x64;

// --- Smart battery registers, at BATTERY_ADDRESS (RRC3570 Guide 9.4, Table 7) ---
constexpr uint8_t CMD_BATTERY_VOLTAGE = 0x09;  // mV
constexpr uint8_t CMD_BATTERY_CURRENT = 0x0A;  // mA, signed: positive charging
constexpr uint8_t CMD_BATTERY_RSOC = 0x0D;     // percent of full charge capacity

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
constexpr uint32_t BUS_CLOCK_HZ = 100000;  // SMBus 1.1 is 10 to 100 kHz (Spec 3.5)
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
constexpr uint32_t WALL_STALE_MS = 2000;   // no ChargerStatus() read this long: the flag goes UNKNOWN
constexpr uint32_t VALUE_STALE_MS = 5000;  // a PowerStatus value not read this long is dropped
constexpr int FAILURE_LOG_COUNT = 10;      // failed PMM transactions in a row before an error is printed
constexpr int CONFIG_ATTEMPTS = 5;         // tries at each setting before giving up on it
// Battery current below this while the wall is connected means the battery is still powering the device (the PMM
// hasn't switched over yet). Well above the battery's measurement noise, well below the device's draw
constexpr int16_t SOURCE_DISCHARGE_MA = -100;
// The PMM counts the wall supply as unplugged below 12 V (Spec 3.6.2). Only used to flag a disagreement in the prints
constexpr float WALL_PRESENT_INPUT_V = 12.0f;
// Bus recovery (own bus only): SDA held low longer than the SMBus timeout (35 ms, Spec 3.5) is a stuck device, not
// traffic. Clocked at 100 kHz
constexpr uint32_t BUS_STUCK_MS = 40;
constexpr uint32_t RECOVERY_HALF_CLOCK_US = 5;

enum class Phase {
    OFF,        // before init()
    BOOT_WAIT,  // waiting out QUIET_AFTER_BOOT_MS
    PROBE,      // reading ChargerSpecInfo() until the PMM answers
    CONFIGURE,  // checking (and, if needed, writing) the flash settings
    RUN,        // polling
};

// A flash setting written in CONFIGURE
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

// What RUN reads in the odd slots, in turn. The even slots are all ChargerStatus(), for the wall flag. With 5 here,
// each is read every 1.25 s
enum class Poll { BATTERY_RSOC, BATTERY_VOLTAGE, BATTERY_CURRENT, PMM_ERROR, INPUT_VOLTAGE, COUNT };

TwoWire* _bus = nullptr;
TwoWire _own_bus(PMM_SDA_PIN, PMM_SCL_PIN);  // used only when init() isn't given a shared bus

Phase _phase = Phase::OFF;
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

// CONFIGURE progress: each setting is read, written only if it's off, then read back, a slot apart
enum class SettingStep { READ, WRITE, VERIFY };
int _setting_index = 0;
SettingStep _setting_step = SettingStep::READ;
int _setting_attempts = 0;

// Failure tracking, for the prints. Only PMM transactions count: a battery that doesn't answer is just absent or
// asleep, and ChargerStatus() BATTERY_PRESENT already says so
int _pmm_failures = 0;
uint8_t _last_bus_status = 0;  // Wire's code for the last failed transaction
bool _probe_warned = false;
int _input_disagreements = 0;  // InputVoltage() reads in a row that disagree with AC_PRESENT


const char* _bus_status_name(uint8_t status) {
    switch (status) {
        case 0: return "OK";
        case 1: return "data too long";
        case 2: return "NACK on address";
        case 3: return "NACK on data";
        case 4: return "bus error";
        case 5: return "timeout";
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


// Free the bus if a device is stuck holding SDA low, e.g. the battery mid-reply when the MCU reset: clock SCL until it
// lets go (up to 9 clocks), then send a stop. Only on the PMM's own bus, before it's started
void _recover_bus() {
    pinMode(PMM_SDA_PIN, INPUT_PULLUP);
    pinMode(PMM_SCL_PIN, INPUT_PULLUP);
    // The PMM and the battery talk on this bus by themselves, so SDA low for a moment is just traffic
    const uint32_t start_ms = millis();
    while (digitalRead(PMM_SDA_PIN) == LOW && millis() - start_ms <= BUS_STUCK_MS) {
    }
    if (digitalRead(PMM_SDA_PIN) == HIGH) {
        return;
    }

    LOG_WARNING("PMM bus: SDA held low for over %lu ms, clocking it free", (unsigned long)BUS_STUCK_MS);
    digitalWrite(PMM_SCL_PIN, HIGH);
    pinMode(PMM_SCL_PIN, OUTPUT_OPEN_DRAIN);
    for (int clock = 0; clock < 9 && digitalRead(PMM_SDA_PIN) == LOW; clock++) {
        digitalWrite(PMM_SCL_PIN, LOW);
        delayMicroseconds(RECOVERY_HALF_CLOCK_US);
        digitalWrite(PMM_SCL_PIN, HIGH);
        delayMicroseconds(RECOVERY_HALF_CLOCK_US);
    }
    // Stop: SDA rises while SCL is high
    digitalWrite(PMM_SCL_PIN, LOW);
    digitalWrite(PMM_SDA_PIN, LOW);
    pinMode(PMM_SDA_PIN, OUTPUT_OPEN_DRAIN);
    delayMicroseconds(RECOVERY_HALF_CLOCK_US);
    digitalWrite(PMM_SCL_PIN, HIGH);
    delayMicroseconds(RECOVERY_HALF_CLOCK_US);
    digitalWrite(PMM_SDA_PIN, HIGH);
    delayMicroseconds(RECOVERY_HALF_CLOCK_US);
    pinMode(PMM_SDA_PIN, INPUT);
    pinMode(PMM_SCL_PIN, INPUT);

    if (digitalRead(PMM_SDA_PIN) == LOW) {
        LOG_ERROR("PMM bus: SDA still held low after recovery");
    }
}


// --- Status ---------------------------------------------------------------------------------------------------------

void _set_wall(WallState wall, uint32_t now_ms) {
    if (wall == _status.wall) {
        return;
    }
    LOG_INFO("Wall power: %s (was %s)", wall_state_name(wall), wall_state_name(_status.wall));
    _status.wall = wall;
    _status.wall_since_ms = now_ms;
}


// PowerSource from the wall flag and the battery current. See SOURCE_DISCHARGE_MA
void _update_source() {
    PowerSource source = PowerSource::UNKNOWN;
    switch (_status.wall) {
        case WallState::UNKNOWN:
            source = PowerSource::UNKNOWN;
            break;
        case WallState::DISCONNECTED:
            source = PowerSource::BATTERY;
            break;
        case WallState::CONNECTED:
            source = _status.battery_ma && *_status.battery_ma < SOURCE_DISCHARGE_MA ? PowerSource::BATTERY
                                                                                     : PowerSource::WALL;
            break;
    }
    if (source != _status.source) {
        LOG_DEBUG("Power source: %s", power_source_name(source));
        _status.source = source;
    }
}


void _on_charger_status(uint16_t charger_status, uint32_t now_ms) {
    _status.charger_status = charger_status;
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
        _set_wall(_ac_candidate ? WallState::CONNECTED : WallState::DISCONNECTED, now_ms);
    }
    _update_source();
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


void _on_input_voltage(float input_v) {
    _status.input_v = input_v;
    // The PMM's own threshold, as a cross-check on the latest AC_PRESENT (raw, not the debounced flag, which lags).
    // Printed, never acted on. Two reads in a row, so a plug or unplug between the two reads doesn't count
    if (!_status.charger_status) {
        return;
    }
    const bool ac_present = *_status.charger_status & STATUS_AC_PRESENT;
    const bool input_present = input_v >= WALL_PRESENT_INPUT_V;
    if (ac_present == input_present) {
        _input_disagreements = 0;
        return;
    }
    if (++_input_disagreements == 2) {
        LOG_WARNING("PMM input at %.1f V, but its ChargerStatus() says the wall supply is %s", input_v,
                    ac_present ? "present" : "absent");
    }
}


// Drop values that haven't been read for a while, and the wall flag if ChargerStatus() hasn't
void _expire_stale(uint32_t now_ms) {
    const bool status_known = _status.charger_status.has_value() || _status.wall != WallState::UNKNOWN;
    if (status_known && now_ms - _charger_status_ms > WALL_STALE_MS) {
        LOG_WARNING("No ChargerStatus() from the PMM35 for %lu ms", (unsigned long)(now_ms - _charger_status_ms));
        _set_wall(WallState::UNKNOWN, now_ms);
        _status.charger_status.reset();
        _status.battery_present = false;
        _ac_candidate_reads = 0;
        _update_source();
    }
    auto expired = [&](Poll poll) {
        return now_ms - _poll_ms[static_cast<int>(poll)] > VALUE_STALE_MS;
    };
    if (_status.soc_pct && expired(Poll::BATTERY_RSOC)) _status.soc_pct.reset();
    if (_status.battery_v && expired(Poll::BATTERY_VOLTAGE)) _status.battery_v.reset();
    if (_status.battery_ma && expired(Poll::BATTERY_CURRENT)) {
        _status.battery_ma.reset();
        _update_source();
    }
    if (_status.errors && expired(Poll::PMM_ERROR)) _status.errors.reset();
    if (_status.input_v && expired(Poll::INPUT_VOLTAGE)) _status.input_v.reset();
}


// --- Phases ---------------------------------------------------------------------------------------------------------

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
    _phase = WRITE_CONFIG ? Phase::CONFIGURE : Phase::RUN;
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
    if (_setting_index >= SETTING_COUNT) {
        _phase = Phase::RUN;
    }
}


// A failed CONFIGURE transaction: try again next slot, up to CONFIG_ATTEMPTS
void _setting_failed(const Setting& setting, const char* action) {
    if (++_setting_attempts >= CONFIG_ATTEMPTS) {
        LOG_ERROR("PMM35 %s: couldn't %s it (%s), leaving it", setting.name, action, _bus_status_name(_last_bus_status));
        _next_setting();
    }
}


// One transaction of CONFIGURE: READ the setting; WRITE it if it's off; then VERIFY it by reading it back. The PMM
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


// One transaction of RUN: ChargerStatus() in the even slots, the next Poll in the odd ones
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
                _status.battery_v = *value / 1000.0f;
                _poll_ms[static_cast<int>(poll)] = now_ms;
            }
            break;
        case Poll::BATTERY_CURRENT:
            if (const auto value = _read_word(BATTERY_ADDRESS, CMD_BATTERY_CURRENT)) {
                _status.battery_ma = static_cast<int16_t>(*value);
                _poll_ms[static_cast<int>(poll)] = now_ms;
                _update_source();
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
        case Poll::INPUT_VOLTAGE: {
            const auto value = _read_word(CHARGER_ADDRESS, CMD_INPUT_VOLTAGE);
            _note_pmm_transaction(value.has_value());
            if (value) {
                _on_input_voltage(*value / 1000.0f);
                _poll_ms[static_cast<int>(poll)] = now_ms;
            }
            break;
        }
        case Poll::COUNT:
            break;
    }
}

}  // namespace


void init(TwoWire* shared_bus) {
    // PMM_RST stays high-impedance: the PMM holds its own NRST up, and pulling it low resets the PMM
    pinMode(PMM_RST_PIN, INPUT);

    if (shared_bus != nullptr) {
        _bus = shared_bus;
    } else {
        _recover_bus();
        _bus = &_own_bus;
        _bus->begin();
        _bus->setClock(BUS_CLOCK_HZ);
    }
    // Everything starts over, so a second init() is a clean restart
    _status = PowerStatus{};
    _status.wall_since_ms = millis();
    _ac_candidate = false;
    _ac_candidate_reads = 0;
    _charger_status_ms = 0;
    for (uint32_t& poll_ms : _poll_ms) {
        poll_ms = 0;
    }
    _next_poll = 0;
    _even_slot = true;
    _setting_index = 0;
    _setting_step = SettingStep::READ;
    _setting_attempts = 0;
    _pmm_failures = 0;
    _probe_warned = false;
    _input_disagreements = 0;
    _phase = Phase::BOOT_WAIT;
    LOG_DEBUG("PMM35: %s bus, first SMBus transaction %lu ms after power-up", shared_bus ? "shared" : "own",
              (unsigned long)QUIET_AFTER_BOOT_MS);
}


void update() {
    if (_phase == Phase::OFF) {
        return;
    }
    const uint32_t now_ms = millis();
    _expire_stale(now_ms);

    if (_phase == Phase::BOOT_WAIT) {
        if (now_ms < QUIET_AFTER_BOOT_MS) {
            return;
        }
        _phase = Phase::PROBE;
        _next_slot_ms = now_ms;  // probe now
    }
    // Signed, so it still works across millis() wrapping
    if (static_cast<int32_t>(now_ms - _next_slot_ms) < 0) {
        return;
    }
    _next_slot_ms = now_ms + SLOT_MS;

    switch (_phase) {
        case Phase::PROBE:
            _probe(now_ms);
            break;
        case Phase::CONFIGURE:
            _configure();
            break;
        case Phase::RUN:
            _poll(now_ms);
            break;
        case Phase::OFF:
        case Phase::BOOT_WAIT:
            break;
    }
}


bool ready() {
    return _phase == Phase::RUN;
}


WallState wall_state() {
    return _status.wall;
}


const PowerStatus& get_status() {
    return _status;
}


const char* wall_state_name(WallState state) {
    switch (state) {
        case WallState::UNKNOWN: return "UNKNOWN";
        case WallState::CONNECTED: return "CONNECTED";
        case WallState::DISCONNECTED: return "DISCONNECTED";
    }
    return "UNKNOWN_WALL_STATE";
}


const char* power_source_name(PowerSource source) {
    switch (source) {
        case PowerSource::UNKNOWN: return "UNKNOWN";
        case PowerSource::WALL: return "WALL";
        case PowerSource::BATTERY: return "BATTERY";
    }
    return "UNKNOWN_POWER_SOURCE";
}

}  // namespace pmm
