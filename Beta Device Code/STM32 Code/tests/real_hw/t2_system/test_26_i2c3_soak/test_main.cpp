// test_26_i2c3_soak
// Tier 2: the IMUs read over I2C3 for minutes with the PMM35 and its battery on the bus, counting every bad read.
// test_25_full_startup once saw a game rotation vector from U6 come back as NaN: the LSM6DSV16X library doesn't check
// Wire's results (IO_Read() always returns OK), so a failed transaction hands back whatever was in its buffer. This
// reads the IMUs as sensing.cpp does (each tick: the accelerometer, then the FIFO's sample count, then each sample's
// tag and its data, as separate transactions), but with Wire's own calls, checking each one, so it can tell apart:
// - failed transactions: Wire reports them. Each is sorted by the I2C peripheral's error bits (from Wire's HAL
//   handle): lost arbitration (another master won the bus: the PMM35 and the battery are bus masters too, pmm.h), a
//   bus error (a START or STOP where none belongs: a glitch on SCL or SDA), a NACK, or a timeout (Wire waited its
//   I2C_TIMEOUT_TICK). Each one printed also gives the BUSY flag and the two lines' levels just after it
// - bad data: the transaction succeeded but what came back can't be real. A game rotation vector whose half floats
//   are NaN or infinite, or longer than a unit quaternion's (i, j, k); a FIFO tag other than the game rotation vector,
//   the only thing batched; an accelerometer reading far from 1 g with the board still
// - FIFO overruns: the reads fell behind
// - a stuck bus: a failure that took Wire's timeout (no SMBus device may hold the bus past 35 ms, PMM35 Spec 3.5), or
//   STUCK_FAILURES_IN_A_ROW in a row. The lines are traced for SNAPSHOT_MS (who holds what low), then it tries to free
//   the bus, probing U5, U6 and the PMM after each step: first waiting out the SMBus release timeout, then restarting
//   Wire (TwoWire::end() then sensing::init_i2c3_bus(): a fresh I2C peripheral, and begin() clocks SCL 20 times first
//   if SDA is held low). Which step worked is counted. If neither does, the phase ends there
// Set-up first checks that each IMU answers its WHO_AM_I: the library's set-up calls report OK whatever Wire returns,
// so a silent IMU would otherwise only show as a NACK on every tick. An IMU marked skipped in _imus is left out of
// everything: both while platformio.ini sets SKIP_IMUS (sensing.h), as the firmware leaves them out. Then the polled
// phase soaks the PMM's SMBus alone (its errors still fail it), and the unpolled phase, with nothing to read, is ignored.
// Twice, PHASE_MS each: with pmm::update() polling the PMM as the main loop does, then without it (the PMM35 and the
// battery still talk to each other). Each failure's time and kind is printed, up to MAX_PRINTS_PER_KIND of each kind
// (so a flood of one kind can't hide the others), with the time since this side's last PMM transaction while polling.
// Bad data that Wire reported as fine fails the test: a fix in sensing.cpp couldn't catch it from Wire's results
// alone. So does a stuck bus neither step freed. Failed transactions and freed stuck buses are recorded, not judged.
//
// Needs: the PMM35 on the PMM port with its battery and its wall supply plugged in (a charging PMM polls the battery).
// The board lying still on the bench. Nothing else: the moteus and the screens aren't used.
#include <Arduino.h>
#include <LSM6DSV16XSensor.h>
#include <Wire.h>
#include <math.h>
#include <optional>
#include <unity.h>

#include "bench.h"
#include "pmm.h"
#include "sensing.h"

namespace {

// As sensing.cpp
constexpr float IMU_ODR_HZ = 120.0f;  // accelerometer and gyro
constexpr float SFLP_ODR_HZ = 30.0f;  // the game rotation vector, batched into the FIFO
constexpr int32_t IMU_ACCEL_FULL_SCALE_G = 4;
constexpr int32_t IMU_GYRO_FULL_SCALE_DPS = 2000;
constexpr uint8_t SFLP_GAME_ROTATION_TAG = 0x13;
constexpr uint32_t LOOP_TICK_MS = 50;  // main.cpp's tick, where read_sensors() runs

constexpr uint32_t PHASE_MS = 90000;
constexpr int MIN_TICKS = static_cast<int>(PHASE_MS / LOOP_TICK_MS * 95 / 100);
constexpr int MAX_PRINTS_PER_KIND = 5;  // per phase
// A progress line this often, well inside run_bench.py's 30 s silence timeout: a clean bus prints nothing else
constexpr uint32_t PROGRESS_MS = 10000;

// LSM6DSV16X registers (datasheet section 9)
constexpr uint8_t REG_FIFO_STATUS1 = 0x1B;  // DIFF_FIFO[7:0], then FIFO_STATUS2: DIFF_FIFO[8] in bit 0
constexpr uint8_t REG_OUTX_L_A = 0x28;      // accelerometer x, y, z, 16 bits each, low byte first
constexpr uint8_t REG_FIFO_DATA_OUT_TAG = 0x78;  // TAG_SENSOR in bits 7:3
constexpr uint8_t REG_FIFO_DATA_OUT_X_L = 0x79;  // the sample's 6 bytes
constexpr uint8_t FIFO_OVR_IA = 0x40;            // FIFO_STATUS2 bit 6: the FIFO overran
constexpr float ACCEL_G_PER_LSB = 0.122e-3f;     // at +-4 g
constexpr float REST_MIN_G = 0.5f;               // an accelerometer reading at rest outside these is bad data
constexpr float REST_MAX_G = 1.5f;
// Most a game rotation vector's (i, j, k) may square-sum to: 1 for a unit quaternion, plus half float rounding
constexpr float VECTOR_MAX_SQUARE_SUM = 1.01f;
constexpr uint32_t PMM_TRANSACTION_US = 200;  // pmm::update() taking longer than this made a transaction (~0.5 ms)
constexpr uint8_t REG_WHO_AM_I = 0x0F;
constexpr uint8_t IMU_WHO_AM_I = 0x70;

// The PMM35's charger, for probing the bus (pmm.cpp)
constexpr uint8_t PMM_CHARGER_ADDRESS = 0x09;
constexpr uint8_t CMD_CHARGER_SPEC_INFO = 0x11;
constexpr uint16_t CHARGER_SPEC_INFO_PMM35 = 0x0003;

// A stuck bus, see the top
// A failure this slow waited out Wire's timeout (platformio.ini's [i2c3], I2C_TIMEOUT_TICK). Others take about 1 ms
constexpr uint32_t STUCK_FAILURE_MS = I2C_TIMEOUT_TICK / 2;
constexpr int STUCK_FAILURES_IN_A_ROW = 3;
constexpr uint32_t SMBUS_RELEASE_MS = 40;      // SMBus devices must let go within 35 ms (PMM35 Spec 3.5, ttimeout)
constexpr uint32_t SNAPSHOT_MS = 20;           // two clocks' worth at the PMM's slowest 10 kHz, and then some
constexpr int MAX_STUCK_PRINTS = 3;            // stuck buses traced in full per phase
constexpr uint32_t SCL_BIT = 8;                // PC8, in GPIOC's registers
constexpr uint32_t SDA_BIT = 9;                // PC9

// Wire's results: endTransmission()'s codes (pmm.cpp's _bus_status_name()), plus one for a short requestFrom()
constexpr uint8_t WIRE_OK = 0;
constexpr uint8_t WIRE_NACK = 3;
constexpr uint8_t WIRE_SHORT_READ = 0xFF;

// What a printed failure or bad read is, each kind printed up to MAX_PRINTS_PER_KIND times a phase
enum PrintKind { PRINT_NACK, PRINT_ARLO, PRINT_BERR, PRINT_TIMEOUT, PRINT_OTHER, PRINT_BAD_DATA, PRINT_KINDS };

struct Imu {
    const char* name;
    uint8_t address;
    LSM6DSV16XSensor* sensor;
    bool skipped;  // left out of the test: not set up, read or probed
};

// One phase's counts
struct Counts {
    int ticks = 0;
    int transactions = 0;
    int failed_nack = 0;     // NACK (the HAL's AF bit, or Wire's 3)
    int failed_arlo = 0;     // lost arbitration to another master
    int failed_berr = 0;     // a misplaced START or STOP
    int failed_timeout = 0;  // took STUCK_FAILURE_MS or more
    int failed_other = 0;    // none of those bits set (e.g. the peripheral wouldn't start: BUSY)
    int failures_in_a_row = 0;
    bool stuck = false;      // set by a failure that counts as a stuck bus, cleared once it's handled
    int stuck_events = 0;
    int freed_by_waiting = 0;
    int freed_by_restart = 0;
    int not_freed = 0;
    int bad_vectors = 0;
    int bad_tags = 0;
    int bad_accel = 0;
    int fifo_overruns = 0;
    int rotation_vectors = 0;  // good ones
    int pmm_errors = 0;        // ticks pmm::get_last_error() reported one, while polling
    int printed[PRINT_KINDS] = {};  // lines printed of each kind
};

LSM6DSV16XSensor _u5(&sensing::get_i2c3_bus(), LSM6DSV16X_I2C_ADD_H);
LSM6DSV16XSensor _u6(&sensing::get_i2c3_bus(), LSM6DSV16X_I2C_ADD_L);
// Both skipped as the firmware skips them, while platformio.ini sets SKIP_IMUS (sensing.h)
Imu _imus[] = {{"U5", 0x6B, &_u5, SKIP_IMUS != 0}, {"U6", 0x6A, &_u6, SKIP_IMUS != 0}};
constexpr int IMU_COUNT = sizeof(_imus) / sizeof(_imus[0]);
constexpr bool IMUS_READ = SKIP_IMUS == 0;  // whether the phases read the IMUs
bool _set_up = false;
uint32_t _phase_start_ms = 0;
uint32_t _last_pmm_transaction_ms = 0;
bool _polling = false;

// Print one bad read, up to MAX_PRINTS_PER_KIND a phase
void _incident(Counts& counts, const Imu& imu, const char* what, uint32_t detail) {
    if (counts.printed[PRINT_BAD_DATA] >= MAX_PRINTS_PER_KIND) {
        return;
    }
    counts.printed[PRINT_BAD_DATA]++;
    const uint32_t now_ms = millis();
    if (_polling) {
        bench::info("%lu ms: %s %s (0x%lX), %lu ms after the last PMM transaction",
                    (unsigned long)(now_ms - _phase_start_ms), imu.name, what, (unsigned long)detail,
                    (unsigned long)(now_ms - _last_pmm_transaction_ms));
    } else {
        bench::info("%lu ms: %s %s (0x%lX)", (unsigned long)(now_ms - _phase_start_ms), imu.name, what,
                    (unsigned long)detail);
    }
}

// Count and print a failed transaction, sorted by the HAL's error bits for it (still in Wire's handle until the next
// transaction starts), and flag a stuck bus
void _note_failure(Counts& counts, const Imu& imu, uint8_t status, uint32_t took_ms) {
    const uint32_t hal_errors = sensing::get_i2c3_bus().getHandle()->ErrorCode;
    const uint32_t isr = I2C3->ISR;
    const uint32_t lines = GPIOC->IDR;
    PrintKind kind = PRINT_OTHER;
    if (took_ms >= STUCK_FAILURE_MS) {
        counts.failed_timeout++;
        kind = PRINT_TIMEOUT;
    } else if ((hal_errors & HAL_I2C_ERROR_ARLO) != 0) {
        counts.failed_arlo++;
        kind = PRINT_ARLO;
    } else if ((hal_errors & HAL_I2C_ERROR_BERR) != 0) {
        counts.failed_berr++;
        kind = PRINT_BERR;
    } else if ((hal_errors & HAL_I2C_ERROR_AF) != 0 || status == WIRE_NACK) {
        counts.failed_nack++;
        kind = PRINT_NACK;
    } else {
        counts.failed_other++;
    }
    counts.failures_in_a_row++;
    if (took_ms >= STUCK_FAILURE_MS || counts.failures_in_a_row >= STUCK_FAILURES_IN_A_ROW) {
        counts.stuck = true;
    }
    if (counts.printed[kind] >= MAX_PRINTS_PER_KIND) {
        return;
    }
    counts.printed[kind]++;
    char pmm[48] = "PMM not polled";
    if (_polling) {
        snprintf(pmm, sizeof(pmm), "%lu ms after the last PMM transaction",
                 (unsigned long)(millis() - _last_pmm_transaction_ms));
    }
    bench::info("%lu ms: %s failed in %lu ms: Wire %u, HAL errors 0x%lX (1 BERR, 2 ARLO, 4 NACK, 0x20 timeout), "
                "BUSY %d, then SCL %lu SDA %lu, %s",
                (unsigned long)(millis() - _phase_start_ms), imu.name, (unsigned long)took_ms, status,
                (unsigned long)hal_errors, (isr & I2C_ISR_BUSY) != 0 ? 1 : 0, (unsigned long)((lines >> SCL_BIT) & 1),
                (unsigned long)((lines >> SDA_BIT) & 1), pmm);
}

// Read count bytes of an IMU's registers from reg on, as the library does (the register, a repeated start, the
// bytes), checking each of Wire's results. Counts the transaction, and its failure if it failed. Returns WIRE_OK,
// endTransmission()'s code, or WIRE_SHORT_READ
uint8_t _read(Counts& counts, const Imu& imu, uint8_t reg, uint8_t* data, uint8_t count) {
    TwoWire& bus = sensing::get_i2c3_bus();
    counts.transactions++;
    const uint32_t start_ms = millis();
    bus.beginTransmission(imu.address);
    bus.write(reg);
    uint8_t status = bus.endTransmission(false);
    if (status == WIRE_OK && bus.requestFrom(imu.address, count) != count) {
        status = WIRE_SHORT_READ;
    }
    if (status != WIRE_OK) {
        while (bus.available()) {
            bus.read();
        }
        _note_failure(counts, imu, status, millis() - start_ms);
        return status;
    }
    counts.failures_in_a_row = 0;
    for (uint8_t i = 0; i < count; i++) {
        data[i] = static_cast<uint8_t>(bus.read());
    }
    return WIRE_OK;
}

// A half float's value. The caller has checked it isn't NaN or infinite
float _half_value(uint16_t half) {
    const int exponent = (half >> 10) & 0x1F;
    const float mantissa = static_cast<float>(half & 0x3FF);
    const float magnitude = exponent == 0 ? ldexpf(mantissa, -24) : ldexpf(mantissa + 1024.0f, exponent - 25);
    return (half & 0x8000) != 0 ? -magnitude : magnitude;
}

// Whether a game rotation vector sample (i, j, k as half floats) can be real: finite, and no longer than a unit
// quaternion's. Returns a nonzero code for the incident if not: the first half float that's NaN or infinite, or
// 0xFFFF for too long
uint32_t _vector_fault(const uint8_t (&sample)[6]) {
    float square_sum = 0.0f;
    for (int axis = 0; axis < 3; axis++) {
        const uint16_t half = static_cast<uint16_t>(sample[2 * axis] | (sample[2 * axis + 1] << 8));
        if (((half >> 10) & 0x1F) == 0x1F) {
            return half;
        }
        const float value = _half_value(half);
        square_sum += value * value;
    }
    return square_sum <= VECTOR_MAX_SQUARE_SUM ? 0 : 0xFFFF;
}

// The accelerometer, as sensing.cpp reads it first each tick. False if the read failed
bool _check_accel(Counts& counts, const Imu& imu) {
    uint8_t raw[6];
    if (_read(counts, imu, REG_OUTX_L_A, raw, sizeof(raw)) != WIRE_OK) {
        return false;
    }
    float square_sum = 0.0f;
    for (int axis = 0; axis < 3; axis++) {
        const float g = static_cast<int16_t>(raw[2 * axis] | (raw[2 * axis + 1] << 8)) * ACCEL_G_PER_LSB;
        square_sum += g * g;
    }
    const float magnitude_g = sqrtf(square_sum);
    if (!(magnitude_g >= REST_MIN_G && magnitude_g <= REST_MAX_G)) {
        counts.bad_accel++;
        _incident(counts, imu, "accelerometer reading not 1 g, mg", static_cast<uint32_t>(magnitude_g * 1000.0f));
    }
    return true;
}

// One FIFO sample: its tag, then its data, as two transactions like the library's. False if a read failed
bool _check_sample(Counts& counts, const Imu& imu) {
    uint8_t tag = 0;
    if (_read(counts, imu, REG_FIFO_DATA_OUT_TAG, &tag, 1) != WIRE_OK) {
        return false;
    }
    uint8_t sample[6];
    if (_read(counts, imu, REG_FIFO_DATA_OUT_X_L, sample, sizeof(sample)) != WIRE_OK) {
        return false;
    }
    if ((tag >> 3) != SFLP_GAME_ROTATION_TAG) {
        counts.bad_tags++;
        _incident(counts, imu, "FIFO tag not a game rotation vector, tag", tag >> 3);
        return true;
    }
    const uint32_t fault = _vector_fault(sample);
    if (fault != 0) {
        counts.bad_vectors++;
        _incident(counts, imu, "game rotation vector NaN, infinite or too long, half float", fault);
        return true;
    }
    counts.rotation_vectors++;
    return true;
}

// One tick's read of an IMU, as sensing.cpp's _read_imu(). Stops at a failed transaction, as it does
void _read_imu(Counts& counts, const Imu& imu) {
    if (!_check_accel(counts, imu)) {
        return;
    }
    uint8_t status[2];
    if (_read(counts, imu, REG_FIFO_STATUS1, status, sizeof(status)) != WIRE_OK) {
        return;
    }
    if ((status[1] & FIFO_OVR_IA) != 0) {
        counts.fifo_overruns++;
        _incident(counts, imu, "FIFO overran, FIFO_STATUS2", status[1]);
    }
    const uint16_t samples = static_cast<uint16_t>(status[0] | ((status[1] & 0x01) << 8));
    for (uint16_t i = 0; i < samples; i++) {
        if (!_check_sample(counts, imu)) {
            return;
        }
    }
}

// Trace SCL and SDA for SNAPSHOT_MS: the share of the time each is low, and its edges. GPIOC's IDR reads the pins in
// their I2C function too. Held low with no edges is a device holding that line; both high with BUSY set is the
// I2C peripheral itself stuck
void _snapshot(const char* when) {
    const uint32_t scl = 1UL << SCL_BIT;
    const uint32_t sda = 1UL << SDA_BIT;
    uint32_t samples = 0;
    uint32_t scl_low = 0;
    uint32_t sda_low = 0;
    uint32_t scl_edges = 0;
    uint32_t sda_edges = 0;
    uint32_t last = GPIOC->IDR;
    const uint32_t start_ms = millis();
    while (millis() - start_ms < SNAPSHOT_MS) {
        const uint32_t lines = GPIOC->IDR;
        samples++;
        scl_low += (lines & scl) == 0 ? 1 : 0;
        sda_low += (lines & sda) == 0 ? 1 : 0;
        scl_edges += ((lines ^ last) & scl) != 0 ? 1 : 0;
        sda_edges += ((lines ^ last) & sda) != 0 ? 1 : 0;
        last = lines;
    }
    if (samples == 0) {
        bench::info("%s: no samples", when);
        return;
    }
    const I2C_HandleTypeDef* handle = sensing::get_i2c3_bus().getHandle();
    bench::info("%s: over %lu ms SCL low %lu%% (%lu edges), SDA low %lu%% (%lu edges); ISR 0x%08lX (BUSY %d), "
                "HAL state 0x%02X, errors 0x%lX",
                when, (unsigned long)SNAPSHOT_MS, (unsigned long)(scl_low * 100 / samples), (unsigned long)scl_edges,
                (unsigned long)(sda_low * 100 / samples), (unsigned long)sda_edges, (unsigned long)I2C3->ISR,
                (I2C3->ISR & I2C_ISR_BUSY) != 0 ? 1 : 0, static_cast<unsigned>(handle->State),
                (unsigned long)handle->ErrorCode);
}

// Read a 16-bit register (a byte for the IMUs' WHO_AM_I), not counted in the phase's transactions. Empty if it failed
std::optional<uint16_t> _probe_read(uint8_t address, uint8_t reg, uint8_t count) {
    TwoWire& bus = sensing::get_i2c3_bus();
    bus.beginTransmission(address);
    bus.write(reg);
    if (bus.endTransmission(false) != WIRE_OK || bus.requestFrom(address, count) != count) {
        while (bus.available()) {
            bus.read();
        }
        return std::nullopt;
    }
    uint16_t value = static_cast<uint8_t>(bus.read());
    if (count == 2) {
        value |= static_cast<uint16_t>(static_cast<uint8_t>(bus.read()) << 8);
    }
    return value;
}

// Whether the IMUs not skipped and the PMM all answer with their IDs. Prints which did, if print
bool _probe(const char* when, bool print) {
    bool imus_ok = true;
    char imus[64] = "";
    for (int index = 0; index < IMU_COUNT; index++) {
        const char* state = "skipped";
        if (!_imus[index].skipped) {
            const std::optional<uint16_t> who_am_i = _probe_read(_imus[index].address, REG_WHO_AM_I, 1);
            const bool ok = who_am_i.has_value() && *who_am_i == IMU_WHO_AM_I;
            imus_ok = imus_ok && ok;
            state = ok ? "answers" : "silent";
        }
        const size_t used = strlen(imus);
        snprintf(imus + used, sizeof(imus) - used, "%s %s, ", _imus[index].name, state);
    }
    const std::optional<uint16_t> charger = _probe_read(PMM_CHARGER_ADDRESS, CMD_CHARGER_SPEC_INFO, 2);
    const bool pmm_ok = charger.has_value() && *charger == CHARGER_SPEC_INFO_PMM35;
    if (print) {
        bench::info("%s: %sPMM %s", when, imus, pmm_ok ? "answers" : "silent");
    }
    return imus_ok && pmm_ok;
}

// Handle a stuck bus, see the top: trace it, then wait out the SMBus timeout, then restart Wire, probing after each.
// Prints in full for the first MAX_STUCK_PRINTS. Returns whether the bus is free again
bool _free_stuck_bus(Counts& counts) {
    counts.stuck = false;
    counts.failures_in_a_row = 0;
    counts.stuck_events++;
    const bool print = counts.stuck_events <= MAX_STUCK_PRINTS;
    bench::info("%lu ms: I2C3 stuck (#%d)", (unsigned long)(millis() - _phase_start_ms), counts.stuck_events);
    if (print) {
        _snapshot("stuck");
    }
    delay(SMBUS_RELEASE_MS);
    if (_probe("after waiting out the SMBus timeout", print)) {
        counts.freed_by_waiting++;
        return true;
    }
    if (print) {
        _snapshot("after the wait");
    }
    TwoWire& bus = sensing::get_i2c3_bus();
    bus.end();
    if (sensing::init_i2c3_bus() == ErrorCode::NORMAL_OPERATION && _probe("after restarting Wire", true)) {
        counts.freed_by_restart++;
        return true;
    }
    _snapshot("after restarting Wire");
    counts.not_freed++;
    return false;
}

// pmm::update(), as the main loop calls it, noting when it made a transaction
void _service_pmm() {
    const uint32_t start = bench::cycles();
    pmm::update();
    if (bench::cycles_to_us(bench::cycles() - start) > PMM_TRANSACTION_US) {
        _last_pmm_transaction_ms = millis();
    }
}

// The counts so far, every PROGRESS_MS
void _progress(const char* phase, const Counts& counts, uint32_t& next_progress_ms) {
    const uint32_t elapsed_ms = millis() - _phase_start_ms;
    if (elapsed_ms < next_progress_ms) {
        return;
    }
    next_progress_ms += PROGRESS_MS;
    const int failed =
        counts.failed_nack + counts.failed_arlo + counts.failed_berr + counts.failed_timeout + counts.failed_other;
    bench::info("%s %lu s: %d ticks, %d of %d transactions failed, %d stuck, %d bad data, %d game rotation vectors",
                phase, (unsigned long)(elapsed_ms / 1000), counts.ticks, failed, counts.transactions,
                counts.stuck_events, counts.bad_vectors + counts.bad_tags + counts.bad_accel, counts.rotation_vectors);
}

// PHASE_MS of LOOP_TICK_MS ticks, reading both IMUs each tick, with or without the PMM polled the rest of the time
void _run_phase(const char* phase, Counts& counts, bool polling) {
    _polling = polling;
    _phase_start_ms = millis();
    uint32_t next_progress_ms = PROGRESS_MS;
    _last_pmm_transaction_ms = _phase_start_ms;
    (void)pmm::get_last_error();  // start clear
    while (millis() - _phase_start_ms < PHASE_MS) {
        const uint32_t tick_start_ms = millis();
        for (int index = 0; index < IMU_COUNT; index++) {
            if (!_imus[index].skipped) {
                _read_imu(counts, _imus[index]);
            }
        }
        if (counts.stuck && !_free_stuck_bus(counts)) {
            bench::info("I2C3 still stuck: %s phase ended early", phase);
            return;
        }
        if (polling && pmm::get_last_error() != ErrorCode::NORMAL_OPERATION) {
            counts.pmm_errors++;
        }
        counts.ticks++;
        _progress(phase, counts, next_progress_ms);
        while (millis() - tick_start_ms < LOOP_TICK_MS) {
            if (polling) {
                _service_pmm();
            }
        }
    }
}

void _report(const char* phase, const Counts& counts) {
    char name[48];
    const struct {
        const char* what;
        int value;
    } rows[] = {
        {"ticks", counts.ticks},
        {"transactions", counts.transactions},
        {"failed_nack", counts.failed_nack},
        {"failed_arlo", counts.failed_arlo},
        {"failed_berr", counts.failed_berr},
        {"failed_timeout", counts.failed_timeout},
        {"failed_other", counts.failed_other},
        {"stuck_events", counts.stuck_events},
        {"freed_by_waiting", counts.freed_by_waiting},
        {"freed_by_restart", counts.freed_by_restart},
        {"not_freed", counts.not_freed},
        {"bad_vectors", counts.bad_vectors},
        {"bad_tags", counts.bad_tags},
        {"bad_accel", counts.bad_accel},
        {"fifo_overruns", counts.fifo_overruns},
        {"rotation_vectors", counts.rotation_vectors},
    };
    for (const auto& row : rows) {
        snprintf(name, sizeof(name), "%s_%s", phase, row.what);
        bench::metric(name, row.value, "count");
    }
}

// Judge a phase: the bus never stuck for good, the reads ran, and nothing Wire called fine was bad
void _judge(const Counts& counts) {
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, counts.not_freed,
                                  "I2C3 stuck, and neither waiting nor restarting Wire freed it (see the INFO lines)");
    TEST_ASSERT_TRUE_MESSAGE(counts.ticks >= MIN_TICKS, "too few ticks: the reads took longer than a tick");
    TEST_ASSERT_TRUE_MESSAGE(!IMUS_READ || counts.rotation_vectors > 0, "no good game rotation vector");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, counts.bad_vectors + counts.bad_tags + counts.bad_accel,
                                  "bad data from transactions Wire reported as fine (see the INFO lines)");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, counts.fifo_overruns, "an IMU's FIFO overran: the reads fell behind");
}

}  // namespace


// The bus as main.cpp starts it: I2C3, the PMM (its wait keeps the bus quiet while it authenticates the battery),
// then the IMUs as sensing.cpp sets them up
void test_set_up() {
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, pmm::init(sensing::get_i2c3_bus()),
                              "the PMM35 or its battery didn't answer: are they on the PMM port?");
    int skipped = 0;
    for (int index = 0; index < IMU_COUNT; index++) {
        if (_imus[index].skipped) {
            bench::info("IMU %s skipped (SKIP_IMUS, see _imus)", _imus[index].name);
            skipped++;
        }
    }
    bench::metric("imus_skipped", skipped, "count");
    if (!IMUS_READ) {
        bench::info("The IMUs are off (SKIP_IMUS): soaking the PMM's SMBus alone");
    }
    // Read directly: the library's calls below report OK whatever Wire returns
    for (int index = 0; index < IMU_COUNT; index++) {
        if (_imus[index].skipped) {
            continue;
        }
        const std::optional<uint16_t> who_am_i = _probe_read(_imus[index].address, REG_WHO_AM_I, 1);
        char message[96];
        snprintf(message, sizeof(message), "IMU %s doesn't answer its WHO_AM_I at 0x%02X: see test_11_i2c3_bus",
                 _imus[index].name, _imus[index].address);
        TEST_ASSERT_TRUE_MESSAGE(who_am_i.has_value() && *who_am_i == IMU_WHO_AM_I, message);
    }
    for (int index = 0; index < IMU_COUNT; index++) {
        if (_imus[index].skipped) {
            continue;
        }
        LSM6DSV16XSensor& s = *_imus[index].sensor;
        int status = s.begin();
        status |= s.Enable_X();
        status |= s.Enable_G();
        status |= s.Set_X_FS(IMU_ACCEL_FULL_SCALE_G);
        status |= s.Set_G_FS(IMU_GYRO_FULL_SCALE_DPS);
        status |= s.Set_X_ODR(IMU_ODR_HZ);
        status |= s.Set_G_ODR(IMU_ODR_HZ);
        status |= s.Set_SFLP_ODR(SFLP_ODR_HZ);
        status |= s.Enable_Rotation_Vector();
        status |= s.FIFO_Set_Mode(LSM6DSV16X_STREAM_MODE);
        TEST_ASSERT_EQUAL_INT_MESSAGE(LSM6DSV16X_OK, status, "IMU set-up failed");
    }
    _set_up = true;
}


void test_soak_pmm_polled() {
    if (!_set_up) {
        TEST_IGNORE_MESSAGE("not set up, see test_set_up");
    }
    Counts counts;
    _run_phase("polled", counts, true);
    _report("polled", counts);
    bench::metric("polled_pmm_errors", counts.pmm_errors, "count");
    _judge(counts);
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, counts.pmm_errors, "the PMM or the battery stopped answering");
}


void test_soak_pmm_unpolled() {
    if (!_set_up) {
        TEST_IGNORE_MESSAGE("not set up, see test_set_up");
    }
    if (!IMUS_READ) {
        TEST_IGNORE_MESSAGE("the IMUs are off (SKIP_IMUS): nothing on the bus to read without the PMM polled");
    }
    Counts counts;
    _run_phase("unpolled", counts, false);
    _report("unpolled", counts);
    _judge(counts);
}


void setup() {
    bench::begin("test_26_i2c3_soak");
    UNITY_BEGIN();
    RUN_TEST(test_set_up);
    RUN_TEST(test_soak_pmm_polled);
    RUN_TEST(test_soak_pmm_unpolled);
    UNITY_END();
    bench::end();
}


void loop() {}
