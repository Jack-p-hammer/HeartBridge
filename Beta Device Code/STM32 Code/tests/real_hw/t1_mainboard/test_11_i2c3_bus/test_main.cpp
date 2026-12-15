// test_11_i2c3_bus
// Tier 1 (the MCU board on the main board): I2C3, the IMUs' bus and the PMM port's SMBus, on PC8 (SCL) and PC9
// (SDA). With nothing on the PMM port, only the two IMUs should be on it.
//
// - Pull-ups: each line is driven low, let go, and must read high within PULL_UP_TIMEOUT_NS. The I2C pins themselves
//   have no pull (the stm32duino variant sets them open drain, no pull), and the MCU board has none on them, so the
//   main board's 22k R16 (SCL) and R22 (SDA) are the bus's only pull-ups with the PMM unplugged (it adds its own 10k).
//   Without them a line let go stays low far longer, held by its capacitance against only leakage. (Racing the STM32's
//   internal pull-down instead doesn't work: it can be as strong as 25k.) NOTE: both are marked DNP in the main
//   board's KiCad files on main
// - Rise time: the same, timed. 22k alone is slow, so I2C3 runs at 50 kHz (sensing.cpp's IMU_I2C_CLOCK_HZ)
// - The bus clock, from I2C3's TIMINGR as sensing::init_i2c3_bus() set it: at most 50 kHz, as platformio.ini's
//   I2C_TIMING_SM makes it. The formula leaves out the edges, which only slow it, so it's the fastest the bus can run
// - A scan of every address: the IMUs U5 (0x6B, SA0 high) and U6 (0x6A), and nothing else
// - A hung bus: SCL held low, as a device hanging the bus would, and a write to U5 timed. Wire must give up after its
//   timeout (platformio.ini's [i2c3], I2C_TIMEOUT_TICK), and the next call, finding the peripheral still busy, after
//   about as long again, both inside the moteus's watchdog (motor.h's MOTOR_WATCHDOG_MS). Then Wire is restarted and
//   U5 must answer again
//
// Needs: the main board only, nothing plugged into the main board's ports.
#include <Arduino.h>
#include <Wire.h>
#include <unity.h>

#include "bench.h"
#include "motor.h"
#include "pins.h"
#include "sensing.h"

namespace {

constexpr uint32_t SCL_BIT = 8;  // PC8, in GPIOC's registers
constexpr uint32_t SDA_BIT = 9;  // PC9
constexpr uint32_t RISE_TIMEOUT_NS = 100000;
// A line let go rises within this through a pull-up: 22k takes about 4 us (2.2k took 429 ns on this bus). With none,
// leakage of a microamp or so into its ~200 pF would take over 300 us
constexpr float PULL_UP_TIMEOUT_NS = 50000.0f;
// sensing.cpp's IMU_I2C_CLOCK_HZ: the 22k pull-ups' slow edges need it
constexpr float I2C3_MAX_HZ = 50000.0f;
constexpr uint8_t IMU_U6_ADDRESS = 0x6A;
constexpr uint8_t IMU_U5_ADDRESS = 0x6B;
constexpr uint8_t FIRST_ADDRESS = 0x08;  // 0x00-0x07 and 0x78-0x7F are reserved
constexpr uint8_t LAST_ADDRESS = 0x77;
constexpr uint8_t IMU_WHO_AM_I_REGISTER = 0x0F;
// A hung call's wait, past I2C_TIMEOUT_TICK: Wire counts in whole HAL ticks (1 ms), and gives up on a still-busy
// peripheral once a tick past it
constexpr uint32_t HUNG_CALL_SLACK_MS = 2;

// Drive the line low, let go, and time it back up. Nanoseconds, RISE_TIMEOUT_NS if it never read high
float _rise_ns(uint32_t pin, uint32_t bit) {
    pinMode(pin, OUTPUT);
    digitalWrite(pin, LOW);
    delayMicroseconds(10);
    const uint32_t mask = 1UL << bit;
    const uint32_t timeout_cycles = SystemCoreClock / 1000000 * (RISE_TIMEOUT_NS / 1000);
    __disable_irq();
    const uint32_t start = DWT->CYCCNT;
    GPIOC->MODER &= ~(3UL << (2 * bit));  // input, no pull (pinMode(OUTPUT) left the pull off)
    uint32_t elapsed = 0;
    do {
        elapsed = DWT->CYCCNT - start;
    } while ((GPIOC->IDR & mask) == 0 && elapsed < timeout_cycles);
    __enable_irq();
    pinMode(pin, INPUT);
    if (elapsed >= timeout_cycles) {
        return RISE_TIMEOUT_NS;
    }
    return bench::cycles_to_us(elapsed) * 1000.0f;
}

// Write U5's WHO_AM_I register address, as the IMU library starts a read (no stop). Returns Wire's code, and how long
// the call took in took_ms
uint8_t _timed_write(TwoWire& bus, uint32_t& took_ms) {
    const uint32_t start_ms = millis();
    bus.beginTransmission(IMU_U5_ADDRESS);
    bus.write(IMU_WHO_AM_I_REGISTER);
    const uint8_t status = bus.endTransmission(false);
    took_ms = millis() - start_ms;
    return status;
}

// I2C3's clock, as selected in RCC_CCIPR
uint32_t _i2c3_kernel_hz() {
    switch ((RCC->CCIPR & RCC_CCIPR_I2C3SEL) >> RCC_CCIPR_I2C3SEL_Pos) {
        case 1: return HAL_RCC_GetSysClockFreq();
        case 2: return HSI_VALUE;
        default: return HAL_RCC_GetPCLK1Freq();
    }
}

}  // namespace


void test_pull_ups() {
    const bool scl = _rise_ns(IMU_SCL_PIN, SCL_BIT) < PULL_UP_TIMEOUT_NS;
    const bool sda = _rise_ns(IMU_SDA_PIN, SDA_BIT) < PULL_UP_TIMEOUT_NS;
    bench::metric("scl_pull_up", scl ? 1 : 0, "bit");
    bench::metric("sda_pull_up", sda ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(scl, "SCL (PC8) has no pull-up: is R16 (22k) fitted on the main board?");
    TEST_ASSERT_TRUE_MESSAGE(sda, "SDA (PC9) has no pull-up: is R22 (22k) fitted on the main board?");
}


void test_rise_times() {
    const float scl_ns = _rise_ns(IMU_SCL_PIN, SCL_BIT);
    const float sda_ns = _rise_ns(IMU_SDA_PIN, SDA_BIT);
    bench::metric("scl_rise_ns", scl_ns, "ns");
    bench::metric("sda_rise_ns", sda_ns, "ns");
    TEST_ASSERT_TRUE_MESSAGE(scl_ns < RISE_TIMEOUT_NS, "SCL (PC8) never rose: no pull-up, or held low");
    TEST_ASSERT_TRUE_MESSAGE(sda_ns < RISE_TIMEOUT_NS, "SDA (PC9) never rose: no pull-up, or held low");
}


// SCL period = (PRESC + 1) * (SCLL + 1 + SCLH + 1) kernel clocks, plus the sync and rise times, which only slow it
void test_bus_clock() {
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    const uint32_t timingr = I2C3->TIMINGR;
    const uint32_t presc = (timingr & I2C_TIMINGR_PRESC) >> I2C_TIMINGR_PRESC_Pos;
    const uint32_t sclh = (timingr & I2C_TIMINGR_SCLH) >> I2C_TIMINGR_SCLH_Pos;
    const uint32_t scll = (timingr & I2C_TIMINGR_SCLL) >> I2C_TIMINGR_SCLL_Pos;
    const float scl_hz = static_cast<float>(_i2c3_kernel_hz()) / ((presc + 1) * (scll + 1 + sclh + 1));
    bench::metric("timingr", timingr, "hex");
    bench::metric("scl_hz_from_timingr", scl_hz, "Hz");
    TEST_ASSERT_TRUE_MESSAGE(scl_hz > 0.0f, "I2C3 isn't set up");
    TEST_ASSERT_TRUE_MESSAGE(scl_hz <= I2C3_MAX_HZ, "I2C3 runs faster than 50 kHz: is I2C_TIMING_SM set?");
}


void test_bus_scan() {
    TwoWire& bus = sensing::get_i2c3_bus();
    // Without pull-ups every address times out, which takes long and says nothing more than test_pull_ups did
    const bool idle_high = (GPIOC->IDR & ((1UL << SCL_BIT) | (1UL << SDA_BIT))) == ((1UL << SCL_BIT) | (1UL << SDA_BIT));
    bench::metric("bus_idle_high", idle_high ? 1 : 0, "bit");
    if (!idle_high) {
        TEST_FAIL_MESSAGE("I2C3 doesn't idle high (SCL and SDA), so no scan: see test_pull_ups");
    }

    int found = 0;
    bool u5 = false;
    bool u6 = false;
    for (uint8_t address = FIRST_ADDRESS; address <= LAST_ADDRESS; address++) {
        bus.beginTransmission(address);
        if (bus.endTransmission() != 0) {
            continue;
        }
        found++;
        if (address == IMU_U5_ADDRESS) {
            u5 = true;
        } else if (address == IMU_U6_ADDRESS) {
            u6 = true;
        } else {
            bench::info("an unexpected device answers at 0x%02X", address);
        }
    }
    bench::metric("devices_found", found, "count");
    bench::metric("imu_u5_found", u5 ? 1 : 0, "bit");
    bench::metric("imu_u6_found", u6 ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(u5, "IMU U5 doesn't answer at 0x6B");
    TEST_ASSERT_TRUE_MESSAGE(u6, "IMU U6 doesn't answer at 0x6A");
    TEST_ASSERT_EQUAL_INT_MESSAGE(2, found, "devices other than the IMUs answer (see the INFO lines)");
}


void test_a_hung_bus_blocks_wire_only_for_its_timeout() {
    TwoWire& bus = sensing::get_i2c3_bus();
    // SCL held low: the transfer can't finish, as when a device hangs the bus
    pinMode(IMU_SCL_PIN, OUTPUT_OPEN_DRAIN);
    digitalWrite(IMU_SCL_PIN, LOW);
    uint32_t hung_ms = 0;
    uint32_t busy_ms = 0;
    const uint8_t hung_status = _timed_write(bus, hung_ms);
    const uint8_t busy_status = _timed_write(bus, busy_ms);  // the peripheral is still on the hung call
    pinMode(IMU_SCL_PIN, INPUT);
    // Restart Wire, as after a real hang
    bus.end();
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());

    bench::metric("hung_call_ms", hung_ms, "ms");
    bench::metric("hung_busy_call_ms", busy_ms, "ms");
    TEST_ASSERT_NOT_EQUAL_MESSAGE(0, hung_status, "a write went through with SCL held low");
    TEST_ASSERT_NOT_EQUAL_MESSAGE(0, busy_status, "a write went through with SCL held low");
    TEST_ASSERT_TRUE_MESSAGE(hung_ms >= I2C_TIMEOUT_TICK,
                             "Wire gave up before its timeout: holding SCL low didn't hang the call");
    TEST_ASSERT_TRUE_MESSAGE(hung_ms <= I2C_TIMEOUT_TICK + HUNG_CALL_SLACK_MS,
                             "Wire waited past I2C_TIMEOUT_TICK: is platformio.ini's [i2c3] reaching the core?");
    TEST_ASSERT_TRUE_MESSAGE(busy_ms <= I2C_TIMEOUT_TICK + HUNG_CALL_SLACK_MS,
                             "Wire waited past I2C_TIMEOUT_TICK on a still-busy peripheral");
    TEST_ASSERT_TRUE_MESSAGE(hung_ms + busy_ms + motor::COMMAND_PERIOD_MS < motor::MOTOR_WATCHDOG_MS,
                             "two hung calls block past the moteus's watchdog");

    // The bus works again
    uint32_t took_ms = 0;
    TEST_ASSERT_EQUAL_UINT8_MESSAGE(0, _timed_write(bus, took_ms), "U5 doesn't answer after Wire's restart");
    bus.requestFrom(IMU_U5_ADDRESS, static_cast<uint8_t>(1));
    while (bus.available()) {
        bus.read();
    }
}


void setup() {
    bench::begin("test_11_i2c3_bus");
    UNITY_BEGIN();
    RUN_TEST(test_pull_ups);
    RUN_TEST(test_rise_times);
    RUN_TEST(test_bus_clock);
    RUN_TEST(test_bus_scan);
    RUN_TEST(test_a_hung_bus_blocks_wire_only_for_its_timeout);
    UNITY_END();
    bench::end();
}


void loop() {}
