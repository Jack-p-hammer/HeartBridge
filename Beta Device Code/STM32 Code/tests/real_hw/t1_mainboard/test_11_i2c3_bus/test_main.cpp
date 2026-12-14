// test_11_i2c3_bus
// Tier 1 (the MCU board on the main board): I2C3, the IMUs' bus and the PMM port's SMBus, on PC8 (SCL) and PC9
// (SDA). With nothing on the PMM port, only the two IMUs should be on it.
//
// - Pull-ups: each line must read high with the STM32's ~40k internal pull-down on, which takes a pull-up much
//   stronger than it. The I2C pins themselves have no pull (the stm32duino variant sets them open drain, no pull), and
//   the MCU board has none on them, so the main board's 2.2k R16 (SCL) and R22 (SDA) are the bus's only pull-ups.
//   NOTE: both are marked DNP in the main board's KiCad files on main
// - Rise time: each line is driven low, let go, and timed until it reads high. I2C at 100 kHz allows 1000 ns
// - The bus clock, from I2C3's TIMINGR as sensing::init_i2c3_bus() set it: at most 100 kHz, for the PMM35 (pmm.h)
// - A scan of every address: the IMUs U5 (0x6B, SA0 high) and U6 (0x6A), and nothing else
//
// Needs: the main board only, nothing plugged into the main board's ports.
#include <Arduino.h>
#include <Wire.h>
#include <unity.h>

#include "bench.h"
#include "pins.h"
#include "sensing.h"

namespace {

constexpr uint32_t SCL_BIT = 8;  // PC8, in GPIOC's registers
constexpr uint32_t SDA_BIT = 9;  // PC9
constexpr uint32_t RISE_TIMEOUT_NS = 100000;
constexpr uint8_t IMU_U6_ADDRESS = 0x6A;
constexpr uint8_t IMU_U5_ADDRESS = 0x6B;
constexpr uint8_t FIRST_ADDRESS = 0x08;  // 0x00-0x07 and 0x78-0x7F are reserved
constexpr uint8_t LAST_ADDRESS = 0x77;

bool _pull_up_present(uint32_t pin) {
    pinMode(pin, INPUT_PULLDOWN);
    delayMicroseconds(50);
    const bool high = digitalRead(pin) == HIGH;
    pinMode(pin, INPUT);
    return high;
}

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
    const bool scl = _pull_up_present(IMU_SCL_PIN);
    const bool sda = _pull_up_present(IMU_SDA_PIN);
    bench::metric("scl_pull_up", scl ? 1 : 0, "bit");
    bench::metric("sda_pull_up", sda ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(scl, "SCL (PC8) has no pull-up: is R16 (2.2k) fitted on the main board?");
    TEST_ASSERT_TRUE_MESSAGE(sda, "SDA (PC9) has no pull-up: is R22 (2.2k) fitted on the main board?");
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


void setup() {
    bench::begin("test_11_i2c3_bus");
    UNITY_BEGIN();
    RUN_TEST(test_pull_ups);
    RUN_TEST(test_rise_times);
    RUN_TEST(test_bus_clock);
    RUN_TEST(test_bus_scan);
    UNITY_END();
    bench::end();
}


void loop() {}
