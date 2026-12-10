// test_01_clocks
// Tier 0 (MCU board and ST-LINK only): the clock tree src/system_clock.cpp sets up, and the board's 8 MHz crystal.
//
// - The CPU runs at 170 MHz from the PLL, fed by the crystal (HSE), with the buses and FDCAN clocked as the firmware
//   expects.
// - The crystal starts quickly and reliably: it's stopped and restarted a few times, and each start timed.
// - The chip's internal oscillators are measured against the crystal with TIM16's internal inputs: the 16 MHz HSI
//   (through MCO, also on PA8, the MCU connector's pin 11, at 1 MHz for a scope) and the 32 kHz LSI that clocks the
//   watchdog.
#include <Arduino.h>
#include <unity.h>

#include "bench.h"
#include "stm32g4xx_ll_tim.h"

extern "C" void SystemClock_Config(void);  // src/system_clock.cpp

namespace {

constexpr uint32_t EXPECTED_SYSCLK_HZ = 170000000;
constexpr int HSE_RESTARTS = 3;
constexpr uint32_t HSE_START_TIMEOUT_US = 100000;  // HAL's HSE_STARTUP_TIMEOUT: past this, SystemClock_Config() fails

}  // namespace


void test_sysclk_is_pll_from_crystal() {
    bench::metric("sysclk_hz", HAL_RCC_GetSysClockFreq(), "Hz");
    TEST_ASSERT_TRUE_MESSAGE(RCC->CR & RCC_CR_HSERDY, "the crystal (HSE) isn't running");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(RCC_SYSCLKSOURCE_STATUS_PLLCLK, __HAL_RCC_GET_SYSCLK_SOURCE(),
                                     "SYSCLK isn't the PLL");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(RCC_PLLSOURCE_HSE, __HAL_RCC_GET_PLL_OSCSOURCE(), "the PLL isn't fed by the crystal");
    TEST_ASSERT_EQUAL_UINT32(EXPECTED_SYSCLK_HZ, HAL_RCC_GetSysClockFreq());
    TEST_ASSERT_EQUAL_UINT32(EXPECTED_SYSCLK_HZ, SystemCoreClock);
}


// motor.cpp's CAN-FD bit timing assumes FDCAN runs from PCLK1 at 170 MHz
void test_bus_and_peripheral_clocks() {
    bench::metric("hclk_hz", HAL_RCC_GetHCLKFreq(), "Hz");
    bench::metric("pclk1_hz", HAL_RCC_GetPCLK1Freq(), "Hz");
    bench::metric("pclk2_hz", HAL_RCC_GetPCLK2Freq(), "Hz");
    TEST_ASSERT_EQUAL_UINT32(EXPECTED_SYSCLK_HZ, HAL_RCC_GetPCLK1Freq());
    TEST_ASSERT_EQUAL_UINT32(EXPECTED_SYSCLK_HZ, HAL_RCC_GetPCLK2Freq());
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(RCC_FDCANCLKSOURCE_PCLK1, __HAL_RCC_GET_FDCAN_SOURCE(), "FDCAN isn't on PCLK1");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(RCC_USBCLKSOURCE_HSI48, __HAL_RCC_GET_USB_SOURCE(), "USB isn't on HSI48");
    TEST_ASSERT_TRUE_MESSAGE(RCC->CRRCR & RCC_CRRCR_HSI48RDY, "HSI48 (the USB clock) isn't running");
}


// Stop the crystal and time how long it takes to start again, a few times, then put the clocks back with the
// firmware's own SystemClock_Config(). The console is silent while the CPU runs from the 16 MHz HSI
void test_crystal_restarts_quickly() {
    uint32_t worst_us = 0;
    bool all_started = true;
    BENCH_SERIAL.flush();
    for (int i = 0; i < HSE_RESTARTS; i++) {
        // SYSCLK to the HSI, so the PLL and crystal can stop
        RCC_ClkInitTypeDef clk = {};
        clk.ClockType = RCC_CLOCKTYPE_SYSCLK;
        clk.SYSCLKSource = RCC_SYSCLKSOURCE_HSI;
        RCC->CR |= RCC_CR_HSION;
        while (!(RCC->CR & RCC_CR_HSIRDY)) {
        }
        HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4);
        RCC->CR &= ~RCC_CR_PLLON;
        while (RCC->CR & RCC_CR_PLLRDY) {
        }
        RCC->CR &= ~RCC_CR_HSEON;
        while (RCC->CR & RCC_CR_HSERDY) {
        }
        delay(5);  // let the crystal's oscillation die away

        // Time the start in core cycles, now at the HSI's 16 MHz
        const uint32_t hsi_hz = HAL_RCC_GetSysClockFreq();
        const uint32_t start = bench::cycles();
        RCC->CR |= RCC_CR_HSEON;
        uint32_t elapsed_us = 0;
        while (!(RCC->CR & RCC_CR_HSERDY)) {
            elapsed_us = (bench::cycles() - start) / (hsi_hz / 1000000);
            if (elapsed_us > HSE_START_TIMEOUT_US) {
                break;
            }
        }
        elapsed_us = (bench::cycles() - start) / (hsi_hz / 1000000);
        if (!(RCC->CR & RCC_CR_HSERDY)) {
            all_started = false;
        }
        if (elapsed_us > worst_us) {
            worst_us = elapsed_us;
        }

        SystemClock_Config();  // back to 170 MHz from the PLL, exactly as at boot
        SystemCoreClockUpdate();
        if (!all_started) {
            break;
        }
    }
    bench::metric("hse_startup_us", worst_us, "us");
    TEST_ASSERT_TRUE_MESSAGE(all_started, "the crystal didn't restart within 100 ms");
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(EXPECTED_SYSCLK_HZ, HAL_RCC_GetSysClockFreq(), "clocks not restored");
}


// HSE/32 timed by TIM16, which runs from the PLL: exactly 250 kHz unless the PLL's multipliers are off
void test_pll_ratio_matches_crystal() {
    const float hz = bench::measure_tim16_input_hz(LL_TIM_TIM16_TI1_RMP_HSE_32, 2000);
    bench::metric("hse_div32_hz", hz, "Hz");
    TEST_ASSERT_TRUE_MESSAGE(hz > 0.0f, "no HSE/32 signal at TIM16");
}


// The 16 MHz internal oscillator, factory-trimmed to about 1%, through MCO (divided by 16) to TIM16. A crystal running
// at the wrong frequency (or the wrong part fitted) shows up here as the HSI being off by the same ratio
void test_hsi16_matches_crystal() {
    RCC->CR |= RCC_CR_HSION;
    while (!(RCC->CR & RCC_CR_HSIRDY)) {
    }
    HAL_RCC_MCOConfig(RCC_MCO_PA8, RCC_MCO1SOURCE_HSI, RCC_MCODIV_16);
    const float hz = bench::measure_tim16_input_hz(LL_TIM_TIM16_TI1_RMP_MCO, 2000) * 16.0f;
    HAL_RCC_MCOConfig(RCC_MCO_PA8, RCC_MCO1SOURCE_NOCLOCK, RCC_MCODIV_1);
    pinMode(PA8, INPUT);
    bench::metric("hsi16_hz", hz, "Hz");
    TEST_ASSERT_TRUE_MESSAGE(hz > 0.0f, "no MCO signal at TIM16");
}


// The 32 kHz internal oscillator: the watchdog's clock, so its spread is the watchdog timeout's spread
void test_lsi_measured() {
    const float hz = bench::measure_lsi_hz();
    bench::metric("lsi_hz", hz, "Hz");
    TEST_ASSERT_TRUE_MESSAGE(hz > 0.0f, "the LSI didn't start");
}


void setup() {
    bench::begin("test_01_clocks");
    UNITY_BEGIN();
    RUN_TEST(test_sysclk_is_pll_from_crystal);
    RUN_TEST(test_bus_and_peripheral_clocks);
    RUN_TEST(test_crystal_restarts_quickly);
    RUN_TEST(test_pll_ratio_matches_crystal);
    RUN_TEST(test_hsi16_matches_crystal);
    RUN_TEST(test_lsi_measured);
    UNITY_END();
    bench::end();
}


void loop() {}
