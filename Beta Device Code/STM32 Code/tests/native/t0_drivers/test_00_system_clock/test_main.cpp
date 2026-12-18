// test_00_system_clock
// Tier 0 (the module on the fake hardware): system_clock.cpp's SystemClock_Config(), on the fake clock controller
// (fakes/fake_rcc.h), new. It checks the clock tree it sets up against the STM32G431's limits, and against what the
// rest of the firmware assumes of it: 170 MHz for SysTick's millis(), the FDCAN clock motor.cpp's CAN-FD bit timing
// is worked out from, the USARTs' baud rates, and USB's 48 MHz from HSI48 trimmed by the CRS. Then that a clock that
// doesn't start ends in Error_Handler() rather than running on. tests/real_hw/t0_mcu/test_01_clocks measures the same
// clocks on the board
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include <algorithm>
#include <cmath>
#include <string>
#include "with_motor.h"
#include "with_screens.h"

#include "system_clock.cpp"

namespace {

constexpr uint32_t SYSCLK_HZ = 170000000;
constexpr uint32_t CAN_NOMINAL_BPS = 1000000;  // the moteus's CAN-FD rates
constexpr uint32_t CAN_DATA_BPS = 5000000;
constexpr float UART_TOLERANCE = 0.01f;  // a UART copes with about 2% between both ends: 1% each
constexpr uint32_t SYSTICK_MAX_RELOAD = 1u << 24;  // SysTick's counter is 24 bits
constexpr uint32_t USB_SOF_HZ = 1000;  // the USB host's start-of-frame packets, which the CRS trims HSI48 from

// Run SystemClock_Config(). False if it ended in Error_Handler()
bool configure_clocks() {
    try {
        SystemClock_Config();
    } catch (const fake::ErrorHandlerCalled&) {
        return false;
    }
    return true;
}

// Where function was first called in fake::rcc.calls, or -1 if it never was
int call_index(const char* function) {
    const auto& calls = fake::rcc.calls;
    const auto found = std::find(calls.begin(), calls.end(), function);
    return found == calls.end() ? -1 : static_cast<int>(found - calls.begin());
}

bool was_called(const char* function) {
    return call_index(function) >= 0;
}

// A UART's baud rate at clock_hz: oversampling by 16, its divider (USART_BRR) is clock_hz / baud rounded, as the HAL
// works it out
float actual_baud(double clock_hz, uint32_t baud) {
    const uint32_t brr = static_cast<uint32_t>((clock_hz + baud / 2) / baud);
    return static_cast<float>(clock_hz / brr);
}

}  // namespace

void setUp() {
    reset_motor();
    reset_screens();
    reset_fakes();
}

void tearDown() {}


// --- The clock tree ---

void test_sysclk_is_170_mhz_from_the_pll_on_the_crystal() {
    TEST_ASSERT_TRUE(configure_clocks());
    TEST_ASSERT_TRUE(fake::rcc.hse_on);
    TEST_ASSERT_TRUE(fake::rcc.pll_on);
    TEST_ASSERT_EQUAL_UINT32(RCC_PLLSOURCE_HSE, fake::rcc.pll.PLLSource);
    TEST_ASSERT_EQUAL_UINT32(RCC_SYSCLKSOURCE_PLLCLK, fake::rcc.sysclk_source);
    TEST_ASSERT_EQUAL_FLOAT(SYSCLK_HZ, fake::sysclk_hz());
}

void test_buses_run_at_sysclk() {
    TEST_ASSERT_TRUE(configure_clocks());
    TEST_ASSERT_EQUAL_FLOAT(SYSCLK_HZ, fake::hclk_hz());
    TEST_ASSERT_EQUAL_FLOAT(SYSCLK_HZ, fake::pclk1_hz());
    TEST_ASSERT_EQUAL_FLOAT(SYSCLK_HZ, fake::pclk2_hz());
}

void test_system_core_clock_is_updated() {
    TEST_ASSERT_TRUE(configure_clocks());
    TEST_ASSERT_EQUAL_UINT32(SYSCLK_HZ, fake::rcc.system_core_clock);
}

void test_pll_is_within_its_limits() {
    TEST_ASSERT_TRUE(configure_clocks());
    TEST_ASSERT_EQUAL_FLOAT(4e6f, fake::pll_input_hz());  // 2.66-16 MHz
    TEST_ASSERT_EQUAL_FLOAT(340e6f, fake::vco_hz());     // 96-344 MHz
    TEST_ASSERT_EQUAL_FLOAT(170e6f, fake::pllq_hz());    // unused, but still at most 170 MHz
}

void test_nothing_breaks_the_chips_limits() {
    TEST_ASSERT_TRUE(configure_clocks());
    const std::vector<std::string> problems = fake::clock_problems();
    TEST_ASSERT_EQUAL_MESSAGE(0, problems.size(), problems.empty() ? "" : problems.front().c_str());
}

// Above 150 MHz the regulator must be in boost mode before SYSCLK switches over, or the core runs out of spec
void test_boost_mode_comes_before_the_switch_to_170_mhz() {
    TEST_ASSERT_TRUE(configure_clocks());
    TEST_ASSERT_EQUAL_UINT32(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST, fake::rcc.voltage_scaling);
    TEST_ASSERT_GREATER_OR_EQUAL(0, call_index("HAL_PWREx_ControlVoltageScaling"));
    TEST_ASSERT_LESS_THAN(call_index("HAL_RCC_ClockConfig"), call_index("HAL_PWREx_ControlVoltageScaling"));
}

void test_flash_has_four_wait_states() {
    TEST_ASSERT_TRUE(configure_clocks());
    TEST_ASSERT_EQUAL_UINT32(FLASH_LATENCY_4, fake::rcc.flash_latency);  // 136-170 MHz in boost mode
}


// --- What the rest of the firmware assumes ---

// stm32duino's SysTick ticks millis() at SystemCoreClock / 1000: only exact if that divides, and the reload must fit
// SysTick's 24 bits
void test_millis_ticks_exactly_every_millisecond() {
    TEST_ASSERT_TRUE(configure_clocks());
    TEST_ASSERT_EQUAL_UINT32(0, fake::rcc.system_core_clock % 1000);
    TEST_ASSERT_LESS_OR_EQUAL_UINT32(SYSTICK_MAX_RELOAD, fake::rcc.system_core_clock / 1000);
}

// motor.cpp's prescalers and time segments, as it gives them to HAL_FDCAN_Init(), on FDCAN's clock
void test_fdcan_clock_gives_motor_cpps_exact_bit_rates() {
    TEST_ASSERT_TRUE(configure_clocks());
    motor::init();
    TEST_ASSERT_TRUE(fake::fdcan.initialized);
    const FDCAN_InitTypeDef& init = fake::fdcan.init;
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(RCC_FDCANCLKSOURCE_PCLK1, fake::rcc.fdcan_source,
                                     "FDCAN isn't clocked from PCLK1");
    TEST_ASSERT_EQUAL_UINT32(FDCAN_CLOCK_DIV1, init.ClockDivider);
    const double nominal_bit_hz =
        fake::fdcan_hz() / init.NominalPrescaler / (1 + init.NominalTimeSeg1 + init.NominalTimeSeg2);
    const double data_bit_hz = fake::fdcan_hz() / init.DataPrescaler / (1 + init.DataTimeSeg1 + init.DataTimeSeg2);
    TEST_ASSERT_EQUAL_FLOAT(CAN_NOMINAL_BPS, nominal_bit_hz);
    TEST_ASSERT_EQUAL_FLOAT(CAN_DATA_BPS, data_bit_hz);
}

// Serial (the console) is USART1, on PCLK2. The screens' RS485 bus is USART2, on PCLK1
void test_usarts_get_their_baud_rates_within_1_percent() {
    TEST_ASSERT_TRUE(configure_clocks());
    TEST_ASSERT_FLOAT_WITHIN(DEBUG_PRINT_BAUD * UART_TOLERANCE, DEBUG_PRINT_BAUD,
                             actual_baud(fake::pclk2_hz(), DEBUG_PRINT_BAUD));
    TEST_ASSERT_FLOAT_WITHIN(screens::BAUD * UART_TOLERANCE, screens::BAUD,
                             actual_baud(fake::pclk1_hz(), screens::BAUD));
}


// --- USB ---

void test_usb_runs_from_hsi48() {
    TEST_ASSERT_TRUE(configure_clocks());
    TEST_ASSERT_TRUE(fake::rcc.hsi48_on);
    TEST_ASSERT_EQUAL_UINT32(RCC_USBCLKSOURCE_HSI48, fake::rcc.usb_source);
    TEST_ASSERT_EQUAL_FLOAT(48e6f, fake::usb_hz());
}

// HSI48 on its own isn't within the 0.25% USB needs: the CRS trims it from the host's 1 kHz start-of-frame packets
void test_crs_trims_hsi48_from_usb_start_of_frame() {
    TEST_ASSERT_TRUE(configure_clocks());
    TEST_ASSERT_TRUE_MESSAGE(fake::rcc.crs_configured, "the CRS was set up with its clock off");
    TEST_ASSERT_EQUAL_UINT32(RCC_CRS_SYNC_SOURCE_USB, fake::rcc.crs.Source);
    TEST_ASSERT_EQUAL_UINT32(RCC_CRS_SYNC_DIV1, fake::rcc.crs.Prescaler);
    TEST_ASSERT_EQUAL_UINT32(RCC_CRS_SYNC_POLARITY_RISING, fake::rcc.crs.Polarity);
    TEST_ASSERT_EQUAL_UINT32(fake::HSI48_HZ / USB_SOF_HZ - 1, fake::rcc.crs.ReloadValue);
    TEST_ASSERT_EQUAL_UINT32(RCC_CRS_RELOADVALUE_DEFAULT, fake::rcc.crs.ReloadValue);
    TEST_ASSERT_EQUAL_UINT32(RCC_CRS_ERRORLIMIT_DEFAULT, fake::rcc.crs.ErrorLimitValue);
}

// The G4's HSI48 trim is 7 bits, centred on 64 (RCC_CRS_HSI48CALIBRATION_DEFAULT), about 67 kHz a step. Anything else
// starts HSI48 off-centre, and the CRS has to trim it back before USB is in spec
void test_hsi48_starts_at_the_middle_of_its_trim() {
    TEST_ASSERT_TRUE(configure_clocks());
    TEST_ASSERT_EQUAL_UINT32(RCC_CRS_HSI48CALIBRATION_DEFAULT, fake::rcc.crs.HSI48CalibrationValue);
}


// --- Failures ---

// The real Error_Handler() never returns, so the firmware never runs on the 16 MHz internal oscillator its timing
// isn't worked out for
void test_a_crystal_that_doesnt_start_ends_in_error_handler() {
    fake::rcc.crystal_starts = false;
    TEST_ASSERT_FALSE(configure_clocks());
    TEST_ASSERT_TRUE(was_called("Error_Handler"));
    TEST_ASSERT_FALSE(was_called("HAL_RCC_ClockConfig"));
    TEST_ASSERT_EQUAL_UINT32(RCC_SYSCLKSOURCE_HSI, fake::rcc.sysclk_source);
}

void test_each_failing_step_ends_in_error_handler_before_the_next() {
    const char* const steps[] = {"HAL_PWREx_ControlVoltageScaling", "HAL_RCC_OscConfig", "HAL_RCC_ClockConfig",
                                 "HAL_RCCEx_PeriphCLKConfig"};
    for (size_t step = 0; step < sizeof(steps) / sizeof(steps[0]); step++) {
        reset_fakes();
        fake::rcc.errors[steps[step]] = HAL_ERROR;
        TEST_ASSERT_FALSE_MESSAGE(configure_clocks(), steps[step]);
        TEST_ASSERT_EQUAL_STRING_MESSAGE("Error_Handler", fake::rcc.calls.back().c_str(), steps[step]);
        TEST_ASSERT_EQUAL_INT_MESSAGE(call_index(steps[step]) + 1, call_index("Error_Handler"), steps[step]);
        TEST_ASSERT_FALSE_MESSAGE(was_called("HAL_RCCEx_CRSConfig"), steps[step]);
    }
}


int main() {
    UNITY_BEGIN();
    RUN_TEST(test_sysclk_is_170_mhz_from_the_pll_on_the_crystal);
    RUN_TEST(test_buses_run_at_sysclk);
    RUN_TEST(test_system_core_clock_is_updated);
    RUN_TEST(test_pll_is_within_its_limits);
    RUN_TEST(test_nothing_breaks_the_chips_limits);
    RUN_TEST(test_boost_mode_comes_before_the_switch_to_170_mhz);
    RUN_TEST(test_flash_has_four_wait_states);
    RUN_TEST(test_millis_ticks_exactly_every_millisecond);
    RUN_TEST(test_fdcan_clock_gives_motor_cpps_exact_bit_rates);
    RUN_TEST(test_usarts_get_their_baud_rates_within_1_percent);
    RUN_TEST(test_usb_runs_from_hsi48);
    RUN_TEST(test_crs_trims_hsi48_from_usb_start_of_frame);
    RUN_TEST(test_hsi48_starts_at_the_middle_of_its_trim);
    RUN_TEST(test_a_crystal_that_doesnt_start_ends_in_error_handler);
    RUN_TEST(test_each_failing_step_ends_in_error_handler_before_the_next);
    return UNITY_END();
}
