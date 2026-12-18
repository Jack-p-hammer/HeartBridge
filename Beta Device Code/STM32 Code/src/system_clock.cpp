// system_clock.cpp
// Clock setup for the MCU board, replacing the stm32duino generic variant's (which runs off the internal oscillator):
// - SYSCLK 170 MHz from the board's 8 MHz crystal (HSE): 8 MHz / 2 * 85 / 2
// - FDCAN from PCLK1 (170 MHz), which motor.cpp's CAN-FD bit timing is worked out from. The crystal keeps the CAN bit
//   rate accurate, which the internal oscillator only just manages
// - USB from the internal 48 MHz oscillator (HSI48), trimmed by the USB host's start-of-frame packets (CRS)
// stm32duino calls this once at startup, before setup().
#include <Arduino.h>

#ifdef ARDUINO  // the real build (the native unit tests' fake clock models the crystal itself)
// The HAL works out every clock frequency from HSE_VALUE, so it must be this board's crystal. The core's default for the
// G4 is 24 MHz, which makes the HAL think the CPU runs at 510 MHz: every baud rate, delay and timer comes out 3x slow
static_assert(HSE_VALUE == 8000000U, "HSE_VALUE must be the MCU board's 8 MHz crystal: see build_flags in platformio.ini");
#endif

extern "C" void SystemClock_Config(void) {
    RCC_OscInitTypeDef osc = {};
    RCC_ClkInitTypeDef clk = {};
    RCC_PeriphCLKInitTypeDef periph = {};

    // Boost mode, needed above 150 MHz
    if (HAL_PWREx_ControlVoltageScaling(PWR_REGULATOR_VOLTAGE_SCALE1_BOOST) != HAL_OK) {
        Error_Handler();
    }

    osc.OscillatorType = RCC_OSCILLATORTYPE_HSE | RCC_OSCILLATORTYPE_HSI48;
    osc.HSEState = RCC_HSE_ON;
    osc.HSI48State = RCC_HSI48_ON;
    osc.PLL.PLLState = RCC_PLL_ON;
    osc.PLL.PLLSource = RCC_PLLSOURCE_HSE;
    osc.PLL.PLLM = RCC_PLLM_DIV2;
    osc.PLL.PLLN = 85;
    osc.PLL.PLLP = RCC_PLLP_DIV2;
    osc.PLL.PLLQ = RCC_PLLQ_DIV2;
    osc.PLL.PLLR = RCC_PLLR_DIV2;
    if (HAL_RCC_OscConfig(&osc) != HAL_OK) {
        Error_Handler();
    }

    clk.ClockType = RCC_CLOCKTYPE_HCLK | RCC_CLOCKTYPE_SYSCLK | RCC_CLOCKTYPE_PCLK1 | RCC_CLOCKTYPE_PCLK2;
    clk.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
    clk.AHBCLKDivider = RCC_SYSCLK_DIV1;
    clk.APB1CLKDivider = RCC_HCLK_DIV1;
    clk.APB2CLKDivider = RCC_HCLK_DIV1;
    if (HAL_RCC_ClockConfig(&clk, FLASH_LATENCY_4) != HAL_OK) {
        Error_Handler();
    }

    periph.PeriphClockSelection = RCC_PERIPHCLK_FDCAN | RCC_PERIPHCLK_USB;
    periph.FdcanClockSelection = RCC_FDCANCLKSOURCE_PCLK1;
    periph.UsbClockSelection = RCC_USBCLKSOURCE_HSI48;
    if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK) {
        Error_Handler();
    }

    // Trim HSI48 from USB start-of-frame packets, so USB stays in spec. Harmless while nothing is plugged in
    __HAL_RCC_CRS_CLK_ENABLE();
    RCC_CRSInitTypeDef crs = {};
    crs.Prescaler = RCC_CRS_SYNC_DIV1;
    crs.Source = RCC_CRS_SYNC_SOURCE_USB;
    crs.Polarity = RCC_CRS_SYNC_POLARITY_RISING;
    crs.ReloadValue = __HAL_RCC_CRS_RELOADVALUE_CALCULATE(48000000, 1000);
    crs.ErrorLimitValue = 34;
    crs.HSI48CalibrationValue = RCC_CRS_HSI48CALIBRATION_DEFAULT;  // 64, the middle of the G4's 7-bit trim
    HAL_RCCEx_CRSConfig(&crs);
}
