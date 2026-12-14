// fake_rcc.h
// Native test fake of the STM32G431's clock controller (RCC, PWR's voltage scaling, flash wait states, and the CRS
// that trims HSI48), as the HAL sets it up: what system_clock.cpp's SystemClock_Config() calls. The constants are the
// real HAL's (stm32g4xx_hal_rcc.h, _rcc_ex.h, _pwr_ex.h). Each call keeps what it set in fake::rcc, and the clock tree's
// frequencies are worked out from that (fake::sysclk_hz() and the rest). fake::clock_problems() lists everything that
// breaks the G431's limits (RM0440 and the datasheet, DS12589), as the HAL itself doesn't check them.
// The board: an 8 MHz crystal on HSE. If it doesn't start (fake::rcc.crystal_starts), HAL_RCC_OscConfig() times out,
// as the real one does. Error_Handler() never returns on the MCU: here it throws fake::ErrorHandlerCalled. A test can
// fail any HAL call by name with fake::rcc.errors
#pragma once

#include <cstdint>
#include <map>
#include <string>
#include <vector>

// --- Constants, as the real HAL defines them ---
#define PWR_REGULATOR_VOLTAGE_SCALE1_BOOST 0x00000000u
#define PWR_REGULATOR_VOLTAGE_SCALE1 0x00000200u
#define PWR_REGULATOR_VOLTAGE_SCALE2 0x00000400u

#define RCC_OSCILLATORTYPE_HSE 0x00000001u
#define RCC_OSCILLATORTYPE_HSI48 0x00000020u
#define RCC_HSE_OFF 0x00000000u
#define RCC_HSE_ON 0x00010000u
#define RCC_HSI48_OFF 0x00000000u
#define RCC_HSI48_ON 0x00000001u
#define RCC_PLL_NONE 0x00000000u
#define RCC_PLL_OFF 0x00000001u
#define RCC_PLL_ON 0x00000002u
#define RCC_PLLSOURCE_HSI 0x00000002u
#define RCC_PLLSOURCE_HSE 0x00000003u
#define RCC_PLLM_DIV1 1u
#define RCC_PLLM_DIV2 2u
#define RCC_PLLM_DIV3 3u
#define RCC_PLLM_DIV4 4u
#define RCC_PLLP_DIV2 2u
#define RCC_PLLQ_DIV2 2u
#define RCC_PLLQ_DIV4 4u
#define RCC_PLLR_DIV2 2u
#define RCC_PLLR_DIV4 4u

#define RCC_CLOCKTYPE_SYSCLK 0x00000001u
#define RCC_CLOCKTYPE_HCLK 0x00000002u
#define RCC_CLOCKTYPE_PCLK1 0x00000004u
#define RCC_CLOCKTYPE_PCLK2 0x00000008u
#define RCC_SYSCLKSOURCE_HSI 0x00000001u
#define RCC_SYSCLKSOURCE_HSE 0x00000002u
#define RCC_SYSCLKSOURCE_PLLCLK 0x00000003u
#define RCC_SYSCLK_DIV1 0x00000000u
#define RCC_SYSCLK_DIV2 0x00000080u
#define RCC_HCLK_DIV1 0x00000000u
#define RCC_HCLK_DIV2 0x00000400u
#define RCC_HCLK_DIV4 0x00000500u
#define FLASH_LATENCY_0 0u
#define FLASH_LATENCY_1 1u
#define FLASH_LATENCY_2 2u
#define FLASH_LATENCY_3 3u
#define FLASH_LATENCY_4 4u
#define FLASH_LATENCY_5 5u

#define RCC_PERIPHCLK_FDCAN 0x00001000u
#define RCC_PERIPHCLK_USB 0x00002000u
#define RCC_FDCANCLKSOURCE_HSE 0x00000000u
#define RCC_FDCANCLKSOURCE_PLL 0x01000000u
#define RCC_FDCANCLKSOURCE_PCLK1 0x02000000u
#define RCC_USBCLKSOURCE_HSI48 0x00000000u
#define RCC_USBCLKSOURCE_PLL 0x08000000u

#define RCC_CRS_SYNC_DIV1 0x00000000u
#define RCC_CRS_SYNC_SOURCE_GPIO 0x00000000u
#define RCC_CRS_SYNC_SOURCE_LSE 0x10000000u
#define RCC_CRS_SYNC_SOURCE_USB 0x20000000u
#define RCC_CRS_SYNC_POLARITY_RISING 0x00000000u
#define RCC_CRS_RELOADVALUE_DEFAULT 0x0000BB7Fu
#define RCC_CRS_ERRORLIMIT_DEFAULT 0x00000022u
#define RCC_CRS_HSI48CALIBRATION_DEFAULT 0x00000040u  // the middle of the G4's 7-bit trim range
#define __HAL_RCC_CRS_RELOADVALUE_CALCULATE(ftarget, fsync) (((ftarget) / (fsync)) - 1u)

struct RCC_PLLInitTypeDef {
    uint32_t PLLState;
    uint32_t PLLSource;
    uint32_t PLLM;
    uint32_t PLLN;
    uint32_t PLLP;
    uint32_t PLLQ;
    uint32_t PLLR;
};

struct RCC_OscInitTypeDef {
    uint32_t OscillatorType;
    uint32_t HSEState;
    uint32_t LSEState;
    uint32_t HSIState;
    uint32_t HSICalibrationValue;
    uint32_t LSIState;
    uint32_t HSI48State;
    RCC_PLLInitTypeDef PLL;
};

struct RCC_ClkInitTypeDef {
    uint32_t ClockType;
    uint32_t SYSCLKSource;
    uint32_t AHBCLKDivider;
    uint32_t APB1CLKDivider;
    uint32_t APB2CLKDivider;
};

struct RCC_PeriphCLKInitTypeDef {
    uint32_t PeriphClockSelection;
    uint32_t FdcanClockSelection;
    uint32_t UsbClockSelection;
};

struct RCC_CRSInitTypeDef {
    uint32_t Prescaler;
    uint32_t Source;
    uint32_t Polarity;
    uint32_t ReloadValue;
    uint32_t ErrorLimitValue;
    uint32_t HSI48CalibrationValue;
};

namespace fake {

constexpr uint32_t HSE_HZ = 8000000;  // the board's crystal
constexpr uint32_t HSI_HZ = 16000000;
constexpr uint32_t HSI48_HZ = 48000000;  // once the CRS has trimmed it

struct ErrorHandlerCalled {};

struct Rcc {
    // The board
    bool crystal_starts = true;
    std::map<std::string, HAL_StatusTypeDef> errors;  // HAL function name -> the status it returns instead
    std::vector<std::string> calls;     // every HAL call, by name, in order

    // As the firmware set it (power-up values otherwise)
    uint32_t voltage_scaling = PWR_REGULATOR_VOLTAGE_SCALE1;
    bool hse_on = false;
    bool hsi48_on = false;
    bool pll_on = false;
    RCC_PLLInitTypeDef pll = {};
    uint32_t sysclk_source = RCC_SYSCLKSOURCE_HSI;
    uint32_t ahb_divider = RCC_SYSCLK_DIV1;
    uint32_t apb1_divider = RCC_HCLK_DIV1;
    uint32_t apb2_divider = RCC_HCLK_DIV1;
    uint32_t flash_latency = FLASH_LATENCY_0;
    uint32_t fdcan_source = RCC_FDCANCLKSOURCE_HSE;
    uint32_t usb_source = RCC_USBCLKSOURCE_HSI48;
    bool crs_clock_on = false;
    bool crs_configured = false;  // only if its clock was on: otherwise its registers ignore the writes
    RCC_CRSInitTypeDef crs = {};
    uint32_t system_core_clock = HSI_HZ;  // CMSIS's SystemCoreClock, which the HAL updates and SysTick runs from
};
inline Rcc rcc;

inline HAL_StatusTypeDef rcc_call(const char* function) {
    rcc.calls.push_back(function);
    const auto error = rcc.errors.find(function);
    return error == rcc.errors.end() ? HAL_OK : error->second;
}

inline uint32_t ahb_divisor(uint32_t divider) {
    return divider == RCC_SYSCLK_DIV2 ? 2 : 1;
}

inline uint32_t apb_divisor(uint32_t divider) {
    return divider == RCC_HCLK_DIV4 ? 4 : divider == RCC_HCLK_DIV2 ? 2 : 1;
}

inline double pll_input_hz() {
    return (rcc.pll.PLLSource == RCC_PLLSOURCE_HSE ? HSE_HZ : HSI_HZ) / static_cast<double>(rcc.pll.PLLM);
}

inline double vco_hz() {
    return pll_input_hz() * rcc.pll.PLLN;
}

inline double pllr_hz() {
    return vco_hz() / rcc.pll.PLLR;
}

inline double pllq_hz() {
    return vco_hz() / rcc.pll.PLLQ;
}

inline double sysclk_hz() {
    switch (rcc.sysclk_source) {
        case RCC_SYSCLKSOURCE_PLLCLK:
            return pllr_hz();
        case RCC_SYSCLKSOURCE_HSE:
            return HSE_HZ;
    }
    return HSI_HZ;
}

inline double hclk_hz() {
    return sysclk_hz() / ahb_divisor(rcc.ahb_divider);
}

inline double pclk1_hz() {
    return hclk_hz() / apb_divisor(rcc.apb1_divider);
}

inline double pclk2_hz() {
    return hclk_hz() / apb_divisor(rcc.apb2_divider);
}

inline double fdcan_hz() {
    switch (rcc.fdcan_source) {
        case RCC_FDCANCLKSOURCE_PCLK1:
            return pclk1_hz();
        case RCC_FDCANCLKSOURCE_PLL:
            return pllq_hz();
    }
    return HSE_HZ;
}

// USB's 48 MHz: HSI48 only counts as accurate once the CRS trims it from the USB host's start-of-frame packets
inline double usb_hz() {
    return rcc.usb_source == RCC_USBCLKSOURCE_PLL ? pllq_hz() : (rcc.hsi48_on ? HSI48_HZ : 0);
}

// Everything in the clock setup that breaks the STM32G431's limits, empty if nothing does
inline std::vector<std::string> clock_problems() {
    std::vector<std::string> problems;
    const auto check = [&](bool ok, const char* problem) {
        if (!ok) {
            problems.push_back(problem);
        }
    };
    const bool boost = rcc.voltage_scaling == PWR_REGULATOR_VOLTAGE_SCALE1_BOOST;
    const bool range1 = boost || rcc.voltage_scaling == PWR_REGULATOR_VOLTAGE_SCALE1;
    const double sysclk = sysclk_hz();
    if (rcc.sysclk_source == RCC_SYSCLKSOURCE_PLLCLK || rcc.fdcan_source == RCC_FDCANCLKSOURCE_PLL ||
        rcc.usb_source == RCC_USBCLKSOURCE_PLL) {
        check(rcc.pll_on, "PLL used but off");
        check(rcc.pll.PLLSource != RCC_PLLSOURCE_HSE || rcc.hse_on, "PLL from HSE, which is off");
        check(rcc.pll.PLLM >= 1 && rcc.pll.PLLM <= 16, "PLLM out of 1-16");
        check(rcc.pll.PLLN >= 8 && rcc.pll.PLLN <= 127, "PLLN out of 8-127");
        check(pll_input_hz() >= 2.66e6 && pll_input_hz() <= 16e6, "PLL input out of 2.66-16 MHz");
        check(vco_hz() >= 96e6 && vco_hz() <= 344e6, "PLL VCO out of 96-344 MHz");
        check(pllr_hz() <= 170e6 && pllq_hz() <= 170e6, "a PLL output over 170 MHz");
    }
    check(sysclk <= (boost ? 170e6 : range1 ? 150e6 : 26e6), "SYSCLK too fast for the voltage range");
    // Flash wait states (RM0440 table 9): one per 34 MHz of HCLK in boost mode, 30 MHz in range 1 normal mode
    const double per_wait_state = boost ? 34e6 : range1 ? 30e6 : 12e6;
    const uint32_t needed = static_cast<uint32_t>((hclk_hz() - 1) / per_wait_state);
    check(rcc.flash_latency >= needed, "too few flash wait states for HCLK");
    check(pclk1_hz() <= 170e6 && pclk2_hz() <= 170e6, "an APB clock over 170 MHz");
    check(fdcan_hz() <= 170e6, "FDCAN clock over 170 MHz");
    if (rcc.usb_source == RCC_USBCLKSOURCE_HSI48) {
        check(rcc.hsi48_on, "USB from HSI48, which is off");
        check(rcc.crs_configured && rcc.crs.Source == RCC_CRS_SYNC_SOURCE_USB,
              "USB from HSI48 without the CRS trimming it from USB");
    }
    return problems;
}

}  // namespace fake

[[noreturn]] inline void Error_Handler() {
    fake::rcc.calls.push_back("Error_Handler");
    throw fake::ErrorHandlerCalled();
}

inline HAL_StatusTypeDef HAL_PWREx_ControlVoltageScaling(uint32_t VoltageScaling) {
    const HAL_StatusTypeDef error = fake::rcc_call("HAL_PWREx_ControlVoltageScaling");
    if (error != HAL_OK) {
        return error;
    }
    fake::rcc.voltage_scaling = VoltageScaling;
    return HAL_OK;
}

inline HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef* osc) {
    const HAL_StatusTypeDef error = fake::rcc_call("HAL_RCC_OscConfig");
    if (error != HAL_OK) {
        return error;
    }
    if ((osc->OscillatorType & RCC_OSCILLATORTYPE_HSE) != 0) {
        if (osc->HSEState == RCC_HSE_ON && !fake::rcc.crystal_starts) {
            return HAL_TIMEOUT;  // HSE_STARTUP_TIMEOUT, waiting for HSERDY
        }
        fake::rcc.hse_on = osc->HSEState == RCC_HSE_ON;
    }
    if ((osc->OscillatorType & RCC_OSCILLATORTYPE_HSI48) != 0) {
        fake::rcc.hsi48_on = osc->HSI48State == RCC_HSI48_ON;
    }
    if (osc->PLL.PLLState == RCC_PLL_ON) {
        if (osc->PLL.PLLSource == RCC_PLLSOURCE_HSE && !fake::rcc.hse_on) {
            return HAL_TIMEOUT;  // the PLL never locks
        }
        fake::rcc.pll = osc->PLL;
        fake::rcc.pll_on = true;
    } else if (osc->PLL.PLLState == RCC_PLL_OFF) {
        fake::rcc.pll_on = false;
    }
    return HAL_OK;
}

inline HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef* clk, uint32_t FLatency) {
    const HAL_StatusTypeDef error = fake::rcc_call("HAL_RCC_ClockConfig");
    if (error != HAL_OK) {
        return error;
    }
    fake::rcc.flash_latency = FLatency;
    if ((clk->ClockType & RCC_CLOCKTYPE_SYSCLK) != 0) {
        if ((clk->SYSCLKSource == RCC_SYSCLKSOURCE_PLLCLK && !fake::rcc.pll_on) ||
            (clk->SYSCLKSource == RCC_SYSCLKSOURCE_HSE && !fake::rcc.hse_on)) {
            return HAL_ERROR;  // the source isn't ready
        }
        fake::rcc.sysclk_source = clk->SYSCLKSource;
    }
    if ((clk->ClockType & RCC_CLOCKTYPE_HCLK) != 0) {
        fake::rcc.ahb_divider = clk->AHBCLKDivider;
    }
    if ((clk->ClockType & RCC_CLOCKTYPE_PCLK1) != 0) {
        fake::rcc.apb1_divider = clk->APB1CLKDivider;
    }
    if ((clk->ClockType & RCC_CLOCKTYPE_PCLK2) != 0) {
        fake::rcc.apb2_divider = clk->APB2CLKDivider;
    }
    fake::rcc.system_core_clock = static_cast<uint32_t>(fake::hclk_hz());
    return HAL_OK;
}

inline HAL_StatusTypeDef HAL_RCCEx_PeriphCLKConfig(RCC_PeriphCLKInitTypeDef* periph) {
    const HAL_StatusTypeDef error = fake::rcc_call("HAL_RCCEx_PeriphCLKConfig");
    if (error != HAL_OK) {
        return error;
    }
    if ((periph->PeriphClockSelection & RCC_PERIPHCLK_FDCAN) != 0) {
        fake::rcc.fdcan_source = periph->FdcanClockSelection;
    }
    if ((periph->PeriphClockSelection & RCC_PERIPHCLK_USB) != 0) {
        fake::rcc.usb_source = periph->UsbClockSelection;
    }
    return HAL_OK;
}

#define __HAL_RCC_CRS_CLK_ENABLE() (fake::rcc.crs_clock_on = true)

inline void HAL_RCCEx_CRSConfig(RCC_CRSInitTypeDef* crs) {
    fake::rcc_call("HAL_RCCEx_CRSConfig");
    if (fake::rcc.crs_clock_on) {
        fake::rcc.crs = *crs;
        fake::rcc.crs_configured = true;
    }
}
