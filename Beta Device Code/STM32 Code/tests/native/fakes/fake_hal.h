// fake_hal.h
// Native test fake of the STM32 HAL and CMSIS registers src/ touches directly (the real core's Arduino.h brings them
// in): FDCAN1's setup (motor.cpp), GPIO alternate functions, and USART2's DE bits (screens.cpp). See Arduino.h.
// The clock setup (system_clock.cpp) is in fake_rcc.h
#pragma once

#include <cstdint>

typedef enum {
    HAL_OK = 0x00,
    HAL_ERROR = 0x01,
    HAL_BUSY = 0x02,
    HAL_TIMEOUT = 0x03,
} HAL_StatusTypeDef;

#define DISABLE 0u
#define ENABLE 1u

// --- GPIO ---
struct GPIO_TypeDef {
    int port;
};
inline GPIO_TypeDef fake_gpiod{3};
#define GPIOD (&fake_gpiod)

struct GPIO_InitTypeDef {
    uint32_t Pin;
    uint32_t Mode;
    uint32_t Pull;
    uint32_t Speed;
    uint32_t Alternate;
};

#define GPIO_PIN_0 0x0001u
#define GPIO_PIN_1 0x0002u
#define GPIO_MODE_AF_PP 0x02u
#define GPIO_NOPULL 0x00u
#define GPIO_SPEED_FREQ_VERY_HIGH 0x03u
#define GPIO_AF7_USART2 0x07u
#define GPIO_AF9_FDCAN1 0x09u

#define __HAL_RCC_GPIOD_CLK_ENABLE() ((void)0)
#define __HAL_RCC_FDCAN_CLK_ENABLE() ((void)0)

// --- FDCAN ---
struct FDCAN_GlobalTypeDef {
    int number;
};
inline FDCAN_GlobalTypeDef fake_fdcan1{1};
#define FDCAN1 (&fake_fdcan1)

struct FDCAN_InitTypeDef {
    uint32_t ClockDivider;
    uint32_t FrameFormat;
    uint32_t Mode;
    uint32_t AutoRetransmission;
    uint32_t TransmitPause;
    uint32_t ProtocolException;
    uint32_t NominalPrescaler;
    uint32_t NominalSyncJumpWidth;
    uint32_t NominalTimeSeg1;
    uint32_t NominalTimeSeg2;
    uint32_t DataPrescaler;
    uint32_t DataSyncJumpWidth;
    uint32_t DataTimeSeg1;
    uint32_t DataTimeSeg2;
    uint32_t StdFiltersNbr;
    uint32_t ExtFiltersNbr;
    uint32_t TxFifoQueueMode;
};

typedef enum {
    HAL_FDCAN_STATE_RESET = 0x00U,
    HAL_FDCAN_STATE_READY = 0x01U,
    HAL_FDCAN_STATE_BUSY = 0x02U,
    HAL_FDCAN_STATE_ERROR = 0x03U
} HAL_FDCAN_StateTypeDef;

struct FDCAN_HandleTypeDef {
    FDCAN_GlobalTypeDef* Instance;
    FDCAN_InitTypeDef Init;
    HAL_FDCAN_StateTypeDef State;  // as the HAL: READY once initialized, BUSY once started
};

#define FDCAN_CLOCK_DIV1 0x0u
#define FDCAN_FRAME_FD_BRS 0x300u
#define FDCAN_MODE_NORMAL 0x0u
#define FDCAN_ACCEPT_IN_RX_FIFO0 0x0u
#define FDCAN_REJECT_REMOTE 0x1u
#define FDCAN_TX_FIFO_OPERATION 0x0u

namespace fake {
// What motor.cpp's FDCAN1 setup did, and what each HAL call returns
struct Fdcan {
    HAL_StatusTypeDef init_status = HAL_OK;
    HAL_StatusTypeDef filter_status = HAL_OK;
    HAL_StatusTypeDef tdc_config_status = HAL_OK;
    HAL_StatusTypeDef tdc_enable_status = HAL_OK;
    HAL_StatusTypeDef start_status = HAL_OK;
    GPIO_InitTypeDef gpio = {};
    bool gpio_initialized = false;
    FDCAN_InitTypeDef init = {};
    bool initialized = false;
    uint32_t tdc_offset = 0;
    bool tdc_enabled = false;
    bool started = false;
};
inline Fdcan fdcan;
}  // namespace fake

inline void HAL_GPIO_Init(GPIO_TypeDef* port, GPIO_InitTypeDef* init) {
    (void)port;
    fake::fdcan.gpio = *init;
    fake::fdcan.gpio_initialized = true;
}

inline HAL_StatusTypeDef HAL_FDCAN_Init(FDCAN_HandleTypeDef* handle) {
    fake::fdcan.init = handle->Init;
    fake::fdcan.initialized = fake::fdcan.init_status == HAL_OK;
    handle->State = fake::fdcan.initialized ? HAL_FDCAN_STATE_READY : HAL_FDCAN_STATE_ERROR;
    return fake::fdcan.init_status;
}

inline HAL_StatusTypeDef HAL_FDCAN_ConfigGlobalFilter(FDCAN_HandleTypeDef* handle, uint32_t non_matching_std,
                                                      uint32_t non_matching_ext, uint32_t reject_remote_std,
                                                      uint32_t reject_remote_ext) {
    (void)handle;
    (void)non_matching_std;
    (void)non_matching_ext;
    (void)reject_remote_std;
    (void)reject_remote_ext;
    return fake::fdcan.filter_status;
}

inline HAL_StatusTypeDef HAL_FDCAN_ConfigTxDelayCompensation(FDCAN_HandleTypeDef* handle, uint32_t offset,
                                                             uint32_t filter_window) {
    (void)handle;
    (void)filter_window;
    fake::fdcan.tdc_offset = offset;
    return fake::fdcan.tdc_config_status;
}

inline HAL_StatusTypeDef HAL_FDCAN_EnableTxDelayCompensation(FDCAN_HandleTypeDef* handle) {
    (void)handle;
    fake::fdcan.tdc_enabled = fake::fdcan.tdc_enable_status == HAL_OK;
    return fake::fdcan.tdc_enable_status;
}

inline HAL_StatusTypeDef HAL_FDCAN_Start(FDCAN_HandleTypeDef* handle) {
    if (handle->State != HAL_FDCAN_STATE_READY) {
        return HAL_ERROR;  // as the HAL: only an initialized, stopped FDCAN starts
    }
    fake::fdcan.started = fake::fdcan.start_status == HAL_OK;
    if (fake::fdcan.started) {
        handle->State = HAL_FDCAN_STATE_BUSY;
    }
    return fake::fdcan.start_status;
}

inline HAL_FDCAN_StateTypeDef HAL_FDCAN_GetState(const FDCAN_HandleTypeDef* handle) {
    return handle->State;
}

// --- USART2's control registers, for the hardware DE setup ---
struct USART_TypeDef {
    uint32_t CR1;
    uint32_t CR3;
};
inline USART_TypeDef fake_usart2{};
#define USART2 (&fake_usart2)

#define USART_CR1_UE (1u << 0)
#define USART_CR1_DEDT_Pos 16u
#define USART_CR1_DEAT_Pos 21u
#define USART_CR3_DEM (1u << 14)

#include "fake_rcc.h"
