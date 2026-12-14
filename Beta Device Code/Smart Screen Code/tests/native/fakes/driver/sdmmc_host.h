// driver/sdmmc_host.h
// Native test fake of ESP-IDF's SDMMC host types, with the fields board.cpp and the defaults set. The defaults are the
// real ones for the ESP32-P4 (sdmmc_default_configs.h): the host on slot 1 at 20 MHz, and slot 0's IO MUX pins
#pragma once

#include <stdint.h>
#include "driver/gpio.h"
#include "sd_pwr_ctrl_by_on_chip_ldo.h"

#define SDMMC_HOST_SLOT_0 0
#define SDMMC_HOST_SLOT_1 1
#define SDMMC_FREQ_DEFAULT 20000
#define SDMMC_FREQ_HIGHSPEED 40000
#define SDMMC_HOST_FLAG_1BIT (1 << 0)
#define SDMMC_HOST_FLAG_4BIT (1 << 1)
#define SDMMC_HOST_FLAG_8BIT (1 << 2)
#define SDMMC_HOST_FLAG_DDR (1 << 4)
#define SDMMC_HOST_FLAG_DEINIT_ARG (1 << 5)
#define SDMMC_SLOT_NO_CD GPIO_NUM_NC
#define SDMMC_SLOT_NO_WP GPIO_NUM_NC
#define SDMMC_SLOT_WIDTH_DEFAULT 0

typedef struct {
    uint32_t flags;
    int slot;
    int max_freq_khz;
    float io_voltage;
    sd_pwr_ctrl_handle_t pwr_ctrl_handle;
} sdmmc_host_t;

#define SDMMC_HOST_DEFAULT()                                                                                        \
    {                                                                                                               \
        .flags = SDMMC_HOST_FLAG_8BIT | SDMMC_HOST_FLAG_4BIT | SDMMC_HOST_FLAG_1BIT | SDMMC_HOST_FLAG_DDR |          \
                 SDMMC_HOST_FLAG_DEINIT_ARG,                                                                        \
        .slot = SDMMC_HOST_SLOT_1, .max_freq_khz = SDMMC_FREQ_DEFAULT, .io_voltage = 3.3f, .pwr_ctrl_handle = NULL, \
    }

typedef struct {
    gpio_num_t clk;
    gpio_num_t cmd;
    gpio_num_t d0;
    gpio_num_t d1;
    gpio_num_t d2;
    gpio_num_t d3;
    gpio_num_t d4;
    gpio_num_t d5;
    gpio_num_t d6;
    gpio_num_t d7;
    gpio_num_t cd;
    gpio_num_t wp;
    uint8_t width;
    uint32_t flags;
} sdmmc_slot_config_t;

#define SDMMC_SLOT_CONFIG_DEFAULT()                                                                                 \
    {                                                                                                               \
        .clk = GPIO_NUM_43, .cmd = GPIO_NUM_44, .d0 = GPIO_NUM_39, .d1 = GPIO_NUM_40, .d2 = GPIO_NUM_41,            \
        .d3 = GPIO_NUM_42, .d4 = GPIO_NUM_45, .d5 = GPIO_NUM_46, .d6 = GPIO_NUM_47, .d7 = GPIO_NUM_48,              \
        .cd = SDMMC_SLOT_NO_CD, .wp = SDMMC_SLOT_NO_WP, .width = SDMMC_SLOT_WIDTH_DEFAULT, .flags = 0,              \
    }

typedef struct {
    int capacity;     // sectors
    int sector_size;  // bytes
} sdmmc_csd_t;

typedef struct {
    char name[8];
} sdmmc_cid_t;

typedef struct {
    sdmmc_cid_t cid;
    sdmmc_csd_t csd;
} sdmmc_card_t;
