// driver/i2c_master.h
// Native test fake of ESP-IDF's I2C master bus, to the ES8311 codec. i2c_new_master_bus() keeps its configuration in
// fake::i2c. As in the real driver, a port can only have one bus, and the ESP32-P4 has two (0 and 1)
#pragma once

#include <stddef.h>
#include <stdint.h>
#include "driver/gpio.h"
#include "esp_err.h"
#include "fake_idf.h"

typedef int i2c_port_t;
#define I2C_NUM_0 0
#define I2C_NUM_1 1

typedef enum { I2C_CLK_SRC_DEFAULT = 0, I2C_CLK_SRC_XTAL } i2c_clock_source_t;

struct fake_i2c_bus {};
typedef fake_i2c_bus* i2c_master_bus_handle_t;

typedef struct {
    i2c_port_t i2c_port;
    gpio_num_t sda_io_num;
    gpio_num_t scl_io_num;
    i2c_clock_source_t clk_source;
    uint8_t glitch_ignore_cnt;
    int intr_priority;
    size_t trans_queue_depth;
    struct {
        uint32_t enable_internal_pullup : 1;
        uint32_t allow_pd : 1;
    } flags;
} i2c_master_bus_config_t;

namespace fake {

struct I2c {
    fake_i2c_bus bus;
    bool made = false;
    i2c_master_bus_config_t config = {};
};
inline I2c i2c;

}  // namespace fake

inline esp_err_t i2c_new_master_bus(const i2c_master_bus_config_t* bus_config, i2c_master_bus_handle_t* ret_bus_handle) {
    const esp_err_t error = fake::idf_call("i2c_new_master_bus");
    if (error != ESP_OK) {
        return error;
    }
    if (bus_config->i2c_port < 0 || bus_config->i2c_port > I2C_NUM_1 || bus_config->sda_io_num < 0 ||
        bus_config->scl_io_num < 0 || bus_config->sda_io_num == bus_config->scl_io_num) {
        return ESP_ERR_INVALID_ARG;
    }
    if (fake::i2c.made) {
        return ESP_ERR_INVALID_STATE;
    }
    fake::i2c.made = true;
    fake::i2c.config = *bus_config;
    *ret_bus_handle = &fake::i2c.bus;
    return ESP_OK;
}
