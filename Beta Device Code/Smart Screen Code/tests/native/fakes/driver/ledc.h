// driver/ledc.h
// Native test fake of ESP-IDF's LEDC PWM driver, which dims the LCD's backlight. It keeps each timer's and channel's
// configuration. As in the real driver, a new duty set with ledc_set_duty() only reaches the pin at
// ledc_update_duty(), and setting a duty before the channel is configured fails. fake::pin_low_fraction() says how much
// of the time a pin's PWM is low, after output_invert: on this board the backlight is lit while its pin is low
#pragma once

#include <stdint.h>
#include "esp_err.h"
#include "fake_idf.h"

typedef enum { LEDC_LOW_SPEED_MODE = 0, LEDC_SPEED_MODE_MAX } ledc_mode_t;
typedef enum { LEDC_TIMER_0 = 0, LEDC_TIMER_1, LEDC_TIMER_2, LEDC_TIMER_3, LEDC_TIMER_MAX } ledc_timer_t;
typedef enum {
    LEDC_CHANNEL_0 = 0,
    LEDC_CHANNEL_1,
    LEDC_CHANNEL_2,
    LEDC_CHANNEL_3,
    LEDC_CHANNEL_4,
    LEDC_CHANNEL_5,
    LEDC_CHANNEL_6,
    LEDC_CHANNEL_7,
    LEDC_CHANNEL_MAX
} ledc_channel_t;
typedef enum { LEDC_TIMER_1_BIT = 1, LEDC_TIMER_8_BIT = 8, LEDC_TIMER_10_BIT = 10, LEDC_TIMER_13_BIT = 13 }
    ledc_timer_bit_t;
typedef enum { LEDC_AUTO_CLK = 0 } ledc_clk_cfg_t;
typedef enum { LEDC_INTR_DISABLE = 0, LEDC_INTR_FADE_END } ledc_intr_type_t;

typedef struct {
    ledc_mode_t speed_mode;
    ledc_timer_bit_t duty_resolution;
    ledc_timer_t timer_num;
    uint32_t freq_hz;
    ledc_clk_cfg_t clk_cfg;
    bool deconfigure;
} ledc_timer_config_t;

typedef struct {
    int gpio_num;
    ledc_mode_t speed_mode;
    ledc_channel_t channel;
    ledc_intr_type_t intr_type;
    ledc_timer_t timer_sel;
    uint32_t duty;
    int hpoint;
    struct {
        unsigned int output_invert : 1;
    } flags;
} ledc_channel_config_t;

namespace fake {

struct Ledc {
    bool timer_configured[LEDC_TIMER_MAX] = {};
    ledc_timer_config_t timers[LEDC_TIMER_MAX] = {};
    bool channel_configured[LEDC_CHANNEL_MAX] = {};
    ledc_channel_config_t channels[LEDC_CHANNEL_MAX] = {};
    uint32_t duty_set[LEDC_CHANNEL_MAX] = {};  // by ledc_set_duty(), not yet on the pin
    uint32_t duty[LEDC_CHANNEL_MAX] = {};      // on the pin
};
inline Ledc ledc;

// How much of the time (0 to 1) gpio is low, if a configured LEDC channel drives it, -1 if none does
inline double pin_low_fraction(int gpio) {
    for (int channel = 0; channel < LEDC_CHANNEL_MAX; channel++) {
        const ledc_channel_config_t& config = ledc.channels[channel];
        if (!ledc.channel_configured[channel] || config.gpio_num != gpio) {
            continue;
        }
        if (!ledc.timer_configured[config.timer_sel]) {
            return config.flags.output_invert ? 0.0 : 1.0;  // no clock: the output stays at its idle level, low
        }
        const double high = static_cast<double>(ledc.duty[channel]) / (1u << ledc.timers[config.timer_sel].duty_resolution);
        return config.flags.output_invert ? high : 1.0 - high;
    }
    return -1;
}

}  // namespace fake

inline esp_err_t ledc_timer_config(const ledc_timer_config_t* timer_conf) {
    const esp_err_t error = fake::idf_call("ledc_timer_config");
    if (error != ESP_OK) {
        return error;
    }
    if (timer_conf->speed_mode != LEDC_LOW_SPEED_MODE || timer_conf->timer_num >= LEDC_TIMER_MAX ||
        timer_conf->freq_hz == 0) {
        return ESP_ERR_INVALID_ARG;
    }
    fake::ledc.timer_configured[timer_conf->timer_num] = true;
    fake::ledc.timers[timer_conf->timer_num] = *timer_conf;
    return ESP_OK;
}

inline esp_err_t ledc_channel_config(const ledc_channel_config_t* ledc_conf) {
    const esp_err_t error = fake::idf_call("ledc_channel_config");
    if (error != ESP_OK) {
        return error;
    }
    if (ledc_conf->speed_mode != LEDC_LOW_SPEED_MODE || ledc_conf->channel >= LEDC_CHANNEL_MAX ||
        ledc_conf->timer_sel >= LEDC_TIMER_MAX || ledc_conf->gpio_num < 0) {
        return ESP_ERR_INVALID_ARG;
    }
    fake::ledc.channel_configured[ledc_conf->channel] = true;
    fake::ledc.channels[ledc_conf->channel] = *ledc_conf;
    fake::ledc.duty_set[ledc_conf->channel] = ledc_conf->duty;
    fake::ledc.duty[ledc_conf->channel] = ledc_conf->duty;
    return ESP_OK;
}

inline esp_err_t ledc_set_duty(ledc_mode_t speed_mode, ledc_channel_t channel, uint32_t duty) {
    const esp_err_t error = fake::idf_call("ledc_set_duty");
    if (error != ESP_OK) {
        return error;
    }
    if (speed_mode != LEDC_LOW_SPEED_MODE || channel >= LEDC_CHANNEL_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!fake::ledc.channel_configured[channel]) {
        return ESP_ERR_INVALID_STATE;
    }
    fake::ledc.duty_set[channel] = duty;
    return ESP_OK;
}

inline esp_err_t ledc_update_duty(ledc_mode_t speed_mode, ledc_channel_t channel) {
    const esp_err_t error = fake::idf_call("ledc_update_duty");
    if (error != ESP_OK) {
        return error;
    }
    if (speed_mode != LEDC_LOW_SPEED_MODE || channel >= LEDC_CHANNEL_MAX) {
        return ESP_ERR_INVALID_ARG;
    }
    if (!fake::ledc.channel_configured[channel]) {
        return ESP_ERR_INVALID_STATE;
    }
    fake::ledc.duty[channel] = fake::ledc.duty_set[channel];
    return ESP_OK;
}
