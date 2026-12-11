// test_07_pwm
// Tier 0 (MCU board and ST-LINK only): the alignment lasers' PWM, TIM15 channel 1 on PB14 (the MCU
// connector's pin 32), set up the way HMI.cpp does it, at its 25 kHz. The pin's own input register is sampled while the
// timer drives it, so no wiring or scope is needed: each rising and falling edge is timed with the core's cycle
// counter.
//
// On the main board PB14 also drives the lasers' switch (Q4) and its 10k pull-down (R30): keep the Laser port empty,
// or the lasers flash.
#include <Arduino.h>
#include <unity.h>

#include "bench.h"
#include "pins.h"

namespace {

constexpr uint32_t LASER_PWM_FREQUENCY_HZ = 25000;  // as HMI.cpp
constexpr uint32_t LASER_TIMER_CHANNEL = 1;         // TIM15_CH1, as HMI.cpp
constexpr int PERIODS = 200;
constexpr uint32_t PIN_MASK = 1UL << 14;            // PB14 in GPIOB's input register

HardwareTimer _timer(TIM15);

struct Measured {
    bool edges = false;  // saw PERIODS full periods
    float frequency_hz = 0.0f;
    float duty_pct = 0.0f;
};

// Wait for a level on PB14 with a cycle-count timeout. Returns the cycle count when it was seen, or 0 on timeout
inline uint32_t _wait_level(bool high, uint32_t deadline) {
    while (static_cast<int32_t>(deadline - DWT->CYCCNT) > 0) {
        if (((GPIOB->IDR & PIN_MASK) != 0) == high) {
            return DWT->CYCCNT;
        }
    }
    return 0;
}

Measured _measure() {
    Measured m;
    BENCH_SERIAL.flush();
    __disable_irq();  // keep the edge timing tight: nothing else runs for these ~8 ms
    const uint32_t deadline = DWT->CYCCNT + SystemCoreClock / 10;  // 100 ms
    uint64_t high_cycles = 0;
    uint32_t first_rise = 0;
    uint32_t last_rise = 0;
    first_rise = _wait_level(false, deadline) ? _wait_level(true, deadline) : 0;  // sync to a rising edge
    bool ok = first_rise != 0;
    if (ok) {
        uint32_t rise = first_rise;
        for (int i = 0; i < PERIODS && ok; i++) {
            const uint32_t fall = _wait_level(false, deadline);
            const uint32_t next_rise = fall ? _wait_level(true, deadline) : 0;
            ok = fall && next_rise;
            high_cycles += fall - rise;
            rise = next_rise;
        }
        last_rise = rise;
    }
    __enable_irq();
    if (!ok) {
        return m;
    }
    const float period_cycles = static_cast<float>(last_rise - first_rise) / PERIODS;
    m.edges = true;
    m.frequency_hz = static_cast<float>(SystemCoreClock) / period_cycles;
    m.duty_pct = 100.0f * static_cast<float>(high_cycles) / PERIODS / period_cycles;
    return m;
}

// The pin stays at `high` for 2 ms
bool _steady(bool high) {
    const uint32_t end = DWT->CYCCNT + SystemCoreClock / 500;
    while (static_cast<int32_t>(end - DWT->CYCCNT) > 0) {
        if (((GPIOB->IDR & PIN_MASK) != 0) != high) {
            return false;
        }
    }
    return true;
}

void _test_duty(uint32_t duty_pct) {
    _timer.setPWM(LASER_TIMER_CHANNEL, LASER_PWM_PIN, LASER_PWM_FREQUENCY_HZ, duty_pct);
    delay(2);
    const Measured m = _measure();
    char name[32];
    snprintf(name, sizeof(name), "pwm%lu_frequency_hz", (unsigned long)duty_pct);
    bench::metric(name, m.frequency_hz, "Hz");
    snprintf(name, sizeof(name), "pwm%lu_duty_pct", (unsigned long)duty_pct);
    bench::metric(name, m.duty_pct, "%");
    TEST_ASSERT_TRUE_MESSAGE(m.edges, "no PWM edges on PB14");
}

void _stop() {
    _timer.pause();
    pinMode(LASER_PIN, OUTPUT);
    digitalWrite(LASER_PIN, LOW);
}

}  // namespace


void test_pwm_25_percent() { _test_duty(25); }
void test_pwm_50_percent() { _test_duty(50); }
void test_pwm_75_percent() { _test_duty(75); }


// HMI.cpp runs the lasers at 100% (LASER_PWM_DUTY_PERCENT): the pin must stay high, with no glitches low
void test_pwm_100_percent_is_steady_high() {
    _timer.setPWM(LASER_TIMER_CHANNEL, LASER_PWM_PIN, LASER_PWM_FREQUENCY_HZ, 100);
    delay(2);
    const bool steady = _steady(true);
    bench::metric("pwm100_steady_high", steady ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(steady, "PB14 isn't steady high at 100% duty");
}


// HMI::disable_lasers(): the timer paused and the pin driven low
void test_disabled_is_steady_low() {
    _stop();
    delay(1);
    const bool steady = _steady(false);
    bench::metric("disabled_steady_low", steady ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(steady, "PB14 isn't steady low with the lasers off");
}


void setup() {
    bench::begin("test_07_pwm");
    UNITY_BEGIN();
    RUN_TEST(test_pwm_25_percent);
    RUN_TEST(test_pwm_50_percent);
    RUN_TEST(test_pwm_75_percent);
    RUN_TEST(test_pwm_100_percent_is_steady_high);
    RUN_TEST(test_disabled_is_steady_low);
    UNITY_END();
    _stop();
    bench::end();
}


void loop() {}
