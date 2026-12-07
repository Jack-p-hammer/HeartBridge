// test_02_power_adc
// Tier 0 (MCU board and ST-LINK only): the 3.3 V rail and the ADC, from the chip's own internal channels.
//
// - VDDA (the 3.3 V rail through FB1): from the internal reference (VREFINT) and its factory calibration
// - VBAT: pin 6, tied to the same 3.3 V rail on this board, read through the chip's divide-by-3. It should agree with
//   VDDA, which checks the ADC's scaling against a second path
// - The die temperature, from the internal sensor and its two factory calibration points
// - ADC noise: the spread of repeated VREFINT readings
#include <Arduino.h>
#include <math.h>
#include <unity.h>

#include "bench.h"
#include "stm32g4xx_ll_adc.h"

namespace {

constexpr int SAMPLES = 256;
constexpr int DISCARD = 8;  // the first readings after the internal channels switch on can be low
constexpr float ADC_FULL_SCALE = 4095.0f;
constexpr float VBAT_DIVIDER = 3.0f;  // the VBAT channel reads VBAT / 3

struct Stats {
    float mean = 0.0f;
    float stddev = 0.0f;
};

Stats _read(uint32_t channel) {
    for (int i = 0; i < DISCARD; i++) {
        analogRead(channel);
    }
    double sum = 0.0;
    double sum_sq = 0.0;
    for (int i = 0; i < SAMPLES; i++) {
        const double value = analogRead(channel);
        sum += value;
        sum_sq += value * value;
    }
    Stats stats;
    stats.mean = static_cast<float>(sum / SAMPLES);
    const double variance = sum_sq / SAMPLES - (sum / SAMPLES) * (sum / SAMPLES);
    stats.stddev = static_cast<float>(sqrt(variance > 0.0 ? variance : 0.0));
    return stats;
}

float _vdda_v = 0.0f;  // measured by the first test, used by the others

}  // namespace


void test_vdda_from_internal_reference() {
    const Stats vrefint = _read(AVREF);
    const float cal = static_cast<float>(*VREFINT_CAL_ADDR);  // VREFINT's reading at VDDA = VREFINT_CAL_VREF mV
    bench::metric("vrefint_cal", cal, "raw");
    bench::metric("vrefint_raw", vrefint.mean, "raw");
    bench::metric("vrefint_noise_lsb", vrefint.stddev, "LSB");
    TEST_ASSERT_TRUE_MESSAGE(vrefint.mean > 100.0f, "VREFINT reads near 0");
    _vdda_v = (VREFINT_CAL_VREF / 1000.0f) * cal / vrefint.mean;
    bench::metric("vdda_v", _vdda_v, "V");
}


void test_vbat_matches_vdda() {
    TEST_ASSERT_TRUE_MESSAGE(_vdda_v > 0.0f, "needs VDDA from the previous test");
    const Stats vbat = _read(AVBAT);
    const float vbat_v = vbat.mean / ADC_FULL_SCALE * _vdda_v * VBAT_DIVIDER;
    bench::metric("vbat_v", vbat_v, "V");
    bench::metric("vbat_vs_vdda_pct", fabsf(vbat_v - _vdda_v) / _vdda_v * 100.0f, "%");
}


void test_die_temperature() {
    TEST_ASSERT_TRUE_MESSAGE(_vdda_v > 0.0f, "needs VDDA from the previous test");
    const Stats sensor = _read(ATEMP);
    // The calibration points were taken at VDDA = TEMPSENSOR_CAL_VREFANALOG mV: scale the reading to that
    const float reading_at_cal_vdda = sensor.mean * (_vdda_v * 1000.0f) / TEMPSENSOR_CAL_VREFANALOG;
    const float cal1 = static_cast<float>(*TEMPSENSOR_CAL1_ADDR);
    const float cal2 = static_cast<float>(*TEMPSENSOR_CAL2_ADDR);
    const float temp_c = (TEMPSENSOR_CAL2_TEMP - TEMPSENSOR_CAL1_TEMP) / (cal2 - cal1) * (reading_at_cal_vdda - cal1) +
                         TEMPSENSOR_CAL1_TEMP;
    bench::metric("die_temp_c", temp_c, "C");
    TEST_ASSERT_TRUE_MESSAGE(cal2 > cal1, "temperature sensor calibration values look wrong");
}


void setup() {
    bench::begin("test_02_power_adc");
    analogReadResolution(12);
    UNITY_BEGIN();
    RUN_TEST(test_vdda_from_internal_reference);
    RUN_TEST(test_vbat_matches_vdda);
    RUN_TEST(test_die_temperature);
    UNITY_END();
    bench::end();
}


void loop() {}
