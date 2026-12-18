// test_25_full_startup
// Tier 2: the whole device together, as main.cpp runs it. Tests 20 to 24 checked each device alone; this checks them
// sharing the firmware's main loop, and the PMM and the IMUs sharing I2C3.
// - main.cpp's INIT_STARTUP, step by step in its order, each timed: actuation::init_motor(), HMI::init_HMI(),
//   sensing::init_i2c3_bus(), pmm::init(), sensing::init_sensors(), sensing::battery_check()
// - I2C3's clock once they've all run: SCL timed on the pin during a read of IMU U5, at most sensing.cpp's 50 kHz for
//   the 22k pull-ups' slow edges, and at least the PMM35's 10 kHz. test_11_i2c3_bus only works it out from TIMINGR,
//   which leaves out the edges
// - RUN_MS of main.cpp's loop in WAIT: every pass services the motor, the screens and the PMM (main.cpp's _service());
//   every LOOP_TICK_MS tick runs main's per-tick checks (actuation::check_motor(), HMI::check_screens(),
//   pmm::get_last_error()) and WAIT's sensing::off_wall_power(). Each tick also reads the IMUs as compressions do
//   (sensing::read_sensors()), so the IMUs and the PMM's polling share I2C3 the way they do during CPR. While
//   platformio.ini sets SKIP_IMUS (sensing.h), the firmware never touches the IMUs and I2C3 carries only the PMM's
//   traffic, apart from the SCL timing's one read of U5 above
// - no errors from any of them, still on the wall, and every tick's work done within its tick
// Nothing moves: the moteus holds still, as in WAIT.
// With run_bench.py --screen 1 or 2 (which builds with -D BENCH_SCREEN=<n>, see screens::use_only()), the firmware
// talks to that screen only, for when the other can't answer yet. Both stay plugged in: each screen carries one of
// the bus's two terminators.
//
// Needs: everything, as assembled: the moteus on the CAN-FD port, both screens on the RS485 ports (powered from their
// USB-C power ports), the PMM35 on the PMM port with its battery and its wall supply plugged in, the buttons on their
// ports, the lasers on the Laser port. The main board standing vertical and still, its KiCad -Y edge up (as mounted in
// the device), within 20 degrees: init_sensors() levels the IMUs to gravity and fails otherwise (any pose while
// SKIP_IMUS is set). With --screen, still
// both screens plugged in.
#include <Arduino.h>
#include <unity.h>

#include "HMI.h"
#include "actuation.h"
#include "bench.h"
#include "motor.h"
#include "pmm.h"
#include "screens.h"
#include "sensing.h"

#if defined(BENCH_SCREEN) && BENCH_SCREEN != 1 && BENCH_SCREEN != 2
#error "BENCH_SCREEN (run_bench.py --screen) must be 1 or 2"
#endif

namespace {

constexpr uint32_t LOOP_TICK_MS = 50;  // as main.cpp
constexpr uint32_t RUN_MS = 15000;

// I2C3's clock, timed on SCL (see test_i2c3_clock)
constexpr float I2C3_MAX_HZ = 50000.0f;   // sensing.cpp's IMU_I2C_CLOCK_HZ, for the 22k pull-ups' slow edges
constexpr float SMBUS_MIN_HZ = 10000.0f;  // the PMM35's SMBus runs at 10 to 100 kHz (PMM35 Spec 3.5)
constexpr uint32_t SCL_BIT = 8;            // PC8, in GPIOC's registers
constexpr uint8_t IMU_U5_ADDRESS = 0x6B;
// OUT_TEMP_L: the temperature, gyro and accel outputs follow it. Reading them changes nothing
constexpr uint8_t IMU_OUTPUT_REGISTER = 0x20;
constexpr uint8_t TRACE_BYTES = 16;            // read from it: 9 SCL clocks each, plus 9 for the address
constexpr int MAX_SCL_RISES = 200;
constexpr int MIN_PERIODS_TIMED = 100;
constexpr uint32_t I2C_STEP_TIMEOUT_US = 10000;  // for the bus to free up, or a step of the read; a byte takes 200 us
// A period this much longer than the shortest one was held low, see _scl_hz()
constexpr float STRETCHED_PERIOD_RATIO = 1.5f;
constexpr uint32_t I2C_INTERRUPTS = I2C_CR1_TXIE | I2C_CR1_RXIE | I2C_CR1_ADDRIE | I2C_CR1_NACKIE | I2C_CR1_STOPIE |
                                    I2C_CR1_TCIE | I2C_CR1_ERRIE;

bool _started = false;

// main.cpp's _service(), less the status LED
void _service() {
    motor::update();
    HMI::update();
    pmm::update();
}

// Run one INIT_STARTUP step, timed
void _step(const char* name, ErrorCode (*step)()) {
    const uint32_t start_ms = millis();
    const ErrorCode error = step();
    char metric[48];
    snprintf(metric, sizeof(metric), "%s_ms", name);
    bench::metric(metric, millis() - start_ms, "ms");
    if (error != ErrorCode::NORMAL_OPERATION) {
        char message[96];
        snprintf(message, sizeof(message), "%s(): %s (see the console log)", name, error_name(error));
        TEST_FAIL_MESSAGE(message);
    }
}

// Wait for an I2C3 ISR flag. False on a NACK or once I2C_STEP_TIMEOUT_US has passed
bool _wait_i2c3(uint32_t flag) {
    const uint32_t timeout_cycles = SystemCoreClock / 1000000 * I2C_STEP_TIMEOUT_US;
    const uint32_t start = DWT->CYCCNT;
    while ((I2C3->ISR & flag) == 0) {
        if ((I2C3->ISR & I2C_ISR_NACKF) != 0 || DWT->CYCCNT - start > timeout_cycles) {
            return false;
        }
    }
    return true;
}

// Wait for I2C3 to be free: the PMM35 and the battery are bus masters too (pmm.h). False after I2C_STEP_TIMEOUT_US
bool _wait_i2c3_free() {
    const uint32_t timeout_cycles = SystemCoreClock / 1000000 * I2C_STEP_TIMEOUT_US;
    const uint32_t start = DWT->CYCCNT;
    while ((I2C3->ISR & I2C_ISR_BUSY) != 0) {
        if (DWT->CYCCNT - start > timeout_cycles) {
            return false;
        }
    }
    return true;
}

// Read TRACE_BYTES of IMU U5's outputs with I2C3's registers, as Wire would, recording the CPU cycle count at each SCL
// rise of the read part. GPIOC's IDR reads the pin in its I2C function too. The peripheral clocks the bytes out by
// itself, at the speed TIMINGR sets, and each byte is taken as soon as it's in, so it never holds SCL low. Wire's
// interrupts are off meanwhile, so its handler doesn't take the read. Returns the rises recorded, 0 if the read failed
int _trace_scl_rises(uint32_t (&rises)[MAX_SCL_RISES]) {
    const uint32_t cr1 = I2C3->CR1;
    I2C3->CR1 = cr1 & ~I2C_INTERRUPTS;
    I2C3->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF;
    int count = 0;
    bool ok = false;
    if (_wait_i2c3_free()) {
        I2C3->CR2 = (IMU_U5_ADDRESS << 1) | (1U << I2C_CR2_NBYTES_Pos) | I2C_CR2_START;
        ok = _wait_i2c3(I2C_ISR_TXIS);
        if (ok) {
            I2C3->TXDR = IMU_OUTPUT_REGISTER;
            ok = _wait_i2c3(I2C_ISR_TC);
        }
    }
    if (ok) {
        I2C3->CR2 = (IMU_U5_ADDRESS << 1) | I2C_CR2_RD_WRN |
                    (static_cast<uint32_t>(TRACE_BYTES) << I2C_CR2_NBYTES_Pos) | I2C_CR2_AUTOEND | I2C_CR2_START;
        const uint32_t mask = 1UL << SCL_BIT;
        const uint32_t timeout_cycles = SystemCoreClock / 1000000 * I2C_STEP_TIMEOUT_US;
        __disable_irq();
        const uint32_t start = DWT->CYCCNT;
        uint32_t last = GPIOC->IDR & mask;
        while ((I2C3->ISR & I2C_ISR_STOPF) == 0 && DWT->CYCCNT - start < timeout_cycles) {
            const uint32_t now = DWT->CYCCNT;
            const uint32_t level = GPIOC->IDR & mask;
            if (level != 0 && last == 0 && count < MAX_SCL_RISES) {
                rises[count++] = now;
            }
            last = level;
            if ((I2C3->ISR & I2C_ISR_RXNE) != 0) {
                (void)I2C3->RXDR;
            }
        }
        __enable_irq();
        ok = (I2C3->ISR & I2C_ISR_STOPF) != 0 && (I2C3->ISR & I2C_ISR_NACKF) == 0;
    }
    I2C3->ICR = I2C_ICR_STOPCF | I2C_ICR_NACKCF;
    I2C3->CR2 = 0;
    I2C3->CR1 = cr1;
    return ok ? count : 0;
}

// SCL's frequency from its rises: the mean period, leaving out any period over STRETCHED_PERIOD_RATIO times the
// shortest (SCL held low by the IMU or between bytes, which only slows the bus). periods_timed: how many went in.
// 0 if there are fewer than two rises
float _scl_hz(const uint32_t (&rises)[MAX_SCL_RISES], int count, int& periods_timed) {
    periods_timed = 0;
    if (count < 2 || count > MAX_SCL_RISES) {
        return 0.0f;
    }
    uint32_t shortest = UINT32_MAX;
    for (int i = 1; i < count; i++) {
        shortest = min(shortest, rises[i] - rises[i - 1]);
    }
    uint64_t sum = 0;
    for (int i = 1; i < count; i++) {
        const uint32_t period = rises[i] - rises[i - 1];
        if (period <= shortest * STRETCHED_PERIOD_RATIO) {
            sum += period;
            periods_timed++;
        }
    }
    if (periods_timed == 0 || sum == 0) {
        return 0.0f;
    }
    return static_cast<float>(SystemCoreClock) * periods_timed / static_cast<float>(sum);
}

}  // namespace


void test_init_startup() {
#ifdef BENCH_SCREEN
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, screens::use_only(BENCH_SCREEN),
                              "screens::use_only() refused run_bench.py --screen's screen");
    bench::info("screen %d alone (run_bench.py --screen %d)", BENCH_SCREEN, BENCH_SCREEN);
#endif
    _step("init_motor", actuation::init_motor);
    _step("init_hmi", HMI::init_HMI);
    _step("init_i2c3_bus", sensing::init_i2c3_bus);
    _step("pmm_init", [] { return pmm::init(sensing::get_i2c3_bus()); });
    _step("init_sensors", sensing::init_sensors);
    _step("battery_check", sensing::battery_check);
    _started = true;
}


// I2C3's clock after INIT_STARTUP, so after every module that uses the bus has set it up. TIMINGR gives an upper
// bound that leaves out the rise time (test_11_i2c3_bus): timing SCL on the pin includes it
void test_i2c3_clock() {
    if (!_started) {
        TEST_IGNORE_MESSAGE("INIT_STARTUP failed, see test_init_startup");
    }
    bench::metric("i2c3_timingr", I2C3->TIMINGR, "hex");
    uint32_t rises[MAX_SCL_RISES] = {};
    const int count = _trace_scl_rises(rises);
    TEST_ASSERT_TRUE_MESSAGE(count > 0, "the read of IMU U5 failed, or I2C3 stayed busy (see the console log)");
    int periods_timed = 0;
    const float scl_hz = _scl_hz(rises, count, periods_timed);
    bench::metric("scl_periods_timed", periods_timed, "count");
    bench::metric("scl_hz", scl_hz, "Hz");
    TEST_ASSERT_TRUE_MESSAGE(periods_timed >= MIN_PERIODS_TIMED, "too few SCL clocks timed");
    TEST_ASSERT_TRUE_MESSAGE(scl_hz <= I2C3_MAX_HZ, "I2C3 runs faster than 50 kHz: is I2C_TIMING_SM set?");
    TEST_ASSERT_TRUE_MESSAGE(scl_hz >= SMBUS_MIN_HZ, "I2C3 runs slower than the PMM35's 10 kHz");
}


void test_main_loop_in_wait() {
    if (!_started) {
        TEST_IGNORE_MESSAGE("INIT_STARTUP failed, see test_init_startup");
    }
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, HMI::clear_screen());  // WAIT's entry

    int ticks = 0;
    int errors = 0;
    int off_wall_ticks = 0;
    int overruns = 0;
    uint32_t max_work_us = 0;
    uint32_t max_service_us = 0;
    const char* first_error = nullptr;
    const char* first_error_from = nullptr;
    auto note = [&](const char* from, ErrorCode error) {
        if (error == ErrorCode::NORMAL_OPERATION) {
            return;
        }
        errors++;
        if (first_error == nullptr) {
            first_error = error_name(error);
            first_error_from = from;
        }
    };

    const uint32_t run_start_ms = millis();
    while (millis() - run_start_ms < RUN_MS) {
        const uint32_t tick_start_ms = millis();
        const uint32_t work_start = bench::cycles();
        _service();
        note("actuation::check_motor", actuation::check_motor());
        note("HMI::check_screens", HMI::check_screens());
        note("pmm::get_last_error", pmm::get_last_error());
        const auto [wall_error, off_wall] = sensing::off_wall_power();
        note("sensing::off_wall_power", wall_error);
        if (off_wall) {
            off_wall_ticks++;
        }
        note("sensing::read_sensors", sensing::read_sensors(ControlMode::COMPRESSIONS));
        const uint32_t work_us = static_cast<uint32_t>(bench::cycles_to_us(bench::cycles() - work_start));
        max_work_us = max(max_work_us, work_us);
        if (work_us >= LOOP_TICK_MS * 1000) {
            overruns++;
        }
        ticks++;
        // The rest of the tick, servicing as main.cpp does
        while (millis() - tick_start_ms < LOOP_TICK_MS) {
            const uint32_t service_start = bench::cycles();
            _service();
            max_service_us = max(max_service_us, static_cast<uint32_t>(bench::cycles_to_us(bench::cycles() - service_start)));
        }
    }

    bench::metric("ticks", ticks, "count");
    bench::metric("tick_errors", errors, "count");
    bench::metric("off_wall_ticks", off_wall_ticks, "count");
    bench::metric("tick_overruns", overruns, "count");
    bench::metric("max_tick_work_us", max_work_us, "us");
    bench::metric("max_service_us", max_service_us, "us");
    if (first_error != nullptr) {
        bench::info("first error: %s from %s", first_error, first_error_from);
    }
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, errors, "errors during the run (see the INFO line and the console log)");
    TEST_ASSERT_EQUAL_INT_MESSAGE(0, off_wall_ticks, "off the wall during the run: is the PMM's wall supply plugged in?");
}


void setup() {
    bench::begin("test_25_full_startup");
    UNITY_BEGIN();
    RUN_TEST(test_init_startup);
    RUN_TEST(test_i2c3_clock);
    RUN_TEST(test_main_loop_in_wait);
    UNITY_END();
    bench::end();
}


void loop() {}
