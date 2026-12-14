// test_25_full_startup
// Tier 2: the whole device together, as main.cpp runs it. Tests 20 to 24 checked each device alone; this checks them
// sharing the firmware's main loop, and the PMM and the IMUs sharing I2C3.
// - main.cpp's INIT_STARTUP, step by step in its order, each timed: actuation::init_motor(), HMI::init_HMI(),
//   sensing::init_i2c3_bus(), pmm::init(), sensing::init_sensors(), sensing::battery_check()
// - RUN_MS of main.cpp's loop in WAIT: every pass services the motor, the screens and the PMM (main.cpp's _service());
//   every LOOP_TICK_MS tick runs main's per-tick checks (actuation::check_motor(), HMI::check_screens(),
//   pmm::get_last_error()) and WAIT's sensing::off_wall_power(). Each tick also reads the IMUs as compressions do
//   (sensing::read_sensors()), so the IMUs and the PMM's polling share I2C3 the way they do during CPR
// - no errors from any of them, still on the wall, and every tick's work done within its tick
// Nothing moves: the moteus holds still, as in WAIT.
// With run_bench.py --screen 1 or 2 (which builds with -D BENCH_SCREEN=<n>, see screens::use_only()), the firmware
// uses that screen alone, for running the device with one screen.
//
// Needs: everything, as assembled: the moteus on the CAN-FD port, both screens on the RS485 ports (powered from their
// USB-C power ports), the PMM35 on the PMM port with its battery and its wall supply plugged in, the buttons on their
// ports, the lasers on the Laser port. The frame still on the bench. With --screen, only that screen.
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

constexpr uint32_t LOOP_TICK_MS = 20;  // as main.cpp
constexpr uint32_t RUN_MS = 15000;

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
    RUN_TEST(test_main_loop_in_wait);
    UNITY_END();
    bench::end();
}


void loop() {}
