// test_24_pmm
// Tier 2: the RRC PMM35 and its battery over SMBus (I2C3, through the PMM port), through pmm.cpp and
// sensing.cpp, as the firmware starts them: sensing::init_i2c3_bus(), then pmm::init(), then pmm::update() on every
// pass.
// - pmm::init() finds the PMM35 (ChargerSpecInfo()) and the battery (Voltage())
// - the polling fills in every PowerStatus value: on the wall, battery present, its charge, voltage and current, and
//   the PMM's Error() bits (none)
// - sensing::battery_check() passes: the battery is above sensing.cpp's 25.2 V
// - the operator unplugs the wall supply: sensing::off_wall_power() reports it (what takes main out of WAIT), and the
//   battery takes over. Then plugs it back in, and the PMM reports the wall again
// - pmm::get_last_error() stays clear throughout: no run of failed SMBus transactions
//
// Needs: the PMM35 on the PMM port, with its battery fitted and its wall supply plugged in. You'll be asked to unplug
// the wall supply and plug it back in.
#include <Arduino.h>
#include <unity.h>

#include "bench.h"
#include "pmm.h"
#include "sensing.h"

namespace {

constexpr uint32_t PROMPT_TIMEOUT_MS = 120000;
constexpr uint32_t STATUS_TIMEOUT_MS = 10000;  // the polling's first round of every value, with pmm.cpp's debounce
constexpr uint32_t WALL_CHANGE_TIMEOUT_MS = 15000;  // pmm.cpp's debounce, plus ~4 s for the PMM to switch back to the wall

bool _started = false;

bool _ask(const char* id, const char* question) {
    bool answer = false;
    if (!bench::prompt_yes_no(id, question, PROMPT_TIMEOUT_MS, answer)) {
        TEST_IGNORE_MESSAGE("nobody answered (run it with run_bench.py)");
    }
    return answer;
}

// Poll the PMM until done() or timeout_ms. Returns whether done() came true. Fails the test on a PMM failure
template <typename Done>
bool _poll_until(uint32_t timeout_ms, Done done) {
    const uint32_t start_ms = millis();
    while (millis() - start_ms < timeout_ms) {
        pmm::update();
        const ErrorCode error = pmm::get_last_error();
        TEST_ASSERT_EQUAL_STRING_MESSAGE("NORMAL_OPERATION", error_name(error), "pmm::get_last_error(): the PMM or "
                                         "battery stopped answering (see the console log)");
        if (done()) {
            return true;
        }
    }
    return false;
}

bool _all_values(const pmm::PowerStatus& s) {
    return s.wall_connected && s.battery_present && s.soc_pct && s.battery_v && s.battery_ma && s.errors;
}

void _require_pmm() {
    if (!_started) {
        TEST_IGNORE_MESSAGE("no PMM, see test_init");
    }
}

}  // namespace


void test_init() {
    TEST_ASSERT_EQUAL(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus());
    const uint32_t start_ms = millis();
    const ErrorCode error = pmm::init(sensing::get_i2c3_bus());
    bench::metric("init_ms", millis() - start_ms, "ms");
    TEST_ASSERT_EQUAL_STRING_MESSAGE("NORMAL_OPERATION", error_name(error), "pmm::init(): the PMM35 or its battery "
                                     "didn't answer (see the console log): the PMM port, the battery, the PMM's power");
    _started = true;
}


void test_status_on_wall() {
    _require_pmm();
    const bool complete = _poll_until(STATUS_TIMEOUT_MS, [] { return _all_values(pmm::get_status()); });
    const pmm::PowerStatus s = pmm::get_status();
    bench::metric("ready", pmm::ready() ? 1 : 0, "bit");
    bench::metric("wall_connected", s.wall_connected.value_or(false) ? 1 : 0, "bit");
    bench::metric("battery_present", s.battery_present.value_or(false) ? 1 : 0, "bit");
    if (s.battery_v) bench::metric("battery_v", *s.battery_v, "V");
    if (s.soc_pct) bench::metric("soc_pct", *s.soc_pct, "%");
    if (s.battery_ma) bench::metric("battery_ma_on_wall", *s.battery_ma, "mA");
    if (s.errors) bench::metric("pmm_errors", *s.errors, "hex");
    TEST_ASSERT_TRUE_MESSAGE(complete, "not every PowerStatus value came in (see the METRIC lines for which did)");
    TEST_ASSERT_TRUE_MESSAGE(pmm::ready(), "pmm::ready() is false");
    TEST_ASSERT_TRUE_MESSAGE(*s.wall_connected, "the PMM says it's off the wall: is its wall supply plugged in?");
    TEST_ASSERT_TRUE_MESSAGE(*s.battery_present, "the PMM says there's no battery");
}


void test_battery_check() {
    _require_pmm();
    const ErrorCode error = sensing::battery_check();
    bench::metric("battery_check_ok", error == ErrorCode::NORMAL_OPERATION ? 1 : 0, "bit");
    TEST_ASSERT_EQUAL_STRING_MESSAGE("NORMAL_OPERATION", error_name(error),
                                     "sensing::battery_check(): ERROR_LOW_BATTERY means charge it first");
}


void test_unplug_wall() {
    _require_pmm();
    if (!_ask("unplug_wall", "Unplug the PMM's wall supply now. Is it unplugged?")) {
        TEST_FAIL_MESSAGE("the wall supply wasn't unplugged");
    }
    const uint32_t start_ms = millis();
    const bool off_wall = _poll_until(WALL_CHANGE_TIMEOUT_MS, [] {
        const auto [error, off] = sensing::off_wall_power();
        return error == ErrorCode::NORMAL_OPERATION && off;
    });
    // Give the battery current a fresh reading
    _poll_until(2000, [] { return false; });
    const pmm::PowerStatus s = pmm::get_status();
    bench::metric("off_wall_seen", off_wall ? 1 : 0, "bit");
    bench::metric("off_wall_seen_after_ms", millis() - start_ms, "ms");
    if (s.battery_ma) bench::metric("battery_ma_off_wall", *s.battery_ma, "mA");
    TEST_ASSERT_TRUE_MESSAGE(off_wall, "sensing::off_wall_power() never reported off the wall");
}


void test_replug_wall() {
    _require_pmm();
    if (!_ask("replug_wall", "Plug the PMM's wall supply back in now. Is it plugged in?")) {
        TEST_FAIL_MESSAGE("the wall supply wasn't plugged back in");
    }
    const uint32_t start_ms = millis();
    const bool on_wall = _poll_until(WALL_CHANGE_TIMEOUT_MS, [] {
        return pmm::get_status().wall_connected.value_or(false);
    });
    bench::metric("on_wall_seen", on_wall ? 1 : 0, "bit");
    bench::metric("on_wall_seen_after_ms", millis() - start_ms, "ms");
    TEST_ASSERT_TRUE_MESSAGE(on_wall, "the PMM never reported the wall supply again");
}


void setup() {
    bench::begin("test_24_pmm");
    UNITY_BEGIN();
    RUN_TEST(test_init);
    RUN_TEST(test_status_on_wall);
    RUN_TEST(test_battery_check);
    RUN_TEST(test_unplug_wall);
    RUN_TEST(test_replug_wall);
    UNITY_END();
    bench::end();
}


void loop() {}
