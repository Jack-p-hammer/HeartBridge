// test_07_main
// Tier 2 (the state machine on whole-module fakes): main.cpp, the CPR machine's state machine, with actuation, HMI,
// sensing and motor faked whole (with_main.h). Ported from the Pi's test_main.py. Dropped with the hardware: the
// pigpio daemon, pygame's event pump, and the log files (the beta device only prints). The fake clock moves 1 ms per
// pass of main's loop, so a tick is 50 ms
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include "with_main.h"

using fake::Result;

namespace {

constexpr uint32_t TICK_MS = 50;

std::optional<ErrorCode> run_ticks(uint32_t ticks) {
    return run_main_ms(ticks * TICK_MS);
}

void assert_states(const std::vector<std::string>& expected) {
    const std::vector<std::string> states = states_entered();
    std::string actual;
    for (const std::string& state : states) {
        actual += state + " ";
    }
    TEST_ASSERT_EQUAL_MESSAGE(expected.size(), states.size(), actual.c_str());
    for (size_t i = 0; i < expected.size(); i++) {
        TEST_ASSERT_EQUAL_STRING_MESSAGE(expected[i].c_str(), states[i].c_str(), actual.c_str());
    }
}

// The states entered start with these
void assert_states_start(const std::vector<std::string>& expected) {
    const std::vector<std::string> states = states_entered();
    std::string actual;
    for (const std::string& state : states) {
        actual += state + " ";
    }
    TEST_ASSERT_TRUE_MESSAGE(states.size() >= expected.size(), actual.c_str());
    for (size_t i = 0; i < expected.size(); i++) {
        TEST_ASSERT_EQUAL_STRING_MESSAGE(expected[i].c_str(), states[i].c_str(), actual.c_str());
    }
}

std::string last_state() {
    const std::vector<std::string> states = states_entered();
    return states.empty() ? "" : states.back();
}

// Power-up to the start of UNFOLD_CUT_CLOTHES: INIT_STARTUP, WAIT (off the wall), STARTUP
const std::vector<std::string> TO_UNFOLD = {"INIT_STARTUP", "WAIT", "STARTUP", "UNFOLD_CUT_CLOTHES"};
// Then with Next pressed and zeroing finishing at once, to COMPRESSION
const std::vector<std::string> TO_COMPRESSION = {"INIT_STARTUP", "WAIT", "STARTUP", "UNFOLD_CUT_CLOTHES",
                                                 "ALIGNMENT", "KNEELING", "ZEROING", "COMPRESSION"};

// Pressed on its nth read only (counting from 1), otherwise not
std::function<Result()> pressed_on_read(int n) {
    auto reads = std::make_shared<int>(0);
    return [reads, n] { return Result{ErrorCode::NORMAL_OPERATION, ++*reads == n}; };
}

// Next pressed on its first 3 reads, through to COMPRESSION (UNFOLD_CUT_CLOTHES, ALIGNMENT, KNEELING), then not, so
// it doesn't resume from PAUSE
std::function<Result()> next_until_compression() {
    auto reads = std::make_shared<int>(0);
    return [reads] { return Result{ErrorCode::NORMAL_OPERATION, ++*reads <= 3}; };
}

// Returns error on its nth call only, otherwise success
std::function<ErrorCode()> error_on_call(int n, ErrorCode error) {
    auto calls = std::make_shared<int>(0);
    return [calls, n, error] { return ++*calls == n ? error : ErrorCode::NORMAL_OPERATION; };
}

bool entered(const std::string& call) {
    return call_index(call) >= 0;
}

// The draw_timer() seconds, with "run" where each run of compressions starts
std::vector<std::string> timer_events() {
    std::vector<std::string> events;
    for (const std::string& call : fake::modules.calls) {
        if (call == "HMI::set_image_audio(COMPRESSION)") {
            events.push_back("run");
        } else if (call.rfind("HMI::draw_timer(", 0) == 0) {
            events.push_back(call.substr(16, call.size() - 17));
        }
    }
    return events;
}

void assert_events_start(const std::vector<std::string>& expected, const std::vector<std::string>& events) {
    std::string actual;
    for (const std::string& event : events) {
        actual += event + " ";
    }
    TEST_ASSERT_TRUE_MESSAGE(events.size() >= expected.size(), actual.c_str());
    for (size_t i = 0; i < expected.size(); i++) {
        TEST_ASSERT_EQUAL_STRING_MESSAGE(expected[i].c_str(), events[i].c_str(), actual.c_str());
    }
}

}  // namespace

void setUp() {
    reset_fakes();
    reset_main_fakes();
}

void tearDown() {}

// --- Routing tables ---

void test_every_error_routes_to_abort_but_the_exceptions() {
    const ErrorCode all[] = {
#define X(name) ErrorCode::name,
        ERROR_CODE_LIST(X)
#undef X
        ErrorCode::NORMAL_OPERATION,
    };
    for (ErrorCode error : all) {
        std::optional<CPRState> expected = CPRState::ABORT;
        if (error == ErrorCode::ERROR_IMU_KNEEL_FAILURE) {
            expected = CPRState::KNEEL_FAILURE;
        } else if (error == ErrorCode::NORMAL_OPERATION || error == ErrorCode::ZEROING_FINISHED ||
                   error == ErrorCode::EXIT_UNKNOWN || error == ErrorCode::ERROR_UNKNOWN_IMAGE) {
            // Success, a result, and the fatal errors. An unrouted error that reaches the routing aborts anyway, see
            // test_main_an_error_without_a_route_aborts
            expected = std::nullopt;
        }
        const std::optional<CPRState> routed = _routed_state(error);
        TEST_ASSERT_EQUAL_MESSAGE(expected.has_value(), routed.has_value(), error_name(error));
        if (expected) {
            TEST_ASSERT_EQUAL_STRING_MESSAGE(state_name(*expected), state_name(*routed), error_name(error));
        }
    }
}

void test_fatal_errors_contains_expected_terminal_codes() {
    const ErrorCode all[] = {
#define X(name) ErrorCode::name,
        ERROR_CODE_LIST(X)
#undef X
        ErrorCode::NORMAL_OPERATION,
    };
    for (ErrorCode error : all) {
        const bool fatal = error == ErrorCode::EXIT_UNKNOWN || error == ErrorCode::ERROR_UNKNOWN_IMAGE;
        TEST_ASSERT_EQUAL_MESSAGE(fatal, _is_fatal(error), error_name(error));
        // Every error is either fatal or routed somewhere, except the non-errors
        if (error != ErrorCode::NORMAL_OPERATION && error != ErrorCode::ZEROING_FINISHED) {
            TEST_ASSERT_TRUE_MESSAGE(fatal || _routed_state(error).has_value(), error_name(error));
        }
    }
}

// --- Start-up ---

void test_main_starts_by_initializing_everything_in_order_then_waits() {
    fake::modules.off_wall_power = [] { return Result{ErrorCode::NORMAL_OPERATION, false}; };  // stays in WAIT
    TEST_ASSERT_FALSE(run_ticks(5).has_value());
    // I2C3, then the PMM before the IMUs (its init waits out the battery authentication with the bus quiet)
    const std::vector<std::string> init = {"actuation::init_motor", "HMI::init_HMI",    "sensing::init_i2c3_bus",
                                           "pmm::init",             "sensing::init_sensors", "sensing::battery_check"};
    TEST_ASSERT_TRUE(std::vector<std::string>(fake::modules.calls.begin(), fake::modules.calls.begin() + 6) == init);
    // The buttons' GPIO isn't set up yet in INIT_STARTUP, so they're only touched once WAIT starts
    TEST_ASSERT_EQUAL_STRING("HMI::disable_next_button", fake::modules.calls[6].c_str());
    assert_states({"INIT_STARTUP", "WAIT"});
}

void test_main_gives_the_pmm_sensings_i2c3_bus() {
    // The PMM port is wired to I2C3, which init_i2c3_bus() starts
    run_ticks(1);
    TEST_ASSERT_TRUE(fake::modules.pmm_bus == &sensing::get_i2c3_bus());
}

void test_main_routes_each_init_failure_to_abort() {
    const struct {
        std::function<ErrorCode()> fake::MainModules::*step;
        ErrorCode error;
        int calls_made;  // of the 6 init steps
    } failures[] = {
        {&fake::MainModules::init_motor, ErrorCode::ERROR_CAN_INIT_FAILED, 1},
        {&fake::MainModules::init_HMI, ErrorCode::ERROR_SCREEN2_NO_REPLY, 2},
        {&fake::MainModules::init_i2c3_bus, ErrorCode::INTERNAL_ERROR, 3},
        {&fake::MainModules::init_pmm, ErrorCode::ERROR_PMM_NO_REPLY, 4},
        {&fake::MainModules::init_sensors, ErrorCode::ERROR_IMU_MOVED, 5},
        {&fake::MainModules::battery_check, ErrorCode::ERROR_BATTERY_LOW, 6},
        {&fake::MainModules::battery_check, ErrorCode::ERROR_BATTERY_NO_REPLY, 6},
    };
    for (const auto& failure : failures) {
        setUp();
        const ErrorCode error = failure.error;
        fake::modules.*(failure.step) = [error] { return error; };

        TEST_ASSERT_FALSE(run_ticks(5).has_value());
        assert_states({"INIT_STARTUP", "ABORT"});
        const int init_calls = count_calls("actuation::init_motor") + count_calls("HMI::init_HMI") +
                               count_calls("sensing::init_i2c3_bus") + count_calls("pmm::init") +
                               count_calls("sensing::init_sensors") + count_calls("sensing::battery_check");
        TEST_ASSERT_EQUAL(failure.calls_made, init_calls);
        TEST_ASSERT_EQUAL(1, count_logs("WARNING", (std::string("Error occurred: ") + error_name(error) +
                                                    " in INIT_STARTUP, forcing state to ABORT").c_str()));
    }
}

// --- ABORT ---

void test_main_abort_retracts_shows_abort_and_lights_the_fault_led() {
    fake::modules.init_sensors = [] { return ErrorCode::ERROR_CAN_INIT_FAILED; };
    run_ticks(5);

    TEST_ASSERT_EQUAL(1, count_calls("actuation::abort_compressions"));
    TEST_ASSERT_EQUAL(1, count_calls("HMI::set_image_audio(ABORT)"));
    TEST_ASSERT_EQUAL(HIGH, fake::pin_levels[FAULT_LED_PIN]);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Abort state tripped"));
    // Retracting every tick from the one after INIT_STARTUP's failure (which doesn't wait out its tick)
    TEST_ASSERT_EQUAL(5, count_calls("actuation::retract_plunger"));
}

void test_main_abort_shows_the_error_that_caused_it() {
    for (const ErrorRoute& route : ERROR_STATE_MAP) {
        setUp();
        cascade(true, false);  // into COMPRESSION, and stays
        const ErrorCode error = route.error;
        fake::modules.check_motor = [error] { return fake::now_ms > 400 ? error : ErrorCode::NORMAL_OPERATION; };
        run_ticks(30);

        const std::string drawn = std::string("HMI::draw_error_code(") + error_name(error) + ", COMPRESSION)";
        const bool aborts = route.state == CPRState::ABORT;  // a kneel failure has its own screen, with no code
        TEST_ASSERT_EQUAL_MESSAGE(aborts ? 1 : 0, count_calls(drawn), error_name(error));
        if (aborts) {  // over the image, which would erase it
            TEST_ASSERT_TRUE_MESSAGE(call_index("HMI::set_image_audio(ABORT)") < call_index(drawn), error_name(error));
        }
    }
}

void test_main_abort_shows_the_state_the_error_happened_in() {
    // The same error from each state that calls something that can fail
    const struct {
        std::function<ErrorCode()> fake::MainModules::*step;
        const char* state;
    } cases[] = {{&fake::MainModules::init_motor, "INIT_STARTUP"}, {&fake::MainModules::clear_screen, "WAIT"},
                 {&fake::MainModules::check_hinges, "UNFOLD_CUT_CLOTHES"}, {&fake::MainModules::zeroing, "ZEROING"},
                 {&fake::MainModules::compressions, "COMPRESSION"}};
    for (const auto& test_case : cases) {
        setUp();
        cascade(true, false);
        fake::modules.*(test_case.step) = [] { return ErrorCode::ERROR_MOTOR_NO_REPLY; };
        run_ticks(30);
        const std::string drawn = std::string("HMI::draw_error_code(ERROR_MOTOR_NO_REPLY, ") + test_case.state + ")";
        TEST_ASSERT_EQUAL_MESSAGE(1, count_calls(drawn), test_case.state);
    }
}

void test_main_abort_shows_an_init_failure_and_an_unrouted_error() {
    fake::modules.battery_check = [] { return ErrorCode::ERROR_BATTERY_LOW; };
    run_ticks(5);
    TEST_ASSERT_EQUAL(1, count_calls("HMI::draw_error_code(ERROR_BATTERY_LOW, INIT_STARTUP)"));

    setUp();
    cascade(true, false);
    fake::modules.check_motor = [] {
        return fake::now_ms > 400 ? ErrorCode::ZEROING_FINISHED : ErrorCode::NORMAL_OPERATION;
    };
    run_ticks(30);
    TEST_ASSERT_EQUAL(1, count_calls("HMI::draw_error_code(ZEROING_FINISHED, COMPRESSION)"));
}

void test_main_abort_keeps_showing_the_first_error_after_later_ones() {
    // The abort image fails to queue once, and every retract fails: neither replaces the battery error
    fake::modules.battery_check = [] { return ErrorCode::ERROR_BATTERY_LOW; };
    auto images = error_on_call(1, ErrorCode::ERROR_SCREEN_QUEUE_FULL);
    fake::modules.set_image_audio = [images](HMI::Image, HMI::AudioPrompt) { return images(); };
    fake::modules.retract_plunger = [] { return Result{ErrorCode::ERROR_MOTOR_NO_REPLY, false}; };
    run_ticks(10);
    TEST_ASSERT_EQUAL(2, count_calls("HMI::set_image_audio(ABORT)"));  // setup ran again
    TEST_ASSERT_EQUAL(1, count_calls("HMI::draw_error_code(ERROR_BATTERY_LOW, INIT_STARTUP)"));
    for (const std::string& call : fake::modules.calls) {
        const bool drawn = call.rfind("HMI::draw_error_code(", 0) == 0;
        TEST_ASSERT_TRUE_MESSAGE(!drawn || call == "HMI::draw_error_code(ERROR_BATTERY_LOW, INIT_STARTUP)", call.c_str());
    }
}

void test_main_abort_error_code_failure_stays_in_abort_and_tries_again() {
    fake::modules.battery_check = [] { return ErrorCode::ERROR_BATTERY_LOW; };
    auto draws = error_on_call(1, ErrorCode::ERROR_SCREEN_QUEUE_FULL);
    fake::modules.draw_error_code = [draws](ErrorCode, CPRState) { return draws(); };
    TEST_ASSERT_FALSE(run_ticks(10).has_value());
    TEST_ASSERT_EQUAL_STRING("ABORT", last_state().c_str());
    TEST_ASSERT_EQUAL(2, count_calls("HMI::draw_error_code(ERROR_BATTERY_LOW, INIT_STARTUP)"));
    TEST_ASSERT_TRUE(count_calls("actuation::retract_plunger") > 5);
}

void test_main_abort_state_is_terminal() {
    fake::modules.init_motor = [] { return ErrorCode::ERROR_CAN_INIT_FAILED; };
    cascade();  // every button pressed, every read
    fake::modules.both_buttons_pressed = [] { return Result{ErrorCode::NORMAL_OPERATION, true}; };
    fake::modules.retract_plunger = [] { return Result{ErrorCode::NORMAL_OPERATION, true}; };  // home

    TEST_ASSERT_FALSE(run_ticks(100).has_value());
    assert_states({"INIT_STARTUP", "ABORT"});
}

void test_main_motor_screen_and_pmm_checks_are_skipped_in_init_startup_and_abort() {
    int checks = 0;
    int screen_checks = 0;
    int pmm_checks = 0;
    auto count_checks = [&] {
        fake::modules.check_motor = [&checks] {
            checks++;
            return ErrorCode::NORMAL_OPERATION;
        };
        fake::modules.check_screens = [&screen_checks] {
            screen_checks++;
            return ErrorCode::NORMAL_OPERATION;
        };
        fake::modules.pmm_last_error = [&pmm_checks] {
            pmm_checks++;
            return ErrorCode::NORMAL_OPERATION;
        };
    };
    count_checks();
    run_ticks(6);
    TEST_ASSERT_EQUAL(5, checks);  // every tick but INIT_STARTUP's
    TEST_ASSERT_EQUAL(5, screen_checks);
    TEST_ASSERT_EQUAL(5, pmm_checks);

    // Straight to ABORT: never checked
    setUp();
    checks = 0;
    screen_checks = 0;
    pmm_checks = 0;
    count_checks();
    fake::modules.init_motor = [] { return ErrorCode::ERROR_CAN_INIT_FAILED; };
    run_ticks(20);
    TEST_ASSERT_EQUAL(0, checks);
    TEST_ASSERT_EQUAL(0, screen_checks);
    TEST_ASSERT_EQUAL(0, pmm_checks);
}

void test_main_abort_keeps_retracting_every_tick_after_retract_failures() {
    fake::modules.init_motor = [] { return ErrorCode::ERROR_CAN_INIT_FAILED; };
    std::vector<uint32_t> retract_ms;
    fake::modules.retract_plunger = [&retract_ms] {
        retract_ms.push_back(fake::now_ms);
        return Result{ErrorCode::ERROR_MOTOR_NO_REPLY, false};
    };

    run_ticks(10);
    assert_states({"INIT_STARTUP", "ABORT"});
    TEST_ASSERT_EQUAL(1, count_calls("actuation::abort_compressions"));  // setup doesn't re-run
    TEST_ASSERT_EQUAL(10, retract_ms.size());
    for (size_t i = 1; i < retract_ms.size(); i++) {
        TEST_ASSERT_EQUAL_UINT32(TICK_MS, retract_ms[i] - retract_ms[i - 1]);  // the tick still waits
    }
}

void test_main_abort_setup_fatal_error_exits() {
    fake::modules.init_motor = [] { return ErrorCode::ERROR_CAN_INIT_FAILED; };
    fake::modules.set_image_audio = [](HMI::Image image, HMI::AudioPrompt) {
        return image == HMI::Image::ABORT ? ErrorCode::ERROR_UNKNOWN_IMAGE : ErrorCode::NORMAL_OPERATION;
    };
    const std::optional<ErrorCode> result = run_ticks(10);
    TEST_ASSERT_TRUE(result.has_value());
    TEST_ASSERT_ERROR(ErrorCode::ERROR_UNKNOWN_IMAGE, *result);
}

// --- Fatal errors ---

void test_main_exits_on_unknown_image() {
    cascade(true, false);  // into COMPRESSION, and stays
    fake::modules.check_screens = [] {
        return fake::now_ms > 400 ? ErrorCode::ERROR_UNKNOWN_IMAGE : ErrorCode::NORMAL_OPERATION;
    };
    const std::optional<ErrorCode> result = run_ticks(50);
    TEST_ASSERT_TRUE(result.has_value());
    TEST_ASSERT_ERROR(ErrorCode::ERROR_UNKNOWN_IMAGE, *result);
    TEST_ASSERT_FALSE(entered("HMI::set_image_audio(ABORT)"));  // not routed to ABORT
}

void test_setup_aborts_the_motor_on_a_fatal_error_then_halts_servicing_it() {
    fake::modules.check_screens = [] {
        return fake::now_ms > 100 ? ErrorCode::ERROR_UNKNOWN_IMAGE : ErrorCode::NORMAL_OPERATION;
    };
    fake::modules.stop_at_ms = 5000;
    try {
        setup();
    } catch (const StopMainLoop&) {
    }

    TEST_ASSERT_TRUE(fake::console_begun);
    TEST_ASSERT_EQUAL(1, count_logs("CRITICAL", "Fatal error: ERROR_UNKNOWN_IMAGE"));
    TEST_ASSERT_EQUAL(1, count_calls("actuation::abort_compressions"));
    TEST_ASSERT_EQUAL(1, count_logs("DEBUG", "Motor successfully aborted"));
    TEST_ASSERT_EQUAL(HIGH, fake::pin_levels[FAULT_LED_PIN]);
    TEST_ASSERT_EQUAL(LOW, fake::pin_levels[STATUS_LED_PIN]);
    TEST_ASSERT_EQUAL(OUTPUT, fake::pin_modes[STATUS_LED_PIN]);
    TEST_ASSERT_EQUAL(OUTPUT, fake::pin_modes[FAULT_LED_PIN]);
    // Halted servicing the motor until the stop: motor::update() ran the clock all the way
    TEST_ASSERT_EQUAL_UINT32(5000, fake::now_ms);
}

void test_setup_reports_a_failed_motor_abort() {
    fake::modules.check_screens = [] {
        return fake::now_ms > 100 ? ErrorCode::ERROR_UNKNOWN_IMAGE : ErrorCode::NORMAL_OPERATION;
    };
    fake::modules.abort_compressions = [] { return ErrorCode::ERROR_MOTOR_NO_REPLY; };
    fake::modules.stop_at_ms = 1000;
    try {
        setup();
    } catch (const StopMainLoop&) {
    }
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Motor abort failed"));
}

// --- Failures mid-run ---

void test_main_motor_screen_or_pmm_failure_routes_to_abort_from_any_state() {
    for (int source = 0; source < 3; source++) {
        setUp();
        cascade(true, false);  // into COMPRESSION, and stays
        if (source == 0) {
            fake::modules.check_motor = [] {
                return fake::now_ms > 400 ? ErrorCode::ERROR_MOTOR_NO_REPLY : ErrorCode::NORMAL_OPERATION;
            };
        } else if (source == 1) {
            fake::modules.check_screens = [] {
                return fake::now_ms > 400 ? ErrorCode::ERROR_SCREEN_QUEUE_FULL : ErrorCode::NORMAL_OPERATION;
            };
        } else {
            // The PMM stopped answering
            fake::modules.pmm_last_error = [] {
                return fake::now_ms > 400 ? ErrorCode::ERROR_PMM_NO_REPLY : ErrorCode::NORMAL_OPERATION;
            };
        }
        TEST_ASSERT_FALSE(run_ticks(30).has_value());
        std::vector<std::string> expected = TO_COMPRESSION;
        expected.push_back("ABORT");
        assert_states(expected);
    }
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "Error occurred: ERROR_PMM_NO_REPLY in COMPRESSION, forcing state to ABORT"));
}

void test_main_an_error_without_a_route_aborts() {
    // Not in ERROR_STATE_MAP and not fatal (ZEROING_FINISHED, outside ZEROING): aborts instead of being overwritten by
    // the next tick's checks
    cascade(true, false);  // into COMPRESSION, and stays
    fake::modules.compressions = [] {
        return fake::now_ms > 400 ? ErrorCode::ZEROING_FINISHED : ErrorCode::NORMAL_OPERATION;
    };
    TEST_ASSERT_FALSE(run_ticks(30).has_value());
    std::vector<std::string> expected = TO_COMPRESSION;
    expected.push_back("ABORT");
    assert_states(expected);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Error ZEROING_FINISHED has no route in ERROR_STATE_MAP, aborting"));
}

// --- WAIT ---

void test_main_wait_clears_screen_and_waits_on_the_wall_supply() {
    // On the wall (the PMM's wall flag unknown, then connected) until WAIT's 10th tick, then taken off it
    auto reads = std::make_shared<int>(0);
    fake::modules.off_wall_power = [reads] { return Result{ErrorCode::NORMAL_OPERATION, ++*reads >= 10}; };
    run_ticks(15);
    assert_states({"INIT_STARTUP", "WAIT", "STARTUP", "UNFOLD_CUT_CLOTHES"});
    TEST_ASSERT_EQUAL(10, *reads);  // read every WAIT tick, then no more
    TEST_ASSERT_EQUAL(1, count_calls("HMI::clear_screen"));
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Off the wall supply, starting"));
}

void test_main_wait_stays_while_on_the_wall_whatever_the_buttons_do() {
    fake::modules.off_wall_power = [] { return Result{ErrorCode::NORMAL_OPERATION, false}; };
    cascade();  // every button pressed, every read
    fake::modules.both_buttons_pressed = [] { return Result{ErrorCode::NORMAL_OPERATION, true}; };
    run_ticks(100);
    assert_states({"INIT_STARTUP", "WAIT"});
    // Only Next does anything here (the battery voltage)
    TEST_ASSERT_TRUE(entered("HMI::enable_next_button"));
    TEST_ASSERT_FALSE(entered("HMI::enable_pause_button"));
}

// The draw_voltage() calls, as drawn ("27.0", or "-" to erase)
std::vector<std::string> voltage_draws(int from = 0) {
    std::vector<std::string> draws;
    const std::string prefix = "HMI::draw_voltage(";
    for (size_t i = from; i < fake::modules.calls.size(); i++) {
        const std::string& call = fake::modules.calls[i];
        if (call.rfind(prefix, 0) == 0) {
            draws.push_back(call.substr(prefix.size(), call.size() - prefix.size() - 1));
        }
    }
    return draws;
}

void test_main_wait_next_toggles_the_battery_voltage() {
    // On the wall throughout. Next pressed on its 3rd, 6th and 10th reads (one a tick)
    fake::modules.off_wall_power = [] { return Result{ErrorCode::NORMAL_OPERATION, false}; };
    auto reads = std::make_shared<int>(0);
    fake::modules.next_button_pressed = [reads] {
        ++*reads;
        return Result{ErrorCode::NORMAL_OPERATION, *reads == 3 || *reads == 6 || *reads == 10};
    };
    auto battery_reads = std::make_shared<int>(0);
    fake::modules.get_battery_voltage = [battery_reads] {
        ++*battery_reads;
        return std::make_pair(ErrorCode::NORMAL_OPERATION, 27.04f);
    };
    run_ticks(12);

    assert_states({"INIT_STARTUP", "WAIT"});
    const std::vector<std::string> expected = {"27.0", "-", "27.0"};
    TEST_ASSERT_TRUE(voltage_draws() == expected);
    // Drawn on the black screen, never under it
    TEST_ASSERT_TRUE(call_index("HMI::clear_screen") < call_index("HMI::draw_voltage(27.0)"));
    // The battery is only read while it shows (or is about to): reads 3 to 5, then from read 10
    TEST_ASSERT_EQUAL(3 + 2, *battery_reads);
    TEST_ASSERT_EQUAL(2, count_logs("INFO", "Battery voltage shown: 27.0 V"));
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Battery voltage hidden"));
}

void test_main_wait_redraws_the_voltage_only_when_the_shown_tenth_changes() {
    fake::modules.off_wall_power = [] { return Result{ErrorCode::NORMAL_OPERATION, false}; };
    fake::modules.next_button_pressed = pressed_on_read(1);
    const float readings[] = {27.01f, 27.04f, 27.06f, 27.08f, 27.12f, 26.94f, 26.91f};
    auto battery_reads = std::make_shared<size_t>(0);
    fake::modules.get_battery_voltage = [battery_reads, readings] {
        const size_t i = std::min(*battery_reads, sizeof(readings) / sizeof(readings[0]) - 1);
        ++*battery_reads;
        return std::make_pair(ErrorCode::NORMAL_OPERATION, readings[i]);
    };
    run_ticks(12);
    const std::vector<std::string> expected = {"27.0", "27.1", "26.9"};
    TEST_ASSERT_TRUE(voltage_draws() == expected);
}

void test_main_wait_next_doesnt_wait_for_audio() {
    // WAIT has no prompt of its own: Next works from its first tick, even while the last prompt (e.g. PAUSE's, before
    // a reset) never finishes
    fake::modules.off_wall_power = [] { return Result{ErrorCode::NORMAL_OPERATION, false}; };
    fake::modules.audio_finished = [] { return false; };
    fake::modules.next_button_pressed = pressed_on_read(1);
    run_ticks(3);
    assert_states({"INIT_STARTUP", "WAIT"});
    TEST_ASSERT_TRUE(call_index("HMI::clear_screen") < call_index("HMI::enable_next_button"));
    const std::vector<std::string> expected = {"27.0"};
    TEST_ASSERT_TRUE(voltage_draws() == expected);
}

void test_main_wait_leaves_on_coming_off_the_wall_before_reading_next() {
    // Off the wall and Next pressed on the same tick: straight to STARTUP, nothing drawn
    cascade();
    run_ticks(3);
    assert_states_start({"INIT_STARTUP", "WAIT", "STARTUP"});
    TEST_ASSERT_TRUE(voltage_draws().empty());
}

void test_main_wait_entry_hides_the_voltage() {
    // WAIT 1 (on the wall until the voltage shows), through to PAUSE, dual press, RESET_DEVICE, then WAIT 2 (on the
    // wall). WAIT 2's clear erased WAIT 1's voltage, so its first Next shows it again rather than erasing it
    fake::modules.off_wall_power = [] {
        return Result{ErrorCode::NORMAL_OPERATION,
                      count_calls("HMI::clear_screen") == 1 && count_calls("HMI::draw_voltage(27.0)") == 1};
    };
    cascade();  // Next pressed every read
    fake::modules.both_buttons_pressed = [] { return Result{ErrorCode::NORMAL_OPERATION, true}; };
    fake::modules.retract_plunger = [] { return Result{ErrorCode::NORMAL_OPERATION, true}; };  // home
    run_ticks(30);

    assert_states_start({"INIT_STARTUP", "WAIT", "STARTUP", "UNFOLD_CUT_CLOTHES", "ALIGNMENT", "KNEELING",
                         "ZEROING", "COMPRESSION", "PAUSE", "RESET_DEVICE", "WAIT"});
    TEST_ASSERT_EQUAL_STRING("WAIT", last_state().c_str());
    const int second_clear = call_index("HMI::clear_screen", call_index("HMI::clear_screen") + 1);
    TEST_ASSERT_TRUE(second_clear >= 0);
    const std::vector<std::string> draws = voltage_draws(second_clear);
    TEST_ASSERT_TRUE(draws.size() >= 2);
    TEST_ASSERT_EQUAL_STRING("27.0", draws[0].c_str());
    TEST_ASSERT_EQUAL_STRING("-", draws[1].c_str());
}

void test_main_wait_voltage_failures_route_to_abort() {
    const struct {
        const char* name;
        std::function<void()> fail;
        ErrorCode error;
    } failures[] = {
        {"battery read",
         [] {
             fake::modules.get_battery_voltage = [] {
                 return std::make_pair(ErrorCode::ERROR_BATTERY_NO_REPLY, 0.0f);
             };
         },
         ErrorCode::ERROR_BATTERY_NO_REPLY},
        {"draw",
         [] {
             fake::modules.draw_voltage = [](std::optional<float> v) {
                 return v ? ErrorCode::ERROR_SCREEN_QUEUE_FULL : ErrorCode::NORMAL_OPERATION;
             };
         },
         ErrorCode::ERROR_SCREEN_QUEUE_FULL},
        {"erase",
         [] {
             fake::modules.draw_voltage = [](std::optional<float> v) {
                 return v ? ErrorCode::NORMAL_OPERATION : ErrorCode::ERROR_SCREEN_QUEUE_FULL;
             };
         },
         ErrorCode::ERROR_SCREEN_QUEUE_FULL},
        {"enable Next", [] { fake::modules.enable_next_button = [] { return ErrorCode::ERROR_SCREEN_QUEUE_FULL; }; },
         ErrorCode::ERROR_SCREEN_QUEUE_FULL},
    };
    for (const auto& failure : failures) {
        setUp();
        fake::modules.off_wall_power = [] { return Result{ErrorCode::NORMAL_OPERATION, false}; };
        cascade();  // Next pressed every read: shows, then erases
        failure.fail();
        run_ticks(10);
        assert_states({"INIT_STARTUP", "WAIT", "ABORT"});
        const std::string drawn = std::string("HMI::draw_error_code(") + error_name(failure.error) + ", WAIT)";
        TEST_ASSERT_EQUAL_MESSAGE(1, count_calls(drawn), failure.name);
    }
}

void test_main_wait_doesnt_wait_for_audio() {
    // STARTUP's prompt cuts off whatever was still playing
    fake::modules.audio_finished = [] { return false; };  // the last prompt never finishes
    run_ticks(3);
    assert_states_start({"INIT_STARTUP", "WAIT", "STARTUP"});
}

void test_main_wait_off_wall_error_routes_by_its_error() {
    fake::modules.off_wall_power = [] { return Result{ErrorCode::ERROR_PMM_NO_REPLY, true}; };
    run_ticks(5);
    assert_states({"INIT_STARTUP", "WAIT", "ABORT"});
}

void test_main_wait_clear_screen_failure_routes_to_abort() {
    fake::modules.clear_screen = [] { return ErrorCode::ERROR_SCREEN_QUEUE_FULL; };
    run_ticks(5);
    assert_states({"INIT_STARTUP", "WAIT", "ABORT"});
}

// --- The flow ---

void test_main_flows_through_every_state_to_compression_and_pause() {
    cascade();
    run_ticks(11);
    assert_states({"INIT_STARTUP", "WAIT", "STARTUP", "UNFOLD_CUT_CLOTHES", "ALIGNMENT", "KNEELING", "ZEROING",
                   "COMPRESSION", "PAUSE", "COMPRESSION", "PAUSE"});
}

void test_main_startup_waits_for_its_audio() {
    // STARTUP's prompt plays until 500 ms
    bool startup_playing = false;
    uint32_t unfold_ms = 0;
    fake::modules.audio_finished = [&startup_playing] { return !startup_playing || fake::now_ms >= 500; };
    fake::modules.set_image_audio = [&startup_playing, &unfold_ms](HMI::Image image, HMI::AudioPrompt) {
        startup_playing = startup_playing || image == HMI::Image::STARTUP;
        if (image == HMI::Image::UNFOLD_1) {
            unfold_ms = fake::now_ms;
        }
        return ErrorCode::NORMAL_OPERATION;
    };
    run_ticks(40);
    assert_states({"INIT_STARTUP", "WAIT", "STARTUP", "UNFOLD_CUT_CLOTHES"});
    TEST_ASSERT_TRUE(unfold_ms >= 500);
    TEST_ASSERT_TRUE(unfold_ms < 500 + 2 * TICK_MS);
}

void test_main_unfold_checks_the_hinges_on_next() {
    cascade(true, false, ErrorCode::NORMAL_OPERATION);
    run_ticks(5);
    TEST_ASSERT_EQUAL(1, count_calls("sensing::check_hinges"));
    TEST_ASSERT_TRUE(call_index("sensing::check_hinges") < call_index("HMI::set_image_audio(ALIGNMENT)"));

    setUp();
    cascade(true, false, ErrorCode::NORMAL_OPERATION);
    fake::modules.check_hinges = [] { return ErrorCode::ERROR_IMU_U5_NO_REPLY; };
    run_ticks(6);
    assert_states({"INIT_STARTUP", "WAIT", "STARTUP", "UNFOLD_CUT_CLOTHES", "ABORT"});
}

void test_main_unfold_animation_cycles_frames_without_restarting_audio() {
    // Into UNFOLD_CUT_CLOTHES at the start of the 4th tick, then 4 frames' time
    run_main_ms(3 * TICK_MS + 4 * 500 + 2 * TICK_MS);

    TEST_ASSERT_EQUAL(1, count_calls("HMI::set_image_audio(UNFOLD_1)"));
    std::vector<std::string> frames;
    for (const std::string& call : fake::modules.calls) {
        if (call.rfind("HMI::set_image(", 0) == 0) {
            frames.push_back(call);
        }
    }
    const std::vector<std::string> expected = {"HMI::set_image(UNFOLD_2)", "HMI::set_image(UNFOLD_3)",
                                               "HMI::set_image(UNFOLD_4)", "HMI::set_image(UNFOLD_1)"};
    TEST_ASSERT_TRUE(frames == expected);
}

void test_main_alignment_lasers_on_at_entry_and_off_on_next() {
    cascade(true, false, ErrorCode::NORMAL_OPERATION);
    run_ticks(8);
    const int on = call_index("HMI::enable_lasers");
    const int off = call_index("HMI::disable_lasers");
    TEST_ASSERT_TRUE(on >= 0 && off > on);
    TEST_ASSERT_TRUE(on < call_index("HMI::set_image_audio(ALIGNMENT)"));
    TEST_ASSERT_TRUE(off < call_index("HMI::set_image_audio(KNEELING)"));
    TEST_ASSERT_EQUAL(1, count_calls("HMI::enable_lasers"));
    TEST_ASSERT_EQUAL(1, count_calls("HMI::disable_lasers"));
}

void test_main_buttons_wait_for_audio_before_enabling() {
    // UNFOLD_CUT_CLOTHES, ALIGNMENT, KNEELING and KNEEL_FAILURE each enable Next only once their prompt has played
    bool audio_done = true;
    fake::modules.audio_finished = [&audio_done] { return audio_done; };
    fake::modules.set_image_audio = [&audio_done](HMI::Image image, HMI::AudioPrompt) {
        audio_done = image == HMI::Image::STARTUP;  // STARTUP's finishes at once, the rest don't
        return ErrorCode::NORMAL_OPERATION;
    };
    cascade(true, false);
    run_ticks(30);
    TEST_ASSERT_EQUAL_STRING("UNFOLD_CUT_CLOTHES", last_state().c_str());
    const int unfold = call_index("HMI::set_image_audio(UNFOLD_1)");
    TEST_ASSERT_EQUAL(-1, call_index("HMI::enable_next_button", unfold));
}

void test_main_every_state_change_disables_both_buttons() {
    cascade();
    run_ticks(11);
    const std::vector<std::string> states = states_entered();
    TEST_ASSERT_EQUAL(11, states.size());
    // Every entry but INIT_STARTUP's
    TEST_ASSERT_EQUAL(10, count_calls("HMI::disable_next_button"));
    TEST_ASSERT_EQUAL(10, count_calls("HMI::disable_pause_button"));
}

// --- ZEROING ---

void test_main_zeroing_stays_while_not_finished() {
    cascade(true, true, ErrorCode::NORMAL_OPERATION);
    run_ticks(20);
    TEST_ASSERT_EQUAL_STRING("ZEROING", last_state().c_str());
    TEST_ASSERT_EQUAL(1, count_calls("actuation::init_zeroing"));
    TEST_ASSERT_EQUAL(14, count_calls("actuation::zeroing"));  // every tick from the 7th
    TEST_ASSERT_TRUE(call_index("HMI::set_image_audio(ZEROING)") < call_index("actuation::init_zeroing"));
}

void test_main_zeroing_finished_zeroes_then_compresses() {
    cascade(true, false);
    run_ticks(8);
    assert_states(TO_COMPRESSION);
    TEST_ASSERT_EQUAL(1, count_calls("sensing::zero_position"));
    TEST_ASSERT_TRUE(call_index("sensing::zero_position") < call_index("actuation::init_compressions"));
}

void test_main_zeroing_failures_route_by_their_error() {
    const struct {
        std::function<ErrorCode()> fake::MainModules::*step;
        ErrorCode error;
        const char* state;
    } failures[] = {
        {&fake::MainModules::zeroing, ErrorCode::ERROR_ZEROING_TIMEOUT, "ABORT"},
        {&fake::MainModules::zeroing, ErrorCode::ERROR_IMU_U5_NO_REPLY, "ABORT"},
        {&fake::MainModules::zeroing, ErrorCode::ERROR_MOTOR_NO_REPLY, "ABORT"},
        {&fake::MainModules::zeroing, ErrorCode::ERROR_IMU_KNEEL_FAILURE, "KNEEL_FAILURE"},
        {&fake::MainModules::zero_position, ErrorCode::ERROR_MOTOR_NO_REPLY, "ABORT"},
        {&fake::MainModules::init_zeroing, ErrorCode::ERROR_MOTOR_BAD_TARGET, "ABORT"},
    };
    for (const auto& failure : failures) {
        setUp();
        cascade(true, false);
        const ErrorCode error = failure.error;
        fake::modules.*(failure.step) = [error] { return error; };
        run_ticks(8);
        std::vector<std::string> expected(TO_COMPRESSION.begin(), TO_COMPRESSION.end() - 1);
        expected.push_back(failure.state);
        assert_states_start(expected);  // KNEEL_FAILURE can move on to ALIGNMENT with Next held
    }
}

// --- COMPRESSION ---

void test_main_compression_to_pause_on_pause_button() {
    cascade(true, false);
    fake::modules.next_button_pressed = next_until_compression();
    fake::modules.pause_button_pressed = pressed_on_read(3);
    run_ticks(12);
    std::vector<std::string> expected = TO_COMPRESSION;
    expected.push_back("PAUSE");
    assert_states(expected);
    TEST_ASSERT_EQUAL(3, count_calls("actuation::compressions"));
}

void test_main_compression_does_not_pause_on_next_alone() {
    cascade(true, false);
    run_ticks(30);
    assert_states(TO_COMPRESSION);
    TEST_ASSERT_EQUAL(23, count_calls("actuation::compressions"));  // every tick from the 8th
}

void test_main_compression_pause_has_no_audio_lockout() {
    // Compression's prompt never finishes, and Pause still works straight away
    fake::modules.audio_finished = [] { return !entered("HMI::set_image_audio(COMPRESSION)"); };
    cascade(true, false);
    fake::modules.pause_button_pressed = pressed_on_read(1);
    run_ticks(12);
    std::vector<std::string> expected = TO_COMPRESSION;
    expected.push_back("PAUSE");
    assert_states(expected);
    // Pause turned on at entry, before the prompt starts
    const int compression = call_index("HMI::set_image_audio(COMPRESSION)");
    TEST_ASSERT_EQUAL_STRING("HMI::enable_pause_button", fake::modules.calls[compression - 1].c_str());
}

void test_main_compression_restarts_waveform_on_every_entry() {
    cascade();
    run_ticks(15);
    const std::vector<std::string> states = states_entered();
    const int entries = static_cast<int>(std::count(states.begin(), states.end(), "COMPRESSION"));
    TEST_ASSERT_TRUE(entries >= 3);
    TEST_ASSERT_EQUAL(entries, count_calls("actuation::init_compressions"));
}

void test_main_compression_failures_route_by_their_error() {
    const struct {
        ErrorCode error;
        const char* state;
    } failures[] = {
        {ErrorCode::ERROR_IMU_KNEEL_FAILURE, "KNEEL_FAILURE"},
        {ErrorCode::ERROR_IMU_U5_NO_REPLY, "ABORT"},
        {ErrorCode::ERROR_MOTOR_NO_REPLY, "ABORT"},
    };
    for (const auto& failure : failures) {
        setUp();
        cascade(true, false);
        fake::modules.compressions = error_on_call(2, failure.error);
        run_ticks(10);
        std::vector<std::string> expected = TO_COMPRESSION;
        expected.push_back(failure.state);
        assert_states_start(expected);
    }
}

// --- PAUSE ---

void test_main_pause_holds_at_zeroed_position_and_resumes_on_next() {
    cascade(true, false);
    fake::modules.pause_button_pressed = pressed_on_read(1);  // pauses, then never again
    run_ticks(10);
    std::vector<std::string> expected = TO_COMPRESSION;
    expected.insert(expected.end(), {"PAUSE", "COMPRESSION"});
    assert_states(expected);
    TEST_ASSERT_EQUAL(1, count_calls("actuation::pause_compressions"));
    TEST_ASSERT_FALSE(entered("actuation::abort_compressions"));
    TEST_ASSERT_EQUAL(1, count_logs("DEBUG", "Device Paused"));
    // The lasers were never turned on in PAUSE: only ALIGNMENT's
    TEST_ASSERT_EQUAL(1, count_calls("HMI::enable_lasers"));
}

void test_main_pause_does_not_resume_on_pause_alone() {
    cascade(true, true);  // Pause pressed on every read
    fake::modules.next_button_pressed = next_until_compression();
    run_ticks(30);
    std::vector<std::string> expected = TO_COMPRESSION;
    expected.push_back("PAUSE");
    assert_states(expected);
}

void test_main_pause_button_toggles_the_lasers() {
    cascade(true, false);
    fake::modules.next_button_pressed = next_until_compression();
    // Read 1 pauses (in COMPRESSION). In PAUSE, one read a tick: on, off, then on again two ticks later
    auto pause_reads = std::make_shared<int>(0);
    fake::modules.pause_button_pressed = [pause_reads] {
        ++*pause_reads;
        return Result{ErrorCode::NORMAL_OPERATION, *pause_reads == 1 || *pause_reads == 2 || *pause_reads == 3 ||
                                                       *pause_reads == 5};
    };
    run_ticks(20);

    std::vector<std::string> expected = TO_COMPRESSION;
    expected.push_back("PAUSE");
    assert_states(expected);  // never resumed by Pause
    std::vector<std::string> lasers;
    for (size_t i = call_index("HMI::set_image_audio(PAUSE)"); i < fake::modules.calls.size(); i++) {
        if (fake::modules.calls[i].find("_lasers") != std::string::npos) {
            lasers.push_back(fake::modules.calls[i]);
        }
    }
    const std::vector<std::string> toggles = {"HMI::enable_lasers", "HMI::disable_lasers", "HMI::enable_lasers"};
    TEST_ASSERT_TRUE(lasers == toggles);
    TEST_ASSERT_EQUAL(2, count_logs("INFO", "Lasers on"));
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Lasers off"));
}

void test_main_pause_laser_toggle_failure_routes_by_its_error() {
    const struct {
        std::function<ErrorCode()> fake::MainModules::*step;
        int failing_call;  // ALIGNMENT makes the first call to each
    } failures[] = {
        {&fake::MainModules::enable_lasers, 2},   // toggling on
        {&fake::MainModules::disable_lasers, 2},  // toggling off
    };
    for (const auto& failure : failures) {
        setUp();
        cascade(true, true);  // Pause pressed on every read, so it toggles every PAUSE tick
        fake::modules.next_button_pressed = next_until_compression();
        fake::modules.*(failure.step) = error_on_call(failure.failing_call, ErrorCode::ERROR_SCREEN_QUEUE_FULL);
        run_ticks(20);
        std::vector<std::string> expected = TO_COMPRESSION;
        expected.insert(expected.end(), {"PAUSE", "ABORT"});
        assert_states(expected);
    }
}

void test_main_pause_lasers_off_on_leaving_pause_by_any_route() {
    const struct {
        const char* exit;
        const char* next_state;
        const char* next_state_setup;  // the first call the next state's setup makes
    } routes[] = {
        {"next", "COMPRESSION", "HMI::set_image_audio(COMPRESSION)"},
        {"dual", "RESET_DEVICE", "actuation::abort_compressions"},
        {"error", "ABORT", "actuation::abort_compressions"},
    };
    for (const auto& route : routes) {
        setUp();
        const std::string exit = route.exit;
        cascade(true, false);
        // Pause: read 1 pauses, read 2 (PAUSE's first tick) turns the lasers on
        auto pause_reads = std::make_shared<int>(0);
        fake::modules.pause_button_pressed = [pause_reads] {
            ++*pause_reads;
            return Result{ErrorCode::NORMAL_OPERATION, *pause_reads <= 2};
        };
        // Then PAUSE's second tick leaves by this route
        auto next_reads = std::make_shared<int>(0);
        fake::modules.next_button_pressed = [next_reads, exit] {
            ++*next_reads;
            return Result{ErrorCode::NORMAL_OPERATION, *next_reads <= 3 || (exit == "next" && *next_reads == 5)};
        };
        auto both_reads = std::make_shared<int>(0);
        fake::modules.both_buttons_pressed = [both_reads, exit] {
            return Result{ErrorCode::NORMAL_OPERATION, ++*both_reads == 2 && exit == "dual"};
        };
        fake::modules.check_screens = [exit] {
            const bool fail = exit == "error" && count_calls("HMI::enable_lasers") >= 2;
            return fail ? ErrorCode::ERROR_SCREEN_QUEUE_FULL : ErrorCode::NORMAL_OPERATION;
        };
        run_ticks(14);

        std::vector<std::string> expected = TO_COMPRESSION;
        expected.insert(expected.end(), {"PAUSE", route.next_state});
        assert_states_start(expected);
        TEST_ASSERT_EQUAL_MESSAGE(2, count_calls("HMI::enable_lasers"), route.exit);  // ALIGNMENT's, then PAUSE's
        // Off once PAUSE is left, before the next state's setup
        int on = -1;
        for (size_t i = 0; i < fake::modules.calls.size(); i++) {
            if (fake::modules.calls[i] == "HMI::enable_lasers") {
                on = static_cast<int>(i);
            }
        }
        const int off = call_index("HMI::disable_lasers", on);
        TEST_ASSERT_TRUE_MESSAGE(off > on, route.exit);
        TEST_ASSERT_TRUE_MESSAGE(off < call_index(route.next_state_setup, on), route.exit);
    }
}

void test_main_pause_buttons_wait_for_audio() {
    // PAUSE's prompt never finishes, with both buttons pressed on every read
    fake::modules.audio_finished = [] { return !entered("HMI::set_image_audio(PAUSE)"); };
    cascade();
    run_ticks(30);
    std::vector<std::string> expected = TO_COMPRESSION;
    expected.push_back("PAUSE");
    assert_states(expected);
    const int pause = call_index("HMI::set_image_audio(PAUSE)");
    TEST_ASSERT_EQUAL(-1, call_index("HMI::enable_pause_button", pause));
    TEST_ASSERT_EQUAL(-1, call_index("HMI::enable_next_button", pause));
    // So the Pause press that paused can't toggle the lasers either
    TEST_ASSERT_EQUAL(-1, call_index("HMI::enable_lasers", pause));
}

void test_main_pause_entry_press_does_not_toggle_the_lasers() {
    // The audio is always finished, so PAUSE reads Pause on its first tick. The press that paused was released (read 1)
    // in COMPRESSION, and isn't seen again
    cascade(true, false);
    fake::modules.next_button_pressed = next_until_compression();
    fake::modules.pause_button_pressed = pressed_on_read(1);
    run_ticks(30);
    std::vector<std::string> expected = TO_COMPRESSION;
    expected.push_back("PAUSE");
    assert_states(expected);
    TEST_ASSERT_EQUAL(-1, call_index("HMI::enable_lasers", call_index("HMI::set_image_audio(PAUSE)")));
    // Pause's held state is forgotten on entering PAUSE, before its first read there
    const int disable = call_index("HMI::disable_pause_button", call_index("actuation::init_compressions"));
    TEST_ASSERT_TRUE(disable >= 0 && disable < call_index("actuation::pause_compressions"));
}

void test_main_pause_dual_press_resets_to_wait() {
    cascade();
    fake::modules.both_buttons_pressed = [] { return Result{ErrorCode::NORMAL_OPERATION, true}; };
    auto retracts = std::make_shared<int>(0);
    fake::modules.retract_plunger = [retracts] { return Result{ErrorCode::NORMAL_OPERATION, ++*retracts >= 3}; };
    run_ticks(15);

    std::vector<std::string> expected = TO_COMPRESSION;
    expected.insert(expected.end(), {"PAUSE", "RESET_DEVICE", "WAIT", "STARTUP"});
    assert_states_start(expected);
    TEST_ASSERT_EQUAL(1, count_calls("actuation::abort_compressions"));
    TEST_ASSERT_TRUE(count_calls("actuation::retract_plunger") >= 3);
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Next and Pause pressed together, resetting device"));
    // Dual press read first: neither single reader is read on that tick, so letting go can't resume or toggle the lasers
}

void test_main_reset_device_stays_until_the_plunger_is_home() {
    cascade();
    fake::modules.both_buttons_pressed = [] { return Result{ErrorCode::NORMAL_OPERATION, true}; };
    run_ticks(30);  // retract_plunger() never home by default
    TEST_ASSERT_EQUAL_STRING("RESET_DEVICE", last_state().c_str());
    TEST_ASSERT_EQUAL(1, count_calls("actuation::abort_compressions"));
}

void test_main_pause_failures_route_by_their_error() {
    const struct {
        ErrorCode error;
        const char* state;
    } failures[] = {
        {ErrorCode::ERROR_IMU_KNEEL_FAILURE, "KNEEL_FAILURE"},
        {ErrorCode::ERROR_IMU_U5_NO_REPLY, "ABORT"},
        {ErrorCode::ERROR_MOTOR_NO_REPLY, "ABORT"},
    };
    for (const auto& failure : failures) {
        setUp();
        cascade(true, true);
        fake::modules.pause_compressions = error_on_call(1, failure.error);
        run_ticks(12);
        std::vector<std::string> expected = TO_COMPRESSION;
        expected.insert(expected.end(), {"PAUSE", failure.state});
        assert_states_start(expected);
    }
}

// --- KNEEL_FAILURE ---

void test_main_kneel_failure_retracts_and_goes_to_alignment_on_next() {
    cascade(true, false);
    fake::modules.compressions = error_on_call(1, ErrorCode::ERROR_IMU_KNEEL_FAILURE);
    fake::modules.retract_plunger = [] { return Result{ErrorCode::NORMAL_OPERATION, true}; };  // home
    run_ticks(11);

    std::vector<std::string> expected = TO_COMPRESSION;
    expected.insert(expected.end(), {"KNEEL_FAILURE", "ALIGNMENT", "KNEELING"});
    assert_states_start(expected);
    // Retracted to the top, so the next zeroing starts there, rather than paused at the zeroed position
    TEST_ASSERT_EQUAL(1, count_calls("actuation::retract_plunger"));
    TEST_ASSERT_FALSE(entered("actuation::pause_compressions"));
    TEST_ASSERT_EQUAL(1, count_calls("HMI::set_image_audio(KNEEL_FAILURE)"));
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "Kneel failure tripped"));
}

void test_main_kneel_failure_waits_for_the_plunger_home_before_next() {
    cascade(true, false);  // Next held throughout
    fake::modules.compressions = error_on_call(1, ErrorCode::ERROR_IMU_KNEEL_FAILURE);
    auto retracts = std::make_shared<int>(0);
    fake::modules.retract_plunger = [retracts] { return Result{ErrorCode::NORMAL_OPERATION, ++*retracts >= 3}; };
    run_ticks(14);

    std::vector<std::string> expected = TO_COMPRESSION;
    expected.insert(expected.end(), {"KNEEL_FAILURE", "ALIGNMENT", "KNEELING"});
    assert_states_start(expected);
    // Retracted every tick until home on the 3rd, and only left then
    TEST_ASSERT_EQUAL(3, count_calls("actuation::retract_plunger"));
}

void test_main_kneel_failure_stays_without_next_and_has_no_ongoing_monitoring() {
    cascade(true, false);
    auto compressions = std::make_shared<int>(0);
    fake::modules.compressions = [compressions] {
        return ++*compressions == 1 ? ErrorCode::ERROR_IMU_KNEEL_FAILURE : ErrorCode::NORMAL_OPERATION;
    };
    fake::modules.retract_plunger = [] { return Result{ErrorCode::NORMAL_OPERATION, true}; };  // home
    // Next pressed through to COMPRESSION, then not
    auto next_reads = std::make_shared<int>(0);
    fake::modules.next_button_pressed = [next_reads] { return Result{ErrorCode::NORMAL_OPERATION, ++*next_reads <= 3}; };
    run_ticks(40);

    std::vector<std::string> expected = TO_COMPRESSION;
    expected.push_back("KNEEL_FAILURE");
    assert_states(expected);
    // retract_plunger() reads no sensors, and nothing else runs
    TEST_ASSERT_EQUAL(1, count_calls("actuation::compressions"));
    TEST_ASSERT_FALSE(entered("actuation::pause_compressions"));
}

void test_main_kneel_failure_retract_failure_routes_to_abort() {
    cascade(true, false);
    fake::modules.compressions = error_on_call(1, ErrorCode::ERROR_IMU_KNEEL_FAILURE);
    fake::modules.retract_plunger = [] { return Result{ErrorCode::ERROR_MOTOR_NO_REPLY, false}; };
    run_ticks(12);
    std::vector<std::string> expected = TO_COMPRESSION;
    expected.insert(expected.end(), {"KNEEL_FAILURE", "ABORT"});
    assert_states(expected);
}

// --- CPR timer ---

void test_main_cpr_timer_holds_while_paused_and_resumes_from_total() {
    cascade();
    // Each compressions tick takes a second; a pause takes 5 s, which mustn't count
    fake::modules.compressions = [] {
        fake::now_ms += 999;
        return ErrorCode::NORMAL_OPERATION;
    };
    fake::modules.pause_compressions = [] {
        fake::now_ms += 5000;
        return ErrorCode::NORMAL_OPERATION;
    };
    // Pressed on the 3rd compressions tick of each run. Next, held throughout, resumes on PAUSE's first tick
    auto reads = std::make_shared<int>(0);
    fake::modules.pause_button_pressed = [reads] { return Result{ErrorCode::NORMAL_OPERATION, ++*reads % 3 == 0}; };
    run_main_ms(30000);

    // Run 1: 3 ticks (0, 1, 2 s in), banking 3 s. Run 2 picks up from 3 s, not 0 and not 8
    assert_events_start({"run", "0", "1", "2", "run", "3", "4", "5", "run", "6"}, timer_events());
}

void test_main_cpr_timer_redraws_only_when_second_changes() {
    cascade(true, false);
    run_main_ms(7 * TICK_MS + 2500);  // COMPRESSION from the 8th tick, for about 2.4 s
    assert_events_start({"run", "0", "1", "2"}, timer_events());
    TEST_ASSERT_EQUAL(4, timer_events().size());
}

void test_main_cpr_timer_holds_through_kneel_failure_and_resumes_from_total() {
    cascade(true, false);
    auto compressions = std::make_shared<int>(0);
    fake::modules.compressions = [compressions] {
        fake::now_ms += 999;
        return ++*compressions == 3 ? ErrorCode::ERROR_IMU_KNEEL_FAILURE : ErrorCode::NORMAL_OPERATION;
    };
    // The retraction takes 5 s, which mustn't count
    fake::modules.retract_plunger = [] {
        fake::now_ms += 5000;
        return Result{ErrorCode::NORMAL_OPERATION, true};
    };
    run_main_ms(30000);

    // Run 1 draws 0 and 1, then its 3rd tick's kneel failure banks 3 s. Re-aligned and zeroed, run 2 picks up from 3 s
    std::vector<std::string> expected = TO_COMPRESSION;
    expected.insert(expected.end(), {"KNEEL_FAILURE", "ALIGNMENT", "KNEELING", "ZEROING", "COMPRESSION"});
    assert_states_start(expected);
    assert_events_start({"run", "0", "1", "run", "3", "4"}, timer_events());
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "CPR stopped by kneel failure at 3.0 s total"));
}

void test_main_reset_device_zeroes_cpr_timer() {
    cascade();
    fake::modules.compressions = [] {
        fake::now_ms += 999;
        return ErrorCode::NORMAL_OPERATION;
    };
    // Paused on the 2nd compressions tick, then the dual press resets; home straight away
    fake::modules.pause_button_pressed = pressed_on_read(2);
    auto both_reads = std::make_shared<int>(0);
    fake::modules.both_buttons_pressed = [both_reads] {
        ++*both_reads;
        return Result{ErrorCode::NORMAL_OPERATION, *both_reads == 1 || *both_reads == 2 || *both_reads == 3};
    };
    fake::modules.retract_plunger = [] { return Result{ErrorCode::NORMAL_OPERATION, true}; };
    run_main_ms(20000);

    std::vector<std::string> expected = TO_COMPRESSION;
    expected.insert(expected.end(), {"PAUSE", "RESET_DEVICE", "WAIT", "STARTUP", "UNFOLD_CUT_CLOTHES", "ALIGNMENT",
                                     "KNEELING", "ZEROING", "COMPRESSION"});
    assert_states_start(expected);
    assert_events_start({"run", "0", "1", "run", "0", "1"}, timer_events());
}

// --- Loop timing and the status LED ---

void test_main_waits_out_the_rest_of_each_tick() {
    cascade(true, true, ErrorCode::NORMAL_OPERATION);  // stays zeroing
    std::vector<uint32_t> zeroing_ms;
    fake::modules.zeroing = [&zeroing_ms] {
        zeroing_ms.push_back(fake::now_ms);
        return ErrorCode::NORMAL_OPERATION;
    };
    run_ticks(15);
    TEST_ASSERT_TRUE(zeroing_ms.size() > 5);
    for (size_t i = 1; i < zeroing_ms.size(); i++) {
        TEST_ASSERT_EQUAL_UINT32(TICK_MS, zeroing_ms[i] - zeroing_ms[i - 1]);
    }
}

void test_main_doesnt_wait_after_a_tick_that_overran() {
    cascade(true, true, ErrorCode::NORMAL_OPERATION);
    std::vector<uint32_t> zeroing_ms;
    fake::modules.zeroing = [&zeroing_ms] {
        zeroing_ms.push_back(fake::now_ms);
        fake::now_ms += TICK_MS + 10;  // a zeroing tick 10 ms longer than a tick
        return ErrorCode::NORMAL_OPERATION;
    };
    run_main_ms(30 * TICK_MS);  // through the startup states, then several zeroing ticks
    TEST_ASSERT_TRUE(zeroing_ms.size() > 5);
    for (size_t i = 1; i < zeroing_ms.size(); i++) {
        // The overrun plus one pass, no wait
        TEST_ASSERT_EQUAL_UINT32(TICK_MS + 10 + 1, zeroing_ms[i] - zeroing_ms[i - 1]);
    }
}

void test_main_tick_ends_after_its_most_services_if_the_clock_stops() {
    cascade(true, true, ErrorCode::NORMAL_OPERATION);  // stays zeroing
    std::vector<uint32_t> zeroing_services;
    fake::modules.zeroing = [&zeroing_services] {
        zeroing_services.push_back(fake::modules.services);
        fake::modules.ms_per_service = 0;  // millis() stuck from the first zeroing tick on
        if (zeroing_services.size() == 4) {
            fake::modules.stop_at_services = fake::modules.services + 1;
        }
        return ErrorCode::NORMAL_OPERATION;
    };
    run_ticks(30);
    TEST_ASSERT_EQUAL(4, zeroing_services.size());
    for (size_t i = 1; i < zeroing_services.size(); i++) {
        // The pass at the top of the tick, then SERVICE_POLLS waits of SERVICE_POLL_US: at least a tick in all
        TEST_ASSERT_EQUAL_UINT32(SERVICE_POLLS + 1, zeroing_services[i] - zeroing_services[i - 1]);
    }
    TEST_ASSERT_TRUE(SERVICE_POLLS * SERVICE_POLL_US >= TICK_MS * 1000);
}

void test_main_status_led_blinks_while_the_loop_runs() {
    run_main_ms(740);  // last pass at 739 ms
    TEST_ASSERT_EQUAL(HIGH, fake::pin_levels[STATUS_LED_PIN]);
    run_main_ms(500);  // last pass at 1239 ms
    TEST_ASSERT_EQUAL(LOW, fake::pin_levels[STATUS_LED_PIN]);
    run_main_ms(500);
    TEST_ASSERT_EQUAL(HIGH, fake::pin_levels[STATUS_LED_PIN]);
}

void test_main_motor_screens_and_pmm_are_serviced_on_every_pass() {
    // The fake motor::update() is the clock, so a tick of 50 ms is 50 passes: one per millisecond of the tick
    run_ticks(3);
    TEST_ASSERT_EQUAL_UINT32(3 * TICK_MS, fake::now_ms);
    // The PMM's polling too, on every pass (but the last, which stopped inside the fake motor::update())
    TEST_ASSERT_EQUAL(3 * TICK_MS - 1, fake::modules.pmm_updates);
    TEST_ASSERT_EQUAL_UINT32(50, LOOP_TICK_MS);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_every_error_routes_to_abort_but_the_exceptions);
    RUN_TEST(test_fatal_errors_contains_expected_terminal_codes);
    RUN_TEST(test_main_starts_by_initializing_everything_in_order_then_waits);
    RUN_TEST(test_main_gives_the_pmm_sensings_i2c3_bus);
    RUN_TEST(test_main_routes_each_init_failure_to_abort);
    RUN_TEST(test_main_abort_retracts_shows_abort_and_lights_the_fault_led);
    RUN_TEST(test_main_abort_shows_the_error_that_caused_it);
    RUN_TEST(test_main_abort_shows_the_state_the_error_happened_in);
    RUN_TEST(test_main_abort_shows_an_init_failure_and_an_unrouted_error);
    RUN_TEST(test_main_abort_keeps_showing_the_first_error_after_later_ones);
    RUN_TEST(test_main_abort_error_code_failure_stays_in_abort_and_tries_again);
    RUN_TEST(test_main_abort_state_is_terminal);
    RUN_TEST(test_main_motor_screen_and_pmm_checks_are_skipped_in_init_startup_and_abort);
    RUN_TEST(test_main_abort_keeps_retracting_every_tick_after_retract_failures);
    RUN_TEST(test_main_abort_setup_fatal_error_exits);
    RUN_TEST(test_main_exits_on_unknown_image);
    RUN_TEST(test_setup_aborts_the_motor_on_a_fatal_error_then_halts_servicing_it);
    RUN_TEST(test_setup_reports_a_failed_motor_abort);
    RUN_TEST(test_main_motor_screen_or_pmm_failure_routes_to_abort_from_any_state);
    RUN_TEST(test_main_an_error_without_a_route_aborts);
    RUN_TEST(test_main_wait_clears_screen_and_waits_on_the_wall_supply);
    RUN_TEST(test_main_wait_stays_while_on_the_wall_whatever_the_buttons_do);
    RUN_TEST(test_main_wait_next_toggles_the_battery_voltage);
    RUN_TEST(test_main_wait_redraws_the_voltage_only_when_the_shown_tenth_changes);
    RUN_TEST(test_main_wait_next_doesnt_wait_for_audio);
    RUN_TEST(test_main_wait_leaves_on_coming_off_the_wall_before_reading_next);
    RUN_TEST(test_main_wait_entry_hides_the_voltage);
    RUN_TEST(test_main_wait_voltage_failures_route_to_abort);
    RUN_TEST(test_main_wait_doesnt_wait_for_audio);
    RUN_TEST(test_main_wait_off_wall_error_routes_by_its_error);
    RUN_TEST(test_main_wait_clear_screen_failure_routes_to_abort);
    RUN_TEST(test_main_flows_through_every_state_to_compression_and_pause);
    RUN_TEST(test_main_startup_waits_for_its_audio);
    RUN_TEST(test_main_unfold_checks_the_hinges_on_next);
    RUN_TEST(test_main_unfold_animation_cycles_frames_without_restarting_audio);
    RUN_TEST(test_main_alignment_lasers_on_at_entry_and_off_on_next);
    RUN_TEST(test_main_buttons_wait_for_audio_before_enabling);
    RUN_TEST(test_main_every_state_change_disables_both_buttons);
    RUN_TEST(test_main_zeroing_stays_while_not_finished);
    RUN_TEST(test_main_zeroing_finished_zeroes_then_compresses);
    RUN_TEST(test_main_zeroing_failures_route_by_their_error);
    RUN_TEST(test_main_compression_to_pause_on_pause_button);
    RUN_TEST(test_main_compression_does_not_pause_on_next_alone);
    RUN_TEST(test_main_compression_pause_has_no_audio_lockout);
    RUN_TEST(test_main_compression_restarts_waveform_on_every_entry);
    RUN_TEST(test_main_compression_failures_route_by_their_error);
    RUN_TEST(test_main_pause_holds_at_zeroed_position_and_resumes_on_next);
    RUN_TEST(test_main_pause_does_not_resume_on_pause_alone);
    RUN_TEST(test_main_pause_button_toggles_the_lasers);
    RUN_TEST(test_main_pause_laser_toggle_failure_routes_by_its_error);
    RUN_TEST(test_main_pause_lasers_off_on_leaving_pause_by_any_route);
    RUN_TEST(test_main_pause_buttons_wait_for_audio);
    RUN_TEST(test_main_pause_entry_press_does_not_toggle_the_lasers);
    RUN_TEST(test_main_pause_dual_press_resets_to_wait);
    RUN_TEST(test_main_reset_device_stays_until_the_plunger_is_home);
    RUN_TEST(test_main_pause_failures_route_by_their_error);
    RUN_TEST(test_main_kneel_failure_retracts_and_goes_to_alignment_on_next);
    RUN_TEST(test_main_kneel_failure_waits_for_the_plunger_home_before_next);
    RUN_TEST(test_main_kneel_failure_stays_without_next_and_has_no_ongoing_monitoring);
    RUN_TEST(test_main_kneel_failure_retract_failure_routes_to_abort);
    RUN_TEST(test_main_cpr_timer_holds_while_paused_and_resumes_from_total);
    RUN_TEST(test_main_cpr_timer_redraws_only_when_second_changes);
    RUN_TEST(test_main_cpr_timer_holds_through_kneel_failure_and_resumes_from_total);
    RUN_TEST(test_main_reset_device_zeroes_cpr_timer);
    RUN_TEST(test_main_waits_out_the_rest_of_each_tick);
    RUN_TEST(test_main_doesnt_wait_after_a_tick_that_overran);
    RUN_TEST(test_main_tick_ends_after_its_most_services_if_the_clock_stops);
    RUN_TEST(test_main_status_led_blinks_while_the_loop_runs);
    RUN_TEST(test_main_motor_screens_and_pmm_are_serviced_on_every_pass);
    return UNITY_END();
}
