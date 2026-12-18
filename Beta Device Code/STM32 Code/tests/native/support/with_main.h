// with_main.h
// The real main.cpp on whole-module fakes, the native version of the Pi tests' install_fake_main_modules(): actuation,
// HMI, sensing, pmm and motor are replaced by the definitions below (their headers are the real ones), so the state machine
// is tested without the real modules. Each fake records its call in fake::modules.calls and returns what its
// std::function in fake::modules says; a test sets those to steer the machine. reset_main_fakes() puts back the defaults:
// everything succeeds, audio is always finished, no button is pressed, the device is off the wall supply (so WAIT
// starts straight away), the battery reads 27.0 V, zeroing never finishes and the plunger never gets home.
//
// The fake motor::update() is the clock: main.cpp calls it on every pass of its loop (_service()), and each call moves
// the fake clock on fake::modules.ms_per_service (1 ms), so a 50 ms tick is 50 passes. Once the clock reaches
// fake::modules.stop_at_ms (or the passes reach stop_at_services) it throws StopMainLoop, which is how run_main_ms()
// gets out of the loop that never returns
#pragma once

#include <algorithm>
#include <memory>
#include "native_test.h"
#include "actuation.h"
#include "HMI.h"
#include "motor.h"
#include "pmm.h"
#include "sensing.h"
#include "main.cpp"

struct StopMainLoop {};

namespace fake {

using Result = std::pair<ErrorCode, bool>;
inline ErrorCode ok() {
    return ErrorCode::NORMAL_OPERATION;
}

struct MainModules {
    // actuation
    std::function<ErrorCode()> init_motor = ok;
    std::function<ErrorCode()> check_motor = ok;
    std::function<ErrorCode()> init_zeroing = ok;
    std::function<ErrorCode()> zeroing = ok;
    std::function<std::pair<ErrorCode, uint32_t>()> init_compressions = [] {
        return std::make_pair(ErrorCode::NORMAL_OPERATION, millis());
    };
    std::function<ErrorCode()> compressions = ok;
    std::function<ErrorCode()> pause_compressions = ok;
    std::function<ErrorCode()> abort_compressions = ok;
    std::function<Result()> retract_plunger = [] { return Result{ErrorCode::NORMAL_OPERATION, false}; };
    // HMI
    std::function<ErrorCode()> init_HMI = ok;
    std::function<ErrorCode()> check_screens = ok;
    std::function<ErrorCode(HMI::Image)> set_image = [](HMI::Image) { return ok(); };
    std::function<ErrorCode(HMI::Image, HMI::AudioPrompt)> set_image_audio = [](HMI::Image, HMI::AudioPrompt) {
        return ok();
    };
    std::function<ErrorCode()> clear_screen = ok;
    std::function<ErrorCode(uint32_t)> draw_timer = [](uint32_t) { return ok(); };
    std::function<ErrorCode(std::optional<float>)> draw_voltage = [](std::optional<float>) { return ok(); };
    std::function<ErrorCode(ErrorCode, CPRState)> draw_error_code = [](ErrorCode, CPRState) { return ok(); };
    std::function<ErrorCode()> enable_lasers = ok;
    std::function<ErrorCode()> disable_lasers = ok;
    std::function<bool()> audio_finished = [] { return true; };
    std::function<ErrorCode()> enable_next_button = ok;
    std::function<ErrorCode()> disable_next_button = ok;
    std::function<ErrorCode()> enable_pause_button = ok;
    std::function<ErrorCode()> disable_pause_button = ok;
    std::function<Result()> next_button_pressed = [] { return Result{ErrorCode::NORMAL_OPERATION, false}; };
    std::function<Result()> pause_button_pressed = [] { return Result{ErrorCode::NORMAL_OPERATION, false}; };
    std::function<Result()> both_buttons_pressed = [] { return Result{ErrorCode::NORMAL_OPERATION, false}; };
    // sensing
    std::function<ErrorCode()> init_i2c3_bus = ok;
    std::function<ErrorCode()> init_sensors = ok;
    std::function<ErrorCode()> battery_check = ok;
    std::function<ErrorCode()> check_hinges = ok;
    std::function<ErrorCode()> zero_position = ok;
    std::function<Result()> off_wall_power = [] { return Result{ErrorCode::NORMAL_OPERATION, true}; };
    std::function<std::pair<ErrorCode, float>()> get_battery_voltage = [] {
        return std::make_pair(ErrorCode::NORMAL_OPERATION, 27.0f);
    };
    // pmm
    std::function<ErrorCode()> init_pmm = ok;
    std::function<ErrorCode()> pmm_last_error = ok;
    const TwoWire* pmm_bus = nullptr;  // the bus pmm::init() was given
    int pmm_updates = 0;

    std::vector<std::string> calls;  // every fake call, in order, e.g. "HMI::set_image_audio(COMPRESSION)"
    uint32_t stop_at_ms = UINT32_MAX;
    uint32_t ms_per_service = 1;  // what each motor::update() moves the clock on. 0 stops the clock
    uint32_t services = 0;  // motor::update() calls
    uint32_t stop_at_services = UINT32_MAX;  // throws StopMainLoop once services reaches it, for a stopped clock
};
inline MainModules modules;

inline void record(const std::string& call) {
    modules.calls.push_back(call);
}

}  // namespace fake

inline const char* image_name(HMI::Image image) {
    static const char* const names[] = {
#define X(name, file) #name,
        IMAGE_LIST(X)
#undef X
    };
    return names[static_cast<int>(image)];
}

inline void reset_main_fakes() {
    fake::modules = fake::MainModules();
}

// The fake modules. Calls that run every tick (or every pass) aren't recorded, so the record reads as what happened

namespace motor {
void update() {
    fake::now_ms += fake::modules.ms_per_service;
    fake::modules.services++;
    if (fake::now_ms >= fake::modules.stop_at_ms || fake::modules.services >= fake::modules.stop_at_services) {
        throw StopMainLoop();
    }
}
}  // namespace motor

namespace actuation {
ErrorCode init_motor() {
    fake::record("actuation::init_motor");
    return fake::modules.init_motor();
}
ErrorCode check_motor() {
    return fake::modules.check_motor();
}
ErrorCode init_zeroing() {
    fake::record("actuation::init_zeroing");
    return fake::modules.init_zeroing();
}
ErrorCode zeroing() {
    fake::record("actuation::zeroing");
    return fake::modules.zeroing();
}
std::pair<ErrorCode, uint32_t> init_compressions() {
    fake::record("actuation::init_compressions");
    return fake::modules.init_compressions();
}
ErrorCode compressions() {
    fake::record("actuation::compressions");
    return fake::modules.compressions();
}
ErrorCode pause_compressions() {
    fake::record("actuation::pause_compressions");
    return fake::modules.pause_compressions();
}
ErrorCode abort_compressions() {
    fake::record("actuation::abort_compressions");
    return fake::modules.abort_compressions();
}
std::pair<ErrorCode, bool> retract_plunger() {
    fake::record("actuation::retract_plunger");
    return fake::modules.retract_plunger();
}
}  // namespace actuation

namespace HMI {
ErrorCode init_HMI() {
    fake::record("HMI::init_HMI");
    return fake::modules.init_HMI();
}
void update() {}
ErrorCode check_screens() {
    return fake::modules.check_screens();
}
ErrorCode set_image(Image image) {
    fake::record(std::string("HMI::set_image(") + image_name(image) + ")");
    return fake::modules.set_image(image);
}
ErrorCode set_image_audio(Image image, AudioPrompt prompt, float repeat_delay_sec) {
    (void)repeat_delay_sec;
    fake::record(std::string("HMI::set_image_audio(") + image_name(image) + ")");
    return fake::modules.set_image_audio(image, prompt);
}
ErrorCode clear_screen() {
    fake::record("HMI::clear_screen");
    return fake::modules.clear_screen();
}
ErrorCode draw_timer(uint32_t elapsed_sec) {
    fake::record("HMI::draw_timer(" + std::to_string(elapsed_sec) + ")");
    return fake::modules.draw_timer(elapsed_sec);
}
ErrorCode draw_voltage(std::optional<float> voltage_v) {
    char shown[16] = "-";
    if (voltage_v) {
        snprintf(shown, sizeof(shown), "%.1f", *voltage_v);
    }
    fake::record(std::string("HMI::draw_voltage(") + shown + ")");
    return fake::modules.draw_voltage(voltage_v);
}
ErrorCode draw_error_code(ErrorCode error, CPRState state) {
    fake::record(std::string("HMI::draw_error_code(") + error_name(error) + ", " + state_name(state) + ")");
    return fake::modules.draw_error_code(error, state);
}
ErrorCode enable_lasers() {
    fake::record("HMI::enable_lasers");
    return fake::modules.enable_lasers();
}
ErrorCode disable_lasers() {
    fake::record("HMI::disable_lasers");
    return fake::modules.disable_lasers();
}
bool audio_finished() {
    return fake::modules.audio_finished();
}
ErrorCode enable_next_button() {
    fake::record("HMI::enable_next_button");
    return fake::modules.enable_next_button();
}
ErrorCode disable_next_button() {
    fake::record("HMI::disable_next_button");
    return fake::modules.disable_next_button();
}
ErrorCode enable_pause_button() {
    fake::record("HMI::enable_pause_button");
    return fake::modules.enable_pause_button();
}
ErrorCode disable_pause_button() {
    fake::record("HMI::disable_pause_button");
    return fake::modules.disable_pause_button();
}
std::pair<ErrorCode, bool> next_button_pressed() {
    return fake::modules.next_button_pressed();
}
std::pair<ErrorCode, bool> pause_button_pressed() {
    return fake::modules.pause_button_pressed();
}
std::pair<ErrorCode, bool> both_buttons_pressed() {
    return fake::modules.both_buttons_pressed();
}
}  // namespace HMI

namespace sensing {
ErrorCode init_i2c3_bus() {
    fake::record("sensing::init_i2c3_bus");
    return fake::modules.init_i2c3_bus();
}
ErrorCode init_sensors() {
    fake::record("sensing::init_sensors");
    return fake::modules.init_sensors();
}
ErrorCode battery_check() {
    fake::record("sensing::battery_check");
    return fake::modules.battery_check();
}
ErrorCode check_hinges() {
    fake::record("sensing::check_hinges");
    return fake::modules.check_hinges();
}
ErrorCode zero_position() {
    fake::record("sensing::zero_position");
    return fake::modules.zero_position();
}
std::pair<ErrorCode, bool> off_wall_power() {
    return fake::modules.off_wall_power();
}
std::pair<ErrorCode, float> get_battery_voltage() {
    return fake::modules.get_battery_voltage();
}
TwoWire& get_i2c3_bus() {
    static TwoWire bus(IMU_SDA_PIN, IMU_SCL_PIN);
    return bus;
}
}  // namespace sensing

namespace pmm {
ErrorCode init(TwoWire& bus) {
    fake::record("pmm::init");
    fake::modules.pmm_bus = &bus;
    return fake::modules.init_pmm();
}
void update() {
    fake::modules.pmm_updates++;
}
ErrorCode get_last_error() {
    return fake::modules.pmm_last_error();
}
}  // namespace pmm

// Run main.cpp's state machine for ms of fake time from now. Returns its fatal error if it returned one, none if it
// was still running
inline std::optional<ErrorCode> run_main_ms(uint32_t ms) {
    fake::modules.stop_at_ms = fake::now_ms + ms;
    try {
        return run_state_machine();
    } catch (const StopMainLoop&) {
        return std::nullopt;
    }
}

// Every state the machine entered, in order, from its "State: X" prints
inline std::vector<std::string> states_entered() {
    std::vector<std::string> states;
    const std::string marker = " - DEBUG - State: ";
    size_t start = 0;
    while ((start = fake::console.find(marker, start)) != std::string::npos) {
        start += marker.size();
        const size_t end = fake::console.find_first_of("\r\n", start);
        states.push_back(fake::console.substr(start, end - start));
    }
    return states;
}

inline int count_calls(const std::string& call) {
    return static_cast<int>(std::count(fake::modules.calls.begin(), fake::modules.calls.end(), call));
}

// Whether a call was made, and where in the record (-1 if not)
inline int call_index(const std::string& call, int from = 0) {
    for (size_t i = from; i < fake::modules.calls.size(); i++) {
        if (fake::modules.calls[i] == call) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

// Steer the machine through every Next/Pause-driven and automatic transition, like the Pi tests' _cascade_fakes()
inline void cascade(bool next_pressed = true, bool pause_pressed = true,
                    ErrorCode zeroing_result = ErrorCode::ZEROING_FINISHED) {
    fake::modules.next_button_pressed = [next_pressed] { return fake::Result{ErrorCode::NORMAL_OPERATION, next_pressed}; };
    fake::modules.pause_button_pressed = [pause_pressed] {
        return fake::Result{ErrorCode::NORMAL_OPERATION, pause_pressed};
    };
    fake::modules.zeroing = [zeroing_result] { return zeroing_result; };
}

// Return failure for the first n calls, then success
inline std::function<ErrorCode()> fail_n_times(int n, ErrorCode failure) {
    auto calls = std::make_shared<int>(0);
    return [calls, n, failure] { return ++*calls <= n ? failure : ErrorCode::NORMAL_OPERATION; };
}
