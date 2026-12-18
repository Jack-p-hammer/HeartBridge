// test_28_zeroing_contact
// Tier 2: the zeroing descent onto an object, as main.cpp runs it (actuation::zeroing() every LOOP_TICK_MS tick,
// motor::update() on every pass), and nothing after it: no compressions. For checking sensing.cpp's chest contact
// detection where it has to trip: on something under the plunger, not before it, and soon after touching it.
// - set-up as main.cpp's INIT_STARTUP: actuation::init_motor(), sensing::init_i2c3_bus(), sensing::init_sensors()
//   (which takes the plunger's position now as the top of the ball screw)
// - the descent: actuation::init_zeroing(), then zeroing() every tick until it stops (contact, the travel limit, its
//   timeout or an error). The test also stops it when the plunger has pressed on the object for STALL_MS without
//   contact being found (the detection can't see the object), rather than wait out zeroing's timeout
// - the moment it stops, a stop sequence (motor::request_stop_sequence()) instead of the hold zeroing() sets: with the
//   plunger held back by the object, the moteus's own position has run on below it (zeroing is velocity control), and
//   the hold would push the plunger there at the full force cap. Then the plunger back to the top
//   (actuation::retract_plunger()), and the motor stopped there, as at power-up
// - from the replies: where the plunger touched the object (the first of TOUCH_REPLIES replies in a row under half the
//   zeroing speed), where and how soon after it zeroing found contact, and the push current (sensing::push_current_a())
//   before and while pressing, against the detection's baseline and CONTACT_THRESHOLD_A (sensing.h)
// - every reply printed as a TRACE line, which run_bench.py saves as its own CSV next to the results
// - the operator confirms the plunger stopped on the object and came back up
// The plunger MOVES, down at the zeroing speed (2 cm/s) until it finds the object, at most about 18 cm, and back at 4x
// that. It presses on the object with up to the zeroing force cap (actuation.cpp's ZEROING_DESCENT_MAX_FORCE_N, 50 N).
//
// Needs: the moteus on the CAN-FD port, powered, driving the ball screw, with the plunger at the top of its travel. A
// firm object under the plunger (a block, foam, the manikin), its top less than 17 cm below the plunger, and nothing
// else under it: no hands. At least 3 cm down: the detection needs the plunger in air for its baseline first. The main
// board standing vertical and still, its KiCad -Y edge up (as mounted in the device), within 20 degrees: init_sensors()
// levels the IMUs to gravity and fails otherwise.
//
#include <Arduino.h>
#include <math.h>
#include <optional>
#include <tuple>
#include <unity.h>

#include "actuation.h"
#include "bench.h"
#include "motor.h"
#include "sensing.h"

namespace {

constexpr uint32_t LOOP_TICK_MS = 50;  // as main.cpp
// Chest contact detection: sensing.h's own constants, so this test and the firmware can't drift apart
using sensing::CONTACT_AVERAGE_REPLIES;
using sensing::CONTACT_BASELINE_SEC;
using sensing::CONTACT_SETTLE_SEC;
using sensing::CONTACT_SPIKE_SAMPLES;
using sensing::CONTACT_THRESHOLD_A;
constexpr uint32_t SETTLE_MS = static_cast<uint32_t>(CONTACT_SETTLE_SEC * 1000.0f);
constexpr uint32_t BASELINE_END_MS = static_cast<uint32_t>((CONTACT_SETTLE_SEC + CONTACT_BASELINE_SEC) * 1000.0f);
// Where zeroing stops the descent without contact: the ball screw's travel less one compression (as actuation.cpp's ZEROING_PLUNGER_TRAVEL_LIMIT_M)
constexpr float COMPRESSION_DEPTH_CM = 5.08f;  // as actuation.cpp
constexpr float TRAVEL_LIMIT_M = motor::BALL_SCREW_TRAVEL_M - COMPRESSION_DEPTH_CM / 100.0f;
// The detection compares nothing until its baseline window has passed in air: about 2.3 cm at the zeroing speed
constexpr float MIN_OBJECT_DEPTH_M = 0.03f;
static_assert(MIN_OBJECT_DEPTH_M > (CONTACT_SETTLE_SEC + CONTACT_BASELINE_SEC) * motor::ZEROING_DESCENT_VELOCITY_MPS,
              "MIN_OBJECT_DEPTH_M is inside the baseline window");

// Touching the object: TOUCH_REPLIES replies in a row (50 ms) under SLOW_SPEED_MPS. In air, settled, the speed stayed
// at 1.06 cm/s or more in test_27_air_descent's traces of 2026-12-15 (16:19 on), so that's the object holding it back.
// Short of the detection's own time (below), so a contact found on the object comes after its touch
constexpr float SLOW_SPEED_MPS = 0.5f * motor::ZEROING_DESCENT_VELOCITY_MPS;
constexpr int TOUCH_REPLIES = 5;
// The soonest the detection can find contact once the current rises: the average filling, CONTACT_SPIKE_SAMPLES more
// averages, and up to a tick before zeroing() looks
constexpr uint32_t DETECTION_MS = (CONTACT_AVERAGE_REPLIES + CONTACT_SPIKE_SAMPLES) * motor::COMMAND_PERIOD_MS +
                                  LOOP_TICK_MS;
static_assert(TOUCH_REPLIES * motor::COMMAND_PERIOD_MS < DETECTION_MS, "TOUCH_REPLIES longer than the detection");
// Pressing this long without contact: the detection can't see the object, so the test stops the descent rather than
// press on until zeroing's timeout. Over twice DETECTION_MS (170 ms)
constexpr uint32_t STALL_MS = 500;
static_assert(STALL_MS >= 2 * DETECTION_MS, "STALL_MS too short for the detection to have a chance");

constexpr uint32_t MOTOR_SETTLE_MS = 200;        // after set-up, for the moteus to go from stopped to position mode
constexpr uint32_t DESCENT_DEADLINE_MS = 15000;  // zeroing's own timeout is about 13.3 s
constexpr uint32_t RETRACT_DEADLINE_MS = 15000;  // 18 cm at 8 cm/s takes about 2.3 s
constexpr uint32_t STOP_MS = 100;                // for request_stop_sequence()'s stop to go out and be answered
constexpr uint32_t PROMPT_TIMEOUT_MS = 120000;
// Every reply of the descent: 100 a second, so 1100 is 11 s, against the 8.9 s from the top to the travel limit. 8
// bytes each: with the firmware, that leaves about 4 KB of the G431's 32 KB of RAM for the stack
constexpr size_t MAX_SAMPLES = 1100;
constexpr int MAX_RESTARTS = 32;  // replies not in position mode kept for the trace; all are counted
// The samples are kept as int16, to fit 11 s in RAM. INT16_MIN stands for NaN
constexpr float TRAVEL_UNIT_M = 1e-5f;      // 10 um, so up to 0.33 m
constexpr float VELOCITY_UNIT_MPS = 1e-4f;  // 0.1 mm/s, so up to 3.3 m/s
constexpr float CURRENT_UNIT_A = 1e-3f;     // 1 mA, so up to 33 A

struct Sample {
    uint16_t t_ms;      // since the descent started
    int16_t travel;     // plunger travel down from the top, in TRAVEL_UNIT_M
    int16_t velocity;   // plunger speed, positive down, in VELOCITY_UNIT_MPS
    int16_t q_current;  // the motor's q current, in CURRENT_UNIT_A, as the moteus reports it
};

// A reply not in position mode: the moteus restarting from rest. Kept apart from the samples, since it's rare
struct Restart {
    uint16_t t_ms;
    int16_t mode;
};

// The descent, from its replies up to where it stopped, see _analyze()
struct Analysis {
    float baseline_a = NAN;            // mean push current over the baseline window, as sensing.cpp takes it
    std::optional<size_t> touch;       // the sample the plunger touched the object at
    float pressing_mean_a = NAN;       // mean push current from the touch to the end of the descent
    float peak_average_a = -INFINITY;  // the largest CONTACT_AVERAGE_REPLIES average of the push current, past the
                                       // baseline window: what the detection compares with baseline + threshold
    float abs_max_a = 0.0f;            // the largest single |q current|
};

bool _started = false;  // set-up passed
bool _moved = false;    // the descent ran
ErrorCode _result = ErrorCode::NORMAL_OPERATION;  // what zeroing() last returned
bool _stalled_stop = false;  // the test stopped the descent: pressing for STALL_MS without contact
size_t _end_count = 0;       // samples up to the descent's end; the rest are the stop's
ErrorCode _return_error = ErrorCode::NORMAL_OPERATION;  // see _return_to_top()
bool _returned = false;
uint32_t _return_ms = 0;
Sample _samples[MAX_SAMPLES];
size_t _sample_count = 0;
bool _truncated = false;
Restart _restarts[MAX_RESTARTS];
int _restart_count = 0;  // kept in _restarts
int _not_position = 0;   // all of them
std::optional<uint32_t> _slow_since_ms;  // the reply the plunger last dropped under SLOW_SPEED_MPS at, while settled
float _latest_travel_m = 0.0f;
motor::MotorState _states[motor::STATE_HISTORY_LENGTH];
uint32_t _descent_start_ms = 0;  // millis()
uint32_t _last_seen_ms = 0;


int16_t _to_int16(float value, float unit) {
    if (!isfinite(value)) {
        return INT16_MIN;
    }
    return static_cast<int16_t>(fmaxf(-32767.0f, fminf(32767.0f, roundf(value / unit))));
}


float _from_int16(int16_t value, float unit) {
    return value == INT16_MIN ? NAN : value * unit;
}


// Follow how long the plunger has been under SLOW_SPEED_MPS, for _pressing_too_long(). Settled replies only: the
// descent starts from rest
void _track_slow(const motor::MotorState& state, float velocity_mps) {
    const bool settled = state.timestamp_ms - _descent_start_ms >= SETTLE_MS && state.mode == motor::MODE_POSITION;
    if (!settled || !(velocity_mps < SLOW_SPEED_MPS)) {
        _slow_since_ms.reset();
    } else if (!_slow_since_ms) {
        _slow_since_ms = state.timestamp_ms;
    }
}


// Keep every reply since the last one kept, as a Sample
void _record_replies() {
    const size_t count = motor::get_states_since(_last_seen_ms, _states, motor::STATE_HISTORY_LENGTH);
    for (size_t i = 0; i < count; i++) {
        const motor::MotorState& state = _states[i];
        _last_seen_ms = state.timestamp_ms;
        const float travel_m = (state.position - sensing::get_rotary_absolute_zero_position()) /
                               motor::BLDC_ROTATIONS_PER_M;
        const float velocity_mps = state.velocity / motor::BLDC_ROTATIONS_PER_M;
        _latest_travel_m = travel_m;
        _track_slow(state, velocity_mps);
        if (_sample_count >= MAX_SAMPLES) {
            _truncated = true;
            continue;
        }
        Sample& sample = _samples[_sample_count++];
        sample.t_ms = static_cast<uint16_t>(min(state.timestamp_ms - _descent_start_ms, uint32_t(UINT16_MAX)));
        sample.travel = _to_int16(travel_m, TRAVEL_UNIT_M);
        sample.velocity = _to_int16(velocity_mps, VELOCITY_UNIT_MPS);
        sample.q_current = _to_int16(state.q_current, CURRENT_UNIT_A);
        if (state.mode != motor::MODE_POSITION) {
            _not_position++;
            if (_restart_count < MAX_RESTARTS) {
                _restarts[_restart_count++] = {sample.t_ms, static_cast<int16_t>(state.mode)};
            }
        }
    }
}


// Service the motor for duration_ms, as main.cpp does between ticks, keeping its replies if recording
void _service(uint32_t duration_ms, bool record) {
    const uint32_t start_ms = millis();
    while (millis() - start_ms < duration_ms) {
        motor::update();
        if (record) {
            _record_replies();
        }
    }
}


// Whether the plunger has pressed on the object for STALL_MS without zeroing finding contact
bool _pressing_too_long() {
    return _slow_since_ms && _last_seen_ms - *_slow_since_ms >= STALL_MS;
}


// One main loop tick: zeroing(), then the motor serviced for the rest of the tick. Returns zeroing()'s result. Once
// zeroing() stops, returns at once, before the motor is serviced, so the caller can replace the hold it set
ErrorCode _descent_tick(uint32_t& max_work_us) {
    const uint32_t tick_start_ms = millis();
    const uint32_t start_cycles = bench::cycles();
    const ErrorCode result = actuation::zeroing();
    max_work_us = max(max_work_us, static_cast<uint32_t>(bench::cycles_to_us(bench::cycles() - start_cycles)));
    if (result != ErrorCode::NORMAL_OPERATION) {
        return result;
    }
    const uint32_t elapsed_ms = millis() - tick_start_ms;
    _service(elapsed_ms < LOOP_TICK_MS ? LOOP_TICK_MS - elapsed_ms : 0, true);
    return result;
}


// The moteus mode of the reply at t_ms: motor::MODE_POSITION unless it's one of _restarts
int _mode_at(uint16_t t_ms) {
    for (int i = 0; i < _restart_count; i++) {
        if (_restarts[i].t_ms == t_ms) {
            return _restarts[i].mode;
        }
    }
    return motor::MODE_POSITION;
}


// Whether sample index's current counts: CONTACT_SETTLE_SEC past the start of the descent, and past any reply not in
// position mode (the moteus restarting from rest), as sensing.cpp. Call for each sample in order: settled_from_ms
// carries the state from one to the next, starting at SETTLE_MS
bool _settled(size_t index, uint32_t& settled_from_ms) {
    const Sample& sample = _samples[index];
    if (_mode_at(sample.t_ms) != motor::MODE_POSITION) {
        settled_from_ms = sample.t_ms + SETTLE_MS;
    }
    return sample.t_ms >= settled_from_ms;
}


float _push_a(size_t index) {
    return sensing::push_current_a(_from_int16(_samples[index].q_current, CURRENT_UNIT_A), motor::BLDC_ROTATIONS_PER_M);
}


// The baseline, as sensing.cpp takes it: the push current of the settled replies from CONTACT_SETTLE_SEC to
// CONTACT_SETTLE_SEC + CONTACT_BASELINE_SEC. And the touch: the first of TOUCH_REPLIES settled replies in a row under
// SLOW_SPEED_MPS
void _baseline_and_touch(Analysis& analysis) {
    uint32_t settled_from_ms = SETTLE_MS;
    float push_sum_a = 0.0f;
    int count = 0;
    int slow_run = 0;
    for (size_t i = 0; i < _end_count; i++) {
        const bool settled = _settled(i, settled_from_ms);
        const float push_a = _push_a(i);
        if (settled && _samples[i].t_ms < BASELINE_END_MS && !isnan(push_a)) {
            push_sum_a += push_a;
            count++;
        }
        const bool slow = settled && _from_int16(_samples[i].velocity, VELOCITY_UNIT_MPS) < SLOW_SPEED_MPS;
        slow_run = slow ? slow_run + 1 : 0;
        if (slow_run == TOUCH_REPLIES && !analysis.touch) {
            analysis.touch = i + 1 - TOUCH_REPLIES;
        }
    }
    if (count > 0) {
        analysis.baseline_a = push_sum_a / count;
    }
}


// The push current while pressing, and the largest CONTACT_AVERAGE_REPLIES average past the baseline window, as the
// detection averages it (a reply that isn't settled starts the average over)
void _pressing(Analysis& analysis) {
    float window[CONTACT_AVERAGE_REPLIES] = {};
    int next = 0;
    int filled = 0;
    uint32_t settled_from_ms = SETTLE_MS;
    float pressing_sum_a = 0.0f;
    int pressing_count = 0;
    for (size_t i = 0; i < _end_count; i++) {
        const float push_a = _push_a(i);
        analysis.abs_max_a = fmaxf(analysis.abs_max_a, fabsf(push_a));
        if (!_settled(i, settled_from_ms) || _samples[i].t_ms < BASELINE_END_MS || isnan(push_a)) {
            filled = 0;
            continue;
        }
        window[next] = push_a;
        next = (next + 1) % CONTACT_AVERAGE_REPLIES;
        filled = min(filled + 1, CONTACT_AVERAGE_REPLIES);
        if (filled == CONTACT_AVERAGE_REPLIES) {
            float sum_a = 0.0f;
            for (const float value : window) {
                sum_a += value;
            }
            analysis.peak_average_a = fmaxf(analysis.peak_average_a, sum_a / CONTACT_AVERAGE_REPLIES);
        }
        if (analysis.touch && i >= *analysis.touch) {
            pressing_sum_a += push_a;
            pressing_count++;
        }
    }
    if (pressing_count > 0) {
        analysis.pressing_mean_a = pressing_sum_a / pressing_count;
    }
}


void _analyze(Analysis& analysis) {
    TEST_ASSERT_TRUE_MESSAGE(_end_count <= _sample_count, "the descent's end is past the samples");
    _baseline_and_touch(analysis);
    _pressing(analysis);
}


// Bring the plunger back to the top, as main.cpp's ABORT does, then stop the motor there, as at power-up. Sets
// _return_error, _returned and _return_ms
void _return_to_top() {
    const uint32_t start_ms = millis();
    while (!_returned && millis() - start_ms < RETRACT_DEADLINE_MS) {
        std::tie(_return_error, _returned) = actuation::retract_plunger();
        if (_return_error != ErrorCode::NORMAL_OPERATION) {
            break;
        }
        _service(LOOP_TICK_MS, false);
    }
    _return_ms = millis() - start_ms;
    motor::request_stop_sequence();
    _service(STOP_MS, false);
}

}  // namespace


void test_setup() {
    char question[200];
    snprintf(question, sizeof(question), "The plunger will descend until it finds the object, at most %.0f cm, then "
             "come back. Is it at the top, with a firm object under it %.0f to %.0f cm down, and no hands under it?",
             TRAVEL_LIMIT_M * 100.0f, MIN_OBJECT_DEPTH_M * 100.0f, floorf(TRAVEL_LIMIT_M * 100.0f));
    bool answer = false;
    if (!bench::prompt_yes_no("object_placed", question, PROMPT_TIMEOUT_MS, answer) || !answer) {
        TEST_IGNORE_MESSAGE("the object isn't placed, or nobody answered: nothing moves");
    }

    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, actuation::init_motor(), "actuation::init_motor()");
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, sensing::init_i2c3_bus(), "sensing::init_i2c3_bus()");
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, sensing::init_sensors(),
                              "sensing::init_sensors(): is the board standing upright? (see test_12_imus)");
    _service(MOTOR_SETTLE_MS, false);
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, motor::get_last_error(), "the moteus isn't following "
                              "commands (see test_22_moteus)");
    _started = true;
}


void test_descent() {
    if (!_started) {
        TEST_IGNORE_MESSAGE("not set up, see test_setup");
    }
    _descent_start_ms = millis();
    _last_seen_ms = _descent_start_ms;
    ErrorCode result = actuation::init_zeroing();
    _moved = true;
    uint32_t max_work_us = 0;
    while (result == ErrorCode::NORMAL_OPERATION && !_pressing_too_long() &&
           millis() - _descent_start_ms < DESCENT_DEADLINE_MS) {
        result = _descent_tick(max_work_us);
    }
    // Before the motor is serviced again: replaces the hold zeroing() set with a stop, see the header
    motor::request_stop_sequence();
    _result = result;
    _stalled_stop = result == ErrorCode::NORMAL_OPERATION && _pressing_too_long();
    _end_count = _sample_count;
    const float end_travel_m = _latest_travel_m;
    const uint32_t descent_ms = millis() - _descent_start_ms;
    _service(STOP_MS, true);
    _return_to_top();

    bench::info("descent ended with %s after %.2f s, %.1f mm down", error_name(result), descent_ms * 1e-3f,
                end_travel_m * 1000.0f);
    bench::metric("contact_found", result == ErrorCode::ZEROING_FINISHED ? 1 : 0, "bit");
    bench::metric("stalled_without_contact", _stalled_stop ? 1 : 0, "bit");
    bench::metric("descent_s", descent_ms * 1e-3f, "s");
    bench::metric("contact_travel_m", end_travel_m, "m");
    bench::metric("max_tick_work_us", max_work_us, "us");
    bench::metric("trace_samples", _sample_count, "count");
    bench::metric("trace_truncated", _truncated ? 1 : 0, "bit");
    TEST_ASSERT_FALSE_MESSAGE(_stalled_stop, "the plunger pressed on the object without contact being found: the "
                              "push current at the zeroing force cap doesn't get CONTACT_THRESHOLD_A above baseline");
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::ZEROING_FINISHED, result, "zeroing didn't find contact (see the log)");
}


void test_contact() {
    if (_end_count == 0) {
        TEST_IGNORE_MESSAGE("no descent, see test_descent");
    }
    Analysis analysis;
    _analyze(analysis);
    const bool found = _result == ErrorCode::ZEROING_FINISHED;
    const size_t last = _end_count - 1;
    const bool in_air = found && !analysis.touch;
    bench::metric("contact_in_air", in_air ? 1 : 0, "bit");
    bench::metric("baseline_a", analysis.baseline_a, "A");
    bench::metric("peak_average_a", analysis.peak_average_a, "A");
    bench::metric("peak_rise_over_threshold_a", analysis.peak_average_a - analysis.baseline_a - CONTACT_THRESHOLD_A,
                  "A");
    bench::metric("q_abs_max_a", analysis.abs_max_a, "A");
    bench::metric("not_position_replies", _not_position, "count");
    if (analysis.touch) {
        const Sample& touch = _samples[*analysis.touch];
        const Sample& end = _samples[last];
        bench::metric("touch_travel_m", _from_int16(touch.travel, TRAVEL_UNIT_M), "m");
        bench::metric("pressing_mean_a", analysis.pressing_mean_a, "A");
        bench::metric("pressed_s", (end.t_ms - touch.t_ms) * 1e-3f, "s");
        bench::metric("past_touch_mm", (_from_int16(end.travel, TRAVEL_UNIT_M) -
                                        _from_int16(touch.travel, TRAVEL_UNIT_M)) * 1000.0f, "mm");
    }
    TEST_ASSERT_FALSE_MESSAGE(isnan(analysis.baseline_a), "no replies in the baseline window: the object is too "
                              "close to the plunger (it has to descend for about 1.2 s first)");
    TEST_ASSERT_FALSE_MESSAGE(in_air, "contact found while the plunger still moved at the zeroing speed: before it "
                              "touched anything");
    TEST_ASSERT_TRUE_MESSAGE(analysis.touch.has_value(), "the plunger never slowed: it didn't reach the object");
}


void test_back_to_top() {
    if (!_moved) {
        TEST_IGNORE_MESSAGE("nothing moved");
    }
    bench::metric("return_s", _return_ms * 1e-3f, "s");
    TEST_ASSERT_EQUAL_MESSAGE(ErrorCode::NORMAL_OPERATION, _return_error, "actuation::retract_plunger()");
    TEST_ASSERT_TRUE_MESSAGE(_returned, "the plunger didn't get back to the top");
}


void test_print_trace() {
    if (_sample_count == 0) {
        TEST_IGNORE_MESSAGE("no descent, see test_descent");
    }
    char line[96];
    BENCH_SERIAL.print("TRACE,test_28_zeroing_contact,t_ms,travel_mm,velocity_mm_s,q_current_a,mode,stopping\r\n");
    for (size_t i = 0; i < _sample_count; i++) {
        const Sample& sample = _samples[i];
        snprintf(line, sizeof(line), "TRACE,test_28_zeroing_contact,%u,%.2f,%.1f,%.3f,%d,%d\r\n",
                 static_cast<unsigned>(sample.t_ms),
                 _from_int16(sample.travel, TRAVEL_UNIT_M) * 1000.0f,
                 _from_int16(sample.velocity, VELOCITY_UNIT_MPS) * 1000.0f,
                 _from_int16(sample.q_current, CURRENT_UNIT_A), _mode_at(sample.t_ms), i >= _end_count ? 1 : 0);
        BENCH_SERIAL.print(line);
    }
    TEST_ASSERT_FALSE_MESSAGE(_truncated, "the trace ran out of room: raise MAX_SAMPLES if RAM allows");
    TEST_ASSERT_TRUE_MESSAGE(_not_position <= MAX_RESTARTS, "more restarts than the trace keeps: the later ones "
                                                            "show as position mode");
}


void test_stopped_on_object() {
    if (!_moved) {
        TEST_IGNORE_MESSAGE("nothing moved");
    }
    bool answer = false;
    if (!bench::prompt_yes_no("stopped_on_object", "Did the plunger stop as it touched the object (not above it), "
                              "then go back up to the top?", PROMPT_TIMEOUT_MS, answer)) {
        TEST_IGNORE_MESSAGE("nobody answered");
    }
    TEST_ASSERT_TRUE_MESSAGE(answer, "the plunger didn't stop on the object: see the trace for where contact was "
                                     "found");
}


void setup() {
    bench::begin("test_28_zeroing_contact");
    UNITY_BEGIN();
    RUN_TEST(test_setup);
    RUN_TEST(test_descent);
    RUN_TEST(test_contact);
    RUN_TEST(test_back_to_top);
    RUN_TEST(test_print_trace);
    RUN_TEST(test_stopped_on_object);
    UNITY_END();
    bench::end();
}


void loop() {}
