// test_27_air_descent
// Tier 2: the zeroing descent in air, from the top of the ball screw to its travel limit, as main.cpp runs it
// (actuation::zeroing() every LOOP_TICK_MS tick, motor::update() on every pass), recording every moteus reply. For
// tuning sensing.cpp's chest contact detection (CONTACT_*), which finds the chest from the motor current: in air it
// must never find contact.
// - set-up as main.cpp's INIT_STARTUP: actuation::init_motor(), sensing::init_i2c3_bus(), sensing::init_sensors()
//   (which takes the plunger's position now as the top of the ball screw)
// - the descent: actuation::init_zeroing(), then zeroing() every tick until it stops at the travel limit. Contact found
//   in air is counted (false_contacts) and the descent goes on from there with a new init_zeroing(), so the trace still
//   covers the whole travel
// - the plunger back to the top (actuation::retract_plunger()), and the motor stopped there, as at power-up: everything
//   after this prints or asks, which holds up the command loop past the moteus's watchdog
// - the motor current over the descent, taken as sensing.cpp takes it (the push current, sensing::push_current_a()),
//   set against the contact detection's constants (sensing.h): the baseline from the first descent's window, and the
//   largest rise above it of the CONTACT_AVERAGE_REPLIES average, held for CONTACT_SPIKE_SAMPLES averages, anywhere
//   down the travel, which CONTACT_THRESHOLD_A has to stay above
// - every reply printed as a TRACE line, which run_bench.py saves as its own CSV next to the results
// - the operator confirms the plunger went down as far as the firmware thinks, and came back up: the motor direction
//   (motor.h's BLDC_GEAR_RATIO sign) and the ball screw lead (BALL_SCREW_LEAD_M, a placeholder)
// The plunger MOVES, about 18 cm down at the zeroing speed and back at 4x that.
//
// Needs: the moteus on the CAN-FD port, powered, driving the ball screw, with the plunger at the top of its travel and
// nothing under it. The main board standing vertical and still, its KiCad -Y edge up (as mounted in the device), within
// 20 degrees: init_sensors() levels the IMUs to gravity and fails otherwise.
//
#include <Arduino.h>
#include <math.h>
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
// Where zeroing stops the descent: the ball screw's travel less one compression (as actuation.cpp's ZEROING_PLUNGER_TRAVEL_LIMIT_M)
constexpr float COMPRESSION_DEPTH_CM = 5.08f;  // as actuation.cpp
constexpr float TRAVEL_LIMIT_M = motor::BALL_SCREW_TRAVEL_M - COMPRESSION_DEPTH_CM / 100.0f;

constexpr uint32_t MOTOR_SETTLE_MS = 200;        // after set-up, for the moteus to go from stopped to position mode
constexpr uint32_t DESCENT_DEADLINE_MS = 30000;  // zeroing's own timeout is 13 s; this only bounds the false contacts
constexpr int MAX_FALSE_CONTACTS = 10;           // past this the detection trips all the time: stop, the trace says why
constexpr uint32_t RETRACT_DEADLINE_MS = 15000;  // 18 cm at 8 cm/s takes about 2.3 s
constexpr uint32_t STOP_MS = 100;                // for request_stop_sequence()'s stop to go out and be answered
constexpr uint32_t PROMPT_TIMEOUT_MS = 120000;
// Every reply of the descent: 100 a second, so 1100 is 11 s, against the 8.9 s from the top to the travel limit. 8
// bytes each: with the firmware, that leaves about 4 KB of the G431's 32 KB of RAM for the stack
constexpr size_t MAX_SAMPLES = 1100;
constexpr int MAX_DESCENTS = MAX_FALSE_CONTACTS + 1;
constexpr int MAX_RESTARTS = 32;  // replies not in position mode kept for the trace; all are counted
// The samples are kept as int16, to fit 11 s in RAM. INT16_MIN stands for NaN
constexpr float TRAVEL_UNIT_M = 1e-5f;      // 10 um, so up to 0.33 m
constexpr float VELOCITY_UNIT_MPS = 1e-4f;  // 0.1 mm/s, so up to 3.3 m/s
constexpr float CURRENT_UNIT_A = 1e-3f;     // 1 mA, so up to 33 A

struct Sample {
    uint16_t t_ms;      // since the first descent started
    int16_t travel;     // plunger travel down from the top, in TRAVEL_UNIT_M
    int16_t velocity;   // plunger speed, positive down, in VELOCITY_UNIT_MPS
    int16_t q_current;  // the motor's q current, in CURRENT_UNIT_A, as the moteus reports it
};

// A reply not in position mode: the moteus restarting from rest. Kept apart from the samples, since it's rare
struct Restart {
    uint16_t t_ms;
    int16_t mode;
};

// The descent's current, see _analyze()
struct Analysis {
    float baseline_a = NAN;   // mean push current over the first descent's baseline window, as sensing.cpp takes it
    float push_mean_a = 0.0f;  // past the baseline window, settled replies only, like the rest
    float abs_max_a = 0.0f;    // the largest single |q current|
    // The largest rise above baseline_a of the CONTACT_AVERAGE_REPLIES average, held for CONTACT_SPIKE_SAMPLES
    // averages in a row: what sensing.cpp compares with CONTACT_THRESHOLD_A
    float max_held_excess_a = -INFINITY;
    float velocity_mean_mps = 0.0f;
    float velocity_min_mps = INFINITY;
    int counted = 0;              // replies past the baseline window, settled
    uint32_t max_gap_ms = 0;
};

bool _started = false;  // set-up passed
bool _moved = false;    // the descent ran
ErrorCode _return_error = ErrorCode::NORMAL_OPERATION;  // see _return_to_top()
bool _returned = false;
uint32_t _return_ms = 0;
Sample _samples[MAX_SAMPLES];
size_t _sample_count = 0;
bool _truncated = false;
uint16_t _descent_ms[MAX_DESCENTS];  // when each descent started, as Sample::t_ms
Restart _restarts[MAX_RESTARTS];
int _restart_count = 0;  // kept in _restarts
int _not_position = 0;   // all of them
int _descent_count = 0;
int _false_contacts = 0;
float _deepest_m = 0.0f;
motor::MotorState _states[motor::STATE_HISTORY_LENGTH];
uint32_t _first_descent_ms = 0;  // millis()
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


// Keep every reply since the last one kept, as a Sample
void _record_replies() {
    const size_t count = motor::get_states_since(_last_seen_ms, _states, motor::STATE_HISTORY_LENGTH);
    for (size_t i = 0; i < count; i++) {
        const motor::MotorState& state = _states[i];
        _last_seen_ms = state.timestamp_ms;
        if (_sample_count >= MAX_SAMPLES) {
            _truncated = true;
            continue;
        }
        const float travel_m = (state.position - sensing::get_rotary_absolute_zero_position()) /
                               motor::BLDC_ROTATIONS_PER_M;
        _deepest_m = fmaxf(_deepest_m, travel_m);
        Sample& sample = _samples[_sample_count++];
        sample.t_ms = static_cast<uint16_t>(min(state.timestamp_ms - _first_descent_ms, uint32_t(UINT16_MAX)));
        sample.travel = _to_int16(travel_m, TRAVEL_UNIT_M);
        sample.velocity = _to_int16(state.velocity / motor::BLDC_ROTATIONS_PER_M, VELOCITY_UNIT_MPS);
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


// Start a descent, from the top or from a false contact
ErrorCode _start_descent() {
    if (_descent_count < MAX_DESCENTS) {
        _descent_ms[_descent_count++] = static_cast<uint16_t>(millis() - _first_descent_ms);
    }
    return actuation::init_zeroing();
}


// One main loop tick: zeroing(), then the motor serviced for the rest of the tick. Returns zeroing()'s result
ErrorCode _descent_tick(uint32_t& max_work_us) {
    const uint32_t tick_start_ms = millis();
    const uint32_t start_cycles = bench::cycles();
    const ErrorCode result = actuation::zeroing();
    max_work_us = max(max_work_us, static_cast<uint32_t>(bench::cycles_to_us(bench::cycles() - start_cycles)));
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


// Whether sample index's current counts: CONTACT_SETTLE_SEC past the start of its descent, and past any reply not in
// position mode (the moteus restarting from rest), as sensing.cpp. Call for each sample in order: next_descent and
// settled_from_ms carry the state from one to the next, starting at 0
bool _settled(size_t index, int& next_descent, uint32_t& settled_from_ms) {
    const Sample& sample = _samples[index];
    while (next_descent < _descent_count && _descent_ms[next_descent] <= sample.t_ms) {
        settled_from_ms = _descent_ms[next_descent] + SETTLE_MS;
        next_descent++;
    }
    if (_mode_at(sample.t_ms) != motor::MODE_POSITION) {
        settled_from_ms = sample.t_ms + SETTLE_MS;
    }
    return sample.t_ms >= settled_from_ms;
}


// The first descent's baseline, as sensing.cpp takes it: the push current of its settled replies from
// CONTACT_SETTLE_SEC to CONTACT_SETTLE_SEC + CONTACT_BASELINE_SEC
void _baselines(Analysis& analysis) {
    int next_descent = 0;
    uint32_t settled_from_ms = 0;
    float push_sum = 0.0f;
    int count = 0;
    for (size_t i = 0; i < _sample_count && _samples[i].t_ms < BASELINE_END_MS; i++) {
        const float push_a = sensing::push_current_a(_from_int16(_samples[i].q_current, CURRENT_UNIT_A),
                                                     motor::BLDC_ROTATIONS_PER_M);
        if (_settled(i, next_descent, settled_from_ms) && !isnan(push_a)) {
            push_sum += push_a;
            count++;
        }
    }
    if (count > 0) {
        analysis.baseline_a = push_sum / count;
    }
}


// The averages sensing.cpp compares, and their rises held for CONTACT_SPIKE_SAMPLES in a row. Feed push currents in
// order with add(); start_over() for a reply that isn't compared, as sensing.cpp's find_contact() does with NaN
struct HeldRise {
    float window[CONTACT_AVERAGE_REPLIES] = {};  // the latest push currents, a ring
    float rises[CONTACT_SPIKE_SAMPLES] = {};     // the latest averages' rises above the baseline, a ring
    int next_value = 0;
    int next_rise = 0;
    int filled = 0;  // values in window since the last start_over(), up to CONTACT_AVERAGE_REPLIES
    int run = 0;     // averages since the last start_over(), up to CONTACT_SPIKE_SAMPLES

    void start_over() {
        filled = 0;
        run = 0;
    }

    // The smallest rise of the last CONTACT_SPIKE_SAMPLES averages, -INFINITY until there are that many
    float add(float push_a, float baseline_a) {
        window[next_value] = push_a;
        next_value = (next_value + 1) % CONTACT_AVERAGE_REPLIES;
        filled = min(filled + 1, CONTACT_AVERAGE_REPLIES);
        if (filled < CONTACT_AVERAGE_REPLIES || isnan(baseline_a)) {
            return -INFINITY;
        }
        float sum_a = 0.0f;
        for (const float value : window) {
            sum_a += value;
        }
        rises[next_rise] = sum_a / CONTACT_AVERAGE_REPLIES - baseline_a;
        next_rise = (next_rise + 1) % CONTACT_SPIKE_SAMPLES;
        run = min(run + 1, CONTACT_SPIKE_SAMPLES);
        if (run < CONTACT_SPIKE_SAMPLES) {
            return -INFINITY;
        }
        float held = INFINITY;
        for (const float rise : rises) {
            held = fminf(held, rise);
        }
        return held;
    }
};


// Everything past the first baseline window, against the first descent's baseline (the detection keeps its baseline
// down the whole travel). Settled replies only, as the detection sees them
void _analyze(Analysis& analysis) {
    _baselines(analysis);
    HeldRise held;
    int next_descent = 0;
    uint32_t settled_from_ms = 0;
    float velocity_sum = 0.0f;
    for (size_t i = 0; i < _sample_count; i++) {
        const Sample& sample = _samples[i];
        if (i > 0) {
            analysis.max_gap_ms = max(analysis.max_gap_ms, uint32_t(sample.t_ms - _samples[i - 1].t_ms));
        }
        const float q_a = _from_int16(sample.q_current, CURRENT_UNIT_A);
        const float push_a = sensing::push_current_a(q_a, motor::BLDC_ROTATIONS_PER_M);
        const float velocity_mps = _from_int16(sample.velocity, VELOCITY_UNIT_MPS);
        if (!_settled(i, next_descent, settled_from_ms) || sample.t_ms < BASELINE_END_MS || isnan(push_a)) {
            held.start_over();
            continue;
        }
        analysis.max_held_excess_a = fmaxf(analysis.max_held_excess_a, held.add(push_a, analysis.baseline_a));
        analysis.abs_max_a = fmaxf(analysis.abs_max_a, fabsf(q_a));
        analysis.push_mean_a += push_a;
        velocity_sum += velocity_mps;
        analysis.velocity_min_mps = fminf(analysis.velocity_min_mps, velocity_mps);
        analysis.counted++;
    }
    if (analysis.counted > 0) {
        analysis.push_mean_a /= analysis.counted;
        analysis.velocity_mean_mps = velocity_sum / analysis.counted;
    }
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
    char question[160];
    snprintf(question, sizeof(question), "The plunger will descend about %.0f cm in air and come back. Is it at the "
             "top of its travel with nothing under it?", TRAVEL_LIMIT_M * 100.0f);
    bool answer = false;
    if (!bench::prompt_yes_no("plunger_clear", question, PROMPT_TIMEOUT_MS, answer) || !answer) {
        TEST_IGNORE_MESSAGE("the plunger isn't clear, or nobody answered: nothing moves");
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
    _first_descent_ms = millis();
    _last_seen_ms = _first_descent_ms;
    ErrorCode result = _start_descent();
    _moved = true;
    uint32_t max_work_us = 0;
    while (result == ErrorCode::NORMAL_OPERATION && millis() - _first_descent_ms < DESCENT_DEADLINE_MS) {
        result = _descent_tick(max_work_us);
        if (result == ErrorCode::ZEROING_FINISHED && _false_contacts < MAX_FALSE_CONTACTS) {
            _false_contacts++;
            bench::info("contact found in air %.1f mm down, %.2f s in: going on down", _deepest_m * 1000.0f,
                        (millis() - _first_descent_ms) * 1e-3f);
            result = _start_descent();
        }
    }
    const uint32_t descent_ms = millis() - _first_descent_ms;
    _return_to_top();

    bench::metric("false_contacts", _false_contacts, "count");
    bench::metric("descent_s", descent_ms * 1e-3f, "s");
    bench::metric("travel_reached_m", _deepest_m, "m");
    bench::metric("max_tick_work_us", max_work_us, "us");
    bench::metric("trace_samples", _sample_count, "count");
    bench::metric("trace_truncated", _truncated ? 1 : 0, "bit");
    TEST_ASSERT_TRUE_MESSAGE(result == ErrorCode::ERROR_ZEROING_NO_CONTACT ||
                             result == ErrorCode::ERROR_ZEROING_TIMEOUT,
                             "the descent didn't end at the travel limit or zeroing's timeout (see the log)");
}


void test_current() {
    if (_sample_count == 0) {
        TEST_IGNORE_MESSAGE("no descent, see test_descent");
    }
    Analysis analysis;
    _analyze(analysis);
    bench::metric("baseline_a", analysis.baseline_a, "A");
    bench::metric("q_push_mean_a", analysis.push_mean_a, "A");
    bench::metric("q_abs_max_a", analysis.abs_max_a, "A");
    bench::metric("max_held_excess_a", analysis.max_held_excess_a, "A");
    bench::metric("threshold_margin_a", CONTACT_THRESHOLD_A - analysis.max_held_excess_a, "A");
    bench::metric("velocity_mean_mps", analysis.velocity_mean_mps, "m/s");
    bench::metric("velocity_min_mps", analysis.counted ? analysis.velocity_min_mps : 0.0f, "m/s");
    bench::metric("not_position_replies", _not_position, "count");
    bench::metric("max_reply_gap_ms", analysis.max_gap_ms, "ms");
    TEST_ASSERT_FALSE_MESSAGE(isnan(analysis.baseline_a), "no replies in the first descent's baseline window");
    TEST_ASSERT_TRUE_MESSAGE(analysis.counted > 0, "no settled replies past the baseline window");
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
    BENCH_SERIAL.print("TRACE,test_27_air_descent,t_ms,travel_mm,velocity_mm_s,q_current_a,mode\r\n");
    for (size_t i = 0; i < _sample_count; i++) {
        const Sample& sample = _samples[i];
        snprintf(line, sizeof(line), "TRACE,test_27_air_descent,%u,%.2f,%.1f,%.3f,%d\r\n",
                 static_cast<unsigned>(sample.t_ms),
                 _from_int16(sample.travel, TRAVEL_UNIT_M) * 1000.0f,
                 _from_int16(sample.velocity, VELOCITY_UNIT_MPS) * 1000.0f,
                 _from_int16(sample.q_current, CURRENT_UNIT_A), _mode_at(sample.t_ms));
        BENCH_SERIAL.print(line);
    }
    TEST_ASSERT_FALSE_MESSAGE(_truncated, "the trace ran out of room: raise MAX_SAMPLES if RAM allows");
    TEST_ASSERT_TRUE_MESSAGE(_not_position <= MAX_RESTARTS, "more restarts than the trace keeps: the later ones "
                                                            "show as position mode");
}


void test_moved_as_expected() {
    if (!_moved) {
        TEST_IGNORE_MESSAGE("nothing moved");
    }
    char question[160];
    snprintf(question, sizeof(question), "Did the plunger go down about %.0f cm, then back up to the top?",
             _deepest_m * 100.0f);
    bool answer = false;
    if (!bench::prompt_yes_no("moved_as_expected", question, PROMPT_TIMEOUT_MS, answer)) {
        TEST_IGNORE_MESSAGE("nobody answered");
    }
    TEST_ASSERT_TRUE_MESSAGE(answer, "the plunger didn't move as the firmware thinks: check motor.h's BLDC_GEAR_RATIO "
                                     "sign (direction) and BALL_SCREW_LEAD_M (distance)");
}


void setup() {
    bench::begin("test_27_air_descent");
    UNITY_BEGIN();
    RUN_TEST(test_setup);
    RUN_TEST(test_descent);
    RUN_TEST(test_current);
    RUN_TEST(test_back_to_top);
    RUN_TEST(test_print_trace);
    RUN_TEST(test_moved_as_expected);
    UNITY_END();
    bench::end();
}


void loop() {}
