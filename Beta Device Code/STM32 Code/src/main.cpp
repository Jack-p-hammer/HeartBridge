// main.cpp
// The CPR machine's state machine, the port of the Pi's main.py. Runs from setup() and never returns: Arduino's loop()
// is unused.
#include <Arduino.h>
#include <math.h>
#include <optional>
#include <tuple>

#include "actuation.h"
#include "debug_print.h"
#include "HMI.h"
#include "motor.h"
#include "pins.h"
#include "pmm.h"
#include "sensing.h"
#include "Enums/error_codes.h"
#include "Enums/states.h"

namespace {

constexpr uint32_t LOOP_TICK_MS = 50;  // 50 ms per tick, 20 Hz
constexpr uint32_t SERVICE_POLL_US = 100;  // the wait between services while a tick is waited out
constexpr uint32_t SERVICE_POLLS = LOOP_TICK_MS * 1000 / SERVICE_POLL_US + 1;  // more than a tick allows

// Unfold animation frames, cycled every UNFOLD_FRAME_MS
const HMI::Image UNFOLD_FRAMES[] = {HMI::Image::UNFOLD_1, HMI::Image::UNFOLD_2, HMI::Image::UNFOLD_3,
                                    HMI::Image::UNFOLD_4};
constexpr size_t UNFOLD_FRAME_COUNT = sizeof(UNFOLD_FRAMES) / sizeof(UNFOLD_FRAMES[0]);
constexpr uint32_t UNFOLD_FRAME_MS = 500;  // 2 frames per second

constexpr uint32_t STATUS_LED_BLINK_MS = 500;  // the MCU board's green LED blinks at this half-period while the loop runs

// Recoverable errors and the state each one forces the machine into
struct ErrorRoute {
    ErrorCode error;
    CPRState state;
};
constexpr ErrorRoute ERROR_STATE_MAP[] = {
    {ErrorCode::INTERNAL_ERROR,            CPRState::ABORT},
    {ErrorCode::ERROR_CAN_INIT_FAILED,     CPRState::ABORT},
    {ErrorCode::ERROR_MOTOR_NO_REPLY,      CPRState::ABORT},
    {ErrorCode::ERROR_MOTOR_NOT_ENABLED,   CPRState::ABORT},
    {ErrorCode::ERROR_LOOP_STALLED,        CPRState::ABORT},
    {ErrorCode::ERROR_MOTOR_UNDERVOLTAGE,  CPRState::ABORT},
    {ErrorCode::ERROR_MOTOR_OVERVOLTAGE,   CPRState::ABORT},
    {ErrorCode::ERROR_MOTOR_OVERTEMP,      CPRState::ABORT},
    {ErrorCode::ERROR_MOTOR_FAULT_OTHER,   CPRState::ABORT},
    {ErrorCode::ERROR_MOTOR_BAD_TARGET,    CPRState::ABORT},
    {ErrorCode::ERROR_SCREEN1_NO_REPLY,    CPRState::ABORT},
    {ErrorCode::ERROR_SCREEN2_NO_REPLY,    CPRState::ABORT},
    {ErrorCode::ERROR_SCREEN_DRAW_FAILED,  CPRState::ABORT},
    {ErrorCode::ERROR_SCREEN_AUDIO_FAILED, CPRState::ABORT},
    {ErrorCode::ERROR_SCREEN_BAD_COMMAND,  CPRState::ABORT},
    {ErrorCode::ERROR_SCREEN_QUEUE_FULL,   CPRState::ABORT},
    {ErrorCode::ERROR_PMM_NO_REPLY,        CPRState::ABORT},
    {ErrorCode::ERROR_BATTERY_NO_REPLY,    CPRState::ABORT},
    {ErrorCode::ERROR_BATTERY_LOW,         CPRState::ABORT},
    {ErrorCode::ERROR_IMU_U5_NO_REPLY,     CPRState::ABORT},
    {ErrorCode::ERROR_IMU_U6_NO_REPLY,     CPRState::ABORT},
    {ErrorCode::ERROR_IMU_SETUP_FAILED,    CPRState::ABORT},
    {ErrorCode::ERROR_IMU_MOVED,           CPRState::ABORT},
    {ErrorCode::ERROR_IMU_NOT_VERTICAL,    CPRState::ABORT},
    {ErrorCode::ERROR_IMU_DISAGREE,        CPRState::ABORT},
    {ErrorCode::ERROR_IMU_KNEEL_FAILURE,   CPRState::KNEEL_FAILURE},
    {ErrorCode::ERROR_ZEROING_NO_CONTACT,  CPRState::ABORT},
    {ErrorCode::ERROR_ZEROING_TIMEOUT,     CPRState::ABORT},
};

// Errors that end the main loop and halt
constexpr ErrorCode FATAL_ERRORS[] = {
    ErrorCode::EXIT_UNKNOWN,
    ErrorCode::ERROR_UNKNOWN_IMAGE,
};


// The state ERROR_STATE_MAP routes an error to, none if it isn't there
std::optional<CPRState> _routed_state(ErrorCode error) {
    for (const ErrorRoute& route : ERROR_STATE_MAP) {
        if (route.error == error) {
            return route.state;
        }
    }
    return std::nullopt;
}


bool _is_fatal(ErrorCode error) {
    for (ErrorCode fatal : FATAL_ERRORS) {
        if (fatal == error) {
            return true;
        }
    }
    return false;
}


// Everything that runs on every pass of the main loop, not just once a tick: the motor's command cycle, the screens'
// link, the PMM's polling and the status LED's blink
void _service() {
    motor::update();
    HMI::update();
    pmm::update();
    digitalWrite(STATUS_LED_PIN, (millis() / STATUS_LED_BLINK_MS) % 2 ? HIGH : LOW);
}


// Run the main state-machine loop for the CPR machine. Only returns on a fatal error
ErrorCode run_state_machine() {
    CPRState state = CPRState::INIT_STARTUP;
    std::optional<CPRState> prev_state;
    ErrorCode error = ErrorCode::NORMAL_OPERATION;
    ErrorCode abort_error = ErrorCode::NORMAL_OPERATION;  // what caused ABORT, for its screen
    CPRState abort_source = state;  // the state it happened in

    // Total CPR time: time in COMPRESSION summed over all runs. Pause and kneel failure freeze it, RESET_DEVICE zeroes it
    uint32_t cpr_elapsed_ms = 0;
    std::optional<uint32_t> compression_start_ms;  // millis() at the start of the current run, none while not compressing
    // Whether the timer is drawn since entering COMPRESSION (false forces a redraw), and the whole seconds drawn on it.
    // Not a std::optional, like voltage_shown below
    bool timer_shown = false;
    uint32_t shown_sec = 0;

    // Unfold animation position, reset on entering UNFOLD_CUT_CLOTHES
    size_t frame_idx = 0;
    uint32_t last_frame_ms = 0;  // millis() when the current frame was shown

    bool pause_lasers_on = false;  // Whether Pause has toggled the lasers on in PAUSE, reset on entering PAUSE

    // Whether the battery voltage shows in WAIT, and the value drawn, in tenths of a volt. Next toggles it, entering
    // WAIT hides it. Not a std::optional: GCC 12 warns (-Wmaybe-uninitialized) on comparing one here
    bool voltage_shown = false;
    long shown_decivolts = 0;

    while (!_is_fatal(error)) {
        const uint32_t loop_start_ms = millis();
        _service();

        // Route a recoverable error to its state. States reach this by `continue`-ing on any error. An error that isn't
        // in ERROR_STATE_MAP (fatal ones have left the loop already) aborts, so it can't be lost to the checks below
        if (error != ErrorCode::NORMAL_OPERATION) {
            std::optional<CPRState> routed = _routed_state(error);
            if (!routed) {
                LOG_ERROR("Error %s has no route in ERROR_STATE_MAP, aborting", error_name(error));
                routed = CPRState::ABORT;
            }
            LOG_WARNING("Error occurred: %s in %s, forcing state to %s", error_name(error), state_name(state),
                        state_name(*routed));
            // Only the error that enters ABORT: one during it (e.g. a failed retract) doesn't hide the cause
            if (*routed == CPRState::ABORT && state != CPRState::ABORT) {
                abort_error = error;
                abort_source = state;
            }
            state = *routed;
            error = ErrorCode::NORMAL_OPERATION;
        }

        // The motor, a screen or the PMM not responding aborts from every state. Skipped in INIT_STARTUP, before
        // they're up (it only leaves once init_sensors() has had a moteus reply), and in ABORT, where this leads
        if (state != CPRState::INIT_STARTUP && state != CPRState::ABORT) {
            error = actuation::check_motor();
            if (error != ErrorCode::NORMAL_OPERATION) continue;
            error = HMI::check_screens();
            if (error != ErrorCode::NORMAL_OPERATION) continue;
            error = pmm::get_last_error();
            if (error != ErrorCode::NORMAL_OPERATION) continue;
        }

        // --- State machine ---
        // Each state runs its setup on entry (state != prev_state), then its loop every tick until it exits.
        // current_state is fixed for the tick, since state can change mid-tick
        const CPRState current_state = state;

        // Every state change turns off both buttons. Each state turns its own back on (and reads them) only once its
        // audio prompt has played through once, except Pause in COMPRESSION and Next in WAIT (which has no prompt),
        // which are on from the start.
        // Skipped in INIT_STARTUP, before the buttons' GPIO is initialized. Leaving PAUSE by any route, errors
        // included, also turns off the lasers its Pause button may have turned on
        if (current_state != prev_state) {
            LOG_DEBUG("State: %s", state_name(current_state));
            if (current_state != CPRState::INIT_STARTUP) {
                error = HMI::disable_next_button();
                if (error != ErrorCode::NORMAL_OPERATION) continue;
                error = HMI::disable_pause_button();
                if (error != ErrorCode::NORMAL_OPERATION) continue;
            }
            if (prev_state == CPRState::PAUSE) {
                error = HMI::disable_lasers();
                if (error != ErrorCode::NORMAL_OPERATION) continue;
            }
        }

        switch (current_state) {
            case CPRState::INIT_STARTUP:
                // Power-cycle setup, then straight to WAIT
                if (state != prev_state) {
                    error = actuation::init_motor();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    error = HMI::init_HMI();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    // The PMM before the IMUs, on their I2C3: it waits out the PMM's battery authentication with the
                    // bus quiet
                    error = sensing::init_i2c3_bus();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    error = pmm::init(sensing::get_i2c3_bus());
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    error = sensing::init_sensors();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    error = sensing::battery_check();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    state = CPRState::WAIT;
                }
                break;

            case CPRState::WAIT: {
                // The device hangs on the wall supply, like a fire extinguisher, with the PMM keeping the battery
                // topped up. Device moves from wait as soon as a disconnect from the wall is detected. Until then,
                // Next shows or hides the battery voltage on the black screen
                if (state != prev_state) {
                    error = HMI::clear_screen();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    voltage_shown = false;  // the clear erased it
                    LOG_DEBUG("Waiting to be taken off the wall supply");
                    LOG_DEBUG("Press Next to show or hide the battery voltage");
                }

                // Loop. WAIT has no audio prompt of its own, so neither leaving nor Next waits for audio. STARTUP's
                // prompt cuts off whatever was still playing
                bool off_wall = false;
                std::tie(error, off_wall) = sensing::off_wall_power();
                if (error != ErrorCode::NORMAL_OPERATION) continue;
                if (off_wall) {
                    LOG_INFO("Off the wall supply, starting");
                    state = CPRState::STARTUP;
                    break;
                }

                error = HMI::enable_next_button();
                if (error != ErrorCode::NORMAL_OPERATION) continue;
                bool next_pressed = false;
                std::tie(error, next_pressed) = HMI::next_button_pressed();
                if (error != ErrorCode::NORMAL_OPERATION) continue;

                // Next while the voltage shows erases it
                if (next_pressed && voltage_shown) {
                    error = HMI::draw_voltage(std::nullopt);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    voltage_shown = false;
                    LOG_INFO("Battery voltage hidden");
                    break;
                }

                // Next while it's hidden draws it. While it shows, it's redrawn only when the shown tenth changes
                if (next_pressed || voltage_shown) {
                    float battery_v = 0.0f;
                    std::tie(error, battery_v) = sensing::get_battery_voltage();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    const long decivolts = lroundf(battery_v * 10.0f);
                    if (!voltage_shown || shown_decivolts != decivolts) {
                        // Drawn from the rounded value, so the screens show the tenth compared here
                        error = HMI::draw_voltage(static_cast<float>(decivolts) / 10.0f);
                        if (error != ErrorCode::NORMAL_OPERATION) continue;
                        voltage_shown = true;
                        shown_decivolts = decivolts;
                    }
                    if (next_pressed) {
                        LOG_INFO("Battery voltage shown: %.1f V", battery_v);
                    }
                }
                break;
            }

            case CPRState::STARTUP:
                // Setup
                if (state != prev_state) {
                    error = HMI::set_image_audio(HMI::Image::STARTUP, HMI::AudioPrompt::STARTUP);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                }

                // Loop
                if (HMI::audio_finished()) {
                    state = CPRState::UNFOLD_CUT_CLOTHES;
                }
                break;

            case CPRState::UNFOLD_CUT_CLOTHES:
                // Setup
                if (state != prev_state) {
                    frame_idx = 0;
                    last_frame_ms = millis();
                    error = HMI::set_image_audio(UNFOLD_FRAMES[frame_idx], HMI::AudioPrompt::UNFOLD);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                }

                // Loop
                // Advance the animation with set_image, so the audio prompt isn't restarted
                if (millis() - last_frame_ms >= UNFOLD_FRAME_MS) {
                    frame_idx = (frame_idx + 1) % UNFOLD_FRAME_COUNT;
                    last_frame_ms = millis();
                    error = HMI::set_image(UNFOLD_FRAMES[frame_idx]);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                }

                // Next is only enabled once the audio prompt has played through once
                if (HMI::audio_finished()) {
                    error = HMI::enable_next_button();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    bool next_pressed = false;
                    std::tie(error, next_pressed) = HMI::next_button_pressed();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    if (next_pressed) {
                        // Placeholder until the hinge limit switches are fitted, see sensing::check_hinges()
                        error = sensing::check_hinges();
                        if (error != ErrorCode::NORMAL_OPERATION) continue;
                        state = CPRState::ALIGNMENT;
                    }
                }
                break;

            case CPRState::ALIGNMENT:
                // Setup
                if (state != prev_state) {
                    error = HMI::enable_lasers();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    error = HMI::set_image_audio(HMI::Image::ALIGNMENT, HMI::AudioPrompt::ALIGNMENT);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                }

                // Loop
                // Next is only enabled once the audio prompt has played through once
                if (HMI::audio_finished()) {
                    error = HMI::enable_next_button();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    bool next_pressed = false;
                    std::tie(error, next_pressed) = HMI::next_button_pressed();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    if (next_pressed) {
                        error = HMI::disable_lasers();
                        if (error != ErrorCode::NORMAL_OPERATION) continue;
                        state = CPRState::KNEELING;
                    }
                }
                break;

            case CPRState::KNEELING:
                // Setup
                if (state != prev_state) {
                    error = HMI::set_image_audio(HMI::Image::KNEELING, HMI::AudioPrompt::KNEELING);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                }

                // Loop
                // Next is only enabled once the audio prompt has played through once
                if (HMI::audio_finished()) {
                    error = HMI::enable_next_button();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    bool next_pressed = false;
                    std::tie(error, next_pressed) = HMI::next_button_pressed();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    if (next_pressed) {
                        state = CPRState::ZEROING;
                    }
                }
                break;

            case CPRState::ZEROING:
                // Setup
                if (state != prev_state) {
                    error = HMI::set_image_audio(HMI::Image::ZEROING, HMI::AudioPrompt::ZEROING);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;

                    error = actuation::init_zeroing();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                }

                // Loop
                // Zero until actuation reports ZEROING_FINISHED
                error = actuation::zeroing();
                if (error != ErrorCode::NORMAL_OPERATION && error != ErrorCode::ZEROING_FINISHED) continue;

                if (error == ErrorCode::ZEROING_FINISHED) {
                    error = sensing::zero_position();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    state = CPRState::COMPRESSION;
                }
                break;

            case CPRState::COMPRESSION: {
                // Setup
                if (state != prev_state) {
                    // No audio lockout on Pause: compressions must be pausable right away
                    error = HMI::enable_pause_button();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    error = HMI::set_image_audio(HMI::Image::COMPRESSION, HMI::AudioPrompt::COMPRESSION);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    // Restarts the waveform on every entry. The timer is drawn on the first loop tick
                    uint32_t start_ms = 0;
                    std::tie(error, start_ms) = actuation::init_compressions();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    compression_start_ms = start_ms;
                    timer_shown = false;
                }

                // Loop
                error = actuation::compressions();
                if (error != ErrorCode::NORMAL_OPERATION) continue;

                // Setup always sets this; only narrows the type
                if (!compression_start_ms) {
                    compression_start_ms = millis();
                }

                // Redraw only when the displayed second changes
                const uint32_t run_ms = millis() - *compression_start_ms;
                const uint32_t total_sec = (cpr_elapsed_ms + run_ms) / 1000;
                if (!timer_shown || shown_sec != total_sec) {
                    error = HMI::draw_timer(total_sec);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    timer_shown = true;
                    shown_sec = total_sec;
                }

                bool pause_pressed = false;
                std::tie(error, pause_pressed) = HMI::pause_button_pressed();
                if (error != ErrorCode::NORMAL_OPERATION) continue;
                if (pause_pressed) {
                    // Bank this run so the timer resumes from the total
                    cpr_elapsed_ms += millis() - *compression_start_ms;
                    compression_start_ms.reset();
                    LOG_INFO("CPR paused at %.1f s total", cpr_elapsed_ms / 1000.0f);
                    state = CPRState::PAUSE;
                }
                break;
            }

            case CPRState::PAUSE:
                // Setup
                if (state != prev_state) {
                    // The lasers are off here: ALIGNMENT turns them off on Next, and leaving PAUSE always does
                    pause_lasers_on = false;

                    error = actuation::pause_compressions();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;

                    error = HMI::set_image_audio(HMI::Image::PAUSE, HMI::AudioPrompt::PAUSE);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;

                    LOG_DEBUG("Device Paused");
                    LOG_DEBUG("Press Next to resume, Pause to toggle the lasers, or Next and Pause together to reset");
                }

                // Loop
                // TODO: Track kneel failure during pause

                // Both buttons wait for the audio prompt. With the state change forgetting any held press and the
                // readers tripping on release, the Pause press that paused can't also toggle the lasers
                if (!HMI::audio_finished()) {
                    break;
                }
                error = HMI::enable_pause_button();
                if (error != ErrorCode::NORMAL_OPERATION) continue;
                error = HMI::enable_next_button();
                if (error != ErrorCode::NORMAL_OPERATION) continue;

                // Dual press is read first: it trips while both are held, before either's release. The state change
                // then disables both buttons, so letting go isn't read as a resume or a laser toggle
                {
                    bool both_pressed = false;
                    std::tie(error, both_pressed) = HMI::both_buttons_pressed();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    if (both_pressed) {
                        LOG_INFO("Next and Pause pressed together, resetting device");
                        state = CPRState::RESET_DEVICE;
                        break;
                    }
                }

                // Next alone resumes
                {
                    bool next_pressed = false;
                    std::tie(error, next_pressed) = HMI::next_button_pressed();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    if (next_pressed) {
                        state = CPRState::COMPRESSION;
                        break;
                    }
                }

                // Pause alone toggles the lasers
                {
                    bool pause_pressed = false;
                    std::tie(error, pause_pressed) = HMI::pause_button_pressed();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    if (pause_pressed) {
                        error = pause_lasers_on ? HMI::disable_lasers() : HMI::enable_lasers();
                        if (error != ErrorCode::NORMAL_OPERATION) continue;
                        pause_lasers_on = !pause_lasers_on;
                        LOG_INFO("Lasers %s", pause_lasers_on ? "on" : "off");
                    }
                }
                break;

            case CPRState::KNEEL_FAILURE: {
                // Setup
                if (state != prev_state) {
                    LOG_WARNING("Kneel failure tripped (see the failed IMU check above)");
                    // Bank the interrupted run into the CPR timer, like a pause, if compressions were running
                    if (compression_start_ms) {
                        cpr_elapsed_ms += millis() - *compression_start_ms;
                        compression_start_ms.reset();
                        LOG_INFO("CPR stopped by kneel failure at %.1f s total", cpr_elapsed_ms / 1000.0f);
                    }

                    error = HMI::set_image_audio(HMI::Image::KNEEL_FAILURE, HMI::AudioPrompt::KNEEL_FAILURE);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                }

                // Loop
                // Retract the plunger to the top every tick until home, so the next zeroing starts from the top of
                // the ball screw. It doesn't read the sensors, so the kneel failure that got here (which can still be
                // showing) doesn't re-route here
                bool retreat_success = false;
                std::tie(error, retreat_success) = actuation::retract_plunger();
                if (error != ErrorCode::NORMAL_OPERATION) continue;

                // Next is only enabled once the plunger is home and the audio prompt has played through once
                if (retreat_success && HMI::audio_finished()) {
                    error = HMI::enable_next_button();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    bool next_pressed = false;
                    std::tie(error, next_pressed) = HMI::next_button_pressed();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    if (next_pressed) {
                        state = CPRState::ALIGNMENT;  // must re-confirm position before resuming
                    }
                }
                break;
            }

            case CPRState::RESET_DEVICE: {
                // Setup
                if (state != prev_state) {
                    LOG_INFO("Resetting device to WAIT");
                    error = actuation::abort_compressions();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    cpr_elapsed_ms = 0;
                }

                // Non-blocking: retract every tick until home, then back to WAIT
                bool retreat_success = false;
                std::tie(error, retreat_success) = actuation::retract_plunger();
                if (error != ErrorCode::NORMAL_OPERATION) continue;

                if (retreat_success) {
                    state = CPRState::WAIT;
                }
                break;
            }

            case CPRState::ABORT:
                // Setup
                if (state != prev_state) {
                    digitalWrite(FAULT_LED_PIN, HIGH);
                    // Errors still checked, in case of a fatal one
                    error = actuation::abort_compressions();
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    error = HMI::set_image_audio(HMI::Image::ABORT, HMI::AudioPrompt::ABORT);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    error = HMI::draw_error_code(abort_error, abort_source);
                    if (error != ErrorCode::NORMAL_OPERATION) continue;
                    LOG_ERROR("Abort state tripped");
                }

                // Loop
                // retract_plunger() is non-blocking, so call it every tick. No continue on failure: the error routes
                // back to ABORT next tick, but prev_state is recorded first so setup doesn't re-run, and the tick waits
                std::tie(error, std::ignore) = actuation::retract_plunger();

                // Halt: only a power cycle exits this state
                break;

            default:
                error = ErrorCode::EXIT_UNKNOWN;
                break;
        }

        // Wait out the rest of the LOOP_TICK_MS tick, servicing the motor and screens meanwhile
        prev_state = current_state;
        for (uint32_t poll = 0; poll < SERVICE_POLLS && millis() - loop_start_ms < LOOP_TICK_MS; poll++) {
            _service();
            delayMicroseconds(SERVICE_POLL_US);
        }
    }
    return error;
}

}  // namespace


void setup() {
    debug_print_begin();
    pinMode(STATUS_LED_PIN, OUTPUT);
    pinMode(FAULT_LED_PIN, OUTPUT);
    digitalWrite(STATUS_LED_PIN, LOW);
    digitalWrite(FAULT_LED_PIN, LOW);

    const ErrorCode error = run_state_machine();
    LOG_CRITICAL("Fatal error: %s", error_name(error));

    // Every fatal error can only occur after actuation::init_motor() succeeded, so the motor is live here. Keep
    // servicing it, so the abort retract completes and the moteus doesn't time out mid-command
    digitalWrite(STATUS_LED_PIN, LOW);
    digitalWrite(FAULT_LED_PIN, HIGH);
    if (actuation::abort_compressions() == ErrorCode::NORMAL_OPERATION) {
        LOG_DEBUG("Motor successfully aborted");
    } else {
        LOG_ERROR("Motor abort failed");
    }
    // Halt: only a power cycle restarts
    while (true) {
        motor::update();
    }
}


void loop() {
    // Unused: run_state_machine() never returns to here
}
