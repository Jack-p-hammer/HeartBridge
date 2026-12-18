// HMI.cpp
#include "HMI.h"

#include <math.h>
#include <string.h>
#include "debug_print.h"
#include "pins.h"
#include "screens.h"

namespace HMI {
namespace {

// Laser PWM, on TIM15 channel 1 (see pins.h)
constexpr uint32_t LASER_PWM_FREQUENCY_HZ = 25000;
constexpr uint32_t LASER_PWM_DUTY_PERCENT = 100;  // percent on (fully on for now)
constexpr uint32_t LASER_TIMER_CHANNEL = 1;

// Shared lockout: after an accepted button event, ignore both buttons for this long
constexpr uint32_t BUTTON_LOCKOUT_MS = 1000;

// The prompt .wav files end in silence, so audio_finished() reports a prompt finished this long before its file ends.
// Measured below -50 dBFS (2026-12-16): 0.10 to 0.26 s. This is the shortest waited-on one (kneelFailure.wav, 0.100 s)
// rounded down, so the others are reported up to 0.16 s late. test_06_hmi re-measures the files
constexpr uint32_t AUDIO_TRAILING_SILENCE_MS = 100;
// The longest repeat delay set_audio() sends: the most the screens take (their audio.h's MAX_REPEAT_MS)
constexpr float AUDIO_MAX_REPEAT_DELAY_SEC = 600.0f;

const char* const IMAGE_FILES[] = {
#define X(name, file) file,
    IMAGE_LIST(X)
#undef X
};

const char* const AUDIO_PROMPT_FILES[] = {
#define X(name, file) file,
    AUDIO_PROMPT_LIST(X)
#undef X
};
constexpr int IMAGE_COUNT = sizeof(IMAGE_FILES) / sizeof(IMAGE_FILES[0]);
constexpr int AUDIO_PROMPT_COUNT = sizeof(AUDIO_PROMPT_FILES) / sizeof(AUDIO_PROMPT_FILES[0]);
constexpr size_t BODY_CHARS = 48;  // a command body's buffer, as screens.cpp's: at most 47 characters and the '\0'
// draw_timer()'s body always fits: the most seconds a uint32_t holds
static_assert(sizeof("TMR,4294967295") <= BODY_CHARS, "draw_timer()'s body must fit");

constexpr char ERROR_NAME_PREFIX[] = "ERROR_";  // left out on the screens, where "DEVICE ERROR" already says it

HardwareTimer _laser_timer(TIM15);

// Audio prompt state: whether one is set (until stop_audio()). Its timing comes from the screens' replies, see
// audio_finished()
bool _audio_playing = false;

// Button state. Each reader remembers whether its button(s) were held on its last read
uint32_t _last_press_ms = 0;  // millis() of the last accepted button event (starts the shared lockout)
bool _lockout_started = false;  // false until the first accepted button event, so the lockout doesn't apply at power-up
bool _next_held = false;   // Next button was held on the last next_button_pressed() read
bool _pause_held = false;  // Pause button was held on the last pause_button_pressed() read
bool _both_held = false;   // Both buttons were held on the last both_buttons_pressed() read


// Whether the shared button lockout has expired. An accepted event on either button (or both) locks out both, which
// also swallows contact bounce
bool _button_timed_out() {
    return !_lockout_started || millis() - _last_press_ms >= BUTTON_LOCKOUT_MS;
}


void _start_lockout() {
    _last_press_ms = millis();
    _lockout_started = true;
}


// Read a button and check whether it was just released. Returns whether the button is held now, and whether this read
// is an accepted release (held last read, released now, and outside the lockout)
std::pair<bool, bool> _button_released(uint32_t pin, bool was_held) {
    const bool held = digitalRead(pin) == LOW;  // Button is active low
    const bool released = was_held && !held && _button_timed_out();
    if (released) {
        _start_lockout();
    }
    return {held, released};
}

// Send a command body that snprintf() returned length for to the screens in use. Refused whole if snprintf() failed or
// cut it short, so no screen gets a wrong value
ErrorCode _send(screens::CommandKind kind, const char* body, int length) {
    if (length < 0 || static_cast<size_t>(length) >= BODY_CHARS) {
        LOG_ERROR("Screen command too long or unformattable, not sent: \"%s\"", body);
        return ErrorCode::INTERNAL_ERROR;
    }
    return screens::send_to_all(kind, body);
}

}  // namespace


ErrorCode init_HMI() {
    LOG_DEBUG("Initializing HMI...");

    // Buttons as inputs with pull-ups (active low)
    pinMode(NEXT_BTN_PIN, INPUT_PULLUP);
    pinMode(PAUSE_BTN_PIN, INPUT_PULLUP);

    // Button LEDs and the laser as outputs, off
    for (uint32_t pin : {NEXT_ENABLE_PIN, PAUSE_ENABLE_PIN}) {
        pinMode(pin, OUTPUT);
        digitalWrite(pin, LOW);
    }
    const ErrorCode error = disable_lasers();
    if (error != ErrorCode::NORMAL_OPERATION) {
        return error;
    }

    return screens::init();
}


void update() {
    screens::update();
}


ErrorCode check_screens() {
    return screens::get_last_error();
}


ErrorCode set_image(Image image) {
    const int index = static_cast<int>(image);
    if (index < 0 || index >= IMAGE_COUNT) {
        LOG_ERROR("No image %d", index);
        return ErrorCode::INTERNAL_ERROR;
    }
    char body[BODY_CHARS];
    const int length = snprintf(body, sizeof(body), "IMG,%s", IMAGE_FILES[index]);
    return _send(screens::CommandKind::IMG, body, length);
}


ErrorCode clear_screen() {
    return screens::send_to_all(screens::CommandKind::CLR, "CLR");
}


ErrorCode draw_voltage(std::optional<float> voltage_v) {
    if (!voltage_v) {
        return screens::send_to_all(screens::CommandKind::VLT, "VLT,-");
    }
    if (!isfinite(*voltage_v)) {
        LOG_ERROR("Voltage %f not drawn: not a number", static_cast<double>(*voltage_v));
        return ErrorCode::INTERNAL_ERROR;
    }
    char body[BODY_CHARS];
    const int length = snprintf(body, sizeof(body), "VLT,%.1f", static_cast<double>(*voltage_v));
    return _send(screens::CommandKind::VLT, body, length);
}


ErrorCode stop_audio() {
    _audio_playing = false;
    return screens::send_to_all(screens::CommandKind::AUDSTOP, "AUDSTOP");
}


ErrorCode draw_timer(uint32_t elapsed_sec) {
    char body[BODY_CHARS];
    (void)snprintf(body, sizeof(body), "TMR,%lu", (unsigned long)elapsed_sec);  // always fits, see BODY_CHARS
    return screens::send_to_all(screens::CommandKind::TMR, body);
}


ErrorCode draw_error_code(ErrorCode error, CPRState state) {
    const char* name = error_name(error);
    if (strncmp(name, ERROR_NAME_PREFIX, strlen(ERROR_NAME_PREFIX)) == 0) {
        name += strlen(ERROR_NAME_PREFIX);
    }
    char body[BODY_CHARS];
    const int length = snprintf(body, sizeof(body), "CODE,%s,%s", name, state_name(state));
    return _send(screens::CommandKind::CODE, body, length);
}


ErrorCode set_audio(AudioPrompt prompt, float repeat_delay_sec) {
    if (repeat_delay_sec > AUDIO_MAX_REPEAT_DELAY_SEC) {
        LOG_ERROR("Audio prompt repeat delay %f s is past the screens' %f s", static_cast<double>(repeat_delay_sec),
                  static_cast<double>(AUDIO_MAX_REPEAT_DELAY_SEC));
        return ErrorCode::INTERNAL_ERROR;
    }
    // Written so NaN counts as no delay
    const uint32_t repeat_delay_ms = repeat_delay_sec > 0.0f ? static_cast<uint32_t>(lroundf(repeat_delay_sec * 1000.0f)) : 0;
    const int index = static_cast<int>(prompt);
    if (index < 0 || index >= AUDIO_PROMPT_COUNT) {
        LOG_ERROR("No audio prompt %d", index);
        return ErrorCode::INTERNAL_ERROR;
    }
    char body[BODY_CHARS];
    const int length = snprintf(body, sizeof(body), "AUD,%s,%lu", AUDIO_PROMPT_FILES[index],
                                (unsigned long)repeat_delay_ms);
    const ErrorCode error = _send(screens::CommandKind::AUD, body, length);
    if (error == ErrorCode::NORMAL_OPERATION) {
        _audio_playing = true;
    }
    return error;
}


ErrorCode set_image_audio(Image image, AudioPrompt prompt, float repeat_delay_sec) {
    const ErrorCode error = set_image(image);
    if (error != ErrorCode::NORMAL_OPERATION) {
        return error;
    }
    return set_audio(prompt, repeat_delay_sec);
}


ErrorCode enable_lasers() {
    _laser_timer.setPWM(LASER_TIMER_CHANNEL, LASER_PWM_PIN, LASER_PWM_FREQUENCY_HZ, LASER_PWM_DUTY_PERCENT);
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode disable_lasers() {
    _laser_timer.pause();
    // The core's setPWM() only hands the pin back to the timer when the channel isn't already in PWM mode, so mark it
    // disabled (NC leaves the pin alone). Without this, enable_lasers() restarts the timer with the pin still a GPIO
    _laser_timer.setMode(LASER_TIMER_CHANNEL, TIMER_OUTPUT_DISABLED, NC);
    // Hold the pin low rather than rely on how the timer leaves it once PWM stops. enable_lasers() restarts PWM
    pinMode(LASER_PIN, OUTPUT);
    digitalWrite(LASER_PIN, LOW);
    return ErrorCode::NORMAL_OPERATION;
}


bool audio_finished() {
    if (!_audio_playing) {
        return true;
    }
    // Finished once the speech has played on every screen in use. A screen that hasn't replied yet hasn't started
    for (int index = 0; index < screens::SCREEN_COUNT; index++) {
        if (!screens::in_use(index)) {
            continue;
        }
        const screens::AudioReply reply = screens::get_audio_reply(index);
        if (!reply.replied) {
            return false;
        }
        const uint32_t speech_ms = reply.length_ms > AUDIO_TRAILING_SILENCE_MS ? reply.length_ms - AUDIO_TRAILING_SILENCE_MS : 0;
        if (millis() - reply.reply_ms < speech_ms) {
            return false;
        }
    }
    return true;
}


ErrorCode enable_next_button() {
    digitalWrite(NEXT_ENABLE_PIN, HIGH);
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode disable_next_button() {
    _next_held = false;
    digitalWrite(NEXT_ENABLE_PIN, LOW);
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode enable_pause_button() {
    digitalWrite(PAUSE_ENABLE_PIN, HIGH);
    return ErrorCode::NORMAL_OPERATION;
}


ErrorCode disable_pause_button() {
    _pause_held = false;
    digitalWrite(PAUSE_ENABLE_PIN, LOW);
    return ErrorCode::NORMAL_OPERATION;
}


std::pair<ErrorCode, bool> next_button_pressed() {
    bool released = false;
    std::tie(_next_held, released) = _button_released(NEXT_BTN_PIN, _next_held);
    return {ErrorCode::NORMAL_OPERATION, released};
}


std::pair<ErrorCode, bool> pause_button_pressed() {
    bool released = false;
    std::tie(_pause_held, released) = _button_released(PAUSE_BTN_PIN, _pause_held);
    return {ErrorCode::NORMAL_OPERATION, released};
}


std::pair<ErrorCode, bool> both_buttons_pressed() {
    // Buttons are active low
    const bool both_held = digitalRead(NEXT_BTN_PIN) == LOW && digitalRead(PAUSE_BTN_PIN) == LOW;
    if (!both_held) {
        _both_held = false;
        return {ErrorCode::NORMAL_OPERATION, false};
    }
    // A dual hold that starts inside the lockout isn't latched, so it trips as soon as the lockout ends
    if (_both_held || !_button_timed_out()) {
        return {ErrorCode::NORMAL_OPERATION, false};
    }
    _both_held = true;
    _start_lockout();
    return {ErrorCode::NORMAL_OPERATION, true};
}

}  // namespace HMI
