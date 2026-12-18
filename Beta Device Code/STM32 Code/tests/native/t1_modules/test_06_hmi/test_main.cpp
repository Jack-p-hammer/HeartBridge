// test_06_hmi
// Tier 1 (the module on the real tier 0 modules, over the fake hardware): HMI.cpp, the buttons and their LEDs, the
// lasers, and the screens' images and audio prompts (through the real screens.cpp to the fake smart screens). Ported
// from the Pi's test_hmi.py. Dropped with the hardware: pigpio daemon failures, pygame and the display driver choice.
// Drawing the timer and voltage moved onto the screens, so here it's the command each sends
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include <algorithm>
#include <cfloat>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iterator>
#include "with_hmi.h"

using HMI::AudioPrompt;
using HMI::Image;

namespace {

// The HMI up with both screens answering, the bus record cleared, and the clock well past power-up
void init_both() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_hmi());
    fake::screen_bus.lines.clear();
    fake::smart_screens[0].received.clear();
    fake::smart_screens[1].received.clear();
    fake::now_ms += 100000;
}

// The command bodies both screens got, checking they got the same ones
std::vector<std::string> received() {
    run_hmi_ms(20);
    TEST_ASSERT_TRUE(fake::smart_screens[0].received == fake::smart_screens[1].received);
    std::vector<std::string> bodies = fake::smart_screens[0].received;
    fake::smart_screens[0].received.clear();
    fake::smart_screens[1].received.clear();
    return bodies;
}

// A prompt's trailing silence on the screens' SD card files, in whole ms: the frames after its last sample louder than
// -50 dBFS, as HMI.cpp's AUDIO_TRAILING_SILENCE_MS was measured. Fails the test unless it's a 16-bit PCM .wav
uint32_t trailing_silence_ms(const char* file) {
    const std::filesystem::path path = std::filesystem::path("..") / "Smart Screen Code" / "src" / "audio" / file;
    std::ifstream stream(path, std::ios::binary);
    const std::vector<uint8_t> bytes((std::istreambuf_iterator<char>(stream)), std::istreambuf_iterator<char>());
    TEST_ASSERT_TRUE_MESSAGE(bytes.size() > 12 && memcmp(bytes.data(), "RIFF", 4) == 0 &&
                                 memcmp(bytes.data() + 8, "WAVE", 4) == 0, file);
    const auto le16 = [&bytes](size_t at) { return static_cast<uint32_t>(bytes[at] | (bytes[at + 1] << 8)); };
    const auto le32 = [&](size_t at) { return le16(at) | (le16(at + 2) << 16); };
    uint32_t rate = 0;
    uint32_t channels = 0;
    size_t data = 0;
    size_t data_bytes = 0;
    for (size_t at = 12; at + 8 <= bytes.size(); at += 8 + le32(at + 4) + (le32(at + 4) & 1)) {
        if (memcmp(&bytes[at], "fmt ", 4) == 0) {
            TEST_ASSERT_EQUAL_MESSAGE(1, le16(at + 8), file);    // PCM
            TEST_ASSERT_EQUAL_MESSAGE(16, le16(at + 22), file);  // bits
            channels = le16(at + 10);
            rate = le32(at + 12);
        } else if (memcmp(&bytes[at], "data", 4) == 0) {
            data = at + 8;
            data_bytes = std::min<size_t>(le32(at + 4), bytes.size() - data);
            break;
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(rate > 0 && channels > 0 && data > 0, file);
    const double loud = 32768.0 * std::pow(10.0, -50.0 / 20.0);
    const size_t frames = data_bytes / (2 * channels);
    size_t silent = 0;  // frames at the end with every channel at or under -50 dBFS
    bool quiet = true;
    while (quiet && silent < frames) {
        const size_t frame = data + (frames - 1 - silent) * 2 * channels;
        for (uint32_t channel = 0; channel < channels; channel++) {
            const int16_t sample = static_cast<int16_t>(le16(frame + 2 * channel));
            quiet = quiet && std::abs(static_cast<int>(sample)) <= loud;
        }
        if (quiet) {
            silent++;
        }
    }
    return static_cast<uint32_t>(silent * 1000 / rate);
}

void assert_received(const std::vector<std::string>& expected) {
    const std::vector<std::string> bodies = received();
    TEST_ASSERT_EQUAL(expected.size(), bodies.size());
    for (size_t i = 0; i < expected.size(); i++) {
        TEST_ASSERT_EQUAL_STRING(expected[i].c_str(), bodies[i].c_str());
    }
}

// Buttons are active low: held reads LOW
void set_buttons(bool next_held, bool pause_held) {
    fake::pin_inputs[NEXT_BTN_PIN] = next_held ? LOW : HIGH;
    fake::pin_inputs[PAUSE_BTN_PIN] = pause_held ? LOW : HIGH;
}

std::pair<ErrorCode, bool> NOT_PRESSED = {ErrorCode::NORMAL_OPERATION, false};
std::pair<ErrorCode, bool> PRESSED = {ErrorCode::NORMAL_OPERATION, true};

void assert_read(const std::pair<ErrorCode, bool>& expected, const std::pair<ErrorCode, bool>& actual) {
    TEST_ASSERT_ERROR(expected.first, actual.first);
    TEST_ASSERT_EQUAL(expected.second, actual.second);
}

// Fill the screens' queue so only free_slots are left, with the screens not answering so it stays that way
void leave_queue_slots(size_t free_slots) {
    fake::smart_screens[0].answering = false;
    fake::smart_screens[1].answering = false;
    while (screens::QUEUE_LENGTH - screens::_queue_count > free_slots) {
        screens::_enqueue(1, screens::CommandKind::TMR, "TMR,0");
    }
}

}  // namespace

void setUp() {
    reset_fakes();
    reset_screens();
    reset_hmi();
    connect_smart_screens();
}

void tearDown() {}

// --- init_HMI() ---

void test_init_hmi_sets_up_buttons_leds_and_lasers_then_the_screens() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_hmi());

    // Buttons as inputs with pull-ups (active low)
    TEST_ASSERT_EQUAL(INPUT_PULLUP, fake::pin_modes[NEXT_BTN_PIN]);
    TEST_ASSERT_EQUAL(INPUT_PULLUP, fake::pin_modes[PAUSE_BTN_PIN]);
    // LEDs and the laser as outputs, low
    for (uint32_t pin : {NEXT_ENABLE_PIN, PAUSE_ENABLE_PIN, LASER_PIN}) {
        TEST_ASSERT_EQUAL(OUTPUT, fake::pin_modes[pin]);
        TEST_ASSERT_EQUAL(LOW, fake::pin_levels[pin]);
    }
    // Laser PWM off
    TEST_ASSERT_FALSE(fake::pwm.running);
    TEST_ASSERT_EQUAL(1, fake::pwm.pause_calls);
    // Both screens pinged
    TEST_ASSERT_TRUE(fake::screen_bus.begun);
    TEST_ASSERT_EQUAL_STRING("PING", fake::smart_screens[0].received[0].c_str());
    TEST_ASSERT_EQUAL_STRING("PING", fake::smart_screens[1].received[0].c_str());
}

void test_init_hmi_fails_when_a_screen_doesnt_answer() {
    fake::smart_screens[0].answering = false;
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN1_NO_REPLY, init_hmi());
    // The buttons and lasers are set up first all the same, safe
    TEST_ASSERT_EQUAL(LOW, fake::pin_levels[LASER_PIN]);
}

// --- Button LEDs ---

void test_enable_disable_buttons_write_their_led_pins() {
    init_both();
    const struct {
        ErrorCode (*toggle)();
        uint32_t pin;
        int level;
    } cases[] = {
        {HMI::enable_next_button, NEXT_ENABLE_PIN, HIGH},
        {HMI::disable_next_button, NEXT_ENABLE_PIN, LOW},
        {HMI::enable_pause_button, PAUSE_ENABLE_PIN, HIGH},
        {HMI::disable_pause_button, PAUSE_ENABLE_PIN, LOW},
    };
    for (const auto& test_case : cases) {
        // Idempotent: twice in a row writes the same level twice
        fake::pin_writes.clear();
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, test_case.toggle());
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, test_case.toggle());
        TEST_ASSERT_EQUAL(2, fake::pin_writes.size());
        for (const auto& write : fake::pin_writes) {
            TEST_ASSERT_EQUAL_UINT32(test_case.pin, write.first);
            TEST_ASSERT_EQUAL(test_case.level, write.second);
        }
    }
}

// --- Button readers ---

void test_button_trips_on_release_not_press() {
    const struct {
        uint32_t pin;
        std::pair<ErrorCode, bool> (*reader)();
    } buttons[] = {{NEXT_BTN_PIN, HMI::next_button_pressed}, {PAUSE_BTN_PIN, HMI::pause_button_pressed}};
    for (const auto& button : buttons) {
        setUp();
        init_both();
        fake::pin_inputs[button.pin] = HIGH;
        assert_read(NOT_PRESSED, button.reader());  // idle
        fake::pin_inputs[button.pin] = LOW;
        assert_read(NOT_PRESSED, button.reader());  // pressed
        assert_read(NOT_PRESSED, button.reader());  // still held
        fake::pin_inputs[button.pin] = HIGH;
        assert_read(PRESSED, button.reader());      // released
        assert_read(NOT_PRESSED, button.reader());  // trips once per release
    }
}

void test_first_press_after_power_up_isnt_locked_out() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_hmi());
    fake::now_ms = 10;  // well inside a lockout, if there were one from time 0
    set_buttons(true, false);
    HMI::next_button_pressed();
    set_buttons(false, false);
    assert_read(PRESSED, HMI::next_button_pressed());
}

void test_button_release_ignored_inside_lockout() {
    init_both();
    auto press_and_release = []() {
        set_buttons(true, false);
        HMI::next_button_pressed();
        set_buttons(false, false);
        return HMI::next_button_pressed();
    };

    assert_read(PRESSED, press_and_release());
    fake::now_ms += HMI::BUTTON_LOCKOUT_MS / 2;
    assert_read(NOT_PRESSED, press_and_release());
    fake::now_ms += HMI::BUTTON_LOCKOUT_MS / 2 - 1;
    assert_read(NOT_PRESSED, press_and_release());
    fake::now_ms += 1;  // exactly one lockout after the accepted release
    assert_read(PRESSED, press_and_release());
}

void test_lockout_works_across_millis_wrapping() {
    init_both();
    fake::now_ms = 0xFFFFFFFFu - 100;
    set_buttons(true, false);
    HMI::next_button_pressed();
    set_buttons(false, false);
    assert_read(PRESSED, HMI::next_button_pressed());

    fake::now_ms += 500;  // wrapped, inside the lockout
    set_buttons(true, false);
    HMI::next_button_pressed();
    set_buttons(false, false);
    assert_read(NOT_PRESSED, HMI::next_button_pressed());

    fake::now_ms += HMI::BUTTON_LOCKOUT_MS;
    set_buttons(true, false);
    HMI::next_button_pressed();
    set_buttons(false, false);
    assert_read(PRESSED, HMI::next_button_pressed());
}

void test_disable_forgets_held_button_enable_does_not() {
    const struct {
        uint32_t pin;
        std::pair<ErrorCode, bool> (*reader)();
        ErrorCode (*toggle)();
        bool trips;
    } cases[] = {
        {NEXT_BTN_PIN, HMI::next_button_pressed, HMI::disable_next_button, false},
        {PAUSE_BTN_PIN, HMI::pause_button_pressed, HMI::disable_pause_button, false},
        {NEXT_BTN_PIN, HMI::next_button_pressed, HMI::enable_next_button, true},
        {PAUSE_BTN_PIN, HMI::pause_button_pressed, HMI::enable_pause_button, true},
    };
    for (const auto& test_case : cases) {
        setUp();
        init_both();
        fake::pin_inputs[test_case.pin] = LOW;
        assert_read(NOT_PRESSED, test_case.reader());  // held
        test_case.toggle();
        fake::pin_inputs[test_case.pin] = HIGH;
        assert_read({ErrorCode::NORMAL_OPERATION, test_case.trips}, test_case.reader());
    }
}

void test_both_buttons_released_together_only_the_first_read_trips() {
    init_both();
    set_buttons(true, true);
    HMI::next_button_pressed();
    HMI::pause_button_pressed();

    set_buttons(false, false);
    assert_read(PRESSED, HMI::next_button_pressed());
    assert_read(NOT_PRESSED, HMI::pause_button_pressed());  // lost to the shared lockout

    // A fresh press and release after the lockout is accepted
    fake::now_ms += HMI::BUTTON_LOCKOUT_MS;
    set_buttons(false, true);
    HMI::pause_button_pressed();
    set_buttons(false, false);
    assert_read(PRESSED, HMI::pause_button_pressed());
}

void test_both_buttons_trips_on_press_not_release() {
    init_both();
    set_buttons(false, false);
    assert_read(NOT_PRESSED, HMI::both_buttons_pressed());
    set_buttons(true, false);
    assert_read(NOT_PRESSED, HMI::both_buttons_pressed());  // only one held
    set_buttons(true, true);
    assert_read(PRESSED, HMI::both_buttons_pressed());      // both held: trips right away
    assert_read(NOT_PRESSED, HMI::both_buttons_pressed());  // still held: no repeat
    set_buttons(false, false);
    assert_read(NOT_PRESSED, HMI::both_buttons_pressed());  // release doesn't trip
}

void test_both_buttons_held_does_not_retrip_after_lockout() {
    init_both();
    set_buttons(true, true);
    assert_read(PRESSED, HMI::both_buttons_pressed());
    fake::now_ms += 2 * HMI::BUTTON_LOCKOUT_MS;
    assert_read(NOT_PRESSED, HMI::both_buttons_pressed());

    set_buttons(true, false);  // one let go
    assert_read(NOT_PRESSED, HMI::both_buttons_pressed());
    set_buttons(true, true);
    assert_read(PRESSED, HMI::both_buttons_pressed());
}

void test_both_buttons_held_inside_lockout_trips_when_lockout_ends() {
    init_both();
    // A Pause release starts the shared lockout
    set_buttons(false, true);
    HMI::pause_button_pressed();
    set_buttons(false, false);
    assert_read(PRESSED, HMI::pause_button_pressed());

    set_buttons(true, true);
    fake::now_ms += HMI::BUTTON_LOCKOUT_MS / 2;
    assert_read(NOT_PRESSED, HMI::both_buttons_pressed());
    fake::now_ms += HMI::BUTTON_LOCKOUT_MS / 2;
    assert_read(PRESSED, HMI::both_buttons_pressed());
}

void test_both_buttons_shares_lockout_with_single_buttons() {
    init_both();
    set_buttons(true, true);
    assert_read(PRESSED, HMI::both_buttons_pressed());
    set_buttons(false, true);
    HMI::pause_button_pressed();
    set_buttons(false, false);
    assert_read(NOT_PRESSED, HMI::pause_button_pressed());
}

// --- Lasers ---

void test_lasers_respond_to_enable_disable() {
    init_both();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::enable_lasers());
    TEST_ASSERT_TRUE(fake::pwm.running);
    TEST_ASSERT_EQUAL_UINT32(HMI::LASER_TIMER_CHANNEL, fake::pwm.channel);
    TEST_ASSERT_EQUAL(LASER_PWM_PIN, fake::pwm.pin);  // PB14 as TIM15_CH1
    TEST_ASSERT_EQUAL(LASER_PWM_PIN, fake::pwm.routed_pin);  // and the timer drives it
    TEST_ASSERT_EQUAL_UINT32(25000, fake::pwm.frequency_hz);
    TEST_ASSERT_EQUAL_UINT32(HMI::LASER_PWM_DUTY_PERCENT, fake::pwm.duty_percent);

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::disable_lasers());
    TEST_ASSERT_FALSE(fake::pwm.running);
    TEST_ASSERT_EQUAL(NC, fake::pwm.routed_pin);  // a GPIO again
    TEST_ASSERT_EQUAL(OUTPUT, fake::pin_modes[LASER_PIN]);
    TEST_ASSERT_EQUAL(LOW, fake::pin_levels[LASER_PIN]);  // held low, not left to the timer

    // On again after being off
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::enable_lasers());
    TEST_ASSERT_TRUE(fake::pwm.running);
    TEST_ASSERT_EQUAL(LASER_PWM_PIN, fake::pwm.routed_pin);
}

// Regression: the core's setPWM() only hands the pin back to the timer when the channel isn't already in PWM mode, so
// once disable_lasers() had made PB14 a GPIO, every later enable ran the timer with the pin still held low. Lasers
// toggled in PAUSE, and ALIGNMENT after RESET_DEVICE or KNEEL_FAILURE, stayed dark until a power cycle
void test_lasers_come_back_on_after_every_disable() {
    constexpr int CYCLES = 5;
    init_both();  // init_HMI() disables them first
    for (int cycle = 0; cycle < CYCLES; cycle++) {
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::enable_lasers());
        TEST_ASSERT_TRUE(fake::pwm.running);
        TEST_ASSERT_EQUAL(TIMER_OUTPUT_COMPARE_PWM1, fake::pwm.mode);
        TEST_ASSERT_EQUAL(LASER_PWM_PIN, fake::pwm.routed_pin);

        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::disable_lasers());
        TEST_ASSERT_FALSE(fake::pwm.running);
        TEST_ASSERT_EQUAL(TIMER_OUTPUT_DISABLED, fake::pwm.mode);
        TEST_ASSERT_EQUAL(NC, fake::pwm.routed_pin);
        TEST_ASSERT_EQUAL(LOW, fake::pin_levels[LASER_PIN]);
    }
}

void test_laser_enable_disable_is_idempotent() {
    init_both();
    HMI::enable_lasers();
    HMI::enable_lasers();
    TEST_ASSERT_TRUE(fake::pwm.running);
    TEST_ASSERT_EQUAL(LASER_PWM_PIN, fake::pwm.routed_pin);
    HMI::disable_lasers();
    HMI::disable_lasers();
    TEST_ASSERT_FALSE(fake::pwm.running);
    TEST_ASSERT_EQUAL(NC, fake::pwm.routed_pin);
    TEST_ASSERT_EQUAL(LOW, fake::pin_levels[LASER_PIN]);
    HMI::enable_lasers();
    TEST_ASSERT_EQUAL(LASER_PWM_PIN, fake::pwm.routed_pin);
}

void test_laser_pwm_constants_are_in_range() {
    TEST_ASSERT_TRUE(HMI::LASER_PWM_DUTY_PERCENT <= 100);
    TEST_ASSERT_TRUE(HMI::LASER_PWM_DUTY_PERCENT > 0);
    TEST_ASSERT_TRUE(HMI::LASER_PWM_FREQUENCY_HZ > 0);
}

// --- Screen commands ---

void test_set_image_sends_each_images_file() {
    init_both();
    const struct {
        Image image;
        const char* file;
    } images[] = {
        {Image::STARTUP, "StartUp.jpg"},     {Image::UNFOLD_1, "unfold_1.jpg"},    {Image::UNFOLD_2, "unfold_2.jpg"},
        {Image::UNFOLD_3, "unfold_3.jpg"},   {Image::UNFOLD_4, "unfold_4.jpg"},    {Image::ALIGNMENT, "alignment.jpg"},
        {Image::KNEELING, "zeroingPrep.jpg"}, {Image::ZEROING, "zeroing.jpg"},     {Image::COMPRESSION, "compressions.jpg"},
        {Image::PAUSE, "paused.jpg"},        {Image::ABORT, "abort.jpg"},          {Image::KNEEL_FAILURE, "kneelFailure.jpg"},
    };
    for (const auto& image : images) {
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::set_image(image.image));
        assert_received({std::string("IMG,") + image.file});
    }
}

void test_every_image_and_prompt_is_on_the_screens_sd_card_files() {
    // The files the screens' SD cards are loaded from (Smart Screen Code/src/images and audio)
    const std::filesystem::path sd = std::filesystem::path("..") / "Smart Screen Code" / "src";
    TEST_ASSERT_TRUE_MESSAGE(std::filesystem::is_directory(sd), "run from Beta Device Code/STM32 Code");
    for (const char* file : HMI::IMAGE_FILES) {
        TEST_ASSERT_TRUE_MESSAGE(std::filesystem::is_regular_file(sd / "images" / file), file);
    }
    for (const char* file : HMI::AUDIO_PROMPT_FILES) {
        TEST_ASSERT_TRUE_MESSAGE(std::filesystem::is_regular_file(sd / "audio" / file), file);
    }
}

void test_clear_screen_and_voltage_commands() {
    init_both();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::clear_screen());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::draw_voltage(24.34f));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::draw_voltage(23.96f));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::draw_voltage(std::nullopt));
    assert_received({"CLR", "VLT,24.3", "VLT,24.0", "VLT,-"});
}

void test_a_voltage_of_any_size_is_sent_whole() {
    // Not cut short into some other number: the screens refuse what they can't draw (SCREEN_PROTOCOL.md)
    init_both();
    for (float volts : {-FLT_MAX, FLT_MAX, 1e10f}) {
        char expected[64];
        snprintf(expected, sizeof(expected), "VLT,%.1f", static_cast<double>(volts));
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::draw_voltage(volts));
        assert_received({expected});
    }
}

void test_an_image_or_prompt_that_isnt_in_the_lists_is_refused() {
    init_both();
    for (int index : {-1, 99}) {
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, HMI::set_image(static_cast<Image>(index)));
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, HMI::set_audio(static_cast<AudioPrompt>(index), 0.0f));
    }
    TEST_ASSERT_EQUAL(2, count_logs("ERROR", "No image"));
    TEST_ASSERT_EQUAL(2, count_logs("ERROR", "No audio prompt"));
    assert_received({});
    TEST_ASSERT_TRUE(HMI::audio_finished());  // a refused prompt doesn't count as playing
}

void test_a_voltage_that_isnt_a_number_is_refused() {
    init_both();
    for (float volts : {NAN, INFINITY, -INFINITY}) {
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, HMI::draw_voltage(volts));
    }
    TEST_ASSERT_EQUAL(3, count_logs("ERROR", "not drawn: not a number"));
    assert_received({});
}

void test_a_repeat_delay_past_the_screens_ten_minutes_is_refused() {
    // The screens take a repeat of up to 600000 ms (Smart Screen Code's audio.h MAX_REPEAT_MS)
    init_both();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::set_audio(AudioPrompt::STARTUP, 600.0f));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::set_audio(AudioPrompt::STARTUP, NAN));  // no delay
    assert_received({"AUD,startup.wav,600000", "AUD,startup.wav,0"});
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::stop_audio());
    assert_received({"AUDSTOP"});
    for (float delay_sec : {600.001f, 1e10f, INFINITY}) {
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, HMI::set_audio(AudioPrompt::STARTUP, delay_sec));
    }
    TEST_ASSERT_EQUAL(3, count_logs("ERROR", "is past the screens'"));
    assert_received({});
    TEST_ASSERT_TRUE(HMI::audio_finished());  // a refused prompt doesn't count as playing
}

void test_draw_timer_sends_whole_seconds() {
    init_both();
    const uint32_t seconds[] = {0, 59, 61, 3599, 3725, 100000};
    for (uint32_t sec : seconds) {
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::draw_timer(sec));
        assert_received({"TMR," + std::to_string(sec)});
    }
}

void test_draw_error_code_sends_the_name_without_error_and_the_state() {
    init_both();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      HMI::draw_error_code(ErrorCode::ERROR_MOTOR_NO_REPLY, CPRState::ZEROING));
    assert_received({"CODE,MOTOR_NO_REPLY,ZEROING"});
    // No "ERROR_" in front to leave out
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                      HMI::draw_error_code(ErrorCode::INTERNAL_ERROR, CPRState::COMPRESSION));
    assert_received({"CODE,INTERNAL_ERROR,COMPRESSION"});
}

void test_every_error_in_every_state_is_sent_whole_in_a_form_the_screens_take() {
    const ErrorCode errors[] = {
#define X(name) ErrorCode::name,
        ERROR_CODE_LIST(X)
#undef X
    };
    const CPRState states[] = {
#define X(name) CPRState::name,
        CPR_STATE_LIST(X)
#undef X
    };
    init_both();
    for (ErrorCode error : errors) {
        for (CPRState state : states) {
            std::string name = error_name(error);
            name = name.rfind("ERROR_", 0) == 0 ? name.substr(6) : name;
            // SCREEN_PROTOCOL.md's CODE: each 1 to 24 of A-Z, 0-9 and _
            for (const std::string& field : {name, std::string(state_name(state))}) {
                TEST_ASSERT_TRUE_MESSAGE(field.size() >= 1 && field.size() <= 24, field.c_str());
                TEST_ASSERT_TRUE_MESSAGE(field.find_first_not_of("ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_") ==
                                         std::string::npos, field.c_str());
            }
            TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::draw_error_code(error, state));
            assert_received({"CODE," + name + "," + state_name(state)});  // not cut short
        }
    }
}

void test_set_audio_sends_the_prompt_and_its_repeat_delay() {
    init_both();
    const struct {
        AudioPrompt prompt;
        float delay_sec;
        const char* body;
    } cases[] = {
        {AudioPrompt::ALIGNMENT, 1.0f, "AUD,alignment.wav,1000"},
        {AudioPrompt::STARTUP, 0.25f, "AUD,startup.wav,250"},
        {AudioPrompt::UNFOLD, 2.5f, "AUD,unfoldExpose.wav,2500"},
        {AudioPrompt::KNEELING, 0.0f, "AUD,zeroingPrep.wav,0"},  // no gap
        {AudioPrompt::ZEROING, -1.0f, "AUD,zeroing.wav,0"},
        {AudioPrompt::COMPRESSION, NAN, "AUD,compressions.wav,0"},
        {AudioPrompt::PAUSE, 1.0f, "AUD,paused.wav,1000"},
        {AudioPrompt::ABORT, 1.0f, "AUD,abort.wav,1000"},
        {AudioPrompt::KNEEL_FAILURE, 1.0f, "AUD,kneelFailure.wav,1000"},
    };
    for (const auto& test_case : cases) {
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::set_audio(test_case.prompt, test_case.delay_sec));
        assert_received({test_case.body});
    }
}

void test_set_audio_restarts_even_for_the_same_prompt() {
    init_both();
    HMI::set_audio(AudioPrompt::PAUSE, 1.0f);
    HMI::set_audio(AudioPrompt::PAUSE, 1.0f);
    assert_received({"AUD,paused.wav,1000", "AUD,paused.wav,1000"});
}

void test_stop_audio_stops_prompt_and_reports_finished() {
    init_both();
    HMI::set_audio(AudioPrompt::ALIGNMENT, 1.0f);
    run_hmi_ms(20);
    TEST_ASSERT_FALSE(HMI::audio_finished());

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::stop_audio());
    TEST_ASSERT_TRUE(HMI::audio_finished());
    assert_received({"AUD,alignment.wav,1000", "AUDSTOP"});
}

void test_set_image_audio_sends_the_image_then_the_audio() {
    init_both();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::set_image_audio(Image::PAUSE, AudioPrompt::PAUSE));
    assert_received({"IMG,paused.jpg", "AUD,paused.wav,1000"});  // DEFAULT_AUDIO_REPEAT_DELAY_SEC
}

void test_set_image_audio_short_circuits_on_image_failure() {
    init_both();
    leave_queue_slots(1);  // no room for the image's two copies
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_QUEUE_FULL, HMI::set_image_audio(Image::PAUSE, AudioPrompt::PAUSE));
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "\"IMG,paused.jpg\" not sent"));
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "AUD"));  // not tried
    TEST_ASSERT_TRUE(HMI::audio_finished());  // no prompt set
}

void test_set_image_audio_propagates_audio_failure_when_image_succeeds() {
    init_both();
    leave_queue_slots(screens::SCREEN_COUNT);  // room for the image only
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_QUEUE_FULL, HMI::set_image_audio(Image::PAUSE, AudioPrompt::PAUSE));
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "\"AUD,paused.wav,1000\" not sent"));
    TEST_ASSERT_TRUE(HMI::audio_finished());  // the prompt didn't go out
}

void test_screen_functions_report_a_full_queue() {
    init_both();
    leave_queue_slots(1);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_QUEUE_FULL, HMI::set_image(Image::ABORT));
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_QUEUE_FULL, HMI::clear_screen());
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_QUEUE_FULL, HMI::draw_voltage(24.0f));
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_QUEUE_FULL, HMI::draw_timer(5));
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_QUEUE_FULL, HMI::draw_error_code(ErrorCode::ERROR_MOTOR_NO_REPLY, CPRState::WAIT));
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_QUEUE_FULL, HMI::set_audio(AudioPrompt::ABORT, 1.0f));
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_QUEUE_FULL, HMI::stop_audio());
}

// --- check_screens() ---

void test_check_screens_reports_screen_failures_once() {
    init_both();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::check_screens());

    fake::smart_screens[1].status = [](const std::string& body) {
        return std::string(body.rfind("IMG", 0) == 0 ? "ERR,NOFILE" : "OK");
    };
    HMI::set_image(Image::ALIGNMENT);
    run_hmi_ms(10);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_UNKNOWN_IMAGE, HMI::check_screens());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::check_screens());

    fake::smart_screens[0].answering = false;
    HMI::clear_screen();
    run_hmi_ms(screens::SEND_ATTEMPTS * (screens::REPLY_TIMEOUT_MS + 1) + 10);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN1_NO_REPLY, HMI::check_screens());
}

// --- audio_finished() ---

void test_audio_finished_reports_elapsed_time_against_prompt_length() {
    init_both();
    fake::smart_screens[0].audio_length_ms = 2000;
    fake::smart_screens[1].audio_length_ms = 2000;
    HMI::set_audio(AudioPrompt::UNFOLD, HMI::DEFAULT_AUDIO_REPEAT_DELAY_SEC);
    TEST_ASSERT_FALSE(HMI::audio_finished());  // the screens haven't replied

    run_hmi_ms(3);  // both replied, screen 2 last
    TEST_ASSERT_TRUE(screens::get_audio_reply(1).replied);
    const uint32_t speech_end_ms = screens::get_audio_reply(1).reply_ms + 2000 - HMI::AUDIO_TRAILING_SILENCE_MS;
    TEST_ASSERT_FALSE(HMI::audio_finished());

    fake::now_ms = speech_end_ms - 1;  // speech still playing on screen 2
    TEST_ASSERT_FALSE(HMI::audio_finished());
    fake::now_ms = speech_end_ms;  // speech done, only the file's trailing silence left
    TEST_ASSERT_TRUE(HMI::audio_finished());
}

void test_audio_finished_waits_for_the_slowest_screen() {
    init_both();
    fake::smart_screens[0].audio_length_ms = 5000;
    fake::smart_screens[1].audio_length_ms = 2000;
    HMI::set_audio(AudioPrompt::ALIGNMENT, 1.0f);
    run_hmi_ms(3);

    fake::now_ms = screens::get_audio_reply(1).reply_ms + 2000;  // screen 2 done, screen 1 not
    TEST_ASSERT_FALSE(HMI::audio_finished());
    fake::now_ms = screens::get_audio_reply(0).reply_ms + 5000 - HMI::AUDIO_TRAILING_SILENCE_MS;
    TEST_ASSERT_TRUE(HMI::audio_finished());
}

void test_audio_finished_never_while_a_screen_hasnt_replied() {
    init_both();
    fake::smart_screens[1].answering = false;
    HMI::set_audio(AudioPrompt::ALIGNMENT, 1.0f);
    run_hmi_ms(screens::REPLY_TIMEOUT_MS);
    fake::now_ms += 60000;
    TEST_ASSERT_FALSE(HMI::audio_finished());
}

void test_audio_finished_straight_away_for_prompt_shorter_than_trailing_silence() {
    init_both();
    fake::smart_screens[0].audio_length_ms = HMI::AUDIO_TRAILING_SILENCE_MS / 2;
    fake::smart_screens[1].audio_length_ms = HMI::AUDIO_TRAILING_SILENCE_MS / 2;
    HMI::set_audio(AudioPrompt::UNFOLD, HMI::DEFAULT_AUDIO_REPEAT_DELAY_SEC);
    run_hmi_ms(3);
    TEST_ASSERT_TRUE(HMI::audio_finished());
}

void test_audio_finished_before_any_prompt_has_ever_played() {
    init_both();
    TEST_ASSERT_TRUE(HMI::audio_finished());
}

// One screen alone (screens::use_only(), for run_bench.py --screen): the other never gets the prompt, so it isn't
// waited for
void test_audio_finished_with_one_screen_waits_for_it_alone() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(1));
    fake::smart_screens[1].answering = false;  // not on the bus
    init_both();
    fake::smart_screens[0].audio_length_ms = 2000;
    HMI::set_audio(AudioPrompt::UNFOLD, HMI::DEFAULT_AUDIO_REPEAT_DELAY_SEC);
    TEST_ASSERT_FALSE(HMI::audio_finished());  // screen 1 hasn't replied

    run_hmi_ms(3);
    TEST_ASSERT_TRUE(screens::get_audio_reply(0).replied);
    TEST_ASSERT_EQUAL(0, fake::smart_screens[1].received.size());
    const uint32_t speech_end_ms = screens::get_audio_reply(0).reply_ms + 2000 - HMI::AUDIO_TRAILING_SILENCE_MS;
    fake::now_ms = speech_end_ms - 1;
    TEST_ASSERT_FALSE(HMI::audio_finished());
    fake::now_ms = speech_end_ms;
    TEST_ASSERT_TRUE(HMI::audio_finished());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, HMI::check_screens());
}

void test_a_new_prompt_is_not_finished_until_its_own_replies() {
    init_both();
    HMI::set_audio(AudioPrompt::ALIGNMENT, 1.0f);
    run_hmi_ms(3);
    fake::now_ms += 60000;
    TEST_ASSERT_TRUE(HMI::audio_finished());

    HMI::set_audio(AudioPrompt::PAUSE, 1.0f);
    TEST_ASSERT_FALSE(HMI::audio_finished());
}

void test_audio_trailing_silence_is_under_every_waited_on_prompt() {
    // Measured from the prompts main.cpp waits on with audio_finished() (STARTUP, UNFOLD_CUT_CLOTHES, ALIGNMENT,
    // KNEELING, PAUSE, KNEEL_FAILURE). No more than any one's trailing silence, so none is reported finished early,
    // and within 10 ms of the shortest's, so it's re-measured when the files change
    const AudioPrompt waited_on[] = {AudioPrompt::STARTUP, AudioPrompt::UNFOLD,   AudioPrompt::ALIGNMENT,
                                     AudioPrompt::KNEELING, AudioPrompt::PAUSE, AudioPrompt::KNEEL_FAILURE};
    uint32_t shortest_ms = UINT32_MAX;
    for (const AudioPrompt prompt : waited_on) {
        const char* file = HMI::AUDIO_PROMPT_FILES[static_cast<int>(prompt)];
        const uint32_t silence_ms = trailing_silence_ms(file);
        TEST_ASSERT_TRUE_MESSAGE(HMI::AUDIO_TRAILING_SILENCE_MS <= silence_ms, file);
        shortest_ms = std::min(shortest_ms, silence_ms);
    }
    TEST_ASSERT_EQUAL_UINT32(100, shortest_ms);  // kneelFailure.wav, as HMI.cpp's comment says
    TEST_ASSERT_TRUE(shortest_ms - HMI::AUDIO_TRAILING_SILENCE_MS < 10);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_init_hmi_sets_up_buttons_leds_and_lasers_then_the_screens);
    RUN_TEST(test_init_hmi_fails_when_a_screen_doesnt_answer);
    RUN_TEST(test_enable_disable_buttons_write_their_led_pins);
    RUN_TEST(test_button_trips_on_release_not_press);
    RUN_TEST(test_first_press_after_power_up_isnt_locked_out);
    RUN_TEST(test_button_release_ignored_inside_lockout);
    RUN_TEST(test_lockout_works_across_millis_wrapping);
    RUN_TEST(test_disable_forgets_held_button_enable_does_not);
    RUN_TEST(test_both_buttons_released_together_only_the_first_read_trips);
    RUN_TEST(test_both_buttons_trips_on_press_not_release);
    RUN_TEST(test_both_buttons_held_does_not_retrip_after_lockout);
    RUN_TEST(test_both_buttons_held_inside_lockout_trips_when_lockout_ends);
    RUN_TEST(test_both_buttons_shares_lockout_with_single_buttons);
    RUN_TEST(test_lasers_respond_to_enable_disable);
    RUN_TEST(test_lasers_come_back_on_after_every_disable);
    RUN_TEST(test_laser_enable_disable_is_idempotent);
    RUN_TEST(test_laser_pwm_constants_are_in_range);
    RUN_TEST(test_set_image_sends_each_images_file);
    RUN_TEST(test_every_image_and_prompt_is_on_the_screens_sd_card_files);
    RUN_TEST(test_clear_screen_and_voltage_commands);
    RUN_TEST(test_a_voltage_of_any_size_is_sent_whole);
    RUN_TEST(test_an_image_or_prompt_that_isnt_in_the_lists_is_refused);
    RUN_TEST(test_a_voltage_that_isnt_a_number_is_refused);
    RUN_TEST(test_a_repeat_delay_past_the_screens_ten_minutes_is_refused);
    RUN_TEST(test_draw_timer_sends_whole_seconds);
    RUN_TEST(test_draw_error_code_sends_the_name_without_error_and_the_state);
    RUN_TEST(test_every_error_in_every_state_is_sent_whole_in_a_form_the_screens_take);
    RUN_TEST(test_set_audio_sends_the_prompt_and_its_repeat_delay);
    RUN_TEST(test_set_audio_restarts_even_for_the_same_prompt);
    RUN_TEST(test_stop_audio_stops_prompt_and_reports_finished);
    RUN_TEST(test_set_image_audio_sends_the_image_then_the_audio);
    RUN_TEST(test_set_image_audio_short_circuits_on_image_failure);
    RUN_TEST(test_set_image_audio_propagates_audio_failure_when_image_succeeds);
    RUN_TEST(test_screen_functions_report_a_full_queue);
    RUN_TEST(test_check_screens_reports_screen_failures_once);
    RUN_TEST(test_audio_finished_reports_elapsed_time_against_prompt_length);
    RUN_TEST(test_audio_finished_waits_for_the_slowest_screen);
    RUN_TEST(test_audio_finished_never_while_a_screen_hasnt_replied);
    RUN_TEST(test_audio_finished_straight_away_for_prompt_shorter_than_trailing_silence);
    RUN_TEST(test_audio_finished_before_any_prompt_has_ever_played);
    RUN_TEST(test_audio_finished_with_one_screen_waits_for_it_alone);
    RUN_TEST(test_a_new_prompt_is_not_finished_until_its_own_replies);
    RUN_TEST(test_audio_trailing_silence_is_under_every_waited_on_prompt);
    return UNITY_END();
}
