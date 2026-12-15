// test_04_main
// Tier 2 (the whole screen): main.cpp's startup and loop, with every real module, board.cpp included, on the fake
// drivers. The MCU's side is played by the test: frames go in between passes of the loop, a 1 ms tick each, and the
// audio plays in fake time, including while an image draws. Covers startup with each part failing, the loop, a session
// like the MCU's with the real images and prompts, and that every image and prompt the MCU's firmware names is on the
// card
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include <map>
#include <regex>
#include <set>
#include "with_main.h"

namespace {

// The MCU's firmware, whose source names the images and prompts it commands
constexpr char MCU_SOURCE[] = "../STM32 Code/src";

// How long an IMG takes the real screen to read, decode and draw: "tens of ms" (audio.cpp), made generous here
constexpr double IMG_MS = 100;

// Index of the first console line containing text, or npos
size_t log_position(const char* text) {
    return fake::console.find(text);
}

// The file names in quotes ending in extension (".jpg", ".wav") in the MCU's source
std::set<std::string> mcu_files(const char* extension) {
    std::set<std::string> names;
    const std::regex quoted("\"([A-Za-z0-9_]+\\" + std::string(extension) + ")\"");
    for (const auto& entry : std::filesystem::recursive_directory_iterator(MCU_SOURCE)) {
        const std::string path = entry.path().string();
        if (!entry.is_regular_file() || (entry.path().extension() != ".cpp" && entry.path().extension() != ".h")) {
            continue;
        }
        const std::vector<uint8_t> bytes = read_file(path);
        const std::string text(bytes.begin(), bytes.end());
        for (std::sregex_iterator match(text.begin(), text.end(), quoted), end; match != end; ++match) {
            names.insert((*match)[1].str());
        }
    }
    return names;
}

// The names in a folder of the real card, as spelled (the PC's file system ignores case, so a test must not)
std::set<std::string> card_files(const char* folder) {
    std::set<std::string> names;
    for (const auto& entry : std::filesystem::directory_iterator(std::string(REAL_SD_ROOT) + "/" + folder)) {
        names.insert(entry.path().filename().string());
    }
    return names;
}

}  // namespace

void setUp() {
    reset_main();
    reset_fakes();
    fake::sd.mounted = false;  // until app_main() mounts it
}

void tearDown() {
    reset_main();
}

// --- Startup ---

void test_startup_mounts_the_card_then_starts_the_display_audio_and_bus_then_says_ready() {
    run_app(1);
    // The board's bring-up, as display.cpp and audio.cpp ask for it: the card, the LCD, its backlight, the codec's I2C
    const std::vector<std::string> calls = {
        "sd_pwr_ctrl_new_on_chip_ldo", "esp_vfs_fat_sdmmc_mount",  "ledc_timer_config",        "ledc_channel_config",
        "esp_ldo_acquire_channel",     "esp_lcd_new_dsi_bus",      "esp_lcd_new_panel_io_dbi", "esp_lcd_new_panel_ek79007",
        "esp_lcd_panel_reset",         "esp_lcd_panel_init",       "esp_lcd_panel_mirror",     "ledc_set_duty",
        "ledc_update_duty",            "i2c_new_master_bus"};
    TEST_ASSERT_TRUE(fake::idf.calls == calls);
    TEST_ASSERT_TRUE(fake::sd.mounted);
    TEST_ASSERT_TRUE(fake::panel.initialized);
    TEST_ASSERT_TRUE(fake::pin_low_fraction(board::LCD_BACKLIGHT_PIN) > 0.99);  // lit, once the screen is black
    TEST_ASSERT_TRUE(screen_is(0x0000));
    TEST_ASSERT_EQUAL_PTR(&fake::i2c.bus, fake::codec.i2c_cfg.bus_handle);
    TEST_ASSERT_TRUE(display::_ready);
    TEST_ASSERT_TRUE(audio::_ready);
    TEST_ASSERT_TRUE(fake::uart.installed);
    TEST_ASSERT_EQUAL(0, log_position("I main: HeartBridge smart screen, address 1\n"));
    const size_t display_ready = log_position("I display:");
    const size_t audio_ready = log_position("I audio: Audio ready");
    const size_t bus_ready = log_position("I bus: RS485 on UART1");
    const size_t ready = log_position("I main: Ready\n");
    TEST_ASSERT_TRUE(display_ready < audio_ready && audio_ready < bus_ready && bus_ready < ready);
    TEST_ASSERT_EQUAL(0, count_logs('E', ""));
    TEST_ASSERT_EQUAL(0, count_logs('W', ""));
}

void test_each_pass_reads_the_bus_tops_up_the_audio_and_waits_one_tick() {
    sd_write_wav("a.wav", Wav());
    std::string replies;
    run_app(3, [&](int pass) {
        replies += take_tx();
        if (pass == 1) {
            bus_receive(command(1, "AUD,a.wav,0"));
        }
        if (pass == 2) {
            TEST_ASSERT_TRUE(audio::_playing);
        }
    });
    TEST_ASSERT_TRUE(fake::rtos.delays == std::vector<TickType_t>({1, 1, 1}));
    TEST_ASSERT_EQUAL_STRING(reply(1, "OK,100").c_str(), replies.c_str());  // run on the pass after it came in
}

void test_pings_waiting_from_boot_are_answered_on_the_first_pass() {
    bus_receive(command(0, "PING") + command(1, "PING"));  // the MCU pings until each screen answers
    run_app(1);
    TEST_ASSERT_EQUAL_STRING((reply(0, "OK") + reply(1, "OK")).c_str(), take_tx().c_str());
}

void test_any_part_failing_to_start_leaves_the_rest_answering_with_its_error() {
    const struct {
        const char* what;
        void (*fail)();
        const char* log;
        const char* img;
        const char* aud;
    } cases[] = {
        {"no SD card", [] { fake::sdmmc.card_present = false; }, "E main: SD card failed to mount: ESP_ERR_TIMEOUT",
         "ERR,NOFILE", "ERR,NOFILE"},
        {"the DSI bus", [] { fake::idf.errors["esp_lcd_new_dsi_bus"] = ESP_FAIL; },
         "E display: LCD failed to start: ESP_FAIL", "ERR,DRAW", "OK,100"},
        {"the codec's I2C", [] { fake::idf.errors["i2c_new_master_bus"] = ESP_FAIL; }, "E audio: I2C failed to start",
         "OK", "ERR,AUDIO"},
    };
    for (const auto& c : cases) {
        setUp();
        sd_write_jpeg("a.jpg", fake::LCD_WIDTH, fake::LCD_HEIGHT);
        sd_write_wav("a.wav", Wav());
        c.fail();
        bus_receive(command(1, "PING") + command(2, "IMG,a.jpg") + command(3, "AUD,a.wav,0"));
        run_app(1);
        TEST_ASSERT_TRUE_MESSAGE(log_position(c.log) != std::string::npos, c.what);
        TEST_ASSERT_TRUE_MESSAGE(log_position("I main: Ready") != std::string::npos, c.what);
        TEST_ASSERT_EQUAL_STRING_MESSAGE((reply(1, "OK") + reply(2, c.img) + reply(3, c.aud)).c_str(),
                                         take_tx().c_str(), c.what);
    }
}

void test_without_rs485_it_says_so_and_still_runs_the_audio() {
    fake::uart.install_error = ESP_FAIL;
    bus_receive(command(1, "PING"));
    run_app(5);
    TEST_ASSERT_EQUAL(1, count_logs('E', "main: No RS485, so the MCU can't reach this screen"));
    TEST_ASSERT_EQUAL(1, count_logs('I', "main: Ready"));
    TEST_ASSERT_EQUAL(5, fake::rtos.delays.size());
    TEST_ASSERT_EQUAL_STRING("", fake::uart.tx.c_str());
    TEST_ASSERT_TRUE(audio::_ready);
}

// --- A session ---

void test_a_session_like_the_mcus_never_lets_the_prompt_run_dry_while_images_draw() {
    // The real files, as the MCU commands them in a CPR session: a prompt on loop, a new image every 300 ms (faster
    // than the MCU changes them), the timer each second. Each IMG takes IMG_MS in which the audio plays on. Both the
    // 24 kHz prompts' 341 ms buffer and kneelFailure.wav's 186 ms (44.1 kHz) must outlast it
    const char* const images[] = {"compressions.jpg", "paused.jpg", "abort.jpg", "StartUp.jpg"};
    for (const char* prompt : {"compressions.wav", "kneelFailure.wav"}) {
        setUp();
        fake::sd.root = REAL_SD_ROOT;
        fake::jpeg.on_decode = []() { fake::i2s_play_ms(IMG_MS); };
        unsigned seq = 0;
        std::map<unsigned, std::string> replies;
        size_t underrun_from_aud = 0;
        bus_receive(command(seq, std::string("AUD,") + prompt + ",0"));
        run_app(5000, [&](int pass) {
            const std::string tx = take_tx();
            if (!tx.empty()) {
                replies[seq] = tx;
                if (seq == 0) {
                    underrun_from_aud = fake::i2s.underrun_bytes;
                }
            }
            if (pass % 300 == 0) {
                bus_receive(command(++seq, std::string("IMG,") + images[(pass / 300) % 4]));
            } else if (pass % 1000 == 1) {
                bus_receive(command(++seq, "TMR," + std::to_string(pass / 1000)));
            }
        });
        TEST_ASSERT_EQUAL_MESSAGE(0, fake::i2s.underrun_bytes - underrun_from_aud, prompt);
        TEST_ASSERT_TRUE_MESSAGE(audio::_playing, prompt);
        TEST_ASSERT_EQUAL_MESSAGE(seq + 1, replies.size(), prompt);
        for (const auto& [reply_seq, tx] : replies) {
            if (reply_seq > 0) {
                TEST_ASSERT_EQUAL_STRING_MESSAGE(reply(reply_seq, "OK").c_str(), tx.c_str(), prompt);
            }
        }
        TEST_ASSERT_TRUE(fake::jpeg.decodes >= 16);
    }
}

// --- The MCU's files ---

void test_every_image_and_prompt_the_mcus_firmware_names_is_on_the_card_as_spelled_and_works() {
    const std::set<std::string> images = mcu_files(".jpg");
    const std::set<std::string> prompts = mcu_files(".wav");
    TEST_ASSERT_TRUE(images.size() >= 10);
    TEST_ASSERT_TRUE(prompts.size() >= 8);
    const std::set<std::string> card_images = card_files("images");
    const std::set<std::string> card_prompts = card_files("audio");
    for (const std::string& name : images) {
        TEST_ASSERT_TRUE_MESSAGE(card_images.count(name) == 1, ("images/" + name).c_str());
    }
    for (const std::string& name : prompts) {
        TEST_ASSERT_TRUE_MESSAGE(card_prompts.count(name) == 1, ("audio/" + name).c_str());
    }
    // And each works when the MCU commands it
    fake::sd.root = REAL_SD_ROOT;
    unsigned seq = 0;
    std::vector<std::string> frames;
    for (const std::string& name : images) {
        frames.push_back("IMG," + name);
    }
    for (const std::string& name : prompts) {
        frames.push_back("AUD," + name + ",1000");
    }
    std::string replies;
    run_app(static_cast<int>(frames.size()) + 1, [&](int pass) {
        replies += take_tx();
        if (pass <= static_cast<int>(frames.size())) {
            bus_receive(command(++seq, frames[pass - 1]));
        }
    });
    TEST_ASSERT_EQUAL(0, count_logs('E', ""));
    TEST_ASSERT_EQUAL(frames.size(), static_cast<size_t>(std::count(replies.begin(), replies.end(), '\n')));
    TEST_ASSERT_TRUE(replies.find("ERR") == std::string::npos);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_startup_mounts_the_card_then_starts_the_display_audio_and_bus_then_says_ready);
    RUN_TEST(test_each_pass_reads_the_bus_tops_up_the_audio_and_waits_one_tick);
    RUN_TEST(test_pings_waiting_from_boot_are_answered_on_the_first_pass);
    RUN_TEST(test_any_part_failing_to_start_leaves_the_rest_answering_with_its_error);
    RUN_TEST(test_without_rs485_it_says_so_and_still_runs_the_audio);
    RUN_TEST(test_a_session_like_the_mcus_never_lets_the_prompt_run_dry_while_images_draw);
    RUN_TEST(test_every_image_and_prompt_the_mcus_firmware_names_is_on_the_card_as_spelled_and_works);
    return UNITY_END();
}
