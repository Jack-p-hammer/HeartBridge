// test_03_bus
// Tier 1 (the protocol): bus.cpp, the RS485 link to the MCU, on the fake UART, running each command on the real
// display.cpp and audio.cpp. A test sends frames as the MCU does and checks the reply frames against
// SCREEN_PROTOCOL.md: the examples in it, every command and its arguments, the frames a screen must ignore, line
// handling, and resending the reply to a repeated SEQ without running the command again
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include <ctype.h>
#include "with_bus.h"
#include "with_fake_board.h"

namespace {

// Start every part, as main.cpp does
void start_screen() {
    TEST_ASSERT_STATUS(Status::OK, display::init());
    TEST_ASSERT_STATUS(Status::OK, audio::init());
    TEST_ASSERT_EQUAL(ESP_OK, bus::init());
    fake::console.clear();
}

// The reply to one command, run on its own
std::string run(unsigned seq, const std::string& cmd) {
    return send(command(seq, cmd));
}

void assert_reply(const std::string& expected, const std::string& actual, const std::string& what) {
    TEST_ASSERT_EQUAL_STRING_MESSAGE(expected.c_str(), actual.c_str(), what.c_str());
}

// That a command gets ERR,BADCMD
void assert_badcmd(unsigned seq, const std::string& cmd) {
    assert_reply(reply(seq, "ERR,BADCMD"), run(seq, cmd), cmd);
}

// Whether the prompt playing is this file (it's open, and audio is playing)
bool playing() {
    return audio::_playing && fake::sd.open_files == 1;
}

}  // namespace

void setUp() {
    reset_bus();
    reset_audio();
    reset_display();
    reset_fakes();
}

void tearDown() {
    reset_audio();
    reset_display();
}

// --- init ---

void test_init_starts_uart1_at_115200_8n1_with_no_flow_control_on_the_rs485_pins() {
    TEST_ASSERT_EQUAL(ESP_OK, bus::init());
    TEST_ASSERT_TRUE(fake::uart.installed);
    TEST_ASSERT_EQUAL(UART_NUM_1, fake::uart.port);
    TEST_ASSERT_EQUAL(2048, fake::uart.rx_buffer_size);  // what comes in while a command runs
    TEST_ASSERT_EQUAL(0, fake::uart.tx_buffer_size);  // a reply fits the FIFO
    TEST_ASSERT_TRUE(fake::uart.configured);
    TEST_ASSERT_EQUAL(115200, fake::uart.config.baud_rate);
    TEST_ASSERT_EQUAL(UART_DATA_8_BITS, fake::uart.config.data_bits);
    TEST_ASSERT_EQUAL(UART_PARITY_DISABLE, fake::uart.config.parity);
    TEST_ASSERT_EQUAL(UART_STOP_BITS_1, fake::uart.config.stop_bits);
    TEST_ASSERT_EQUAL(UART_HW_FLOWCTRL_DISABLE, fake::uart.config.flow_ctrl);
    // Waveshare's RS485 pins; the transceiver switches direction by itself, so there's no DE (RTS)
    TEST_ASSERT_EQUAL(27, fake::uart.tx_pin);
    TEST_ASSERT_EQUAL(26, fake::uart.rx_pin);
    TEST_ASSERT_EQUAL(UART_PIN_NO_CHANGE, fake::uart.rts_pin);
    TEST_ASSERT_EQUAL(UART_PIN_NO_CHANGE, fake::uart.cts_pin);
    TEST_ASSERT_EQUAL(1, count_logs('I', "RS485 on UART1 (TX GPIO27, RX GPIO26) at 115200 baud, address 1"));
}

void test_init_returns_and_logs_the_uarts_error() {
    const struct {
        esp_err_t fake::Uart::*field;
        esp_err_t error;
    } cases[] = {{&fake::Uart::install_error, ESP_ERR_NO_MEM},
                 {&fake::Uart::config_error, ESP_ERR_INVALID_ARG},
                 {&fake::Uart::pin_error, ESP_FAIL}};
    for (const auto& c : cases) {
        setUp();
        fake::uart.*c.field = c.error;
        TEST_ASSERT_EQUAL(c.error, bus::init());
        TEST_ASSERT_EQUAL(1, count_logs('E', "RS485 UART failed to start"));
        TEST_ASSERT_EQUAL(0, count_logs('I', "RS485 on UART1"));
    }
}

void test_without_the_uart_update_reads_and_sends_nothing() {
    fake::uart.install_error = ESP_FAIL;
    TEST_ASSERT_EQUAL(ESP_FAIL, bus::init());
    bus_receive(command(1, "PING"));
    bus::update();
    TEST_ASSERT_EQUAL_STRING("", fake::uart.tx.c_str());
}

// --- SCREEN_PROTOCOL.md's example ---

void test_the_protocol_docs_example_frames_get_the_replies_it_shows() {
    start_screen();
    fake::sd.root = REAL_SD_ROOT;  // the real alignment.jpg and alignment.wav
    // The checksums this suite's frames carry are the doc's
    TEST_ASSERT_EQUAL_STRING(">1,7,IMG,alignment.jpg*45\n", command(7, "IMG,alignment.jpg").c_str());
    TEST_ASSERT_EQUAL_STRING(">2,8,IMG,alignment.jpg*49\n", command(8, "IMG,alignment.jpg", 2).c_str());
    TEST_ASSERT_EQUAL_STRING(">1,9,AUD,alignment.wav,1000*68\n", command(9, "AUD,alignment.wav,1000").c_str());
    TEST_ASSERT_EQUAL_STRING("2,8,OK*0E", ("2,8,OK*" + checksum_of("2,8,OK")).c_str());
    TEST_ASSERT_EQUAL_STRING("1,9,OK,6840*2A", ("1,9,OK,6840*" + checksum_of("1,9,OK,6840")).c_str());

    TEST_ASSERT_EQUAL_STRING("<1,7,OK*02\n", send(">1,7,IMG,alignment.jpg*45\n").c_str());
    TEST_ASSERT_EQUAL(1, fake::jpeg.decodes);
    TEST_ASSERT_EQUAL_STRING("", send(">2,8,IMG,alignment.jpg*49\n").c_str());  // the other screen's
    TEST_ASSERT_EQUAL(1, fake::jpeg.decodes);
    // The doc's 6840 is only an example: the real alignment.wav plays for 3846 ms
    TEST_ASSERT_EQUAL_STRING(reply(9, "OK,3846").c_str(), send(">1,9,AUD,alignment.wav,1000*68\n").c_str());
    TEST_ASSERT_TRUE(audio::_playing);
}

// --- Replies ---

void test_a_reply_is_this_screens_address_the_seq_and_status_with_an_uppercase_checksum() {
    start_screen();
    for (unsigned seq = 0; seq <= 255; seq++) {
        const std::string tx = run(seq, "PING");
        const std::string body = "1," + std::to_string(seq) + ",OK";
        TEST_ASSERT_EQUAL_STRING(("<" + body + "*" + checksum_of(body) + "\n").c_str(), tx.c_str());
        for (char c : tx.substr(tx.size() - 3, 2)) {
            TEST_ASSERT_TRUE(isdigit(c) || (c >= 'A' && c <= 'F'));
        }
    }
}

void test_ping_is_ok() {
    start_screen();
    assert_reply(reply(1, "OK"), run(1, "PING"), "PING");
}

void test_img_replies_ok_once_the_image_is_on_the_screen() {
    start_screen();
    const std::vector<uint8_t> bytes = sd_write_jpeg("a.jpg", fake::LCD_WIDTH, fake::LCD_HEIGHT);
    assert_reply(reply(1, "OK"), run(1, "IMG,a.jpg"), "IMG");
    TEST_ASSERT_TRUE(screen_shows_image(bytes));
}

void test_img_replies_nofile_or_draw() {
    start_screen();
    sd_write_jpeg("progressive.jpg", fake::LCD_WIDTH, fake::LCD_HEIGHT, "", true);
    assert_reply(reply(1, "ERR,NOFILE"), run(1, "IMG,missing.jpg"), "missing");
    assert_reply(reply(2, "ERR,DRAW"), run(2, "IMG,progressive.jpg"), "progressive");
    fake::sd.mounted = false;
    sd_write_jpeg("a.jpg", fake::LCD_WIDTH, fake::LCD_HEIGHT);
    assert_reply(reply(3, "ERR,NOFILE"), run(3, "IMG,a.jpg"), "no SD card");
}

void test_clr_fills_the_screen_with_black() {
    start_screen();
    sd_write_jpeg("a.jpg", fake::LCD_WIDTH, fake::LCD_HEIGHT);
    run(1, "IMG,a.jpg");
    assert_reply(reply(2, "OK"), run(2, "CLR"), "CLR");
    TEST_ASSERT_TRUE(screen_is(0x0000));
}

void test_tmr_draws_the_timer_for_whole_seconds_up_to_the_largest_32_bit_number() {
    const struct {
        const char* seconds;
        const char* text;
    } cases[] = {{"0", "00:00"}, {"65", "01:05"}, {"007", "00:07"}, {"4294967295", "1193046:28:15"}};
    start_screen();
    unsigned seq = 0;
    for (const auto& c : cases) {
        assert_reply(reply(seq, "OK"), run(seq, std::string("TMR,") + c.seconds), c.seconds);
        TEST_ASSERT_TRUE(display::_timer.shown);
        TEST_ASSERT_EQUAL_MESSAGE(display::_text_width(c.text), display::_timer.rect.width, c.seconds);
        seq++;
    }
}

void test_tmr_with_anything_but_a_whole_number_is_badcmd() {
    const char* const cases[] = {"4294967296", "99999999999999999999", "-1", "+1", " 1", "1 ", "1.5", "", "0x10",
                                 "abc", "1e3"};
    start_screen();
    unsigned seq = 0;
    for (const char* seconds : cases) {
        assert_badcmd(seq++, std::string("TMR,") + seconds);
    }
    TEST_ASSERT_FALSE(display::_timer.shown);
}

void test_vlt_draws_volts_and_dash_erases_them() {
    const struct {
        const char* volts;
        const char* text;
    } cases[] = {{"24.3", "Battery: 24.3 V"}, {"0", "Battery: 0.0 V"}, {"-5", "Battery: -5.0 V"},
                 {"999.9", "Battery: 999.9 V"}, {"1e2", "Battery: 100.0 V"}};
    start_screen();
    unsigned seq = 0;
    for (const auto& c : cases) {
        assert_reply(reply(seq, "OK"), run(seq, std::string("VLT,") + c.volts), c.volts);
        TEST_ASSERT_TRUE(display::_voltage.shown);
        TEST_ASSERT_EQUAL_MESSAGE(display::_text_width(c.text), display::_voltage.rect.width, c.volts);
        seq++;
    }
    assert_reply(reply(seq, "OK"), run(seq, "VLT,-"), "-");
    TEST_ASSERT_FALSE(display::_voltage.shown);
    TEST_ASSERT_TRUE(screen_is(0x0000));
}

void test_vlt_out_of_range_or_not_a_number_is_badcmd() {
    const char* const cases[] = {"1000", "-1000", "1e9", "nan", "inf", "-inf", "", "24.3V", "24,3", "--", "abc"};
    start_screen();
    unsigned seq = 0;
    for (const char* volts : cases) {
        assert_badcmd(seq++, std::string("VLT,") + volts);
    }
    TEST_ASSERT_FALSE(display::_voltage.shown);
}

void test_code_draws_the_error_code_and_its_state() {
    const std::string longest(24, 'A');
    const struct {
        std::string name;
        std::string state;
    } cases[] = {{"MOTOR_NO_REPLY", "ZEROING"}, {"SCREEN1_NO_REPLY", "UNFOLD_CUT_CLOTHES"}, {"E06", "7"}, {"_", "_"},
                 {longest, longest}};
    start_screen();
    unsigned seq = 0;
    for (const auto& c : cases) {
        assert_reply(reply(seq, "OK"), run(seq, "CODE," + c.name + "," + c.state), c.name);
        TEST_ASSERT_TRUE(display::_error_code.shown);
        TEST_ASSERT_EQUAL_MESSAGE(display::_text_width(c.name.c_str(), display::ERROR_CODE_SHRINK),
                                  display::_error_code.rect.width, c.name.c_str());
        TEST_ASSERT_EQUAL_MESSAGE(display::_text_width(("in " + c.state).c_str(), display::ERROR_STATE_SHRINK),
                                  display::_error_state.rect.width, c.state.c_str());
        seq++;
    }
}

void test_code_with_a_bad_name_or_state_is_badcmd() {
    const std::string cases[] = {"", std::string(25, 'A'), "motor_no_reply", "MOTOR NO REPLY", "MOTOR-NO-REPLY",
                                 " MOTOR", "MOTOR.", "M\xC3\x89"};
    start_screen();
    unsigned seq = 0;
    for (const std::string& bad : cases) {
        assert_badcmd(seq++, "CODE," + bad + ",ZEROING");
        assert_badcmd(seq++, "CODE,MOTOR_NO_REPLY," + bad);
    }
    TEST_ASSERT_FALSE(display::_error_code.shown);
    TEST_ASSERT_FALSE(display::_error_state.shown);
}

void test_aud_plays_the_prompt_and_replies_with_one_plays_length() {
    start_screen();
    Wav wav;
    wav.frames = 8000;  // 1 s at 8 kHz
    sd_write_wav("one_second.wav", wav);
    assert_reply(reply(1, "OK,1000"), run(1, "AUD,one_second.wav,0"), "AUD");
    TEST_ASSERT_TRUE(playing());
    TEST_ASSERT_EQUAL(0, audio::_silence_bytes);
    // The longest silence between plays is 10 minutes
    assert_reply(reply(2, "OK,1000"), run(2, "AUD,one_second.wav,600000"), "AUD");
    TEST_ASSERT_EQUAL(600 * 8000 * 2, audio::_silence_bytes);  // 600 s at 8 kHz, 2 bytes a frame
}

void test_aud_replies_nofile_or_audio() {
    start_screen();
    Wav eight_bit;
    eight_bit.bits = 8;
    sd_write_wav("eight_bit.wav", eight_bit);
    assert_reply(reply(1, "ERR,NOFILE"), run(1, "AUD,missing.wav,0"), "missing");
    assert_reply(reply(2, "ERR,AUDIO"), run(2, "AUD,eight_bit.wav,0"), "8-bit");
    TEST_ASSERT_FALSE(audio::_playing);
}

void test_aud_with_a_bad_repeat_is_badcmd() {
    const char* const cases[] = {"600001", "4294967295", "-1", "", "1.5", " 0", "x"};
    start_screen();
    sd_write_wav("prompt.wav", Wav());
    unsigned seq = 0;
    for (const char* repeat : cases) {
        assert_badcmd(seq++, std::string("AUD,prompt.wav,") + repeat);
    }
    TEST_ASSERT_FALSE(audio::_playing);
}

void test_audstop_stops_the_prompt_and_is_ok_with_nothing_playing() {
    start_screen();
    sd_write_wav("prompt.wav", Wav());
    run(1, "AUD,prompt.wav,0");
    assert_reply(reply(2, "OK"), run(2, "AUDSTOP"), "AUDSTOP");
    TEST_ASSERT_FALSE(audio::_playing);
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
    assert_reply(reply(3, "OK"), run(3, "AUDSTOP"), "AUDSTOP again");
}

void test_each_command_with_the_wrong_number_of_arguments_is_badcmd() {
    const char* const cases[] = {"PING,1",  "IMG",          "IMG,a.jpg,b.jpg", "CLR,1", "TMR", "TMR,1,2", "VLT",
                                 "VLT,1,2", "AUD,a.wav",    "AUD,a.wav,0,0",   "AUD",   "AUDSTOP,1", "PING,",
                                 "CODE",    "CODE,A",    "CODE,A,B,C"};
    start_screen();
    sd_write_jpeg("a.jpg", fake::LCD_WIDTH, fake::LCD_HEIGHT);
    sd_write_wav("a.wav", Wav());
    unsigned seq = 0;
    for (const char* cmd : cases) {
        assert_badcmd(seq++, cmd);
    }
    TEST_ASSERT_EQUAL(0, fake::jpeg.decodes);
    TEST_ASSERT_FALSE(audio::_playing);
}

void test_more_arguments_than_any_command_takes_is_badcmd_however_many() {
    // MAX_ARGS (4) is the most read: one past it, or far past it, is refused without running
    start_screen();
    sd_write_wav("a.wav", Wav());
    assert_badcmd(0, "AUD,a.wav,0,0,0,0");
    assert_badcmd(1, "AUD,a.wav,0" + std::string(60, ','));
    TEST_ASSERT_FALSE(audio::_playing);
}

void test_the_checksum_counts_no_more_than_a_frames_96_characters() {
    std::string line;
    for (int i = 0; i < 200; i++) {
        line += static_cast<char>('A' + i % 26);
    }
    uint8_t first_96 = 0;
    for (int i = 0; i < 96; i++) {
        first_96 ^= static_cast<uint8_t>(line[i]);
    }
    TEST_ASSERT_EQUAL_HEX8(first_96, bus::_checksum(line.data(), line.data() + line.size()));
    TEST_ASSERT_EQUAL_HEX8(first_96, bus::_checksum(line.data(), line.data() + 96));
    TEST_ASSERT_NOT_EQUAL(first_96, bus::_checksum(line.data(), line.data() + 95));
}

void test_an_unknown_or_lowercase_command_is_badcmd() {
    const char* const cases[] = {"ping", "Img,a.jpg", "FOO", "", " PING", "PING ", "AUDSTOPX", "IM"};
    start_screen();
    unsigned seq = 0;
    for (const char* cmd : cases) {
        assert_badcmd(seq++, cmd);
    }
}

void test_more_arguments_than_any_command_takes_is_badcmd() {
    start_screen();
    assert_badcmd(1, "AUD,a,b,c,d");     // 4, the most it splits
    assert_badcmd(2, "AUD,a,b,c,d,e");   // past them
    assert_badcmd(3, "PING,,,,,,,,,,");  // empty ones count too
}

void test_a_file_name_that_could_leave_its_folder_or_is_too_long_is_badcmd() {
    const std::string too_long(64, 'a');  // display::FILE_NAME_CHARS, with no room for the '\0'
    const std::string cases[] = {"../a.jpg", "..", ".", ".hidden.jpg", "a/b.jpg", "/a.jpg", "a\\b.jpg", "", too_long};
    start_screen();
    unsigned seq = 0;
    for (const std::string& name : cases) {
        assert_badcmd(seq++, "IMG," + name);
        assert_badcmd(seq++, "AUD," + name + ",0");
    }
    TEST_ASSERT_EQUAL(0, fake::sd.opened.size());  // none of them reached the card
    // The longest that fits is looked for
    const std::string longest(63, 'a');
    assert_reply(reply(seq, "ERR,NOFILE"), run(seq, "IMG," + longest), "63 characters");
    TEST_ASSERT_EQUAL_STRING(("/sdcard/images/" + longest).c_str(), fake::sd.opened.back().c_str());
}

// --- Frames a screen ignores, with no reply ---

void test_frames_that_arent_a_command_for_this_screen_get_no_reply_and_run_nothing() {
    const std::string ping = command(5, "PING");
    const std::string cases[] = {
        reply(5, "OK"),                                 // a reply, as the other screen sends
        frame('<', "1,5,IMG,a.jpg"),                    // the wrong direction
        "1,5,IMG,a.jpg*" + checksum_of("1,5,IMG,a.jpg") + "\n",  // no direction
        ">1,5,IMG,a.jpg\n",                             // no checksum
        ">1,5,IMG,a.jpg*" + checksum_of("1,5,IMG,a.jpg").substr(0, 1) + "\n",  // one digit
        ">1,5,IMG,a.jpg*" + checksum_of("1,5,IMG,a.jpg") + "0\n",              // three digits
        ">1,5,IMG,a.jpg*00\n",                          // wrong
        ">1,5,IMG,a.jpg*G1\n",                          // not hex
        ">1,5,IMG,a.jpg*\n",                            // empty
        command(5, "IMG,a.jpg", 2),                     // the other screen's
        command(5, "IMG,a.jpg", 0),                     // no screen's
        frame('>', "10,5,IMG,a.jpg"),                   // address too big
        frame('>', "01,5,IMG,a.jpg"),                   // a leading zero is still address 1, so this one runs
        frame('>', "-1,5,IMG,a.jpg"),
        frame('>', " 1,5,IMG,a.jpg"),
        frame('>', ",5,IMG,a.jpg"),
        frame('>', "1,256,IMG,a.jpg"),                  // SEQ too big
        frame('>', "1,-1,IMG,a.jpg"),
        frame('>', "1,,IMG,a.jpg"),
        frame('>', "1,x,IMG,a.jpg"),
        frame('>', "1,5"),                              // no command
        frame('>', "1"),
        frame('>', ""),
        "\n",
        ">\n",
        "*\n",
    };
    start_screen();
    sd_write_jpeg("a.jpg", fake::LCD_WIDTH, fake::LCD_HEIGHT);
    for (const std::string& line : cases) {
        const std::string tx = send(line);
        if (line.rfind(">01,", 0) == 0) {
            assert_reply(reply(5, "OK"), tx, line);
            continue;
        }
        assert_reply("", tx, line);
    }
    TEST_ASSERT_EQUAL(1, fake::jpeg.decodes);  // only the 01 one ran
    // None of them upset the next command
    assert_reply(reply(6, "OK"), send(command(6, "PING")), "PING after");
}

void test_an_ignored_frame_logs_why_except_the_other_screens_and_replies() {
    start_screen();
    send(">1,5,PING\n");
    TEST_ASSERT_EQUAL(1, count_logs('W', "Ignored, no checksum: >1,5,PING"));
    send(">1,5,PING*00\n");
    TEST_ASSERT_EQUAL(1, count_logs('W', "Ignored, bad checksum: >1,5,PING*00"));
    send(frame('>', "1,256,PING"));
    TEST_ASSERT_EQUAL_MESSAGE(1, count_logs('W', "Ignored, doesn't parse: 1,256,PING"),
                              "the log shows the whole frame, not only up to its first comma");
    fake::console.clear();
    send(command(5, "PING", 2));
    send(reply(5, "OK"));
    TEST_ASSERT_EQUAL_STRING("", fake::console.c_str());
}

// --- Lines ---

void test_carriage_returns_are_ignored_anywhere() {
    start_screen();
    std::string line = command(1, "PING");
    line.insert(line.size() - 1, "\r");  // "\r\n"
    assert_reply(reply(1, "OK"), send(line), "CRLF");
    line = command(2, "PING");
    line.insert(5, "\r\r");
    assert_reply(reply(2, "OK"), send(line), "\\r inside");
}

void test_a_frame_split_across_passes_runs_once_it_has_its_newline() {
    start_screen();
    const std::string line = command(1, "PING");
    for (size_t i = 0; i < line.size() - 1; i++) {
        assert_reply("", send(line.substr(i, 1)), "part");
    }
    assert_reply(reply(1, "OK"), send("\n"), "whole");
}

void test_frames_arriving_together_each_get_a_reply_in_order() {
    start_screen();
    std::string lines;
    std::string replies;
    for (unsigned seq = 0; seq < 40; seq++) {  // more than one 128-byte read
        lines += command(seq, "PING");
        replies += reply(seq, "OK");
    }
    assert_reply(replies, send(lines), "40 frames");
    TEST_ASSERT_TRUE(fake::uart.rx.empty());
}

void test_one_pass_reads_no_more_than_the_uarts_buffers_hold_and_the_rest_waits() {
    start_screen();
    // The driver's 2048-byte buffer and the UART's 128-byte FIFO: past them, more came in while the pass ran
    const size_t buffers = 2048 + 128;
    const std::string ping = command(1, "PING");
    assert_reply("", send(std::string(buffers + 100, 'a') + "\n" + ping), "first pass");
    TEST_ASSERT_EQUAL(100 + 1 + ping.size(), fake::uart.rx.size());
    assert_reply(reply(1, "OK"), send(""), "next pass");
    TEST_ASSERT_TRUE(fake::uart.rx.empty());
}

void test_a_line_up_to_96_characters_is_read_and_a_longer_one_is_dropped() {
    start_screen();
    // ">1,1,TMR," and "*CK" around the seconds, with leading zeros
    const std::string seconds_96(96 - 12, '0');
    const std::string line_96 = command(1, "TMR," + seconds_96.substr(1) + "7");
    TEST_ASSERT_EQUAL(97, line_96.size());  // and its "\n"
    assert_reply(reply(1, "OK"), send(line_96), "96 characters");
    const std::string line_97 = command(2, "TMR," + seconds_96 + "7");
    assert_reply("", send(line_97), "97 characters");
    // Far past it, then the next line is read from its start
    assert_reply("", send(">1,3,IMG," + std::string(1000, 'a') + "*00\n"), "1000 characters");
    assert_reply(reply(4, "OK"), send(command(4, "PING")), "PING after");
}

// --- A repeated SEQ ---

void test_the_same_seq_and_command_again_gets_the_reply_again_without_running_it() {
    start_screen();
    sd_write_jpeg("a.jpg", fake::LCD_WIDTH, fake::LCD_HEIGHT);
    Wav wav;
    wav.frames = 8000;
    sd_write_wav("a.wav", wav);
    const std::string img = run(7, "IMG,a.jpg");
    assert_reply(img, run(7, "IMG,a.jpg"), "IMG again");
    TEST_ASSERT_EQUAL(1, fake::jpeg.decodes);
    TEST_ASSERT_EQUAL(1, count_logs('W', "Repeated 7,IMG,a.jpg: reply sent again"));
    run(8, "AUD,a.wav,0");
    assert_reply(reply(8, "OK,1000"), run(8, "AUD,a.wav,0"), "AUD again");
    TEST_ASSERT_EQUAL(2, fake::sd.opened.size());  // the image and the prompt, once each: the prompt isn't restarted
}

void test_an_err_reply_is_sent_again_too() {
    start_screen();
    assert_reply(reply(7, "ERR,NOFILE"), run(7, "IMG,missing.jpg"), "IMG");
    assert_reply(reply(7, "ERR,NOFILE"), run(7, "IMG,missing.jpg"), "IMG again");
    assert_reply(reply(8, "ERR,BADCMD"), run(8, "FOO"), "FOO");
    assert_reply(reply(8, "ERR,BADCMD"), run(8, "FOO"), "FOO again");
    TEST_ASSERT_EQUAL(1, fake::sd.opened.size());
}

void test_a_new_seq_runs_the_same_command_again() {
    start_screen();
    sd_write_jpeg("a.jpg", fake::LCD_WIDTH, fake::LCD_HEIGHT);
    run(7, "IMG,a.jpg");
    assert_reply(reply(8, "OK"), run(8, "IMG,a.jpg"), "IMG");
    TEST_ASSERT_EQUAL(2, fake::jpeg.decodes);
    // SEQ counts round from 255 to 0
    run(255, "IMG,a.jpg");
    assert_reply(reply(0, "OK"), run(0, "IMG,a.jpg"), "IMG at 0");
    TEST_ASSERT_EQUAL(4, fake::jpeg.decodes);
}

void test_the_same_seq_with_another_command_runs_it_as_after_an_mcu_restart() {
    start_screen();
    sd_write_jpeg("a.jpg", fake::LCD_WIDTH, fake::LCD_HEIGHT);
    run(0, "PING");
    assert_reply(reply(0, "OK"), run(0, "IMG,a.jpg"), "IMG");
    TEST_ASSERT_EQUAL(1, fake::jpeg.decodes);
    assert_reply(reply(0, "ERR,NOFILE"), run(0, "IMG,b.jpg"), "IMG b");
}

void test_only_the_last_command_is_resent() {
    start_screen();
    sd_write_jpeg("a.jpg", fake::LCD_WIDTH, fake::LCD_HEIGHT);
    run(1, "IMG,a.jpg");
    run(2, "PING");
    assert_reply(reply(1, "OK"), run(1, "IMG,a.jpg"), "IMG, 2 back");
    TEST_ASSERT_EQUAL(2, fake::jpeg.decodes);
}

void test_frames_ignored_in_between_dont_forget_the_last_command() {
    start_screen();
    sd_write_jpeg("a.jpg", fake::LCD_WIDTH, fake::LCD_HEIGHT);
    run(1, "IMG,a.jpg");
    send(command(2, "PING", 2));          // the other screen's
    send(reply(1, "OK"));                 // a reply on the bus
    send(">1,2,PING*00\n");               // a bad checksum
    send(">1,3," + std::string(200, 'a') + "\n");  // too long
    assert_reply(reply(1, "OK"), run(1, "IMG,a.jpg"), "IMG again");
    TEST_ASSERT_EQUAL(1, fake::jpeg.decodes);
}

void test_the_first_command_after_power_up_runs_whatever_its_seq() {
    start_screen();
    assert_reply(reply(0, "OK"), run(0, "PING"), "SEQ 0");  // _last_seq starts at 0, but nothing's been run
    TEST_ASSERT_EQUAL(0, count_logs('W', "Repeated"));
}

// --- Logs ---

void test_each_command_run_is_logged_with_its_reply() {
    start_screen();
    Wav wav;
    wav.frames = 8000;
    sd_write_wav("a.wav", wav);
    run(1, "PING");
    run(2, "AUD,a.wav,500");
    run(3, "IMG,missing.jpg");
    run(4, "FOO,1");
    TEST_ASSERT_EQUAL(1, count_logs('I', "bus: PING: OK"));
    TEST_ASSERT_EQUAL(1, count_logs('I', "bus: AUD,a.wav,500: OK,1000"));
    TEST_ASSERT_EQUAL(1, count_logs('E', "bus: IMG,missing.jpg: ERR,NOFILE"));
    TEST_ASSERT_EQUAL(1, count_logs('E', "bus: FOO,1: ERR,BADCMD"));
}

void test_a_reply_the_uart_doesnt_take_is_logged_and_the_mcu_asks_again() {
    start_screen();
    fake::uart.write_fails = true;
    TEST_ASSERT_EQUAL_STRING("", run(5, "PING").c_str());
    TEST_ASSERT_EQUAL(1, count_logs('E', "Reply not sent: the MCU will time out and ask again"));
    TEST_ASSERT_EQUAL_STRING("", run(5, "PING").c_str());  // the MCU's retry, resent from the last reply
    TEST_ASSERT_EQUAL(1, count_logs('E', "Reply not sent again"));
    fake::uart.write_fails = false;
    assert_reply(reply(5, "OK"), run(5, "PING"), "PING once the UART takes it");
}

void test_without_the_uarts_driver_nothing_is_read() {
    bus_receive(command(1, "PING"));  // never started: bus::init() wasn't run, or failed
    bus::update();
    TEST_ASSERT_EQUAL(command(1, "PING").size(), fake::uart.rx.size());
    TEST_ASSERT_EQUAL_STRING("", take_tx().c_str());
}

void test_no_argument_is_never_a_file_name_or_code() {
    TEST_ASSERT_FALSE(bus::_valid_file_name(nullptr));
    TEST_ASSERT_FALSE(bus::_valid_code_field(nullptr));
    TEST_ASSERT_TRUE(bus::_valid_file_name("a.jpg"));
    TEST_ASSERT_TRUE(bus::_valid_code_field("ZEROING"));
}

// --- RS485 echo (RS485_ECHO, the screen1_echo and screen2_echo builds) ---

namespace {

// A frame as it's printed in an echo line: without its "\n"
std::string echoed(const std::string& frame_text) {
    return frame_text.substr(0, frame_text.size() - 1);
}

// The console lines that are echo lines ("I bus: RX..."), in order
std::vector<std::string> echo_lines() {
    std::vector<std::string> lines;
    size_t start = 0;
    while (start < fake::console.size()) {
        const size_t end = fake::console.find('\n', start);
        const std::string line = fake::console.substr(start, end - start);
        if (line.rfind("I bus: RX", 0) == 0) {
            lines.push_back(line);
        }
        start = end == std::string::npos ? fake::console.size() : end + 1;
    }
    return lines;
}

// The screen started, with the echo on
void start_screen_echoing() {
    bus::_echo = true;
    start_screen();
}

}  // namespace

void test_echo_is_off_unless_the_build_turns_it_on() {
    TEST_ASSERT_EQUAL(0, RS485_ECHO);  // the native build, like screen1 and screen2
    TEST_ASSERT_FALSE(bus::_echo);
    start_screen();
    assert_reply(reply(7, "OK"), run(7, "PING"), "PING");
    bus::update();
    TEST_ASSERT_EQUAL(0, echo_lines().size());
    TEST_ASSERT_EQUAL(0, count_logs('I', "RS485 echo on"));
}

void test_echo_says_so_at_init() {
    start_screen();
    TEST_ASSERT_EQUAL(0, count_logs('I', "RS485 echo on"));
    bus::_echo = true;
    TEST_ASSERT_EQUAL(ESP_OK, bus::init());
    TEST_ASSERT_EQUAL(1, count_logs('I', "RS485 echo on: every byte received is printed, as \"RX: ...\""));
}

void test_echo_prints_each_line_before_running_it_and_the_reply_is_unchanged() {
    start_screen_echoing();
    const std::string ping = command(7, "PING");
    assert_reply(reply(7, "OK"), send(ping), "PING with the echo on");
    const std::vector<std::string> lines = echo_lines();
    TEST_ASSERT_EQUAL(1, lines.size());
    TEST_ASSERT_EQUAL_STRING(("I bus: RX: " + echoed(ping)).c_str(), lines[0].c_str());
    TEST_ASSERT_TRUE(fake::console.find("I bus: RX: ") < fake::console.find("I bus: PING: OK"));
}

void test_echo_prints_the_lines_the_screen_ignores() {
    start_screen_echoing();
    const std::string other_screen = command(8, "PING", 2);
    const std::string other_reply = frame('<', "2,8,OK");
    const std::string bad_checksum = ">1,9,PING*00\n";
    TEST_ASSERT_EQUAL_STRING("", send(other_screen + other_reply + bad_checksum).c_str());
    const std::vector<std::string> lines = echo_lines();
    TEST_ASSERT_EQUAL(3, lines.size());
    TEST_ASSERT_EQUAL_STRING(("I bus: RX: " + echoed(other_screen)).c_str(), lines[0].c_str());
    TEST_ASSERT_EQUAL_STRING(("I bus: RX: " + echoed(other_reply)).c_str(), lines[1].c_str());
    TEST_ASSERT_EQUAL_STRING("I bus: RX: >1,9,PING*00", lines[2].c_str());
}

void test_echo_escapes_bytes_that_arent_printable() {
    start_screen_echoing();
    send(std::string("\x8F\r\\A\x7F\x1F ~", 8) + std::string(1, '\0') + "\n");
    const std::vector<std::string> lines = echo_lines();
    TEST_ASSERT_EQUAL(1, lines.size());
    TEST_ASSERT_EQUAL_STRING("I bus: RX: \\x8F\\x0D\\\\A\\x7F\\x1F ~\\x00", lines[0].c_str());
    TEST_ASSERT_EQUAL(1, count_logs('I', "RX: "));
}

void test_echo_prints_bytes_with_no_line_end_once_a_burst_ends() {
    start_screen_echoing();
    TEST_ASSERT_EQUAL_STRING("", send("\x55\xAA").c_str());
    TEST_ASSERT_EQUAL(0, echo_lines().size());  // more may come in the next pass
    bus::update();  // nothing more: the burst is over
    const std::vector<std::string> lines = echo_lines();
    TEST_ASSERT_EQUAL(1, lines.size());
    TEST_ASSERT_EQUAL_STRING("I bus: RX (no line end yet): U\\xAA", lines[0].c_str());
    bus::update();
    TEST_ASSERT_EQUAL(1, echo_lines().size());  // printed once
}

void test_echo_prints_a_long_run_in_pieces_of_echo_bytes() {
    start_screen_echoing();
    send(std::string(2 * bus::ECHO_BYTES + 5, 'A') + "\n");
    const std::vector<std::string> lines = echo_lines();
    TEST_ASSERT_EQUAL(3, lines.size());
    const std::string piece = "I bus: RX (no line end yet): " + std::string(bus::ECHO_BYTES, 'A');
    TEST_ASSERT_EQUAL_STRING(piece.c_str(), lines[0].c_str());
    TEST_ASSERT_EQUAL_STRING(piece.c_str(), lines[1].c_str());
    TEST_ASSERT_EQUAL_STRING("I bus: RX: AAAAA", lines[2].c_str());
}

void test_echo_prints_an_empty_line_and_the_next_line_whole() {
    start_screen_echoing();
    const std::string ping = command(7, "PING");
    assert_reply(reply(7, "OK"), send("\n" + ping), "PING after an empty line");
    const std::vector<std::string> lines = echo_lines();
    TEST_ASSERT_EQUAL(2, lines.size());
    TEST_ASSERT_EQUAL_STRING("I bus: RX: ", lines[0].c_str());
    TEST_ASSERT_EQUAL_STRING(("I bus: RX: " + echoed(ping)).c_str(), lines[1].c_str());
}

void test_escape_refuses_text_it_doesnt_fit_in() {
    char text[8] = "unused";
    TEST_ASSERT_EQUAL(0, bus::_escape(0x8F, text, 4));  // "\x8F" and its '\0' need 5
    TEST_ASSERT_EQUAL_STRING("unused", text);
    TEST_ASSERT_EQUAL(4, bus::_escape(0x8F, text, 5));
    TEST_ASSERT_EQUAL_STRING("\\x8F", text);
    TEST_ASSERT_EQUAL(0, bus::_escape('A', text, 1));
    TEST_ASSERT_EQUAL(0, bus::_escape('A', nullptr, sizeof(text)));
    TEST_ASSERT_EQUAL(1, bus::_escape('A', text, 2));
    TEST_ASSERT_EQUAL_STRING("A", text);
}

// Invariant: the echo never holds more than ECHO_BYTES, but if memory ever said so, the bytes are dropped, logged
void test_echo_drops_an_overrun_echo_buffer_and_logs_it() {
    start_screen_echoing();
    bus::_echo_length = bus::ECHO_BYTES + 1;
    bus::update();
    TEST_ASSERT_EQUAL(1, count_logs('E', "Echo buffer overrun (129 bytes), dropped"));
    TEST_ASSERT_EQUAL(0, bus::_echo_length);
    TEST_ASSERT_EQUAL(0, echo_lines().size());
    assert_reply(reply(7, "OK"), run(7, "PING"), "PING after the overrun");
    TEST_ASSERT_EQUAL(1, echo_lines().size());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_init_starts_uart1_at_115200_8n1_with_no_flow_control_on_the_rs485_pins);
    RUN_TEST(test_init_returns_and_logs_the_uarts_error);
    RUN_TEST(test_without_the_uart_update_reads_and_sends_nothing);
    RUN_TEST(test_the_protocol_docs_example_frames_get_the_replies_it_shows);
    RUN_TEST(test_a_reply_is_this_screens_address_the_seq_and_status_with_an_uppercase_checksum);
    RUN_TEST(test_ping_is_ok);
    RUN_TEST(test_img_replies_ok_once_the_image_is_on_the_screen);
    RUN_TEST(test_img_replies_nofile_or_draw);
    RUN_TEST(test_clr_fills_the_screen_with_black);
    RUN_TEST(test_tmr_draws_the_timer_for_whole_seconds_up_to_the_largest_32_bit_number);
    RUN_TEST(test_tmr_with_anything_but_a_whole_number_is_badcmd);
    RUN_TEST(test_vlt_draws_volts_and_dash_erases_them);
    RUN_TEST(test_vlt_out_of_range_or_not_a_number_is_badcmd);
    RUN_TEST(test_code_draws_the_error_code_and_its_state);
    RUN_TEST(test_code_with_a_bad_name_or_state_is_badcmd);
    RUN_TEST(test_aud_plays_the_prompt_and_replies_with_one_plays_length);
    RUN_TEST(test_aud_replies_nofile_or_audio);
    RUN_TEST(test_aud_with_a_bad_repeat_is_badcmd);
    RUN_TEST(test_audstop_stops_the_prompt_and_is_ok_with_nothing_playing);
    RUN_TEST(test_each_command_with_the_wrong_number_of_arguments_is_badcmd);
    RUN_TEST(test_more_arguments_than_any_command_takes_is_badcmd_however_many);
    RUN_TEST(test_the_checksum_counts_no_more_than_a_frames_96_characters);
    RUN_TEST(test_an_unknown_or_lowercase_command_is_badcmd);
    RUN_TEST(test_more_arguments_than_any_command_takes_is_badcmd);
    RUN_TEST(test_a_file_name_that_could_leave_its_folder_or_is_too_long_is_badcmd);
    RUN_TEST(test_frames_that_arent_a_command_for_this_screen_get_no_reply_and_run_nothing);
    RUN_TEST(test_an_ignored_frame_logs_why_except_the_other_screens_and_replies);
    RUN_TEST(test_carriage_returns_are_ignored_anywhere);
    RUN_TEST(test_a_frame_split_across_passes_runs_once_it_has_its_newline);
    RUN_TEST(test_frames_arriving_together_each_get_a_reply_in_order);
    RUN_TEST(test_one_pass_reads_no_more_than_the_uarts_buffers_hold_and_the_rest_waits);
    RUN_TEST(test_a_line_up_to_96_characters_is_read_and_a_longer_one_is_dropped);
    RUN_TEST(test_the_same_seq_and_command_again_gets_the_reply_again_without_running_it);
    RUN_TEST(test_an_err_reply_is_sent_again_too);
    RUN_TEST(test_a_new_seq_runs_the_same_command_again);
    RUN_TEST(test_the_same_seq_with_another_command_runs_it_as_after_an_mcu_restart);
    RUN_TEST(test_only_the_last_command_is_resent);
    RUN_TEST(test_frames_ignored_in_between_dont_forget_the_last_command);
    RUN_TEST(test_the_first_command_after_power_up_runs_whatever_its_seq);
    RUN_TEST(test_each_command_run_is_logged_with_its_reply);
    RUN_TEST(test_a_reply_the_uart_doesnt_take_is_logged_and_the_mcu_asks_again);
    RUN_TEST(test_without_the_uarts_driver_nothing_is_read);
    RUN_TEST(test_no_argument_is_never_a_file_name_or_code);
    RUN_TEST(test_echo_is_off_unless_the_build_turns_it_on);
    RUN_TEST(test_echo_says_so_at_init);
    RUN_TEST(test_echo_prints_each_line_before_running_it_and_the_reply_is_unchanged);
    RUN_TEST(test_echo_prints_the_lines_the_screen_ignores);
    RUN_TEST(test_echo_escapes_bytes_that_arent_printable);
    RUN_TEST(test_echo_prints_bytes_with_no_line_end_once_a_burst_ends);
    RUN_TEST(test_echo_prints_a_long_run_in_pieces_of_echo_bytes);
    RUN_TEST(test_echo_prints_an_empty_line_and_the_next_line_whole);
    RUN_TEST(test_escape_refuses_text_it_doesnt_fit_in);
    RUN_TEST(test_echo_drops_an_overrun_echo_buffer_and_logs_it);
    return UNITY_END();
}
