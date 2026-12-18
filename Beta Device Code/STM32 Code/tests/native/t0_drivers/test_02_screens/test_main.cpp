// test_02_screens
// Tier 0 (the module on the fake hardware): screens.cpp, the RS485 link to the two smart screens (SCREEN_PROTOCOL.md),
// on the fake UART with fake smart screens answering. New with the beta device: the Pi drew on its own display with
// pygame, so there's no Pi test to port. What the Pi's display tests checked from HMI.py's side is in test_06_hmi
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include <climits>

#include "with_screens.h"

using screens::CommandKind;

namespace {

// What's waiting on the bus for the firmware to read
std::string bus_rx() {
    return std::string(fake::screen_bus.rx.begin(), fake::screen_bus.rx.end());
}

// The screens up, both answering, and the bus record cleared
void init_both() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_screens());
    fake::screen_bus.lines.clear();
    fake::smart_screens[0].received.clear();
    fake::smart_screens[1].received.clear();
}

}  // namespace

void setUp() {
    reset_fakes();
    reset_screens();
    connect_smart_screens();
}

void tearDown() {}

// --- Frames ---

void test_checksums_match_the_protocol_examples() {
    const char* const lines[] = {
        ">1,7,IMG,alignment.jpg*45", "<1,7,OK*02",      ">2,8,IMG,alignment.jpg*49",
        "<2,8,OK*0E",                ">1,9,AUD,alignment.wav,1000*68", "<1,9,OK,6840*2A",
    };
    for (const char* line : lines) {
        const char* star = strrchr(line, '*');
        TEST_ASSERT_EQUAL_HEX8_MESSAGE(strtoul(star + 1, nullptr, 16), screens::_checksum(line + 1, star), line);
    }
}

void test_commands_and_replies_are_framed_like_the_protocol_example() {
    init_both();
    screens::_seq = 6;  // so the next command is 7, as in SCREEN_PROTOCOL.md's example

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::send_to_all(CommandKind::IMG, "IMG,alignment.jpg"));
    screens::update();
    TEST_ASSERT_EQUAL_STRING(">1,7,IMG,alignment.jpg*45", fake::screen_bus.lines.back().c_str());
    TEST_ASSERT_EQUAL_STRING("<1,7,OK*02\n", bus_rx().c_str());
    screens::update();  // reads the reply, sends the next
    TEST_ASSERT_EQUAL_STRING(">2,8,IMG,alignment.jpg*49", fake::screen_bus.lines.back().c_str());
    TEST_ASSERT_EQUAL_STRING("<2,8,OK*0E\n", bus_rx().c_str());
    screens::update();

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::send_to_all(CommandKind::AUD, "AUD,alignment.wav,1000"));
    screens::update();
    TEST_ASSERT_EQUAL_STRING(">1,9,AUD,alignment.wav,1000*68", fake::screen_bus.lines.back().c_str());
    TEST_ASSERT_EQUAL_STRING("<1,9,OK,6840*2A\n", bus_rx().c_str());
    run_screens_ms(5);

    TEST_ASSERT_EQUAL_STRING(fake::screen_bus.tx.c_str() + fake::screen_bus.tx.size() - 1, "\n");  // lines end in \n
    TEST_ASSERT_EQUAL(0, screens::_queue_count);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::get_last_error());
}

// --- Sending ---

void test_send_to_all_reaches_both_screens_in_order() {
    init_both();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::send_to_all(CommandKind::CLR, "CLR"));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::send_to_all(CommandKind::TMR, "TMR,61"));
    run_screens_ms(10);

    for (const fake::SmartScreen& screen : fake::smart_screens) {
        TEST_ASSERT_EQUAL(2, screen.received.size());
        TEST_ASSERT_EQUAL_STRING("CLR", screen.received[0].c_str());
        TEST_ASSERT_EQUAL_STRING("TMR,61", screen.received[1].c_str());
    }
    // Screen 1, screen 2, then the next command
    TEST_ASSERT_EQUAL(4, fake::screen_bus.lines.size());
    TEST_ASSERT_EQUAL('1', fake::screen_bus.lines[0][1]);
    TEST_ASSERT_EQUAL('2', fake::screen_bus.lines[1][1]);
    TEST_ASSERT_EQUAL('1', fake::screen_bus.lines[2][1]);
}

void test_one_command_at_a_time_each_waiting_for_its_reply() {
    init_both();
    fake::smart_screens[0].answering = false;
    screens::send_to_all(CommandKind::CLR, "CLR");

    run_screens_ms(screens::REPLY_TIMEOUT_MS);  // not timed out yet
    TEST_ASSERT_EQUAL(1, fake::screen_bus.lines.size());
    TEST_ASSERT_TRUE(fake::smart_screens[1].received.empty());  // screen 2's waits
}

void test_each_new_command_gets_the_next_sequence_number_and_a_retry_keeps_it() {
    init_both();
    const uint8_t first = screens::_seq + 1;
    fake::smart_screens[1].answering = false;
    screens::send_to_all(CommandKind::CLR, "CLR");
    run_screens_ms(screens::REPLY_TIMEOUT_MS + 5);  // screen 2's resent once

    const std::vector<std::string> to_1 = lines_to(1);
    const std::vector<std::string> to_2 = lines_to(2);
    TEST_ASSERT_EQUAL(1, to_1.size());
    TEST_ASSERT_EQUAL(2, to_2.size());
    TEST_ASSERT_EQUAL_STRING(screen_frame('>', "1," + std::to_string(first) + ",CLR").c_str(), to_1[0].c_str());
    TEST_ASSERT_EQUAL_STRING(screen_frame('>', "2," + std::to_string(first + 1) + ",CLR").c_str(), to_2[0].c_str());
    TEST_ASSERT_EQUAL_STRING(to_2[0].c_str(), to_2[1].c_str());
}

void test_sequence_number_wraps_after_255() {
    init_both();
    screens::_seq = 254;
    screens::send_to_all(CommandKind::CLR, "CLR");
    run_screens_ms(5);
    TEST_ASSERT_EQUAL_STRING(screen_frame('>', "1,255,CLR").c_str(), fake::screen_bus.lines[0].c_str());
    TEST_ASSERT_EQUAL_STRING(screen_frame('>', "2,0,CLR").c_str(), fake::screen_bus.lines[1].c_str());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::get_last_error());
}

void test_an_unanswered_command_is_retried_then_fails() {
    init_both();
    fake::smart_screens[0].answering = false;
    screens::send_to_all(CommandKind::IMG, "IMG,paused.jpg");

    // Resent once more than REPLY_TIMEOUT_MS has passed since it went out (on the first update), SEND_ATTEMPTS times in all
    run_screens_ms(screens::REPLY_TIMEOUT_MS + 1);
    TEST_ASSERT_EQUAL(1, fake::smart_screens[0].received.size());
    run_screens_ms(1);
    TEST_ASSERT_EQUAL(2, fake::smart_screens[0].received.size());
    run_screens_ms((screens::SEND_ATTEMPTS - 1) * (screens::REPLY_TIMEOUT_MS + 1));
    TEST_ASSERT_EQUAL(screens::SEND_ATTEMPTS, fake::smart_screens[0].received.size());

    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN1_NO_REPLY, screens::get_last_error());
    TEST_ASSERT_EQUAL(screens::SEND_ATTEMPTS - 1, count_logs("WARNING", "Screen 1 didn't reply to \"IMG,paused.jpg\""));
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Screen 1 didn't reply to \"IMG,paused.jpg\" after 3 attempts"));
    // Then on to screen 2's
    run_screens_ms(2);
    TEST_ASSERT_EQUAL(1, fake::smart_screens[1].received.size());
    TEST_ASSERT_EQUAL(0, screens::_queue_count);
}

void test_a_reply_to_a_retry_succeeds() {
    init_both();
    fake::smart_screens[0].answering = false;
    screens::send_to_all(CommandKind::CLR, "CLR");
    run_screens_ms(screens::REPLY_TIMEOUT_MS);
    fake::smart_screens[0].answering = true;  // answers the retry
    run_screens_ms(10);

    TEST_ASSERT_EQUAL(2, fake::smart_screens[0].received.size());
    TEST_ASSERT_EQUAL(0, screens::_queue_count);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::get_last_error());
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "attempt 1/3"));
}

// --- Replies ---

void test_replies_that_arent_for_the_command_in_flight_are_ignored() {
    init_both();
    fake::smart_screens[0].answering = false;
    screens::send_to_all(CommandKind::CLR, "CLR");
    screens::update();
    const std::string seq = std::to_string(screens::_seq);
    const std::string late_seq = std::to_string(uint8_t(screens::_seq - 1));

    const std::string ignored[] = {
        screen_frame('<', "1," + late_seq + ",OK"),  // a late reply to an earlier command
        screen_frame('<', "2," + seq + ",OK"),  // the other screen
        screen_frame('>', "1," + seq + ",OK"),  // a command, not a reply
        "<1," + seq + ",OK*00",  // bad checksum
        "<1," + seq + ",OK",  // no checksum
        screen_frame('<', "1"),  // garbled
        "",
    };
    for (const std::string& line : ignored) {
        screen_bus_receive(line + "\n");
        screens::update();
        TEST_ASSERT_TRUE_MESSAGE(screens::_in_flight, line.c_str());
        TEST_ASSERT_EQUAL_MESSAGE(2, screens::_queue_count, line.c_str());
    }
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::get_last_error());

    // The real one
    screen_bus_receive(screen_frame('<', "1," + seq + ",OK") + "\n");
    screens::update();
    TEST_ASSERT_EQUAL(1, screens::_queue_count);
}

void test_a_reply_with_nothing_in_flight_is_ignored() {
    init_both();
    screen_bus_receive(screen_frame('<', "1," + std::to_string(screens::_seq) + ",ERR,DRAW") + "\n");
    screens::update();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::get_last_error());
}

void test_carriage_returns_are_ignored_and_a_reply_can_arrive_in_pieces() {
    init_both();
    fake::screen_bus.responder = nullptr;  // replies by hand
    screens::send_to_all(CommandKind::CLR, "CLR");
    screens::update();
    const std::string reply = screen_frame('<', "1," + std::to_string(screens::_seq) + ",OK") + "\r\n";

    screen_bus_receive(reply.substr(0, 4));
    screens::update();
    TEST_ASSERT_EQUAL(2, screens::_queue_count);
    screen_bus_receive(reply.substr(4));
    screens::update();
    TEST_ASSERT_EQUAL(1, screens::_queue_count);
}

void test_an_overlong_line_is_dropped_whole() {
    init_both();
    fake::screen_bus.responder = nullptr;
    screens::send_to_all(CommandKind::CLR, "CLR");
    screens::update();
    const std::string reply = screen_frame('<', "1," + std::to_string(screens::_seq) + ",OK");

    // A good reply, with junk in front of it running past LINE_CHARS: not read as the reply
    screen_bus_receive(std::string(screens::LINE_CHARS, 'x') + reply + "\n");
    screens::update();
    TEST_ASSERT_EQUAL(2, screens::_queue_count);
    // The next line is read
    screen_bus_receive(reply + "\n");
    screens::update();
    TEST_ASSERT_EQUAL(1, screens::_queue_count);
}

void test_update_reads_no_more_than_the_uarts_256_character_buffer_a_call() {
    // SERIAL_RX_BUFFER_SIZE (platformio.ini): what's left waits for the next call
    init_both();
    fake::screen_bus.responder = nullptr;
    screens::send_to_all(CommandKind::CLR, "CLR");
    screens::update();
    const std::string reply = screen_frame('<', "1," + std::to_string(screens::_seq) + ",OK");
    screen_bus_receive(std::string(300, 'x') + "\n" + reply + "\n");
    screens::update();
    TEST_ASSERT_EQUAL(300 - 256 + 1 + reply.size() + 1, fake::screen_bus.rx.size());
    TEST_ASSERT_EQUAL(2, screens::_queue_count);
    screens::update();
    TEST_ASSERT_TRUE(fake::screen_bus.rx.empty());
    TEST_ASSERT_EQUAL(1, screens::_queue_count);
}

void test_err_replies_map_to_error_codes() {
    const struct {
        CommandKind kind;
        const char* body;
        const char* status;
        ErrorCode error;
    } cases[] = {
        {CommandKind::IMG, "IMG,missing.jpg", "ERR,NOFILE", ErrorCode::ERROR_UNKNOWN_IMAGE},  // fatal, as on the Pi
        {CommandKind::IMG, "IMG,broken.jpg", "ERR,DRAW", ErrorCode::ERROR_SCREEN_DRAW_FAILED},
        {CommandKind::AUD, "AUD,missing.wav,0", "ERR,NOFILE", ErrorCode::ERROR_SCREEN_AUDIO_FAILED},
        {CommandKind::AUD, "AUD,broken.wav,0", "ERR,AUDIO", ErrorCode::ERROR_SCREEN_AUDIO_FAILED},
        {CommandKind::TMR, "TMR,x", "ERR,BADCMD", ErrorCode::ERROR_SCREEN_BAD_COMMAND},
        {CommandKind::CLR, "CLR", "ERR", ErrorCode::ERROR_SCREEN_DRAW_FAILED},  // no reason
        {CommandKind::AUDSTOP, "AUDSTOP", "ERR", ErrorCode::ERROR_SCREEN_AUDIO_FAILED},
        {CommandKind::AUD, "AUD,x", "ERR,BADCMD", ErrorCode::ERROR_SCREEN_BAD_COMMAND},
        {CommandKind::CODE, "CODE,A,B", "ERR,BADCMD", ErrorCode::ERROR_SCREEN_BAD_COMMAND},  // older firmware
    };
    for (const auto& test_case : cases) {
        setUp();
        init_both();
        const std::string status = test_case.status;
        fake::smart_screens[1].status = [status](const std::string&) { return status; };

        screens::send_to_all(test_case.kind, test_case.body);
        run_screens_ms(5);
        TEST_ASSERT_ERROR(test_case.error, screens::get_last_error());
        TEST_ASSERT_EQUAL_MESSAGE(1, count_logs("ERROR", (std::string("Screen 2 failed \"") + test_case.body).c_str()),
                                  test_case.body);
        TEST_ASSERT_EQUAL(0, screens::_queue_count);  // a failed command isn't retried
        TEST_ASSERT_EQUAL(1, fake::smart_screens[1].received.size());
    }
}

void test_the_first_error_is_kept_until_read_then_cleared() {
    init_both();
    fake::smart_screens[0].status = [](const std::string& body) {
        return body.rfind("IMG", 0) == 0 ? "ERR,NOFILE" : "ERR,BADCMD";
    };
    screens::send_to_all(CommandKind::IMG, "IMG,missing.jpg");
    screens::send_to_all(CommandKind::CLR, "CLR");
    run_screens_ms(10);

    TEST_ASSERT_ERROR(ErrorCode::ERROR_UNKNOWN_IMAGE, screens::get_last_error());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::get_last_error());

    screens::send_to_all(CommandKind::CLR, "CLR");
    run_screens_ms(10);
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_BAD_COMMAND, screens::get_last_error());
}

void test_a_missing_image_isnt_hidden_by_an_earlier_screen_failure() {
    // ERROR_UNKNOWN_IMAGE is fatal and the others only abort, so the fatal one is kept even when it comes
    // second
    init_both();
    fake::smart_screens[0].status = [](const std::string& body) {
        return body.rfind("IMG", 0) == 0 ? "ERR,NOFILE" : "ERR,BADCMD";
    };
    screens::send_to_all(CommandKind::CLR, "CLR");
    screens::send_to_all(CommandKind::IMG, "IMG,missing.jpg");
    screens::send_to_all(CommandKind::CLR, "CLR");  // a later screen failure doesn't replace it either
    run_screens_ms(20);

    TEST_ASSERT_ERROR(ErrorCode::ERROR_UNKNOWN_IMAGE, screens::get_last_error());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::get_last_error());
}

void test_a_full_queue_refuses_the_command_whole() {
    init_both();
    fake::smart_screens[0].answering = false;
    fake::smart_screens[1].answering = false;
    for (size_t i = 0; i < screens::QUEUE_LENGTH / screens::SCREEN_COUNT; i++) {
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::send_to_all(CommandKind::TMR, "TMR,1"));
    }
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_QUEUE_FULL, screens::send_to_all(CommandKind::CLR, "CLR"));
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Screen command queue full, \"CLR\" not sent"));
    TEST_ASSERT_EQUAL(screens::QUEUE_LENGTH, screens::_queue_count);

    // One slot free isn't room for both screens' copies
    screens::_queue_count--;
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_QUEUE_FULL, screens::send_to_all(CommandKind::CLR, "CLR"));
    TEST_ASSERT_EQUAL(screens::QUEUE_LENGTH - 1, screens::_queue_count);
}

void test_the_queue_keeps_working_as_it_wraps() {
    init_both();
    for (int round = 0; round < 3 * int(screens::QUEUE_LENGTH); round++) {
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION,
                          screens::send_to_all(CommandKind::TMR, ("TMR," + std::to_string(round)).c_str()));
        run_screens_ms(3);
    }
    TEST_ASSERT_EQUAL(0, screens::_queue_count);
    TEST_ASSERT_EQUAL(3 * screens::QUEUE_LENGTH, fake::smart_screens[1].received.size());
    TEST_ASSERT_EQUAL_STRING("TMR,47", fake::smart_screens[1].received.back().c_str());
}

void test_a_long_body_is_cut_to_fit() {
    init_both();
    const std::string body = "IMG," + std::string(100, 'a') + ".jpg";
    screens::send_to_all(CommandKind::IMG, body.c_str());
    run_screens_ms(5);
    TEST_ASSERT_EQUAL_STRING(body.substr(0, screens::BODY_CHARS - 1).c_str(), fake::smart_screens[0].received[0].c_str());
    TEST_ASSERT_TRUE(fake::screen_bus.lines[0].size() < screens::LINE_CHARS);
}

// --- AUD replies ---

void test_aud_replies_carry_the_prompt_length_and_when_it_started() {
    init_both();
    fake::smart_screens[1].audio_length_ms = 4321;
    TEST_ASSERT_FALSE(screens::get_audio_reply(0).replied);

    fake::now_ms = 1000;
    screens::send_to_all(CommandKind::AUD, "AUD,alignment.wav,1000");
    run_screens_ms(1);  // sent to screen 1, its reply read on the next update
    TEST_ASSERT_FALSE(screens::get_audio_reply(0).replied);
    run_screens_ms(1);
    const screens::AudioReply first = screens::get_audio_reply(0);
    TEST_ASSERT_TRUE(first.replied);
    TEST_ASSERT_EQUAL_UINT32(1002, first.reply_ms);
    TEST_ASSERT_EQUAL_UINT32(6840, first.length_ms);
    TEST_ASSERT_FALSE(screens::get_audio_reply(1).replied);  // not yet
    run_screens_ms(1);
    TEST_ASSERT_TRUE(screens::get_audio_reply(1).replied);
    TEST_ASSERT_EQUAL_UINT32(1003, screens::get_audio_reply(1).reply_ms);
    TEST_ASSERT_EQUAL_UINT32(4321, screens::get_audio_reply(1).length_ms);

    // A new AUD forgets the last one's reply until its own comes
    screens::send_to_all(CommandKind::AUD, "AUD,paused.wav,0");
    TEST_ASSERT_FALSE(screens::get_audio_reply(0).replied);
    TEST_ASSERT_FALSE(screens::get_audio_reply(1).replied);
}

void test_an_aud_that_fails_never_counts_as_replied() {
    init_both();
    fake::smart_screens[0].status = [](const std::string&) { return std::string("ERR,AUDIO"); };
    screens::send_to_all(CommandKind::AUD, "AUD,alignment.wav,0");
    run_screens_ms(5);
    TEST_ASSERT_FALSE(screens::get_audio_reply(0).replied);
    TEST_ASSERT_TRUE(screens::get_audio_reply(1).replied);
}

// --- init() ---

void test_an_audio_reply_for_a_screen_that_isnt_there_is_never_replied() {
    init_both();
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::send_to_all(CommandKind::AUD, "AUD,startup.wav,0"));
    run_screens_ms(20);
    TEST_ASSERT_TRUE(screens::get_audio_reply(0).replied);
    for (int index : {-1, screens::SCREEN_COUNT, INT_MAX}) {
        TEST_ASSERT_FALSE(screens::get_audio_reply(index).replied);
    }
    TEST_ASSERT_EQUAL(3, count_logs("ERROR", "No screen at index"));
}

void test_a_command_for_no_screen_or_with_no_body_isnt_queued_and_is_an_error() {
    init_both();
    for (uint8_t address : {uint8_t(0), uint8_t(screens::SCREEN_COUNT + 1), uint8_t(255)}) {
        TEST_ASSERT_FALSE(screens::_enqueue(address, CommandKind::PING, "PING"));
    }
    TEST_ASSERT_FALSE(screens::_enqueue(1, CommandKind::PING, nullptr));
    TEST_ASSERT_EQUAL(0, screens::_queue_count);
    TEST_ASSERT_EQUAL(4, count_logs("ERROR", "not queued"));
    TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, screens::get_last_error());

    TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, screens::send_to_all(CommandKind::CLR, nullptr));
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "No screen command to send"));
    TEST_ASSERT_EQUAL(0, screens::_queue_count);
}

void test_init_starts_usart2_with_hardware_de() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_screens());

    TEST_ASSERT_TRUE(fake::screen_bus.begun);
    TEST_ASSERT_EQUAL_UINT32(115200, fake::screen_bus.baud);
    // PD4 handed to USART2 as its DE pin
    TEST_ASSERT_EQUAL(STM_PIN_DATA(STM_MODE_AF_PP, GPIO_NOPULL, GPIO_AF7_USART2),
                      fake::pin_functions[digitalPinToPinName(SCREEN_DE_PIN)]);
    // DE on, high while transmitting, with its guard times, and the UART back on
    TEST_ASSERT_TRUE(fake_usart2.CR3 & USART_CR3_DEM);
    TEST_ASSERT_EQUAL_UINT32(screens::DE_GUARD_SIXTEENTHS, (fake_usart2.CR1 >> USART_CR1_DEAT_Pos) & 0x1F);
    TEST_ASSERT_EQUAL_UINT32(screens::DE_GUARD_SIXTEENTHS, (fake_usart2.CR1 >> USART_CR1_DEDT_Pos) & 0x1F);
    TEST_ASSERT_TRUE(fake_usart2.CR1 & USART_CR1_UE);
}

void test_the_checksum_counts_no_more_than_a_frames_72_characters() {
    std::string line;
    for (int i = 0; i < 200; i++) {
        line += static_cast<char>('A' + i % 26);
    }
    uint8_t first_72 = 0;
    for (int i = 0; i < 72; i++) {
        first_72 ^= static_cast<uint8_t>(line[i]);
    }
    TEST_ASSERT_EQUAL_HEX8(first_72, screens::_checksum(line.data(), line.data() + line.size()));
    TEST_ASSERT_EQUAL_HEX8(first_72, screens::_checksum(line.data(), line.data() + 72));
    TEST_ASSERT_NOT_EQUAL(first_72, screens::_checksum(line.data(), line.data() + 71));
}

void test_init_pings_each_screen_once_when_both_answer() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_screens());
    TEST_ASSERT_EQUAL(1, fake::smart_screens[0].received.size());
    TEST_ASSERT_EQUAL(1, fake::smart_screens[1].received.size());
    TEST_ASSERT_EQUAL_STRING("PING", fake::smart_screens[0].received[0].c_str());
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Screens initialized"));
}

void test_init_gives_up_on_a_screen_even_if_the_clock_stops() {
    // millis() stuck: init() still stops after BOOT_POLLS waits of BOOT_POLL_US, at least BOOT_TIMEOUT_MS in all
    fake::smart_screens[0].answering = false;
    const uint32_t start_us = fake::extra_us;
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN1_NO_REPLY, screens::init());
    TEST_ASSERT_EQUAL_UINT32(screens::BOOT_POLLS * screens::BOOT_POLL_US, fake::extra_us - start_us);
    TEST_ASSERT_TRUE(screens::BOOT_POLLS * screens::BOOT_POLL_US >= screens::BOOT_TIMEOUT_MS * 1000);
}

void test_init_waits_for_a_slow_booting_screen_taking_turns_with_pings() {
    // Screen 1 boots 3 s after the MCU
    fake::smart_screens[0].answering = false;
    fake::screen_bus.responder = [](const std::string& line) {
        fake::smart_screens[0].answering = fake::now_ms >= 3000;
        smart_screens_receive(line);
    };

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_screens());
    TEST_ASSERT_TRUE(fake::now_ms >= 3000);
    TEST_ASSERT_TRUE(fake::now_ms < screens::BOOT_TIMEOUT_MS);
    // Screen 2 answered its first ping, and wasn't pinged again
    TEST_ASSERT_EQUAL(1, fake::smart_screens[1].received.size());
    TEST_ASSERT_TRUE(fake::smart_screens[0].received.size() > 1);
    // The pings that went unanswered while it booted aren't errors
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::get_last_error());
}

void test_init_alternates_pings_between_screens_that_havent_answered() {
    fake::smart_screens[0].answering = false;
    fake::smart_screens[1].answering = false;
    fake::screen_bus.responder = [](const std::string& line) {
        smart_screens_receive(line);
        // Each answers from its 4th ping, so neither does in the first round
        for (fake::SmartScreen& screen : fake::smart_screens) {
            screen.answering = screen.received.size() >= 3;
        }
    };

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_screens());
    // Every attempt at a ping to one, then the other's turn, then back to the first
    std::string order;
    for (const std::string& line : fake::screen_bus.lines) {
        order += line[1];
    }
    TEST_ASSERT_EQUAL_STRING("11122212", order.c_str());
}

void test_init_fails_when_a_screen_never_answers() {
    fake::smart_screens[1].answering = false;

    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN2_NO_REPLY, init_screens());
    TEST_ASSERT_TRUE(fake::now_ms >= screens::BOOT_TIMEOUT_MS);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Screen 2 didn't answer within 10000 ms"));
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "Screen 1 didn't answer"));
    TEST_ASSERT_EQUAL(1, fake::smart_screens[0].received.size());  // only screen 2 pinged after the first round
}

void test_init_fails_when_a_screen_answers_its_ping_with_an_error() {
    // A screen that answers counts as booted, but an ERR reply is still an error: init() returns it, not "initialized"
    for (int index = 0; index < screens::SCREEN_COUNT; index++) {
        setUp();
        fake::smart_screens[index].status = [](const std::string&) { return std::string("ERR,BADCMD"); };
        TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_BAD_COMMAND, init_screens());
        TEST_ASSERT_EQUAL(0, count_logs("INFO", "Screens initialized"));
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::get_last_error());  // returned, not left latched
    }
}

void test_an_error_reply_during_boot_isnt_hidden_by_earlier_ping_timeouts() {
    // Screen 1's first pings go unanswered while it boots (dropped: a timeout), then it answers ERR
    fake::smart_screens[0].answering = false;
    fake::smart_screens[0].status = [](const std::string&) { return std::string("ERR,BADCMD"); };
    fake::screen_bus.responder = [](const std::string& line) {
        fake::smart_screens[0].answering = fake::now_ms >= 3000;
        smart_screens_receive(line);
    };
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_BAD_COMMAND, init_screens());
    TEST_ASSERT_TRUE(fake::now_ms >= 3000);
    TEST_ASSERT_TRUE(fake::smart_screens[0].received.size() > 1);
}

// --- One screen alone (use_only(), for run_bench.py --screen) ---

void test_both_screens_are_in_use_by_default() {
    TEST_ASSERT_TRUE(screens::in_use(0));
    TEST_ASSERT_TRUE(screens::in_use(1));
    TEST_ASSERT_FALSE(screens::in_use(-1));
    TEST_ASSERT_FALSE(screens::in_use(screens::SCREEN_COUNT));
}

void test_use_only_picks_one_screen_or_both() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(2));
    TEST_ASSERT_FALSE(screens::in_use(0));
    TEST_ASSERT_TRUE(screens::in_use(1));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(1));
    TEST_ASSERT_TRUE(screens::in_use(0));
    TEST_ASSERT_FALSE(screens::in_use(1));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(0));
    TEST_ASSERT_TRUE(screens::in_use(0));
    TEST_ASSERT_TRUE(screens::in_use(1));
}

void test_count_in_use_follows_use_only() {
    TEST_ASSERT_EQUAL(screens::SCREEN_COUNT, screens::count_in_use());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(1));
    TEST_ASSERT_EQUAL(1, screens::count_in_use());
    TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, screens::use_only(3));
    TEST_ASSERT_EQUAL(1, screens::count_in_use());  // a refused address keeps the choice
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(2));
    TEST_ASSERT_EQUAL(1, screens::count_in_use());
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(0));
    TEST_ASSERT_EQUAL(screens::SCREEN_COUNT, screens::count_in_use());
    screens::_in_use[0] = false;  // as if memory were corrupted: use_only() never leaves none
    screens::_in_use[1] = false;
    TEST_ASSERT_EQUAL(0, screens::count_in_use());
}

void test_use_only_refuses_any_other_address_and_keeps_its_choice() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(2));
    for (int address : {3, -1, 255, INT_MIN, INT_MAX}) {
        TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, screens::use_only(address));
        TEST_ASSERT_FALSE(screens::in_use(0));
        TEST_ASSERT_TRUE(screens::in_use(1));
    }
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "No screen 3: use_only() takes 1, 2, or 0 for both"));
}

// Invariant: use_only() never leaves no screen in use, but if memory ever did, nothing is pinged or sent
void test_init_and_send_to_all_refuse_when_no_screen_is_in_use() {
    screens::_in_use[0] = false;
    screens::_in_use[1] = false;
    TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, init_screens());
    TEST_ASSERT_EQUAL(0, fake::screen_bus.lines.size());
    TEST_ASSERT_ERROR(ErrorCode::INTERNAL_ERROR, screens::send_to_all(CommandKind::CLR, "CLR"));
    TEST_ASSERT_EQUAL(0, screens::_queue_count);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "No screen in use, \"CLR\" not sent"));
}

void test_init_with_one_screen_pings_only_it() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(2));
    fake::smart_screens[0].answering = false;  // not on the bus

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_screens());
    TEST_ASSERT_EQUAL(0, fake::smart_screens[0].received.size());
    TEST_ASSERT_EQUAL(1, fake::smart_screens[1].received.size());
    TEST_ASSERT_EQUAL_STRING("PING", fake::smart_screens[1].received[0].c_str());
    TEST_ASSERT_TRUE(fake::now_ms < screens::BOOT_TIMEOUT_MS);  // didn't wait for screen 1
    TEST_ASSERT_EQUAL(1, count_logs("WARNING", "Screen 1 not in use"));
    TEST_ASSERT_EQUAL(0, count_logs("WARNING", "Screen 2 not in use"));
    TEST_ASSERT_EQUAL(1, count_logs("INFO", "Screens initialized"));
}

void test_init_with_one_screen_waits_for_it_while_it_boots() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(1));
    fake::smart_screens[0].answering = false;
    fake::screen_bus.responder = [](const std::string& line) {
        fake::smart_screens[0].answering = fake::now_ms >= 3000;
        smart_screens_receive(line);
    };

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_screens());
    TEST_ASSERT_TRUE(fake::now_ms >= 3000);
    TEST_ASSERT_TRUE(fake::smart_screens[0].received.size() > 1);
    TEST_ASSERT_EQUAL(0, fake::smart_screens[1].received.size());
    for (const std::string& line : fake::screen_bus.lines) {
        TEST_ASSERT_EQUAL_CHAR('1', line[1]);  // every ping to screen 1
    }
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::get_last_error());
}

void test_init_with_one_screen_fails_when_it_never_answers() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(1));
    fake::smart_screens[0].answering = false;

    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN1_NO_REPLY, init_screens());
    TEST_ASSERT_TRUE(fake::now_ms >= screens::BOOT_TIMEOUT_MS);
    TEST_ASSERT_EQUAL(1, count_logs("ERROR", "Screen 1 didn't answer within 10000 ms"));
    TEST_ASSERT_EQUAL(0, count_logs("ERROR", "Screen 2 didn't answer"));
    TEST_ASSERT_EQUAL(0, fake::smart_screens[1].received.size());
}

void test_send_to_all_with_one_screen_reaches_only_it() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(1));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_screens());
    fake::smart_screens[0].received.clear();

    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::send_to_all(CommandKind::CLR, "CLR"));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::send_to_all(CommandKind::AUD, "AUD,alignment.wav,1000"));
    run_screens_ms(10);
    TEST_ASSERT_EQUAL(2, fake::smart_screens[0].received.size());
    TEST_ASSERT_EQUAL_STRING("CLR", fake::smart_screens[0].received[0].c_str());
    TEST_ASSERT_EQUAL(0, fake::smart_screens[1].received.size());
    TEST_ASSERT_EQUAL(0, lines_to(2).size());
    TEST_ASSERT_TRUE(screens::get_audio_reply(0).replied);
    TEST_ASSERT_FALSE(screens::get_audio_reply(1).replied);
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::get_last_error());
}

void test_a_full_queue_holds_one_copy_per_command_with_one_screen() {
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::use_only(2));
    TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, init_screens());
    fake::smart_screens[1].answering = false;
    for (size_t i = 0; i < screens::QUEUE_LENGTH; i++) {
        TEST_ASSERT_ERROR(ErrorCode::NORMAL_OPERATION, screens::send_to_all(CommandKind::TMR, "TMR,1"));
    }
    TEST_ASSERT_ERROR(ErrorCode::ERROR_SCREEN_QUEUE_FULL, screens::send_to_all(CommandKind::CLR, "CLR"));
    TEST_ASSERT_EQUAL(screens::QUEUE_LENGTH, screens::_queue_count);
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_checksums_match_the_protocol_examples);
    RUN_TEST(test_the_checksum_counts_no_more_than_a_frames_72_characters);
    RUN_TEST(test_commands_and_replies_are_framed_like_the_protocol_example);
    RUN_TEST(test_send_to_all_reaches_both_screens_in_order);
    RUN_TEST(test_one_command_at_a_time_each_waiting_for_its_reply);
    RUN_TEST(test_each_new_command_gets_the_next_sequence_number_and_a_retry_keeps_it);
    RUN_TEST(test_sequence_number_wraps_after_255);
    RUN_TEST(test_an_unanswered_command_is_retried_then_fails);
    RUN_TEST(test_a_reply_to_a_retry_succeeds);
    RUN_TEST(test_replies_that_arent_for_the_command_in_flight_are_ignored);
    RUN_TEST(test_a_reply_with_nothing_in_flight_is_ignored);
    RUN_TEST(test_carriage_returns_are_ignored_and_a_reply_can_arrive_in_pieces);
    RUN_TEST(test_an_overlong_line_is_dropped_whole);
    RUN_TEST(test_update_reads_no_more_than_the_uarts_256_character_buffer_a_call);
    RUN_TEST(test_err_replies_map_to_error_codes);
    RUN_TEST(test_the_first_error_is_kept_until_read_then_cleared);
    RUN_TEST(test_a_missing_image_isnt_hidden_by_an_earlier_screen_failure);
    RUN_TEST(test_a_full_queue_refuses_the_command_whole);
    RUN_TEST(test_the_queue_keeps_working_as_it_wraps);
    RUN_TEST(test_a_long_body_is_cut_to_fit);
    RUN_TEST(test_aud_replies_carry_the_prompt_length_and_when_it_started);
    RUN_TEST(test_an_aud_that_fails_never_counts_as_replied);
    RUN_TEST(test_an_audio_reply_for_a_screen_that_isnt_there_is_never_replied);
    RUN_TEST(test_a_command_for_no_screen_or_with_no_body_isnt_queued_and_is_an_error);
    RUN_TEST(test_init_starts_usart2_with_hardware_de);
    RUN_TEST(test_init_pings_each_screen_once_when_both_answer);
    RUN_TEST(test_init_gives_up_on_a_screen_even_if_the_clock_stops);
    RUN_TEST(test_init_waits_for_a_slow_booting_screen_taking_turns_with_pings);
    RUN_TEST(test_init_alternates_pings_between_screens_that_havent_answered);
    RUN_TEST(test_init_fails_when_a_screen_never_answers);
    RUN_TEST(test_init_fails_when_a_screen_answers_its_ping_with_an_error);
    RUN_TEST(test_an_error_reply_during_boot_isnt_hidden_by_earlier_ping_timeouts);
    RUN_TEST(test_both_screens_are_in_use_by_default);
    RUN_TEST(test_use_only_picks_one_screen_or_both);
    RUN_TEST(test_count_in_use_follows_use_only);
    RUN_TEST(test_use_only_refuses_any_other_address_and_keeps_its_choice);
    RUN_TEST(test_init_and_send_to_all_refuse_when_no_screen_is_in_use);
    RUN_TEST(test_init_with_one_screen_pings_only_it);
    RUN_TEST(test_init_with_one_screen_waits_for_it_while_it_boots);
    RUN_TEST(test_init_with_one_screen_fails_when_it_never_answers);
    RUN_TEST(test_send_to_all_with_one_screen_reaches_only_it);
    RUN_TEST(test_a_full_queue_holds_one_copy_per_command_with_one_screen);
    return UNITY_END();
}
