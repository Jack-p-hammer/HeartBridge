// test_01_display
// Tier 0 (the module on the fake hardware): display.cpp, the LCD's images and the text over them, on the fake
// LCD, cache and JPEG decoder, with its images on the fake SD card. The fake decoder fills each image with a known
// pattern, so every pixel on the screen can be checked. Covers the IMG, CLR, TMR, VLT and CODE commands' drawing, and that
// every image of both sides (src/images/ for the screen facing the buttons, src/images/noButtonSide/ for the other) is
// one the screen draws unscaled
#include <unity.h>  // first, so PlatformIO finds Unity for this test

#include <algorithm>
#include "with_display.h"
#include "with_fake_board.h"

using display::Anchor;

namespace {

constexpr int WIDTH = fake::LCD_WIDTH;
constexpr int HEIGHT = fake::LCD_HEIGHT;

void init_display() {
    TEST_ASSERT_STATUS(Status::OK, display::init());
}

std::vector<uint8_t> show(const std::string& file, uint16_t width = WIDTH, uint16_t height = HEIGHT) {
    const std::vector<uint8_t> bytes = sd_write_jpeg(file, width, height);
    TEST_ASSERT_STATUS(Status::OK, display::show_image(file.c_str()));
    return bytes;
}

// What the screen shows after drawing text in a slot with nothing else changed, from the screen as it is now. The
// screen is put back afterwards
std::vector<uint16_t> with_text(display::TextSlot& slot, const char* text, Anchor anchor, uint16_t color) {
    const std::vector<uint16_t> frame = fake::lcd.frame;
    const std::vector<uint16_t> shown_before = fake::lcd.shown;
    const display::TextSlot saved = slot;
    TEST_ASSERT_STATUS(Status::OK, display::_draw_text(slot, text, anchor, color));
    const std::vector<uint16_t> result = fake::lcd.shown;
    fake::lcd.frame = frame;
    fake::lcd.shown = shown_before;
    slot = saved;
    return result;
}

bool inside(const display::Rect& rect, int x, int y) {
    return x >= rect.x && x < rect.x + rect.width && y >= rect.y && y < rect.y + rect.height;
}

}  // namespace

void setUp() {
    reset_display();
    reset_fakes();
}

void tearDown() {
    reset_display();
}

// --- init ---

void test_every_command_fails_with_draw_before_init() {
    sd_write_jpeg("a.jpg", WIDTH, HEIGHT);
    const float volts = 24.0f;
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("a.jpg"));
    TEST_ASSERT_STATUS(Status::DRAW, display::clear());
    TEST_ASSERT_STATUS(Status::DRAW, display::draw_timer(5));
    TEST_ASSERT_STATUS(Status::DRAW, display::draw_voltage(&volts));
    TEST_ASSERT_STATUS(Status::DRAW, display::draw_voltage(nullptr));
    TEST_ASSERT_STATUS(Status::DRAW, display::draw_error_code("MOTOR_NO_REPLY", "ZEROING"));
    TEST_ASSERT_EQUAL(0, fake::cache.syncs.size());
}

void test_init_starts_the_lcd_and_decoder_then_shows_black_with_the_backlight_on() {
    std::fill(fake::lcd.frame.begin(), fake::lcd.frame.end(), 0xFFFF);  // whatever the panel held at power-up
    std::fill(fake::lcd.shown.begin(), fake::lcd.shown.end(), 0xFFFF);
    init_display();
    TEST_ASSERT_TRUE(screen_is(0x0000));
    TEST_ASSERT_TRUE(everything_flushed());
    // The backlight comes on only once the screen is black
    TEST_ASSERT_EQUAL(2, fake::board.calls.size());
    TEST_ASSERT_EQUAL_STRING("init_lcd", fake::board.calls[0].c_str());
    TEST_ASSERT_EQUAL_STRING("set_backlight(100)", fake::board.calls[1].c_str());
    TEST_ASSERT_EQUAL(100, fake::board.backlight_percent);
    TEST_ASSERT_TRUE(fake::jpeg.engine_made);
    TEST_ASSERT_EQUAL(200, fake::jpeg.engine_cfg.timeout_ms);
    TEST_ASSERT_EQUAL(1, count_logs('I', "LCD 1024x600 ready"));
}

void test_init_fails_with_draw_when_the_lcd_doesnt_start() {
    fake::board.lcd_error = ESP_FAIL;
    TEST_ASSERT_STATUS(Status::DRAW, display::init());
    TEST_ASSERT_EQUAL(1, count_logs('E', "LCD failed to start: ESP_FAIL"));
    TEST_ASSERT_EQUAL(0, fake::board.backlight_percent);
    sd_write_jpeg("a.jpg", WIDTH, HEIGHT);
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("a.jpg"));
    TEST_ASSERT_STATUS(Status::DRAW, display::clear());
}

void test_init_fails_with_draw_without_the_frame_buffer() {
    fake::lcd.frame_buffer_error = ESP_ERR_INVALID_STATE;
    TEST_ASSERT_STATUS(Status::DRAW, display::init());
    TEST_ASSERT_EQUAL(1, count_logs('E', "LCD failed to start: ESP_ERR_INVALID_STATE"));
    TEST_ASSERT_STATUS(Status::DRAW, display::draw_timer(1));
}

void test_init_fails_with_draw_when_the_jpeg_decoder_doesnt_start() {
    fake::jpeg.new_engine_error = ESP_ERR_NOT_SUPPORTED;
    TEST_ASSERT_STATUS(Status::DRAW, display::init());
    TEST_ASSERT_EQUAL(1, count_logs('E', "JPEG decoder failed to start: ESP_ERR_NOT_SUPPORTED"));
    TEST_ASSERT_EQUAL(0, fake::board.backlight_percent);

    // Any of its buffers missing: the file's (the first), the background, or the spare an image decodes into
    for (int call = 0; call < 3; call++) {
        setUp();
        fake::jpeg.fail_alloc_call = call;
        TEST_ASSERT_STATUS(Status::DRAW, display::init());
        TEST_ASSERT_EQUAL(1, count_logs('E', "JPEG decoder failed to start: ESP_ERR_NO_MEM"));
        TEST_ASSERT_STATUS(Status::DRAW, display::clear());
    }
}

void test_init_carries_on_when_the_backlight_fails() {
    fake::board.backlight_error = ESP_FAIL;
    init_display();
    TEST_ASSERT_EQUAL(1, count_logs('E', "Backlight failed: ESP_FAIL"));
    TEST_ASSERT_STATUS(Status::OK, display::clear());
}

void test_buffers_hold_a_decoded_screen_and_a_1_mb_file() {
    init_display();
    // The decoder writes whole 16-pixel blocks: 600 rows come out as 608
    TEST_ASSERT_TRUE(display::_background_bytes >= static_cast<size_t>(WIDTH) * 608 * sizeof(uint16_t));
    TEST_ASSERT_TRUE(display::_jpeg_file_capacity >= 1024 * 1024);
}

// --- IMG ---

void test_show_image_draws_a_screen_sized_image_pixel_for_pixel() {
    init_display();
    const std::vector<uint8_t> image = show("StartUp.jpg");
    TEST_ASSERT_TRUE(screen_shows_image(image));
    TEST_ASSERT_TRUE(everything_flushed());
    TEST_ASSERT_EQUAL_STRING("/sdcard/images/StartUp.jpg", fake::sd.opened.back().c_str());
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
    // RGB565 in the panel's byte order
    TEST_ASSERT_EQUAL(JPEG_DECODE_OUT_FORMAT_RGB565, fake::jpeg.last_cfg.output_format);
    TEST_ASSERT_EQUAL(JPEG_DEC_RGB_ELEMENT_ORDER_BGR, fake::jpeg.last_cfg.rgb_order);
    TEST_ASSERT_EQUAL(0, count_logs('W', "scaling"));
}

// The screen is mounted upside down and the panel ignores the EK79007's scan direction bits, so display.cpp turns the
// picture: the image's top-left pixel is the frame buffer's last, and the timer in the bottom-right corner is drawn at
// its start
void test_the_picture_is_turned_180_degrees_in_the_frame_buffer() {
    init_display();
    const std::vector<uint8_t> image = show("a.jpg");
    TEST_ASSERT_EQUAL_HEX16(image_pixel(image, 0, 0), fake::lcd.frame.back());
    TEST_ASSERT_EQUAL_HEX16(image_pixel(image, WIDTH - 1, HEIGHT - 1), fake::lcd.frame.front());
    TEST_ASSERT_EQUAL_HEX16(image_pixel(image, WIDTH - 1, 0), fake::lcd.frame[(HEIGHT - 1) * WIDTH]);
    // The timer changes only the frame buffer's top-left quarter
    TEST_ASSERT_STATUS(Status::OK, display::draw_timer(5));
    int changed_top_left = 0;
    int changed_elsewhere = 0;
    for (int frame_y = 0; frame_y < HEIGHT; frame_y++) {
        for (int frame_x = 0; frame_x < WIDTH; frame_x++) {
            const bool changed = fake::lcd.frame[frame_y * WIDTH + frame_x] !=
                                 image_pixel(image, WIDTH - 1 - frame_x, HEIGHT - 1 - frame_y);
            const bool top_left = frame_y < HEIGHT / 2 && frame_x < WIDTH / 2;
            changed_top_left += changed && top_left ? 1 : 0;
            changed_elsewhere += changed && !top_left ? 1 : 0;
        }
    }
    TEST_ASSERT_TRUE(changed_top_left > 0);
    TEST_ASSERT_EQUAL(0, changed_elsewhere);
}

void test_show_image_replaces_the_last_image() {
    init_display();
    show("a.jpg");
    const std::vector<uint8_t> second = show("b.jpg");
    TEST_ASSERT_TRUE(screen_shows_image(second));
}

void test_a_missing_image_is_nofile_and_leaves_the_screen_as_it_was() {
    init_display();
    const std::vector<uint8_t> image = show("a.jpg");
    TEST_ASSERT_STATUS(Status::NOFILE, display::show_image("missing.jpg"));
    TEST_ASSERT_TRUE(screen_shows_image(image));
}

void test_a_file_name_too_long_for_the_path_is_nofile_and_leaves_the_screen_as_it_was() {
    init_display();
    const std::vector<uint8_t> image = show("a.jpg");
    const std::string name(100, 'a');
    TEST_ASSERT_STATUS(Status::NOFILE, display::show_image(name.c_str()));
    TEST_ASSERT_EQUAL(1, count_logs('E', "File name too long"));
    TEST_ASSERT_TRUE(screen_shows_image(image));
}

void test_without_an_sd_card_every_image_is_nofile() {
    init_display();
    sd_write_jpeg("a.jpg", WIDTH, HEIGHT);
    fake::sd.mounted = false;
    TEST_ASSERT_STATUS(Status::NOFILE, display::show_image("a.jpg"));
    TEST_ASSERT_TRUE(screen_is(0x0000));
}

void test_an_empty_or_unreadable_file_is_draw() {
    init_display();
    sd_write("images/empty.jpg", {});
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("empty.jpg"));
    sd_write_jpeg("a.jpg", WIDTH, HEIGHT);
    fake::sd.reads_fail = true;
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("a.jpg"));
    TEST_ASSERT_EQUAL(1, count_logs('E', "/sdcard/images/a.jpg: read failed"));
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
    TEST_ASSERT_TRUE(screen_is(0x0000));
}

void test_a_file_up_to_1_mb_is_read_and_a_bigger_one_is_draw() {
    init_display();
    std::vector<uint8_t> image = jpeg_bytes(WIDTH, HEIGHT, "big");
    image.resize(display::_jpeg_file_capacity, 0);  // trailing bytes after the image
    sd_write("images/big.jpg", image);
    TEST_ASSERT_STATUS(Status::OK, display::show_image("big.jpg"));
    TEST_ASSERT_TRUE(screen_shows_image(image));

    image.push_back(0);
    sd_write("images/big.jpg", image);
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("big.jpg"));
    TEST_ASSERT_EQUAL(1, count_logs('E', "or it's over"));
    TEST_ASSERT_EQUAL(0, fake::sd.open_files);
}

void test_a_file_that_isnt_a_baseline_jpeg_is_draw_and_leaves_the_screen() {
    init_display();
    const std::vector<uint8_t> image = show("a.jpg");
    sd_write("images/text.jpg", {'n', 'o', 't', ' ', 'a', ' ', 'j', 'p', 'e', 'g'});
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("text.jpg"));
    // The hardware decoder only takes baseline JPEGs: a progressive one has no SOF0 for it
    sd_write_jpeg("progressive.jpg", WIDTH, HEIGHT, "", true);
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("progressive.jpg"));
    TEST_ASSERT_EQUAL(2, count_logs('E', "it must be baseline, not progressive"));
    TEST_ASSERT_TRUE(screen_shows_image(image));
}

void test_a_failed_decode_is_draw_and_keeps_the_last_image_on_screen_and_behind_text() {
    init_display();
    const std::vector<uint8_t> image = show("a.jpg");
    sd_write_jpeg("b.jpg", WIDTH, HEIGHT);
    fake::jpeg.process_fails = true;  // leaves garbage in half the image buffer
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("b.jpg"));
    TEST_ASSERT_EQUAL(1, count_logs('E', "Decoding failed"));
    TEST_ASSERT_TRUE(screen_shows_image(image));
    // The image buffer, which text is erased back to, is the last image again, not the garbage
    for (int y = 0; y < HEIGHT; y++) {
        for (int x = 0; x < WIDTH; x++) {
            TEST_ASSERT_EQUAL_HEX16(image_pixel(image, x, y), display::_background[y * WIDTH + x]);
        }
    }
}

void test_a_failed_decode_leaves_no_trace_of_the_text_once_its_redrawn() {
    // The text on the screen when a decode fails mustn't become part of the image: a redraw of the timer would leave
    // the old one showing around the new
    init_display();
    const std::vector<uint8_t> image = show("a.jpg");
    TEST_ASSERT_STATUS(Status::OK, display::draw_timer(3725));  // 1:02:05, wider than what follows
    const display::Rect old_rect = display::_timer.rect;
    sd_write_jpeg("b.jpg", WIDTH, HEIGHT);
    fake::jpeg.process_fails = true;
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("b.jpg"));
    TEST_ASSERT_TRUE(display::_timer.shown);  // still on the screen, over the last image
    TEST_ASSERT_STATUS(Status::OK, display::draw_timer(5));
    const display::Rect new_rect = display::_timer.rect;
    TEST_ASSERT_TRUE(new_rect.width < old_rect.width);
    for (int y = old_rect.y; y < old_rect.y + old_rect.height; y++) {
        for (int x = old_rect.x; x < old_rect.x + old_rect.width; x++) {
            if (!inside(new_rect, x, y)) {
                TEST_ASSERT_EQUAL_HEX16(image_pixel(image, x, y), shown(x, y));
            }
        }
    }
    // And the image behind the text is still whole
    for (int y = 0; y < HEIGHT; y++) {
        for (int x = 0; x < WIDTH; x++) {
            TEST_ASSERT_EQUAL_HEX16(image_pixel(image, x, y), display::_background[y * WIDTH + x]);
        }
    }
}

void test_other_sizes_are_scaled_to_the_screen_by_nearest_pixel() {
    const struct {
        uint16_t width;
        uint16_t height;
    } sizes[] = {{512, 300}, {2048, 1200}, {1000, 500}, {1024, 768}, {37, 23}};
    for (const auto& size : sizes) {
        setUp();
        init_display();
        const std::vector<uint8_t> image = show("odd.jpg", size.width, size.height);
        TEST_ASSERT_TRUE(screen_shows_image(image, size.width, size.height));
        TEST_ASSERT_TRUE(everything_flushed());
        // The decoder's padding to whole blocks never reaches the screen
        TEST_ASSERT_FALSE(std::count(fake::lcd.shown.begin(), fake::lcd.shown.end(), fake::JPEG_PADDING) > 0);
        char log[48];
        snprintf(log, sizeof(log), "Image is %ux%u, scaling it to 1024x600", size.width, size.height);
        TEST_ASSERT_EQUAL(1, count_logs('W', log));
    }
}

// Greyscale JPEGs (two of the no-button side's images are) decode to greyscale, each level drawn as its RGB565 grey,
// full size or scaled. The fake decoder, like the real one, refuses any other output format for them
void test_a_greyscale_image_draws_as_its_greys() {
    const struct {
        uint16_t width;
        uint16_t height;
    } sizes[] = {{WIDTH, HEIGHT}, {512, 300}, {37, 23}};
    for (const auto& size : sizes) {
        setUp();
        init_display();
        const std::vector<uint8_t> bytes = sd_write_jpeg("grey.jpg", size.width, size.height, "", false, true);
        TEST_ASSERT_STATUS(Status::OK, display::show_image("grey.jpg"));
        TEST_ASSERT_EQUAL(JPEG_DECODE_OUT_FORMAT_GRAY, fake::jpeg.last_cfg.output_format);
        const uint32_t seed = fake::jpeg_seed(bytes.data(), bytes.size());
        int wrong = 0;
        for (int y = 0; y < HEIGHT; y++) {
            for (int x = 0; x < WIDTH; x++) {
                const uint16_t level = fake::jpeg_grey(seed, static_cast<uint32_t>(x) * size.width / WIDTH,
                                                       static_cast<uint32_t>(y) * size.height / HEIGHT);
                const uint16_t grey = static_cast<uint16_t>((level >> 3) << 11 | (level >> 2) << 5 | (level >> 3));
                wrong += shown(x, y) == grey ? 0 : 1;
            }
        }
        TEST_ASSERT_EQUAL(0, wrong);
        TEST_ASSERT_TRUE(everything_flushed());
    }
}

void test_scaling_without_the_memory_for_it_is_draw_and_leaves_the_screen() {
    init_display();
    const std::vector<uint8_t> image = show("a.jpg");
    sd_write_jpeg("small.jpg", 512, 300);
    fake::jpeg.fail_alloc_call = fake::jpeg.alloc_calls;  // the next one: the scaled image's buffer
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("small.jpg"));
    TEST_ASSERT_EQUAL(1, count_logs('E', "No memory to decode a 512x300 image"));
    TEST_ASSERT_TRUE(screen_shows_image(image));
}

void test_an_image_too_big_for_32_bits_to_hold_is_draw_without_asking_for_memory() {
    // A JPEG is at most 65535 x 65535 (16-bit sizes): 8 GB decoded, which wraps the P4's 32-bit size_t
    init_display();
    const std::vector<uint8_t> image = show("a.jpg");
    const int alloc_calls = fake::jpeg.alloc_calls;
    sd_write_jpeg("huge.jpg", 65535, 65535);
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("huge.jpg"));
    TEST_ASSERT_EQUAL(1, count_logs('E', "Image 65535x65535 too big to decode"));
    TEST_ASSERT_EQUAL(alloc_calls, fake::jpeg.alloc_calls);
    TEST_ASSERT_TRUE(screen_shows_image(image));
    // Decoded in 16-pixel blocks: 32768 x 65536 at 2 bytes is 4 GiB, one past UINT32_MAX. One block narrower fits, so
    // its memory is asked for (and refused here, rather than allocated)
    sd_write_jpeg("wide.jpg", 32768, 65535);
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("wide.jpg"));
    TEST_ASSERT_EQUAL(2, count_logs('E', "too big to decode"));
    TEST_ASSERT_EQUAL(alloc_calls, fake::jpeg.alloc_calls);
    sd_write_jpeg("narrower.jpg", 32768 - 16, 65535);
    fake::jpeg.fail_alloc_call = fake::jpeg.alloc_calls;
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("narrower.jpg"));
    TEST_ASSERT_EQUAL(1, count_logs('E', "No memory to decode a 32752x65535 image"));
    TEST_ASSERT_EQUAL(2, count_logs('E', "too big to decode"));
}

void test_a_flush_failure_is_draw() {
    init_display();
    sd_write_jpeg("a.jpg", WIDTH, HEIGHT);
    fake::cache.msync_error = ESP_FAIL;
    const float volts = 1.0f;
    TEST_ASSERT_STATUS(Status::DRAW, display::show_image("a.jpg"));
    TEST_ASSERT_STATUS(Status::DRAW, display::clear());
    TEST_ASSERT_STATUS(Status::DRAW, display::draw_timer(1));
    TEST_ASSERT_STATUS(Status::DRAW, display::draw_voltage(&volts));
}

// --- CLR ---

void test_clear_fills_the_screen_with_black_and_removes_the_text() {
    init_display();
    show("a.jpg");
    const float volts = 24.0f;
    TEST_ASSERT_STATUS(Status::OK, display::draw_timer(65));
    TEST_ASSERT_STATUS(Status::OK, display::draw_voltage(&volts));
    TEST_ASSERT_STATUS(Status::OK, display::draw_error_code("MOTOR_NO_REPLY", "ZEROING"));
    TEST_ASSERT_STATUS(Status::OK, display::clear());
    TEST_ASSERT_TRUE(screen_is(0x0000));
    TEST_ASSERT_TRUE(everything_flushed());
    TEST_ASSERT_FALSE(display::_timer.shown);
    TEST_ASSERT_FALSE(display::_voltage.shown);
    TEST_ASSERT_FALSE(display::_error_code.shown);
    TEST_ASSERT_FALSE(display::_error_state.shown);
}

// --- TMR ---

void test_timer_is_mm_ss_then_h_mm_ss_past_an_hour() {
    const struct {
        uint32_t seconds;
        const char* text;
    } cases[] = {{0, "00:00"},      {5, "00:05"},       {65, "01:05"},       {3599, "59:59"},
                 {3600, "1:00:00"}, {3725, "1:02:05"},  {86399, "23:59:59"}, {360000, "100:00:00"},
                 {UINT32_MAX, "1193046:28:15"}};
    init_display();
    show("a.jpg");
    for (const auto& c : cases) {
        const std::vector<uint16_t> expected = with_text(display::_timer, c.text, Anchor::BOTTOM_RIGHT, 0x0000);
        TEST_ASSERT_STATUS(Status::OK, display::draw_timer(c.seconds));
        TEST_ASSERT_TRUE_MESSAGE(fake::lcd.shown == expected, c.text);
        TEST_ASSERT_EQUAL(display::_text_width(c.text) < WIDTH ? display::_text_width(c.text) : WIDTH,
                          display::_timer.rect.width);
        TEST_ASSERT_STATUS(Status::OK, display::show_image("a.jpg"));  // start each from the bare image
    }
}

void test_timer_is_black_and_inset_a_30th_of_the_height_from_the_bottom_right_corner() {
    init_display();
    const std::vector<uint8_t> image = show("a.jpg");
    TEST_ASSERT_STATUS(Status::OK, display::draw_timer(125));
    const display::Rect rect = display::_timer.rect;
    TEST_ASSERT_EQUAL(HEIGHT / 30, display::TEXT_MARGIN);
    TEST_ASSERT_EQUAL(WIDTH - 20, rect.x + rect.width);
    TEST_ASSERT_EQUAL(HEIGHT - 20, rect.y + rect.height);
    TEST_ASSERT_EQUAL(FONT_LINE_HEIGHT, rect.height);
    int black = 0;
    for (int y = 0; y < HEIGHT; y++) {
        for (int x = 0; x < WIDTH; x++) {
            if (!inside(rect, x, y)) {
                TEST_ASSERT_EQUAL_HEX16(image_pixel(image, x, y), shown(x, y));  // nothing drawn outside it
            } else if (shown(x, y) == 0x0000) {
                black++;  // the glyphs' solid parts
            }
        }
    }
    TEST_ASSERT_TRUE(black > 500);
    TEST_ASSERT_TRUE(everything_flushed());
}

void test_redrawing_the_timer_restores_the_image_under_the_old_text_and_flushes_only_its_rows() {
    init_display();
    show("a.jpg");
    const std::vector<uint16_t> expected = with_text(display::_timer, "00:05", Anchor::BOTTOM_RIGHT, 0x0000);
    TEST_ASSERT_STATUS(Status::OK, display::draw_timer(3725));  // wider: 1:02:05
    const display::Rect wide = display::_timer.rect;
    fake::cache.syncs.clear();
    TEST_ASSERT_STATUS(Status::OK, display::draw_timer(5));
    TEST_ASSERT_TRUE(fake::lcd.shown == expected);
    // One flush of the rows both texts cover: the screen is mounted upside down, so they're the frame buffer's
    // rows from its last row up
    TEST_ASSERT_EQUAL(1, fake::cache.syncs.size());
    TEST_ASSERT_EQUAL_PTR(fake::lcd.frame.data() + (HEIGHT - wide.y - wide.height) * WIDTH, fake::cache.syncs[0].addr);
    TEST_ASSERT_EQUAL(static_cast<size_t>(wide.height) * WIDTH * sizeof(uint16_t), fake::cache.syncs[0].size);
}

void test_an_image_removes_the_timer_and_the_next_timer_doesnt_bring_it_back() {
    init_display();
    show("a.jpg");
    TEST_ASSERT_STATUS(Status::OK, display::draw_timer(3725));
    const std::vector<uint8_t> second = show("b.jpg");
    TEST_ASSERT_TRUE(screen_shows_image(second));
    TEST_ASSERT_FALSE(display::_timer.shown);
    const std::vector<uint16_t> expected = with_text(display::_timer, "00:01", Anchor::BOTTOM_RIGHT, 0x0000);
    TEST_ASSERT_STATUS(Status::OK, display::draw_timer(1));
    TEST_ASSERT_TRUE(fake::lcd.shown == expected);
}

// --- VLT ---

void test_voltage_is_battery_volts_to_a_tenth_in_white_in_the_middle() {
    const struct {
        float volts;
        const char* text;
    } cases[] = {{24.3f, "Battery: 24.3 V"}, {0.0f, "Battery: 0.0 V"}, {9.96f, "Battery: 10.0 V"},
                 {-1.24f, "Battery: -1.2 V"}, {999.9f, "Battery: 999.9 V"}};
    init_display();
    for (const auto& c : cases) {
        TEST_ASSERT_STATUS(Status::OK, display::clear());
        const std::vector<uint16_t> expected = with_text(display::_voltage, c.text, Anchor::CENTER, 0xFFFF);
        TEST_ASSERT_STATUS(Status::OK, display::draw_voltage(&c.volts));
        TEST_ASSERT_TRUE_MESSAGE(fake::lcd.shown == expected, c.text);
    }
    const display::Rect rect = display::_voltage.rect;
    TEST_ASSERT_INT_WITHIN(1, (WIDTH - rect.width) / 2, rect.x);
    TEST_ASSERT_INT_WITHIN(1, (HEIGHT - rect.height) / 2, rect.y);
    TEST_ASSERT_TRUE(std::count(fake::lcd.shown.begin(), fake::lcd.shown.end(), 0xFFFF) > 500);
}

void test_voltage_dash_erases_it_and_erasing_nothing_draws_nothing() {
    init_display();
    TEST_ASSERT_STATUS(Status::OK, display::draw_voltage(nullptr));  // nothing shown yet
    const float volts = 24.3f;
    TEST_ASSERT_STATUS(Status::OK, display::draw_voltage(&volts));
    TEST_ASSERT_FALSE(screen_is(0x0000));
    TEST_ASSERT_STATUS(Status::OK, display::draw_voltage(nullptr));
    TEST_ASSERT_TRUE(screen_is(0x0000));
    TEST_ASSERT_FALSE(display::_voltage.shown);
    fake::cache.syncs.clear();
    TEST_ASSERT_STATUS(Status::OK, display::draw_voltage(nullptr));
    TEST_ASSERT_EQUAL(0, fake::cache.syncs.size());
}

void test_timer_and_voltage_each_keep_to_their_own_place() {
    init_display();
    const float volts = 24.3f;
    TEST_ASSERT_STATUS(Status::OK, display::draw_voltage(&volts));
    const display::Rect voltage = display::_voltage.rect;
    const std::vector<uint16_t> with_voltage = fake::lcd.shown;
    TEST_ASSERT_STATUS(Status::OK, display::draw_timer(1));
    TEST_ASSERT_STATUS(Status::OK, display::draw_timer(2));
    for (int y = voltage.y; y < voltage.y + voltage.height; y++) {
        for (int x = voltage.x; x < voltage.x + voltage.width; x++) {
            TEST_ASSERT_EQUAL_HEX16(with_voltage[screen_index(x, y)], shown(x, y));
        }
    }
}

// --- CODE ---

// The MCU's error names (its error_codes.h, without "ERROR_") and states (its states.h) that can share the screen
const char* const ERROR_CODES[] = {
    "INTERNAL_ERROR",     "CAN_INIT_FAILED",      "MOTOR_NO_REPLY",     "MOTOR_NOT_ENABLED", "LOOP_STALLED",
    "MOTOR_UNDERVOLTAGE", "MOTOR_OVERVOLTAGE",    "MOTOR_OVERTEMP",     "MOTOR_FAULT_OTHER", "MOTOR_BAD_TARGET",
    "SCREEN1_NO_REPLY",   "SCREEN2_NO_REPLY",     "SCREEN_DRAW_FAILED", "SCREEN_AUDIO_FAILED", "SCREEN_BAD_COMMAND",
    "SCREEN_QUEUE_FULL",  "PMM_NO_REPLY",         "BATTERY_NO_REPLY",   "BATTERY_LOW",       "IMU_U5_NO_REPLY",
    "IMU_U6_NO_REPLY",    "IMU_SETUP_FAILED",     "IMU_MOVED",          "IMU_NOT_VERTICAL",  "IMU_DISAGREE",
    "ZEROING_NO_CONTACT", "ZEROING_TIMEOUT",      "ZEROING_FINISHED"};
const char* const ERROR_STATES[] = {"INIT_STARTUP", "WAIT",    "STARTUP",     "UNFOLD_CUT_CLOTHES", "ALIGNMENT",
                                    "KNEELING",     "ZEROING", "COMPRESSION", "PAUSE",              "KNEEL_FAILURE",
                                    "RESET_DEVICE"};

// The blank rows of both sides' abort.jpg, between "DEVICE ERROR" and the drawing, and the title's middle, measured on
// the images (2026-12-15; the fake decoder doesn't decode them). Measure again if they change
constexpr display::Rect ABORT_IMAGE_BLANK = {0, 96, WIDTH, 178 - 96};
constexpr int ABORT_IMAGE_TITLE_CENTER_X = 540;

// Draw name and state over abort.jpg (image), and check that they're black, centered, one above the other, and change
// nothing outside the blank rows
void check_error_code(const std::vector<uint8_t>& image, const char* name, const char* state) {
    const std::string both = std::string(name) + " " + state;
    TEST_ASSERT_STATUS(Status::OK, display::show_image("abort.jpg"));
    TEST_ASSERT_STATUS(Status::OK, display::draw_error_code(name, state));
    TEST_ASSERT_TRUE(everything_flushed());
    const display::Rect rects[] = {display::_error_code.rect, display::_error_state.rect};
    TEST_ASSERT_TRUE_MESSAGE(rects[0].y + rects[0].height <= rects[1].y, both.c_str());
    int black[2] = {0, 0};
    for (int y = 0; y < HEIGHT; y++) {
        for (int x = 0; x < WIDTH; x++) {
            const bool changed = shown(x, y) != image_pixel(image, x, y);
            if (changed && !(inside(ABORT_IMAGE_BLANK, x, y) && (inside(rects[0], x, y) || inside(rects[1], x, y)))) {
                TEST_FAIL_MESSAGE((both + " drew outside its place").c_str());
            }
            for (int line = 0; line < 2; line++) {
                black[line] += changed && inside(rects[line], x, y) && shown(x, y) == 0x0000 ? 1 : 0;
            }
        }
    }
    for (int line = 0; line < 2; line++) {
        TEST_ASSERT_INT_WITHIN_MESSAGE(1, ABORT_IMAGE_TITLE_CENTER_X, rects[line].x + rects[line].width / 2,
                                       both.c_str());
        TEST_ASSERT_TRUE_MESSAGE(black[line] > 100, both.c_str());
    }
}

void test_error_code_and_state_are_black_and_stay_in_the_abort_images_blank_area() {
    init_display();
    const std::vector<uint8_t> image = show("abort.jpg");
    for (const char* name : ERROR_CODES) {
        check_error_code(image, name, "COMPRESSION");
    }
    for (const char* state : ERROR_STATES) {
        check_error_code(image, "MOTOR_NO_REPLY", state);
    }
}

void test_redrawing_the_error_code_restores_the_image_under_the_old_one_and_an_image_removes_it() {
    init_display();
    const std::vector<uint8_t> image = show("abort.jpg");
    TEST_ASSERT_STATUS(Status::OK, display::draw_error_code("IMU_MOVED", "WAIT"));
    const std::vector<uint16_t> expected = fake::lcd.shown;
    TEST_ASSERT_STATUS(Status::OK, display::show_image("abort.jpg"));
    TEST_ASSERT_TRUE(screen_shows_image(image));
    TEST_ASSERT_FALSE(display::_error_code.shown);
    TEST_ASSERT_FALSE(display::_error_state.shown);
    TEST_ASSERT_STATUS(Status::OK, display::draw_error_code("SCREEN_AUDIO_FAILED", "UNFOLD_CUT_CLOTHES"));  // wider
    TEST_ASSERT_STATUS(Status::OK, display::draw_error_code("IMU_MOVED", "WAIT"));
    TEST_ASSERT_TRUE(fake::lcd.shown == expected);
}

void test_error_code_without_a_name_or_state_is_refused() {
    init_display();
    TEST_ASSERT_STATUS(Status::DRAW, display::draw_error_code(nullptr, "ZEROING"));
    TEST_ASSERT_STATUS(Status::DRAW, display::draw_error_code("MOTOR_NO_REPLY", nullptr));
    TEST_ASSERT_TRUE(screen_is(0x0000));
}

void test_text_longer_than_the_voltage_lines_31_characters_isnt_drawn() {
    // MAX_TEXT_CHARS: 31 characters and the '\0'
    init_display();
    TEST_ASSERT_STATUS(Status::OK, display::draw_error_code(std::string(31, 'A').c_str(), "ZEROING"));
    TEST_ASSERT_TRUE(display::_error_code.shown);
    TEST_ASSERT_EQUAL(0, count_logs('E', "Text longer"));

    setUp();
    init_display();
    TEST_ASSERT_STATUS(Status::DRAW, display::draw_error_code(std::string(32, 'A').c_str(), "ZEROING"));
    TEST_ASSERT_FALSE(display::_error_code.shown);
    TEST_ASSERT_EQUAL(1, count_logs('E', "Text longer than 31 characters not drawn"));
    TEST_ASSERT_TRUE(screen_is(0x0000));
}

// --- Text drawing ---

void test_shrunk_text_is_each_block_of_the_full_size_texts_pixels_averaged() {
    init_display();
    // White on black, one character at a time, so the pen positions line up at every size. J starts left of its pen
    for (int shrink : {1, 2, 3, 4}) {
        for (char c : std::string("MJ_g0")) {
            const char text[] = {c, '\0'};
            const FontGlyph& glyph = display::_glyph(c);
            std::vector<int> sums(static_cast<size_t>(WIDTH) * HEIGHT, 0);
            const int pen_x = 400;
            const int top = 200;
            for (int row = 0; row < glyph.height; row++) {
                for (int column = 0; column < glyph.width; column++) {
                    // Offset by a multiple of every shrink, so the division rounds down left of the pen too
                    const int x = pen_x + (glyph.x_offset + column + 120) / shrink - 120 / shrink;
                    const int y = top + (glyph.y_offset + row) / shrink;
                    sums[static_cast<size_t>(y) * WIDTH + x] += FONT_BITMAP[glyph.offset + row * glyph.width + column];
                }
            }
            TEST_ASSERT_STATUS(Status::OK, display::clear());
            display::_draw_glyph(glyph, pen_x, top, 0xFFFF, shrink);
            for (int y = 0; y < HEIGHT; y++) {
                for (int x = 0; x < WIDTH; x++) {
                    const uint8_t mean = static_cast<uint8_t>(sums[static_cast<size_t>(y) * WIDTH + x] / (shrink * shrink));
                    TEST_ASSERT_EQUAL_HEX16_MESSAGE(display::_blend(0x0000, 0xFFFF, mean),
                                                    fake::lcd.frame[screen_index(x, y)], text);
                }
            }
        }
    }
}

void test_shrunk_text_is_its_share_of_the_full_size_rounded_up() {
    const char* const text = "MOTOR_NO_REPLY";
    const int full = display::_text_width(text);
    for (int shrink : {1, 2, 3, 5}) {
        TEST_ASSERT_EQUAL((full + shrink - 1) / shrink, display::_text_width(text, shrink));
    }
    init_display();
    for (int shrink : {0, -1}) {  // not a size
        TEST_ASSERT_STATUS(Status::DRAW, display::_draw_text(display::_voltage, text, Anchor::CENTER, 0xFFFF, shrink));
    }
    TEST_ASSERT_TRUE(screen_is(0x0000));
}

void test_text_is_clipped_to_the_screen() {
    init_display();
    std::string long_text(31, 'W');  // the longest text drawn, about twice the screen's width
    TEST_ASSERT_STATUS(Status::OK, display::_draw_text(display::_voltage, long_text.c_str(), Anchor::CENTER, 0xFFFF));
    const display::Rect rect = display::_voltage.rect;
    TEST_ASSERT_EQUAL(0, rect.x);
    TEST_ASSERT_EQUAL(WIDTH, rect.width);
    TEST_ASSERT_TRUE(everything_flushed());
    // Erasing it restores the whole width
    TEST_ASSERT_STATUS(Status::OK, display::_draw_text(display::_voltage, nullptr, Anchor::CENTER, 0xFFFF));
    TEST_ASSERT_TRUE(screen_is(0x0000));
}

void test_characters_outside_the_font_draw_as_a_question_mark() {
    TEST_ASSERT_EQUAL_PTR(&display::_glyph('?'), &display::_glyph('\x01'));
    TEST_ASSERT_EQUAL_PTR(&display::_glyph('?'), &display::_glyph('\x7F'));
    TEST_ASSERT_EQUAL_PTR(&display::_glyph('?'), &display::_glyph(static_cast<char>(0xC3)));  // UTF-8, a signed char
    TEST_ASSERT_EQUAL_PTR(&FONT_GLYPHS['A' - FONT_FIRST_CHAR], &display::_glyph('A'));
}

void test_blending_mixes_each_color_channel_by_coverage() {
    TEST_ASSERT_EQUAL_HEX16(0x1234, display::_blend(0x1234, 0xFFFF, 0));
    TEST_ASSERT_EQUAL_HEX16(0xFFFF, display::_blend(0x1234, 0xFFFF, 255));
    // Half white over black: about half of each channel (31 red, 63 green, 31 blue at full)
    const uint16_t half = display::_blend(0x0000, 0xFFFF, 128);
    TEST_ASSERT_INT_WITHIN(1, 16, half >> 11);
    TEST_ASSERT_INT_WITHIN(1, 32, (half >> 5) & 0x3F);
    TEST_ASSERT_INT_WITHIN(1, 16, half & 0x1F);
    // The channels don't bleed into each other
    TEST_ASSERT_EQUAL_HEX16(0xF800, display::_blend(0xF800, 0xF800, 77));
    TEST_ASSERT_EQUAL_HEX16(0x07E0, display::_blend(0x07E0, 0x07E0, 200));
}

void test_a_voltage_or_state_too_long_to_draw_whole_isnt_drawn() {
    // Not cut short into some other number or name. The bus refuses both first, so only a direct call gets here
    init_display();
    const float huge = 1e30f;
    TEST_ASSERT_STATUS(Status::DRAW, display::draw_voltage(&huge));
    TEST_ASSERT_FALSE(display::_voltage.shown);
    TEST_ASSERT_EQUAL(1, count_logs('E', "too long to draw"));
    const float longest = -999.9f;  // the most the bus takes
    TEST_ASSERT_STATUS(Status::OK, display::draw_voltage(&longest));

    const std::string state(display::ERROR_CODE_CHARS + 1, 'A');
    TEST_ASSERT_STATUS(Status::DRAW, display::draw_error_code("MOTOR_NO_REPLY", state.c_str()));
    TEST_ASSERT_EQUAL(1, count_logs('E', "State AAAA"));
    const std::string longest_state(display::ERROR_CODE_CHARS, 'A');
    TEST_ASSERT_STATUS(Status::OK, display::draw_error_code("MOTOR_NO_REPLY", longest_state.c_str()));
}

void test_text_and_glyphs_at_no_size_are_never_measured_or_drawn() {
    // Without the check, a shrink of 0 divides by zero and its loops never end
    init_display();
    TEST_ASSERT_EQUAL(0, display::_text_width(nullptr));
    TEST_ASSERT_EQUAL(0, display::_text_width("AB", 0));
    const FontGlyph& glyph = display::_glyph('W');
    TEST_ASSERT_EQUAL(0, display::_mean_coverage(glyph, 0, 0, 0));
    for (int shrink : {0, -1}) {
        display::_draw_glyph(glyph, 100, 100, 0xFFFF, shrink);
    }
    TEST_ASSERT_EQUAL(2, count_logs('E', "Glyph not drawn"));
    TEST_ASSERT_TRUE(screen_is(0x0000));
}

void test_the_font_has_every_printable_ascii_glyph_packed_in_its_bitmap() {
    const int count = sizeof(FONT_GLYPHS) / sizeof(FONT_GLYPHS[0]);
    TEST_ASSERT_EQUAL(FONT_LAST_CHAR - FONT_FIRST_CHAR + 1, count);
    uint32_t next = 0;
    for (int i = 0; i < count; i++) {
        const FontGlyph& glyph = FONT_GLYPHS[i];
        if (glyph.width * glyph.height > 0) {
            TEST_ASSERT_EQUAL(next, glyph.offset);
        }
        next = glyph.offset + glyph.width * glyph.height;
        TEST_ASSERT_TRUE(glyph.y_offset + glyph.height <= FONT_LINE_HEIGHT);
    }
    TEST_ASSERT_EQUAL(sizeof(FONT_BITMAP), next);
}

// --- The real images ---

// Both sides' images: the same names, a different set for each screen (see SD card in ../../../README.md)
const char* const IMAGE_SIDES[] = {"images", "images/noButtonSide"};

std::vector<std::filesystem::path> real_images() {
    std::vector<std::filesystem::path> images;
    for (const char* side : IMAGE_SIDES) {
        size_t count = 0;
        for (const auto& entry : std::filesystem::directory_iterator(std::string(REAL_SD_ROOT) + "/" + side)) {
            if (entry.is_regular_file()) {
                images.push_back(entry.path());
                count++;
            }
        }
        TEST_ASSERT_TRUE_MESSAGE(count > 10, side);
    }
    return images;
}

void test_every_image_on_the_sd_card_is_a_baseline_jpeg_under_1_mb_that_draws() {
    init_display();
    for (const std::filesystem::path& path : real_images()) {
        const std::string file = path.filename().string();
        const std::string name = path.parent_path().filename().string() + "/" + file;  // e.g. noButtonSide/abort.jpg
        const std::vector<uint8_t> bytes = read_file(path.string());
        TEST_ASSERT_TRUE_MESSAGE(bytes.size() <= display::JPEG_FILE_MAX_BYTES, name.c_str());
        jpeg_decode_picture_info_t info = {};  // a baseline JPEG has the SOF0 this reads
        TEST_ASSERT_EQUAL_MESSAGE(ESP_OK, jpeg_decoder_get_info(bytes.data(), bytes.size(), &info), name.c_str());
        sd_write("images/" + file, bytes);  // in images/ on the test's card, as that side's card holds it
        TEST_ASSERT_STATUS(Status::OK, display::show_image(file.c_str()));
    }
}

void test_every_image_on_the_sd_card_is_1024x600_so_it_draws_without_scaling() {
    std::string wrong;
    for (const std::filesystem::path& path : real_images()) {
        const std::vector<uint8_t> bytes = read_file(path.string());
        jpeg_decode_picture_info_t info = {};
        jpeg_decoder_get_info(bytes.data(), bytes.size(), &info);
        if (info.width != WIDTH || info.height != HEIGHT) {
            wrong += path.parent_path().filename().string() + "/" + path.filename().string() + " " +
                     std::to_string(info.width) + "x" + std::to_string(info.height) + ", ";
        }
    }
    TEST_ASSERT_TRUE_MESSAGE(wrong.empty(), ("not 1024x600: " + wrong).c_str());
}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_every_command_fails_with_draw_before_init);
    RUN_TEST(test_init_starts_the_lcd_and_decoder_then_shows_black_with_the_backlight_on);
    RUN_TEST(test_init_fails_with_draw_when_the_lcd_doesnt_start);
    RUN_TEST(test_init_fails_with_draw_without_the_frame_buffer);
    RUN_TEST(test_init_fails_with_draw_when_the_jpeg_decoder_doesnt_start);
    RUN_TEST(test_init_carries_on_when_the_backlight_fails);
    RUN_TEST(test_buffers_hold_a_decoded_screen_and_a_1_mb_file);
    RUN_TEST(test_show_image_draws_a_screen_sized_image_pixel_for_pixel);
    RUN_TEST(test_the_picture_is_turned_180_degrees_in_the_frame_buffer);
    RUN_TEST(test_show_image_replaces_the_last_image);
    RUN_TEST(test_a_missing_image_is_nofile_and_leaves_the_screen_as_it_was);
    RUN_TEST(test_a_file_name_too_long_for_the_path_is_nofile_and_leaves_the_screen_as_it_was);
    RUN_TEST(test_without_an_sd_card_every_image_is_nofile);
    RUN_TEST(test_an_empty_or_unreadable_file_is_draw);
    RUN_TEST(test_a_file_up_to_1_mb_is_read_and_a_bigger_one_is_draw);
    RUN_TEST(test_a_file_that_isnt_a_baseline_jpeg_is_draw_and_leaves_the_screen);
    RUN_TEST(test_a_failed_decode_is_draw_and_keeps_the_last_image_on_screen_and_behind_text);
    RUN_TEST(test_a_failed_decode_leaves_no_trace_of_the_text_once_its_redrawn);
    RUN_TEST(test_other_sizes_are_scaled_to_the_screen_by_nearest_pixel);
    RUN_TEST(test_a_greyscale_image_draws_as_its_greys);
    RUN_TEST(test_scaling_without_the_memory_for_it_is_draw_and_leaves_the_screen);
    RUN_TEST(test_an_image_too_big_for_32_bits_to_hold_is_draw_without_asking_for_memory);
    RUN_TEST(test_a_flush_failure_is_draw);
    RUN_TEST(test_clear_fills_the_screen_with_black_and_removes_the_text);
    RUN_TEST(test_timer_is_mm_ss_then_h_mm_ss_past_an_hour);
    RUN_TEST(test_timer_is_black_and_inset_a_30th_of_the_height_from_the_bottom_right_corner);
    RUN_TEST(test_redrawing_the_timer_restores_the_image_under_the_old_text_and_flushes_only_its_rows);
    RUN_TEST(test_an_image_removes_the_timer_and_the_next_timer_doesnt_bring_it_back);
    RUN_TEST(test_voltage_is_battery_volts_to_a_tenth_in_white_in_the_middle);
    RUN_TEST(test_voltage_dash_erases_it_and_erasing_nothing_draws_nothing);
    RUN_TEST(test_timer_and_voltage_each_keep_to_their_own_place);
    RUN_TEST(test_error_code_and_state_are_black_and_stay_in_the_abort_images_blank_area);
    RUN_TEST(test_error_code_without_a_name_or_state_is_refused);
    RUN_TEST(test_text_longer_than_the_voltage_lines_31_characters_isnt_drawn);
    RUN_TEST(test_a_voltage_or_state_too_long_to_draw_whole_isnt_drawn);
    RUN_TEST(test_text_and_glyphs_at_no_size_are_never_measured_or_drawn);
    RUN_TEST(test_redrawing_the_error_code_restores_the_image_under_the_old_one_and_an_image_removes_it);
    RUN_TEST(test_shrunk_text_is_each_block_of_the_full_size_texts_pixels_averaged);
    RUN_TEST(test_shrunk_text_is_its_share_of_the_full_size_rounded_up);
    RUN_TEST(test_text_is_clipped_to_the_screen);
    RUN_TEST(test_characters_outside_the_font_draw_as_a_question_mark);
    RUN_TEST(test_blending_mixes_each_color_channel_by_coverage);
    RUN_TEST(test_the_font_has_every_printable_ascii_glyph_packed_in_its_bitmap);
    RUN_TEST(test_every_image_on_the_sd_card_is_a_baseline_jpeg_under_1_mb_that_draws);
    RUN_TEST(test_every_image_on_the_sd_card_is_1024x600_so_it_draws_without_scaling);
    return UNITY_END();
}
