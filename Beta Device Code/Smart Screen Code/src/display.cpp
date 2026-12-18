// display.cpp
// Everything is drawn straight into the LCD's one frame buffer (the DPI panel scans it out continuously). The current
// image is also kept in _background, so text drawn over it can be erased by copying the image back. Drawing works in
// screen coordinates, as the user sees the screen; _frame_index() places them in the frame buffer, turned 180 degrees
// when TURNED_180 is set.
#include "display.h"

#include <stdio.h>
#include <string.h>
#include "board.h"
#include "driver/jpeg_decode.h"
#include "esp_cache.h"
#include "esp_heap_caps.h"
#include "esp_lcd_mipi_dsi.h"
#include "esp_log.h"
#include "font.h"

namespace display {
namespace {

const char* const TAG = "display";

constexpr int WIDTH = board::LCD_WIDTH;
constexpr int HEIGHT = board::LCD_HEIGHT;
// The JPEG decoder writes whole 16x16 blocks, so its output buffers are padded to a multiple of 16 pixels each way
constexpr int JPEG_BLOCK = 16;
constexpr size_t JPEG_FILE_MAX_BYTES = 1024 * 1024;  // biggest .jpg it reads. The images are under 50 kB
constexpr int JPEG_TIMEOUT_MS = 200;  // longest one decode may take. A 1024x600 image takes ~10 ms
constexpr char IMAGE_FOLDER[] = "/images/";  // on the SD card

constexpr int TEXT_MARGIN = HEIGHT / 30;  // the timer's inset from the bottom-right corner, as on the Pi
// The most _draw_text() takes, without its '\0'. The longest line drawn is the error's state line, below
constexpr size_t MAX_TEXT_CHARS = 31;
static_assert(ERROR_CODE_CHARS + 3 <= MAX_TEXT_CHARS, "the error's state line (\"in \" and the state) must fit");
constexpr uint16_t TIMER_COLOR = 0x0000;  // black, to match the text in the images
constexpr uint16_t VOLTAGE_COLOR = 0xFFFF;  // white, on the black screen
constexpr uint16_t ERROR_CODE_COLOR = 0x0000;  // black, as the timer. The error's state too
// The error code goes centered under abort.jpg's "DEVICE ERROR" (whose middle is right of the screen's, at x = 540) and
// above its drawing: the blank rows from 96 to 177, the same on both sides' images. The state it happened in goes under
// it, smaller. A line's top rows are blank (the font's ascent), so the name's line can start above row 96
constexpr int ERROR_CODE_SHRINK = 2;
constexpr int ERROR_STATE_SHRINK = 3;
constexpr int ERROR_CODE_CENTER_X = 540;
constexpr int ERROR_CODE_TOP = 91;
constexpr int ERROR_STATE_TOP = 143;  // the row after the name's line
// The screen is mounted upside down, and the panel ignores the EK79007's scan direction bits (MADCTL's SHLR and UPDN:
// setting them changed nothing on the screen), so the picture is turned as it goes into the frame buffer
constexpr bool TURNED_180 = true;

struct Rect {
    int x;
    int y;
    int width;
    int height;
};

// Where a line of text goes on the screen
enum class Anchor { BOTTOM_RIGHT, CENTER, ERROR_CODE, ERROR_STATE };

// Text drawn over the background, which the next text in its place erases
struct TextSlot {
    bool shown;
    Rect rect;  // the screen area it covers, clipped to the screen
};

bool _ready = false;  // init() succeeded
esp_lcd_panel_handle_t _panel = nullptr;
uint16_t* _frame = nullptr;  // the panel's frame buffer, RGB565, WIDTH x HEIGHT
uint16_t* _background = nullptr;  // the current image (or black), RGB565, WIDTH wide, HEIGHT rounded up to JPEG_BLOCK
uint16_t* _decoded = nullptr;  // the same size: the next image decodes into it, and swaps with _background once whole
size_t _background_bytes = 0;
jpeg_decoder_handle_t _jpeg = nullptr;
uint8_t* _jpeg_file = nullptr;  // the .jpg being decoded, JPEG_FILE_MAX_BYTES
size_t _jpeg_file_capacity = 0;
TextSlot _timer = {};
TextSlot _voltage = {};
TextSlot _error_code = {};
TextSlot _error_state = {};


int _round_up(int value, int multiple) {
    return (value + multiple - 1) / multiple * multiple;
}


// Where the screen's pixel (x, y) is in the frame buffer
size_t _frame_index(int x, int y) {
    const int frame_x = TURNED_180 ? WIDTH - 1 - x : x;
    const int frame_y = TURNED_180 ? HEIGHT - 1 - y : y;
    return static_cast<size_t>(frame_y) * WIDTH + frame_x;
}


// Write the screen's rows [y, y + rows) back from the cache to PSRAM, where the panel reads them
esp_err_t _flush_rows(int y, int rows) {
    if (y < 0 || rows < 0 || y + rows > HEIGHT) {
        return ESP_ERR_INVALID_ARG;
    }
    const int first = TURNED_180 ? HEIGHT - y - rows : y;
    return esp_cache_msync(_frame + first * WIDTH, static_cast<size_t>(rows) * WIDTH * sizeof(uint16_t),
                           ESP_CACHE_MSYNC_FLAG_DIR_C2M | ESP_CACHE_MSYNC_FLAG_UNALIGNED);
}


// Copy the background's pixels [x, x + width) on the screen's row y to the frame buffer
void _copy_background(int x, int y, int width) {
    const uint16_t* source = _background + y * WIDTH + x;
    if (!TURNED_180) {
        memcpy(_frame + _frame_index(x, y), source, static_cast<size_t>(width) * sizeof(uint16_t));
        return;
    }
    // Turned, the row runs backwards in the frame buffer, from (x, y)'s place
    uint16_t* target = _frame + _frame_index(x, y);
    for (int i = 0; i < width; i++) {
        *(target - i) = source[i];
    }
}


// Copy the background over the whole screen, which erases any text
Status _show_background() {
    for (int y = 0; y < HEIGHT; y++) {
        _copy_background(0, y, WIDTH);
    }
    _timer.shown = false;
    _voltage.shown = false;
    _error_code.shown = false;
    _error_state.shown = false;
    return _flush_rows(0, HEIGHT) == ESP_OK ? Status::OK : Status::DRAW;
}


// Mix two RGB565 colors: alpha 0 is all background, 255 all foreground
uint16_t _blend(uint16_t background, uint16_t foreground, uint8_t alpha) {
    if (alpha == 0) {
        return background;
    }
    if (alpha == 255) {
        return foreground;
    }
    const int inverse = 255 - alpha;
    const int red = (((background >> 11) & 0x1F) * inverse + ((foreground >> 11) & 0x1F) * alpha + 127) / 255;
    const int green = (((background >> 5) & 0x3F) * inverse + ((foreground >> 5) & 0x3F) * alpha + 127) / 255;
    const int blue = ((background & 0x1F) * inverse + (foreground & 0x1F) * alpha + 127) / 255;
    return static_cast<uint16_t>((red << 11) | (green << 5) | blue);
}


const FontGlyph& _glyph(char c) {
    if (c < FONT_FIRST_CHAR || c > FONT_LAST_CHAR) {
        c = '?';
    }
    return FONT_GLYPHS[c - FONT_FIRST_CHAR];
}


// The width of text drawn at 1/shrink of the font's size, rounded up
int _text_width(const char* text, int shrink = 1) {
    if (text == nullptr || shrink < 1) {
        return 0;
    }
    int width = 0;
    for (size_t i = 0; i < MAX_TEXT_CHARS && text[i] != '\0'; i++) {
        width += _glyph(text[i]).advance;
    }
    return _round_up(width, shrink) / shrink;
}


// Rect a clipped to the screen. Its width or height is 0 if it's off the screen
Rect _clip(Rect a) {
    const int left = a.x < 0 ? 0 : a.x;
    const int top = a.y < 0 ? 0 : a.y;
    const int right = a.x + a.width > WIDTH ? WIDTH : a.x + a.width;
    const int bottom = a.y + a.height > HEIGHT ? HEIGHT : a.y + a.height;
    return {left, top, right > left ? right - left : 0, bottom > top ? bottom - top : 0};
}


Rect _union(Rect a, Rect b) {
    const int left = a.x < b.x ? a.x : b.x;
    const int top = a.y < b.y ? a.y : b.y;
    const int right = a.x + a.width > b.x + b.width ? a.x + a.width : b.x + b.width;
    const int bottom = a.y + a.height > b.y + b.height ? a.y + a.height : b.y + b.height;
    return {left, top, right - left, bottom - top};
}


// The mean coverage of a glyph's shrink x shrink pixels from (column, row) of its inked box. Outside the box is empty
uint8_t _mean_coverage(const FontGlyph& glyph, int column, int row, int shrink) {
    if (shrink < 1) {
        return 0;  // nothing drawn
    }
    const uint8_t* coverage = FONT_BITMAP + glyph.offset;
    int sum = 0;
    for (int y = row; y < row + shrink; y++) {
        for (int x = column; x < column + shrink; x++) {
            if (x >= 0 && x < glyph.width && y >= 0 && y < glyph.height) {
                sum += coverage[y * glyph.width + x];
            }
        }
    }
    return static_cast<uint8_t>(sum / (shrink * shrink));
}


// Draw one glyph at 1/shrink of its size with its pen position at (pen_x, top), clipped to the screen
void _draw_glyph(const FontGlyph& glyph, int pen_x, int top, uint16_t color, int shrink) {
    if (shrink < 1) {
        ESP_LOGE(TAG, "Glyph not drawn at 1/%d of its size", shrink);
        return;
    }
    // Each screen pixel covers shrink x shrink of the glyph's, counted from the pen position. A glyph's box may start
    // part way into one, so it starts up to shrink - 1 pixels before the box
    const int lead_x = ((glyph.x_offset % shrink) + shrink) % shrink;  // x_offset may be negative
    const int lead_y = ((glyph.y_offset % shrink) + shrink) % shrink;
    for (int row = -lead_y; row < glyph.height; row += shrink) {
        const int y = top + (glyph.y_offset + row) / shrink;
        if (y < 0 || y >= HEIGHT) {
            continue;
        }
        for (int column = -lead_x; column < glyph.width; column += shrink) {
            const int x = pen_x + (glyph.x_offset + column) / shrink;
            if (x >= 0 && x < WIDTH) {
                uint16_t& pixel = _frame[_frame_index(x, y)];
                pixel = _blend(pixel, color, _mean_coverage(glyph, column, row, shrink));
            }
        }
    }
}


// Draw one line of text in a slot, first restoring the background under the slot's last text. text nullptr only
// erases. shrink draws it at 1/shrink of the font's size, at least 1. Everything changed is flushed to the panel at
// once, so the old text and the new don't flicker
Status _draw_text(TextSlot& slot, const char* text, Anchor anchor, uint16_t color, int shrink = 1) {
    if (!_ready || shrink < 1) {
        return Status::DRAW;
    }
    if (text != nullptr && strnlen(text, MAX_TEXT_CHARS + 1) > MAX_TEXT_CHARS) {
        ESP_LOGE(TAG, "Text longer than %u characters not drawn", static_cast<unsigned>(MAX_TEXT_CHARS));
        return Status::DRAW;
    }
    Rect text_rect = {};
    if (text != nullptr) {
        text_rect.width = _text_width(text, shrink);
        text_rect.height = _round_up(FONT_LINE_HEIGHT, shrink) / shrink;
        if (anchor == Anchor::BOTTOM_RIGHT) {
            text_rect.x = WIDTH - TEXT_MARGIN - text_rect.width;
            text_rect.y = HEIGHT - TEXT_MARGIN - text_rect.height;
        } else if (anchor == Anchor::ERROR_CODE || anchor == Anchor::ERROR_STATE) {
            text_rect.x = ERROR_CODE_CENTER_X - text_rect.width / 2;
            text_rect.y = anchor == Anchor::ERROR_CODE ? ERROR_CODE_TOP : ERROR_STATE_TOP;
        } else {
            text_rect.x = (WIDTH - text_rect.width) / 2;
            text_rect.y = (HEIGHT - text_rect.height) / 2;
        }
    }
    const Rect new_rect = _clip(text_rect);
    const bool new_shown = text != nullptr && new_rect.width > 0 && new_rect.height > 0;

    Rect dirty;
    if (slot.shown && new_shown) {
        dirty = _union(slot.rect, new_rect);
    } else if (slot.shown) {
        dirty = slot.rect;
    } else if (new_shown) {
        dirty = new_rect;
    } else {
        return Status::OK;
    }

    // Restore the background under the old text (and where the new goes), then draw the new over it
    for (int y = dirty.y; y < dirty.y + dirty.height; y++) {
        _copy_background(dirty.x, y, dirty.width);
    }
    if (new_shown) {
        int advance = 0;  // at the font's size, so shrinking doesn't round each character's
        for (size_t i = 0; i < MAX_TEXT_CHARS && text[i] != '\0'; i++) {
            const FontGlyph& glyph = _glyph(text[i]);
            _draw_glyph(glyph, text_rect.x + advance / shrink, text_rect.y, color, shrink);
            advance += glyph.advance;
        }
    }
    slot.shown = new_shown;
    slot.rect = new_rect;
    return _flush_rows(dirty.y, dirty.height) == ESP_OK ? Status::OK : Status::DRAW;
}


// Read path into _jpeg_file. Returns OK, NOFILE if it isn't there, or DRAW if it can't be read or is too big
Status _read_file(const char* path, size_t* size) {
    FILE* file = fopen(path, "rb");
    if (file == nullptr) {
        return Status::NOFILE;
    }
    Status status = Status::OK;
    long length = -1;
    if (fseek(file, 0, SEEK_END) == 0) {
        length = ftell(file);
    }
    if (length <= 0 || static_cast<size_t>(length) > _jpeg_file_capacity || fseek(file, 0, SEEK_SET) != 0) {
        ESP_LOGE(TAG, "%s: can't read it, or it's over %u bytes", path, static_cast<unsigned>(_jpeg_file_capacity));
        status = Status::DRAW;
    } else if (fread(_jpeg_file, 1, length, file) != static_cast<size_t>(length)) {
        ESP_LOGE(TAG, "%s: read failed", path);
        status = Status::DRAW;
    }
    (void)fclose(file);  // read only: nothing to lose
    *size = status == Status::OK ? static_cast<size_t>(length) : 0;
    return status;
}


// The hardware decoder decodes a greyscale JPEG only to greyscale, a byte a pixel: expand the first count pixels of
// pixels, decoded that way, to RGB565 in place. From the last, so each byte is read before it's written over
void _grey_to_rgb565(uint16_t* pixels, size_t count) {
    const uint8_t* grey = reinterpret_cast<const uint8_t*>(pixels);
    for (size_t i = count; i-- > 0;) {
        const uint16_t level = grey[i];
        pixels[i] = static_cast<uint16_t>((level >> 3) << 11 | (level >> 2) << 5 | (level >> 3));
    }
}


// Decode the .jpg in _jpeg_file, of any size but the screen's (info), with config, into _background: decoded whole,
// then scaled to the screen (nearest pixel). Returns OK or DRAW
Status _decode_scaled(size_t size, const jpeg_decode_picture_info_t& info, const jpeg_decode_cfg_t& config) {
    const bool grey = config.output_format == JPEG_DECODE_OUT_FORMAT_GRAY;
    uint32_t written = 0;
    ESP_LOGW(TAG, "Image is %lux%lu, scaling it to %dx%d", static_cast<unsigned long>(info.width),
             static_cast<unsigned long>(info.height), WIDTH, HEIGHT);
    const int stride = _round_up(info.width, JPEG_BLOCK);
    // In 64 bits: a JPEG up to 65535 x 65535 needs up to 8 GB, past the P4's 32-bit size_t
    const uint64_t decoded_bytes = static_cast<uint64_t>(stride) * _round_up(info.height, JPEG_BLOCK) * sizeof(uint16_t);
    if (decoded_bytes > UINT32_MAX) {
        ESP_LOGE(TAG, "Image %lux%lu too big to decode", static_cast<unsigned long>(info.width),
                 static_cast<unsigned long>(info.height));
        return Status::DRAW;
    }
    const size_t bytes = static_cast<size_t>(decoded_bytes);
    const jpeg_decode_memory_alloc_cfg_t memory = {.buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER};
    size_t allocated = 0;
    uint16_t* decoded = static_cast<uint16_t*>(jpeg_alloc_decoder_mem(bytes, &memory, &allocated));
    if (decoded == nullptr) {
        ESP_LOGE(TAG, "No memory to decode a %lux%lu image", static_cast<unsigned long>(info.width),
                 static_cast<unsigned long>(info.height));
        return Status::DRAW;
    }
    Status status = Status::OK;
    if (jpeg_decoder_process(_jpeg, &config, _jpeg_file, size, reinterpret_cast<uint8_t*>(decoded), allocated,
                             &written) != ESP_OK) {
        ESP_LOGE(TAG, "Decoding failed");
        status = Status::DRAW;
    } else {
        if (grey) {
            _grey_to_rgb565(decoded, bytes / sizeof(uint16_t));
        }
        for (int y = 0; y < HEIGHT; y++) {
            const uint16_t* source_row = decoded + static_cast<size_t>(y) * info.height / HEIGHT * stride;
            uint16_t* row = _background + y * WIDTH;
            for (int x = 0; x < WIDTH; x++) {
                row[x] = source_row[static_cast<size_t>(x) * info.width / WIDTH];
            }
        }
    }
    free(decoded);
    return status;
}


// Decode the .jpg in _jpeg_file into _background, scaled to the screen. Returns OK or DRAW
Status _decode(size_t size) {
    jpeg_decode_picture_info_t info = {};
    if (jpeg_decoder_get_info(_jpeg_file, size, &info) != ESP_OK || info.width == 0 || info.height == 0) {
        ESP_LOGE(TAG, "Not a JPEG the decoder takes (it must be baseline, not progressive)");
        return Status::DRAW;
    }
    // A greyscale JPEG (one component, as image editors save a black-and-white image) decodes only to greyscale
    const bool grey = info.sample_method == JPEG_DOWN_SAMPLING_GRAY;
    const jpeg_decode_cfg_t config = {
        .output_format = grey ? JPEG_DECODE_OUT_FORMAT_GRAY : JPEG_DECODE_OUT_FORMAT_RGB565,
        .rgb_order = JPEG_DEC_RGB_ELEMENT_ORDER_BGR,  // RGB565 in the panel's byte order
        .conv_std = JPEG_YUV_RGB_CONV_STD_BT601,
    };
    uint32_t written = 0;

    // The usual case: a screen-sized image, decoded into the spare buffer, which becomes the background once it's
    // whole. A failed decode leaves the background as it was, the image on the screen without its text
    if (info.width == WIDTH && info.height == HEIGHT) {
        if (jpeg_decoder_process(_jpeg, &config, _jpeg_file, size, reinterpret_cast<uint8_t*>(_decoded),
                                 _background_bytes, &written) != ESP_OK) {
            ESP_LOGE(TAG, "Decoding failed");
            return Status::DRAW;
        }
        if (grey) {
            _grey_to_rgb565(_decoded, static_cast<size_t>(WIDTH) * HEIGHT);
        }
        uint16_t* const last = _background;
        _background = _decoded;
        _decoded = last;
        return Status::OK;
    }

    return _decode_scaled(size, info, config);
}

}  // namespace


Status init() {
    esp_err_t error = board::init_lcd(&_panel);
    if (error == ESP_OK) {
        error = esp_lcd_dpi_panel_get_frame_buffer(_panel, 1, reinterpret_cast<void**>(&_frame));
    }
    if (error != ESP_OK) {
        ESP_LOGE(TAG, "LCD failed to start: %s", esp_err_to_name(error));
        return Status::DRAW;
    }

    // The hardware JPEG decoder, and its buffers: the .jpg read from the SD card, the background, and the spare the
    // next image decodes into
    const jpeg_decode_engine_cfg_t engine_config = {.intr_priority = 0, .timeout_ms = JPEG_TIMEOUT_MS, .flags = {}};
    const jpeg_decode_memory_alloc_cfg_t input_memory = {.buffer_direction = JPEG_DEC_ALLOC_INPUT_BUFFER};
    const jpeg_decode_memory_alloc_cfg_t output_memory = {.buffer_direction = JPEG_DEC_ALLOC_OUTPUT_BUFFER};
    error = jpeg_new_decoder_engine(&engine_config, &_jpeg);
    _jpeg_file = static_cast<uint8_t*>(jpeg_alloc_decoder_mem(JPEG_FILE_MAX_BYTES, &input_memory,
                                                              &_jpeg_file_capacity));
    const size_t image_bytes = static_cast<size_t>(WIDTH) * _round_up(HEIGHT, JPEG_BLOCK) * sizeof(uint16_t);
    size_t decoded_bytes = 0;
    _background = static_cast<uint16_t*>(jpeg_alloc_decoder_mem(image_bytes, &output_memory, &_background_bytes));
    _decoded = static_cast<uint16_t*>(jpeg_alloc_decoder_mem(image_bytes, &output_memory, &decoded_bytes));
    if (error != ESP_OK || _jpeg_file == nullptr || _background == nullptr || _decoded == nullptr) {
        ESP_LOGE(TAG, "JPEG decoder failed to start: %s", esp_err_to_name(error == ESP_OK ? ESP_ERR_NO_MEM : error));
        return Status::DRAW;
    }

    // Black until the MCU sends an image
    _ready = true;
    const Status status = clear();
    if (status == Status::OK) {
        error = board::set_backlight(100);
        if (error != ESP_OK) {
            ESP_LOGE(TAG, "Backlight failed: %s", esp_err_to_name(error));
        }
    }
    ESP_LOGI(TAG, "LCD %dx%d ready", WIDTH, HEIGHT);
    return status;
}


Status show_image(const char* file) {
    if (!_ready) {
        return Status::DRAW;
    }
    char path[sizeof(board::SD_MOUNT_POINT) + sizeof(IMAGE_FOLDER) + FILE_NAME_CHARS];
    const int length = snprintf(path, sizeof(path), "%s%s%s", board::SD_MOUNT_POINT, IMAGE_FOLDER, file);
    if (length < 0 || static_cast<size_t>(length) >= sizeof(path)) {
        ESP_LOGE(TAG, "File name too long: %s", file);
        return Status::NOFILE;
    }
    size_t size = 0;
    Status status = _read_file(path, &size);
    if (status == Status::OK) {
        status = _decode(size);
    }
    if (status == Status::OK) {
        status = _show_background();
    }
    return status;
}


Status clear() {
    if (!_ready) {
        return Status::DRAW;
    }
    memset(_background, 0, _background_bytes);
    return _show_background();
}


Status draw_timer(uint32_t elapsed_sec) {
    const uint32_t hours = elapsed_sec / 3600;
    const uint32_t minutes = elapsed_sec / 60 % 60;
    const uint32_t seconds = elapsed_sec % 60;
    char text[24];  // always fits: the most hours a uint32_t holds is 7 digits
    if (hours > 0) {
        (void)snprintf(text, sizeof(text), "%lu:%02lu:%02lu", static_cast<unsigned long>(hours),
                 static_cast<unsigned long>(minutes), static_cast<unsigned long>(seconds));
    } else {
        (void)snprintf(text, sizeof(text), "%02lu:%02lu", static_cast<unsigned long>(minutes),
                 static_cast<unsigned long>(seconds));
    }
    return _draw_text(_timer, text, Anchor::BOTTOM_RIGHT, TIMER_COLOR);
}


Status draw_voltage(const float* volts) {
    if (volts == nullptr) {
        return _draw_text(_voltage, nullptr, Anchor::CENTER, VOLTAGE_COLOR);
    }
    char text[MAX_TEXT_CHARS + 1];
    const int length = snprintf(text, sizeof(text), "Battery: %.1f V", static_cast<double>(*volts));
    if (length < 0 || static_cast<size_t>(length) > MAX_TEXT_CHARS) {
        ESP_LOGE(TAG, "Voltage %f too long to draw", static_cast<double>(*volts));
        return Status::DRAW;
    }
    return _draw_text(_voltage, text, Anchor::CENTER, VOLTAGE_COLOR);
}


Status draw_error_code(const char* name, const char* state) {
    if (name == nullptr || state == nullptr) {
        return Status::DRAW;
    }
    char state_line[ERROR_CODE_CHARS + 4];
    const int length = snprintf(state_line, sizeof(state_line), "in %s", state);
    if (length < 0 || static_cast<size_t>(length) >= sizeof(state_line)) {
        ESP_LOGE(TAG, "State %s too long to draw", state);
        return Status::DRAW;
    }
    const Status status = _draw_text(_error_code, name, Anchor::ERROR_CODE, ERROR_CODE_COLOR, ERROR_CODE_SHRINK);
    if (status != Status::OK) {
        return status;
    }
    return _draw_text(_error_state, state_line, Anchor::ERROR_STATE, ERROR_CODE_COLOR, ERROR_STATE_SHRINK);
}

}  // namespace display
