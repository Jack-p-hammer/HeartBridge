# Smart screen unit tests (native, on this computer)

These run the screen firmware on this computer, against fake ESP-IDF drivers, so they need no board. They cover the firmware the way the STM32's native tests (`STM32 Code/tests/native/`) cover the MCU's. `scripts/screen_test.py` is still the test on a real screen.

## How to run them

From `Beta Device Code/Smart Screen Code/`:

```bash
pio test -e native                                          # every suite
pio test -e native -f "native/t0_*/*"                       # every tier 0 suite
pio test -e native -f native/t0_drivers/test_00_board       # one suite
```

They need a host GCC on the PATH. On Windows that's MinGW-w64 at `C:\mingw64`, as for the STM32's tests. The `native` environment builds with the host GCC only, so it needs none of the ESP-IDF setup (`C:/pio-esp`, the spaces in the path) that the `screen1` and `screen2` builds do.

## Tiers

The suites are named like the STM32's tests: `native/t<N>_<tier name>/test_<NN>_<what>/`, numbered in the order they run. Each tier builds on the one before it, so when several fail, fix the lowest tier first.

| Tier | Folder | What's real | Suites |
|---|---|---|---|
| 0 | `t0_drivers/` | One `src/` module, straight on the fake drivers (display and audio on a faked `board.cpp`) | `test_00_board`, `test_01_display`, `test_02_audio` |
| 1 | `t1_protocol/` | `bus.cpp`, running commands on the real display and audio | `test_03_bus` |
| 2 | `t2_system/` | `main.cpp` with every real module, `board.cpp` included | `test_04_main` |

## How they work

Each suite is one `test_main.cpp` that `#include`s the `src/` files it tests. That makes the modules' file-local state reachable, so a test can set it up and check it.

| Folder | What's in it |
|---|---|
| `fakes/` | Header-only stand-ins for the ESP-IDF drivers `src/` uses: the UART (`driver/uart.h`), I2S (`driver/i2s_std.h`), the ES8311 codec (`esp_codec_dev_defaults.h`), the LCD's DSI bus, EK79007 panel, and cache (`esp_lcd_*.h`, `esp_cache.h`), the JPEG decoder (`driver/jpeg_decode.h`), the LDOs (`esp_ldo_regulator.h`), the SD card's host and FAT mount (`driver/sdmmc_host.h`, `esp_vfs_fat.h`) and its files (`fake_sd.h`), the backlight PWM (`driver/ledc.h`), I2C (`driver/i2c_master.h`), logging, and `vTaskDelay()`. All of their state is in `namespace fake`. |
| `support/native_test.h` | Unity, the fakes, `reset_fakes()`, `count_logs()`, `TEST_ASSERT_STATUS()`, and makers for `.wav` and `.jpg` files on the fake card. |
| `support/with_<module>.h` | The real module on the fakes, with a `reset_<module>()` that puts its state back to power-up. They build on each other: `with_main.h` includes `with_board.h` and `with_bus.h`, which includes `with_display.h` and `with_audio.h`. |
| `support/with_fake_board.h` | `board.cpp`'s functions, faked, for the display, audio, and bus suites: each records its call and returns what `fake::board` says, so a test fails a part of the board in one line. |

Some notes:

- **The SD card** is a folder on this computer. `display.cpp` and `audio.cpp` are compiled with `fopen`, `fread`, and `fclose` pointed at `fake_sd.h`, which opens `/sdcard/...` under `fake::sd.root`. That's a temporary folder each test fills with the files it needs, or `src/`, which holds the real `images/` and `audio/` as the card does. Reads can be made to fail partway.
- **The screen.** The fake JPEG decoder reads each file's header as the real one does (a progressive JPEG fails), then fills the image with a known pattern seeded from the file's bytes. So a test can check every pixel on the screen. Only what `esp_cache_msync()` has flushed reaches `fake::lcd.shown`, so an unflushed change shows up.
- **The speaker.** The fake I2S channel keeps a DMA ring like the real driver's, with the same rules: preload only while stopped, a non-blocking write, `auto_clear`. `fake::i2s_play_ms()` plays it into `fake::i2s.played`, so a test hears exactly what the speaker would. It counts any bytes played with nothing queued (`underrun_bytes`), which is a gap in the prompt.
- **main.cpp's loop never returns.** The fake `vTaskDelay()` is the clock: each pass's 1 ms tick plays 1 ms of audio. `run_app()` stops the loop by throwing after its passes. `fake::jpeg.on_decode` stands for the time an `IMG` takes, so a test can check the audio plays on through it.
- **The board.** The fakes under `board.cpp` model this board's wiring: the SD card is on SDMMC slot 0 and powered from LDO_VO4, the DSI PHY needs 2.5 V from LDO_VO3, the backlight is lit while its pin is low. So a wrong channel, slot, or polarity fails as it would on the board, not just a different number in a test. Each of their calls is recorded in `fake::idf.calls` and can be failed by name with `fake::idf.errors` (`fake_idf.h`). The EK79007 driver isn't in the repo (the ESP-IDF build downloads it), so `fakes/esp_lcd_ek79007.h` carries a copy of its 1024x600 timing.
- **The address** is 1 (`-D SCREEN_ADDRESS=1` in the `native` environment). Frames for address 2 are the other screen's.
- **Reset order.** `setUp()` resets the modules before `reset_fakes()`, so a prompt the last test left open is closed before the card's folder is emptied.

## When you change the firmware

- Add or update the tests for any logic you change.
- A new suite goes in the lowest tier whose modules it needs, as `test_<NN>_<what>/` with the next free number. Its `test_main.cpp` starts with `// test_<NN>_<what>`, then `// Tier <N> (...): ` and what it tests.
- A new driver call needs its fake in `fakes/`, and reset in `reset_fakes()`.
- New module state needs resetting in its `reset_<module>()`. Otherwise it leaks from one test into the next.

## Current test inventory

156 tests. Format: `case -> result`. In suite order.

### t0_drivers/test_00_board (20), against Waveshare's board support package (`waveshare/esp32_p4_wifi6_touch_lcd_7b` 3.0.2)
- Pins: the backlight, LCD reset, I2C, I2S, and amplifier pins, I2C port 1, and `/sdcard` are the BSP's.
- mount_sd_card(): the card powered from LDO_VO4, then mounted on slot 0 (not the default slot 1) at 40 MHz, 4 bits wide, on slot 0's pins (the BSP's), at `/sdcard`, 64 kB allocation units. Logs the card's name and size. Up to 4 files open, enough for a prompt and an image. A card it can't read -> ESP_FAIL, never formatted. No card -> ESP_ERR_TIMEOUT. Either step failing -> its error, and nothing after it.
- init_lcd(): the backlight PWM, then the DSI PHY's power, the DSI bus, the command IO, the EK79007 panel, reset, init, in that order. The panel's frame buffer is display.cpp's. Backlight: 5 kHz, 10 bits, GPIO32, inverted, so it's off until set. DSI PHY at 2.5 V from LDO_VO3, the bus 2 lanes at 1 Gbps, 8-bit commands. Panel: 1024x600, RGB565 with 16 bits a pixel to match display.cpp's frame, one frame buffer (the BSP's 3 are for LVGL), RGB order, reset on GPIO33. Its timing is 60 Hz, and the lanes carry it even at 24 bits a pixel. The card and the DSI PHY each get their own LDO. The panel's scan directions stay the driver's default (it ignores them; display.cpp turns the picture). Any step failing -> its error, and nothing after it.
- set_backlight(): duty 1023 x percent / 100, as the BSP, lights it in proportion. Clamped to 0-100%. Before init_lcd() -> ESP_ERR_INVALID_STATE. Either step failing -> its error, the backlight unchanged.
- init_i2c(): I2C1, SDA GPIO7, SCL GPIO8, internal pull-ups, a 7-cycle glitch filter. Its error returned.

### t0_drivers/test_01_display (45)
- Before init(), every command -> DRAW.
- The screen is mounted upside down: everything is turned 180 degrees into the frame buffer (the image's top-left pixel is its last, the bottom-right timer at its start), and the tests read the screen as the user sees it.
- init(): starts the LCD and the decoder, shows black, then turns the backlight on. The LCD, its frame buffer, the decoder, or any of its three buffers failing -> DRAW. The backlight failing -> carries on. Buffers hold a decoded screen and a 1 MB file.
- IMG: a 1024x600 image drawn pixel for pixel, and replaces the last one. Missing -> NOFILE, screen unchanged. No SD card -> NOFILE. Empty or unreadable -> DRAW. Up to 1 MB read, bigger -> DRAW. Not baseline JPEG -> DRAW, screen unchanged. A failed decode -> DRAW, the last image kept on screen and behind the text, so a redrawn timer leaves no trace of the old one. Other sizes scaled by nearest pixel. No memory to scale -> DRAW, screen unchanged. Too big for the decoded image to fit in 32 bits (up to JPEG's 65535x65535) -> DRAW without asking for memory. A file name too long for the path -> NOFILE, screen unchanged. A flush failure -> DRAW.
- CLR: black, and removes the text.
- TMR: `MM:SS`, then `H:MM:SS` past an hour, up to the largest 32-bit number. Black, inset 1/30 of the height from the bottom-right corner. A redraw restores the image under the old text and flushes only its rows. IMG removes it, and the next timer doesn't bring it back.
- VLT: `Battery: <volts> V` to a tenth, white, centered. `-` erases it, erasing nothing draws nothing. The timer and voltage each keep to their own place.
- CODE: the error code's name at half size, centered under "DEVICE ERROR", and under it the state it happened in at a third, both black. Every name with every state the MCU sends stays in the blank area of `abort.jpg`, between "DEVICE ERROR" and the drawing (measured on both sides' images). A redraw restores the image under the old one, and IMG removes it. No name or no state -> DRAW. A state too long to draw whole -> DRAW, not drawn.
- Text: clipped to the screen. Text longer than 31 characters (MAX_TEXT_CHARS), or a voltage too long to draw whole -> DRAW, not drawn. Shrunk text is each block of the full-size glyph's pixels averaged, its width the full size's share rounded up. A shrink under 1 -> DRAW, and text or a glyph at no size is never measured or drawn. Characters outside the font -> `?`. Blending mixes each channel by coverage. The font has every printable ASCII glyph.
- The real images, both sides' (`src/images/` for the screen facing the buttons, `src/images/noButtonSide/` for the other): each is a baseline JPEG under 1 MB that draws. Each is 1024x600, so it draws without scaling.

### t0_drivers/test_02_audio (31)
- Before init(), play -> AUDIO, the rest do nothing.
- init(): I2S at 22.05 kHz mono with an 8 x 1023 frame DMA buffer (371 ms), `auto_clear`, the board's pins. Starts running on a buffer of silence. The ES8311 and its amplifier at full volume. Any part failing -> AUDIO, and every prompt then fails.
- AUD: opens `audio/FILE`, gives one play's length in ms. Starts at once, loops with its silence between plays. Repeat 0 -> back to back. A long silence (up to 10 minutes) counted in samples. Stereo and other rates set I2S and the codec only when they change. A new prompt cuts in at once with none of the last left. The same prompt again starts over. Missing, or a file name too long for the path -> NOFILE, silence.
- .wav forms: every form the prompts can take plays (extensible format, longer fmt chunks, a LIST chunk). LIST and id3 chunks after the samples, as Audacity writes them, aren't played. A data size past the file's end or a part frame -> only whole frames there. The samples are looked for up to the 16th chunk, none by then -> AUDIO. A chunk size fseek() can't skip (past INT32_MAX) -> AUDIO. What the codec can't play -> AUDIO, silence. Not a .wav -> AUDIO.
- Failures: a rate refused -> AUDIO, set again next time. I2S not starting -> AUDIO. A read failing while starting -> AUDIO, silence. A read failing while playing -> stopped for silence, and so does an I2S write failing.
- AUDSTOP: silence at once, none of the prompt left in the buffer, the file closed. Nothing playing -> nothing.
- Keeping up: refilling within the buffer's time never lets it run dry (22.05 kHz up to 330 ms between refills, 44.1 kHz up to 150 ms). Slower than the buffer's time (186 ms at 44.1 kHz) -> gaps.
- The real prompts (`src/audio/`): all nine play and give their length. 22.05 kHz mono. `alignment.wav` -> 3846 ms.

### t1_protocol/test_03_bus (53), [SCREEN_PROTOCOL.md](../../../SCREEN_PROTOCOL.md)
- init(): UART1, 115200 8N1, no flow control, a 2048-byte receive buffer, no transmit buffer, TX GPIO27, RX GPIO26, no DE pin. Each UART call failing -> its error, logged. Without the UART -> nothing read or sent. A reply the UART doesn't take -> logged, and sent again from the last reply when the MCU retries.
- The protocol doc's example frames -> the replies it shows (and this suite's checksums match the doc's). The doc's `OK,6840` is only an example: the real `alignment.wav` -> `OK,3846`.
- Replies: this screen's address, the SEQ, the status, an uppercase checksum, for every SEQ 0-255.
- PING -> OK. IMG -> OK once drawn, NOFILE, DRAW, no SD card -> NOFILE. CLR -> OK, black.
- TMR: whole seconds up to 4294967295, leading zeros allowed. Too big, signed, spaces, decimals, hex, empty -> BADCMD.
- VLT: volts and `-`. 1000 or more either way, NaN, infinity, trailing text, empty -> BADCMD.
- CODE -> OK, the error code and its state drawn. An empty, too long, lowercase, spaced, punctuated, or non-ASCII name or state -> BADCMD, nothing drawn.
- AUD -> `OK,<length ms>`, up to 600000 ms of silence. NOFILE, AUDIO. A bad repeat -> BADCMD. AUDSTOP -> OK, with or without a prompt playing.
- Wrong number of arguments, unknown or lowercase commands, more arguments than any command takes -> BADCMD. File names that could leave the folder (`..`, a leading `.`, `/`, `\`, empty) or are 64 characters -> BADCMD, the card never touched. 63 characters -> looked for. No argument at all (a null) is never a file name or code.
- Ignored with no reply, running nothing: replies (this screen's own echo), no direction, no checksum or one of the wrong length, a wrong or non-hex checksum, the other screen's address, address 0 or 10, a SEQ past 255 or not a number, no command, empty lines. Each logs why, except the other screen's frames and replies. A leading zero on the address still runs.
- Lines: `\r` ignored anywhere. A frame split across passes runs once whole. 40 frames at once -> 40 replies in order. Up to 96 characters read, longer dropped, and the next line read from its start. The checksum counts no more than 96. One pass reads no more than the UART's buffers hold (the driver's 2048 bytes and the FIFO's 128), and the rest waits for the next pass.
- Repeated SEQ: the same SEQ and command -> the same reply again without running it (an IMG not redrawn, a prompt not restarted), ERR replies too. A new SEQ runs it again, across 255 to 0. The same SEQ with another command runs it (an MCU restart). Only the last command is resent. Ignored frames in between don't forget it. The first command after power-up runs whatever its SEQ.
- Logs: each command and its reply.
- RS485 echo (RS485_ECHO, the `*_echo` builds): off in the native build, as in `screen1` and `screen2`, and said at init when on. Each line received is printed before it runs, the reply unchanged. Ignored lines printed too. Unprintable bytes as `\xNN`, a backslash as `\\`. Bytes with no line end printed once a burst ends, and once only. A run longer than ECHO_BYTES in pieces. An empty line printed, and the next line whole. `_escape()` refuses text it doesn't fit in, or none. An overrun echo buffer (can't happen) -> dropped, logged, and the echo carries on.

### t2_system/test_04_main (7), with the real board.cpp
- Startup: mounts the card, starts the display (the LCD, then the backlight once the screen is black), audio (the codec's I2C), and bus in order, then "Ready", with no errors.
- Each pass reads the bus, tops up the audio, and waits one tick. Pings waiting from boot are answered on the first pass.
- Any part failing leaves the rest answering: no SD card -> IMG and AUD NOFILE. No DSI bus -> IMG DRAW. No I2C to the codec -> AUD AUDIO. No RS485 -> logged, the loop and audio still run.
- A session like the MCU's with the real files: a prompt on loop, a new image every 300 ms taking 100 ms each, the timer each second, within the card's 4 open files. Every reply OK, and the 22.05 kHz prompts never run dry.
- Every image and prompt the MCU's firmware names (`STM32 Code/src/`) is on the card, spelled exactly the same, and works when commanded.
