# HeartBridge beta device: smart screen firmware

Firmware for the two Waveshare ESP32-P4-WIFI6-Touch-LCD-7B screens (7", 1024x600). Each screen shows the images and plays the audio prompts that the main board's MCU commands over RS485, and replies to each command. This is the screen side of [SCREEN_PROTOCOL.md](../SCREEN_PROTOCOL.md). The MCU side is `STM32 Code/src/screens.cpp`.

It's ESP-IDF 6.1, built with PlatformIO through pioarduino's ESP32 platform. ESP-IDF has the drivers for the P4's MIPI-DSI LCD, its hardware JPEG decoder, I2S and SDMMC, and Waveshare's demos for this board are ESP-IDF. Two components come from Espressif's registry (`src/idf_component.yml`): the EK79007 panel driver and `esp_codec_dev` for the ES8311 codec.

The pins and bring-up (`src/board.cpp`) follow Waveshare's board support package for this board (`waveshare/esp32_p4_wifi6_touch_lcd_7b` 3.0.2). The package itself isn't used: it builds LVGL, and LVGL's adapter adds a compiler flag with the project's path in it, which breaks on the spaces in this project's path.

## Build and flash

```
pio run                         # build both screens' firmware
pio run -e screen1 -t upload    # flash the screen at address 1
pio run -e screen2 -t upload    # flash the screen at address 2
pio device monitor              # console (log of each command), 115200 baud
pio run -e screen1_echo -t upload    # screen 1, also printing every byte received on RS485 (see below)
pio test -e native              # the unit tests, on this computer (no board)
```

Flash and watch the console over the board's USB-C port marked "USB to UART" (its CH343 USB-serial chip, a CH343 COM port in Device Manager), not the other USB-C ("USB1.1 FS", the ESP32-P4's own USB). The CH343's DTR and RTS lines reset the board into download mode for each upload (through U7 to GPIO35 and EN), so no buttons are needed. If an upload can't connect, hold BOOT while unplugging and replugging the cable, then release it and upload again. The first build downloads ESP-IDF and the components in `src/idf_component.yml` and takes several minutes.

- **No spaces in paths.** ESP-IDF can't build from a path with spaces. `platformio.ini` keeps the ESP-IDF packages and build output in `C:/pio-esp` (`packages_dir`, `build_dir`). Change both to another folder without spaces if you like, or delete them on a machine where neither this project's path nor the PlatformIO folder has spaces. This project's own path has spaces, so `sdkconfig.defaults` turns off `CONFIG_COMPILER_HIDE_PATHS_MACROS`, whose compiler flags break on them.
- **Smart App Control:** where Windows blocks `pio.exe`, run PlatformIO through its Python instead: `& "$env:USERPROFILE\.platformio\penv\Scripts\python.exe" -m platformio run`. It also blocks `esptool.exe`, which builds the `.bin` files and flashes them, so `scripts/use_python_esptool.py` runs esptool as a Python module instead. The compiler itself runs fine.
- **Chip revision.** The build is for ESP32-P4 silicon rev 3.x (`board = esp32-p4_r3`). esptool prints the chip's revision when it flashes. If the board has an older chip (rev 1.x), set `board = esp32-p4` in `platformio.ini`, delete `sdkconfig.screen1` and `sdkconfig.screen2`, and rebuild.
- **Settings** are in `sdkconfig.defaults`. PlatformIO makes `sdkconfig.screen1` and `sdkconfig.screen2` from it on the first build. After changing `sdkconfig.defaults` or `board`, delete those two files and clean (`pio run -t clean`): otherwise the change doesn't apply, or the build links with a stale linker script.

## Setting the screen's address

Each screen answers to address 1 or 2, set when its firmware is built: the `screen1` environment builds `-D SCREEN_ADDRESS=1`, and `screen2` builds `-D SCREEN_ADDRESS=2` (`platformio.ini`). Flash one screen with `-e screen1` and the other with `-e screen2`. The console prints the address at startup. The build fails if `SCREEN_ADDRESS` isn't 1 or 2.

## SD card

Format a microSD card as FAT32 and copy one side's images and `src/audio/` onto it, so the card has:

```
images/StartUp.jpg, abort.jpg, ...
audio/startup.wav, abort.wav, ...
```

The two screens show different images under the same names, because the device faces two ways: the buttons face one user and not the other. The card for the screen facing the buttons gets `src/images/*.jpg`; the other screen's card gets `src/images/noButtonSide/*.jpg`, copied into its `images/` folder. Both get the same `src/audio/`. The MCU names each file (`STM32 Code/src/HMI.h`), so names must match exactly. The real-hardware test `test_11_sd_files` checks a card against these folders and says which side it's for.

- **Images:** baseline (not progressive) JPEG, 1024x600. Other sizes are scaled to the screen, more slowly. Files up to 1 MB.
- **Audio:** `.wav`, 16-bit PCM, mono or stereo, 8 to 48 kHz. The prompts are 22.05 kHz mono. The ES8311 driver only clocks the standard rates (8, 11.025, 12, 16, 22.05, 24, 32, 44.1, 48 kHz): any other -> `AUDIO`.

The card is mounted once at startup. Without one, every `IMG` fails with `ERR,NOFILE`, which the MCU treats as fatal.

## Wiring

The screen's RS485 terminal (A, B, GND) goes to the main board's J15 or J16. The board's transceiver switches direction by itself, on UART1: TX GPIO27, RX GPIO26 (from Waveshare's RS485 example for this board). The board has its own 120 Ohm terminator. With both screens on a Y-split, only the two ends of the bus should be terminated, see [SCREEN_PROTOCOL.md](../SCREEN_PROTOCOL.md).

## Unit tests

`tests/native/` runs the firmware on this computer against fake ESP-IDF drivers: the board's bring-up against Waveshare's board support package, every command, the protocol's framing and repeated SEQs, the audio sample for sample, and the real images and prompts. They need a host GCC (MinGW-w64 on Windows), not ESP-IDF. See [tests/native/README.md](tests/native/README.md).

## Real-hardware tests

`tests/real_hw/` runs on one screen board, flashed through its "USB to UART" port by `tests/host/run_bench.py`: the chip (tier 0), the board's own SD card, codec, LCD, JPEG decoding and RS485 transceiver (tier 1), then its speaker and its RS485 link (tier 2). See [tests/README_TESTING.md](tests/README_TESTING.md).

```
python tests/host/run_bench.py --list       # the tests, and what each needs plugged in
python tests/host/run_bench.py --tier 1     # every tier 1 test
```

## Testing a screen on its own

`scripts/screen_test.py` plays the MCU's part from a PC through a USB-RS485 adapter wired to the screen's A, B and GND. It needs `pip install pyserial`.

```
python scripts/screen_test.py COM5 PING                     # one command, prints the reply
python scripts/screen_test.py COM5 IMG StartUp.jpg
python scripts/screen_test.py COM5 AUD alignment.wav 1000
python scripts/screen_test.py COM5 --address 2 PING         # the screen at address 2
python scripts/screen_test.py COM5                          # type commands, one per line
python scripts/screen_test.py COM5 --selftest               # every command, checking each reply
```

`--selftest` shows every image, the timer, voltage and error code, plays every prompt, and checks the errors (`NOFILE`, `BADCMD`), the frames a screen must ignore, a repeated SEQ, each prompt's reported length against the `.wav` on the PC, and that every reply comes within the MCU's 500 ms. Watch and listen to the screen while it runs: it can't see the colors or hear the speaker.

## Seeing what arrives on RS485

The `screen1_echo` and `screen2_echo` builds are `screen1` and `screen2` with `RS485_ECHO` on (`src/config.h`). The console also shows every byte the screen receives on the bus, before the screen handles it, so the bus can be checked with `pio device monitor -b 115200`. They answer the MCU as usual. Their first build compiles ESP-IDF again for the new environment.

```
I (1821) bus: RS485 echo on: every byte received is printed, as "RX: ..."
I (5310) bus: RX: >1,7,PING*16                   a line, without its "\n"
I (5311) bus: PING: OK                           what the screen did with it, as in every build
I (5820) bus: RX: <2,8,OK*0E                     lines the screen ignores are printed too
I (6100) bus: RX (no line end yet): \x8F\xE3     bytes with no "\n", once a burst ends
```

- Unprintable bytes show as `\xNN`, a backslash as `\\`. A run of more than 128 bytes without a `\n` is printed in pieces.
- Nothing after `RS485 echo on` while the MCU is sending: nothing reaches this screen's receiver.
- `\xNN` garbage: bytes arrive but don't decode, as with A and B swapped.
- The screen doesn't hear its own replies (its transceiver's receiver is off while it sends, see `test_17_rs485_uart`), so only what other nodes send is printed.

## Layout

| File | What it does |
|---|---|
| `src/main.cpp` | Startup (SD card, LCD, audio, RS485), then the main loop: each pass reads commands and tops up the audio. No tasks of its own. |
| `src/board.*` | The board's pins, and starting its SD card, LCD (EK79007 over MIPI-DSI, backlight PWM) and I2C, as in Waveshare's board support package. |
| `src/bus.*` | The protocol: reads frames, checks checksum and address, runs the command, replies. Resends the last reply for a repeated SEQ. |
| `src/display.*` | `IMG` (hardware JPEG decoder), `CLR`, and the `TMR` and `VLT` text, drawn into the panel's frame buffer. |
| `src/audio.*` | `.wav` playback on loop with the silence between plays, through the ES8311 codec and the NS4150B amplifier. |
| `src/font.h` | The text's glyphs, generated by `scripts/make_font.py` from Noto Sans Bold (SIL Open Font License) at 75 px, the Pi's 1/8 of the screen height. |
| `src/status.h` | The error each command can reply with. |
| `src/config.h` | The address check and the RS485 pins. |
| `tests/native/` | Unit tests on this computer, see above. |
| `scripts/screen_test.py` | Tests a screen from a PC, see above. |
| `scripts/make_font.py` | Makes `src/font.h`. |
| `scripts/use_python_esptool.py` | Runs esptool through Python where Smart App Control blocks `esptool.exe`. |

## How it behaves

- **Replies.** Every command addressed to this screen gets one reply, once it has finished: after `IMG`, once the image is on the screen. A frame with a bad checksum, for the other address, or that doesn't parse gets none. A command that parses but is wrong (unknown, wrong arguments) gets `ERR,BADCMD`.
- **Repeated SEQ.** If the same SEQ comes again with the same command, the screen resends its last reply without running the command again. A different command with the same SEQ runs, so an MCU that restarted and counts SEQ from the start again isn't answered with an old reply.
- **Timer, voltage and error code.** The text is drawn over the image (`TMR`, black, bottom-right; `CODE`, black, the error at half size and its state at a third, centered under `abort.jpg`'s "DEVICE ERROR") or the black screen (`VLT`, white, centered). Each redraw first copies back what was under its last text. `IMG` and `CLR` remove them all.
- **Audio.** `AUD` starts the prompt at once (the whole I2S buffer is filled before it starts) and replies with one play's length in ms. Looping and the silence between plays are counted in samples. The main loop refills the buffer, which holds 371 ms of the 22.05 kHz prompts (186 ms at 44.1 kHz), enough to cover an `IMG`.

## Checked on the hardware

These come from the bench logs (`tests/host/results/logs/` here and in `STM32 Code`), up to 2026-12-14, before later changes to the firmware:

- **RS485 pins** (GPIO27 TX, GPIO26 RX): checked. They came from the documentation for Waveshare's RS485 example, not from the schematic. Both screens answered the MCU's startup pings in the main board's `test_25_full_startup` (2026-12-14), and `test_17_rs485_uart` passed (2026-12-11).
- **Colors:** checked. `test_15_lcd` showed red, green and blue the right way round, and the operator confirmed in `test_16_images` that the images had natural colors (2026-12-11). That checks the JPEG decoder's RGB565 byte order (`JPEG_DEC_RGB_ELEMENT_ORDER_BGR` in `display.cpp`). If red and blue are ever swapped, change it to `..._RGB`.
- **Image speed:** each image took 34 to 76 ms to show in `test_16_images`, well within the MCU's 500 ms reply timeout.
- **Volume:** `VOLUME_DB` in `audio.cpp` is full scale, like the Pi. `test_20_speaker` passed with the operator confirming the prompts were clear and loud enough (2026-12-11). The prompts were re-recorded louder on 2026-12-16, so run `test_20_speaker` again with them. If they distort, turn `VOLUME_DB` down.

## Not checked on the hardware yet

- **Audio while images change:** that a prompt doesn't stutter while `IMG` draws. `scripts/screen_test.py --selftest` covers it, and so does the device in use.
- **Boot time:** the MCU pings the screens for up to 10 s at startup (`BOOT_TIMEOUT_MS` in `screens.cpp`). In `test_25` the screens were already up. Check from cold, with both powered together, using the console's timestamps up to the "Ready" line.
- **`test_21_rs485`**, the screen's own test of the bus to another node, has no recorded run.
