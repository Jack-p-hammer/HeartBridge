# Screen protocol (MCU to smart screens, RS485)

The main board's STM32 (`STM32 Code/src/screens.cpp`) commands the two Waveshare ESP32-P4 7" smart screens (`Smart Screen Code/`). The images and audio prompts live on each screen's microSD card. The MCU only says what to show and play, and each screen replies with whether that worked. This is how the MCU gets the same error codes the Pi got from pygame, such as an image that won't draw.

The two sides are separate firmware projects with no shared code, so this file is the agreement between them. Change it together with `screens.cpp` (MCU), `bus.cpp` (screens), and both sides' tests.

## Link

- **Bus:** one half-duplex RS485 pair. The main board's THVD1439 is Y-split to both screens (J15, J16). The MCU drives its DE from USART2's hardware DE (PD4). Until then the main board's R20 holds DE high, so it drives the bus. The screens' transceivers switch direction by themselves.
- **UART:** 115200 baud, 8N1.
- **Who talks:** the MCU is the only master. A screen only transmits to reply to a command addressed to it, so the two screens never talk over each other. The MCU waits for each reply (or its timeout) before sending the next command.
- **Termination:** each screen has its own 120 Ohm terminator, and the screens are the two ends of the bus. So the main board's R27 (120 Ohm across A-B, at the Y-split) is left unfitted. See [PINOUT.md](STM32%20Code/PINOUT.md). Both screens must be plugged in whenever the bus is used, in tests too: with one unplugged, the bus has only one terminator.

## Frames

Each frame is one line of printable ASCII, so it can be read on a serial monitor or a logic analyzer. Fields are separated by commas:

```
command:  >A,SEQ,CMD[,ARG...]*CK\n
reply:    <A,SEQ,STATUS[,VALUE...]*CK\n
```

| Field | Meaning |
|---|---|
| `>` / `<` | Direction: `>` from the MCU, `<` from a screen. |
| `A` | The screen's address: `1` or `2`. A reply carries the address of the screen sending it. Set each screen's address in its firmware (see `Smart Screen Code`). |
| `SEQ` | 0-255, counted up by the MCU for each new command. A reply echoes it, so a late reply to an earlier command is ignored. A retry keeps the same `SEQ`. |
| `CMD` | The command, see below. |
| `STATUS` | `OK` or `ERR`. After `ERR`, the next field is the reason, see below. |
| `CK` | Two uppercase hex digits: the XOR of every byte after the `>`/`<` and before the `*`. |

- Lines end in `\n`. A screen ignores `\r`.
- A frame is at most 96 characters before its `\n` (`LINE_CHARS`, `Smart Screen Code/src/bus.cpp`). A screen ignores a longer line whole. The MCU's frames are at most 72.
- A screen ignores any line that isn't for its address, has a bad checksum, or doesn't parse. It sends no reply to these. The MCU then times out and retries.
- If a screen gets the same `SEQ` and the same command twice in a row, the MCU missed the first reply. The screen sends the same reply again, without running the command again. The command must match too, so a restarted MCU counting `SEQ` up from the start doesn't get an old reply.
- File names are relative to the SD card's `images/` and `audio/` folders. They have no commas, `*` or spaces. A screen takes a name of 1 to 63 characters that doesn't start with `.` and has no `/` or `\`, so it can't leave its folder. Anything else is `ERR,BADCMD`.
- A command has at most 4 arguments. More is `ERR,BADCMD`.

## Commands

| Command | Arguments | What the screen does | Reply |
|---|---|---|---|
| `PING` | none | Nothing. Used at startup to find each screen. | `OK` |
| `IMG` | `FILE` (e.g. `StartUp.jpg`) | Draws `images/FILE` fullscreen, scaled to the screen. This clears any text drawn over the last image. | `OK` once drawn. `ERR,NOFILE` if the file isn't there. `ERR,DRAW` if it won't decode or draw. |
| `CLR` | none | Fills the screen with black. This clears the image and any text. | `OK`, or `ERR,DRAW` |
| `TMR` | `SECONDS` (whole seconds, 0 to 4294967295) | Draws the CPR timer in the bottom-right corner over the current image: `MM:SS`, or `H:MM:SS` past an hour. Black text about 1/8 of the screen's height, inset 1/30 of the height from the corner. The image is restored under the old text. | `OK`, or `ERR,DRAW` |
| `VLT` | `VOLTS` (e.g. `24.3`, strictly between -1000 and 1000), or `-` | Draws `Battery: 24.3 V` in white in the middle of the black screen (`CLR`). `-` erases it. | `OK`, or `ERR,DRAW` |
| `CODE` | `NAME` (e.g. `MOTOR_NO_REPLY`) and `STATE` (e.g. `ZEROING`), each 1 to 24 of `A-Z`, `0-9` and `_` | Draws the name of the error that caused an abort over `abort.jpg`, in black at half the timer's size, centered under the image's "DEVICE ERROR". Under it goes `in STATE`, the state machine's state when it happened, at a third of the timer's size. | `OK`, or `ERR,DRAW` |
| `AUD` | `FILE`, `REPEAT_MS` (0 to 600000, 10 minutes) | Plays `audio/FILE` on loop from the start (even if it was already playing), with `REPEAT_MS` of silence between repeats. `0` means no gap. | `OK,LENGTH_MS`, the length of one play of the file without the gap. `ERR,NOFILE` or `ERR,AUDIO`. |
| `AUDSTOP` | none | Stops the audio prompt. | `OK` |

A reply comes once the command has finished: after `IMG` it comes once the image is on the screen. An unknown command, the wrong number of arguments, or an argument outside its limits above gets the reply `ERR,BADCMD`.

## Timing and errors (MCU side)

- The MCU waits up to 500 ms (`REPLY_TIMEOUT_MS`, `screens.cpp`) for a reply, then sends the command again, up to 3 times in all (`SEND_ATTEMPTS`). So a screen that stops answering is reported about 1.5 s after the first try.
- The MCU queues up to 16 commands (`QUEUE_LENGTH`) and sends them one at a time. A command for both screens takes two places.
- `audio_finished()` times each prompt from the `LENGTH_MS` the screens reply with, the same way the Pi timed it from the `.wav` file's length.
- What the state machine sees (`HMI::check_screens()`, every tick):
  - `ERR,NOFILE` to `IMG` is `ERROR_UNKNOWN_IMAGE`, which is fatal, as on the Pi.
  - Every other failure aborts:
    - No valid reply after every attempt: `ERROR_SCREEN1_NO_REPLY` or `ERROR_SCREEN2_NO_REPLY`.
    - `ERR,BADCMD`: `ERROR_SCREEN_BAD_COMMAND`.
    - Any other `ERR` to `AUD` or `AUDSTOP`: `ERROR_SCREEN_AUDIO_FAILED`. To anything else: `ERROR_SCREEN_DRAW_FAILED`.
    - The command queue overflowing: `ERROR_SCREEN_QUEUE_FULL`.
- At startup, `HMI::init_HMI()` pings both screens until they answer or 10 s (`BOOT_TIMEOUT_MS`) passes, since the screens take longer to boot than the MCU.

## Example

The MCU shows an image on both screens, then starts a prompt on screen 1. The prompt's length (6840 ms) is only an example.

```
>1,7,IMG,alignment.jpg*45
<1,7,OK*02
>2,8,IMG,alignment.jpg*49
<2,8,OK*0E
>1,9,AUD,alignment.wav,1000*68
<1,9,OK,6840*2A
```
