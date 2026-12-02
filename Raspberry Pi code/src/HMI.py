# hmi.py
"""Human-Machine Interface (HMI): screen, audio prompts, buttons/LEDs, and alignment lasers."""
# External imports
import pigpio
import os
import sys
from pathlib import Path
import pygame
import logging
import time
from enum import Enum

# Internal imports
from Enums.error_codes import ErrorCode

# TODO: match GPIO pin numbers to the hardware hat
# Button inputs, active low
NEXT_BTN_PIN = 23
PAUSE_BTN_PIN = 25
# Button LED outputs, which also enable their buttons
NEXT_ENABLE_PIN = 24
PAUSE_ENABLE_PIN = 26

# Laser PWM output
LASER_PIN = 12
LASER_PWM_SCALE: int = 1000000  # pigpio hardware_PWM() duty cycle for 100%
LASER_PWM_FREQUENCY:int = 25000  # Hz
LASER_PWM_DUTY_CYCLE: float = 1  # Fraction on, 0 to 1 (fully on for now)

# Shared lockout: after an accepted button event, ignore both buttons for this long
BUTTON_TIMEOUT_SEC: float = 1.0

# Default audio repeat delay for prompts that don't have a specific one
DEFAULT_AUDIO_REPEAT_DELAY: float = 1.0

# The prompt .wav files end in silence, so audio_finished() reports a prompt finished this long before its file ends.
# Measured below -50 dBFS (2026-11-18): 0.85 to 0.89 s for most prompts, so this is the shortest waited-on one
# (unfoldExpose.wav, 0.846 s) rounded down. Exceptions: kneelFailure.wav has only 0.32 s (not waited on, so it'd be
# reported ~0.53 s early) and compressionsPrep.wav is silent throughout. Re-measure if the audio files change
AUDIO_TRAILING_SILENCE_SEC: float = 0.84

# Image and audio folders, next to this file
IMAGES = Path(__file__).resolve().parent / "Images"
AUDIO = Path(__file__).resolve().parent / "Audio"


class Image(Enum):
    # Values are the image file paths
    STARTUP = IMAGES / "StartUp.jpg"          
    # 4-frame unfold animation, cycled by main.py
    UNFOLD_1 = IMAGES / "unfold_1.jpg"
    UNFOLD_2 = IMAGES / "unfold_2.jpg"
    UNFOLD_3 = IMAGES / "unfold_3.jpg"
    UNFOLD_4 = IMAGES / "unfold_4.jpg"
    CUT_CLOTHES = IMAGES / "cutClothing.jpg"
    ALIGNMENT = IMAGES / "alignment.jpg"
    KNEELING = IMAGES / "zeroingPrep.jpg"
    ZEROING = IMAGES / "zeroing.jpg"          
    COMPRESSION_PREP = IMAGES / "compressionsConfirm.jpg"
    COMPRESSION = IMAGES / "compressions.jpg"
    PAUSE = IMAGES / "paused.jpg"
    ABORT = IMAGES / "abort.jpg"
    KNEEL_FAILURE = IMAGES / "kneelFailure.jpg"


class AudioPrompt(Enum):
    # Values are the audio file paths; an empty string (not an empty Path, which is ".") means no audio
    STARTUP = AUDIO / "startup.wav"
    UNFOLD = AUDIO / "unfoldExpose.wav"
    CUT_CLOTHES = AUDIO / "cutClothing.wav"
    ALIGNMENT = AUDIO / "alignment.wav"
    KNEELING = AUDIO / "zeroingPrep.wav"
    ZEROING = AUDIO / "zeroing.wav"
    COMPRESSION_PREP = AUDIO / "compressionsPrep.wav"
    COMPRESSION = AUDIO / "compressions.wav"
    PAUSE = AUDIO / "paused.wav"  
    ABORT = AUDIO / "abort.wav"   
    KNEEL_FAILURE = AUDIO / "kneelFailure.wav"   


# Shared instances. _pi is created by init_Pi() and shared with the other modules through get_pi()
_screen: pygame.Surface
_pi: pigpio.pi

# Audio prompt playback state
_audio_channel: pygame.mixer.Channel
_audio_cache: dict = {}       # AudioPrompt -> loaded pygame.mixer.Sound
_audio_start_time: float = 0.0    # time.monotonic() when current audio loop started
_audio_length: float = 0.0    # length in seconds of the currently playing prompt

# Button state. Each reader remembers whether its button(s) were held on its last read
_last_press_time: float = 0.0   # time.monotonic() of the last accepted button event (starts the shared lockout)
_next_held: bool = False        # Next button was held on the last next_button_pressed() read
_pause_held: bool = False       # Pause button was held on the last pause_button_pressed() read
_both_held: bool = False        # Both buttons were held on the last both_buttons_pressed() read

# CPR timer overlay state
_background: pygame.Surface | None = None   # scaled copy of the current image, used to erase old timer text
_timer_font: pygame.font.Font
_timer_rect: pygame.Rect | None = None      # screen area covered by the last drawn timer
TIMER_COLOR: tuple[int, int, int] = (0, 0, 0)   # black, to match the text in the images

# Battery voltage overlay state, drawn on the black screen (clear_screen())
_voltage_rect: pygame.Rect | None = None    # screen area covered by the last drawn voltage, None if not shown
VOLTAGE_COLOR: tuple[int, int, int] = (255, 255, 255)   # white, to show on the black screen

def init_Pi() -> ErrorCode:
    """Connect to the pigpio daemon and store the shared instance (see get_pi()).

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_INIT_FAILURE if failed
    """
    global _pi
    logging.debug("Initializing pigpio...")
    
    # The pigpio daemon must already be running (sudo pigpiod)
    _pi = pigpio.pi()
    if not _pi.connected:
        logging.error("Failed to connect to pigpio daemon")
        return ErrorCode.ERROR_INIT_FAILURE
    
    return ErrorCode.NORMAL_OPERATION


def get_pi():
    """Return the shared pigpio instance created by init_Pi()."""
    global _pi
    return _pi


def _use_local_display() -> None:
    """Point pygame at the Pi's own desktop when launched without one (e.g. over SSH).

    A terminal on the Pi's desktop already sets these, so they are only filled in when missing.
    XDG_RUNTIME_DIR also lets the audio mixer reach the desktop's sound server.
    """
    # Written as != so Pylance skips the Linux-only os.getuid() below when checking on Windows
    if sys.platform != "linux":
        return
    if os.environ.get("WAYLAND_DISPLAY") or os.environ.get("DISPLAY"):
        return
    logging.debug("No display set, defaulting to the Pi's local desktop")
    os.environ.setdefault("XDG_RUNTIME_DIR", f"/run/user/{os.getuid()}")
    os.environ["WAYLAND_DISPLAY"] = "wayland-0"
    os.environ["DISPLAY"] = ":0"    # X11 fallback (older desktops / Xwayland)


def _prefer_wayland_display() -> None:
    """Use pygame's native Wayland video driver on a Wayland desktop (the Pi's), falling back to X11.

    pygame otherwise picks X11 (Xwayland on the Pi), where the mouse cursor stays visible even when hidden.
    Skipped when SDL_VIDEODRIVER is already set, so a driver can still be forced from the environment.
    """
    if sys.platform != "linux":
        return
    if not os.environ.get("WAYLAND_DISPLAY") or "SDL_VIDEODRIVER" in os.environ:
        return
    os.environ["SDL_VIDEODRIVER"] = "wayland"
    try:
        pygame.display.init()
    except Exception as e:
        # e.g. pygame built without Wayland support; pygame.init() then uses its default (X11)
        logging.warning(f"Wayland video driver unavailable, falling back to X11: {e}")
        del os.environ["SDL_VIDEODRIVER"]


def init_HMI(pi_instance: pigpio.pi) -> ErrorCode:
    """Initialize screens, audio, lasers, and buttons.

    Args:
        pi_instance: the shared pigpio.pi() instance from init_Pi()

    Returns:
        ErrorCode: NORMAL_OPERATION if successful; ERROR_PYGAME_INIT_FAILURE, ERROR_INIT_FAILURE or
            ERROR_PI_DAEMON_FAILURE if failed
    """
    global _screen, _pi, _audio_channel, _timer_font
    logging.debug("Initializing HMI...")
    
    _pi = pi_instance

    try:
        _use_local_display()
        _prefer_wayland_display()
        pygame.init()
        pygame.mixer.init(frequency=44100, channels=1, buffer=2048)
        # Dedicated channel for audio prompts
        _audio_channel = pygame.mixer.Channel(0)
    except Exception as e:
        logging.error(f"Pygame initialization failed: {e}")
        return ErrorCode.ERROR_PYGAME_INIT_FAILURE

    # Fullscreen display
    try:
        info = pygame.display.Info()
        _screen = pygame.display.set_mode(
            (info.current_w, info.current_h),
            pygame.FULLSCREEN
        )
        pygame.display.set_caption("CPR Machine")
        # Timer text scales with the screen, roughly the size of the image text
        _timer_font = pygame.font.Font(None, info.current_h // 8)
    except Exception as e:
        logging.error(f"Display initialization failed: {e}")
        return ErrorCode.ERROR_INIT_FAILURE

    # Kiosk display: no mouse cursor in any state. Both hidden and swapped for a fully transparent 8x8 cursor, in
    # case either is ignored (see also _prefer_wayland_display()). Cosmetic, so a failure is logged, not fatal
    try:
        logging.debug(f"Video driver: {pygame.display.get_driver()}")
        pygame.mouse.set_cursor((8, 8), (0, 0), (0,) * 8, (0,) * 8)
        pygame.mouse.set_visible(False)
    except Exception as e:
        logging.warning(f"Failed to hide the mouse cursor: {e}")

    # GPIO for buttons, LEDs, and lasers
    try:
        # Buttons as inputs with pull-ups (active low)
        _pi.set_mode(NEXT_BTN_PIN,  pigpio.INPUT)
        _pi.set_mode(PAUSE_BTN_PIN, pigpio.INPUT)
        _pi.set_pull_up_down(NEXT_BTN_PIN,  pigpio.PUD_UP)
        _pi.set_pull_up_down(PAUSE_BTN_PIN, pigpio.PUD_UP)

        # LEDs and laser as outputs, pulled down
        for pin in (NEXT_ENABLE_PIN, PAUSE_ENABLE_PIN, LASER_PIN):
            _pi.set_mode(pin, pigpio.OUTPUT)
            _pi.set_pull_up_down(pin, pigpio.PUD_DOWN)
        
    except Exception as e:
        logging.error(f"HMI GPIO initialization failed: {e}")
        return ErrorCode.ERROR_INIT_FAILURE
    
    try:            
        # Laser PWM starts off
        error_num = _pi.hardware_PWM(LASER_PIN, 0, 0*LASER_PWM_SCALE)
        if error_num < 0:
            logging.error(f"Failed to initialize laser PWM: {error_num}")
            return ErrorCode.ERROR_INIT_FAILURE
    except Exception as e:
        logging.error(f"Failed to communicate with pigpio daemon: {e}")
        return ErrorCode.ERROR_PI_DAEMON_FAILURE

    return ErrorCode.NORMAL_OPERATION


def pump_events() -> ErrorCode:
    """Service the pygame event queue. Call once per main loop tick, in every state.

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, WARNING_PYGAME_PUMP_FAILURE if failed
    """
    try:
        pygame.event.pump()
    except Exception as e:
        # Only fails if pygame is uninitialized, i.e. before init_HMI()
        logging.warning(f"Pygame event pump failed: {e}\n\tThis should happen once and only once, before init_HMI() is called.")
        return ErrorCode.WARNING_PYGAME_PUMP_FAILURE
    return ErrorCode.NORMAL_OPERATION


def set_image(image: Image) -> ErrorCode:
    """Show an image fullscreen, replacing any CPR timer or voltage drawn over the last one

    Args:
        image (Image): Image enum for current state
    
    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_UNKNOWN_IMAGE if failed
    """
    global _screen, _background, _timer_rect, _voltage_rect
    try:
        surf = pygame.image.load(image.value)
        surf = pygame.transform.scale(surf, _screen.get_size())
        _screen.blit(surf, (0, 0))
        # Kept so draw_timer() can erase its old text; the new image already covers any drawn text
        _background = surf
        _timer_rect = None
        _voltage_rect = None
        pygame.display.flip()
    except Exception as e:
        logging.error(f"Failed to set image {image.name}: {e}")
        return ErrorCode.ERROR_UNKNOWN_IMAGE
    return ErrorCode.NORMAL_OPERATION


def clear_screen() -> ErrorCode:
    """Fill the screen with black, removing the current image and any CPR timer or voltage drawn over it

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_PYGAME_FAILURE if failed
    """
    global _screen, _background, _timer_rect, _voltage_rect
    try:
        _screen.fill((0, 0, 0))
        # The black fill already covers any drawn text, and there's no image to erase timer text with
        _background = None
        _timer_rect = None
        _voltage_rect = None
        pygame.display.flip()
    except Exception as e:
        logging.error(f"Failed to clear screen: {e}")
        return ErrorCode.ERROR_PYGAME_FAILURE
    return ErrorCode.NORMAL_OPERATION


def draw_voltage(voltage_v: float | None) -> ErrorCode:
    """Draw the battery voltage in the middle of the black screen (clear_screen()), or erase it.
    Only the text's area is updated; still, only redraw when the displayed value changes.
    Old text is erased with black, so use only on the black screen, not over an image.

    Args:
        voltage_v (float | None): Battery voltage to show, in volts, or None to erase it

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_PYGAME_FAILURE if failed
    """
    global _screen, _voltage_rect, _timer_font
    try:
        dirty = _voltage_rect
        if _voltage_rect is not None:
            _screen.fill((0, 0, 0), _voltage_rect)
        _voltage_rect = None

        if voltage_v is not None:
            text_surf = _timer_font.render(f"Battery: {voltage_v:.1f} V", True, VOLTAGE_COLOR)
            new_rect = text_surf.get_rect(center=(_screen.get_width() // 2, _screen.get_height() // 2))
            _screen.blit(text_surf, new_rect)
            dirty = new_rect if dirty is None else new_rect.union(dirty)
            _voltage_rect = new_rect

        if dirty is not None:
            pygame.display.update(dirty)
    except Exception as e:
        logging.error(f"Failed to draw battery voltage: {e}")
        return ErrorCode.ERROR_PYGAME_FAILURE
    return ErrorCode.NORMAL_OPERATION


def stop_audio() -> ErrorCode:
    """Stop the audio prompt that's playing, if any. audio_finished() then reports True

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_PYGAME_FAILURE if failed
    """
    global _audio_channel, _audio_length
    try:
        _audio_channel.stop()
        _audio_length = 0.0
    except Exception as e:
        logging.error(f"Failed to stop audio: {e}")
        return ErrorCode.ERROR_PYGAME_FAILURE
    return ErrorCode.NORMAL_OPERATION


def draw_timer(elapsed_sec: float) -> ErrorCode:
    """Draw elapsed CPR time (MM:SS, or H:MM:SS past an hour) in the bottom right corner over the current image.
    Only that corner is updated; still, only redraw when the displayed second changes.

    Args:
        elapsed_sec (float): Total CPR time to display, in seconds

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_PYGAME_FAILURE if failed
    """
    global _screen, _background, _timer_rect, _timer_font

    total = int(elapsed_sec)
    hours, rem = divmod(total, 3600)
    minutes, seconds = divmod(rem, 60)
    text = f"{hours}:{minutes:02}:{seconds:02}" if hours else f"{minutes:02}:{seconds:02}"

    try:
        text_surf = _timer_font.render(text, True, TIMER_COLOR)
        # Inset from the corner by a fraction of the screen height
        margin = _screen.get_height() // 30
        new_rect = text_surf.get_rect(bottomright=(_screen.get_width() - margin, _screen.get_height() - margin))

        # Erase the previous text by restoring that patch of the image
        dirty = new_rect
        if _timer_rect is not None and _background is not None:
            _screen.blit(_background, _timer_rect, _timer_rect)
            dirty = new_rect.union(_timer_rect)

        _screen.blit(text_surf, new_rect)
        pygame.display.update(dirty)
        _timer_rect = new_rect
    except Exception as e:
        logging.error(f"Failed to draw CPR timer: {e}")
        return ErrorCode.ERROR_PYGAME_FAILURE
    return ErrorCode.NORMAL_OPERATION


def set_audio(prompt: AudioPrompt, repeat_delay: float) -> ErrorCode:
    """Play an audio prompt on loop. Call once on state entry; restarts from the beginning even for the same prompt.

    Args:
        prompt (AudioPrompt): Audio prompt enum for current state
        repeat_delay (float): Silence in seconds between repeats; zero, negative or NaN for none

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_PYGAME_FAILURE if failed
    """
    global _audio_channel, _audio_cache, _audio_start_time, _audio_length

    # No audio (empty path): stop whatever was playing
    if not prompt.value:
        _audio_channel.stop()
        _audio_length = 0.0
        return ErrorCode.NORMAL_OPERATION

    # Load each prompt from disk once
    if prompt not in _audio_cache:
        try:
            _audio_cache[prompt] = pygame.mixer.Sound(str(prompt.value))
        except Exception as e:
            logging.error(f"Failed to load audio prompt {prompt.name}: {e}")
            return ErrorCode.ERROR_PYGAME_FAILURE
    prompt_audio = _audio_cache[prompt]

    # pygame only loops back to back, so loop a copy of the prompt with the delay appended as silence.
    # The cached prompt is never changed
    looped_audio: pygame.mixer.Sound = prompt_audio
    if repeat_delay > 0.0:  # Written so NaN counts as no delay
        try:
            mixer_init = pygame.mixer.get_init()
            if mixer_init is None:
                raise RuntimeError("mixer not initialized")
            frequency, sample_format, channels = mixer_init
            # sample_format is the sample size in bits, negative for signed (32 is float). Signed and float silence
            # is zero bytes; unsigned silence is the midpoint, e.g. 0x80 for 8 bit
            sample_bytes = abs(sample_format) // 8
            if sample_format > 0 and sample_format != 32:
                silent_sample = (1 << (sample_format - 1)).to_bytes(sample_bytes, "little")
            else:
                silent_sample = bytes(sample_bytes)
            silence = silent_sample * (channels * round(repeat_delay * frequency))
            looped_audio = pygame.mixer.Sound(buffer=prompt_audio.get_raw() + silence)
        except Exception as e:
            logging.error(f"Failed to add {repeat_delay} s repeat delay to audio prompt {prompt.name}: {e}")
            return ErrorCode.ERROR_PYGAME_FAILURE

    # Channel.play() always restarts from the beginning, for a new or repeated prompt
    try:
        _audio_channel.play(looped_audio, loops=-1)
        _audio_start_time = time.monotonic()
        _audio_length = prompt_audio.get_length()
    except Exception as e:
        logging.error(f"Failed to play audio prompt {prompt.name}: {e}")
        return ErrorCode.ERROR_PYGAME_FAILURE

    return ErrorCode.NORMAL_OPERATION


def set_image_audio(image: Image, prompt: AudioPrompt, repeat_delay: float = DEFAULT_AUDIO_REPEAT_DELAY) -> ErrorCode:
    """Set both image and audio prompt for current state. Call once on state entry. Audio is skipped if the image fails.

    Args:
        image (Image): Image enum for current state
        prompt (AudioPrompt): Audio prompt enum for current state
        repeat_delay (float): Silence in seconds between repeats (see set_audio())

    
    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_UNKNOWN_IMAGE or ERROR_PYGAME_FAILURE if failed
    """
    error = set_image(image)
    if error != ErrorCode.NORMAL_OPERATION:
        return error
    return set_audio(prompt, repeat_delay)
    


def enable_lasers() -> ErrorCode:
    """Enable alignment lasers (PWM at LASER_PWM_FREQUENCY and LASER_PWM_DUTY_CYCLE)

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_PI_DAEMON_FAILURE if failed
    """
    global _pi

    try:
        error_num = _pi.hardware_PWM(LASER_PIN, LASER_PWM_FREQUENCY, int(LASER_PWM_DUTY_CYCLE * LASER_PWM_SCALE))
        if error_num < 0:
            logging.error(f"Failed to enable lasers: {error_num}")
            return ErrorCode.ERROR_PI_DAEMON_FAILURE
    except Exception as e:
        logging.error(f"Failed to communicate with pigpio daemon: {e}")
        return ErrorCode.ERROR_PI_DAEMON_FAILURE
    return ErrorCode.NORMAL_OPERATION


def disable_lasers() -> ErrorCode:
    """Disable alignment lasers: stop the PWM and drive the laser pin low

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_PI_DAEMON_FAILURE if failed
    """
    global _pi

    try:
        error_num = _pi.hardware_PWM(LASER_PIN, 0, 0*LASER_PWM_SCALE)
        if error_num < 0:
            logging.error(f"Failed to disable lasers: {error_num}")
            return ErrorCode.ERROR_PI_DAEMON_FAILURE
        # Hold the pin low rather than rely on how pigpio leaves it once PWM stops. enable_lasers() restarts PWM
        _pi.set_mode(LASER_PIN, pigpio.OUTPUT)
        _pi.write(LASER_PIN, 0)
    except Exception as e:
        logging.error(f"Failed to communicate with pigpio daemon: {e}")
        return ErrorCode.ERROR_PI_DAEMON_FAILURE
    return ErrorCode.NORMAL_OPERATION


def audio_finished() -> bool:
    """Check if the current prompt's speech has played once, ignoring its file's trailing silence
    (AUDIO_TRAILING_SILENCE_SEC). Only reports elapsed time; playback keeps looping.

    Returns:
        bool: True once the first play's speech has finished, or if no audio is playing (none set or stopped)
    """
    global _audio_start_time, _audio_length

    if _audio_length == 0.0:
        return True
    speech_length: float = max(0.0, _audio_length - AUDIO_TRAILING_SILENCE_SEC)
    return (time.monotonic() - _audio_start_time) >= speech_length


# Each button shares its ground with its LED, so a button only registers while its LED is enabled. Enable a button
# before expecting input from it and disable it otherwise. Disabling also forgets a held press, so it can't trip on
# release later; enabling doesn't (main.py enables every tick).


def enable_next_button() -> ErrorCode:
    """Enable Next button and Next button LED

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_PI_DAEMON_FAILURE if failed
    """
    global _pi

    try:
        _pi.write(NEXT_ENABLE_PIN, 1)
    except Exception as e:
        logging.error(f"Failed to enable Next button: {e}")
        return ErrorCode.ERROR_PI_DAEMON_FAILURE
    return ErrorCode.NORMAL_OPERATION


def disable_next_button() -> ErrorCode:
    """Disable Next button and Next button LED

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_PI_DAEMON_FAILURE if failed
    """
    global _pi, _next_held

    _next_held = False
    try:
        _pi.write(NEXT_ENABLE_PIN, 0)
    except Exception as e:
        logging.error(f"Failed to disable Next button: {e}")
        return ErrorCode.ERROR_PI_DAEMON_FAILURE
    return ErrorCode.NORMAL_OPERATION


def enable_pause_button() -> ErrorCode:
    """Enable Pause button and Pause button LED

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_PI_DAEMON_FAILURE if failed
    """
    global _pi

    try:
        _pi.write(PAUSE_ENABLE_PIN, 1)
    except Exception as e:
        logging.error(f"Failed to enable Pause button: {e}")
        return ErrorCode.ERROR_PI_DAEMON_FAILURE
    return ErrorCode.NORMAL_OPERATION


def disable_pause_button() -> ErrorCode:
    """Disable Pause button and Pause button LED

    Returns:
        ErrorCode: NORMAL_OPERATION if successful, ERROR_PI_DAEMON_FAILURE if failed
    """
    global _pi, _pause_held

    _pause_held = False
    try:
        _pi.write(PAUSE_ENABLE_PIN, 0)
    except Exception as e:
        logging.error(f"Failed to disable Pause button: {e}")
        return ErrorCode.ERROR_PI_DAEMON_FAILURE
    return ErrorCode.NORMAL_OPERATION


def _button_timed_out() -> bool:
    """Check whether the shared button lockout has expired. An accepted event on either button (or both) locks out
    both, which also swallows contact bounce.

    Returns:
        bool: True if button events can be accepted, False if still inside the lockout
    """
    global _last_press_time
    return (time.monotonic() - _last_press_time) >= BUTTON_TIMEOUT_SEC


def _button_released(pin: int, was_held: bool) -> tuple[ErrorCode, bool, bool]:
    """Read a button and check whether it was just released. Non-blocking.

    Args:
        pin (int): GPIO pin of the button, active low
        was_held (bool): Whether the button was held on its previous read

    Returns:
        tuple[ErrorCode, bool, bool]: The error code, whether the button is held now, and whether this read is an
            accepted release (held last read, released now, and outside the lockout)
    """
    global _pi, _last_press_time

    try:
        held = not bool(_pi.read(pin))  # Button is active low, so invert the read value
    except Exception as e:
        logging.error(f"Failed to read button on pin {pin}: {e}")
        # Keep the previous held state, so a read failure doesn't count as a release
        return ErrorCode.ERROR_PI_DAEMON_FAILURE, was_held, False

    released = was_held and not held and _button_timed_out()
    if released:
        _last_press_time = time.monotonic()
    return ErrorCode.NORMAL_OPERATION, held, released


def next_button_pressed() -> tuple[ErrorCode, bool]:
    """Return whether the Next button was just released (trips on release, not press). Non-blocking.

    Returns:
        tuple[ErrorCode, bool]: The error code, and True only on the read where the button is released
    """
    global _next_held

    error, _next_held, released = _button_released(NEXT_BTN_PIN, _next_held)
    return error, released


def pause_button_pressed() -> tuple[ErrorCode, bool]:
    """Return whether the Pause button was just released (trips on release, not press). Non-blocking.

    Returns:
        tuple[ErrorCode, bool]: The error code, and True only on the read where the button is released
    """
    global _pause_held

    error, _pause_held, released = _button_released(PAUSE_BTN_PIN, _pause_held)
    return error, released


def both_buttons_pressed() -> tuple[ErrorCode, bool]:
    """Return whether Next and Pause just became held together. Non-blocking.

    Unlike the single-button readers, trips on press, as soon as both are held. Both buttons must be enabled.
    Trips once per dual hold: one must be let go before it can trip again. Shares the lockout.

    Returns:
        tuple[ErrorCode, bool]: The error code, and True only on the read where both buttons become held
    """
    global _pi, _last_press_time, _both_held

    try:
        # Buttons are active low, so invert the read values
        both_held = not bool(_pi.read(NEXT_BTN_PIN)) and not bool(_pi.read(PAUSE_BTN_PIN))
    except Exception as e:
        logging.error(f"Failed to read buttons for dual press: {e}")
        # Keep the previous held state, so a read failure doesn't count as a new dual press
        return ErrorCode.ERROR_PI_DAEMON_FAILURE, False

    if not both_held:
        _both_held = False
        return ErrorCode.NORMAL_OPERATION, False
    # A dual hold that starts inside the lockout isn't latched, so it trips as soon as the lockout ends
    if _both_held or not _button_timed_out():
        return ErrorCode.NORMAL_OPERATION, False

    _both_held = True
    _last_press_time = time.monotonic()
    return ErrorCode.NORMAL_OPERATION, True
