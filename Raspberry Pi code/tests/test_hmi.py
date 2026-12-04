"""Tests for HMI.py: screen/audio display, button/LED GPIO, and laser control.

Adapted to the real current HMI.py API: init_HMI/pump_events/set_image/
set_audio/set_image_audio, enable/disable_next_button, enable/
disable_pause_button, enable/disable_lasers, next_button_pressed/
pause_button_pressed (each returning an (ErrorCode, bool) tuple), and
audio_finished (elapsed-time based, not pygame.mixer.get_busy()).

One item from the team's test inventory maps onto different behavior than
its original description assumed: "audio_finished handles missing files
gracefully" (expecting a dedicated ERROR_UNKNOWN_AUDIO code). No such code
exists, and audio_finished() returns a plain bool -- it never touches
pygame or loads a file, so it structurally can't fail this way. The intent
is instead covered by set_audio()'s empty-path branch: a state with no
audio configured stops playback and reports NORMAL_OPERATION rather than
erroring, which is what test_set_audio_with_no_prompt_stops_channel checks.
Every real AudioPrompt currently has a file, so that test uses a stand-in
prompt with an empty path (_NO_AUDIO_PROMPT). A genuinely missing
*file* (a real path that doesn't resolve) instead hits set_audio()'s
pygame.mixer.Sound() call and is covered by
test_set_audio_plays_prompt_and_reports_failures, returning the existing
ERROR_PYGAME_FAILURE.

There's also no function that takes a duty cycle argument to accept or
reject arbitrary values -- enable_lasers()/disable_lasers() always read the
LASER_PWM_DUTY_CYCLE module constant. test_laser_pwm_scaling_reflects_duty_
cycle_constant and test_laser_pwm_fails_gracefully_for_out_of_range_duty_
cycle validate the system's behavior around that constant's value by
varying the constant itself (monkeypatching HMI.LASER_PWM_DUTY_CYCLE)
rather than asserting against the one value currently hardcoded in HMI.py:
a valid value (0, 0.25, 0.5, 1.0) is scaled through to hardware_PWM() and
reports NORMAL_OPERATION, an out-of-range one (-0.1, 1.5) is rejected by
real pigpio via a negative return code and reports ERROR_PI_DAEMON_FAILURE.
"""
import types
from typing import cast

import pytest

from Enums.error_codes import ErrorCode


# -------------------- init_Pi --------------------

def test_init_pi_connects_and_shares_instance(hardware):
    import HMI

    assert HMI.init_Pi() == ErrorCode.NORMAL_OPERATION
    assert HMI.get_pi() is hardware.pi


def test_init_pi_fails_when_pigpio_unavailable(hardware):
    hardware.pi.connected = False
    import HMI

    assert HMI.init_Pi() == ErrorCode.ERROR_INIT_FAILURE


# -------------------- init_HMI --------------------

def test_init_hmi_sets_up_display_and_gpio(hardware):
    """Startup should configure the fullscreen display and every GPIO pin."""
    import HMI

    assert HMI.init_HMI(hardware.pi) == ErrorCode.NORMAL_OPERATION

    # Buttons are inputs with pull-ups
    assert hardware.pi.modes[HMI.NEXT_BTN_PIN] == 0   # pigpio.INPUT
    assert hardware.pi.modes[HMI.PAUSE_BTN_PIN] == 0
    assert hardware.pi.pulls[HMI.NEXT_BTN_PIN] == 2   # pigpio.PUD_UP
    assert hardware.pi.pulls[HMI.PAUSE_BTN_PIN] == 2

    # LEDs and the laser pin are outputs, pulled down
    for pin in (HMI.NEXT_ENABLE_PIN, HMI.PAUSE_ENABLE_PIN, HMI.LASER_PIN):
        assert hardware.pi.modes[pin] == 1   # pigpio.OUTPUT
        assert hardware.pi.pulls[pin] == 3   # pigpio.PUD_DOWN

    # Laser PWM starts off
    assert hardware.pi.pwm_calls[-1] == (HMI.LASER_PIN, 0, 0)


def test_init_hmi_fails_when_pygame_init_fails(hardware):
    """A pygame/mixer init failure is treated as the dedicated fatal error."""
    hardware.pygame.init_error = RuntimeError("no audio device")
    import HMI

    assert HMI.init_HMI(hardware.pi) == ErrorCode.ERROR_PYGAME_INIT_FAILURE


def test_init_hmi_fails_when_display_init_fails(hardware):
    """A display setup failure (Info/set_mode/set_caption) is a regular init failure."""
    hardware.pygame.display_error = RuntimeError("no display")
    import HMI

    assert HMI.init_HMI(hardware.pi) == ErrorCode.ERROR_INIT_FAILURE


def test_init_hmi_fails_when_gpio_setup_fails(hardware):
    """A pigpio failure while configuring buttons/LEDs/laser is an init failure."""
    hardware.pi.raise_on_set_mode = RuntimeError("gpio daemon unavailable")
    import HMI

    assert HMI.init_HMI(hardware.pi) == ErrorCode.ERROR_INIT_FAILURE


# -------------------- button / LED helpers --------------------

def test_enable_disable_next_button_writes_expected_pin_states(hardware):
    """Enabling/disabling the Next button should write its LED/button-gate pin."""
    import HMI
    HMI.init_HMI(hardware.pi)

    assert HMI.enable_next_button() == ErrorCode.NORMAL_OPERATION
    assert hardware.pi.writes[-1] == (HMI.NEXT_ENABLE_PIN, 1)

    assert HMI.disable_next_button() == ErrorCode.NORMAL_OPERATION
    assert hardware.pi.writes[-1] == (HMI.NEXT_ENABLE_PIN, 0)


def test_enable_disable_pause_button_writes_expected_pin_states(hardware):
    """Enabling/disabling the Pause button should write its LED/button-gate pin."""
    import HMI
    HMI.init_HMI(hardware.pi)

    assert HMI.enable_pause_button() == ErrorCode.NORMAL_OPERATION
    assert hardware.pi.writes[-1] == (HMI.PAUSE_ENABLE_PIN, 1)

    assert HMI.disable_pause_button() == ErrorCode.NORMAL_OPERATION
    assert hardware.pi.writes[-1] == (HMI.PAUSE_ENABLE_PIN, 0)


@pytest.mark.parametrize("button_fn_name", [
    "enable_next_button", "disable_next_button",
    "enable_pause_button", "disable_pause_button",
])
def test_button_led_write_failure_reports_pi_daemon_error(hardware, button_fn_name):
    """A pigpio write failure while toggling any button LED surfaces as a daemon error."""
    hardware.pi.raise_on_write = RuntimeError("daemon gone")
    import HMI
    HMI.init_HMI(hardware.pi)

    button_fn = getattr(HMI, button_fn_name)
    assert button_fn() == ErrorCode.ERROR_PI_DAEMON_FAILURE


def test_button_enable_disable_is_idempotent(hardware):
    """Calling enable/disable twice in a row should just re-assert the same pin state."""
    import HMI
    HMI.init_HMI(hardware.pi)

    HMI.enable_next_button()
    HMI.enable_next_button()
    HMI.enable_pause_button()
    HMI.enable_pause_button()
    assert hardware.pi.writes[-4:] == [
        (HMI.NEXT_ENABLE_PIN, 1), (HMI.NEXT_ENABLE_PIN, 1),
        (HMI.PAUSE_ENABLE_PIN, 1), (HMI.PAUSE_ENABLE_PIN, 1),
    ]

    HMI.disable_next_button()
    HMI.disable_next_button()
    HMI.disable_pause_button()
    HMI.disable_pause_button()
    assert hardware.pi.writes[-4:] == [
        (HMI.NEXT_ENABLE_PIN, 0), (HMI.NEXT_ENABLE_PIN, 0),
        (HMI.PAUSE_ENABLE_PIN, 0), (HMI.PAUSE_ENABLE_PIN, 0),
    ]


# -------------------- button readers --------------------

def _fake_button_clock(monkeypatch, HMI) -> dict:
    """Patch HMI's time.monotonic() with a settable fake clock, starting past the
    press timeout so the first press is always accepted. Advance `["t"]` by
    HMI.BUTTON_LOCKOUT_SEC to get out of the post-press lockout."""
    fake_now = {"t": 100.0}
    monkeypatch.setattr(HMI.time, "monotonic", lambda: fake_now["t"])
    return fake_now


@pytest.mark.parametrize("pin_name, reader_fn_name", [
    ("NEXT_BTN_PIN", "next_button_pressed"),
    ("PAUSE_BTN_PIN", "pause_button_pressed"),
])
def test_button_trips_on_release_not_press(hardware, monkeypatch, pin_name, reader_fn_name):
    """Buttons are active low (LOW pin is held). A reader returns True only on the
    read where a held button is released, never while it is held."""
    import HMI
    HMI.init_HMI(hardware.pi)
    _fake_button_clock(monkeypatch, HMI)
    pin = getattr(HMI, pin_name)
    reader_fn = getattr(HMI, reader_fn_name)

    hardware.pi.reads[pin] = 1
    assert reader_fn() == (ErrorCode.NORMAL_OPERATION, False)  # idle

    hardware.pi.reads[pin] = 0
    assert reader_fn() == (ErrorCode.NORMAL_OPERATION, False)  # pressed
    assert reader_fn() == (ErrorCode.NORMAL_OPERATION, False)  # still held

    hardware.pi.reads[pin] = 1
    assert reader_fn() == (ErrorCode.NORMAL_OPERATION, True)   # released
    assert reader_fn() == (ErrorCode.NORMAL_OPERATION, False)  # trips once per release


def test_button_release_ignored_inside_timeout(hardware, monkeypatch):
    """A second release (or contact bounce) is ignored until BUTTON_LOCKOUT_SEC after the last accepted one."""
    import HMI
    HMI.init_HMI(hardware.pi)
    fake_now = _fake_button_clock(monkeypatch, HMI)

    def press_and_release():
        hardware.pi.reads[HMI.NEXT_BTN_PIN] = 0
        HMI.next_button_pressed()
        hardware.pi.reads[HMI.NEXT_BTN_PIN] = 1
        return HMI.next_button_pressed()

    assert press_and_release() == (ErrorCode.NORMAL_OPERATION, True)

    fake_now["t"] += HMI.BUTTON_LOCKOUT_SEC / 2
    assert press_and_release() == (ErrorCode.NORMAL_OPERATION, False)

    fake_now["t"] += HMI.BUTTON_LOCKOUT_SEC / 2  # exactly one timeout after the accepted release
    assert press_and_release() == (ErrorCode.NORMAL_OPERATION, True)


@pytest.mark.parametrize("pin_name, reader_fn_name, toggle_fn_name, trips", [
    ("NEXT_BTN_PIN", "next_button_pressed", "disable_next_button", False),
    ("PAUSE_BTN_PIN", "pause_button_pressed", "disable_pause_button", False),
    ("NEXT_BTN_PIN", "next_button_pressed", "enable_next_button", True),
    ("PAUSE_BTN_PIN", "pause_button_pressed", "enable_pause_button", True),
])
def test_disable_forgets_held_button_enable_does_not(hardware, monkeypatch, pin_name, reader_fn_name,
                                                    toggle_fn_name, trips):
    """Disabling a held button forgets the press, so its release doesn't trip. Enabling leaves it alone,
    since main.py enables a state's buttons every tick and the release must still trip."""
    import HMI
    HMI.init_HMI(hardware.pi)
    _fake_button_clock(monkeypatch, HMI)
    pin = getattr(HMI, pin_name)
    reader_fn = getattr(HMI, reader_fn_name)

    hardware.pi.reads[pin] = 0
    assert reader_fn() == (ErrorCode.NORMAL_OPERATION, False)  # held
    getattr(HMI, toggle_fn_name)()
    hardware.pi.reads[pin] = 1
    assert reader_fn() == (ErrorCode.NORMAL_OPERATION, trips)


def test_button_read_failure_while_held_is_not_a_release(hardware, monkeypatch):
    """A failed read keeps the held state, so the button still trips on its real release afterwards."""
    import HMI
    HMI.init_HMI(hardware.pi)
    _fake_button_clock(monkeypatch, HMI)

    hardware.pi.reads[HMI.NEXT_BTN_PIN] = 0
    HMI.next_button_pressed()
    hardware.pi.raise_on_read = RuntimeError("daemon hiccup")
    assert HMI.next_button_pressed() == (ErrorCode.ERROR_PI_DAEMON_FAILURE, False)
    hardware.pi.raise_on_read = None
    hardware.pi.reads[HMI.NEXT_BTN_PIN] = 1
    assert HMI.next_button_pressed() == (ErrorCode.NORMAL_OPERATION, True)


@pytest.mark.parametrize("reader_fn_name", ["next_button_pressed", "pause_button_pressed"])
def test_button_reader_failure_reports_pi_daemon_error(hardware, reader_fn_name):
    """A pigpio read failure surfaces as a daemon error rather than raising, for either button."""
    hardware.pi.raise_on_read = RuntimeError("daemon gone")
    import HMI
    HMI.init_HMI(hardware.pi)

    reader_fn = getattr(HMI, reader_fn_name)
    error, pressed = reader_fn()
    assert error == ErrorCode.ERROR_PI_DAEMON_FAILURE
    assert pressed is False


def test_both_buttons_released_simultaneously(hardware, monkeypatch):
    """The timeout is shared by both buttons: with both released together, the first one
    read wins and the other's release is lost to the lockout."""
    import HMI
    HMI.init_HMI(hardware.pi)
    fake_now = _fake_button_clock(monkeypatch, HMI)
    hardware.pi.reads[HMI.NEXT_BTN_PIN] = 0
    hardware.pi.reads[HMI.PAUSE_BTN_PIN] = 0
    HMI.next_button_pressed()
    HMI.pause_button_pressed()

    hardware.pi.reads[HMI.NEXT_BTN_PIN] = 1
    hardware.pi.reads[HMI.PAUSE_BTN_PIN] = 1
    assert HMI.next_button_pressed() == (ErrorCode.NORMAL_OPERATION, True)
    assert HMI.pause_button_pressed() == (ErrorCode.NORMAL_OPERATION, False)

    # A fresh press and release after the timeout is accepted
    fake_now["t"] += HMI.BUTTON_LOCKOUT_SEC
    hardware.pi.reads[HMI.PAUSE_BTN_PIN] = 0
    HMI.pause_button_pressed()
    hardware.pi.reads[HMI.PAUSE_BTN_PIN] = 1
    assert HMI.pause_button_pressed() == (ErrorCode.NORMAL_OPERATION, True)


def _set_buttons(hardware, HMI, next_held: bool, pause_held: bool) -> None:
    """Set both button pins on the fake pi. Buttons are active low, so held is a LOW (0) read."""
    hardware.pi.reads[HMI.NEXT_BTN_PIN] = 0 if next_held else 1
    hardware.pi.reads[HMI.PAUSE_BTN_PIN] = 0 if pause_held else 1


def test_both_buttons_trips_on_press_not_release(hardware, monkeypatch):
    """both_buttons_pressed() trips as soon as both are held, once per dual hold, and not on release."""
    import HMI
    HMI.init_HMI(hardware.pi)
    _fake_button_clock(monkeypatch, HMI)

    _set_buttons(hardware, HMI, False, False)
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, False)
    _set_buttons(hardware, HMI, True, False)
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, False)  # only one held
    _set_buttons(hardware, HMI, True, True)
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, True)   # both held: trips right away
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, False)  # still held: no repeat
    _set_buttons(hardware, HMI, False, False)
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, False)  # release doesn't trip


def test_both_buttons_held_does_not_retrip_after_timeout(hardware, monkeypatch):
    """Holding both past the lockout doesn't trip again; one must be let go and re-pressed."""
    import HMI
    HMI.init_HMI(hardware.pi)
    fake_now = _fake_button_clock(monkeypatch, HMI)

    _set_buttons(hardware, HMI, True, True)
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, True)
    fake_now["t"] += 2 * HMI.BUTTON_LOCKOUT_SEC
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, False)

    _set_buttons(hardware, HMI, True, False)
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, False)
    _set_buttons(hardware, HMI, True, True)
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, True)


def test_both_buttons_held_inside_timeout_trips_when_timeout_ends(hardware, monkeypatch):
    """A dual hold that starts inside the lockout (e.g. right after a single release) trips once the lockout ends."""
    import HMI
    HMI.init_HMI(hardware.pi)
    fake_now = _fake_button_clock(monkeypatch, HMI)

    # A Pause release starts the shared lockout
    _set_buttons(hardware, HMI, False, True)
    HMI.pause_button_pressed()
    _set_buttons(hardware, HMI, False, False)
    assert HMI.pause_button_pressed() == (ErrorCode.NORMAL_OPERATION, True)

    _set_buttons(hardware, HMI, True, True)
    fake_now["t"] += HMI.BUTTON_LOCKOUT_SEC / 2
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, False)
    fake_now["t"] += HMI.BUTTON_LOCKOUT_SEC / 2
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, True)


def test_both_buttons_shares_lockout_with_single_buttons(hardware, monkeypatch):
    """A dual press starts the shared lockout, so a single release right after it is ignored."""
    import HMI
    HMI.init_HMI(hardware.pi)
    _fake_button_clock(monkeypatch, HMI)

    _set_buttons(hardware, HMI, True, True)
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, True)
    _set_buttons(hardware, HMI, False, True)
    HMI.pause_button_pressed()
    _set_buttons(hardware, HMI, False, False)
    assert HMI.pause_button_pressed() == (ErrorCode.NORMAL_OPERATION, False)


def test_both_buttons_read_failure_reports_pi_daemon_error(hardware):
    """A pigpio read failure surfaces as a daemon error rather than raising."""
    hardware.pi.raise_on_read = RuntimeError("daemon gone")
    import HMI
    HMI.init_HMI(hardware.pi)

    assert HMI.both_buttons_pressed() == (ErrorCode.ERROR_PI_DAEMON_FAILURE, False)


def test_both_buttons_read_failure_during_dual_hold_is_not_a_new_press(hardware, monkeypatch):
    """A failed read keeps the dual hold latched, so the same hold doesn't trip again once reads recover."""
    import HMI
    HMI.init_HMI(hardware.pi)
    fake_now = _fake_button_clock(monkeypatch, HMI)

    _set_buttons(hardware, HMI, True, True)
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, True)
    fake_now["t"] += HMI.BUTTON_LOCKOUT_SEC
    hardware.pi.raise_on_read = RuntimeError("daemon hiccup")
    assert HMI.both_buttons_pressed() == (ErrorCode.ERROR_PI_DAEMON_FAILURE, False)
    hardware.pi.raise_on_read = None
    assert HMI.both_buttons_pressed() == (ErrorCode.NORMAL_OPERATION, False)


# -------------------- laser control --------------------

def test_lasers_respond_to_enable_disable(hardware):
    """Enabling lasers should set a nonzero PWM frequency/duty cycle; disabling zeroes both."""
    import HMI
    HMI.init_HMI(hardware.pi)

    assert HMI.enable_lasers() == ErrorCode.NORMAL_OPERATION
    pin, frequency, duty_cycle = hardware.pi.pwm_calls[-1]
    assert pin == HMI.LASER_PIN
    assert frequency == HMI.LASER_PWM_FREQUENCY
    assert duty_cycle == int(HMI.LASER_PWM_DUTY_CYCLE * HMI.LASER_PWM_SCALE)

    assert HMI.disable_lasers() == ErrorCode.NORMAL_OPERATION
    assert hardware.pi.pwm_calls[-1] == (HMI.LASER_PIN, 0, 0)


def test_laser_enable_disable_is_idempotent(hardware):
    """Calling enable/disable_lasers() twice in a row should just re-assert the
    same PWM state, mirroring test_button_enable_disable_is_idempotent."""
    import HMI
    HMI.init_HMI(hardware.pi)

    HMI.enable_lasers()
    HMI.enable_lasers()
    on_duty = int(HMI.LASER_PWM_DUTY_CYCLE * HMI.LASER_PWM_SCALE)
    assert hardware.pi.pwm_calls[-2:] == [
        (HMI.LASER_PIN, HMI.LASER_PWM_FREQUENCY, on_duty),
        (HMI.LASER_PIN, HMI.LASER_PWM_FREQUENCY, on_duty),
    ]

    HMI.disable_lasers()
    HMI.disable_lasers()
    assert hardware.pi.pwm_calls[-2:] == [
        (HMI.LASER_PIN, 0, 0),
        (HMI.LASER_PIN, 0, 0),
    ]


@pytest.mark.parametrize("duty_cycle_const", [0.0, 0.25, 0.5, 1.0])
def test_laser_pwm_scaling_reflects_duty_cycle_constant(hardware, monkeypatch, duty_cycle_const):
    """enable_lasers() must scale whatever LASER_PWM_DUTY_CYCLE is configured to,
    not just the one value currently hardcoded in HMI.py -- so this varies the
    constant itself across its valid range rather than asserting against a
    single fixed value.
    """
    import HMI
    monkeypatch.setattr(HMI, "LASER_PWM_DUTY_CYCLE", duty_cycle_const)
    HMI.init_HMI(hardware.pi)

    assert HMI.enable_lasers() == ErrorCode.NORMAL_OPERATION
    pin, frequency, duty_cycle = hardware.pi.pwm_calls[-1]
    assert pin == HMI.LASER_PIN
    assert frequency == HMI.LASER_PWM_FREQUENCY
    assert duty_cycle == int(duty_cycle_const * HMI.LASER_PWM_SCALE)


@pytest.mark.parametrize("duty_cycle_const", [-0.1, 1.5])
def test_laser_pwm_fails_gracefully_for_out_of_range_duty_cycle(hardware, monkeypatch, duty_cycle_const):
    """Real pigpio.hardware_PWM() rejects a duty cycle outside its valid range
    (0 to 1_000_000) by returning a negative status code (PI_BAD_HPWM_DUTY),
    not by raising -- confirmed against the installed pigpio package's source.
    FakePi.hardware_PWM() models that return-code behavior (see conftest.py),
    and enable_lasers() now checks it, reporting a graceful failure here
    instead of NORMAL_OPERATION.
    """
    import HMI
    monkeypatch.setattr(HMI, "LASER_PWM_DUTY_CYCLE", duty_cycle_const)
    HMI.init_HMI(hardware.pi)

    assert HMI.enable_lasers() == ErrorCode.ERROR_PI_DAEMON_FAILURE


def test_laser_pwm_failure_reports_pi_daemon_error(hardware):
    """A pigpio PWM failure while (de)activating the laser is a daemon error.

    The same exception also hits init_HMI()'s own laser-off init call (its
    own try/except, separate from the earlier button/LED GPIO setup one), so
    this checks that return value too, not just enable/disable_lasers().
    """
    hardware.pi.raise_on_hardware_pwm = RuntimeError("pwm channel busy")
    import HMI

    assert HMI.init_HMI(hardware.pi) == ErrorCode.ERROR_PI_DAEMON_FAILURE
    assert HMI.enable_lasers() == ErrorCode.ERROR_PI_DAEMON_FAILURE
    assert HMI.disable_lasers() == ErrorCode.ERROR_PI_DAEMON_FAILURE


def test_laser_pwm_negative_status_reports_failure(hardware, monkeypatch):
    """A negative hardware_PWM() status fails init_HMI() (ERROR_INIT_FAILURE) and disable_lasers() (daemon error)."""
    import HMI
    monkeypatch.setattr(hardware.pi, "hardware_PWM", lambda pin, frequency, duty_cycle: -1)

    assert HMI.init_HMI(hardware.pi) == ErrorCode.ERROR_INIT_FAILURE
    assert HMI.disable_lasers() == ErrorCode.ERROR_PI_DAEMON_FAILURE


def test_disable_lasers_drives_laser_pin_low(hardware):
    """disable_lasers() stops the PWM, then holds the laser pin low as an output; enable_lasers() restarts PWM."""
    import HMI
    HMI.init_HMI(hardware.pi)
    HMI.enable_lasers()
    hardware.pi.modes.pop(HMI.LASER_PIN)

    assert HMI.disable_lasers() == ErrorCode.NORMAL_OPERATION
    assert hardware.pi.pwm_calls[-1] == (HMI.LASER_PIN, 0, 0)
    assert hardware.pi.modes[HMI.LASER_PIN] == 1   # pigpio.OUTPUT
    assert hardware.pi.writes[-1] == (HMI.LASER_PIN, 0)

    assert HMI.enable_lasers() == ErrorCode.NORMAL_OPERATION
    assert hardware.pi.pwm_calls[-1][1] == HMI.LASER_PWM_FREQUENCY


# -------------------- pump_events --------------------

def test_pump_events_normal_and_failure(hardware):
    """pump_events() should succeed normally and warn (not raise) if pygame fails."""
    import HMI
    HMI.init_HMI(hardware.pi)

    assert HMI.pump_events() == ErrorCode.NORMAL_OPERATION

    hardware.pygame.event_pump_error = RuntimeError("event queue broken")
    assert HMI.pump_events() == ErrorCode.WARNING_PYGAME_PUMP_FAILURE


# -------------------- screen / audio --------------------

def test_set_image_success_and_failure(hardware):
    """set_image() should succeed for a normal prompt and report ERROR_UNKNOWN_IMAGE on failure."""
    import HMI
    HMI.init_HMI(hardware.pi)

    assert HMI.set_image(HMI.Image.UNFOLD_1) == ErrorCode.NORMAL_OPERATION

    hardware.pygame.image_load_error = RuntimeError("missing asset")
    assert HMI.set_image(HMI.Image.UNFOLD_1) == ErrorCode.ERROR_UNKNOWN_IMAGE


def test_init_hmi_hides_mouse_cursor(hardware):
    """The cursor is hidden once, at init, so it's hidden in every state: set invisible, and swapped for a fully
    transparent 8x8 cursor (every mask byte 0) where hiding is ignored."""
    import HMI
    assert hardware.pygame.mouse_visible

    assert HMI.init_HMI(hardware.pi) == ErrorCode.NORMAL_OPERATION
    assert not hardware.pygame.mouse_visible
    assert hardware.pygame.mouse_cursor == ((8, 8), (0, 0), (0,) * 8, (0,) * 8)


def test_wayland_driver_preferred_on_wayland_desktop(hardware, monkeypatch):
    """On a Wayland desktop pygame is started on its native Wayland driver, not X11 (where the cursor stayed)."""
    import os
    import sys
    import HMI
    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.setenv("WAYLAND_DISPLAY", "wayland-0")
    monkeypatch.delenv("SDL_VIDEODRIVER", raising=False)

    assert HMI.init_HMI(hardware.pi) == ErrorCode.NORMAL_OPERATION
    assert hardware.pygame.display_init_drivers == ["wayland"]
    assert os.environ["SDL_VIDEODRIVER"] == "wayland"


def test_wayland_driver_falls_back_to_x11_when_unavailable(hardware, monkeypatch, caplog):
    """If pygame can't start on Wayland, the driver choice is cleared so pygame.init() uses its default (X11)."""
    import os
    import sys
    import HMI
    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.setenv("WAYLAND_DISPLAY", "wayland-0")
    monkeypatch.delenv("SDL_VIDEODRIVER", raising=False)
    hardware.pygame.display_init_error = RuntimeError("wayland not available")

    assert HMI.init_HMI(hardware.pi) == ErrorCode.NORMAL_OPERATION
    assert "SDL_VIDEODRIVER" not in os.environ
    assert "falling back to X11" in caplog.text


def test_forced_video_driver_is_left_alone(hardware, monkeypatch):
    """A driver already chosen in SDL_VIDEODRIVER is kept."""
    import os
    import sys
    import HMI
    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.setenv("WAYLAND_DISPLAY", "wayland-0")
    monkeypatch.setenv("SDL_VIDEODRIVER", "x11")

    assert HMI.init_HMI(hardware.pi) == ErrorCode.NORMAL_OPERATION
    assert hardware.pygame.display_init_drivers == []
    assert os.environ["SDL_VIDEODRIVER"] == "x11"


def test_local_display_used_when_launched_without_one(hardware, monkeypatch):
    """Launched with no display set (e.g. over SSH), pygame is pointed at the Pi's own desktop and sound server."""
    import os
    import sys
    import HMI
    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.setattr(os, "getuid", lambda: 1000, raising=False)
    for name in ("WAYLAND_DISPLAY", "DISPLAY", "XDG_RUNTIME_DIR", "SDL_VIDEODRIVER"):
        monkeypatch.delenv(name, raising=False)

    assert HMI.init_HMI(hardware.pi) == ErrorCode.NORMAL_OPERATION
    assert os.environ["WAYLAND_DISPLAY"] == "wayland-0"
    assert os.environ["DISPLAY"] == ":0"
    assert os.environ["XDG_RUNTIME_DIR"] == "/run/user/1000"


def test_existing_display_is_left_alone(hardware, monkeypatch):
    """A display already set (e.g. a terminal on the Pi's desktop) isn't overridden."""
    import os
    import sys
    import HMI
    monkeypatch.setattr(sys, "platform", "linux")
    monkeypatch.setenv("DISPLAY", ":1")
    monkeypatch.delenv("WAYLAND_DISPLAY", raising=False)

    assert HMI.init_HMI(hardware.pi) == ErrorCode.NORMAL_OPERATION
    assert os.environ["DISPLAY"] == ":1"
    assert "WAYLAND_DISPLAY" not in os.environ


def test_init_hmi_carries_on_when_cursor_cannot_be_hidden(hardware, caplog):
    """Hiding the cursor is cosmetic, so failing to is logged, not an init failure."""
    import HMI
    hardware.pygame.mouse_error = RuntimeError("no cursor support")

    assert HMI.init_HMI(hardware.pi) == ErrorCode.NORMAL_OPERATION
    assert "Failed to hide the mouse cursor" in caplog.text


def test_clear_screen_fills_black(hardware):
    """clear_screen() fills the display with black, after an image was shown."""
    import HMI
    HMI.init_HMI(hardware.pi)
    HMI.set_image(HMI.Image.UNFOLD_1)

    assert HMI.clear_screen() == ErrorCode.NORMAL_OPERATION
    assert hardware.pygame.screen.fill_color == (0, 0, 0)


def test_draw_voltage_shows_then_erases(hardware):
    """draw_voltage() renders the voltage on the black screen, erases the old text before a redraw, and erases it
    without drawing anything new when given None."""
    import HMI
    HMI.init_HMI(hardware.pi)
    HMI.clear_screen()
    screen = hardware.pygame.screen
    screen.fill_rects.clear()

    assert HMI.draw_voltage(24.46) == ErrorCode.NORMAL_OPERATION
    assert hardware.pygame.rendered[-1] == "Battery: 24.5 V"
    assert screen.fill_rects == []  # nothing drawn before, so nothing to erase
    updates = hardware.pygame.display_updates

    assert HMI.draw_voltage(24.3) == ErrorCode.NORMAL_OPERATION
    assert hardware.pygame.rendered[-1] == "Battery: 24.3 V"
    assert len(screen.fill_rects) == 1 and screen.fill_rects[0] is not None  # old text erased, not the whole screen
    assert screen.fill_color == (0, 0, 0)

    rendered = len(hardware.pygame.rendered)
    assert HMI.draw_voltage(None) == ErrorCode.NORMAL_OPERATION
    assert len(hardware.pygame.rendered) == rendered  # nothing new drawn
    assert len(screen.fill_rects) == 2
    assert hardware.pygame.display_updates == updates + 2

    # Already erased: nothing more to erase or update
    assert HMI.draw_voltage(None) == ErrorCode.NORMAL_OPERATION
    assert len(screen.fill_rects) == 2
    assert hardware.pygame.display_updates == updates + 2


def test_clear_screen_forgets_drawn_voltage(hardware):
    """After clear_screen() the voltage is already gone, so draw_voltage() doesn't erase where it used to be."""
    import HMI
    HMI.init_HMI(hardware.pi)
    HMI.clear_screen()
    HMI.draw_voltage(24.0)
    HMI.clear_screen()
    hardware.pygame.screen.fill_rects.clear()

    assert HMI.draw_voltage(24.1) == ErrorCode.NORMAL_OPERATION
    assert hardware.pygame.screen.fill_rects == []


def test_set_image_forgets_drawn_voltage(hardware):
    """A new image already covers the voltage, so draw_voltage() doesn't erase where it used to be."""
    import HMI
    HMI.init_HMI(hardware.pi)
    HMI.clear_screen()
    HMI.draw_voltage(24.0)
    HMI.set_image(HMI.Image.STARTUP)
    hardware.pygame.screen.fill_rects.clear()

    assert HMI.draw_voltage(None) == ErrorCode.NORMAL_OPERATION
    assert hardware.pygame.screen.fill_rects == []


def test_clear_screen_failure_reports_pygame_error(hardware, monkeypatch):
    """A pygame failure while clearing the screen reports ERROR_PYGAME_FAILURE rather than raising."""
    import HMI
    HMI.init_HMI(hardware.pi)

    def broken_fill(color, rect=None):
        raise RuntimeError("display gone")
    monkeypatch.setattr(hardware.pygame.screen, "fill", broken_fill)

    assert HMI.clear_screen() == ErrorCode.ERROR_PYGAME_FAILURE


def test_draw_voltage_failure_reports_pygame_error(hardware, monkeypatch):
    """A pygame failure while drawing the voltage reports ERROR_PYGAME_FAILURE rather than raising."""
    import HMI
    HMI.init_HMI(hardware.pi)
    HMI.clear_screen()

    def broken_update(rect):
        raise RuntimeError("display gone")
    monkeypatch.setattr(HMI.pygame.display, "update", broken_update)

    assert HMI.draw_voltage(24.0) == ErrorCode.ERROR_PYGAME_FAILURE


def test_stop_audio_failure_reports_pygame_error(hardware, monkeypatch):
    """A pygame failure while stopping the prompt reports ERROR_PYGAME_FAILURE rather than raising."""
    import HMI
    HMI.init_HMI(hardware.pi)

    def broken_stop():
        raise RuntimeError("mixer gone")
    monkeypatch.setattr(hardware.pygame.channel, "stop", broken_stop)

    assert HMI.stop_audio() == ErrorCode.ERROR_PYGAME_FAILURE


def test_stop_audio_stops_prompt_and_reports_finished(hardware):
    """stop_audio() stops the playing prompt, and audio_finished() then reports True."""
    import HMI
    HMI.init_HMI(hardware.pi)
    HMI.set_audio(HMI.AudioPrompt.UNFOLD, HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC)
    assert hardware.pygame.channel.sound is not None
    assert not HMI.audio_finished()

    assert HMI.stop_audio() == ErrorCode.NORMAL_OPERATION
    assert hardware.pygame.channel.sound is None
    assert HMI.audio_finished()


def test_set_audio_plays_prompt_and_reports_failures(hardware):
    """set_audio() should start playback on the shared channel, looping, and surface failures."""
    import HMI
    HMI.init_HMI(hardware.pi)

    assert HMI.set_audio(HMI.AudioPrompt.UNFOLD, HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC) == ErrorCode.NORMAL_OPERATION
    assert hardware.pygame.channel.sound is not None
    assert hardware.pygame.channel.loops == -1

    hardware.pygame.audio_load_error = RuntimeError("missing asset")
    assert HMI.set_audio(HMI.AudioPrompt.ALIGNMENT, HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC) == ErrorCode.ERROR_PYGAME_FAILURE


def test_set_audio_restarts_playback_on_repeated_same_prompt(hardware):
    """set_audio() should restart playback from the beginning even when called
    again with the same prompt, per its own docstring -- not skip the second
    call just because that prompt is already playing."""
    import HMI
    HMI.init_HMI(hardware.pi)

    assert HMI.set_audio(HMI.AudioPrompt.UNFOLD, HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC) == ErrorCode.NORMAL_OPERATION
    assert HMI.set_audio(HMI.AudioPrompt.UNFOLD, HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC) == ErrorCode.NORMAL_OPERATION

    assert len(hardware.pygame.channel.play_calls) == 2


def test_set_audio_caches_sound_and_does_not_reload_on_repeat(hardware):
    """Each prompt's Sound should be loaded from disk once and cached -- a second
    call with the same prompt must succeed even if loading would now fail,
    because it never touches pygame.mixer.Sound() again."""
    import HMI
    HMI.init_HMI(hardware.pi)

    assert HMI.set_audio(HMI.AudioPrompt.UNFOLD, HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC) == ErrorCode.NORMAL_OPERATION
    assert len(hardware.pygame.sound_loads) == 1

    hardware.pygame.audio_load_error = RuntimeError("missing asset")
    assert HMI.set_audio(HMI.AudioPrompt.UNFOLD, HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC) == ErrorCode.NORMAL_OPERATION
    assert len(hardware.pygame.sound_loads) == 1  # still just the one load


def test_set_audio_reports_failure_when_playback_fails(hardware):
    """A pygame Channel.play() failure is a separate try/except from the Sound-loading
    one above; it should also report ERROR_PYGAME_FAILURE, not just a load failure."""
    import HMI
    HMI.init_HMI(hardware.pi)
    hardware.pygame.channel.raise_on_play = RuntimeError("mixer channel busy")

    assert HMI.set_audio(HMI.AudioPrompt.UNFOLD, HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC) == ErrorCode.ERROR_PYGAME_FAILURE


def test_set_audio_repeat_delay_loops_prompt_with_silence_appended(hardware):
    """A repeat delay loops a copy of the prompt with that many seconds of silence on the end, while the
    cached prompt stays unchanged and audio_finished() still times the prompt alone."""
    import HMI
    HMI.init_HMI(hardware.pi)
    hardware.pygame.sound_length_sec = 2.0

    assert HMI.set_audio(HMI.AudioPrompt.UNFOLD, 3.0) == ErrorCode.NORMAL_OPERATION

    prompt = HMI._audio_cache[HMI.AudioPrompt.UNFOLD]
    looped, loops = hardware.pygame.channel.play_calls[-1]
    assert loops == -1
    assert looped is not prompt
    assert looped.get_length() == pytest.approx(5.0)
    assert looped.get_raw().startswith(prompt.get_raw())
    assert set(looped.get_raw()[len(prompt.get_raw()):]) == {0}  # signed 16 bit silence is all zero bytes
    assert prompt.get_length() == pytest.approx(2.0)
    assert HMI._audio_length == pytest.approx(2.0)


@pytest.mark.parametrize("repeat_delay", [0.0, -1.0, float("nan")])
def test_set_audio_without_positive_repeat_delay_loops_cached_prompt(hardware, repeat_delay):
    """No delay (zero, negative or NaN) loops the cached prompt itself, back to back."""
    import HMI
    HMI.init_HMI(hardware.pi)

    assert HMI.set_audio(HMI.AudioPrompt.UNFOLD, repeat_delay) == ErrorCode.NORMAL_OPERATION

    assert hardware.pygame.channel.play_calls[-1] == (HMI._audio_cache[HMI.AudioPrompt.UNFOLD], -1)


@pytest.mark.parametrize("size, silent_sample", [(-16, b"\x00\x00"), (16, b"\x00\x80"), (8, b"\x80"), (-8, b"\x00")])
def test_set_audio_repeat_delay_silence_matches_mixer_format(hardware, size, silent_sample):
    """The appended silence uses the mixer's own silent sample: zero for signed formats, the midpoint for unsigned."""
    import HMI
    HMI.init_HMI(hardware.pi)
    frequency, _, channels = hardware.pygame.mixer_settings
    hardware.pygame.mixer_settings = (frequency, size, channels)

    assert HMI.set_audio(HMI.AudioPrompt.UNFOLD, 0.5) == ErrorCode.NORMAL_OPERATION

    prompt_raw = HMI._audio_cache[HMI.AudioPrompt.UNFOLD].get_raw()
    silence = hardware.pygame.channel.play_calls[-1][0].get_raw()[len(prompt_raw):]
    assert silence == silent_sample * (channels * round(0.5 * frequency))


def test_set_audio_repeat_delay_failure_reports_pygame_failure(hardware):
    """Failing to build the delayed copy (here, the mixer has been shut down) reports ERROR_PYGAME_FAILURE
    without playing anything."""
    import HMI
    HMI.init_HMI(hardware.pi)
    HMI.set_audio(HMI.AudioPrompt.UNFOLD, 0.0)  # cache the prompt while the mixer is up
    plays_before = len(hardware.pygame.channel.play_calls)
    hardware.pygame.mixer_settings = None

    assert HMI.set_audio(HMI.AudioPrompt.UNFOLD, 1.0) == ErrorCode.ERROR_PYGAME_FAILURE
    assert len(hardware.pygame.channel.play_calls) == plays_before


# Every real AudioPrompt currently has a file, so the no-audio (empty path)
# branch of set_audio() is exercised with this stand-in. set_audio() only
# reads `.value` (and `.name` for logging) off the prompt.
_NO_AUDIO_PROMPT = types.SimpleNamespace(name="NO_AUDIO", value="")


def test_set_audio_with_no_prompt_stops_channel(hardware):
    """States with no audio prompt (empty path) should stop whatever was playing."""
    import HMI
    HMI.init_HMI(hardware.pi)

    HMI.set_audio(HMI.AudioPrompt.UNFOLD, HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC)
    assert hardware.pygame.channel.sound is not None

    assert HMI.set_audio(cast("HMI.AudioPrompt", _NO_AUDIO_PROMPT), HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC) == ErrorCode.NORMAL_OPERATION
    assert hardware.pygame.channel.sound is None


def test_set_image_audio_short_circuits_on_image_failure(hardware):
    """set_image_audio() should not attempt to play audio if the image failed to load."""
    import HMI
    HMI.init_HMI(hardware.pi)
    hardware.pygame.image_load_error = RuntimeError("missing asset")

    error = HMI.set_image_audio(HMI.Image.UNFOLD_1, HMI.AudioPrompt.UNFOLD)

    assert error == ErrorCode.ERROR_UNKNOWN_IMAGE
    assert hardware.pygame.channel.sound is None


def test_set_image_audio_propagates_audio_failure_when_image_succeeds(hardware):
    """set_image_audio() should return set_audio()'s failure code when the image loads
    fine but the audio itself fails, not silently report success."""
    import HMI
    HMI.init_HMI(hardware.pi)
    hardware.pygame.audio_load_error = RuntimeError("missing asset")

    error = HMI.set_image_audio(HMI.Image.UNFOLD_1, HMI.AudioPrompt.UNFOLD)

    assert error == ErrorCode.ERROR_PYGAME_FAILURE


# -------------------- audio_finished --------------------

def test_audio_finished_reports_elapsed_time_against_prompt_length(hardware, monkeypatch):
    """audio_finished() should flip true once the prompt's speech has played once: its length less the silence at the
    end of the file (AUDIO_TRAILING_SILENCE_SEC).

    HMI.py times this with time.monotonic() (not pygame.time.get_ticks()), so
    the fake clock here patches HMI's own time.monotonic directly.
    """
    import HMI
    HMI.init_HMI(hardware.pi)

    fake_now = {"t": 0.0}
    monkeypatch.setattr(HMI.time, "monotonic", lambda: fake_now["t"])

    hardware.pygame.sound_length_sec = 2.0
    HMI.set_audio(HMI.AudioPrompt.UNFOLD, HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC)
    speech_end = 2.0 - HMI.AUDIO_TRAILING_SILENCE_SEC

    assert HMI.audio_finished() is False

    fake_now["t"] = speech_end - 0.01  # speech still playing
    assert HMI.audio_finished() is False

    fake_now["t"] = speech_end  # speech done, only the file's trailing silence left
    assert HMI.audio_finished() is True


def test_audio_finished_straight_away_for_prompt_shorter_than_trailing_silence(hardware, monkeypatch):
    """A prompt no longer than the trailing silence allowance counts as finished as soon as it starts."""
    import HMI
    HMI.init_HMI(hardware.pi)
    monkeypatch.setattr(HMI.time, "monotonic", lambda: 0.0)

    hardware.pygame.sound_length_sec = HMI.AUDIO_TRAILING_SILENCE_SEC / 2
    HMI.set_audio(HMI.AudioPrompt.UNFOLD, HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC)

    assert HMI.audio_finished() is True


def test_audio_finished_true_when_no_prompt_is_set(hardware):
    """States with no audio prompt should report finished immediately."""
    import HMI
    HMI.init_HMI(hardware.pi)

    HMI.set_audio(cast("HMI.AudioPrompt", _NO_AUDIO_PROMPT), HMI.DEFAULT_AUDIO_REPEAT_DELAY_SEC)

    assert HMI.audio_finished() is True


def test_audio_finished_before_any_prompt_has_ever_played(hardware):
    """audio_finished() polled immediately after init_HMI(), before set_audio() has
    ever been called, should report True (no prompt loaded means nothing to wait on).

    `_audio_length` defaults to 0.0 at module load, and audio_finished()
    treats any zero-length prompt -- including "none queued yet" -- as
    finished; confirmed as the intended behavior (true-on-loop-finish is the
    more natural default) rather than a gap to fix.
    """
    import HMI
    HMI.init_HMI(hardware.pi)

    assert HMI.audio_finished() is True


# -------------------- draw_timer --------------------

def test_draw_timer_formats_elapsed_time_and_updates_only_its_area(hardware):
    """The CPR timer shows MM:SS, switching to H:MM:SS past an hour, and only pushes its own
    corner of the screen to the display instead of flipping the whole image."""
    import HMI
    HMI.init_HMI(hardware.pi)
    HMI.set_image(HMI.Image.COMPRESSION)

    for elapsed in (0, 7.9, 754, 3900):
        assert HMI.draw_timer(elapsed) == ErrorCode.NORMAL_OPERATION

    assert hardware.pygame.rendered == ["00:00", "00:07", "12:34", "1:05:00"]
    assert hardware.pygame.display_updates == 4


def _record_blits(monkeypatch, screen) -> list:
    """Record (source, dest, area) for every blit onto the fake screen."""
    blits: list = []
    monkeypatch.setattr(screen, "blit", lambda source, dest, area=None: blits.append((source, dest, area)))
    return blits


def test_draw_timer_erases_previous_text_from_image(hardware, monkeypatch):
    """A redraw erases the old timer text by restoring that patch of the current image."""
    import HMI
    HMI.init_HMI(hardware.pi)
    HMI.set_image(HMI.Image.COMPRESSION)
    blits = _record_blits(monkeypatch, hardware.pygame.screen)

    HMI.draw_timer(1)
    assert len(blits) == 1  # nothing to erase yet, just the text
    old_rect = HMI._timer_rect

    HMI.draw_timer(2)
    assert blits[1] == (HMI._background, old_rect, old_rect)  # old patch restored from the image
    assert len(blits) == 3


@pytest.mark.parametrize("reset_fn_name", ["set_image", "clear_screen"])
def test_new_image_or_clear_screen_forgets_drawn_timer(hardware, monkeypatch, reset_fn_name):
    """A new image or black screen already covers the timer, so the next draw_timer() doesn't erase the old spot."""
    import HMI
    HMI.init_HMI(hardware.pi)
    HMI.set_image(HMI.Image.COMPRESSION)
    HMI.draw_timer(1)
    if reset_fn_name == "set_image":
        HMI.set_image(HMI.Image.PAUSE)
    else:
        HMI.clear_screen()
    blits = _record_blits(monkeypatch, hardware.pygame.screen)

    assert HMI.draw_timer(2) == ErrorCode.NORMAL_OPERATION
    assert len(blits) == 1  # just the new text


def test_draw_timer_failure_reports_pygame_error(hardware, monkeypatch):
    import HMI
    HMI.init_HMI(hardware.pi)
    HMI.set_image(HMI.Image.COMPRESSION)

    def broken_update(rect):
        raise RuntimeError("display gone")
    monkeypatch.setattr(HMI.pygame.display, "update", broken_update)

    assert HMI.draw_timer(1) == ErrorCode.ERROR_PYGAME_FAILURE
