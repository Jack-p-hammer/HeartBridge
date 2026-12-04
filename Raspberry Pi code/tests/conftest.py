"""Shared hardware abstractions for the CPR machine test suite.

This module fakes out every external hardware library the app touches
(pigpio, board/busio, the Adafruit sensor drivers, moteus, and pygame) so
that sensing.py, actuation.py, moteus_thread.py, and HMI.py can be imported
and exercised on a laptop with no hardware attached.

There are two layers of fakes, used for two different kinds of tests:

- Hardware-level fakes (`HardwareHarness` / `install_fake_hardware_modules` /
  the `hardware` fixture) stub out the external libraries only. The real
  sensing.py / actuation.py / moteus_thread.py / HMI.py source runs
  unmodified on top of them. Use this layer to test the logic inside those
  modules.

- Whole-module fakes (`install_fake_main_modules`) replace sensing.py,
  actuation.py, and HMI.py entirely with lightweight stand-ins matching their
  public API. Use this layer to test main.py's state machine in isolation,
  without depending on sensing/actuation/HMI internals.

sensing.py, actuation.py, and moteus_thread.py form a one-way dependency
chain (actuation -> sensing -> moteus_thread), not a cycle: the shared
MoteusThread instance is created in actuation.py and passed into
sensing.init_sensors() as a parameter, so no module needs to reach back into
one that imports it. Any of the three can be imported first in a test.
"""
import logging
import os
import sys
import time
import types
from pathlib import Path
from typing import Optional

import pytest

ROOT = Path(__file__).resolve().parents[1]
SRC = ROOT / "src"
SRC_STR = str(SRC.resolve())
if SRC_STR not in sys.path:
    sys.path.insert(0, SRC_STR)

from Enums.error_codes import ErrorCode


@pytest.fixture(autouse=True)
def _no_main_log_files(monkeypatch):
    """Keep main.main() from writing log files to the real Logs/ directory during tests.

    main.py's configure_logging() constructs a logging.FileHandler on every
    call, which touches disk immediately -- even when the logging.basicConfig()
    call right after it ends up doing nothing, because the root logger
    already has handlers from an earlier call in the same test session.
    Across a suite that calls main.main() dozens of times, that means dozens
    of near-empty log files landing in the real Logs/ directory. This swaps
    logging.FileHandler for a no-op NullHandler for the duration of each
    test so none of that ever touches disk.
    """
    monkeypatch.setattr(logging, "FileHandler", lambda *args, **kwargs: logging.NullHandler())

# Modules from src/ that need to be re-imported fresh once fake hardware/main
# modules are (re)installed, so they pick up the fakes instead of any
# previously cached real/fake versions.
_APP_MODULES = ["sensing", "actuation", "moteus_thread", "stepper", "HMI", "main"]

# Shared keys used by both the fake moteus.Register namespace and the values
# dict FakeMoteusController hands back, so `result.values[moteus.Register.X]`
# lookups succeed by identity.
_MOTEUS_REGISTERS = types.SimpleNamespace(
    MODE="mode", FAULT="fault", POSITION="position", VELOCITY="velocity", VOLTAGE="voltage",
    Q_CURRENT="q_current",
)


def _clear_app_modules():
    for name in _APP_MODULES:
        sys.modules.pop(name, None)


def _fake_module(name: str, **attrs) -> types.ModuleType:
    """Build a types.ModuleType and populate it via setattr.

    Static type checkers (pyright/Pylance) reject `mod.attr = value` on a bare
    ModuleType since it has no declared attributes; setattr sidesteps that
    while still producing a real module object, which is what sys.modules is
    typed to hold.
    """
    mod = types.ModuleType(name)
    for key, value in attrs.items():
        setattr(mod, key, value)
    return mod


# -------------------- Hardware-level fakes --------------------

# Real pigpio.pi.hardware_PWM() returns 0 on success or a negative status
# code on failure -- it does not raise for a bad duty cycle, unlike every
# other FakePi method here. PI_BAD_HPWM_DUTY is pigpio's actual constant
# (confirmed against the installed pigpio package's source) for a duty
# cycle outside its valid range of 0 to PWM_REALRANGE (1_000_000).
PI_BAD_HPWM_DUTY = -97
PWM_REALRANGE = 1_000_000
PI_NO_TX_WAVE = 9998  # wave_tx_at() return value when no wave is playing


class FakePi:
    """Stand-in for a pigpio.pi() instance.

    Set any `raise_on_*` attribute to an exception instance to make that
    method fail on its next call, e.g. `harness.pi.raise_on_write = OSError()`
    to exercise an ERROR_PI_DAEMON_FAILURE path. hardware_PWM() is the one
    exception to the raise_on_* pattern: real pigpio reports a bad duty
    cycle via a negative return code, not an exception, so this returns
    PI_BAD_HPWM_DUTY for one out of range instead.
    """

    def __init__(self, connected=True):
        self.connected = connected
        self.modes = {}
        self.pulls = {}
        self.writes = []
        self.reads = {}
        self.pwm_calls = []

        self.raise_on_set_mode: Optional[Exception] = None
        self.raise_on_write: Optional[Exception] = None
        self.raise_on_read: Optional[Exception] = None
        self.raise_on_hardware_pwm: Optional[Exception] = None

    def set_mode(self, pin, mode):
        if self.raise_on_set_mode is not None:
            raise self.raise_on_set_mode
        self.modes[pin] = mode

    def set_pull_up_down(self, pin, pull):
        self.pulls[pin] = pull

    def write(self, pin, value):
        if self.raise_on_write is not None:
            raise self.raise_on_write
        self.writes.append((pin, value))

    def read(self, pin):
        if self.raise_on_read is not None:
            raise self.raise_on_read
        return self.reads.get(pin, 0)

    def hardware_PWM(self, pin, frequency, duty_cycle):
        if self.raise_on_hardware_pwm is not None:
            raise self.raise_on_hardware_pwm
        self.pwm_calls.append((pin, frequency, duty_cycle))
        if not (0 <= duty_cycle <= PWM_REALRANGE):
            return PI_BAD_HPWM_DUTY
        return 0

    # Waveforms (stepper.py). Every sent wave finishes instantly: wave_tx_at()
    # reports nothing playing, so the next update() counts all queued steps.
    def wave_clear(self):
        self.pending_pulses = []

    def wave_add_generic(self, pulses):
        self.pending_pulses = getattr(self, "pending_pulses", []) + list(pulses)

    def wave_create(self):
        self.waves = getattr(self, "waves", {})
        self.next_wave_id = getattr(self, "next_wave_id", 0)
        wave_id = self.next_wave_id
        self.waves[wave_id] = self.pending_pulses
        self.pending_pulses = []
        self.next_wave_id += 1
        return wave_id

    def wave_send_using_mode(self, wave_id, mode):
        self.sent_waves = getattr(self, "sent_waves", []) + [wave_id]
        self.sent_modes = getattr(self, "sent_modes", []) + [mode]

    def wave_tx_at(self):
        return PI_NO_TX_WAVE

    def wave_delete(self, wave_id):
        getattr(self, "waves", {}).pop(wave_id, None)


class FakeI2C:
    """Stand-in for the busio.I2C bus shared by the ToF sensor, IMU, and ADC.

    Set `raise_on_read` to an exception instance to simulate a transient/
    timeout error on the next readfrom_into() call -- e.g. after a
    previously successful init, to test a mid-operation failure.
    """

    def __init__(self):
        self.adc_bytes = bytearray(2)
        self.reads = []
        self.raise_on_read: Optional[Exception] = None

    def readfrom_into(self, address, buffer):
        if self.raise_on_read is not None:
            raise self.raise_on_read
        self.reads.append(address)
        n = min(len(buffer), len(self.adc_bytes))
        buffer[:n] = self.adc_bytes[:n]


class FakeVL53L0X:
    """Stand-in for the adafruit_vl53l0x.VL53L0X time-of-flight sensor.

    `range` is a property (not a plain attribute) so `raise_on_read` can
    simulate the sensor disconnecting mid-operation, after a previously
    successful init; reads and writes to `.range` still work as before.
    """

    def __init__(self):
        self._range = 0
        self.raise_on_read: Optional[Exception] = None

    @property
    def range(self):
        if self.raise_on_read is not None:
            raise self.raise_on_read
        return self._range

    @range.setter
    def range(self, value):
        self._range = value


class FakeBNO08X_I2C:
    """Stand-in for the adafruit_bno08x BNO08X_I2C IMU.

    `acceleration` is a property (not a plain attribute) so `raise_on_read`
    can simulate the sensor disconnecting mid-operation, after a previously
    successful init; reads and writes to `.acceleration` still work as before.

    `game_quaternion` (the chip's game rotation vector) follows
    `acceleration` unless it's set: an orientation with the accelerometer's
    direction as up, as it would be for a frame at rest. Set it apart from
    `acceleration` to simulate a shove (the orientation stays put while the
    accelerometer sees the push) or heading drift; set it back to None to
    follow again.
    """

    def __init__(self):
        self.enabled_features = []
        self.report_intervals: dict = {}  # feature -> report_interval it was enabled with, if one was given
        # Set True to act like older library versions (e.g. 1.2.0), whose enable_feature() has no report_interval
        self.reject_report_interval: bool = False
        self._acceleration = (0.0, 9.81, 0.0)  # level, for the test mount (device_y up)
        self._game_quaternion: Optional[tuple] = None  # None: follows the acceleration
        self.raise_on_read: Optional[Exception] = None

    def enable_feature(self, feature, **kwargs):
        if "report_interval" in kwargs:
            if self.reject_report_interval:
                raise TypeError("enable_feature() got an unexpected keyword argument 'report_interval'")
            self.report_intervals[feature] = kwargs["report_interval"]
        self.enabled_features.append(feature)

    @property
    def acceleration(self):
        if self.raise_on_read is not None:
            raise self.raise_on_read
        return self._acceleration

    @acceleration.setter
    def acceleration(self, value):
        self._acceleration = value

    @property
    def game_quaternion(self):
        if self.raise_on_read is not None:
            raise self.raise_on_read
        if self._game_quaternion is None:
            return quaternion_for_up(self._acceleration)
        return self._game_quaternion

    @game_quaternion.setter
    def game_quaternion(self, value):
        self._game_quaternion = value


class FakeMoteusResult:
    """Stand-in for the moteus.Result returned by a query-mode command."""

    def __init__(self, values: dict):
        self.values = values


class FakeMoteusController:
    """Stand-in for moteus.Controller, the object MoteusThread talks to.

    Configure `mode`/`fault`/`position`/`velocity`/`voltage`/`q_current` to control what
    the next query returns, or set `raise_on_set_position` to an exception
    instance to simulate a communication failure. Every call is recorded in
    `commands` for assertions.
    """

    def __init__(self):
        self.controller_id: Optional[int] = None
        self.commands: list[dict] = []
        self.mode = 0
        self.fault = 0
        self.position = 0.0
        self.velocity = 0.0
        self.voltage = 24.0
        self.q_current = 0.0
        self.query_resolution = None
        self.raise_on_set_position: Optional[Exception] = None
        self.stop_count = 0

    async def set_stop(self, **kwargs) -> None:
        # Sent when the command loop starts, and whenever a reply shows position timeout mode, to clear a latched
        # watchdog timeout. Not recorded in `commands`. Like the real moteus, a stop leaves it stopped (mode 0)
        self.stop_count += 1
        self.mode = 0

    async def set_position(self, **kwargs) -> FakeMoteusResult:
        if self.raise_on_set_position is not None:
            raise self.raise_on_set_position
        self.commands.append(kwargs)
        # Like the real moteus, a position command takes it from stopped into position mode (10). Any other mode a
        # test sets (fault, position timeout) is kept until a stop
        if self.mode == 0:
            self.mode = 10
        return FakeMoteusResult({
            _MOTEUS_REGISTERS.MODE: self.mode,
            _MOTEUS_REGISTERS.FAULT: self.fault,
            _MOTEUS_REGISTERS.POSITION: self.position,
            _MOTEUS_REGISTERS.VELOCITY: self.velocity,
            _MOTEUS_REGISTERS.VOLTAGE: self.voltage,
            _MOTEUS_REGISTERS.Q_CURRENT: self.q_current,
        })


class FakePygameSurface:
    """Stand-in for a pygame.Surface: the fullscreen display, or a loaded image."""

    def __init__(self, size=(800, 600)):
        self._size = size
        self.fill_color: Optional[tuple] = None  # last color passed to fill(), None if never filled
        self.fill_rects: list = []  # rect passed to each fill(), None for the whole surface

    def fill(self, color, rect=None):
        self.fill_color = tuple(color)
        self.fill_rects.append(rect)

    def get_size(self):
        return self._size

    def get_width(self):
        return self._size[0]

    def get_height(self):
        return self._size[1]

    def blit(self, source, dest, area=None):
        pass

    def get_rect(self, **kwargs):
        return FakePygameRect()


class FakePygameRect:
    """Stand-in for the pygame.Rect the CPR timer is drawn in."""

    def union(self, other):
        return self


class FakePygameFont:
    """Stand-in for pygame.font.Font. Records every string rendered in the harness's `rendered` list."""

    def __init__(self, harness: "PygameHarness"):
        self._harness = harness

    def render(self, text, antialias, color):
        self._harness.rendered.append(text)
        return FakePygameSurface()


class FakePygameSound:
    """Stand-in for a pygame.mixer.Sound, loaded from an audio prompt's path or built from a raw sample buffer.

    Like the real Sound, it holds raw samples in the mixer's format, and its length is computed from them.
    Loaded prompts are filled with non-zero bytes, so silence appended to them (all zero bytes for the
    default signed format) can be told apart.
    """

    def __init__(self, path, raw: bytes, bytes_per_sec: int):
        self.path = path  # None when built from a buffer
        self._raw = raw
        self._bytes_per_sec = bytes_per_sec

    def get_length(self):
        return len(self._raw) / self._bytes_per_sec

    def get_raw(self):
        return self._raw


class FakePygameChannel:
    """Stand-in for the dedicated pygame.mixer.Channel HMI plays audio prompts on.

    Set `raise_on_play` to an exception instance to simulate playback failure.
    """

    def __init__(self):
        self.sound: Optional[FakePygameSound] = None
        self.loops: Optional[int] = None
        self.raise_on_play: Optional[Exception] = None
        self.play_calls: list = []

    def play(self, sound, loops=0):
        if self.raise_on_play is not None:
            raise self.raise_on_play
        self.play_calls.append((sound, loops))
        self.sound = sound
        self.loops = loops

    def stop(self):
        self.sound = None
        self.loops = None


class PygameHarness:
    """Fake pygame state used by HMI.py tests.

    `ticks` stands in for pygame.time.get_ticks(); advance it manually to
    simulate elapsed time for audio_finished(). The `*_error` attributes make
    the corresponding pygame call fail; `channel.raise_on_play` fails playback
    specifically (see FakePygameChannel).
    """

    def __init__(self):
        self.screen = FakePygameSurface()
        self.channel = FakePygameChannel()
        self.ticks = 0
        self.sound_length_sec = 1.0
        self.sound_loads: list = []  # paths actually passed to mixer.Sound()
        self.mixer_settings: Optional[tuple[int, int, int]] = None  # mixer.get_init(): (frequency, format, channels), None until mixer.init()
        self.rendered: list = []  # strings rendered with pygame.font (the CPR timer)
        self.display_updates: int = 0  # partial display.update() calls (the CPR timer)
        self.mouse_visible: bool = True  # pygame.mouse.set_visible(), shown until hidden like the real cursor
        self.mouse_cursor: Optional[tuple] = None  # args of the last pygame.mouse.set_cursor(), None if never set
        self.mouse_error: Optional[Exception] = None  # makes pygame.mouse calls fail
        # SDL_VIDEODRIVER at each pygame.display.init(); `display_init_error` makes it fail like a missing driver
        self.display_init_drivers: list = []
        self.display_init_error: Optional[Exception] = None

        self.init_error: Optional[Exception] = None
        self.display_error: Optional[Exception] = None
        self.image_load_error: Optional[Exception] = None
        self.audio_load_error: Optional[Exception] = None
        self.event_pump_error: Optional[Exception] = None


class HardwareHarness:
    """One place to configure and inspect all fake hardware for a test.

    Set the `*_connect_error` attributes to an exception instance to make the
    corresponding init step fail; leave them None (the default) for a
    successful init. The `pi`/`i2c`/`tof`/`imu`/`moteus_controller`/`pygame`
    attributes are the actual fake objects the app code will read from and
    write to, so tests can configure sensor readings and HMI state on them
    directly (e.g. `harness.tof.range = 42`, `harness.pygame.ticks += 2000`).
    """

    def __init__(self):
        self.pi = FakePi()
        self.i2c = FakeI2C()
        self.tof = FakeVL53L0X()
        self.imu = FakeBNO08X_I2C()
        self.moteus_controller = FakeMoteusController()
        self.pygame = PygameHarness()

        self.i2c_connect_error: Optional[Exception] = None
        self.tof_connect_error: Optional[Exception] = None
        self.imu_connect_error: Optional[Exception] = None
        self.moteus_connect_error: Optional[Exception] = None


def _make_pigpio_module(harness: HardwareHarness) -> types.ModuleType:
    return _fake_module(
        "pigpio",
        INPUT=0,
        OUTPUT=1,
        PUD_UP=2,
        PUD_DOWN=3,
        WAVE_MODE_ONE_SHOT=0,
        WAVE_MODE_ONE_SHOT_SYNC=2,
        pulse=lambda gpio_on, gpio_off, delay: (gpio_on, gpio_off, delay),
        pi=lambda: harness.pi,
    )


def _make_board_module() -> types.ModuleType:
    return _fake_module("board", SCL="SCL", SDA="SDA")


def _make_busio_module(harness: HardwareHarness) -> types.ModuleType:
    def I2C(scl, sda):
        if harness.i2c_connect_error is not None:
            raise harness.i2c_connect_error
        return harness.i2c

    return _fake_module("busio", I2C=I2C)


def _make_vl53l0x_module(harness: HardwareHarness) -> types.ModuleType:
    def VL53L0X(i2c):
        if harness.tof_connect_error is not None:
            raise harness.tof_connect_error
        return harness.tof

    # Only the real library's class name, so a misspelled constructor in sensing.py fails here too
    return _fake_module("adafruit_vl53l0x", VL53L0X=VL53L0X)


def _make_bno08x_modules(harness: HardwareHarness) -> tuple[types.ModuleType, types.ModuleType]:
    def BNO08X_I2C(i2c):
        if harness.imu_connect_error is not None:
            raise harness.imu_connect_error
        return harness.imu

    bno_i2c_mod = _fake_module("adafruit_bno08x.i2c", BNO08X_I2C=BNO08X_I2C)
    bno_mod = _fake_module("adafruit_bno08x", BNO_REPORT_ACCELEROMETER="accel",
                           BNO_REPORT_GAME_ROTATION_VECTOR="game_rotation", i2c=bno_i2c_mod)
    return bno_mod, bno_i2c_mod


def _make_moteus_module(harness: HardwareHarness) -> types.ModuleType:
    def Controller(*, id=1, query_resolution=None, **_kwargs):
        if harness.moteus_connect_error is not None:
            raise harness.moteus_connect_error
        harness.moteus_controller.controller_id = id
        harness.moteus_controller.query_resolution = query_resolution
        return harness.moteus_controller

    return _fake_module(
        "moteus", Register=_MOTEUS_REGISTERS, Controller=Controller,
        QueryResolution=types.SimpleNamespace, F32="f32",
    )


def _make_pygame_module(harness: HardwareHarness) -> types.ModuleType:
    pg = harness.pygame

    def pg_init():
        if pg.init_error is not None:
            raise pg.init_error

    def mixer_init(frequency=44100, size=-16, channels=1, buffer=2048):
        if pg.init_error is not None:
            raise pg.init_error
        pg.mixer_settings = (frequency, size, channels)

    def mixer_get_init():
        return pg.mixer_settings

    def mixer_channel(index):
        return pg.channel

    def mixer_sound(file=None, buffer=None):
        # Like the real mixer, sounds can only be made once the mixer is initialized
        if pg.mixer_settings is None:
            raise RuntimeError("mixer not initialized")
        frequency, size, channels = pg.mixer_settings
        frame_bytes = channels * abs(size) // 8
        if buffer is not None:
            return FakePygameSound(None, bytes(buffer), frequency * frame_bytes)
        if pg.audio_load_error is not None:
            raise pg.audio_load_error
        pg.sound_loads.append(file)
        raw = b"\x01" * (round(pg.sound_length_sec * frequency) * frame_bytes)
        return FakePygameSound(file, raw, frequency * frame_bytes)

    mixer_ns = types.SimpleNamespace(init=mixer_init, get_init=mixer_get_init, Channel=mixer_channel, Sound=mixer_sound)

    def display_info():
        if pg.display_error is not None:
            raise pg.display_error
        w, h = pg.screen.get_size()
        return types.SimpleNamespace(current_w=w, current_h=h)

    def display_set_mode(size, flags=0):
        if pg.display_error is not None:
            raise pg.display_error
        return pg.screen

    def display_set_caption(title):
        if pg.display_error is not None:
            raise pg.display_error

    def display_flip():
        pass

    def display_init():
        pg.display_init_drivers.append(os.environ.get("SDL_VIDEODRIVER"))
        if pg.display_init_error is not None:
            raise pg.display_init_error

    def display_update(rects=None):
        pg.display_updates += 1

    display_ns = types.SimpleNamespace(
        Info=display_info, set_mode=display_set_mode, set_caption=display_set_caption, flip=display_flip,
        update=display_update, get_driver=lambda: "fake", init=display_init,
    )
    font_ns = types.SimpleNamespace(Font=lambda name, size: FakePygameFont(pg))

    def mouse_set_visible(visible):
        if pg.mouse_error is not None:
            raise pg.mouse_error
        pg.mouse_visible = bool(visible)

    def mouse_set_cursor(*args):
        if pg.mouse_error is not None:
            raise pg.mouse_error
        pg.mouse_cursor = args

    mouse_ns = types.SimpleNamespace(set_visible=mouse_set_visible, set_cursor=mouse_set_cursor)

    def image_load(path):
        if pg.image_load_error is not None:
            raise pg.image_load_error
        return FakePygameSurface()

    image_ns = types.SimpleNamespace(load=image_load)
    transform_ns = types.SimpleNamespace(scale=lambda surface, size: surface)

    def event_pump():
        if pg.event_pump_error is not None:
            raise pg.event_pump_error

    event_ns = types.SimpleNamespace(pump=event_pump)
    time_ns = types.SimpleNamespace(get_ticks=lambda: pg.ticks)

    return _fake_module(
        "pygame",
        FULLSCREEN=0,
        Surface=FakePygameSurface,
        Rect=FakePygameRect,
        init=pg_init,
        mixer=mixer_ns,
        display=display_ns,
        font=font_ns,
        mouse=mouse_ns,
        image=image_ns,
        transform=transform_ns,
        event=event_ns,
        time=time_ns,
    )


def install_fake_hardware_modules(harness: Optional[HardwareHarness] = None) -> HardwareHarness:
    """Install fake pigpio/board/busio/adafruit/moteus modules into sys.modules.

    Pass a pre-configured HardwareHarness (e.g. with a `*_connect_error` set)
    to simulate a failure from the very first import, or omit it to get a
    harness that behaves as fully healthy hardware until a test configures it
    otherwise. Also clears any cached sensing/actuation/moteus_thread/HMI/main
    imports so the next `import` of those picks up the fakes installed here.
    """
    harness = harness or HardwareHarness()

    sys.modules["pigpio"] = _make_pigpio_module(harness)
    sys.modules["board"] = _make_board_module()
    sys.modules["busio"] = _make_busio_module(harness)
    sys.modules["adafruit_vl53l0x"] = _make_vl53l0x_module(harness)
    bno_mod, bno_i2c_mod = _make_bno08x_modules(harness)
    sys.modules["adafruit_bno08x"] = bno_mod
    sys.modules["adafruit_bno08x.i2c"] = bno_i2c_mod
    sys.modules["moteus"] = _make_moteus_module(harness)
    sys.modules["pygame"] = _make_pygame_module(harness)

    _clear_app_modules()

    return harness


@pytest.fixture
def hardware():
    """Provide a fresh HardwareHarness with fake hardware modules installed.

    Usage:
        def test_something(hardware):
            hardware.i2c_connect_error = RuntimeError("i2c bus unavailable")
            import actuation, sensing
            actuation.init_motor()
            assert sensing.init_sensors(actuation.get_motor_controller(), hardware.pi) == ErrorCode.ERROR_INIT_FAILURE

    Note that sensing.init_sensors() takes the shared MoteusThread instance as
    a parameter (it zeroes the rotary encoder by reading from it directly), so
    call `actuation.init_motor()` first and pass `actuation.get_motor_controller()`
    in, matching what main.py does. It also takes the shared pigpio.pi instance,
    which main.py gets from HMI.init_Pi()/HMI.get_pi(); pass `hardware.pi` here.
    """
    harness = install_fake_hardware_modules()
    import sensing
    # Device axes equal the IMU axes, so tests don't depend on the real mount in sensing.IMU_DEVICE_AXES
    sensing.IMU_DEVICE_AXES = TEST_IMU_DEVICE_AXES
    yield harness

    # Close any IMU log a test opened, so its file isn't left open into later tests
    sensing_mod = sys.modules.get("sensing")
    close_imu_log = getattr(sensing_mod, "close_imu_log", None)
    if close_imu_log is not None:
        close_imu_log()

    # Stop any motor command thread a test started via actuation.init_motor(),
    # so it doesn't keep spinning at 100Hz in the background during later tests.
    actuation_mod = sys.modules.get("actuation")
    if actuation_mod is not None:
        controller = getattr(actuation_mod, "_motor_controller", None)
        if controller is not None:
            controller.stop()

    _clear_app_modules()


# -------------------- Tilt helpers --------------------

TEST_IMU_DEVICE_AXES = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))
LEVEL_ACCEL = (0.0, 9.81, 0.0)  # fake IMU reading with the frame level, for the test mount (device_y up)


def tilted_accel(tilt_x_deg: float, tilt_z_deg: float = 0.0) -> tuple[float, float, float]:
    """Fake IMU reading at rest, for the test mount, with the frame turned from level by one rotation: tilt_x_deg about
    device_z (the top toward end A) and tilt_z_deg about device_x (the top to the right of end A). The tilt sensing
    reports is that rotation's angle, hypot(tilt_x_deg, tilt_z_deg). Leaning shifts the measured up the other way."""
    import math
    tilt_x: float = math.radians(tilt_x_deg)
    tilt_z: float = math.radians(tilt_z_deg)
    angle: float = math.hypot(tilt_x, tilt_z)
    if angle == 0.0:
        return (0.0, 9.81, 0.0)
    # Up (0, 1, 0) turned about the axis (-tilt_z, 0, tilt_x) by angle (Rodrigues, axis perpendicular to up)
    along: float = math.sin(angle) / angle
    return (-tilt_x * along * 9.81, math.cos(angle) * 9.81, -tilt_z * along * 9.81)


def quaternion_for_up(up, heading_deg: float = 0.0) -> tuple[float, float, float, float]:
    """A game rotation vector (i, j, k, real) for an IMU whose up points along up (IMU axes, any length): the shortest
    turn of the IMU's axes that puts up on the world's z, then heading_deg about z (the game rotation vector's heading
    is arbitrary and drifts)."""
    import math
    length = math.sqrt(sum(value * value for value in up))
    ux, uy, uz = (value / length for value in up)
    # Half-way quaternion from up to z: real 1 + up.z, vector up x z, normalized
    real, i, j, k = 1.0 + uz, uy, -ux, 0.0
    norm = math.sqrt(real * real + i * i + j * j + k * k)
    if norm < 1e-9:  # up is straight down: half a turn about x
        real, i, j, k = 0.0, 1.0, 0.0, 0.0
    else:
        real, i, j, k = real / norm, i / norm, j / norm, k / norm
    # Then turn about the world's z: q_heading * q
    half = math.radians(heading_deg) / 2.0
    hr, hk = math.cos(half), math.sin(half)
    return (hr * i - hk * j, hr * j + hk * i, hr * k + hk * real, hr * real - hk * k)


def tilted_quaternion(tilt_x_deg: float, tilt_z_deg: float = 0.0, heading_deg: float = 0.0):
    """Game rotation vector for the test mount with the frame leaning like tilted_accel(), turned heading_deg."""
    return quaternion_for_up(tilted_accel(tilt_x_deg, tilt_z_deg), heading_deg)


LEVEL_QUATERNION = quaternion_for_up(LEVEL_ACCEL)


@pytest.fixture
def instant_tilt(hardware, monkeypatch):
    """The tilt baseline is the first read after init_sensors() or reset_tilt_baseline(), so a level read then a tipped
    one trips the kneel check. The shove's gravity average is one read too, so there's never a shove (tests that need
    one patch sensing._shove_mps2)."""
    import sensing
    monkeypatch.setattr(sensing, "TILT_BASELINE_SEC", 0.0)
    monkeypatch.setattr(sensing, "SHOVE_GRAVITY_SEC", 0.0)
    return sensing


def imu_read(sensing, accel, quaternion, t: float):
    """One IMU read into the tilt and the shove, the way read_sensors() adds it, at time t. Returns the tilt."""
    tilt_deg = sensing._update_tilt(quaternion, t)
    sensing._update_shove(accel, t)
    return tilt_deg


def level_baseline(sensing) -> None:
    """Take a level tilt baseline straight away (with instant_tilt), without a read_sensors() call."""
    imu_read(sensing, LEVEL_ACCEL, LEVEL_QUATERNION, time.monotonic())


def init_sensing(sensing, motor_controller, harness: HardwareHarness, imu_log_path: Optional[Path] = None):
    """Call sensing.init_sensors() the way main.py does, on the harness's fake hardware. No IMU log unless
    imu_log_path is given (use pytest's tmp_path, never the real Logs/ folder).

    e.g.:
        init_sensing(sensing, actuation.get_motor_controller(), hardware)
    """
    return sensing.init_sensors(motor_controller, harness.pi, imu_log_path)


# -------------------- Whole-module fakes for main.py tests --------------------

def install_fake_main_modules(monkeypatch) -> dict:
    """Install lightweight fake sensing/actuation/HMI modules for main.py tests.

    These replace the whole module (not just the underlying hardware
    libraries), so main.py's state machine can be tested without depending on
    the real sensing/actuation/HMI logic. Keep this in sync with main.py's
    actual calls -- it's easy for it to drift silently since main.py doesn't
    import these fakes, it imports the real modules; this file just shadows
    them in sys.modules for the duration of a test.

    Returns a dict of the installed fake modules so a test can further
    customize individual functions. Use setattr (not direct assignment) so
    static type checkers don't flag it the same way direct assignment on a
    ModuleType is flagged above, e.g.:
        modules = install_fake_main_modules(monkeypatch)
        setattr(modules["HMI"], "next_button_pressed", lambda: True)
    """
    monkeypatch.delitem(sys.modules, "main", raising=False)

    sensing_mod = _fake_module(
        "sensing",
        init_sensors=lambda motor_controller, pi, imu_log_path=None: ErrorCode.NORMAL_OPERATION,
        close_imu_log=lambda: None,
        IMU_LOG_FSYNC_SEC=5.0,
        _fsync_quietly=lambda fd: None,
        zero_position=lambda: ErrorCode.NORMAL_OPERATION,
        battery_check=lambda: ErrorCode.NORMAL_OPERATION,
    )
    monkeypatch.setitem(sys.modules, "sensing", sensing_mod)

    actuation_mod = _fake_module(
        "actuation",
        init_motor=lambda: ErrorCode.NORMAL_OPERATION,
        init_steppers=lambda pi: ErrorCode.NORMAL_OPERATION,
        get_motor_controller=lambda: None,
        check_motor=lambda: ErrorCode.NORMAL_OPERATION,
        init_zeroing=lambda: ErrorCode.NORMAL_OPERATION,
        zeroing=lambda: ErrorCode.NORMAL_OPERATION,
        # Looks time.monotonic up on each call, so a test that patches main.time.monotonic (the same module) gets
        # its fake clock here too
        init_compressions=lambda: (ErrorCode.NORMAL_OPERATION, time.monotonic()),
        compressions=lambda: ErrorCode.NORMAL_OPERATION,
        pause_compressions=lambda: ErrorCode.NORMAL_OPERATION,
        abort_compressions=lambda: ErrorCode.NORMAL_OPERATION,
        retract_carriage=lambda: (ErrorCode.NORMAL_OPERATION, False),
    )
    monkeypatch.setitem(sys.modules, "actuation", actuation_mod)

    hmi_image = types.SimpleNamespace(
        STARTUP="startup",
        UNFOLD_1="unfold_1",
        UNFOLD_2="unfold_2",
        UNFOLD_3="unfold_3",
        UNFOLD_4="unfold_4",
        ALIGNMENT="alignment",
        KNEELING="kneeling",
        ZEROING="zeroing",
        COMPRESSION_PREP="compression_prep",
        COMPRESSION="compression",
        PAUSE="pause",
        ABORT="abort",
        KNEEL_FAILURE="kneel_failure",
    )
    hmi_audio_prompt = types.SimpleNamespace(
        STARTUP="startup_prompt",
        UNFOLD="unfold_prompt",
        ALIGNMENT="alignment_prompt",
        KNEELING="kneeling_prompt",
        ZEROING="zeroing_prompt",
        COMPRESSION_PREP="compression_prep_prompt",
        COMPRESSION="compression_prompt",
        PAUSE="",
        ABORT="",
        KNEEL_FAILURE="",
    )
    # Trips on the first call only, so main() leaves WAIT on its first loop tick and tests start from STARTUP
    # like they did before WAIT existed, while a later dual press (PAUSE's reset) stays off unless a test sets it
    both_calls = {"count": 0}

    def both_buttons_pressed():
        both_calls["count"] += 1
        return ErrorCode.NORMAL_OPERATION, both_calls["count"] == 1

    hmi_mod = _fake_module(
        "HMI",
        Image=hmi_image,
        AudioPrompt=hmi_audio_prompt,
        init_Pi=lambda: ErrorCode.NORMAL_OPERATION,
        get_pi=lambda: FakePi(),
        init_HMI=lambda pi_instance: ErrorCode.NORMAL_OPERATION,
        pump_events=lambda: ErrorCode.NORMAL_OPERATION,
        set_image_audio=lambda image, prompt: ErrorCode.NORMAL_OPERATION,
        set_image=lambda image: ErrorCode.NORMAL_OPERATION,
        clear_screen=lambda: ErrorCode.NORMAL_OPERATION,
        draw_timer=lambda elapsed_sec: ErrorCode.NORMAL_OPERATION,
        enable_next_button=lambda: ErrorCode.NORMAL_OPERATION,
        disable_next_button=lambda: ErrorCode.NORMAL_OPERATION,
        enable_pause_button=lambda: ErrorCode.NORMAL_OPERATION,
        disable_pause_button=lambda: ErrorCode.NORMAL_OPERATION,
        enable_lasers=lambda: ErrorCode.NORMAL_OPERATION,
        disable_lasers=lambda: ErrorCode.NORMAL_OPERATION,
        next_button_pressed=lambda: (ErrorCode.NORMAL_OPERATION, False),
        pause_button_pressed=lambda: (ErrorCode.NORMAL_OPERATION, False),
        both_buttons_pressed=both_buttons_pressed,
        audio_finished=lambda: True,
    )
    monkeypatch.setitem(sys.modules, "HMI", hmi_mod)

    return {"sensing": sensing_mod, "actuation": actuation_mod, "HMI": hmi_mod}
