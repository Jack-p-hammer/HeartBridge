"""Tests for main.py: the top-level CPR-machine state machine.

main.main() only returns via sys.exit() when it hits a FATAL_ERRORS code; any
other error just re-routes the state machine and the loop continues forever
by design (see CPRState.ABORT: "Halt -- only a power cycle exits this
state"). So tests that want to observe non-fatal routing use
_run_main_for_ticks() below to bail out after a bounded number of
iterations, instead of letting main() run forever.

main.main() runs its real configure_logging(); conftest's _no_main_log_files fixture keeps it from writing log files.
"""
import pytest

from conftest import install_fake_main_modules
from Enums.error_codes import ErrorCode
from Enums.states import CPRState


class _StopMainLoop(Exception):
    """Sentinel raised to break out of main()'s otherwise-infinite loop."""


def _run_main_for_ticks(monkeypatch, main, max_ticks):
    """Run main.main() for at most max_ticks loop iterations, then return.

    Patches time.sleep (main's per-tick pacing call) to count calls and raise
    _StopMainLoop once max_ticks is reached, so a test can inspect what the
    fakes recorded without needing main() to actually exit.
    """
    ticks = {"count": 0}

    def fake_sleep(seconds):
        ticks["count"] += 1
        if ticks["count"] >= max_ticks:
            raise _StopMainLoop()

    monkeypatch.setattr(main.time, "sleep", fake_sleep)
    try:
        main.main()
    except _StopMainLoop:
        pass


class _Recorder:
    """Callable fake that records each call's args and returns a fixed value.

    A plain function with a `.calls` list bolted onto it would work at
    runtime but isn't something a type checker accepts (function objects
    don't declare arbitrary attributes) -- a small class with a real,
    declared `calls` attribute avoids that friction.
    """

    def __init__(self, return_value=ErrorCode.NORMAL_OPERATION):
        self.return_value = return_value
        self.calls: list[tuple] = []

    def __call__(self, *args, **kwargs):
        self.calls.append(args)
        return self.return_value


def _fail_n_times(n, failure_result, then_result=ErrorCode.NORMAL_OPERATION):
    """Build a zero-arg fake that returns `failure_result` for its first `n`
    calls, then `then_result` after. Use for a function called from two
    different states (e.g. actuation.abort_compressions(), which both
    RESET_DEVICE's and ABORT's setups call) when only a bounded number of failures
    should happen -- failing it forever can make the second call site's setup
    never complete either, an infinite busy-loop that never reaches
    time.sleep() (see conversation, same issue as the KNEEL_FAILURE/
    pause_compressions() case).
    """
    calls = {"count": 0}

    def fn(*args, **kwargs):
        calls["count"] += 1
        return failure_result if calls["count"] <= n else then_result

    return fn


def _cascade_fakes(modules, next_pressed=True, pause_pressed=True,
                    zeroing_result=ErrorCode.ZEROING_FINISHED):
    """Wire the whole-module fakes so main() can freely cascade through every
    Next/Pause-driven and auto (zeroing-finished/audio-finished) transition.

    Flow-only tests don't care what each state's setup actually does (see
    conversation), just which state comes next, so this always overrides
    next_button_pressed/pause_button_pressed/zeroing with fixed values --
    pause_button_pressed is only ever read from COMPRESSION, so leaving it
    True from the start is harmless everywhere else. Returns the
    set_image_audio recorder so a test can check which states were entered
    and in what order.
    """
    setattr(modules["HMI"], "next_button_pressed", lambda: (ErrorCode.NORMAL_OPERATION, next_pressed))
    setattr(modules["HMI"], "pause_button_pressed", lambda: (ErrorCode.NORMAL_OPERATION, pause_pressed))
    setattr(modules["actuation"], "zeroing", lambda: zeroing_result)
    set_image_audio = _Recorder()
    setattr(modules["HMI"], "set_image_audio", set_image_audio)
    return set_image_audio


# -------------------- static routing tables --------------------

def test_error_state_map_routes_expected_errors_to_states(monkeypatch):
    """Every recoverable error routes to ABORT except the kneel failure and a shove, which route
    to KNEEL_FAILURE so the operator can re-confirm alignment before resuming."""
    install_fake_main_modules(monkeypatch)
    import main

    assert main.ERROR_STATE_MAP[ErrorCode.ERROR_INIT_FAILURE] == CPRState.ABORT
    assert main.ERROR_STATE_MAP[ErrorCode.ERROR_SENSOR_FAILURE] == CPRState.ABORT
    assert main.ERROR_STATE_MAP[ErrorCode.ERROR_ZEROING_FAILURE] == CPRState.ABORT
    assert main.ERROR_STATE_MAP[ErrorCode.ERROR_LOW_BATTERY] == CPRState.ABORT
    assert main.ERROR_STATE_MAP[ErrorCode.ERROR_MOTOR_FAILURE] == CPRState.ABORT
    assert main.ERROR_STATE_MAP[ErrorCode.ERROR_PYGAME_FAILURE] == CPRState.ABORT
    assert main.ERROR_STATE_MAP[ErrorCode.ERROR_IMU_KNEEL_FAILURE] == CPRState.KNEEL_FAILURE
    assert main.ERROR_STATE_MAP[ErrorCode.ERROR_IMU_SHOVE] == CPRState.KNEEL_FAILURE


def test_fatal_errors_contains_expected_terminal_codes(monkeypatch):
    """Only truly unrecoverable conditions should end the process outright."""
    install_fake_main_modules(monkeypatch)
    import main

    assert main.FATAL_ERRORS == {
        ErrorCode.EXIT_UNKNOWN,
        ErrorCode.ERROR_PYGAME_INIT_FAILURE,
        ErrorCode.ERROR_PI_DAEMON_FAILURE,
        ErrorCode.ERROR_UNKNOWN_IMAGE,
    }
    assert ErrorCode.NORMAL_OPERATION not in main.FATAL_ERRORS
    # A fatal error should end the process outright, not get silently routed
    # to a state -- so the two tables should never overlap.
    assert main.FATAL_ERRORS.isdisjoint(main.ERROR_STATE_MAP.keys())


# -------------------- fatal-error fast exit --------------------

def test_main_exits_on_hmi_init_failure(monkeypatch):
    """A pygame init failure during startup should abort the motor and exit(1)."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["HMI"], "init_HMI", lambda pi_instance: ErrorCode.ERROR_PYGAME_INIT_FAILURE)
    abort = _Recorder()
    setattr(modules["actuation"], "abort_compressions", abort)

    import main
    with pytest.raises(SystemExit) as exc_info:
        main.main()

    assert exc_info.value.code == 1
    assert len(abort.calls) == 1  # the shutdown sequence aborts the motor before exiting


def test_main_exits_on_unknown_image(monkeypatch):
    """An unrecognized image path during startup is fatal, not routed to ABORT state."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["HMI"], "set_image_audio", lambda image, prompt: ErrorCode.ERROR_UNKNOWN_IMAGE)
    abort = _Recorder()
    setattr(modules["actuation"], "abort_compressions", abort)

    import main
    with pytest.raises(SystemExit) as exc_info:
        main.main()

    assert exc_info.value.code == 1
    assert len(abort.calls) == 1  # the shutdown sequence aborts the motor before exiting


def test_main_passes_imu_log_path_to_init_sensors(monkeypatch):
    """The IMU log goes in Logs/ next to the run's main log, with the same timestamp so the two pair up."""
    modules = install_fake_main_modules(monkeypatch)
    init_sensors = _Recorder()
    setattr(modules["sensing"], "init_sensors", init_sensors)
    setattr(modules["HMI"], "set_image_audio", lambda image, prompt: ErrorCode.ERROR_UNKNOWN_IMAGE)  # exit after init

    import main
    with pytest.raises(SystemExit):
        main.main()

    assert init_sensors.calls[0][2] == main.IMU_LOG_FILE
    assert main.IMU_LOG_FILE.parent == main.LOG_FILE.parent
    assert main.IMU_LOG_FILE.name == f"imu_{main.RUN_TIMESTAMP}.csv"


def test_main_closes_imu_log_after_aborting_motor_on_fatal_exit(monkeypatch):
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["HMI"], "set_image_audio", lambda image, prompt: ErrorCode.ERROR_UNKNOWN_IMAGE)
    events: list[str] = []
    setattr(modules["actuation"], "abort_compressions",
            lambda: events.append("abort") or ErrorCode.NORMAL_OPERATION)
    setattr(modules["sensing"], "close_imu_log", lambda: events.append("close_imu_log"))

    import main
    with pytest.raises(SystemExit):
        main.main()

    assert events == ["abort", "close_imu_log"]


class _FakeLogStream:
    """Stands in for LOG_FILE's open stream: request_log_fsync() only needs its file descriptor"""
    def fileno(self) -> int:
        return 7


def test_request_log_fsync_saves_the_log_file_in_the_background(monkeypatch):
    """The main log is saved to the SD card off the main thread, using the IMU log's fsync helper."""
    modules = install_fake_main_modules(monkeypatch)
    fsynced: list[int] = []
    setattr(modules["sensing"], "_fsync_quietly", lambda fd: fsynced.append(fd))
    import main
    monkeypatch.setattr(main, "_log_stream", _FakeLogStream())

    main.request_log_fsync()
    assert main._log_fsync_thread is not None
    main._log_fsync_thread.join(timeout=1.0)

    assert fsynced == [7]


def test_request_log_fsync_without_a_log_file_does_nothing(monkeypatch):
    """With no log file open (logging not configured), there's nothing to save."""
    install_fake_main_modules(monkeypatch)
    import main
    monkeypatch.setattr(main, "_log_stream", None)

    main.request_log_fsync()

    assert main._log_fsync_thread is None


def test_main_saves_log_on_state_changes_and_before_fatal_exit(monkeypatch):
    """The main log is saved after each new state's first tick, and once more (not in the background) on a fatal exit."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["HMI"], "set_image_audio", lambda image, prompt: ErrorCode.ERROR_UNKNOWN_IMAGE)
    exit_fsyncs: list[int] = []
    setattr(modules["sensing"], "_fsync_quietly", lambda fd: exit_fsyncs.append(fd))
    import main
    monkeypatch.setattr(main, "configure_logging", lambda: None)
    monkeypatch.setattr(main, "_log_stream", _FakeLogStream())
    requests: list[str] = []
    monkeypatch.setattr(main, "request_log_fsync", lambda: requests.append("fsync"))

    with pytest.raises(SystemExit):
        main.main()

    assert requests  # INIT_STARTUP's tick ends in a state change
    assert exit_fsyncs == [7]


def test_main_exits_on_pi_daemon_failure(monkeypatch):
    """A pigpio daemon failure anywhere is fatal -- GPIO state can't be trusted afterward."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["HMI"], "enable_next_button", lambda: ErrorCode.ERROR_PI_DAEMON_FAILURE)
    abort = _Recorder()
    setattr(modules["actuation"], "abort_compressions", abort)

    import main
    with pytest.raises(SystemExit) as exc_info:
        main.main()

    assert exc_info.value.code == 1
    assert len(abort.calls) == 1  # the shutdown sequence aborts the motor before exiting


# -------------------- non-fatal error routing --------------------

def test_main_routes_init_failure_to_abort_state(monkeypatch):
    """A non-fatal init failure should route to ABORT and run its setup, not exit."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "init_motor", lambda: ErrorCode.ERROR_INIT_FAILURE)
    set_image_audio = _Recorder()
    setattr(modules["HMI"], "set_image_audio", set_image_audio)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=3)

    assert (main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT) in set_image_audio.calls


def test_main_routes_kneel_failure_to_kneel_failure_state(monkeypatch):
    """An IMU kneel failure should route to KNEEL_FAILURE, not ABORT, and run its setup.

    Nothing in the current src/ actually produces ERROR_IMU_KNEEL_FAILURE yet
    (see summary), so this forces it directly from a fake to test main.py's
    routing in isolation from whichever real check eventually raises it.
    """
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "init_motor", lambda: ErrorCode.ERROR_IMU_KNEEL_FAILURE)
    set_image_audio = _Recorder()
    setattr(modules["HMI"], "set_image_audio", set_image_audio)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=3)

    assert (main.HMI.Image.KNEEL_FAILURE, main.HMI.AudioPrompt.KNEEL_FAILURE) in set_image_audio.calls


# -------------------- startup happy path --------------------

def test_main_starts_in_startup_state(monkeypatch):
    """INIT_STARTUP then WAIT (left on the fake's first dual press) take a tick each, so the third tick
    runs STARTUP's setup."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _Recorder()
    setattr(modules["HMI"], "set_image_audio", set_image_audio)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=3)

    assert (main.HMI.Image.STARTUP, main.HMI.AudioPrompt.STARTUP) in set_image_audio.calls


def test_main_calls_pump_events_every_tick_across_states(monkeypatch):
    """pump_events() must run every tick regardless of state ("or the OS can mark
    the window as unresponsive", per main.py's own comment) -- confirmed by
    counting calls across several ticks that span multiple different states,
    not just checking it ran once during STARTUP.
    """
    modules = install_fake_main_modules(monkeypatch)
    pump_events = _Recorder()
    setattr(modules["HMI"], "pump_events", pump_events)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=7)

    # Confirm the run actually spanned multiple different states...
    assert (main.HMI.Image.STARTUP, main.HMI.AudioPrompt.STARTUP) in set_image_audio.calls
    assert (main.HMI.Image.KNEELING, main.HMI.AudioPrompt.KNEELING) in set_image_audio.calls
    # ...and pump_events() ran on every single one of those ticks, not just once.
    assert len(pump_events.calls) == 7


def test_main_pump_events_warning_does_not_disrupt_routing(monkeypatch):
    """WARNING_PYGAME_PUMP_FAILURE is deliberately absent from both
    ERROR_STATE_MAP and FATAL_ERRORS (see the static test above) -- confirm a
    live run with pump_events() failing on every tick still advances normally
    through the whole happy path, not just that the tables say it should.
    """
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["HMI"], "pump_events", lambda: ErrorCode.WARNING_PYGAME_PUMP_FAILURE)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.COMPRESSION, main.HMI.AudioPrompt.COMPRESSION) in set_image_audio.calls


def test_main_abort_state_is_terminal(monkeypatch):
    """Once ABORT is entered, nothing else should happen on later ticks: its
    setup ("Halt -- only a power cycle exits this state") must run exactly
    once, never re-triggered across many further ticks.
    """
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "init_motor", lambda: ErrorCode.ERROR_INIT_FAILURE)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    abort_entries = set_image_audio.calls.count((main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT))
    assert abort_entries == 1


def test_main_abort_keeps_retracting_after_retract_failure(monkeypatch):
    """ABORT's loop feeds retract_carriage() failures into the error system, which
    routes back to ABORT without re-running its setup, and keeps retracting."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "init_motor", lambda: ErrorCode.ERROR_INIT_FAILURE)
    retract_failures = _fail_n_times(3, ErrorCode.ERROR_MOTOR_FAILURE)
    retract_calls = {"count": 0}

    def retract():
        retract_calls["count"] += 1
        return retract_failures(), False

    setattr(modules["actuation"], "retract_carriage", retract)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=10)

    assert set_image_audio.calls.count((main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT)) == 1
    assert retract_calls["count"] > 3


# -------------------- motor check --------------------

def test_main_motor_check_failure_routes_to_abort_mid_run(monkeypatch):
    """actuation.check_motor() runs every tick, so the motor not responding aborts from a running state (here
    COMPRESSION), not just from the actuation calls that check the motor themselves."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, pause_pressed=False)
    compression_entry = (modules["HMI"].Image.COMPRESSION, modules["HMI"].AudioPrompt.COMPRESSION)

    def check_motor():
        if compression_entry in set_image_audio.calls:
            return ErrorCode.ERROR_MOTOR_FAILURE
        return ErrorCode.NORMAL_OPERATION

    setattr(modules["actuation"], "check_motor", check_motor)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=20)

    assert compression_entry in set_image_audio.calls
    assert set_image_audio.calls.count((main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT)) == 1


def test_main_motor_check_skipped_in_init_startup_and_abort(monkeypatch):
    """With the motor never responding: INIT_STARTUP still finishes (the check would fail it before the motor is up),
    WAIT's check routes to ABORT, and ABORT doesn't check again (a failing check there would `continue` every tick,
    skipping the tick's sleep and re-running ABORT's setup)."""
    modules = install_fake_main_modules(monkeypatch)
    init_sensors = _Recorder()
    setattr(modules["sensing"], "init_sensors", init_sensors)
    set_image_audio = _cascade_fakes(modules)

    class _TooManyMotorChecks(Exception):
        """Fails the test fast instead of hanging if ABORT busy-loops on the check."""

    check_calls = {"count": 0}

    def check_motor():
        check_calls["count"] += 1
        if check_calls["count"] > 5:
            raise _TooManyMotorChecks()
        return ErrorCode.ERROR_MOTOR_FAILURE

    setattr(modules["actuation"], "check_motor", check_motor)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=10)

    assert len(init_sensors.calls) == 1
    assert check_calls["count"] == 1
    assert set_image_audio.calls.count((main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT)) == 1


def test_main_advances_from_startup_when_next_pressed(monkeypatch):
    """With the Next button held down, each state's setup should run once and advance."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["HMI"], "next_button_pressed", lambda: (ErrorCode.NORMAL_OPERATION, True))
    set_image_audio = _Recorder()
    setattr(modules["HMI"], "set_image_audio", set_image_audio)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=5)

    assert (main.HMI.Image.STARTUP, main.HMI.AudioPrompt.STARTUP) in set_image_audio.calls
    assert (main.HMI.Image.UNFOLD_1, main.HMI.AudioPrompt.UNFOLD) in set_image_audio.calls


# -------------------- WAIT --------------------

def test_main_wait_stays_without_dual_press(monkeypatch):
    """WAIT only leaves on a dual press: Next or Pause alone doesn't start the run."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, next_pressed=True, pause_pressed=True)
    setattr(modules["HMI"], "both_buttons_pressed", lambda: (ErrorCode.NORMAL_OPERATION, False))

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert set_image_audio.calls == []


def test_main_wait_enables_both_buttons(monkeypatch):
    """WAIT enables both buttons on every tick (after INIT_STARTUP's), since a dual press can't register otherwise."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["HMI"], "both_buttons_pressed", lambda: (ErrorCode.NORMAL_OPERATION, False))
    enable_next = _Recorder()
    enable_pause = _Recorder()
    setattr(modules["HMI"], "enable_next_button", enable_next)
    setattr(modules["HMI"], "enable_pause_button", enable_pause)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=3)

    assert len(enable_next.calls) == 2
    assert len(enable_pause.calls) == 2


# -------------------- flow: remaining happy-path edges --------------------
# STARTUP -> UNFOLD_CUT_CLOTHES -> ALIGNMENT is covered above; these cover the
# rest of the chain: ALIGNMENT -> KNEELING -> ZEROING -> COMPRESSION
# -> PAUSE -> COMPRESSION (loop), and KNEEL_FAILURE -> ALIGNMENT.
# COMPRESSION_PREP is deprecated and no longer reached.

def test_main_flow_alignment_to_kneeling(monkeypatch):
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.KNEELING, main.HMI.AudioPrompt.KNEELING) in set_image_audio.calls


def test_main_flow_kneeling_to_zeroing(monkeypatch):
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.ZEROING, main.HMI.AudioPrompt.ZEROING) in set_image_audio.calls


def test_main_flow_zeroing_to_compression_when_finished(monkeypatch):
    """zeroing() returning ZEROING_FINISHED should advance straight to COMPRESSION, without COMPRESSION_PREP."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, zeroing_result=ErrorCode.ZEROING_FINISHED)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    calls = set_image_audio.calls
    compression = (main.HMI.Image.COMPRESSION, main.HMI.AudioPrompt.COMPRESSION)
    compression_prep = (main.HMI.Image.COMPRESSION_PREP, main.HMI.AudioPrompt.COMPRESSION_PREP)
    assert compression in calls
    assert compression_prep not in calls


def test_main_flow_zeroing_stays_while_not_finished(monkeypatch):
    """zeroing() returning plain NORMAL_OPERATION (still in progress) should not advance."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, zeroing_result=ErrorCode.NORMAL_OPERATION)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.ZEROING, main.HMI.AudioPrompt.ZEROING) in set_image_audio.calls
    assert (main.HMI.Image.COMPRESSION, main.HMI.AudioPrompt.COMPRESSION) not in set_image_audio.calls


def test_main_flow_zero_position_failure_after_zeroing_finished_routes_to_abort(monkeypatch):
    """zeroing() finishing only advances to COMPRESSION if sensing.zero_position()
    also succeeds right after -- a failure there should route to ABORT instead of
    silently advancing or getting stuck."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["sensing"], "zero_position", lambda: ErrorCode.ERROR_SENSOR_FAILURE)
    set_image_audio = _cascade_fakes(modules, zeroing_result=ErrorCode.ZEROING_FINISHED)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT) in set_image_audio.calls
    assert (main.HMI.Image.COMPRESSION, main.HMI.AudioPrompt.COMPRESSION) not in set_image_audio.calls


def test_main_flow_compression_to_pause_on_pause_button(monkeypatch):
    """Regression test: COMPRESSION must read the pause button (Stop), not Next, to
    enter PAUSE -- this was briefly wired to next_button_pressed() and has been fixed.

    Both buttons are held down: Next is what drives every earlier state
    forward to reach COMPRESSION in the first place, and Pause is the actual
    trigger being tested once there (see test_main_flow_compression_does_not_
    pause_on_next_button_alone for the isolated negative case).
    """
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, next_pressed=True, pause_pressed=True)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.PAUSE, main.HMI.AudioPrompt.PAUSE) in set_image_audio.calls


def test_main_flow_compression_does_not_pause_on_next_button_alone(monkeypatch):
    """The Next button alone (pause not pressed) must not enter PAUSE from COMPRESSION."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, next_pressed=True, pause_pressed=False)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.COMPRESSION, main.HMI.AudioPrompt.COMPRESSION) in set_image_audio.calls
    assert (main.HMI.Image.PAUSE, main.HMI.AudioPrompt.PAUSE) not in set_image_audio.calls


def test_main_flow_pause_to_compression_on_pause(monkeypatch):
    """Pause resumes straight back into COMPRESSION on Pause, without COMPRESSION_PREP."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    calls = set_image_audio.calls
    pause = (main.HMI.Image.PAUSE, main.HMI.AudioPrompt.PAUSE)
    compression = (main.HMI.Image.COMPRESSION, main.HMI.AudioPrompt.COMPRESSION)
    compression_prep = (main.HMI.Image.COMPRESSION_PREP, main.HMI.AudioPrompt.COMPRESSION_PREP)
    assert pause in calls
    assert compression in calls[calls.index(pause):]  # compressions restarted after the pause
    assert compression_prep not in calls


def _pause_entered(modules, set_image_audio) -> bool:
    """Whether PAUSE's setup has run, read from the set_image_audio recorder."""
    return modules["HMI"].Image.PAUSE in [image for image, _ in set_image_audio.calls]


def test_main_flow_pause_does_not_resume_on_next_alone(monkeypatch):
    """Next alone no longer resumes from PAUSE: it's only enabled there for the dual-press reset."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, next_pressed=True)
    # Pause is pressed to get into PAUSE, then never again
    setattr(modules["HMI"], "pause_button_pressed",
            lambda: (ErrorCode.NORMAL_OPERATION, not _pause_entered(modules, set_image_audio)))

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=20)

    calls = set_image_audio.calls
    pause = (main.HMI.Image.PAUSE, main.HMI.AudioPrompt.PAUSE)
    compression = (main.HMI.Image.COMPRESSION, main.HMI.AudioPrompt.COMPRESSION)
    assert pause in calls
    assert compression not in calls[calls.index(pause):]


def test_main_flow_pause_dual_press_resets_to_wait(monkeypatch):
    """A dual press in PAUSE goes to RESET_DEVICE instead of resuming, which retracts the carriage and
    returns to WAIT once retracted."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules)
    retract_calls = {"count": 0}

    def retract():
        retract_calls["count"] += 1
        return ErrorCode.NORMAL_OPERATION, retract_calls["count"] >= 3  # retracted on the third tick

    setattr(modules["actuation"], "retract_carriage", retract)
    # Dual press on the first read (WAIT) and once PAUSE is entered, so WAIT is left again after the reset
    both_calls = {"count": 0}

    def both_buttons_pressed():
        both_calls["count"] += 1
        return ErrorCode.NORMAL_OPERATION, both_calls["count"] == 1 or _pause_entered(modules, set_image_audio)

    setattr(modules["HMI"], "both_buttons_pressed", both_buttons_pressed)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=30)

    calls = set_image_audio.calls
    pause = (main.HMI.Image.PAUSE, main.HMI.AudioPrompt.PAUSE)
    compression = (main.HMI.Image.COMPRESSION, main.HMI.AudioPrompt.COMPRESSION)
    startup = (main.HMI.Image.STARTUP, main.HMI.AudioPrompt.STARTUP)
    first_pause = calls.index(pause)
    # The dual press beat the Pause press: no resume straight back into COMPRESSION after PAUSE...
    assert calls[first_pause + 1] == startup
    # ...the carriage was retracted until done, then WAIT started the run again from STARTUP
    assert retract_calls["count"] >= 3
    assert calls.count(startup) >= 2
    assert compression in calls[first_pause:]


def test_main_flow_pause_resume_waits_for_audio(monkeypatch):
    """PAUSE's buttons only turn on once its audio prompt has played through once, so it can't resume before
    then. Audio only stays unfinished once PAUSE is entered, since earlier states also wait on it."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules)
    setattr(modules["HMI"], "audio_finished", lambda: not _pause_entered(modules, set_image_audio))
    enable_pause = _Recorder()
    setattr(modules["HMI"], "enable_pause_button", enable_pause)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=20)

    calls = set_image_audio.calls
    pause = (main.HMI.Image.PAUSE, main.HMI.AudioPrompt.PAUSE)
    compression = (main.HMI.Image.COMPRESSION, main.HMI.AudioPrompt.COMPRESSION)
    assert pause in calls
    assert compression not in calls[calls.index(pause):]
    # Pause was turned on in WAIT and COMPRESSION, but never in PAUSE
    assert len(enable_pause.calls) == 2


def test_main_buttons_wait_for_audio_before_enabling(monkeypatch):
    """A state with an unfinished audio prompt neither turns its buttons on nor reads them, so Next held down
    can't advance it."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules)
    alignment = (modules["HMI"].Image.ALIGNMENT, modules["HMI"].AudioPrompt.ALIGNMENT)
    setattr(modules["HMI"], "audio_finished", lambda: alignment not in set_image_audio.calls)
    enable_next = _Recorder()
    setattr(modules["HMI"], "enable_next_button", enable_next)
    next_reads = {"count": 0}

    def next_button_pressed():
        next_reads["count"] += 1
        return ErrorCode.NORMAL_OPERATION, True

    setattr(modules["HMI"], "next_button_pressed", next_button_pressed)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=20)

    assert set_image_audio.calls[-1] == alignment  # stuck in ALIGNMENT
    # Next was turned on and read in WAIT (enable only) and UNFOLD_CUT_CLOTHES, but not in ALIGNMENT
    assert len(enable_next.calls) == 2
    assert next_reads["count"] == 1


def test_main_compression_pause_has_no_audio_lockout(monkeypatch):
    """Pause is turned on as soon as COMPRESSION starts, so compressions can be paused before their audio
    prompt has played through once."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules)
    compression = (modules["HMI"].Image.COMPRESSION, modules["HMI"].AudioPrompt.COMPRESSION)
    setattr(modules["HMI"], "audio_finished", lambda: compression not in set_image_audio.calls)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=20)

    pause = (main.HMI.Image.PAUSE, main.HMI.AudioPrompt.PAUSE)
    assert pause in set_image_audio.calls


def test_main_every_state_change_disables_both_buttons(monkeypatch):
    """Each state change (after INIT_STARTUP) turns both buttons off before the new state runs."""
    modules = install_fake_main_modules(monkeypatch)
    _cascade_fakes(modules, pause_pressed=False)
    events: list[str] = []
    setattr(modules["HMI"], "disable_next_button", lambda: events.append("disable_next") or ErrorCode.NORMAL_OPERATION)
    setattr(modules["HMI"], "disable_pause_button", lambda: events.append("disable_pause") or ErrorCode.NORMAL_OPERATION)
    setattr(modules["HMI"], "set_image_audio",
            lambda image, prompt: events.append(f"enter {image}") or ErrorCode.NORMAL_OPERATION)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=20)

    # INIT_STARTUP -> WAIT -> STARTUP -> UNFOLD -> ALIGNMENT -> KNEELING -> ZEROING -> COMPRESSION
    entered = [event for event in events if event.startswith("enter ")]
    assert entered == ["enter startup", "enter unfold_1", "enter alignment", "enter kneeling", "enter zeroing",
                       "enter compression"]
    # One disable pair per state change into WAIT and each of those six states, each just before the state's setup
    assert events.count("disable_next") == 7
    assert events.count("disable_pause") == 7
    for i, event in enumerate(events):
        if event.startswith("enter "):
            assert events[i - 2:i] == ["disable_next", "disable_pause"]


def test_main_pause_holds_at_zeroed_position_without_aborting(monkeypatch):
    """PAUSE sends the plunger back to the zeroed position once, in its setup, and leaves it there: its loop
    never calls abort_compressions(), which would send the plunger to the top of the ball screw instead."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules)
    # Pause is pressed to get into PAUSE, then never again, so PAUSE's loop keeps running
    setattr(modules["HMI"], "pause_button_pressed",
            lambda: (ErrorCode.NORMAL_OPERATION, not _pause_entered(modules, set_image_audio)))
    pause_compressions = _Recorder()
    setattr(modules["actuation"], "pause_compressions", pause_compressions)
    abort_compressions = _Recorder()
    setattr(modules["actuation"], "abort_compressions", abort_compressions)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=20)

    assert _pause_entered(modules, set_image_audio)
    assert set_image_audio.calls[-1] == (main.HMI.Image.PAUSE, main.HMI.AudioPrompt.PAUSE)  # still paused
    assert len(pause_compressions.calls) == 1
    assert abort_compressions.calls == []


def test_main_compression_restarts_waveform_on_every_entry(monkeypatch):
    """Every entry into COMPRESSION, including a resume from PAUSE, calls actuation.init_compressions(), so each
    run of compressions starts at the top of the waveform instead of wherever the clock happens to be."""
    modules = install_fake_main_modules(monkeypatch)
    _cascade_fakes(modules, pause_pressed=True)  # pause and resume back and forth
    init_compressions = {"count": 0}

    def fake_init_compressions():
        init_compressions["count"] += 1
        return ErrorCode.NORMAL_OPERATION, 0.0

    setattr(modules["actuation"], "init_compressions", fake_init_compressions)
    entries = _Recorder()
    setattr(modules["HMI"], "set_image_audio", entries)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=25)

    compression = (main.HMI.Image.COMPRESSION, main.HMI.AudioPrompt.COMPRESSION)
    assert entries.calls.count(compression) >= 2
    assert init_compressions["count"] == entries.calls.count(compression)


def test_main_wait_clears_screen_on_every_entry(monkeypatch):
    """WAIT blanks the screen when entered, both at power-up and after a reset from PAUSE."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules)
    setattr(modules["actuation"], "retract_carriage", lambda: (ErrorCode.NORMAL_OPERATION, True))
    both_calls = {"count": 0}

    def both_buttons_pressed():
        both_calls["count"] += 1
        return ErrorCode.NORMAL_OPERATION, both_calls["count"] == 1 or _pause_entered(modules, set_image_audio)

    setattr(modules["HMI"], "both_buttons_pressed", both_buttons_pressed)
    clear_screen = _Recorder()
    setattr(modules["HMI"], "clear_screen", clear_screen)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=30)

    startup = (main.HMI.Image.STARTUP, main.HMI.AudioPrompt.STARTUP)
    assert set_image_audio.calls.count(startup) >= 2  # WAIT was entered again after the reset
    assert len(clear_screen.calls) == set_image_audio.calls.count(startup)


def test_main_wait_clear_screen_failure_routes_to_abort(monkeypatch):
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules)
    setattr(modules["HMI"], "clear_screen", lambda: ErrorCode.ERROR_PYGAME_FAILURE)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=10)

    assert set_image_audio.calls == [(main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT)]


def test_main_flow_kneel_failure_to_alignment_on_next(monkeypatch):
    """Kneel failure resumes into ALIGNMENT (re-confirm position), not COMPRESSION_PREP.

    Forces the kneel failure from zeroing_result rather than from init_motor
    (as test_main_routes_kneel_failure_to_kneel_failure_state does), so the
    happy-path cascade naturally passes through ALIGNMENT once *before* the
    failure fires -- letting this test distinguish "landed back on ALIGNMENT"
    from "never left ALIGNMENT in the first place" by requiring two entries.
    """
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, zeroing_result=ErrorCode.ERROR_IMU_KNEEL_FAILURE)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.KNEEL_FAILURE, main.HMI.AudioPrompt.KNEEL_FAILURE) in set_image_audio.calls
    alignment_entries = set_image_audio.calls.count(
        (main.HMI.Image.ALIGNMENT, main.HMI.AudioPrompt.ALIGNMENT)
    )
    assert alignment_entries >= 2


def test_main_flow_kneel_failure_stays_without_next_and_has_no_ongoing_monitoring(monkeypatch):
    """KNEEL_FAILURE intentionally requires only the operator's acknowledgement
    (Next) to return to ALIGNMENT -- its loop does no ongoing sensor/actuation
    monitoring beyond the one-time setup call to pause_compressions(). This is
    confirmed-correct current behavior, not a bug -- locked in as a regression
    test so a future change can't silently reintroduce per-tick monitoring, or
    drop the Next-only exit, without a test catching it.
    """
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "init_motor", lambda: ErrorCode.ERROR_IMU_KNEEL_FAILURE)
    pause_compressions = _Recorder()
    setattr(modules["actuation"], "pause_compressions", pause_compressions)
    setattr(modules["HMI"], "next_button_pressed", lambda: (ErrorCode.NORMAL_OPERATION, False))
    set_image_audio = _Recorder()
    setattr(modules["HMI"], "set_image_audio", set_image_audio)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=10)

    assert (main.HMI.Image.KNEEL_FAILURE, main.HMI.AudioPrompt.KNEEL_FAILURE) in set_image_audio.calls
    assert (main.HMI.Image.ALIGNMENT, main.HMI.AudioPrompt.ALIGNMENT) not in set_image_audio.calls
    assert len(pause_compressions.calls) == 1  # only the one-time setup call, never repeated per tick


# -------------------- flow: error-driven edges --------------------
# Each of these forces a specific state's own function to return the error,
# rather than forcing it generically from init_motor (as the fatal/kneel
# tests above do), to exercise that state's own if/continue handling of the
# error before the generic ERROR_STATE_MAP dispatch takes over.

def test_main_flow_battery_failure_during_startup_routes_to_abort(monkeypatch):
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["sensing"], "battery_check", lambda: ErrorCode.ERROR_LOW_BATTERY)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=5)

    assert (main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT) in set_image_audio.calls


def test_main_flow_zeroing_failure_routes_to_abort(monkeypatch):
    """Timeout and max-extension both surface from actuation.zeroing() as the same
    ERROR_ZEROING_FAILURE code (see conversation); main.py just needs to route it."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, zeroing_result=ErrorCode.ERROR_ZEROING_FAILURE)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT) in set_image_audio.calls


def test_main_flow_sensor_failure_during_zeroing_routes_to_abort(monkeypatch):
    """ZEROING's loop checks `error not in (NORMAL, ZEROING_FINISHED)` before the
    generic dispatch -- a sensor failure must not be mistaken for either."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, zeroing_result=ErrorCode.ERROR_SENSOR_FAILURE)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT) in set_image_audio.calls


def test_main_flow_imu_kneel_during_zeroing_routes_to_kneel_failure(monkeypatch):
    """All three states that call read_sensors() (Zeroing, Compression, Pause) can
    reach KNEEL_FAILURE on an IMU-kneel code -- see the paired tests below for
    Compression and Pause. actuation.zeroing() passes any read_sensors() result
    through unmodified, so this is the simplest of the three to trigger."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, zeroing_result=ErrorCode.ERROR_IMU_KNEEL_FAILURE)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.KNEEL_FAILURE, main.HMI.AudioPrompt.KNEEL_FAILURE) in set_image_audio.calls


def test_main_flow_imu_kneel_during_compression_routes_to_kneel_failure(monkeypatch):
    """compressions() special-cases ERROR_IMU_KNEEL_FAILURE and passes it through,
    unlike other sensor failures which it converts to ERROR_SENSOR_FAILURE (see
    test_actuation.py for that distinction at the actuation layer)."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "compressions", lambda: ErrorCode.ERROR_IMU_KNEEL_FAILURE)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.KNEEL_FAILURE, main.HMI.AudioPrompt.KNEEL_FAILURE) in set_image_audio.calls


def test_main_flow_imu_kneel_during_pause_routes_to_kneel_failure(monkeypatch):
    """pause_compressions() special-cases ERROR_IMU_KNEEL_FAILURE the same way
    compressions() does (see test_actuation.py).

    pause_compressions() is called from both PAUSE's setup and KNEEL_FAILURE's
    own setup, so this fails it *persistently* (every call, not just the
    first from PAUSE) to prove KNEEL_FAILURE's setup tolerates seeing the
    same code again instead of re-routing into itself forever -- previously
    an infinite busy-loop that never reached time.sleep() (see conversation).
    """
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "pause_compressions", lambda: ErrorCode.ERROR_IMU_KNEEL_FAILURE)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.KNEEL_FAILURE, main.HMI.AudioPrompt.KNEEL_FAILURE) in set_image_audio.calls
    # Proceeding past setup (Next -> ALIGNMENT) despite the persistent failure
    # is what actually proves this isn't a busy-loop, not just that the
    # screen eventually shows -- a livelocked run would never get here either.
    alignment_entries = set_image_audio.calls.count(
        (main.HMI.Image.ALIGNMENT, main.HMI.AudioPrompt.ALIGNMENT)
    )
    assert alignment_entries >= 2


@pytest.mark.parametrize("during", ["zeroing", "compression"])
def test_main_flow_shove_routes_to_kneel_failure(monkeypatch, during):
    """A shove (ERROR_IMU_SHOVE, passed through by actuation like a kneel failure) gets the kneel failure's recovery."""
    modules = install_fake_main_modules(monkeypatch)
    if during == "zeroing":
        set_image_audio = _cascade_fakes(modules, zeroing_result=ErrorCode.ERROR_IMU_SHOVE)
    else:
        setattr(modules["actuation"], "compressions", lambda: ErrorCode.ERROR_IMU_SHOVE)
        set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.KNEEL_FAILURE, main.HMI.AudioPrompt.KNEEL_FAILURE) in set_image_audio.calls
    assert (main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT) not in set_image_audio.calls


def test_main_flow_shove_during_pause_routes_to_kneel_failure_without_looping(monkeypatch):
    """Like test_main_flow_imu_kneel_during_pause_routes_to_kneel_failure: KNEEL_FAILURE's setup also calls
    pause_compressions(), and a shove still showing there mustn't re-route into KNEEL_FAILURE forever."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "pause_compressions", lambda: ErrorCode.ERROR_IMU_SHOVE)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.KNEEL_FAILURE, main.HMI.AudioPrompt.KNEEL_FAILURE) in set_image_audio.calls
    alignment_entries = set_image_audio.calls.count((main.HMI.Image.ALIGNMENT, main.HMI.AudioPrompt.ALIGNMENT))
    assert alignment_entries >= 2


def test_main_flow_other_pause_compressions_failure_routes_to_abort(monkeypatch):
    """The tolerance added to KNEEL_FAILURE's setup is specific to
    ERROR_IMU_KNEEL_FAILURE -- pause_compressions() failing with anything else
    (e.g. a motor fault) must still re-route via the generic ERROR_STATE_MAP
    dispatch to ABORT, not get swallowed the same way, and not loop forever
    either (PAUSE's own setup is what calls it here, but the check that
    matters -- ERROR_MOTOR_FAILURE not in (NORMAL, IMU_KNEEL) -- is identical
    if KNEEL_FAILURE's setup calls the same failing function instead).
    """
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "pause_compressions", lambda: ErrorCode.ERROR_MOTOR_FAILURE)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT) in set_image_audio.calls
    assert (main.HMI.Image.KNEEL_FAILURE, main.HMI.AudioPrompt.KNEEL_FAILURE) not in set_image_audio.calls


def test_main_flow_sensor_failure_during_compression_routes_to_abort(monkeypatch):
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "compressions", lambda: ErrorCode.ERROR_SENSOR_FAILURE)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT) in set_image_audio.calls


def test_main_flow_sensor_failure_during_pause_routes_to_abort(monkeypatch):
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "pause_compressions", lambda: ErrorCode.ERROR_SENSOR_FAILURE)
    set_image_audio = _cascade_fakes(modules)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=15)

    assert (main.HMI.Image.ABORT, main.HMI.AudioPrompt.ABORT) in set_image_audio.calls


# -------------------- CPR timer --------------------

def test_main_cpr_timer_holds_while_paused_and_resumes_from_total(monkeypatch):
    """The CPR timer counts only while in COMPRESSION: pausing banks the time so far, and the
    next run of compressions picks up from that total instead of restarting at zero."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, pause_pressed=False)

    # Pause is pressed on every 3rd read, so each run of compressions lasts 3 ticks
    pause_reads = {"count": 0}
    def pause_button_pressed():
        pause_reads["count"] += 1
        return ErrorCode.NORMAL_OPERATION, pause_reads["count"] % 3 == 0
    setattr(modules["HMI"], "pause_button_pressed", pause_button_pressed)

    # Log timer draws, and mark where each run of compressions starts
    events = []
    def draw_timer(elapsed_sec):
        events.append(elapsed_sec)
        return ErrorCode.NORMAL_OPERATION
    setattr(modules["HMI"], "draw_timer", draw_timer)
    def record_image(image, prompt):
        if image == modules["HMI"].Image.COMPRESSION:
            events.append("run")
        return set_image_audio(image, prompt)
    setattr(modules["HMI"], "set_image_audio", record_image)

    import main
    # Fake clock: each tick takes exactly 1 s, so a 3-tick run of compressions banks 2 s
    # (the time from its first tick to the tick Pause is read on)
    clock = {"t": 0.0}
    monkeypatch.setattr(main.time, "monotonic", lambda: clock["t"])
    ticks = {"count": 0}
    def fake_sleep(seconds):
        clock["t"] += 1.0
        ticks["count"] += 1
        if ticks["count"] >= 30:
            raise _StopMainLoop()
    monkeypatch.setattr(main.time, "sleep", fake_sleep)
    try:
        main.main()
    except _StopMainLoop:
        pass

    # Paused time (PAUSE ticks) never counts
    assert events[:9] == ["run", 0, 1, 2, "run", 2, 3, 4, "run"]


def test_main_cpr_timer_holds_through_kneel_failure_and_resumes_from_total(monkeypatch):
    """A kneel failure stops the CPR timer the same way a pause does: the interrupted run is
    banked, and once compressions restart (after re-alignment and zeroing) the timer
    carries on from that total."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, pause_pressed=False)

    # Every 3rd compressions() call trips a kneel failure, so each run of compressions lasts 3 ticks
    compression_calls = {"count": 0}
    def compressions():
        compression_calls["count"] += 1
        if compression_calls["count"] % 3 == 0:
            return ErrorCode.ERROR_IMU_KNEEL_FAILURE
        return ErrorCode.NORMAL_OPERATION
    setattr(modules["actuation"], "compressions", compressions)

    events = []
    def draw_timer(elapsed_sec):
        events.append(elapsed_sec)
        return ErrorCode.NORMAL_OPERATION
    setattr(modules["HMI"], "draw_timer", draw_timer)
    def record_image(image, prompt):
        if image in (modules["HMI"].Image.COMPRESSION, modules["HMI"].Image.KNEEL_FAILURE):
            events.append(image)
        return set_image_audio(image, prompt)
    setattr(modules["HMI"], "set_image_audio", record_image)

    import main
    # Fake clock: each tick takes exactly 1 s. The tick a kneel failure is returned on skips the
    # tick's sleep, so KNEEL_FAILURE's setup runs at the same time and banks 2 s per run
    clock = {"t": 0.0}
    monkeypatch.setattr(main.time, "monotonic", lambda: clock["t"])
    ticks = {"count": 0}
    def fake_sleep(seconds):
        clock["t"] += 1.0
        ticks["count"] += 1
        if ticks["count"] >= 40:
            raise _StopMainLoop()
    monkeypatch.setattr(main.time, "sleep", fake_sleep)
    try:
        main.main()
    except _StopMainLoop:
        pass

    run, kneel = main.HMI.Image.COMPRESSION, main.HMI.Image.KNEEL_FAILURE
    # Time spent in KNEEL_FAILURE and back through alignment/zeroing never counts
    assert events[:8] == [run, 0, 1, kneel, run, 2, 3, kneel]


def _run_main_with_clock(monkeypatch: pytest.MonkeyPatch, main, max_ticks: int, tick_sec: float) -> list[float]:
    """Run main.main() for max_ticks ticks on a fake clock that advances tick_sec per tick. Returns each sleep's arg."""
    clock = {"t": 0.0}
    sleeps: list[float] = []
    monkeypatch.setattr(main.time, "monotonic", lambda: clock["t"])

    def fake_sleep(seconds: float) -> None:
        sleeps.append(seconds)
        clock["t"] += tick_sec
        if len(sleeps) >= max_ticks:
            raise _StopMainLoop()

    monkeypatch.setattr(main.time, "sleep", fake_sleep)
    try:
        main.main()
    except _StopMainLoop:
        pass
    return sleeps


def test_main_cpr_timer_redraws_only_when_second_changes(monkeypatch):
    """The CPR timer is drawn on COMPRESSION's first loop tick, then only redrawn when the displayed second changes."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, pause_pressed=False)
    draw_timer = _Recorder()
    setattr(modules["HMI"], "draw_timer", draw_timer)

    import main
    _run_main_with_clock(monkeypatch, main, max_ticks=20, tick_sec=0.0)  # frozen clock: the second never changes

    assert set_image_audio.calls[-1] == (main.HMI.Image.COMPRESSION, main.HMI.AudioPrompt.COMPRESSION)
    assert draw_timer.calls == [(0,)]


def test_main_reset_device_zeroes_cpr_timer(monkeypatch):
    """RESET_DEVICE zeroes the CPR timer, so the next run of compressions after WAIT counts from 0 again."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules, pause_pressed=False)
    setattr(modules["actuation"], "retract_carriage", lambda: (ErrorCode.NORMAL_OPERATION, True))
    # Pause on every 3rd read, so each run of compressions lasts 3 ticks (2 s on the 1 s/tick clock)
    pause_reads = {"count": 0}

    def pause_button_pressed() -> tuple[ErrorCode, bool]:
        pause_reads["count"] += 1
        return ErrorCode.NORMAL_OPERATION, pause_reads["count"] % 3 == 0

    setattr(modules["HMI"], "pause_button_pressed", pause_button_pressed)
    # Dual press in WAIT and in every PAUSE, so each pause resets the device
    both_calls = {"count": 0}

    def both_buttons_pressed() -> tuple[ErrorCode, bool]:
        both_calls["count"] += 1
        return ErrorCode.NORMAL_OPERATION, both_calls["count"] == 1 or _pause_entered(modules, set_image_audio)

    setattr(modules["HMI"], "both_buttons_pressed", both_buttons_pressed)
    events: list[object] = []

    def draw_timer(elapsed_sec: int) -> ErrorCode:
        events.append(elapsed_sec)
        return ErrorCode.NORMAL_OPERATION

    setattr(modules["HMI"], "draw_timer", draw_timer)

    def record_image(image: str, prompt: str) -> ErrorCode:
        if image == modules["HMI"].Image.COMPRESSION:
            events.append("run")
        return set_image_audio(image, prompt)

    setattr(modules["HMI"], "set_image_audio", record_image)

    import main
    _run_main_with_clock(monkeypatch, main, max_ticks=40, tick_sec=1.0)

    # Without the reset, the second run would pick up from 2
    assert events[:6] == ["run", 0, 1, 2, "run", 0]


def test_main_sleeps_out_rest_of_tick(monkeypatch):
    """Each tick sleeps LOOP_TICK_SEC (20 ms) minus the time the tick took, and never a negative amount."""
    install_fake_main_modules(monkeypatch)
    import main
    assert main.LOOP_TICK_SEC == 0.02

    sleeps = _run_main_with_clock(monkeypatch, main, max_ticks=5, tick_sec=0.0)  # ticks take no time
    assert sleeps == [main.LOOP_TICK_SEC] * 5

    # Every monotonic() read advances 1 s, so every tick overruns
    clock = {"t": 0.0}

    def slow_monotonic() -> float:
        clock["t"] += 1.0
        return clock["t"]

    monkeypatch.setattr(main.time, "monotonic", slow_monotonic)
    overrun_sleeps: list[float] = []

    def fake_sleep(seconds: float) -> None:
        overrun_sleeps.append(seconds)
        if len(overrun_sleeps) >= 5:
            raise _StopMainLoop()

    monkeypatch.setattr(main.time, "sleep", fake_sleep)
    try:
        main.main()
    except _StopMainLoop:
        pass
    assert overrun_sleeps == [0] * 5


def test_main_unfold_animation_cycles_frames_without_restarting_audio(monkeypatch):
    """UNFOLD_CUT_CLOTHES shows the next UNFOLD_FRAMES frame (wrapping) every UNFOLD_FRAME_SEC with set_image, so its
    audio prompt starts only once, on entry."""
    modules = install_fake_main_modules(monkeypatch)
    set_image_audio = _cascade_fakes(modules)
    unfold = (modules["HMI"].Image.UNFOLD_1, modules["HMI"].AudioPrompt.UNFOLD)
    setattr(modules["HMI"], "audio_finished", lambda: unfold not in set_image_audio.calls)  # stay in UNFOLD
    frames: list[tuple[float, str]] = []

    import main

    def set_image(image: str) -> ErrorCode:
        frames.append((main.time.monotonic(), image))
        return ErrorCode.NORMAL_OPERATION

    setattr(modules["HMI"], "set_image", set_image)
    _run_main_with_clock(monkeypatch, main, max_ticks=20, tick_sec=0.25)

    image = main.HMI.Image
    assert set_image_audio.calls == [(image.STARTUP, main.HMI.AudioPrompt.STARTUP), unfold]
    assert [frame for _, frame in frames[:5]] == [image.UNFOLD_2, image.UNFOLD_3, image.UNFOLD_4, image.UNFOLD_1,
                                                   image.UNFOLD_2]
    times = [t for t, _ in frames]
    assert all(later - earlier == main.UNFOLD_FRAME_SEC for earlier, later in zip(times, times[1:]))


def test_main_wait_buttons_wait_for_audio(monkeypatch):
    """WAIT turns its buttons on (and reads the dual press) only once the last audio prompt has finished."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["HMI"], "audio_finished", lambda: False)
    enable_next = _Recorder()
    enable_pause = _Recorder()
    setattr(modules["HMI"], "enable_next_button", enable_next)
    setattr(modules["HMI"], "enable_pause_button", enable_pause)
    set_image_audio = _Recorder()
    setattr(modules["HMI"], "set_image_audio", set_image_audio)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=10)

    assert enable_next.calls == []
    assert enable_pause.calls == []
    assert set_image_audio.calls == []  # the fake's first dual press was never read, so STARTUP never ran


def test_main_abort_retracts_and_sleeps_every_tick_despite_failures(monkeypatch):
    """ABORT calls retract_carriage() once per tick even while it keeps failing: no continue, so every tick sleeps."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "init_motor", lambda: ErrorCode.ERROR_INIT_FAILURE)  # first tick: no sleep
    retract_calls = {"count": 0}

    def retract() -> tuple[ErrorCode, bool]:
        retract_calls["count"] += 1
        return ErrorCode.ERROR_MOTOR_FAILURE, False

    setattr(modules["actuation"], "retract_carriage", retract)

    import main
    _run_main_for_ticks(monkeypatch, main, max_ticks=10)

    assert retract_calls["count"] == 10  # one per sleep, every slept tick spent in ABORT


def test_main_abort_setup_fatal_error_exits(monkeypatch):
    """ABORT's setup still checks errors, so a fatal one there ends the loop and exits."""
    modules = install_fake_main_modules(monkeypatch)
    setattr(modules["actuation"], "init_motor", lambda: ErrorCode.ERROR_INIT_FAILURE)
    # Fails in ABORT's setup only, not in the shutdown sequence's abort
    setattr(modules["actuation"], "abort_compressions", _fail_n_times(1, ErrorCode.ERROR_PI_DAEMON_FAILURE))

    import main
    with pytest.raises(SystemExit) as exc_info:
        main.main()

    assert exc_info.value.code == 1


def test_main_logs_to_console_and_file(monkeypatch):
    """configure_logging() logs every level (DEBUG and up) to both the console and LOG_FILE."""
    install_fake_main_modules(monkeypatch)
    import main
    config: dict = {}
    monkeypatch.setattr(main.logging, "basicConfig", lambda **kwargs: config.update(kwargs))
    file_handler = main.logging.NullHandler()  # conftest already keeps FileHandler off disk; this records its path
    file_paths: list[object] = []
    monkeypatch.setattr(main.logging, "FileHandler", lambda path: file_paths.append(path) or file_handler)

    main.configure_logging()

    assert config["level"] == main.logging.DEBUG
    assert file_paths == [main.LOG_FILE]
    assert file_handler in config["handlers"]
    assert any(type(handler) is main.logging.StreamHandler for handler in config["handlers"])
