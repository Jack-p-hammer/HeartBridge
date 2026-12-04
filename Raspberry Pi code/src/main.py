# main.py

# External imports
import time
import sys
import logging
import threading
from typing import TextIO
from datetime import datetime
from pathlib import Path

# Internal imports
import sensing
import actuation
import HMI
from Enums.error_codes import ErrorCode
from Enums.states import CPRState


LOOP_TICK_SEC = 0.02  # 20ms per tick, 50 Hz

# Unfold animation frames, cycled every UNFOLD_FRAME_SEC
UNFOLD_FRAMES = [HMI.Image.UNFOLD_1, HMI.Image.UNFOLD_2, HMI.Image.UNFOLD_3, HMI.Image.UNFOLD_4]
UNFOLD_FRAME_SEC = 0.5  # 2 frames per second

# Logs/ in the project root (2x parent of this file)
LOG_DIR = Path(__file__).resolve().parent.parent / "Logs"
LOG_DIR.mkdir(parents=True, exist_ok=True)
RUN_TIMESTAMP = datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
LOG_FILE = LOG_DIR / f"heartBridge_{RUN_TIMESTAMP}.log"
# IMU reads during zeroing, compressions and pause (see sensing.py). Plot with scripts/plot_imu_log.py
IMU_LOG_FILE = LOG_DIR / f"imu_{RUN_TIMESTAMP}.csv"
# Linux can hold about 30 s of log writes in memory, all lost on a power cut. So LOG_FILE is saved to the SD card on
# every state change and at least this often, like the IMU log (see sensing._request_imu_log_fsync())
LOG_FSYNC_SEC: float = sensing.IMU_LOG_FSYNC_SEC

# LOG_FILE save state, see request_log_fsync()
_log_stream: TextIO | None = None  # LOG_FILE's open stream, None if logging isn't configured
_log_last_fsync: float = 0.0  # time.monotonic() of the last save to the SD card
_log_fsync_thread: threading.Thread | None = None

# Recoverable errors and the state each one forces the machine into
ERROR_STATE_MAP = {
    ErrorCode.ERROR_INIT_FAILURE:           CPRState.ABORT,
    ErrorCode.ERROR_SENSOR_FAILURE:         CPRState.ABORT,
    ErrorCode.ERROR_IMU_KNEEL_FAILURE:      CPRState.KNEEL_FAILURE,
    ErrorCode.ERROR_IMU_SHOVE:              CPRState.KNEEL_FAILURE,  # moved off position, so the same pause and realign
    ErrorCode.ERROR_ZEROING_FAILURE:        CPRState.ABORT,
    ErrorCode.ERROR_LOW_BATTERY:            CPRState.ABORT,
    ErrorCode.ERROR_MOTOR_FAILURE:          CPRState.ABORT,
    ErrorCode.ERROR_PYGAME_FAILURE:         CPRState.ABORT,
}

# Errors that end the main loop and exit the process
FATAL_ERRORS = {
    ErrorCode.EXIT_UNKNOWN, 
    ErrorCode.ERROR_PYGAME_INIT_FAILURE,
    ErrorCode.ERROR_PI_DAEMON_FAILURE,
    ErrorCode.ERROR_UNKNOWN_IMAGE,
}


def configure_logging():
    """Log every level to both the console and LOG_FILE, e.g. "2026-05-10 12:00:00 - DEBUG - Sensors initialized"."""
    global _log_stream
    file_handler: logging.Handler = logging.FileHandler(LOG_FILE)
    _log_stream = getattr(file_handler, "stream", None)  # Kept for request_log_fsync()
    logging.basicConfig(
        level=logging.DEBUG,
        format="%(asctime)s - %(levelname)s - %(message)s",
        datefmt="%Y-%m-%d %H:%M:%S",
        handlers=[
            logging.StreamHandler(),            # console
            file_handler,                       # log file
        ]
    )


def request_log_fsync() -> None:
    """Save LOG_FILE to the SD card (os.fsync) in a background thread, the same way as the IMU log: an fsync can take
    tens of ms, longer than a main loop tick. Skipped if the last one is still running; the next one covers what it missed.
    """
    global _log_last_fsync, _log_fsync_thread
    _log_last_fsync = time.monotonic()
    if _log_stream is None:
        return
    if _log_fsync_thread is not None and _log_fsync_thread.is_alive():
        return
    _log_fsync_thread = threading.Thread(target=sensing._fsync_quietly, args=(_log_stream.fileno(),), daemon=True,
                                         name="log-fsync")
    _log_fsync_thread.start()


def main():
    """Run the main state-machine loop for the CPR machine."""
    configure_logging()

    state = CPRState.INIT_STARTUP
    prev_state = None
    error = ErrorCode.NORMAL_OPERATION

    # Total CPR time: time in COMPRESSION summed over all runs. Pause and kneel failure freeze it, RESET_DEVICE zeroes it
    cpr_elapsed_sec: float = 0.0
    compression_start: float | None = None  # time.monotonic() at the start of the current run, None while not compressing
    shown_sec: int | None = None  # Whole seconds drawn on the timer, None to force a redraw

    # Unfold animation position, reset on entering UNFOLD_CUT_CLOTHES
    frame_idx: int = 0
    last_frame_time: float = 0.0  # time.monotonic() when the current frame was shown

    while error not in FATAL_ERRORS:
        loop_start = time.monotonic()

        # Route a recoverable error to its state. States reach this by `continue`-ing on any error
        if error in ERROR_STATE_MAP:
            logging.warning(f"Error occurred: {error}, forcing state to {ERROR_STATE_MAP[error]}")
            state = ERROR_STATE_MAP[error]
            error = ErrorCode.NORMAL_OPERATION
            
        # Every tick in every state, or the OS can mark the window unresponsive. Only returns warnings, so no check
        error = HMI.pump_events()

        # The motor not responding aborts from every state. Skipped in INIT_STARTUP, before the motor is up (it only
        # leaves once battery_check() passes, which needs a moteus reply), and in ABORT, where this leads
        if state not in (CPRState.INIT_STARTUP, CPRState.ABORT):
            error = actuation.check_motor()
            if error != ErrorCode.NORMAL_OPERATION: continue

        # --- State machine ---
        # Each state runs its setup on entry (state != prev_state), then its loop every tick until it exits.
        # current_state is fixed for the tick, since state can change mid-tick
        current_state = state

        # Every state change turns off both buttons. Each state turns its own back on (and reads them) only once its
        # audio prompt has played through once, except Pause in COMPRESSION, which is on from the start.
        # Skipped in INIT_STARTUP, before the buttons' GPIO is initialized
        if current_state != prev_state and current_state != CPRState.INIT_STARTUP:
            error = HMI.disable_next_button()
            if error != ErrorCode.NORMAL_OPERATION: continue
            error = HMI.disable_pause_button()
            if error != ErrorCode.NORMAL_OPERATION: continue

        match(current_state):
            case(CPRState.INIT_STARTUP):
                # Power-cycle setup, then straight to WAIT
                if state != prev_state:
                    error = HMI.init_Pi()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error = actuation.init_motor()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error = actuation.init_steppers(HMI.get_pi())
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error = HMI.init_HMI(HMI.get_pi())
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error = sensing.init_sensors(actuation.get_motor_controller(), HMI.get_pi(), IMU_LOG_FILE)
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error = sensing.battery_check()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    state = CPRState.WAIT
                    
            case(CPRState.WAIT):
                # Wait for Next and Pause pressed together to start
                if state != prev_state:
                    error = HMI.clear_screen()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    logging.debug("Press Next and Pause together to start")

                # Loop
                # Both buttons must be on for a dual press to register. WAIT has no audio of its own, so this waits on
                # whatever prompt was last playing (none after power-up)
                if HMI.audio_finished():
                    error = HMI.enable_next_button()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error = HMI.enable_pause_button()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error, both_pressed = HMI.both_buttons_pressed()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    if both_pressed:
                        logging.info("Next and Pause pressed together, starting")
                        state = CPRState.STARTUP

            case(CPRState.STARTUP):
                # Setup
                if state != prev_state:
                    error = HMI.set_image_audio(HMI.Image.STARTUP, HMI.AudioPrompt.STARTUP)
                    if error != ErrorCode.NORMAL_OPERATION: continue

                # Loop
                if HMI.audio_finished():
                    state = CPRState.UNFOLD_CUT_CLOTHES

            case(CPRState.UNFOLD_CUT_CLOTHES):
                # Setup
                if state != prev_state:
                    frame_idx = 0
                    last_frame_time = time.monotonic()
                    error = HMI.set_image_audio(UNFOLD_FRAMES[frame_idx], HMI.AudioPrompt.UNFOLD)
                    if error != ErrorCode.NORMAL_OPERATION: continue

                # Loop
                # Advance the animation with set_image, so the audio prompt isn't restarted
                if time.monotonic() - last_frame_time >= UNFOLD_FRAME_SEC:
                    frame_idx = (frame_idx + 1) % len(UNFOLD_FRAMES)
                    last_frame_time = time.monotonic()
                    error = HMI.set_image(UNFOLD_FRAMES[frame_idx])
                    if error != ErrorCode.NORMAL_OPERATION: continue

                # Next is only enabled once the audio prompt has played through once
                if HMI.audio_finished():
                    error = HMI.enable_next_button()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error, next_pressed = HMI.next_button_pressed()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    if next_pressed:
                        state = CPRState.ALIGNMENT

            case(CPRState.ALIGNMENT):
                # Setup
                if state != prev_state:
                    error = HMI.enable_lasers()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error = HMI.set_image_audio(HMI.Image.ALIGNMENT, HMI.AudioPrompt.ALIGNMENT)
                    if error != ErrorCode.NORMAL_OPERATION: continue

                # Loop
                # Next is only enabled once the audio prompt has played through once
                if HMI.audio_finished():
                    error = HMI.enable_next_button()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error, next_pressed = HMI.next_button_pressed()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    if next_pressed:
                        error = HMI.disable_lasers()
                        if error != ErrorCode.NORMAL_OPERATION: continue
                        state = CPRState.KNEELING

            case(CPRState.KNEELING):
                # Setup
                if state != prev_state:
                    error = HMI.set_image_audio(HMI.Image.KNEELING, HMI.AudioPrompt.KNEELING)
                    if error != ErrorCode.NORMAL_OPERATION: continue

                # Loop
                # Next is only enabled once the audio prompt has played through once
                if HMI.audio_finished():
                    error = HMI.enable_next_button()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error, next_pressed = HMI.next_button_pressed()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    if next_pressed:
                        state = CPRState.ZEROING

            case(CPRState.ZEROING):
                # Setup
                if state != prev_state:
                    error = HMI.set_image_audio(HMI.Image.ZEROING, HMI.AudioPrompt.ZEROING)
                    if error != ErrorCode.NORMAL_OPERATION: continue

                    error = actuation.init_zeroing()
                    if error != ErrorCode.NORMAL_OPERATION: continue

                # Loop
                # Zero until actuation reports ZEROING_FINISHED
                error = actuation.zeroing()
                if error not in (ErrorCode.NORMAL_OPERATION, ErrorCode.ZEROING_FINISHED): continue

                if error == ErrorCode.ZEROING_FINISHED:
                    error = sensing.zero_position()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    state = CPRState.COMPRESSION

            case(CPRState.COMPRESSION_PREP):
                # DEPRECATED: no longer reached, ZEROING goes straight to COMPRESSION
                # Setup
                if state != prev_state:
                    logging.warning("COMPRESSION_PREP state is deprecated and should not be used. why are we here?")

                    error, compression_start = actuation.init_compressions()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    
                    error = HMI.set_image_audio(HMI.Image.COMPRESSION_PREP, HMI.AudioPrompt.COMPRESSION_PREP)
                    if error != ErrorCode.NORMAL_OPERATION: continue

                # Loop
                if HMI.audio_finished():
                    state = CPRState.COMPRESSION

            case(CPRState.COMPRESSION):
                # Setup
                if state != prev_state:
                    # No audio lockout on Pause: compressions must be pausable right away
                    error = HMI.enable_pause_button()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error = HMI.set_image_audio(HMI.Image.COMPRESSION, HMI.AudioPrompt.COMPRESSION)
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    # Restarts the waveform on every entry. The timer is drawn on the first loop tick
                    error, compression_start = actuation.init_compressions()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    shown_sec = None

                # Loop
                error = actuation.compressions()
                if error != ErrorCode.NORMAL_OPERATION: continue

                # Setup always sets this; only narrows the type
                if compression_start is None:
                    compression_start = time.monotonic()

                # Redraw only when the displayed second changes
                run_sec = time.monotonic() - compression_start
                total_sec = int(cpr_elapsed_sec + run_sec)
                if total_sec != shown_sec:
                    error = HMI.draw_timer(total_sec)
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    shown_sec = total_sec

                error, pause_pressed = HMI.pause_button_pressed()
                if error != ErrorCode.NORMAL_OPERATION: continue
                if pause_pressed:
                    # Bank this run so the timer resumes from the total
                    cpr_elapsed_sec += time.monotonic() - compression_start
                    compression_start = None
                    logging.info(f"CPR paused at {cpr_elapsed_sec:.1f} s total")
                    state = CPRState.PAUSE

            case(CPRState.PAUSE):
                # Setup
                if state != prev_state:
                    error = actuation.pause_compressions()
                    if error != ErrorCode.NORMAL_OPERATION: continue

                    error = HMI.set_image_audio(HMI.Image.PAUSE, HMI.AudioPrompt.PAUSE)
                    if error != ErrorCode.NORMAL_OPERATION: continue

                    logging.debug("Device Paused")
                    logging.debug("Press Pause to resume, or Next and Pause together to reset")

                # Loop
                # TODO: Track kneel failure during pause

                # After the audio prompt: Pause alone resumes, Next is on only for the dual-press reset
                if HMI.audio_finished():
                    error = HMI.enable_pause_button()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error = HMI.enable_next_button()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    # Dual press is read first: it trips while both are held, before Pause's release. The state change
                    # then disables both buttons, so letting go isn't read as an unpause
                    error, both_pressed = HMI.both_buttons_pressed()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    if both_pressed:
                        logging.info("Next and Pause pressed together, resetting device")
                        state = CPRState.RESET_DEVICE
                    else:
                        error, pause_pressed = HMI.pause_button_pressed()
                        if error != ErrorCode.NORMAL_OPERATION: continue
                        if pause_pressed:
                            state = CPRState.COMPRESSION

            case(CPRState.KNEEL_FAILURE):
                # Setup
                if state != prev_state:
                    logging.warning("Kneel failure tripped (the kneel check or a shove, see the error above)")
                    # Bank the interrupted run into the CPR timer, like a pause, if compressions were running
                    if compression_start is not None:
                        cpr_elapsed_sec += time.monotonic() - compression_start
                        compression_start = None
                        logging.info(f"CPR stopped by kneel failure at {cpr_elapsed_sec:.1f} s total")

                    # The kneel failure or shove that got here can still be showing, so neither re-routes here
                    error = actuation.pause_compressions()
                    if error not in (ErrorCode.NORMAL_OPERATION, ErrorCode.ERROR_IMU_KNEEL_FAILURE,
                                     ErrorCode.ERROR_IMU_SHOVE): continue

                    error = HMI.set_image_audio(HMI.Image.KNEEL_FAILURE, HMI.AudioPrompt.KNEEL_FAILURE)
                    if error != ErrorCode.NORMAL_OPERATION: continue

                # Loop
                # Next is only enabled once the audio prompt has played through once
                if HMI.audio_finished():
                    error = HMI.enable_next_button()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error, next_pressed = HMI.next_button_pressed()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    if next_pressed:
                        state = CPRState.ALIGNMENT  # must re-confirm position before resuming

            case(CPRState.RESET_DEVICE):
                # Setup
                if state != prev_state:
                    logging.info("Resetting device to WAIT")
                    error = actuation.abort_compressions()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    cpr_elapsed_sec = 0.0

                # Non-blocking: retract every tick until home, then back to WAIT
                error, retreat_success = actuation.retract_carriage()
                if error != ErrorCode.NORMAL_OPERATION: continue
                
                if retreat_success:
                    state = CPRState.WAIT
                
            case(CPRState.ABORT):
                # Setup
                if state != prev_state:
                    # Errors still checked, in case of a fatal one
                    error = actuation.abort_compressions()
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    error = HMI.set_image_audio(HMI.Image.ABORT, HMI.AudioPrompt.ABORT)
                    if error != ErrorCode.NORMAL_OPERATION: continue
                    logging.error("Abort state tripped")

                # Loop
                # retract_carriage() is non-blocking, so call it every tick. No continue on failure: the error routes
                # back to ABORT next tick, but prev_state is recorded first so setup doesn't re-run, and the tick sleeps
                error, _ = actuation.retract_carriage()

                # Halt: only a power cycle exits this state

            case(_):
                error = ErrorCode.EXIT_UNKNOWN

        # Save the log to the SD card after each state's first tick (so its setup lines are included), and periodically
        if current_state != prev_state or time.monotonic() - _log_last_fsync >= LOG_FSYNC_SEC:
            request_log_fsync()

        # Sleep out the rest of the LOOP_TICK_SEC tick
        prev_state = current_state
        elapsed = time.monotonic() - loop_start
        time.sleep(max(0, LOOP_TICK_SEC - elapsed))

    logging.critical(f"Fatal error: {error}")

    # The motor thread is a daemon with no safety stop of its own, so it would die mid-command on exit. Every fatal
    # error can only occur after actuation.init_motor() succeeded, so the motor controller is live here
    error = actuation.abort_compressions()
    if error == ErrorCode.NORMAL_OPERATION:
        logging.debug("Motor successfully aborted")
    else:
        logging.error("Motor abort failed")

    # Flush the IMU log to the SD card (also registered with atexit by sensing.py, but not relied on)
    sensing.close_imu_log()
    # Same for the main log, done here rather than in the background so it finishes before exiting
    if _log_stream is not None:
        sensing._fsync_quietly(_log_stream.fileno())
    sys.exit(1)


if __name__ == "__main__":
    main()