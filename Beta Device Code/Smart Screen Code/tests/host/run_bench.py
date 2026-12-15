"""Run the real-hardware tests (tests/real_hw/) on one screen board over its "USB to UART" port, and keep a record of
each board.

Run from `Beta Device Code/Smart Screen Code/`:

    python tests/host/run_bench.py --list                     # the tests, by tier
    python tests/host/run_bench.py --tier 1                   # every tier 1 test
    python tests/host/run_bench.py --only test_00_identity    # one test (or several, comma-separated)
    python tests/host/run_bench.py --tier 0 --port COM7

The same as the main board's bench script (../../../STM32 Code/tests/host/run_bench.py), for the screen board. For each
test it builds and flashes the test (`pio test --without-testing --upload-port <port>`) through the board's "USB to
UART" USB-C port (its CH343 USB-UART), which is also the console: the port is closed while esptool flashes, then opened
again and the board reset through its RTS line, as esptool does, so the test's first lines aren't missed. When the
board prints BENCH,READY it sends the start byte, then reads the board's lines until BENCH,DONE: Unity's results,
METRIC lines (judged against limits.csv) and PROMPT lines (asked here, answered y or n). See lib/bench/bench.h for the
lines. A panic (ESP-IDF's "Guru Meditation Error", an abort() or a stack overflow) fails the test there.

Two tests have a part here:
  - test_11_sd_files prints a BENCH,FILE line for each file on the SD card. Each is checked against the project's
    copies: images/ against src/images/ (the screen facing the buttons) and src/images/noButtonSide/ (the other
    screen), audio/ against src/audio/. The card must hold all of one side's images, and every prompt. Then the
    operator confirms the side: the screen this card goes in faces the buttons, or doesn't.
  - test_21_rs485 prints BENCH,RS485_WAIT once the screen's own firmware loop is running. This script then plays the
    main board's part through a USB-RS485 adapter, with scripts/screen_test.py's selftest, records its verdict, and
    sends a byte on the console to end the test.

Everything goes into results/<board MAC>_<date>-<time>.csv, and each test's build output and serial log into
results/logs/. Exits 0 if every test passed, 1 if any failed, 2 if the run couldn't start.

From tier 1 on, each test lists what must be plugged in for it, in a "// Needs:" paragraph at the top of its
test_main.cpp. Before each of those tests the script shows that list and waits for Enter, so the hardware can be swapped
between tests: only what a test needs is plugged in while it runs.

Needs pyserial. PlatformIO's own Python has it: ~/.platformio/penv/Scripts/python tests/host/run_bench.py ...
"""
import argparse
import csv
import datetime
import re
import shutil
import subprocess
import sys
import time
import zlib
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("run_bench.py needs pyserial. Run it with PlatformIO's Python (~/.platformio/penv/Scripts/python), "
             "or `pip install pyserial`")

HOST_DIR = Path(__file__).resolve().parent
PROJECT_DIR = HOST_DIR.parents[1]  # Beta Device Code/Smart Screen Code
REAL_HW_DIR = PROJECT_DIR / "tests" / "real_hw"
SRC_DIR = PROJECT_DIR / "src"
RESULTS_DIR = HOST_DIR / "results"
LOGS_DIR = RESULTS_DIR / "logs"
LIMITS_FILE = HOST_DIR / "limits.csv"

sys.path.insert(0, str(PROJECT_DIR / "scripts"))
import screen_test  # noqa: E402  # pyright: ignore[reportMissingImports]  (scripts/screen_test.py, on sys.path above)

# PlatformIO environment for each tier, see platformio.ini
TIER_ENVS = {0: "real_hw", 1: "real_hw", 2: "real_hw"}
PAUSE_FROM_TIER = 1           # from this tier on, pause before each test for its hardware (its "// Needs:" paragraph)
NEEDS_TAG = "Needs:"
BAUD = 115200                 # bench::CONSOLE_BAUD
START_BYTE = b"S"             # bench::HOST_START_BYTE
RS485_DONE_BYTE = b"G"        # tells test_21_rs485 the selftest is over
CH343_USB_VENDOR_ID = 0x1A86  # WCH: the board's CH343P USB-UART, its "USB to UART" port
CH343_USB_PRODUCT_ID = 0x55D3
ESPRESSIF_USB_VENDOR_ID = 0x303A  # the ESP32-P4's own USB Serial/JTAG, its other USB-C ("USB1.1 FS"): the wrong one
RESET_PULSE_SEC = 0.1
SCREEN_ADDRESS = 1            # [env:real_hw] builds the tests as the screen at address 1

READY_TIMEOUT_SEC = 15.0   # after flashing, how long to wait for the board's first line
SILENCE_TIMEOUT_SEC = 30.0  # a test that prints nothing for this long has hung (prompts don't count)
FLASH_TIMEOUT_SEC = 900.0   # the first build compiles all of ESP-IDF

# esptool errors from a failed flash, and what to check for each
FLASH_HINTS = [
    ("Failed to connect",
     "esptool can't get the chip into its download mode: check the cable is in the \"USB to UART\" USB-C (not "
     "the \"USB1.1 FS\" one), or hold BOOT while unplugging and replugging that cable, release BOOT, and run again."),
    ("could not open port",
     "The port is busy: close any serial monitor (pio device monitor, a terminal) that has it open."),
    ("Wrong boot mode",
     "The chip started in the wrong mode: hold BOOT while unplugging and replugging the USB, release BOOT, and run "
     "again."),
    ("requires chip revision",
     "This board's ESP32-P4 is an older revision than the build's 3.x: see Chip revision in README.md."),
]

# Text in the console that means the firmware crashed (ESP-IDF's panic handler and its stack overflow check)
PANIC_CLUES = ("Guru Meditation Error", "abort() was called", "***ERROR*** A stack overflow")

# test_11_sd_files: the project's copies of what belongs on the card. Same file names on both sides
IMAGE_SIDES = {"button side": SRC_DIR / "images", "no-button side": SRC_DIR / "images" / "noButtonSide"}
AUDIO_DIR = SRC_DIR / "audio"

UNITY_RESULT = re.compile(r"^(?P<file>[^:]+):(?P<line>\d+):(?P<name>[^:]+):(?P<status>PASS|FAIL|IGNORE)(?::\s*(?P<message>.*))?$")
UNITY_SUMMARY = re.compile(r"^(?P<tests>\d+) Tests (?P<failures>\d+) Failures (?P<ignored>\d+) Ignored")


@dataclass
class Test:
    tier: int
    tier_dir: str  # e.g. t0_chip
    name: str      # e.g. test_00_identity

    @property
    def env(self) -> str:
        return TIER_ENVS[self.tier]

    @property
    def pio_name(self) -> str:
        return f"real_hw/{self.tier_dir}/{self.name}"

    @property
    def needs(self) -> str:
        """The "// Needs:" paragraph of the test's header comment: what must be plugged in for it. Empty if none"""
        source = REAL_HW_DIR / self.tier_dir / self.name / "test_main.cpp"
        lines = []
        for line in source.read_text(encoding="utf-8").splitlines():
            if not line.startswith("//"):
                break  # the end of the header comment
            text = line[2:].strip()
            if text.startswith(NEEDS_TAG):
                lines.append(text[len(NEEDS_TAG):].strip())
            elif lines and text:
                lines.append(text)
            elif lines:
                break  # a blank comment line ends the paragraph
        return " ".join(lines)


@dataclass
class Row:
    test: str
    kind: str    # unity, metric, check, fault, error
    name: str
    value: str = ""
    unit: str = ""
    min: str = ""
    max: str = ""
    result: str = ""  # PASS, FAIL, IGNORE, RECORDED, ERROR
    detail: str = ""


@dataclass
class Run:
    rows: list = field(default_factory=list)
    board_uid: str = ""
    started: datetime.datetime = field(default_factory=datetime.datetime.now)


# --- Setup ---

def discover_tests() -> list:
    tests = []
    for tier_dir in sorted(REAL_HW_DIR.glob("t[0-9]_*")):
        tier = int(tier_dir.name[1])
        if tier not in TIER_ENVS:
            continue
        for test_dir in sorted(tier_dir.glob("test_*")):
            if test_dir.is_dir():
                tests.append(Test(tier, tier_dir.name, test_dir.name))
    return tests


def find_pio() -> str:
    for name in ("pio", "platformio"):
        found = shutil.which(name)
        if found:
            return found
    penv = Path.home() / ".platformio" / "penv"
    for candidate in (penv / "bin" / "pio", penv / "Scripts" / "pio.exe"):
        if candidate.exists():
            return str(candidate)
    sys.exit("Can't find PlatformIO's `pio`. Install PlatformIO, or put ~/.platformio/penv/bin on PATH")


def find_port(requested: Optional[str]) -> str:
    if requested:
        return requested
    ports = list(list_ports.comports())
    console = [p for p in ports if p.vid == CH343_USB_VENDOR_ID and p.pid == CH343_USB_PRODUCT_ID]
    if len(console) == 1:
        return console[0].device
    listing = "\n".join(f"  {p.device}  {p.description}" for p in ports) or "  (none)"
    if not console:
        if any(p.vid == ESPRESSIF_USB_VENDOR_ID for p in ports):
            sys.exit(f"The board is plugged in by its \"USB1.1 FS\" USB-C: move the cable to its \"USB to UART\" "
                     f"USB-C. Serial ports:\n{listing}")
        sys.exit(f"No screen board found: plug its \"USB to UART\" USB-C into this computer (Windows needs WCH's "
                 f"CH343 driver if it shows up without a COM port). Serial ports:\n{listing}")
    sys.exit(f"More than one screen board. Pick one with --port:\n{listing}")


def git_commit() -> str:
    try:
        commit = subprocess.run(["git", "rev-parse", "--short", "HEAD"], cwd=PROJECT_DIR, capture_output=True,
                                text=True, check=True).stdout.strip()
        dirty = subprocess.run(["git", "status", "--porcelain", "--", "."], cwd=PROJECT_DIR, capture_output=True,
                               text=True, check=True).stdout.strip()
        return commit + ("-dirty" if dirty else "")
    except (OSError, subprocess.CalledProcessError):
        return "unknown"


def load_limits() -> dict:
    """{(test, metric): (min, max, unit)} from limits.csv. Lines starting with # are comments"""
    limits = {}
    if not LIMITS_FILE.exists():
        return limits
    with LIMITS_FILE.open(newline="") as f:
        lines = [line for line in f if line.strip() and not line.lstrip().startswith("#")]
    for entry in csv.DictReader(lines):
        limits[(entry["test"].strip(), entry["metric"].strip())] = (
            entry["min"].strip(), entry["max"].strip(), entry.get("unit", "").strip())
    return limits


def parse_number(text: str) -> float:
    text = text.strip()
    return float(int(text, 16)) if text.lower().startswith("0x") else float(text)


# --- One test ---

class LineReader:
    """Whole lines from the serial port. pyserial's readline() returns half a line when its timeout lands mid-line"""

    def __init__(self, port: serial.Serial):
        self.port = port
        self.buffer = b""

    def readline(self) -> Optional[bytes]:
        """The next line without its newline, or None if nothing came within the port's timeout"""
        while b"\n" not in self.buffer:
            chunk = self.port.read(self.port.in_waiting or 1)
            if not chunk:
                return None
            self.buffer += chunk
        line, self.buffer = self.buffer.split(b"\n", 1)
        return line

    def clear(self) -> None:
        self.port.reset_input_buffer()
        self.buffer = b""


def reset_board(port: serial.Serial) -> None:
    """Reset the board through the port's RTS line (to its EN pin), with DTR off so it boots the firmware rather than
    the ROM's download mode, as esptool's hard reset does"""
    port.dtr = False
    port.rts = True
    time.sleep(RESET_PULSE_SEC)
    port.rts = False


def flash(pio: str, test: Test, log, port: serial.Serial) -> bool:
    """Build the test and flash it through the console port, which is closed meanwhile. Then reset the board: esptool
    resets it too, but before the port is open again, so the test's first lines would be lost"""
    print("  building and flashing over the USB to UART port...", flush=True)
    command = [pio, "test", "-e", test.env, "-f", test.pio_name, "--without-testing", "--upload-port", port.port]
    log.write("$ " + " ".join(command) + "\n")
    port.close()
    try:
        result = subprocess.run(command, cwd=PROJECT_DIR, capture_output=True, text=True, timeout=FLASH_TIMEOUT_SEC)
    except subprocess.TimeoutExpired:
        print(f"  build/flash timed out after {FLASH_TIMEOUT_SEC:.0f} s")
        return False
    finally:
        port.open()
    log.write(result.stdout + result.stderr)
    if result.returncode != 0:
        output = result.stdout + result.stderr
        # The lines that say what went wrong: compiler errors and esptool's "A fatal error occurred: ...", then
        # PlatformIO's verdict ("Building stage has failed" or "Uploading stage has failed")
        lines = [line.strip() for line in output.splitlines()]
        errors = [line for line in lines if ": error:" in line or "undefined reference" in line
                  or line.startswith("A fatal error occurred")]
        verdict = [line for line in lines if "stage has failed" in line]
        shown = "\n".join(f"    {line}" for line in errors[-8:] + verdict[-1:]) or f"    {lines[-1] if lines else ''}"
        print(f"  build/flash failed:\n{shown}")
        for clue, hint in FLASH_HINTS:
            if clue in output:
                print(f"  -> {hint}")
                break
        return False
    reset_board(port)
    return True


def check_files(test: Test, files: dict) -> list:
    """test_11_sd_files' BENCH,FILE lines ({card path: (bytes, crc32)}) against the project's copies: which side's
    images the card holds, and whether every image and prompt is there and unchanged. Then the operator confirms the
    side. Returns the rows"""
    rows = []
    card = {path.lower(): (size, crc) for path, (size, crc) in files.items()}

    def matches(card_path: str, copy: Path) -> bool:
        found = card.get(card_path.lower())
        return found is not None and copy.exists() and found == (copy.stat().st_size, zlib.crc32(copy.read_bytes()))

    names = sorted(p.name for p in IMAGE_SIDES["button side"].glob("*.jpg"))
    side_counts = {side: 0 for side in IMAGE_SIDES}
    for name in names:
        row = Row(test.name, "check", f"image_{name}")
        sides = [side for side, folder in IMAGE_SIDES.items() if matches(f"images/{name}", folder / name)]
        for side in sides:
            side_counts[side] += 1
        if f"images/{name}".lower() not in card:
            row.result, row.detail = "FAIL", "not on the card"
        elif not sides:
            row.result, row.detail = "FAIL", "matches neither side's copy in src/images/: an old copy?"
        else:
            row.result, row.detail = "PASS", " and ".join(sides)
        if row.result == "FAIL":
            print(f"  FAIL: images/{name}: {row.detail}")
        rows.append(row)

    side = next((s for s, count in side_counts.items() if names and count == len(names)), "")
    row = Row(test.name, "check", "image_side", value=side or "mixed")
    if side:
        row.result, row.detail = "PASS", f"every image is the {side}'s"
    else:
        row.result = "FAIL"
        row.detail = ", ".join(f"{count} of {len(names)} are the {s}'s" for s, count in side_counts.items())
        print(f"  FAIL: the card doesn't hold one side's images: {row.detail}")
    rows.append(row)

    prompts = sorted(AUDIO_DIR.glob("*.wav"))
    for prompt in prompts:
        row = Row(test.name, "check", f"audio_{prompt.name}")
        if f"audio/{prompt.name}".lower() not in card:
            row.result, row.detail = "FAIL", "not on the card"
        elif not matches(f"audio/{prompt.name}", prompt):
            row.result, row.detail = "FAIL", "differs from src/audio/: an old copy?"
        else:
            row.result = "PASS"
        if row.result == "FAIL":
            print(f"  FAIL: audio/{prompt.name}: {row.detail}")
        rows.append(row)

    known = {f"images/{n}".lower() for n in names} | {f"audio/{p.name}".lower() for p in prompts}
    extra = sorted(path for path in files if path.lower() not in known)
    if extra:
        print(f"  note: the card also has files the screen never uses: {', '.join(extra)}")

    # Only the operator knows where this screen goes
    row = Row(test.name, "check", "side_confirmed")
    if not side:
        row.result, row.detail = "IGNORE", "the card doesn't hold one side's images"
    else:
        facing = "FACE the buttons" if side == "button side" else "face AWAY from the buttons"
        answer = ask_operator(f"This card holds the {side.upper()} images. Does the screen it goes in {facing}?")
        if answer is None:
            row.result, row.detail = "IGNORE", "no operator"
        else:
            row.result = "PASS" if answer else "FAIL"
            row.detail = side if answer else f"the card holds the {side}'s images: it belongs in the other screen"
    rows.append(row)
    return rows


def find_rs485_port(console: str) -> Optional[str]:
    """The USB-RS485 adapter's port: the one serial port other than the console, or the one the operator names"""
    others = [p for p in list_ports.comports() if p.device != console]
    if len(others) == 1:
        return others[0].device
    listing = ", ".join(f"{p.device} ({p.description})" for p in others) or "none"
    if not sys.stdin.isatty():
        print(f"  can't tell which port is the USB-RS485 adapter (other ports: {listing}), and no keyboard to ask")
        return None
    return input(f"  Which port is the USB-RS485 adapter? Other ports: {listing}. Port: ").strip() or None


def rs485_selftest(test: Test, port: serial.Serial) -> Row:
    """test_21_rs485's part here: screen_test.py's selftest through the USB-RS485 adapter, as the main board would
    send its commands. Then a byte on the console tells the board it's over"""
    row = Row(test.name, "check", "rs485_selftest")
    adapter = find_rs485_port(port.port or "")
    if adapter is None:
        row.result, row.detail = "ERROR", "no USB-RS485 adapter port"
    else:
        print(f"  scripts/screen_test.py --selftest through the USB-RS485 adapter on {adapter}. Watch the screen and "
              f"listen to the speaker...", flush=True)
        try:
            screen = screen_test.Screen(adapter, SCREEN_ADDRESS, BAUD, timeout_s=0.5, attempts=3, quiet=True)
            passed = screen_test.selftest(screen)
            screen.serial.close()
            row.result = "PASS" if passed else "FAIL"
            row.detail = f"through {adapter}" + ("" if passed else ": see the failures it printed")
        except serial.SerialException as error:
            row.result, row.detail = "ERROR", f"{adapter}: {error}"
            print(f"  USB-RS485 adapter error: {error}")
    port.write(RS485_DONE_BYTE)
    return row


def run_test(port: serial.Serial, pio: str, test: Test, run: Run, limits: dict, timeout_sec: float) -> bool:
    """Flash and run one test, adding its rows to run. Returns whether it passed"""
    print(f"\n[{test.name}]  tier {test.tier}, env {test.env}")
    LOGS_DIR.mkdir(parents=True, exist_ok=True)
    log_path = LOGS_DIR / f"{run.started:%Y%m%d-%H%M%S}_{test.name}.log"
    rows_before = len(run.rows)

    with log_path.open("w") as log:
        if not flash(pio, test, log, port):
            run.rows.append(Row(test.name, "error", "build_flash", result="ERROR", detail=f"see {log_path.name}"))
            return False

        reader = LineReader(port)
        reader.clear()  # drop what the board printed before the reset
        started = False      # sent the start byte
        booted = False       # saw BENCH,BOOT for this test
        done = False
        unity_summary = None
        files = {}           # test_11_sd_files' BENCH,FILE lines
        deadline = time.monotonic() + timeout_sec
        last_line_at = time.monotonic()

        while time.monotonic() < deadline:
            raw = reader.readline()
            now = time.monotonic()
            if raw is None:
                waited = now - last_line_at
                if not booted and not started and waited > READY_TIMEOUT_SEC:
                    if reader.buffer:
                        detail = (f"{len(reader.buffer)} bytes arrived but no complete line: the console isn't at "
                                  f"{BAUD} baud")
                    else:
                        detail = "no output after flashing: is the board powered, and did the flash finish?"
                    run.rows.append(Row(test.name, "error", "no_output", result="ERROR", detail=detail))
                    print(f"  {detail}")
                    break
                if (booted or started) and waited > SILENCE_TIMEOUT_SEC:
                    run.rows.append(Row(test.name, "error", "silent", result="ERROR",
                                        detail=f"the board went quiet for {SILENCE_TIMEOUT_SEC:.0f} s mid-test"))
                    print(f"  the board went quiet for {SILENCE_TIMEOUT_SEC:.0f} s")
                    break
                continue
            last_line_at = now
            line = raw.decode("utf-8", errors="replace").strip()
            log.write(line + "\n")
            if not line:
                continue
            fields = line.split(",")

            if any(clue in line for clue in PANIC_CLUES):
                run.rows.append(Row(test.name, "fault", "panic", result="FAIL",
                                    detail=f"{line} (the rest of the report is in the log)"))
                print(f"  PANIC: {line}")
                break  # the board reboots into the test again: stop it here
            elif line.startswith("BENCH,READY,") and len(fields) >= 3:
                if fields[2] == test.name:
                    port.write(START_BYTE)
                    started = True
            elif line.startswith("BENCH,BOOT,") and len(fields) >= 5 and fields[2] == test.name:
                booted = True
                run.board_uid = run.board_uid or fields[3]
                if run.board_uid != fields[3]:
                    print(f"  warning: a different board ({fields[3]}) than earlier in this run ({run.board_uid})")
                print(f"  board {fields[3]}, last reset: {fields[4]}" + ("" if started else
                      "  (missed the start handshake, results may be incomplete)"))
            elif line.startswith("BENCH,LASTFAULT,"):
                # The board resets before each test, so the record is from this test's own earlier boot
                run.rows.append(Row(test.name, "fault", "previous_boot", result="FAIL", detail=",".join(fields[3:])))
                print(f"  the board's previous boot ended in a fault: {','.join(fields[3:])}")
            elif line.startswith("BENCH,FILE,") and len(fields) >= 6:
                try:
                    files[",".join(fields[3:-2])] = (int(fields[-2]), int(fields[-1], 16))
                except ValueError:
                    run.rows.append(Row(test.name, "error", "bad_file_line", result="ERROR", detail=line))
            elif line.startswith("BENCH,RS485_WAIT,"):
                run.rows.append(rs485_selftest(test, port))
                last_line_at = time.monotonic()
            elif line.startswith("METRIC,") and len(fields) >= 5:
                run.rows.append(judge_metric(test.name, fields[2], fields[3], fields[4], limits))
            elif line.startswith("PROMPT,") and len(fields) >= 4:
                answer = ask_operator(",".join(fields[3:]))
                if answer is not None:
                    port.write(b"y" if answer else b"n")
                last_line_at = time.monotonic()  # time spent answering isn't the board going quiet
            elif line.startswith("INFO,"):
                print(f"  info: {','.join(fields[2:])}")
            elif line.startswith("BENCH,DONE,"):
                done = True
                break
            elif match := UNITY_RESULT.match(line):
                status = match["status"]
                run.rows.append(Row(test.name, "unity", match["name"], result=status,
                                    detail=(match["message"] or "") + f" ({Path(match['file']).name}:{match['line']})"))
                if status != "PASS":
                    print(f"  {status}: {match['name']}: {match['message'] or ''}")
            elif match := UNITY_SUMMARY.match(line):
                unity_summary = match
            # Anything else (ESP-IDF's own log lines) is kept in the log only
        else:
            run.rows.append(Row(test.name, "error", "timeout", result="ERROR",
                                detail=f"not finished after {timeout_sec:.0f} s"))
            print(f"  not finished after {timeout_sec:.0f} s")

        if files:
            run.rows.extend(check_files(test, files))
        if (booted or started) and not done and not any(r.kind in ("error", "fault") for r in run.rows[rows_before:]):
            run.rows.append(Row(test.name, "error", "incomplete", result="ERROR", detail="no BENCH,DONE"))
        if unity_summary is None and done:
            run.rows.append(Row(test.name, "error", "unity_summary", result="ERROR", detail="no Unity summary line"))

    test_rows = run.rows[rows_before:]
    passed = bool(test_rows) and all(r.result in ("PASS", "IGNORE", "RECORDED") for r in test_rows)
    counts = {status: sum(1 for r in test_rows if r.result == status) for status in ("PASS", "FAIL", "ERROR")}
    recorded = sum(1 for r in test_rows if r.result == "RECORDED")
    print(f"  {'PASS' if passed else 'FAIL'}: {counts['PASS']} passed, {counts['FAIL']} failed, "
          f"{counts['ERROR']} errors, {recorded} recorded without a limit  (log: results/logs/{log_path.name})")
    return passed


def pause_for_hardware(test: Test) -> None:
    """Show what the test needs plugged in, and wait for the operator to plug it in"""
    needs = test.needs or "(the test doesn't say: see its test_main.cpp)"
    print(f"\n[{test.name}] needs: {needs}")
    print("  Plug in only that. Unplug the rest.")
    if not sys.stdin.isatty():
        print("  (no keyboard: not waiting)")
        return
    input("  Press Enter when it's ready (Ctrl+C stops the run) ")


def judge_metric(test: str, name: str, value_text: str, unit: str, limits: dict) -> Row:
    row = Row(test, "metric", name, value=value_text, unit=unit)
    limit = limits.get((test, name))
    try:
        value = float(value_text)
    except ValueError:
        row.result, row.detail = "ERROR", "not a number"
        return row
    if unit == "hex":
        row.detail = f"0x{int(value):X}"
    if limit is None:
        row.result = "RECORDED"
        return row
    low_text, high_text, limit_unit = limit
    row.min, row.max = low_text, high_text
    if limit_unit and limit_unit != unit:
        row.detail = (row.detail + f"; limits.csv says {limit_unit}").strip("; ")
    low = parse_number(low_text) if low_text else None
    high = parse_number(high_text) if high_text else None
    in_range = (low is None or value >= low) and (high is None or value <= high)
    row.result = "PASS" if in_range else "FAIL"
    if not in_range:
        shown = row.detail or value_text
        print(f"  FAIL: {name} = {shown} {unit}, limits {low_text or '-inf'} to {high_text or 'inf'}")
    return row


def ask_operator(question: str) -> Optional[bool]:
    if not sys.stdin.isatty():
        print(f"  prompt skipped (no keyboard): {question}")
        return None
    while True:
        reply = input(f"  >>> {question} [y/n] ").strip().lower()
        if reply in ("y", "n"):
            return reply == "y"


# --- The run ---

def write_results(run: Run, commit: str) -> Path:
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    board = run.board_uid or "unknown-board"
    path = RESULTS_DIR / f"{board}_{run.started:%Y%m%d-%H%M%S}.csv"
    with path.open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["time", "commit", "board_uid", "test", "kind", "name", "value", "unit", "min", "max", "result",
                         "detail"])
        for r in run.rows:
            writer.writerow([run.started.isoformat(timespec="seconds"), commit, board, r.test, r.kind, r.name, r.value,
                             r.unit, r.min, r.max, r.result, r.detail])
    return path


def main() -> int:
    parser = argparse.ArgumentParser(description=(__doc__ or "").split("\n\n")[0])
    parser.add_argument("--tier", type=int, choices=sorted(TIER_ENVS), help="run every test of this tier")
    parser.add_argument("--only", help="run these tests, comma-separated folder names, e.g. test_00_identity")
    parser.add_argument("--port", help="the board's USB to UART serial port (found automatically if there's one)")
    parser.add_argument("--timeout", type=float, default=300.0, help="seconds each test may take (default 300)")
    parser.add_argument("--list", action="store_true", help="list the tests and exit")
    args = parser.parse_args()

    tests = discover_tests()
    if args.list:
        for test in tests:
            print(f"tier {test.tier}  {test.name:28}  ({test.env})")
            if test.tier >= PAUSE_FROM_TIER:
                print(f"        needs: {test.needs or '?'}")
        return 0
    if args.only:
        wanted = [name.strip() for name in args.only.split(",") if name.strip()]
        unknown = sorted(set(wanted) - {t.name for t in tests})
        if unknown:
            print(f"No such test: {', '.join(unknown)}. See --list")
            return 2
        tests = [t for t in tests if t.name in wanted]
    elif args.tier is not None:
        tests = [t for t in tests if t.tier == args.tier]
    else:
        parser.print_help()
        print("\nPick --tier or --only.")
        return 2
    if not tests:
        print("No tests to run.")
        return 2

    pio = find_pio()
    port_name = find_port(args.port)
    commit = git_commit()
    limits = load_limits()
    run = Run()
    print(f"{len(tests)} test(s), USB to UART port {port_name}, commit {commit}")

    passed = []
    try:
        port = serial.Serial()
        port.port, port.baudrate, port.timeout = port_name, BAUD, 0.25
        port.dtr = port.rts = False  # set before opening, so opening doesn't reset the board into download mode
        port.open()
        with port:
            for test in tests:
                if test.tier >= PAUSE_FROM_TIER:
                    pause_for_hardware(test)
                passed.append(run_test(port, pio, test, run, limits, args.timeout))
    except serial.SerialException as error:
        print(f"Serial port error: {error}")
        run.rows.append(Row("-", "error", "serial", result="ERROR", detail=str(error)))
        passed.append(False)
    except KeyboardInterrupt:
        print("\nStopped. Saving what ran.")
        passed.append(False)

    results = write_results(run, commit)
    failed = [t.name for t, ok in zip(tests, passed) if not ok]
    print(f"\n{len(tests) - len(failed)}/{len(tests)} tests passed on board {run.board_uid or '?'}"
          + (f". Failed: {', '.join(failed)}" if failed else ""))
    print(f"Results: {results.relative_to(PROJECT_DIR)}")
    return 0 if not failed and len(passed) == len(tests) else 1


if __name__ == "__main__":
    sys.exit(main())
