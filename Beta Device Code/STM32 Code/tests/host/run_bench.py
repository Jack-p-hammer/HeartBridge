"""Run the real-hardware tests (tests/real_hw/) on the board over the ST-LINK, and keep a record of each board.

Run from `Beta Device Code/STM32 Code/`:

    python tests/host/run_bench.py --list                     # the tests, by tier
    python tests/host/run_bench.py --tier 0                   # every tier 0 test
    python tests/host/run_bench.py --only test_00_identity    # one test (or several, comma-separated)
    python tests/host/run_bench.py --tier 0 --port /dev/cu.usbmodem14203
    python tests/host/run_bench.py --only test_23_screens --screen 1   # talk to smart screen 1 only, both plugged in

For each test it opens the ST-LINK's virtual COM port, then builds and flashes the test (`pio test --without-testing`).
When the board prints BENCH,READY it sends the start byte, then reads the board's lines until BENCH,DONE: Unity's
results, METRIC lines (judged against limits.csv), PROMPT lines (asked here, answered y or n) and TRACE lines (a
test's trace, saved to its own CSV). See
lib/bench/bench.h for the lines. A test can run over several boots (test_04_faults resets the board on purpose): every
BENCH,READY gets a start byte, and a fault announced with BENCH,EXPECT_FAULT is recorded rather than failed. Two
METRICs are checked here rather than against limits.csv: flash_crc32 against the firmware that was flashed, and
test_08_usb_cdc's echo over the board's USB serial port, which this script runs when the board prints BENCH,USB_WAIT.

Everything goes into results/<board uid>_<date>-<time>.csv, a test's TRACE lines into
results/<board uid>_<date>-<time>_<test>_trace.csv, and each test's build output and serial log into results/logs/.
Exits 0 if every test passed, 1 if any failed, 2 if the run couldn't start.

From tier 1 on, each test lists what must be plugged in for it, in a "// Needs:" paragraph at the top of its
test_main.cpp, as do the tier 0 tests that need something extra (test_08_usb_cdc's USB cable). Before each of those
tests the script shows that list and waits for Enter, so the hardware can be swapped between tests: only what a test
needs is plugged in while it runs.

--screen 1 or 2 runs the screen tests (test_23_screens, test_25_full_startup) talking to that smart screen only, for
when the other can't answer yet: every test is built with -D BENCH_SCREEN=<n>, and they call screens::use_only(n).
Both screens stay plugged in either way: each carries one of the bus's two terminators. Without it, both screens are
tested. The run's results record which screen it was.

Needs pyserial. PlatformIO's own Python has it: ~/.platformio/penv/bin/python tests/host/run_bench.py ...
"""
import argparse
import csv
import datetime
import os
import re
import shutil
import struct
import subprocess
import sys
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Optional

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    sys.exit("run_bench.py needs pyserial. Run it with PlatformIO's Python (~/.platformio/penv/bin/python), "
             "or `pip install pyserial`")

HOST_DIR = Path(__file__).resolve().parent
PROJECT_DIR = HOST_DIR.parents[1]  # Beta Device Code/STM32 Code
REAL_HW_DIR = PROJECT_DIR / "tests" / "real_hw"
RESULTS_DIR = HOST_DIR / "results"
LOGS_DIR = RESULTS_DIR / "logs"
LIMITS_FILE = HOST_DIR / "limits.csv"

# PlatformIO environment for each tier, see platformio.ini, and for tests that need their own
TIER_ENVS = {0: "real_hw_t0", 1: "real_hw", 2: "real_hw"}
PAUSE_FROM_TIER = 1           # from this tier on, pause before each test for its hardware (its "// Needs:" paragraph),
                              # and before any earlier test that has one
NEEDS_TAG = "Needs:"
TEST_ENVS = {"test_08_usb_cdc": "real_hw_t0_usb"}
BAUD = 115200                 # bench::CONSOLE_BAUD
SCREEN_DEFINE = "BENCH_SCREEN"  # --screen's build flag, see test_23_screens
START_BYTE = b"S"             # bench::HOST_START_BYTE
STLINK_USB_VENDOR_ID = 0x0483  # STMicroelectronics, the ST-LINK's virtual COM port
# The board's own USB serial port (stm32duino's CDC, test_08_usb_cdc) has the same vendor ID: told apart by product ID
BOARD_USB_PRODUCT_IDS = (0x5740, 0x5711)
USB_FIND_TIMEOUT_SEC = 15.0  # for the computer to enumerate the board's USB port
USB_ECHO_BYTES = 65536       # test_08_usb_cdc's ECHO_BYTES
USB_ECHO_TIMEOUT_SEC = 20.0
USB_MAX_IN_FLIGHT = 4096     # bytes sent but not yet echoed, so the board's receive buffer never overflows
CRC32_POLY = 0x04C11DB7      # test_03_memory's CRC: the STM32 CRC unit's default, 32-bit words MSB first

READY_TIMEOUT_SEC = 15.0   # after flashing, how long to wait for the board's first line
SILENCE_TIMEOUT_SEC = 30.0  # a test that prints nothing for this long has hung (prompts don't count)
FLASH_TIMEOUT_SEC = 600.0   # the first build downloads the toolchain and libraries

# OpenOCD errors from a failed flash, and what to check for each
FLASH_HINTS = [
    ("target voltage may be too low",
     "The ST-LINK sees no 3.3 V on the board, so the board isn't powered. The MCU board takes power only from the MCU "
     "connector (+5 V on pin 2 or 4), not from its USB-C port: seat it on the powered main board, or see Setup in "
     "tests/README_TESTING.md."),
    ("unable to connect to the target",
     "The ST-LINK can't reach the chip: check the 14-pin cable on DEBUG1 (pin 1 to pin 1), and that the board is "
     "powered (the green LED1)."),
    ("open failed",
     "OpenOCD can't open the ST-LINK: is it plugged in, and is nothing else (STM32CubeProgrammer, a debug session) "
     "using it?"),
]

UNITY_RESULT = re.compile(r"^(?P<file>[^:]+):(?P<line>\d+):(?P<name>[^:]+):(?P<status>PASS|FAIL|IGNORE)(?::\s*(?P<message>.*))?$")
UNITY_SUMMARY = re.compile(r"^(?P<tests>\d+) Tests (?P<failures>\d+) Failures (?P<ignored>\d+) Ignored")

# Configurable Fault Status Register bits, to say why a HardFault happened (ARMv7-M, SCB->CFSR)
CFSR_BITS = {
    0: "IACCVIOL: instruction fetch from a protected region", 1: "DACCVIOL: data access to a protected region",
    3: "MUNSTKERR", 4: "MSTKERR", 5: "MLSPERR", 7: "MMARVALID",
    8: "IBUSERR: instruction fetch bus error", 9: "PRECISERR: data bus error at BFAR",
    10: "IMPRECISERR: imprecise data bus error", 11: "UNSTKERR", 12: "STKERR: stacking error (stack overflow?)",
    13: "LSPERR", 15: "BFARVALID",
    16: "UNDEFINSTR: undefined instruction", 17: "INVSTATE: invalid state (bad function pointer?)",
    18: "INVPC", 19: "NOCP: FPU instruction with the FPU off", 24: "UNALIGNED", 25: "DIVBYZERO",
}


@dataclass
class Test:
    tier: int
    tier_dir: str  # e.g. t0_mcu
    name: str      # e.g. test_00_identity

    @property
    def env(self) -> str:
        return TEST_ENVS.get(self.name, TIER_ENVS[self.tier])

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
    kind: str    # unity, metric, fault, error, setting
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
    stlink = [p for p in ports if p.vid == STLINK_USB_VENDOR_ID and p.pid not in BOARD_USB_PRODUCT_IDS]
    if len(stlink) == 1:
        return stlink[0].device
    listing = "\n".join(f"  {p.device}  {p.description}" for p in ports) or "  (none)"
    if not stlink:
        sys.exit(f"No ST-LINK virtual COM port found. Is the ST-LINK plugged in? Serial ports:\n{listing}")
    sys.exit(f"More than one ST-LINK port. Pick one with --port:\n{listing}")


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


def build_env(screen: Optional[int]) -> dict:
    """The environment for PlatformIO: this one, plus --screen's define in PLATFORMIO_BUILD_FLAGS, which PlatformIO
    adds to every environment's build_flags"""
    if screen not in (None, 1, 2):
        raise ValueError(f"--screen is 1 or 2, not {screen!r}")
    env = dict(os.environ)
    if screen is not None:
        env["PLATFORMIO_BUILD_FLAGS"] = " ".join(
            flag for flag in (env.get("PLATFORMIO_BUILD_FLAGS", ""), f"-D {SCREEN_DEFINE}={screen}") if flag)
    return env


def flash(pio: str, test: Test, log, screen: Optional[int] = None) -> bool:
    print(f"  building and flashing over the ST-LINK...", flush=True)
    command = [pio, "test", "-e", test.env, "-f", test.pio_name, "--without-testing"]
    env = build_env(screen)
    log.write("$ " + " ".join(command) + "\n")
    if screen is not None:
        log.write(f"PLATFORMIO_BUILD_FLAGS={env['PLATFORMIO_BUILD_FLAGS']}\n")
    try:
        result = subprocess.run(command, cwd=PROJECT_DIR, capture_output=True, text=True, timeout=FLASH_TIMEOUT_SEC,
                                env=env)
    except subprocess.TimeoutExpired:
        print(f"  build/flash timed out after {FLASH_TIMEOUT_SEC:.0f} s")
        return False
    log.write(result.stdout + result.stderr)
    if result.returncode != 0:
        output = result.stdout + result.stderr
        # The lines that say what went wrong: compiler errors and OpenOCD's "Error: ..." lines, then PlatformIO's
        # verdict ("Building stage has failed" or "Uploading stage has failed")
        lines = [line.strip() for line in output.splitlines()]
        errors = [line for line in lines if ": error:" in line or "undefined reference" in line
                  or (line.startswith("Error:") and line != "Error:")]
        verdict = [line for line in lines if "stage has failed" in line]
        shown = "\n".join(f"    {line}" for line in errors[-8:] + verdict[-1:]) or f"    {lines[-1] if lines else ''}"
        print(f"  build/flash failed:\n{shown}")
        for clue, hint in FLASH_HINTS:
            if clue in output:
                print(f"  -> {hint}")
                break
        return False
    return True


def describe_fault(fields: dict) -> str:
    try:
        cfsr = int(fields.get("cfsr", "0"), 16)
    except ValueError:
        return ""
    reasons = [text for bit, text in CFSR_BITS.items() if cfsr & (1 << bit) and "VALID" not in text]
    where = f"pc={fields.get('pc', '?')}"
    if cfsr & (1 << 15):
        where += f", bad address bfar={fields.get('bfar', '?')}"
    return "; ".join(reasons) + f" ({where}). Find the line: arm-none-eabi-addr2line -e .pio/build/<env>/firmware.elf {fields.get('pc', '')}"


def stm32_crc32(data: bytes) -> int:
    """The STM32 CRC unit's CRC-32 (MPEG-2) over little-endian 32-bit words, as test_03_memory works it out"""
    crc = 0xFFFFFFFF
    for (word,) in struct.iter_unpack("<I", data):
        crc ^= word
        for _ in range(32):
            crc = ((crc << 1) ^ CRC32_POLY) & 0xFFFFFFFF if crc & 0x80000000 else (crc << 1) & 0xFFFFFFFF
    return crc


def flashed_image(elf_path: Path) -> bytes:
    """The flash contents OpenOCD programs from the ELF: each loadable segment at its load address, from the lowest,
    with any gaps left erased (0xFF). Like scripts/elf_to_bin.py"""
    elf = elf_path.read_bytes()
    header_offset = struct.unpack_from("<I", elf, 0x1C)[0]
    header_size, header_count = struct.unpack_from("<HH", elf, 0x2A)
    segments = []
    for index in range(header_count):
        p_type, p_offset, _, p_paddr, p_filesz = struct.unpack_from("<IIIII", elf, header_offset + index * header_size)
        if p_type == 1 and p_filesz > 0:  # PT_LOAD
            segments.append((p_paddr, elf[p_offset:p_offset + p_filesz]))
    start = min(address for address, _ in segments)
    end = max(address + len(data) for address, data in segments)
    image = bytearray(b"\xff") * (end - start)
    for address, data in segments:
        image[address - start:address - start + len(data)] = data
    return bytes(image)


def check_flash_crc(test: Test, image_bytes: Optional[int], board_crc_text: str) -> Row:
    """test_03_memory's flash CRC against the same CRC of the firmware that was flashed"""
    row = Row(test.name, "check", "flash_crc_matches_firmware")
    elf_path = PROJECT_DIR / ".pio" / "build" / test.env / "firmware.elf"
    try:
        board_crc = int(float(board_crc_text))
        image = flashed_image(elf_path)
    except (OSError, ValueError, struct.error) as error:
        row.result, row.detail = "ERROR", f"couldn't read {elf_path.name}: {error}"
        return row
    if image_bytes is not None and image_bytes != len(image):
        row.result = "FAIL"
        row.detail = f"the board's image is {image_bytes} bytes, the flashed firmware {len(image)}"
        print(f"  FAIL: {row.detail}")
        return row
    padded = image + b"\xff" * (-len(image) % 4)
    expected = stm32_crc32(padded)
    row.value, row.unit = f"0x{board_crc:08X}", "hex"
    row.result = "PASS" if board_crc == expected else "FAIL"
    row.detail = f"board 0x{board_crc:08X}, firmware 0x{expected:08X} over {len(image)} bytes"
    if row.result == "FAIL":
        print(f"  FAIL: flash CRC: {row.detail}. The flash doesn't hold what was programmed")
    return row


def usb_echo(test: Test, limits: dict) -> list:
    """test_08_usb_cdc's host side: find the board's USB serial port, open it, and send USB_ECHO_BYTES for the board
    to echo back. Returns the rows"""
    rows = []
    print("  looking for the board's USB serial port (the MCU board's USB-C to this computer)...", flush=True)
    found_at = time.monotonic()
    device = None
    while time.monotonic() - found_at < USB_FIND_TIMEOUT_SEC:
        # Windows lists a newly plugged device with an empty port name until its driver has given it one (COMn), and
        # the port can refuse to open for a moment after that: wait for a name that opens
        ports = [p for p in list_ports.comports()
                 if p.vid == STLINK_USB_VENDOR_ID and p.pid in BOARD_USB_PRODUCT_IDS and p.device]
        if ports:
            try:
                serial.Serial(ports[0].device).close()
                device = ports[0].device
                break
            except serial.SerialException:
                pass
        time.sleep(0.2)
    if device is None:
        print(f"  no USB serial port from the board after {USB_FIND_TIMEOUT_SEC:.0f} s: is its USB-C plugged into "
              f"this computer?")
        rows.append(Row(test.name, "error", "usb_port_missing", result="ERROR",
                        detail="the board's USB serial port never appeared: check the USB-C cable to this computer"))
        return rows
    rows.append(judge_metric(test.name, "usb_found_s", f"{time.monotonic() - found_at:.2f}", "s", limits))

    payload = bytes((i * 7 + 3) & 0xFF for i in range(USB_ECHO_BYTES))
    received = bytearray()
    try:
        with serial.Serial(device, BAUD, timeout=0.05, write_timeout=2) as usb:  # opening sets DTR, which the board waits for
            time.sleep(0.3)
            usb.reset_input_buffer()
            sent = 0
            start = time.monotonic()
            while len(received) < len(payload) and time.monotonic() - start < USB_ECHO_TIMEOUT_SEC:
                if sent < len(payload) and sent - len(received) < USB_MAX_IN_FLIGHT:
                    chunk = payload[sent:sent + 512]
                    usb.write(chunk)
                    sent += len(chunk)
                data = usb.read(usb.in_waiting or 1)
                if data:
                    received += data
            elapsed = time.monotonic() - start
    except serial.SerialException as error:
        rows.append(Row(test.name, "error", "usb_serial", result="ERROR", detail=str(error)))
        print(f"  USB serial error: {error}")
        return rows

    matching = sum(1 for a, b in zip(received, payload) if a == b) if len(received) == len(payload) else 0
    rows.append(judge_metric(test.name, "usb_echo_bytes_ok", str(matching), "bytes", limits))
    if elapsed > 0 and received:
        rows.append(judge_metric(test.name, "usb_echo_kib_per_s", f"{len(received) / 1024 / elapsed:.1f}", "KiB/s",
                                 limits))
    print(f"  USB echo: {len(received)} of {len(payload)} bytes back, {matching} matching, in {elapsed:.2f} s")
    return rows


def run_test(port: serial.Serial, pio: str, test: Test, run: Run, limits: dict, timeout_sec: float,
             screen: Optional[int] = None) -> bool:
    """Flash and run one test, adding its rows to run. Returns whether it passed. screen: --screen, or None"""
    print(f"\n[{test.name}]  tier {test.tier}, env {test.env}")
    LOGS_DIR.mkdir(parents=True, exist_ok=True)
    log_path = LOGS_DIR / f"{run.started:%Y%m%d-%H%M%S}_{test.name}.log"
    rows_before = len(run.rows)

    with log_path.open("w") as log:
        if not flash(pio, test, log, screen):
            run.rows.append(Row(test.name, "error", "build_flash", result="ERROR", detail=f"see {log_path.name}"))
            return False

        reader = LineReader(port)
        reader.clear()  # drop what the previous firmware printed
        started = False      # sent the start byte
        booted = False       # saw BENCH,BOOT for this test
        done = False
        unity_summary = None
        boots = 0                   # BENCH,BOOT lines from this test: a crash record on the first is from before it
        fault_expected = False      # the board announced it's about to fault on purpose (BENCH,EXPECT_FAULT)
        lastfault_expected = False  # so the next boot's BENCH,LASTFAULT is expected too
        flash_image_bytes = None    # test_03_memory's image size, for its flash CRC check
        trace_rows = []             # TRACE lines' fields, the first one the header
        deadline = time.monotonic() + timeout_sec
        last_line_at = time.monotonic()

        while time.monotonic() < deadline:
            raw = reader.readline()
            now = time.monotonic()
            if raw is None:
                waited = now - last_line_at
                if not booted and not started and waited > READY_TIMEOUT_SEC:
                    if reader.buffer:
                        # Bytes, but never a line ending: the board is talking at another baud rate, which means its
                        # clock isn't what the firmware thinks (e.g. HSE_VALUE not the crystal's frequency)
                        detail = (f"{len(reader.buffer)} bytes arrived but no complete line: the baud rate is off, so "
                                  f"the board's clock isn't what the firmware thinks (HSE_VALUE in platformio.ini?)")
                    else:
                        detail = ("no output after flashing: check the board's power, the crystal (the clock setup "
                                  "runs before any print), and the ST-LINK cable")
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
            # Until this test's own BENCH,READY or BENCH,BOOT, a line is the previous firmware's: the ST-LINK can hand
            # over the end of its output after reader.clear(), e.g. its BENCH,DONE. Faults still count (a crash before
            # bench::begin())
            if not (started or booted) and not line.startswith(("BENCH,READY,", "BENCH,BOOT,", "BENCH,FAULT,",
                                                                  "BENCH,HAL_ERROR,")):
                continue

            if line.startswith("BENCH,READY,") and len(fields) >= 3:
                if fields[2] == test.name:  # every boot of a multi-boot test asks again
                    port.write(START_BYTE)
                    started = True
            elif line.startswith("BENCH,BOOT,") and len(fields) >= 5 and fields[2] == test.name:
                booted = True
                boots += 1
                run.board_uid = run.board_uid or fields[3]
                if run.board_uid != fields[3]:
                    print(f"  warning: a different board ({fields[3]}) than earlier in this run ({run.board_uid})")
                print(f"  board {fields[3]}, last reset: {fields[4]}" + ("" if started else
                      "  (missed the start handshake, results may be incomplete)"))
            elif line.startswith("BENCH,EXPECT_FAULT,"):
                fault_expected = True
                print("  the board is faulting on purpose (expected)")
            elif line.startswith("BENCH,LASTFAULT,"):
                detail = ",".join(fields[3:])
                if lastfault_expected:
                    lastfault_expected = False
                    run.rows.append(Row(test.name, "fault", "previous_boot", result="RECORDED", detail=detail))
                elif boots <= 1:
                    # This test's first boot: the record survived flashing (only a power cycle clears it), so it's an
                    # earlier test's or an earlier run's crash, not this test's
                    run.rows.append(Row(test.name, "fault", "earlier_crash", result="RECORDED",
                                        detail=f"from before this test was flashed: {detail}"))
                    print(f"  note: the board still held a crash record from before this test was flashed (an "
                          f"earlier test or run): {detail}")
                else:
                    run.rows.append(Row(test.name, "fault", "previous_boot", result="FAIL", detail=detail))
                    print(f"  the board's previous boot ended in a fault: {detail}")
            elif fault_expected and line.startswith("BENCH,FAULT,"):
                fault_expected = False
                lastfault_expected = True
                run.rows.append(Row(test.name, "fault", "expected_hardfault", result="RECORDED",
                                    detail=",".join(fields[3:])))
            elif line.startswith("BENCH,FAULT,") or line.startswith("BENCH,HAL_ERROR,"):
                if line.startswith("BENCH,FAULT,"):
                    values = dict(f.split("=", 1) for f in fields[3:] if "=" in f)
                    detail = describe_fault(values)
                    name = "hardfault"
                else:
                    detail = f"Error_Handler() called from {','.join(fields[3:])}"
                    name = "hal_error"
                run.rows.append(Row(test.name, "fault", name, result="FAIL", detail=detail))
                print(f"  {name.upper()}: {detail}")
                break  # the board resets (and the next test reflashes it)
            elif line.startswith("METRIC,") and len(fields) >= 5:
                run.rows.append(judge_metric(test.name, fields[2], fields[3], fields[4], limits))
                if fields[2] == "flash_image_bytes":
                    flash_image_bytes = int(float(fields[3]))
                elif fields[2] == "flash_crc32":
                    run.rows.append(check_flash_crc(test, flash_image_bytes, fields[3]))
            elif line.startswith("BENCH,USB_WAIT,"):
                run.rows.extend(usb_echo(test, limits))
                last_line_at = time.monotonic()
            elif line.startswith("PROMPT,") and len(fields) >= 4:
                answer = ask_operator(",".join(fields[3:]))
                if answer is not None:
                    port.write(b"y" if answer else b"n")
                last_line_at = time.monotonic()  # time spent answering isn't the board going quiet
            elif line.startswith("TRACE,") and len(fields) >= 3 and fields[1] == test.name:
                trace_rows.append(fields[2:])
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
            # Anything else (the firmware's own LOG_* prints) is kept in the log only
        else:
            run.rows.append(Row(test.name, "error", "timeout", result="ERROR",
                                detail=f"not finished after {timeout_sec:.0f} s"))
            print(f"  not finished after {timeout_sec:.0f} s")

        if (booted or started) and not done and not any(r.kind in ("error", "fault") for r in run.rows[rows_before:]):
            run.rows.append(Row(test.name, "error", "incomplete", result="ERROR", detail="no BENCH,DONE"))
        if unity_summary is None and done:
            run.rows.append(Row(test.name, "error", "unity_summary", result="ERROR", detail="no Unity summary line"))

    if trace_rows:
        trace_path = write_trace(run, test, trace_rows)
        print(f"  trace: {len(trace_rows) - 1} rows in results/{trace_path.name}")

    test_rows = run.rows[rows_before:]
    passed = bool(test_rows) and all(r.result in ("PASS", "IGNORE", "RECORDED") for r in test_rows)
    counts = {status: sum(1 for r in test_rows if r.result == status) for status in ("PASS", "FAIL", "ERROR")}
    recorded = sum(1 for r in test_rows if r.result == "RECORDED")
    print(f"  {'PASS' if passed else 'FAIL'}: {counts['PASS']} passed, {counts['FAIL']} failed, "
          f"{counts['ERROR']} errors, {recorded} recorded without a limit  (log: results/logs/{log_path.name})")
    return passed


def pause_for_hardware(test: Test, screen: Optional[int] = None) -> None:
    """Show what the test needs plugged in, and wait for the operator to plug it in"""
    needs = test.needs or "(the test doesn't say: see its test_main.cpp)"
    print(f"\n[{test.name}] needs: {needs}")
    if screen is not None and "screen" in needs.lower():
        print(f"  --screen {screen}: only smart screen {screen} (address {screen}) is tested, but keep BOTH screens "
              "plugged in: each carries one of the bus's two terminators.")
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

def write_trace(run: Run, test: Test, rows: list) -> Path:
    """A test's TRACE lines as a CSV, next to the run's results. Returns its path"""
    RESULTS_DIR.mkdir(parents=True, exist_ok=True)
    board = run.board_uid or "unknown-board"
    path = RESULTS_DIR / f"{board}_{run.started:%Y%m%d-%H%M%S}_{test.name}_trace.csv"
    with path.open("w", newline="") as f:
        csv.writer(f).writerows(rows)
    return path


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
    parser.add_argument("--port", help="the ST-LINK's serial port (found automatically if there's one)")
    parser.add_argument("--timeout", type=float, default=300.0, help="seconds each test may take (default 300)")
    parser.add_argument("--list", action="store_true", help="list the tests and exit")
    parser.add_argument("--screen", type=int, choices=(1, 2),
                        help="run the screen tests talking to this smart screen only (1 or 2). Keep both plugged in: "
                             "each carries one of the bus's two terminators. Default: both tested")
    args = parser.parse_args()

    tests = discover_tests()
    if args.list:
        for test in tests:
            print(f"tier {test.tier}  {test.name:28}  ({test.env})")
            if test.tier >= PAUSE_FROM_TIER or test.needs:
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
    print(f"{len(tests)} test(s), ST-LINK port {port_name}, commit {commit}")
    if args.screen is not None:
        print(f"Testing smart screen {args.screen} only (--screen {args.screen}), both still plugged in: every test is "
              f"built with -D {SCREEN_DEFINE}={args.screen}")
        run.rows.append(Row("-", "setting", "screen", value=str(args.screen), result="RECORDED",
                            detail=f"--screen {args.screen}: the screen tests used smart screen {args.screen} alone"))

    passed = []
    try:
        with serial.Serial(port_name, BAUD, timeout=0.25) as port:
            for test in tests:
                if test.tier >= PAUSE_FROM_TIER or test.needs:
                    pause_for_hardware(test, args.screen)
                passed.append(run_test(port, pio, test, run, limits, args.timeout, args.screen))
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
