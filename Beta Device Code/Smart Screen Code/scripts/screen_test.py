"""Test one smart screen on its own from a PC, through a USB-RS485 adapter, by playing the MCU's part of
../../SCREEN_PROTOCOL.md.

Needs pyserial (pip install pyserial). Wire the adapter's A and B to the screen's RS485 A and B (and GND), and power
the screen. Then:

    python scripts/screen_test.py COM5 PING                       one command, prints the reply
    python scripts/screen_test.py COM5 IMG StartUp.jpg
    python scripts/screen_test.py COM5 AUD alignment.wav 1000
    python scripts/screen_test.py COM5 --address 2 PING           the screen at address 2
    python scripts/screen_test.py COM5                            type commands, one per line ("IMG abort.jpg")
    python scripts/screen_test.py COM5 --selftest                 run every command and check each reply

Commands are sent as the MCU sends them (screens.cpp): wait up to --timeout for the reply, then resend with the same
SEQ, up to --attempts times in all.
"""

import argparse
import random
import sys
import time
import wave
from pathlib import Path

import serial

SRC_DIR = Path(__file__).resolve().parent.parent / "src"


def checksum(text: str) -> int:
    """XOR of every byte, see SCREEN_PROTOCOL.md."""
    value = 0
    for byte in text.encode("ascii"):
        value ^= byte
    return value


class Screen:
    """The MCU's end of the link to one screen."""

    def __init__(self, port: str, address: int, baud: int, timeout_s: float, attempts: int, quiet: bool = False):
        self.serial = serial.Serial(port, baud, timeout=0.01)
        self.address = address
        self.timeout_s = timeout_s
        self.attempts = attempts
        self.quiet = quiet
        # Start somewhere random: a screen resends its last reply, without running the command, if it gets the same
        # SEQ and command again, which a fresh run counting from 1 could otherwise send it
        self.seq = random.randrange(256)
        self.rx = b""

    def log(self, text: str) -> None:
        if not self.quiet:
            print(text)

    def frame(self, body: str, seq: int, address: int | None = None, corrupt: bool = False) -> bytes:
        inner = f"{self.address if address is None else address},{seq},{body}"
        value = checksum(inner) ^ (0xFF if corrupt else 0)
        return f">{inner}*{value:02X}\n".encode("ascii")

    def write(self, line: bytes) -> None:
        self.log(f"  sent      {line.decode('ascii').rstrip()}")
        self.serial.write(line)
        self.serial.flush()

    def read_reply(self, seq: int, timeout_s: float) -> list[str] | None:
        """Wait for this screen's reply to seq. Returns its fields after SEQ (["OK", ...] or ["ERR", reason]), or None
        on a timeout. Anything else on the bus is printed and skipped."""
        deadline = time.monotonic() + timeout_s
        while time.monotonic() < deadline:
            self.rx += self.serial.read(256)
            while b"\n" in self.rx:
                raw, self.rx = self.rx.split(b"\n", 1)
                line = raw.decode("ascii", errors="replace").strip("\r")
                if line.startswith(">"):
                    continue  # the adapter's echo of what was sent
                fields = self.parse_reply(line)
                if fields is None:
                    self.log(f"  ignored   {line!r}")
                    continue
                address, reply_seq, rest = fields
                if address != self.address or reply_seq != seq:
                    self.log(f"  late      {line}")
                    continue
                self.log(f"  received  {line}")
                return rest
        return None

    @staticmethod
    def parse_reply(line: str) -> tuple[int, int, list[str]] | None:
        if not line.startswith("<") or "*" not in line:
            return None
        inner, _, given = line[1:].rpartition("*")
        try:
            if int(given, 16) != checksum(inner):
                return None
            fields = inner.split(",")
            return int(fields[0]), int(fields[1]), fields[2:]
        except (ValueError, IndexError):
            return None

    def command(self, body: str) -> tuple[list[str] | None, float]:
        """Send a command as the MCU does, retrying on timeouts. Returns the reply's fields (None if there was none)
        and the seconds from the first send to the reply."""
        self.seq = (self.seq + 1) % 256
        line = self.frame(body, self.seq)
        start = time.monotonic()
        for attempt in range(1, self.attempts + 1):
            self.write(line)
            reply = self.read_reply(self.seq, self.timeout_s)
            if reply is not None:
                return reply, time.monotonic() - start
            self.log(f"  no reply  (attempt {attempt}/{self.attempts})")
        return None, time.monotonic() - start

    def no_reply_to(self, line: bytes, seq: int, wait_s: float) -> bool:
        """Send a raw line the screen must ignore. Returns True if it didn't reply."""
        self.write(line)
        return self.read_reply(seq, wait_s) is None


def wav_length_ms(path: Path) -> int:
    with wave.open(str(path)) as wav:
        return wav.getnframes() * 1000 // wav.getframerate()


def selftest(screen: Screen) -> bool:
    """Run every command and check each reply. Watch and listen to the screen while it runs."""
    images = sorted(p.name for p in (SRC_DIR / "images").glob("*.jpg"))
    prompts = sorted((SRC_DIR / "audio").glob("*.wav"))
    failures = []

    def check(name: str, body: str, expect: list[str], max_s: float | None = None) -> list[str] | None:
        print(f"{name}: {body}")
        reply, seconds = screen.command(body)
        ok = reply is not None and reply[:len(expect)] == expect
        if ok and max_s is not None and seconds > max_s:
            ok = False
            print(f"  took {seconds * 1000:.0f} ms, over {max_s * 1000:.0f} ms")
        elif reply is not None:
            print(f"  {seconds * 1000:.0f} ms")
        if not ok:
            failures.append(f"{name}: {body} -> {reply}, expected {expect}")
            print("  FAILED")
        return reply

    # The MCU waits 500 ms for each reply, so every command must reply within that, IMG included
    reply_limit_s = 0.5
    check("Ping", "PING", ["OK"], reply_limit_s)
    for image in images:
        check("Image", f"IMG,{image}", ["OK"], reply_limit_s)
        time.sleep(0.5)
    check("Missing image", "IMG,no_such_image.jpg", ["ERR", "NOFILE"], reply_limit_s)

    check("Image for the timer", f"IMG,{images[0]}", ["OK"], reply_limit_s)
    for seconds in (0, 1, 2, 59, 60, 599, 3599, 3600, 3725, 4):
        check("Timer", f"TMR,{seconds}", ["OK"], reply_limit_s)
        time.sleep(0.4)

    check("Clear", "CLR", ["OK"], reply_limit_s)
    for volts in ("24.3", "8.0", "25.9", "-"):
        check("Voltage", f"VLT,{volts}", ["OK"], reply_limit_s)
        time.sleep(0.8)

    check("Image for the error code", "IMG,abort.jpg", ["OK"], reply_limit_s)
    for code in ("ZEROING_NO_CONTACT,ZEROING", "MOTOR_NO_REPLY,COMPRESSION"):
        check("Error code", f"CODE,{code}", ["OK"], reply_limit_s)
        time.sleep(0.8)

    for prompt in prompts:
        reply = check("Audio", f"AUD,{prompt.name},500", ["OK"], reply_limit_s)
        expected_ms = wav_length_ms(prompt)
        if reply is not None and len(reply) > 1:
            if abs(int(reply[1]) - expected_ms) > 2:
                failures.append(f"Audio: {prompt.name} length {reply[1]} ms, expected {expected_ms}")
                print(f"  FAILED: length {reply[1]} ms, expected {expected_ms}")
        time.sleep(2.0)
    check("Audio restart", f"AUD,{prompts[0].name},0", ["OK"], reply_limit_s)
    time.sleep(1.0)
    check("Audio stop", "AUDSTOP", ["OK"], reply_limit_s)
    check("Missing audio", "AUD,no_such_prompt.wav,0", ["ERR", "NOFILE"], reply_limit_s)

    for body in ("BOGUS", "IMG", "TMR,abc", "TMR,-1", "VLT,abc", "CODE,abc,ZEROING", "AUD,startup.wav", "PING,extra"):
        check("Bad command", body, ["ERR", "BADCMD"], reply_limit_s)

    # Frames the screen must ignore (no reply)
    print("Ignored frames")
    seq = (screen.seq + 1) % 256
    other = 2 if screen.address == 1 else 1
    for name, line in (("bad checksum", screen.frame("PING", seq, corrupt=True)),
                       ("other screen's address", screen.frame("PING", seq, address=other)),
                       ("no checksum", f">{screen.address},{seq},PING\n".encode("ascii"))):
        if not screen.no_reply_to(line, seq, reply_limit_s):
            failures.append(f"Replied to a frame with {name}")
            print(f"  FAILED: replied to a frame with {name}")

    # A repeated SEQ gets the same reply again. A command that changes the screen (IMG of a different image than the
    # one showing) would show it twice if it ran again; the reply is the evidence here, so check it's the same
    print("Repeated SEQ")
    screen.seq = (screen.seq + 1) % 256
    line = screen.frame(f"IMG,{images[-1]}", screen.seq)
    screen.write(line)
    first = screen.read_reply(screen.seq, reply_limit_s)
    screen.write(line)
    start = time.monotonic()
    second = screen.read_reply(screen.seq, reply_limit_s)
    resend_ms = (time.monotonic() - start) * 1000
    if first is None or first != second:
        failures.append(f"Repeated SEQ: replies {first} then {second}")
        print("  FAILED")
    else:
        print(f"  same reply again in {resend_ms:.0f} ms")

    print()
    if failures:
        print(f"{len(failures)} FAILED:")
        for failure in failures:
            print(f"  {failure}")
        return False
    print("All passed")
    return True


def interactive(screen: Screen) -> None:
    print("Type commands as CMD ARG..., e.g. IMG StartUp.jpg or AUD alignment.wav 1000. Ctrl+Z (Windows) or Ctrl+D "
          "to quit")
    for text in sys.stdin:
        words = text.split()
        if words:
            reply, seconds = screen.command(",".join(words))
            print(f"  -> {reply if reply is not None else 'no reply'} ({seconds * 1000:.0f} ms)")


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("port", help="the USB-RS485 adapter's serial port, e.g. COM5 or /dev/ttyUSB0")
    parser.add_argument("command", nargs="*", help="a command and its arguments, e.g. IMG StartUp.jpg")
    parser.add_argument("--address", type=int, default=1, choices=(1, 2), help="the screen's address (default 1)")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--timeout", type=float, default=0.5, help="seconds to wait for each reply (default 0.5, the "
                        "MCU's)")
    parser.add_argument("--attempts", type=int, default=3, help="sends of each command (default 3, the MCU's)")
    parser.add_argument("--selftest", action="store_true", help="run every command and check each reply")
    parser.add_argument("--quiet", action="store_true", help="don't print each frame")
    args = parser.parse_args()

    screen = Screen(args.port, args.address, args.baud, args.timeout, args.attempts, args.quiet)
    if args.selftest:
        sys.exit(0 if selftest(screen) else 1)
    if args.command:
        reply, seconds = screen.command(",".join(args.command))
        print(f"{reply if reply is not None else 'no reply'} ({seconds * 1000:.0f} ms)")
        sys.exit(0 if reply is not None and reply[0] == "OK" else 1)
    interactive(screen)


if __name__ == "__main__":
    main()
