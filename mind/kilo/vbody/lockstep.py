"""A virtual body and the mind program (kernel/host) on one simulated clock, and the script of a run.

``Lockstep`` serves a body on a Unix socket to ``kilo-mind-host --lockstep`` or ``walk-demo --lockstep``
(kernel/host/body_port.h has the other half and the message layout). The body owns the clock: the mind says
what it wrote in the pass at ``now`` and how far it would wait, the body does everything due up to there, and
answers with the time reached and what it sent. Time stands still while either side works, so a run takes as
long as its computation, and a busy machine makes it slower, never different.

``Script`` is what happens to Kilo in a run, one command a line, ``#`` starts a comment:

    wait S                 S seconds of the body's time
    until S /REGEX/        until the mind's log has a match; after S seconds the script fails and stops
    ir CODE [repeat]       a key of the remote (EVENT IR_KEY; CODE: 0x18 or 24)
    att P R [RP RR RY]     the IMU's attitude (degrees) and rates (deg/s) from the next tick on
    batt MV | batt none    the pack voltage the ADC samples
    imu fresh|none|err     the IMU read result
    say TEXT               print "script: TEXT"
    end                    nothing more: let the mind run to its own end

Its clock starts with the first bytes from the mind. More lines may arrive on a FIFO while it runs. In
lockstep, time runs free while the script has something ahead of it; once it has done every line, a laptop
tool may be talking to the mind, and tools live by the machine's clock, so time then passes no faster than
that. The same script drives a body in real time (kilo.vbody.core on a pty).
"""

from __future__ import annotations

import argparse
import os
import re
import socket
import struct
from collections import deque
from pathlib import Path
from typing import Any, Callable, Protocol

from kilo.protocol import kilo_protocol as P

START_US = 1_000_000  # the clock when the body is made
HEAD_START_US = 100_000  # the body is up this long before the mind is, as when both are programs in real time
TICK_US = P.TICK_MS * 1000
WIRE_US = 200  # from a frame of the mind's to the body's answer on its line
FLAG_WALL = 1

ASK = struct.Struct("<QQI")
ANSWER = struct.Struct("<QQII")
NEVER = (1 << 64) - 1


class LockClock:
    """The simulated clock: seconds when called, as ``time.monotonic``; ``us`` is the time itself."""

    def __init__(self) -> None:
        self.us = START_US

    def __call__(self) -> float:
        return self.us / 1e6


class SteppedBody(Protocol):
    """What ``Lockstep`` needs of a body. Times in us of the shared clock, which is set before each call."""

    def feed(self, data: bytes) -> None: ...      # the mind's bytes, now
    def next_us(self) -> int: ...                 # when it next does something by itself
    def run(self, now_us: int) -> None: ...       # do what is due up to now
    def take(self) -> bytes: ...                  # what it sent since the last call


class Script:
    """The script of a run (above). ``body`` has the commands' methods (``ir_key``, ``set_attitude``, ...)."""

    def __init__(self, body: Any, text: str = "", fifo: str | None = None, mind_log: str | None = None):
        self.body = body
        self.todo: deque[str] = deque(text.splitlines())
        self.mind_log = mind_log
        self._log = b""
        self._log_at = 0
        self._deadline: int | None = None
        self._until: re.Pattern[bytes] | None = None
        self._started = False
        self._ended = False
        self._fifo: int | None = None
        self._partial = ""
        if fifo is not None:
            if not os.path.exists(fifo):
                os.mkfifo(fifo)
            self._fifo = os.open(fifo, os.O_RDWR | os.O_NONBLOCK)  # RDWR: never at its end between writers

    @classmethod
    def add_arguments(cls, ap: argparse.ArgumentParser) -> None:
        ap.add_argument("--script", metavar="FILE", help="what happens in the run (kilo.vbody.lockstep Script)")
        ap.add_argument("--control", metavar="FIFO", help="more lines of the script, as they come (made if missing)")
        ap.add_argument("--mind-log", metavar="FILE", help="the mind's log, for the script's `until`")

    @classmethod
    def from_arguments(cls, body: Any, args: argparse.Namespace) -> "Script":
        return cls(body, Path(args.script).read_text() if args.script else "", args.control, args.mind_log)

    def start(self) -> None:
        self._started = True

    @property
    def busy(self) -> bool:
        """Something is still ahead of it."""
        return self._ended or self._deadline is not None or bool(self.todo)

    def next_us(self) -> int:
        return self._deadline if self._deadline is not None else NEVER

    def poll(self, now_us: int) -> None:
        """Do every line due at now_us."""
        self._read_fifo()
        while self._started and not self._ended:
            if self._until is not None and self._logged(self._until):
                self._until = self._deadline = None
            if self._deadline is not None:
                if now_us < self._deadline:
                    return
                self._deadline = None
                if self._until is not None:
                    print(f"script: FAILED: the mind's log has no /{self._until.pattern.decode()}/", flush=True)
                    self.todo.clear()
                    self._until = None
                    self._ended = True
                    return
            if not self.todo:
                return
            line = self.todo.popleft().partition("#")[0].strip()
            if line:
                try:
                    self._do(line, now_us)
                except (IndexError, ValueError, RuntimeError, AssertionError) as e:
                    print(f"script: FAILED: {line!r}: {e}", flush=True)
                    self._ended = True

    def _do(self, line: str, now_us: int) -> None:
        w = line.split()
        if w[0] == "wait":
            self._deadline = now_us + round(float(w[1]) * 1e6)
        elif w[0] == "until":
            m = re.fullmatch(r"until\s+(\S+)\s+/(.*)/", line)
            if m is None or self.mind_log is None:
                raise ValueError("until S /REGEX/, with --mind-log")
            self._deadline = now_us + round(float(m[1]) * 1e6)
            self._until = re.compile(m[2].encode())
        elif w[0] == "ir":
            self.body.ir_key(int(w[1], 0), repeat=w[2:3] == ["repeat"])
        elif w[0] == "att":
            self.body.script_attitude(*(float(x) for x in w[1:6]))
        elif w[0] == "batt":
            self.body.set_battery(None if w[1] == "none" else float(w[1]))
        elif w[0] == "imu":
            self.body.set_imu(w[1])
        elif w[0] == "say":
            print(f"script: {line[3:].strip()}", flush=True)
        elif w[0] == "end":
            self._ended = True
        else:
            raise ValueError("unknown command")

    def _read_fifo(self) -> None:
        if self._fifo is None:
            return
        try:
            data = os.read(self._fifo, 65536)
        except BlockingIOError:
            return
        *lines, self._partial = (self._partial + data.decode()).split("\n")
        self.todo.extend(lines)

    def _logged(self, pattern: re.Pattern[bytes]) -> bool:
        try:
            with open(str(self.mind_log), "rb") as f:
                f.seek(self._log_at)
                new = f.read()
        except FileNotFoundError:
            return False
        self._log_at += len(new)
        self._log += new
        return pattern.search(self._log) is not None


class Lockstep:
    """The body's side of the shared clock (above). ``every_pass``: the body has inputs beside the serial line
    (a RESET pipe), so the mind must ask at every pass."""

    def __init__(self, path: str, clock: LockClock, body: SteppedBody, script: Script, every_pass: bool = False):
        self.clock, self.body, self.script, self.every_pass = clock, body, script, every_pass
        if os.path.exists(path):
            os.unlink(path)
        while self.body.next_us() <= START_US + HEAD_START_US:  # what it sends waits for the mind, as on a pty
            clock.us = self.body.next_us()
            self.body.run(clock.us)
        clock.us = START_US + HEAD_START_US
        self._listen = socket.socket(socket.AF_UNIX)
        self._listen.bind(path)
        self._listen.listen(1)

    def serve_forever(self) -> None:
        """One mind after another (a mind that reboots comes back); without one, time stands still."""
        while True:
            conn, _ = self._listen.accept()
            with conn:
                try:
                    self._serve(conn)
                except (ConnectionError, EOFError):
                    pass

    def _serve(self, conn: socket.socket) -> None:
        conn.sendall(struct.pack("<Q", self.clock.us))
        stream = conn.makefile("rb")

        def take(n: int) -> bytes:
            data = stream.read(n)
            if len(data) < n:
                raise EOFError
            return data

        while True:
            now, want, n = ASK.unpack(take(ASK.size))
            out = self.exchange(now, want, take(n) if n else b"")
            nxt = self.clock.us if self.every_pass else min(self.body.next_us(), self.script.next_us(), NEVER)
            flags = 0 if self.script.busy else FLAG_WALL
            conn.sendall(ANSWER.pack(self.clock.us, nxt, flags, len(out)) + out)

    def exchange(self, now: int, want: int, data: bytes) -> bytes:
        """The mind's pass at ``now`` wrote ``data``; go on to ``want`` at most. Returns what the body sent."""
        self.clock.us = now
        if data:
            self.script.start()
            self.body.feed(data)
        self.script.poll(now)
        out = self.body.take()
        to = min(want, now + WIRE_US) if out else want
        due = min(self.body.next_us(), self.script.next_us())
        if due <= to:
            to = max(due, now)
        self.clock.us = to
        self.script.poll(to)
        self.body.run(to)
        return out + self.body.take()


class SteppedVirtualBody:
    """The Python body (kilo.vbody.sim VirtualBody) as a SteppedBody. ``make`` gets the transport it writes to."""

    def __init__(self, clock: LockClock, make: Callable[[Any], Any]):
        self._out = bytearray()
        self.vb = make(self)
        self.next_tick = clock.us
        self.vb.power_up()

    # the VirtualBody's transport
    def write(self, data: bytes) -> None:
        self._out += data

    def feed(self, data: bytes) -> None:
        self.vb.process(data)

    def next_us(self) -> int:
        return self.next_tick

    def run(self, now_us: int) -> None:
        while self.next_tick <= now_us:
            self.next_tick += TICK_US
            self.vb.run_tick(self.vb.clock())

    def take(self) -> bytes:
        out = bytes(self._out)
        self._out.clear()
        return out
