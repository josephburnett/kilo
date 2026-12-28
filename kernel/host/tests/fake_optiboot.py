#!/usr/bin/env python3
"""A body that can be flashed, in lockstep with the mind (kilo.vbody.lockstep): the board's own core
(kilo.vbody.core) until its RESET line is pulled, then optiboot speaking STK500v1,
then the core again as the new firmware. For kilo-mind-host
--reset-fifo (kernel/host/posix.h FifoResetGpio) and `kilo flash --host`
(kernel/host/test.sh).

  fake_optiboot.py --lockstep SOCKET --reset-fifo PATH [--build HEX] [--new-build HEX]
                   [--no-bootloader] [--no-firmware] [--listen-ms MS] [--image-out FILE] [--script FILE] [--control FIFO]

RESET is a named pipe this program creates: 'L' pulls the line low (the
firmware stops), 'H' releases it. Then, as the Uno's optiboot:
- it listens --listen-ms after the release (start-up delay and 3 LED
  flashes, 440 ms); until then the 328P's RX FIFO keeps the first three
  bytes and loses the rest;
- GET_SYNC, ENTER_PROGMODE and the others: INSYNC OK; LOAD_ADDRESS (word
  address); PROG_PAGE stores the page; READ_PAGE reads it back; READ_SIGN
  is 1E 95 0F; LEAVE_PROGMODE answers and starts the firmware;
- a command not ended by CRC_EOP, or 1 s without a byte (its watchdog),
  also starts the firmware.
The firmware starts 0.3 s later (its init), a fresh board. A fake
cannot run AVR code, so after a programming session it reports --new-build
as HELLO.fw_build; the reset cause follows the body's reset record
: FLASHED when the build changed, else
WARM_UNEXPECTED. --no-bootloader: RESET just restarts the firmware, which speaks
as soon as it runs. --no-firmware: nothing runs until it has been programmed.
--image-out: after LEAVE_PROGMODE, the programmed bytes (up to the last page
written) go to FILE.

Prints one line per event.
"""
from __future__ import annotations

import argparse
import os
import sys

from kilo.protocol import kilo_protocol as P
from kilo.vbody.core import CORE_BUILD, CoreBody
from kilo.vbody.lockstep import NEVER, LockClock, Lockstep, Script

INSYNC, OK, CRC_EOP = 0x14, 0x10, 0x20
GET_SYNC, LOAD_ADDRESS, PROG_PAGE, READ_PAGE, READ_SIGN, LEAVE = 0x30, 0x55, 0x64, 0x74, 0x75, 0x51
SIGNATURE = bytes([0x1E, 0x95, 0x0F])
APP_BOOT_US = 300_000
WATCHDOG_US = 1_000_000


class Body:
    """The firmware and its bootloader as one kilo.vbody.lockstep SteppedBody. Times in us of the shared clock."""

    def __init__(self, clock: LockClock, fifo: int, args: argparse.Namespace):
        self.clock = clock
        self.fifo = fifo
        self.args = args
        self.build = args.build
        self.firmware = not args.no_firmware
        self.mode = "app"  # app, reset (RESET low), boot
        self.app: CoreBody | None = None
        self.app_at = NEVER
        self.cause = P.ResetCause.COLD
        self.flash = bytearray(b"\xff" * 32768)
        self.top = 0
        self.programmed = False
        self.rx = bytearray()
        self.out = bytearray()
        self.listen_at = 0
        self.last_rx = 0
        self.addr = 0
        self.start_app(clock.us, delay=0)
        self.run(clock.us)

    def say(self, text: str) -> None:
        print(text, flush=True)

    # ---- the firmware ----------------------------------------------------------------
    def start_app(self, now: int, delay: int = APP_BOOT_US) -> None:
        was = self.build
        if self.programmed:
            self.build, self.firmware = self.args.new_build, True
        if delay > 0:  # a reset, not power-on
            self.cause = P.ResetCause.FLASHED if self.build != was else P.ResetCause.WARM_UNEXPECTED
        self.programmed = False
        self.mode = "app"
        self.app_at = now + delay

    def stop_app(self) -> None:
        self.app = None
        self.app_at = NEVER

    # ---- RESET ----------------------------------------------------------------------
    def read_reset(self) -> None:
        try:
            levels = os.read(self.fifo, 64).decode("ascii", "replace")
        except BlockingIOError:
            return
        for level in levels:
            if level == "L":
                self.stop_app()
                self.mode = "reset"
                self.say("RESET low")
            elif level == "H" and self.mode == "reset":
                self.say("RESET released")
                if self.args.no_bootloader:
                    self.start_app(self.clock.us)
                else:
                    self.mode = "boot"
                    self.listen_at = self.last_rx = self.clock.us + round(self.args.listen_ms * 1000)
                    self.rx.clear()

    # ---- the SteppedBody ------------------------------------------------------------
    def feed(self, data: bytes) -> None:
        self.read_reset()
        now = self.clock.us
        if self.mode == "app" and self.app is not None:
            self.app.feed(data)
        elif self.mode == "boot":
            for b in data:
                if now >= self.listen_at or len(self.rx) < 3:  # the 328P's FIFO and shift register
                    self.rx.append(b)
            self.last_rx = max(now, self.listen_at)
            self.parse(now)
        # reset, or the firmware still starting: lost

    def next_us(self) -> int:
        if self.mode == "boot":
            return self.listen_at if self.clock.us < self.listen_at else self.last_rx + WATCHDOG_US
        if self.mode == "app":
            return self.app.next_us() if self.app is not None else self.app_at if self.firmware else NEVER
        return NEVER

    def run(self, now_us: int) -> None:
        self.read_reset()
        if self.mode == "boot":
            self.parse(now_us)
            if self.mode == "boot" and now_us >= self.last_rx + WATCHDOG_US:
                self.say("optiboot: watchdog, starting the firmware")
                self.start_app(now_us)
        if self.mode == "app":
            if self.app is None and now_us >= self.app_at and self.firmware:
                self.app_at = NEVER
                self.app = CoreBody(self.clock, fw_build=self.build, cause=int(self.cause), boot_s=0.0)
                self.say(f"firmware: build {self.build:08x} reset {P.ResetCause(self.cause).name}")
            if self.app is not None:
                self.app.run(now_us)

    def take(self) -> bytes:
        out = bytes(self.out) + (self.app.take() if self.app is not None else b"")
        self.out.clear()
        return out

    # ---- optiboot -------------------------------------------------------------------
    def send(self, data: bytes) -> None:
        self.out += data

    def parse(self, now: int) -> None:
        if now < self.listen_at:
            return
        while self.mode == "boot" and self.rx:
            cmd = self.rx[0]
            need = 2
            if cmd == LOAD_ADDRESS:
                need = 4
            elif cmd == PROG_PAGE:
                need = 5 + (self.rx[1] << 8 | self.rx[2]) if len(self.rx) >= 3 else 1 << 20
            elif cmd == READ_PAGE:
                need = 5
            if len(self.rx) < need:
                return
            c = bytes(self.rx[:need])
            del self.rx[:need]
            if c[-1] != CRC_EOP:
                self.say(f"optiboot: command {cmd:02x} not ended by CRC_EOP: watchdog reset")
                self.start_app(now)
                return
            if cmd == GET_SYNC:
                self.say("optiboot: GET_SYNC")
                self.send(bytes([INSYNC, OK]))
            elif cmd == LOAD_ADDRESS:
                self.addr = (c[1] | c[2] << 8) * 2
                self.send(bytes([INSYNC, OK]))
            elif cmd == PROG_PAGE:
                n = c[1] << 8 | c[2]
                self.flash[self.addr:self.addr + n] = c[4:4 + n]
                self.top = max(self.top, self.addr + n)
                self.programmed = True
                self.send(bytes([INSYNC, OK]))
            elif cmd == READ_PAGE:
                n = c[1] << 8 | c[2]
                self.send(bytes([INSYNC]) + bytes(self.flash[self.addr:self.addr + n]) + bytes([OK]))
            elif cmd == READ_SIGN:
                self.send(bytes([INSYNC]) + SIGNATURE + bytes([OK]))
            elif cmd == LEAVE:
                self.send(bytes([INSYNC, OK]))
                self.say(f"optiboot: LEAVE_PROGMODE, {self.top // 128} pages programmed")
                if self.args.image_out:
                    with open(self.args.image_out, "wb") as f:
                        f.write(self.flash[:self.top])
                self.start_app(now + 16_000)  # WATCHDOG_16MS
                return
            else:
                self.send(bytes([INSYNC, OK]))


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--lockstep", metavar="SOCKET", required=True)
    ap.add_argument("--reset-fifo", required=True)
    ap.add_argument("--build", type=lambda x: int(x, 16), default=CORE_BUILD)
    ap.add_argument("--new-build", type=lambda x: int(x, 16), default=None)
    ap.add_argument("--no-bootloader", action="store_true")
    ap.add_argument("--no-firmware", action="store_true")
    ap.add_argument("--listen-ms", type=float, default=440.0)
    ap.add_argument("--image-out", default=None)
    Script.add_arguments(ap)
    args = ap.parse_args()
    if args.new_build is None:
        args.new_build = args.build
    if not os.path.exists(args.reset_fifo):
        os.mkfifo(args.reset_fifo)
    # O_RDWR: the pipe never reads as closed while the mind is not attached.
    fifo = os.open(args.reset_fifo, os.O_RDWR | os.O_NONBLOCK)
    clock = LockClock()
    body = Body(clock, fifo, args)
    server = Lockstep(args.lockstep, clock, body, Script.from_arguments(body, args), every_pass=True)
    print(f"fake optiboot body in lockstep on {args.lockstep} (RESET {args.reset_fifo})", flush=True)
    server.serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
