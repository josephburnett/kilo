"""The board's core built with the Pi's whole numbers against this machine's build of it, over recordings
(tests/board_arith.cpp): the same inputs a tick at a time, and every value both put out, to the bit.

    board_arith.py HERE PI FILE.krec ...

What the board was sent and read is each recording's: the mind's frames at the tick the board had them by, the attitude on a
straight line between two readings, the pack's counts. Exit status 1: they differ, or what went through them says little.
"""

import re
import struct
import subprocess
import sys

import numpy as np

from kilo.logs import flight
from kilo.protocol import kilo_protocol as P

START, EPOCH, FRAME, TICK = range(4)
OUT = np.dtype([("joint", "<i2", 11), ("corr", "<i2", 2), ("ref", "<i2", 2), ("head", "<i2", 3), ("counts", "<u2", 16), ("batt_mv", "<u2"),
                ("mode", "u1"), ("limited", "u1"), ("support", "u1"), ("given", "u1")])
SENT = (P.Pose, P.SetPosture, P.SetHead, P.SetBalance)


def op(kind: int, body: bytes) -> bytes:
    return bytes((len(body), kind)) + body


def ops(s: flight.Stream) -> tuple[bytes, int]:
    """The recording as the program reads it, and how many ticks."""
    counts = {m.tick: m for f in s.frames if isinstance(m := f.msg, P.BatteryRaw)}
    out, sent, before, ticks = [], [], None, 0
    for f in s.frames:
        if f.direction == "tx":
            if isinstance(f.msg, SENT) and len(f.payload) == f.msg.MIN_LEN:
                sent.append(op(FRAME, bytes((f.type,)) + f.payload))
            continue
        t = f.msg
        if f.old or not isinstance(t, P.Telemetry):
            continue
        n = (t.tick - before.tick) & 0xFFFF if before is not None else 0
        if not 0 < n <= P.TICK_HZ:
            out.append(op(START, struct.pack("<HB", t.tick, t.epoch)))
        elif t.epoch != before.epoch:
            out.append(op(EPOCH, bytes((t.epoch,))))
        out += sent
        sent.clear()
        for i in range(1, n + 1) if n <= P.TICK_HZ else ():
            def at(name: str) -> int:
                a, b = getattr(before, name), getattr(t, name)
                return a + int((b - a) * i / n)
            c = counts.get((before.tick + i) & 0xFFFF)
            over = abs(at("pitch")) > 90 * 16 or abs(at("roll")) > 90 * 16
            fault = bool(t.flags & P.TelemetryFlags.IMU_FAULT)
            out.append(op(TICK, struct.pack(
                "<6h2H4B", at("pitch"), at("roll"), at("rate_pitch"), at("rate_roll"), at("rate_yaw"), -16384 if over else 16384,
                c.pack_counts if c else 0, c.supply_counts if c else 0, 0 if fault else 1, 1, c is not None, bool(c and c.supply_counts))))
            ticks += 1
        before = t
    return b"".join(out), ticks


def main(here: str, pi: str, files: list[str]) -> int:
    bad = moved = corrected = total = 0
    for path in files:
        given, ticks = ops(flight.load(path))
        a, b = (np.frombuffer(subprocess.run([p], input=given, stdout=subprocess.PIPE, check=True).stdout, OUT) for p in (here, pi))
        if not len(a) == len(b) == ticks:
            print(f"{path}: {len(a)} and {len(b)} of {ticks} ticks")
            return 1
        unlike = np.flatnonzero(a != b)
        moved += int((np.abs(np.diff(a["joint"][:, 3:].astype(int), axis=0)).max(axis=1) > 0).sum())
        looked = int((np.abs(np.diff(a["head"].astype(int), axis=0)).max(axis=1) > 0).sum())
        corrected += int((a["corr"] != 0).any(axis=1).sum())
        total += ticks
        name = re.sub(r".*/", "", path)
        print(f"{name}: {ticks} ticks, the head moving in {looked}: {len(unlike)} not alike")
        if len(unlike):
            k = int(unlike[0])
            print("  first at tick", k, *(f"{n}: {a[n][k]} here, {b[n][k]} on the Pi's" for n in OUT.names if (a[n][k] != b[n][k]).any()))
            bad += 1
    print(f"{total} ticks: the legs moving in {moved}, the balance correcting in {corrected}")
    return 1 if bad or not moved or not corrected else 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1], sys.argv[2], sys.argv[3:]))
