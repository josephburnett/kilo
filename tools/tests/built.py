"""Recordings the tests build: records in blocks, byte for byte as protocol/wire.toml "The flight recorder" says
(the kernel's own writer is checked against the reader in kernel/host/tests/test_reader.cpp), read back through
kilo.logs.flight as any recording is."""

from __future__ import annotations

import struct
import zlib
from typing import Any

from kilo.core import recording
from kilo.logs import flight, walkrec
from kilo.protocol import kilo_protocol as P
from kilo.vbody.core import CoreBody

Record = tuple[int, int, bytes]  # its time (us, the mind's clock), its kind, its payload
HEADER = P.RecordBlockHeader.SIZE
MAGIC = P.HOST_RECORD_BLOCK_MAGIC.to_bytes(4, "little")


def rec(kind: int, t_us: int, payload: bytes) -> Record:
    return (t_us, kind, payload)


def frame(kind: int, t_us: int, msg: Any, seq: int = 0) -> Record:
    typ = next((i for i, c in P.OLD_MESSAGES.items() if isinstance(msg, c)), None) or msg.ID  # (protocol 2's have none)
    return rec(kind, t_us, bytes([typ, seq & 0xFF]) + msg.pack())


def mark(t_us: int, text: str) -> Record:
    return rec(P.WalkRecord.MARK, t_us, text.encode())


def log(t_us: int, text: str, level: int = 1) -> Record:
    return rec(P.WalkRecord.LOG, t_us, bytes([level]) + text.encode())


def run_mark(t_us: int, run_id: int, kind: int, event: int) -> Record:
    return rec(P.WalkRecord.RUN, t_us, P.RunMark(id=run_id, kind=kind, event=event).pack())


def typed(t_us: int, kind: int, record: Any, texts: dict[str, str] | None = None) -> Record:
    names = P.RECORDS[kind][1]
    return rec(kind, t_us, record.pack() + b"\0".join((texts or {}).get(n, "").encode() for n in names))


def packed(kind: int, after_us: int, payload: bytes) -> bytes:
    """A record in its block, after_us from the block's start."""
    n = len(payload)
    return struct.pack("<BBI", kind, n & 0xFF, after_us) + \
        (bytes([n >> 8, 0]) if kind >= P.HOST_RECORD_LONG_KIND else b"") + payload


def blocks(records: list[Record], boot: int = 0, seq0: int = 0, crc: bool = True, open_last: bool = True,
           skipped: int = 3) -> bytes:
    """Records into blocks of host.record_block_bytes; each block's t0 is its first record's time; the last one
    open (crc 0)."""
    out: list[bytes] = []
    cur: list[bytes] = []
    size, t0 = HEADER, 0

    def seal(last: bool) -> None:
        body = b"".join(cur)
        c = 0 if (last and open_last) or not crc else zlib.crc32(body)
        out.append(P.RecordBlockHeader(magic=P.HOST_RECORD_BLOCK_MAGIC, boot=boot, seq=seq0 + len(out),
                                       used=HEADER + len(body), t0_us_lo=t0 & 0xFFFFFFFF, t0_us_hi=t0 >> 32,
                                       records=len(cur), skipped=skipped, crc32=c).pack() + body)

    for t, kind, payload in sorted(records, key=lambda x: x[0]):
        t0 = t0 if cur else t
        r = packed(kind, t - t0, payload)
        if size + len(r) > P.HOST_RECORD_BLOCK_BYTES:
            seal(False)
            cur, size, t0 = [], HEADER, t
            r = packed(kind, 0, payload)
        cur.append(r)
        size += len(r)
    if cur:
        seal(True)
    return b"".join(out)


class Tape:
    """A recording said record by record, in any order; stream() is what the reader makes of it."""

    def __init__(self, seq0: int = 0, **meta: Any) -> None:
        self.records: list[Record] = []
        self.meta, self.seq0 = meta, seq0

    def frame(self, t_us: int, direction: str, msg: Any) -> None:
        self.records.append(frame(P.WalkRecord.RX if direction == "rx" else P.WalkRecord.TX, t_us, msg))

    def mark(self, t_us: int, word: str, fields: dict[str, Any] | None = None) -> None:
        self.records.append(mark(t_us, " ".join([word] + [f"{k}={v}" for k, v in (fields or {}).items()])))

    def log(self, t_us: int, level: int, text: str) -> None:
        self.records.append(log(t_us, text, level))

    def typed(self, t_us: int, kind: int, record: Any, texts: dict[str, str] | None = None) -> None:
        self.records.append(typed(t_us, kind, record, texts))

    def run(self, t_us: int, run_id: int, kind: int, event: int) -> None:
        self.records.append(run_mark(t_us, run_id, kind, event))

    def plan(self, t_us: int, plan: Any) -> None:
        self.records.append(rec(P.WalkRecord.PLAN, t_us, plan.pack()))

    def stream(self) -> flight.Stream:
        s = flight.parse_blocks(blocks(self.records, boot=self.meta.get("boot", 0), seq0=self.seq0))
        s.meta.update(self.meta)
        return s

    def walk(self) -> walkrec.Walk:
        return bare_walk(b"".join(packed(kind, t, p) for t, kind, p in sorted(self.records, key=lambda x: x[0])))


class OnTape:
    """A board (kilo.vbody.core CoreBody) and what a mind sends it, recorded as Kilo's mind records the line: each frame
    sent with its sequence number, each the board sends when it was read."""

    def __init__(self, core: Any, **meta: Any) -> None:
        self.core, self.tape, self._said = core, Tape(**meta), 0

    def send(self, msg: Any) -> None:
        """Between two ticks, long enough before the next for the board to have it then."""
        t = self.core.clock.us + 1000
        self.tape.records.append(frame(P.WalkRecord.TX, t, msg, self.core._seq))
        self.core.send(msg)

    def step(self, n: int = 1) -> None:
        for _ in range(n):
            self.core.step()
            for _, name, msg in self.core.sent[self._said:]:
                self.tape.records.append(frame(P.WalkRecord.RX, self.core.clock.us + 8000, msg))
            self._said = len(self.core.sent)

    def stream(self) -> flight.Stream:
        return self.tape.stream()


def standing_nose_up(bump_a16: int = 0) -> OnTape:
    """The board standing, its balance on at half the usual gain, his nose 10 deg up for 4 s; in the second half of them its
    correction said ``bump_a16`` off."""
    t = OnTape(CoreBody(), boot=99)
    t.send(P.SetBalance(enable=1, kp_q8=128, kd_ms=30, deadband_deg=2, max_corr_deg=15))
    t.step(20)
    t.send(P.SetPosture(epoch=0, posture=P.Posture.STAND, transition_ticks=1, flags=0))
    for i in range(400):
        if i % 10 == 0:
            t.send(P.Heartbeat())
        if i in (80, 280):
            t.core.set_attitude(-10.0 if i == 80 else 0.0)
        t.step()
    rx = [k for k, (_, kind, p) in enumerate(t.tape.records) if kind == P.WalkRecord.RX and p[0] == P.Telemetry.ID]
    for k in rx[len(rx) // 2:]:
        at, kind, p = t.tape.records[k]
        m = P.Telemetry.unpack(p[2:])
        m.corr_pitch += bump_a16
        t.tape.records[k] = (at, kind, p[:2] + m.pack())
    return t


def walk_file(records: bytes, meta: str = "{}") -> bytes:
    """One walk's records alone, their times from its start (host.walk_format 1), as older tools kept them (.kwalk)."""
    return b"KILOWALK\n" + struct.pack("<H", len(meta)) + meta.encode() + records


def bare_walk(records: bytes) -> walkrec.Walk:
    return walkrec.walk_in(flight.Stream(recording.Recording(walk_file(records))))
