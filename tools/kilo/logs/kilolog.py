"""The ``.kilolog`` raw frame log, read.

A binary file of wire frames exactly as they crossed the UART. The walks in
``data/`` fetched by older tools have one each; nothing writes them now, the
recording holds the same frames. ``kilo.logs.reader`` reads it.

Format, version 1 (all integers little-endian)::

    header   8 B   magic b"KILOLOG\\n"
             2 B   u16 meta_len
             n B   meta: UTF-8 JSON object, at least
                   {"version": 1, "proto": [major, minor], "start_wall": time.time(),
                    "start_mono": time.monotonic(), "tick_hz": 50}
    record   1 B   u8 flags: bit 0 direction (0 = rx, body -> Pi; 1 = tx, Pi -> body)
             4 B   u32 t_ms since start_mono (wraps after 49 days)
             1 B   u8 n
             n B   the wire frame: COBS(type | seq | payload | crc16 LE) | 0x00

A record is 6 B + the frame: a TELEMETRY frame is 32-33 B on the wire, so
25 Hz telemetry is ≈39 B x 25 x 3600 ≈ 3.5 MB/h raw. Gzip brings that to
≈1 MB/h; ``*.kilolog.gz`` is read too. A truncated last record (crash mid-write) is ignored.
"""

from __future__ import annotations

import gzip
import json
import os
import struct
from dataclasses import dataclass
from pathlib import Path
from typing import Any, BinaryIO, Iterator

from kilo.protocol import kilo_link_codec as C

MAGIC = b"KILOLOG\n"
VERSION = 1
_REC = struct.Struct("<BIB")


def _open(path: Path) -> BinaryIO:
    if path.suffix == ".gz":
        return gzip.open(path, "rb")  # type: ignore[return-value]
    return open(path, "rb")


def is_kilolog(path: str | os.PathLike) -> bool:
    try:
        with _open(Path(path)) as f:
            return f.read(len(MAGIC)) == MAGIC
    except (OSError, EOFError, gzip.BadGzipFile):
        return False


@dataclass
class KilologRecord:
    t: float  # seconds since start_mono
    direction: str  # "rx" or "tx"
    wire: bytes
    frame: C.Frame | None
    error: str | None  # FrameError kind when the frame does not parse


def read_kilolog(path: str | os.PathLike) -> tuple[dict[str, Any], Iterator[KilologRecord]]:
    """(meta, records). Records are parsed through the reference codec."""
    path = Path(path)
    f = _open(path)
    head = f.read(len(MAGIC) + 2)
    if head[:len(MAGIC)] != MAGIC or len(head) < len(MAGIC) + 2:
        f.close()
        raise ValueError(f"{path}: not a kilolog")
    (n,) = struct.unpack("<H", head[len(MAGIC):])
    meta = json.loads(f.read(n).decode())
    if meta.get("version") != VERSION:
        f.close()
        raise ValueError(f"{path}: kilolog version {meta.get('version')} not supported")

    def gen() -> Iterator[KilologRecord]:
        wraps, last_ms = 0, 0
        with f:
            while True:
                try:
                    h = f.read(_REC.size)
                    if len(h) < _REC.size:
                        return
                    flags, t_ms, n = _REC.unpack(h)
                    wire = f.read(n)
                except (EOFError, gzip.BadGzipFile, OSError):
                    return  # a .gz cut short (crash or kill mid-write): keep what was read
                if len(wire) < n:
                    return
                if t_ms < last_ms - (1 << 31):
                    wraps += 1
                last_ms = t_ms
                t = (t_ms + (wraps << 32)) / 1000.0
                try:
                    fr, err = C.parse_frame(wire), None
                except C.FrameError as e:
                    fr, err = None, e.kind
                yield KilologRecord(t, "tx" if flags & 1 else "rx", wire, fr, err)

    return meta, gen()
