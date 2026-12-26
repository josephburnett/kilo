"""For kernel/host/test.sh: the PNGs `kilo camera` wrote from kilo-mind-host's test pattern
(kernel/host/pattern_camera.h) show it: red grows left to right, green top to bottom, blue is the frame's
seq's; and the stream's index.csv names each file with its seq and time, both rising."""

import csv
import struct
import sys
import zlib
from pathlib import Path

import numpy as np

from kilo.camera import GAMMA


def read(path: Path) -> np.ndarray:
    b = path.read_bytes()
    assert b[:8] == b"\x89PNG\r\n\x1a\n"
    at, idat, size = 8, b"", (0, 0)
    while at < len(b):
        n, kind = struct.unpack(">I4s", b[at:at + 8])
        body = b[at + 8:at + 8 + n]
        assert struct.unpack(">I", b[at + 8 + n:at + 12 + n])[0] == zlib.crc32(kind + body)
        if kind == b"IHDR":
            size = struct.unpack(">II", body[:8])
        idat += body if kind == b"IDAT" else b""
        at += 12 + n
    return np.frombuffer(zlib.decompress(idat), np.uint8).reshape(size[1], 1 + size[0] * 3)[:, 1:].reshape(
        size[1], size[0], 3)


def shade(v: float) -> float:
    return 255 * (v / 1023) ** (1 / GAMMA)


def check(path: Path, seq: int | None) -> None:
    rgb = read(path).astype(float)
    assert rgb.shape == (480, 640, 3), rgb.shape
    for x, y in ((100, 100), (320, 240), (600, 50), (50, 440)):
        r, g, _ = rgb[y, x]
        assert abs(r - shade(x * 1023 / 639)) < 3 and abs(g - shade(y * 1023 / 479)) < 3, (path, x, y, rgb[y, x])
    blue = rgb[2:-2, 2:-2, 2]
    assert blue.min() == blue.max(), f"{path}: more than one frame's blue"
    assert seq is None or abs(blue[0, 0] - shade(seq * 16 % 1024)) < 1, (path, seq, blue[0, 0])


top = Path(sys.argv[1])
check(top / "snap.png", None)
rows = list(csv.DictReader(open(top / "stream" / "index.csv", encoding="ascii")))
assert len(rows) >= 3, f"{len(rows)} frames in the stream"
for row in rows:
    check(top / "stream" / row["file"], int(row["seq"]))
for a, b in zip(rows, rows[1:]):
    assert int(b["seq"]) > int(a["seq"]) and int(b["t_us"]) > int(a["t_us"])
print(f"   {len(rows) + 1} pictures checked against the pattern")
