"""Pictures from Kilo's camera, on the laptop: the bytes the mind sends (protocol/wire.toml enum camera_format)
into pixels, colours and a PNG file. kilo.cli_camera is the command; HostLink.camera_frame() gets the bytes.

    px = unpack(frame.data, frame.width, frame.height)   # uint16, rows x columns, 0..1023: what the sensor saw
    rgb = to_rgb(px)                                     # uint8, rows x columns x 3, for looking at
    write_png(path, rgb)

Pictures never go into the repository: check_outside_repo() refuses a path inside it.
"""

from __future__ import annotations

import struct
import zlib
from pathlib import Path

import numpy as np

REPO = Path(__file__).resolve().parents[2]
DEFAULT_DIR = Path.home() / "kilo-logs" / "camera"
MAX = 1023  # a 10-bit pixel
GAMMA = 2.2


def check_outside_repo(path: Path) -> Path:
    """path, unless it lies in this checkout (ValueError): photos and videos never go into the repository."""
    if path.resolve().is_relative_to(REPO):
        raise ValueError(f"{path} is inside the repository ({REPO}): pictures are not kept there")
    return path


def unpack(data: bytes, width: int, height: int) -> np.ndarray:
    """GBRG10P to one 10-bit value a pixel."""
    if len(data) != width * height * 5 // 4:
        raise ValueError(f"{len(data)} bytes are not a {width}x{height} frame of 10 bits a pixel")
    g = np.frombuffer(data, np.uint8).reshape(-1, 5).astype(np.uint16)
    low = (g[:, 4:5] >> np.array([0, 2, 4, 6], np.uint16)) & 3
    return (g[:, :4] << 2 | low).reshape(height, width)


def _spread(a: np.ndarray, side: float, corner: float) -> np.ndarray:
    """Each pixel plus its 4 side neighbours * side and its 4 corner ones * corner. The edge is mirrored, which
    keeps the Bayer pattern."""
    p = np.pad(a, 1, mode="reflect")
    out = p[1:-1, 1:-1] + side * (p[:-2, 1:-1] + p[2:, 1:-1] + p[1:-1, :-2] + p[1:-1, 2:])
    if corner:
        out += corner * (p[:-2, :-2] + p[:-2, 2:] + p[2:, :-2] + p[2:, 2:])
    return out


def demosaic(px: np.ndarray) -> np.ndarray:
    """The two colours each pixel lacks, averaged from its neighbours (bilinear): float32, 0..1023, RGB."""
    r, g, b = (np.zeros(px.shape, np.float32) for _ in range(3))
    g[0::2, 0::2] = px[0::2, 0::2]
    b[0::2, 1::2] = px[0::2, 1::2]
    r[1::2, 0::2] = px[1::2, 0::2]
    g[1::2, 1::2] = px[1::2, 1::2]
    return np.dstack([_spread(r, 0.5, 0.25), _spread(g, 0.25, 0.0), _spread(b, 0.5, 0.25)])


def to_rgb(px: np.ndarray) -> np.ndarray:
    """A picture to look at: demosaiced, 8 bits, with the usual gamma (the sensor's values are linear in the
    light and look too dark as they are). The colours are the sensor's own, uncorrected."""
    table = np.rint(255 * (np.arange(MAX + 1) / MAX) ** (1 / GAMMA)).astype(np.uint8)
    return table[np.clip(np.rint(demosaic(px)), 0, MAX).astype(np.uint16)]


def png(px: np.ndarray) -> bytes:
    """uint8, rows x columns x 3 (RGB) or rows x columns (grey)."""
    h, w = px.shape[:2]
    colours = 1 if px.ndim == 2 else 3
    rows = np.zeros((h, 1 + w * colours), np.uint8)  # each row after its filter byte, 0: none
    rows[:, 1:] = px.reshape(h, w * colours)

    def chunk(kind: bytes, body: bytes) -> bytes:
        return struct.pack(">I", len(body)) + kind + body + struct.pack(">I", zlib.crc32(kind + body))

    return (b"\x89PNG\r\n\x1a\n" + chunk(b"IHDR", struct.pack(">IIBBBBB", w, h, 8, 0 if colours == 1 else 2, 0, 0, 0))
            + chunk(b"IDAT", zlib.compress(rows.tobytes(), 1)) + chunk(b"IEND", b""))


def write_png(path: Path, px: np.ndarray) -> None:
    check_outside_repo(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(png(px))
