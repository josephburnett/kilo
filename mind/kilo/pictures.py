"""The repository's filter on the picture streams, and the store that holds what it takes out.

A recording as Kilo made it has pictures in it (REDUCED, RAW). The repository is public and keeps none: the
sink "repository" of those streams has the filter DIGEST (protocol/streams.toml [streams]), and this is that filter.
Everything written from a fetch goes through ``to_repository``: each picture record's bytes are replaced by their
size and SHA-256 (``P.PictureDigest``), everything else stays as it is, and the bytes go into the store, a folder
outside the repository (STORE_DIR). ``rebuild`` puts them back: the recording byte for byte as it was.

    kept = to_repository(blocks, Store())      # blocks: flight-recorder blocks back to back, as fetched
    rebuild(kept, Store()) == blocks

A block's length and CRC are made to fit what it holds now; a block that was damaged stays exactly as damaged (its
CRC is wrong by the same bits). In a damaged block, and between blocks, nothing says which bytes are a picture's:
there the whole stretch goes to the store (picture_flags BLOCK) when it could hold any.

The store: one file per boot, ``bN.pictures``, entries back to back (SHA-256, size u32, the bytes), only ever
added to. The digest is the address: the same bytes are kept once however often a boot is fetched, and two boots of
one number (another card) do not disturb each other.
"""

from __future__ import annotations

import hashlib
import struct
import zlib
from pathlib import Path

from kilo import camera
from kilo.logs import flight
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STREAMS

STORE_DIR = Path.home() / "kilo-logs" / "pictures"
FILTERED = {int(P.WalkRecord[s.record]) for s in STREAMS.values() if s.repository == "DIGEST"}

_DIGEST, _BLOCK = int(P.PictureFlags.DIGEST), int(P.PictureFlags.BLOCK)
_LONG = struct.Struct("<BBIBB")
_HEAD = P.RecPicture.SIZE
_MAGIC = struct.pack("<I", flight.BLOCK_MAGIC)


class Missing(Exception):
    """A picture's bytes are not in the store."""


class Store:
    _ENTRY = struct.Struct("<32sI")

    def __init__(self, root: Path | None = None) -> None:
        self.root = camera.check_outside_repo(Path(root or STORE_DIR).expanduser())
        self._index: dict[int, dict[bytes, tuple[int, int]]] = {}  # boot: {sha: (offset, size)}

    def path(self, boot: int) -> Path:
        return self.root / f"b{boot}.pictures"

    def _entries(self, boot: int) -> dict[bytes, tuple[int, int]]:
        if boot in self._index:
            return self._index[boot]
        out = self._index[boot] = {}
        path = self.path(boot)
        if not path.is_file():
            return out
        total, at = path.stat().st_size, 0
        with open(path, "r+b") as f:
            while at + self._ENTRY.size <= total:
                f.seek(at)
                sha, size = self._ENTRY.unpack(f.read(self._ENTRY.size))
                if at + self._ENTRY.size + size > total:
                    break
                out[sha] = (at + self._ENTRY.size, size)
                at += self._ENTRY.size + size
            if at < total:  # an earlier write cut short: what it was writing is written again
                f.truncate(at)
        return out

    def add(self, boot: int, parts: dict[bytes, bytes]) -> int:
        """The parts ({SHA-256: bytes}) the boot's file does not hold yet; how many bytes that was."""
        have = self._entries(boot)
        new = {k: v for k, v in parts.items() if k not in have}
        if not new:
            return 0
        self.root.mkdir(parents=True, exist_ok=True)
        with open(self.path(boot), "ab") as f:
            at = f.seek(0, 2)
            for sha, data in new.items():
                f.write(self._ENTRY.pack(sha, len(data)) + data)
                have[sha] = (at + self._ENTRY.size, len(data))
                at += self._ENTRY.size + len(data)
        return sum(map(len, new.values()))

    def get(self, boot: int, sha: bytes) -> bytes:
        at = self._entries(boot).get(sha)
        if at is None:
            raise Missing(f"a picture of boot {boot} (sha256 {sha.hex()[:12]}..) is not in {self.path(boot)}")
        with open(self.path(boot), "rb") as f:
            f.seek(at[0])
            data = f.read(at[1])
        if hashlib.sha256(data).digest() != sha:
            raise Missing(f"{self.path(boot)} is damaged: the bytes of sha256 {sha.hex()[:12]}.. are others")
        return data


def _digest_record(kind: int, t: int, head: P.RecPicture, data: bytes, was_len: int, parts: dict[bytes, bytes],
                   flags: int = _DIGEST) -> bytes:
    sha = hashlib.sha256(data).digest()
    parts[sha] = bytes(data)
    head.flags |= flags
    head.was_len = was_len
    body = head.pack() + P.PictureDigest(bytes=len(data), sha256=tuple(sha)).pack()
    return _LONG.pack(kind, len(body) & 0xFF, t, len(body) >> 8, 0) + body


def _whole(data: bytes, parts: dict[bytes, bytes]) -> bytes:
    head = P.RecPicture(seq=0, offset=0, bytes=len(data), width=0, height=0, format=0, flags=0, was_len=0)
    return _digest_record(int(P.WalkRecord.RAW), 0, head, data, 0, parts, _DIGEST | _BLOCK)


def _header(old: bytes, used: int, old_body: bytes, new_body: bytes) -> bytes:
    """A block's header with another body behind it: its length, and a CRC as right or as wrong as it was."""
    h = P.RecordBlockHeader.unpack(old)
    h.used = used
    if h.crc32 != 0:  # 0: the block was still being written
        h.crc32 ^= zlib.crc32(old_body) ^ zlib.crc32(new_body)
    return h.pack()


def _split_body(body: bytes, damaged: bool, cut: bool, parts: dict[bytes, bytes]) -> bytes:
    """A block's records with the pictures' bytes taken out."""
    out, end, any_picture, unknown = [], 0, False, False
    for i, kind, t, at, ln, have in flight.raw_records(body):
        end = at + have
        unknown = unknown or kind not in P.WalkRecord._value2member_map_
        head = P.RecPicture.unpack(body[at:at + _HEAD]) if kind in FILTERED and have > _HEAD else None
        if head is not None and not head.flags & _DIGEST:  # (a digest: this was filtered before)
            any_picture = True
            out.append(_digest_record(kind, t, head, body[at + _HEAD:at + have], ln, parts))
        else:
            out.append(body[i:at + have])
    if (damaged and (any_picture or unknown or end != len(body))) or (cut and unknown):
        return _whole(body, parts)
    return b"".join(out) + body[end:]


def to_repository(data: bytes, store: Store | None) -> bytes:
    """Flight-recorder blocks as the repository keeps them; their pictures' bytes are in the store when this
    returns, and the recording has been put together again from both and compared (ValueError: it is not the same).
    store None: only what the repository would keep. What was filtered already stays as it is."""
    out: list[bytes] = []
    parts: dict[int, dict[bytes, bytes]] = {}
    boot, i, n = 0, 0, len(data)
    while i < n:
        if data[i:i + 4] != _MAGIC or i + flight.HDR > n:
            j = data.find(_MAGIC, i + 1)
            j = n if j < 0 else j
            out.append(_between(data[i:j], boot, parts.setdefault(boot, {})))
            i = j
            continue
        head = data[i:i + flight.HDR]
        h = P.RecordBlockHeader.unpack(head)
        if not flight.HDR <= h.used <= flight.BLOCK_BYTES:
            j = data.find(_MAGIC, i + 4)
            j = n if j < 0 else j
            out.append(_between(data[i:j], boot, parts.setdefault(boot, {})))
            i = j
            continue
        boot = h.boot
        body = data[i + flight.HDR:i + h.used]
        cut = len(body) < h.used - flight.HDR
        damaged = not cut and h.crc32 != 0 and zlib.crc32(body) != h.crc32
        new = _split_body(body, damaged, cut, parts.setdefault(boot, {}))
        out.append((head if new == body else _header(head, h.used - len(body) + len(new), body, new)) + new)
        i += h.used
    kept = b"".join(out)
    if store is not None and kept != data:
        for b, got in parts.items():
            if got:
                store.add(b, got)
        if rebuild(kept, store) != data:
            raise ValueError("the recording cannot be put together again from the repository's copy and the picture "
                             "store: nothing is written")
    return kept


def _between(data: bytes, boot: int, parts: dict[bytes, bytes]) -> bytes:
    """Bytes that are no block, as a block that says so (flight.NOT_A_BLOCK)."""
    body = _whole(data, parts)
    return P.RecordBlockHeader(magic=flight.BLOCK_MAGIC, boot=boot, seq=flight.NOT_A_BLOCK, used=flight.HDR + len(body),
                               t0_us_lo=0, t0_us_hi=0, records=len(data), skipped=0, crc32=zlib.crc32(body)).pack() + body


def _join_body(body: bytes, boot: int, store: Store) -> bytes:
    """A block's records with the pictures' bytes back in."""
    out, end = [], 0
    for i, kind, t, at, ln, have in flight.raw_records(body):
        end = at + have
        head = P.RecPicture.unpack(body[at:at + _HEAD]) if kind in FILTERED and have > _HEAD else None
        if head is None or not head.flags & _DIGEST:
            out.append(body[i:at + have])
            continue
        d = P.PictureDigest.unpack(body[at + _HEAD:at + have])
        data = store.get(boot, bytes(d.sha256))
        if head.flags & _BLOCK:
            return data
        was = head.was_len
        head.flags &= ~_DIGEST
        head.was_len = 0
        out.append(_LONG.pack(kind, was & 0xFF, t, was >> 8, 0) + head.pack() + data)
    return b"".join(out) + body[end:]


def rebuild(kept: bytes, store: Store) -> bytes:
    """What to_repository was given. Missing: the store does not hold a picture of it."""
    out: list[bytes] = []
    i, n = 0, len(kept)
    while i < n:
        head = kept[i:i + flight.HDR]
        h = P.RecordBlockHeader.unpack(head)
        body = kept[i + flight.HDR:i + h.used]
        new = _join_body(body, h.boot, store)
        i += h.used
        if h.seq == flight.NOT_A_BLOCK:
            out.append(new)
        else:
            out.append((head if new == body else _header(head, h.used - len(body) + len(new), body, new)) + new)
    return b"".join(out)


def rebuild_file(path: str | Path, store: Store | None = None) -> bytes:
    """A .krec of the repository's as the recording it is of: its blocks with every picture."""
    return rebuild(flight.read_file(path)[1], store or Store())
