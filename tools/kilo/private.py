"""What of a recording does not go into the repository, and the store that holds it.

A recording as Kilo made it has pictures in it (REDUCED, HALF, RAW) and records from which the room he lives in could be drawn
(TRACKS, WHERE, KEYFRAME, LANDMARK, MOVING, FOUND, GRID_AT, GRID_CELLS, FOOTING, ACT_CHOICE: every stream the table marks DIGEST). The repository is public and keeps none of them: its sink has the filter DIGEST for those
streams (protocol/streams.toml [streams]), and this is that filter. Everything written from a fetch goes through
``to_repository``: each picture's bytes are replaced by their size and SHA-256 (``P.PictureDigest``), the room's records of a block by
one record of which they were and the SHA-256 of them all (``P.RecKeptApart``), everything else stays as it is, and the bytes go into the
store, a folder outside the repository (STORE_DIR). ``rebuild`` puts them back: the recording byte for byte as it was.

    kept = to_repository(blocks, Store())      # blocks: flight-recorder blocks back to back, as fetched
    rebuild(kept, Store()) == blocks
    data, missing = whole(kept)                # as it was where the store has it; else as it is, and what is missing
    not_run(kept)                              # the stages that cannot be run again over it as it is

What the bytes are and how they are taken out and put back is the kernel's code (kernel/mind/record/private.h);
this module keeps the store.

The store: one file per boot, ``bN.pictures`` (it holds the room's records too), entries back to back (SHA-256, size u32, the
bytes), only ever added to. The digest is the address: the same bytes are kept once however often a boot is fetched, and two boots of
one number (another card) do not disturb each other.
"""

from __future__ import annotations

import hashlib
import struct
from pathlib import Path

from kilo import camera
from kilo.core import recording
from kilo.logs import flight
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STAGES, STREAMS

STORE_DIR = Path.home() / "kilo-logs" / "pictures"  # (under the name it has always had: what it holds stays found)


class Missing(Exception):
    """Something a recording keeps the digest of is not in the store."""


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
            raise Missing(f"something private of boot {boot} (sha256 {sha.hex()[:12]}..) is not in {self.path(boot)}")
        with open(self.path(boot), "rb") as f:
            f.seek(at[0])
            data = f.read(at[1])
        if hashlib.sha256(data).digest() != sha:
            raise Missing(f"{self.path(boot)} is damaged: the bytes of sha256 {sha.hex()[:12]}.. are others")
        return data


def to_repository(data: bytes, store: Store | None) -> bytes:
    """Flight-recorder blocks as the repository keeps them; what they had that is private is in the store when this
    returns, and the recording has been put together again from both and compared (ValueError: it is not the same).
    store None: only what the repository would keep. What was filtered already stays as it is."""
    parts: dict[int, dict[bytes, bytes]] = {}

    def keep(boot: int, taken: bytes) -> bytes:
        sha = hashlib.sha256(taken).digest()
        parts.setdefault(boot, {})[sha] = taken
        return sha

    kept = recording.without_private(data, keep)
    if store is not None and kept != data:
        for boot, got in parts.items():
            store.add(boot, got)
        if rebuild(kept, store) != data:
            raise ValueError("the recording cannot be put together again from the repository's copy and the "
                             "store: nothing is written")
    return kept


def rebuild(kept: bytes, store: Store) -> bytes:
    """What to_repository was given. Missing: the store does not hold something of it."""
    lost: list[Missing] = []

    def get(boot: int, sha: bytes) -> bytes | None:
        try:
            return store.get(boot, sha)
        except Missing as e:
            lost.append(e)
            return None

    out = recording.with_private(kept, get)
    if lost or out is None:
        raise lost[0] if lost else Missing("the size of something in the store is not the one the recording says")
    return out


def rebuild_file(path: str | Path, store: Store | None = None) -> bytes:
    """A .krec of the repository's as the recording it is of, whole."""
    return rebuild(flight.read_file(path)[1], store or Store())


def whole(data: bytes) -> tuple[bytes, str]:
    """The recording with what is private back in it, and "" ; or, where the store has not all of it, as it is and what is missing."""
    try:
        return rebuild(data, Store()), ""
    except Missing as e:
        return data, str(e)


def load(path: str | Path) -> tuple[flight.Stream, str]:
    """A .krec as flight.load has it, whole() where it can be."""
    meta, data = flight.read_file(path)
    data, missing = whole(data)
    return flight.parse_blocks(data, meta), missing


def load_room(path: str | Path) -> flight.Stream:
    """A .krec for a reader of what the map is made of: whole when it has such records and the store has them; its pictures alone are not
    worth putting back for that (a long boot's are gigabytes)."""
    s = flight.load(path)
    return load(path)[0] if s.rec.rows(P.WalkRecord.KEPT_APART) else s


def apart(rec: recording.Recording) -> dict[str, int]:
    """The records a recording has the digests of only, by kind, and how many."""
    out: dict[str, int] = {}
    for r in P.RecKeptApart.rows(rec.rows(P.WalkRecord.KEPT_APART)):
        for kind, n in zip(r.kind, r.count):
            if n:
                name = P.WalkRecord(kind).name
                out[name] = out.get(name, 0) + n
    for kind in flight.PICTURES:
        if n := sum(bool(h.flags & P.PictureFlags.DIGEST) for h in P.RecPicture.rows(rec.rows(kind))):
            out[kind.name] = n
    return out


def apart_text(gone: dict[str, int]) -> str:
    return "kept outside the repository, and not here: " + ", ".join(f"{n} {k}" for k, n in gone.items())


def not_run(rec: recording.Recording) -> dict[str, list[str]]:
    """The stages that cannot be run again over a recording as it is: of what each is made, that only its digest is here."""
    gone = apart(rec)
    if not gone:
        return {}
    out: dict[str, list[str]] = {}
    for name in STAGES:
        of = {i for s in STREAMS.values() if s.source == name for i in s.of}
        if lacks := sorted(i for i in of if i in STREAMS and STREAMS[i].record in gone):
            out[name] = lacks
    return out
