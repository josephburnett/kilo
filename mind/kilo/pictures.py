"""The repository's filter on the picture streams, and the store that holds what it takes out.

A recording as Kilo made it has pictures in it (REDUCED, HALF, RAW). The repository is public and keeps none: the
sink "repository" of those streams has the filter DIGEST (protocol/streams.toml [streams]), and this is that filter.
Everything written from a fetch goes through ``to_repository``: each picture record's bytes are replaced by their
size and SHA-256 (``P.PictureDigest``), everything else stays as it is, and the bytes go into the store, a folder
outside the repository (STORE_DIR). ``rebuild`` puts them back: the recording byte for byte as it was.

    kept = to_repository(blocks, Store())      # blocks: flight-recorder blocks back to back, as fetched
    rebuild(kept, Store()) == blocks

What the bytes are and how they are taken out and put back is the kernel's code (kernel/mind/record/pictures.h);
this module keeps the store.

The store: one file per boot, ``bN.pictures``, entries back to back (SHA-256, size u32, the bytes), only ever
added to. The digest is the address: the same bytes are kept once however often a boot is fetched, and two boots of
one number (another card) do not disturb each other.
"""

from __future__ import annotations

import hashlib
import struct
from pathlib import Path

from kilo import camera
from kilo.core import recording
from kilo.logs import flight

STORE_DIR = Path.home() / "kilo-logs" / "pictures"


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


def to_repository(data: bytes, store: Store | None) -> bytes:
    """Flight-recorder blocks as the repository keeps them; their pictures' bytes are in the store when this
    returns, and the recording has been put together again from both and compared (ValueError: it is not the same).
    store None: only what the repository would keep. What was filtered already stays as it is."""
    parts: dict[int, dict[bytes, bytes]] = {}

    def keep(boot: int, picture: bytes) -> bytes:
        sha = hashlib.sha256(picture).digest()
        parts.setdefault(boot, {})[sha] = picture
        return sha

    kept = recording.without_pictures(data, keep)
    if store is not None and kept != data:
        for boot, got in parts.items():
            store.add(boot, got)
        if rebuild(kept, store) != data:
            raise ValueError("the recording cannot be put together again from the repository's copy and the picture "
                             "store: nothing is written")
    return kept


def rebuild(kept: bytes, store: Store) -> bytes:
    """What to_repository was given. Missing: the store does not hold a picture of it."""
    lost: list[Missing] = []

    def get(boot: int, sha: bytes) -> bytes | None:
        try:
            return store.get(boot, sha)
        except Missing as e:
            lost.append(e)
            return None

    out = recording.with_pictures(kept, get)
    if lost or out is None:
        raise lost[0] if lost else Missing("a picture's size is not the one the recording says")
    return out


def rebuild_file(path: str | Path, store: Store | None = None) -> bytes:
    """A .krec of the repository's as the recording it is of: its blocks with every picture."""
    return rebuild(flight.read_file(path)[1], store or Store())
