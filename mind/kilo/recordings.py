"""The recordings folder (the repository's data/ unless --out says otherwise): what each
boot's files are called and what is in them. One function writes them,
whichever way the boot came: ``kilo card PATH --fetch`` (the SD card in a
reader) or ``kilo fetch --host`` (over the network). So every analysis reads
them alike, and the same boot fetched twice, or once each way, gives the same
bytes.

For boot N (its number on the card, in every block's header):

    rec-card-bN.krec                the boot's blocks back to back, as the card
                                    holds them (kilorec/bNNNNN-s*.krc in order)
    kilo-card-bN.log                its saved log (kilorec/bNNNNN.log) as it is
    run-bN-<s>s-<kind>-<id>.krec    each run in it: the blocks its span touches
                                    (kilo.logs.flight.span_of); <s> its start on
                                    the mind's clock in whole seconds
    card-bN-body-result.txt         the card's body-result.txt (what the last boot flash check did) and
    card-bN-body.json               body.json (the body image it keeps the body on), as they were at the
                                    fetch; N the newest boot: the one the card's kilorec/ ends with, or
                                    over the network the boot Kilo is in

index.json (kilo.logs.index) is refreshed at the end of every fetch: which build each boot is from.

The meta in each file holds only what the data says (the boot, the format,
for a run its kind and id): no fetch time, address or card path, so the bytes
do not depend on how or when the boot came. A boot fetched while Kilo was
still in it (over the network, the boot he is running) is partial: it carries
"live": true and "to_s", his uptime at the last thing in it. The next
fetch replaces it with all there is by then, and once it has ended, whole.

What is private in a boot (the pictures, and the records its owner's rooms could be drawn from) does not go into the folder, which may be the public
repository's: each one's size and SHA-256 are there in its place, and its bytes go to the picture store
(kilo.private), from which the recording as Kilo made it can be put together again.

Each file is written under a temporary name and renamed into place,
rec-card-bN.krec last: a boot whose rec-card file is there and not live is
whole in the folder, and a fetch leaves it as it is. A fetch cut short (the
link dropped, the card pulled) leaves no rec-card file for the boot it was
writing, so the next fetch writes that boot again.

Boot numbers count up on the card (kilorec/: one more than the highest there).
A fresh card, or one whose kilorec/ was emptied by hand, starts again at 1:
its boots would carry numbers the folder already has. A fetch checks that the
boot it would skip is the one in the folder (``same_boot``) and refuses to
mix them.
"""

from __future__ import annotations

import ctypes as C
import json
import os
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Callable

from kilo import private
from kilo.core import recording
from kilo.logs import flight
from kilo.protocol import kilo_protocol as P


def boot_file(out: Path, boot: int) -> Path:
    return out / f"rec-card-b{boot}.krec"


def log_file(out: Path, boot: int) -> Path:
    return out / f"kilo-card-b{boot}.log"


# The card's own files both routes keep as they are: the name on the card, and the REC_FETCH that reads it
CARD_FILES = {"body-result.txt": P.RecFetchWhat.RESULT, "body.json": P.RecFetchWhat.MANIFEST}


# His map (kernel/mind/map/store.h): on the card in MAP_ON_CARD, read over the network by REC_FETCH MAP. It is of the
# rooms he lives in, so it is no data of the repository: a fetch backs it up in MAP_DIR, beside the pictures' store.
MAP_ON_CARD = "kilomap/map.kmap"
MAP_DIR = Path.home() / "kilo-logs" / "maps"


def map_says(data: bytes) -> dict[str, Any]:
    """What a file of the map says of itself, by the mind's own check (map/store.h stored()): event (LOADED: one he would
    load, or why not), version, keys, landmarks, bytes, crc."""
    from kilo import core

    says = core.struct("kc_map_file_says")()
    core.lib().kc_map_file(data, len(data), C.byref(says))
    return {**core.as_dict(says), "event": P.MapFileEvent(says.event).name}


def keep_map(data: bytes | None, boot: int, store: Path | None = None) -> list[str]:
    """The card's map as it was at a fetch during or after `boot` (None: the card has none), backed up in `store`:
    map-after-bN-CRC.kmap, the one the next boot begins with. Never into the repository: a store inside it is refused.
    What was done, one line each."""
    from kilo import camera

    store = camera.check_outside_repo(MAP_DIR if store is None else store)
    if data is None:
        return []
    says = map_says(data)
    if says["event"] != "LOADED":
        return [f"the card's map is none he would load ({says['event'].lower().replace('_', ' ')}): not backed up"]
    store.mkdir(parents=True, exist_ok=True)
    p = store / f"map-after-b{boot}-{says['crc']:08x}.kmap"
    if p.exists():
        return [f"the card's map is backed up already: {p}"]
    p.write_bytes(data)
    return [f"the card's map ({says['keys']} keyframes, {says['landmarks']} landmarks) -> {p}"]


def card_file(out: Path, boot: int, name: str) -> Path:
    return out / f"card-b{boot}-{name}"


def write_card_files(out: Path, boot: int, got: dict[str, bytes | None]) -> list[str]:
    """The card's own files (CARD_FILES; None: not on the card) as they were at the fetch during or after boot:
    what was done, one line each."""
    out.mkdir(parents=True, exist_ok=True)
    lines = []
    for name, data in got.items():
        if data is None:
            continue
        p = _replace(card_file(out, boot, name), lambda q: q.write_bytes(data))
        lines.append(f"the card's {name} -> {p}")
    return lines


def boot_meta(boot: int, live: bool = False) -> dict:
    """A boot's meta: what the data says, nothing about the fetch."""
    m = {"boot": boot, "what": "blocks"}
    if live:
        m["live"] = True
    return m


def run_meta(boot: int, kind: str, run: int, live: bool = False) -> dict:
    return dict(boot_meta(boot, live), kind=kind, run=run)


def run_stem(out: Path, boot: int, start_s: int, kind: str, run: int) -> Path:
    return out / f"run-b{boot}-{start_s}s-{kind}-{run}"


def read_meta(path: Path) -> dict | None:
    """A .krec's meta, reading only the file's start (its length is two bytes); None if it is not one."""
    try:
        with open(path, "rb") as f:
            return json.loads(recording.Recording(f.read(1 << 17)).meta_json)
    except (OSError, ValueError):
        return None


def have_boot(out: Path, boot: int) -> bool:
    """Whether the folder holds boot's recording whole (its rec-card file, not live)."""
    m = read_meta(boot_file(out, boot))
    return m is not None and not m.get("live")


def first_block(data: bytes) -> bytes:
    """The first block's bytes (its header and records): what tells one boot from another of the same number."""
    try:
        b = recording.Recording(data[:2 * P.HOST_RECORD_BLOCK_BYTES]).blocks[0]
    except (ValueError, IndexError):
        return b""
    return data[b["offset"]:b["offset"] + b["have"]]


def same_boot(out: Path, boot: int, first: bytes) -> bool:
    """Whether the folder's rec-card-bN.krec starts with the block first (the same boot N; the card route,
    which has the boot's first block at hand)."""
    try:
        _, have = flight.read_file(boot_file(out, boot))
    except (OSError, ValueError):
        return False
    return bool(first) and have.startswith(private.to_repository(first, None))


_RUN_NAME = re.compile(r"^run-b(\d+)-(\d+)s-[a-z]+-(\d+)\.krec$")


def folder_runs(out: Path) -> dict[int, dict[int, int]]:
    """The runs the folder holds, from their file names: {boot: {run id: start s}}."""
    runs: dict[int, dict[int, int]] = {}
    try:
        names = [p.name for p in out.iterdir()]
    except OSError:
        return runs
    for n in names:
        m = _RUN_NAME.match(n)
        if m:
            runs.setdefault(int(m.group(1)), {})[int(m.group(3))] = int(m.group(2))
    return runs


def same_runs(have: dict[int, int], listed: dict[int, int]) -> bool:
    """Whether a boot's runs as the mind lists them ({id: WALK_INFO.start_ms, the mind's clock in ms modulo
    2^32}) are the folder's runs of that number ({id: start s}, folder_runs; the network route, which has only
    the list at hand): false when the list has runs and none of them is in the folder at the same start
    (1.5 s either way)."""
    if not listed:
        return True

    def near(s: int, ms: int) -> bool:
        d = (s * 1000 - ms) % (1 << 32)
        return min(d, (1 << 32) - d) <= 1500

    return any(i in have and near(have[i], ms) for i, ms in listed.items())


def _replace(path: Path, write: Callable[[Path], object]) -> Path:
    """write(temporary path), then the rename onto path: path is either the old file or the whole new one."""
    tmp = path.with_name(f".{path.name}.part")
    tmp.unlink(missing_ok=True)
    try:
        write(tmp)
        os.replace(tmp, path)
    finally:
        tmp.unlink(missing_ok=True)
    return path


@dataclass
class Written:
    paths: list[Path] = field(default_factory=list)
    runs: list[int] = field(default_factory=list)   # the run ids found in the blocks
    lines: list[str] = field(default_factory=list)  # what was done, one line each


def write_blocks(path: Path, meta: dict, data: bytes) -> bytes:
    """Fetched blocks as the .krec path, without what is private (kilo.private); the blocks as written."""
    kept = private.to_repository(data, private.Store())
    flight.write_file(path, meta, kept)
    return kept


def write_run(out: Path, boot: int, run: flight.RunSpan, data: bytes, live: bool = False) -> tuple[Path, str]:
    """One run's file from the blocks around it, and a note."""
    meta = run_meta(boot, run.kind, run.id, live)
    data = private.to_repository(data, private.Store())
    s = flight.parse_blocks(data, meta)
    start_s = int((run.begin_us if run.begin_us is not None else (s.t_first_us or 0)) / 1e6)
    stem = run_stem(out, boot, start_s, run.kind, run.id)
    path = _replace(stem.with_suffix(".krec"), lambda p: flight.write_file(p, meta, data))
    note = ""
    if run.end_us is None:
        note += " (its end is not in the recording: cut off)" if not live else " (still running)"
    return path, note


def write_boot(out: Path, boot: int, data: bytes | None, log: bytes | None, live: bool = False) -> Written:
    """Boot's files from its blocks (data, None: none) and its saved log (None: none): the log, each run,
    then rec-card-bN.krec last."""
    out.mkdir(parents=True, exist_ok=True)
    w = Written()
    if log is not None:
        w.paths.append(_replace(log_file(out, boot), lambda p: p.write_bytes(log)))
        w.lines.append(f"boot {boot}: saved log -> {w.paths[-1]}")
    if not data:
        return w
    meta = boot_meta(boot, live)
    fetched = len(data)
    data = private.to_repository(data, private.Store())
    s = flight.parse_blocks(data, meta)
    tag = ""
    if live and s.t_last_us is not None:
        meta["to_s"] = s.partial_to_s
        tag = (f" (PARTIAL: up to {meta['to_s']} s, Kilo is still in this boot; the next fetch "
               "replaces it)")
    good = [k for k in s.blocks if not k.problem or k.problem == "cut"]
    run_lines = []
    for run in s.runs:
        lo, hi = flight.span_of(s, run)
        # the blocks its span touches: a block runs from its t0 to the next one's
        part = b"".join(data[k.offset:k.offset + k.have] for i, k in enumerate(good)
                        if k.t0_us <= hi and (i + 1 == len(good) or good[i + 1].t0_us >= lo))
        if live and run.end_us is None:
            run_lines.append(f"  {run.kind} {run.id}: still running, not written")
            continue
        path, note = write_run(out, boot, run, part, live)
        w.paths.append(path)
        w.runs.append(run.id)
        run_lines.append(f"  {run.kind} {run.id}: -> {path}{note}")
    rec = _replace(boot_file(out, boot), lambda p: flight.write_file(p, meta, data))
    w.paths.append(rec)
    w.lines.append(f"boot {boot}: {fetched} bytes, {len(s.blocks)} blocks, {len(s.runs)} runs -> {rec}{tag}"
                   + (f" ({len(s.bad_blocks)} damaged blocks skipped)" if s.bad_blocks else ""))
    room = s.of(P.WalkRecord.KEPT_APART)
    if s.parts or room:
        w.lines.append(f"  its pictures ({sum(p.size for p in s.parts)} bytes) and what the room could be drawn from "
                       f"({sum(r.rec.bytes for r in room)} bytes) -> {private.STORE_DIR}; the recordings folder has their digests")
    w.lines += run_lines
    return w


def ranges(boots: list[int]) -> str:
    """[1, 2, 3, 5] -> "boots 1-3, 5"."""
    out: list[str] = []
    for b in sorted(set(boots)):
        if out and out[-1].split("-")[-1] == str(b - 1):
            out[-1] = out[-1].split("-")[0] + f"-{b}"
        else:
            out.append(str(b))
    return ("boot " if len(boots) == 1 else "boots ") + ", ".join(out)
