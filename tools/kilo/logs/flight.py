"""The flight recorder's data (kernel/mind/record/, protocol/wire.toml [host]
"The flight recorder"): read, split into runs, write.

From boot the mind records, in RAM, every body link frame both ways (all
TELEMETRY, EVENTs, JOINTS; POSE, postures; HEARTBEATs only counted;
recordings before protocol 3.0 hold FEET and trick commands instead,
named by kilo.logs.proto2), every log line, and during a walk or a trick what the planner or
the trick player did. It keeps this as BLOCKS of host.record_block_bytes
(16 KiB): a 36-byte header (``P.RecordBlockHeader``: magic "KFR1", the
boot's number, the block's number, its size, the mind's clock at its start,
a CRC-32) and records (``P.WalkRecordHeader``: kind, length, microseconds
since the block's start, then the payload). What the laptop fetches
(``kilo runs --fetch``, ``kilo record fetch``) is these blocks back to back,
exactly as the mind holds them.

    s = flight.load("run-20261116-101500-b7-3.krec")   # or parse_blocks(raw bytes)
    s.runs                                        # [RunSpan]: the walks and tricks in it
    s.frames, s.logs, s.plans                     # every record, by kind, mind time in us
    s.records("WALK_GOAL")                        # ... or by its name: each field in its unit, its texts
    w = flight.walk_of(s, s.runs[0])               # a walkrec.Walk: kilo log walk's analysis
    s2 = s.between(t_from_us, t_to_us)            # a time slice

The reader is the kernel's (kernel/mind/record/reader.h through
``kilo.core.recording``: every record's layout, how older versions read,
what damage does); a Stream shows what it found as Python objects, each
list made when it is first asked for. ``s.rec`` is the reader's recording:
``s.stream("PITCH")`` a named stream (protocol/streams.toml) as times and
values. What a recording made before the typed records holds as sentences
the reader has made into those records (``Typed.made``), so ``s.of(KEY)``
is every recording's keys.

Times: every record's time is the mind's clock in microseconds (the block's
t0 + the record's t_us); ``uptime_s`` subtracts the mind's start, which the
meta's ``mind_t0_ms`` gives when known (the clock in ms, modulo 2^32 as
REC_STATUS.clock_ms gives it; else 0: the Pi's clock starts near 0). A
``start_wall`` in the meta maps them to this laptop's clock.
"""

from __future__ import annotations

import bisect
import functools
import json
from dataclasses import dataclass
from pathlib import Path
from typing import Any, Callable, Iterable, Iterator

import numpy as np

from kilo.core import recording
from kilo.logs import walkrec
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STREAMS

LEVEL_TAG = "DIWE"
_BLOCK_MAGIC = P.RecordBlockHeader(magic=P.HOST_RECORD_BLOCK_MAGIC).pack()[:4]
_ALONE = {t for t, c in P.MESSAGES.items() if c.MAX_LEN != c.MIN_LEN or c.MAX_LEN == 0}  # decoded one by one: a tail


def is_blocks(data: bytes) -> bool:
    """Whether data starts with a flight-recorder block (host.walk_format 2 on)."""
    return data[:4] == _BLOCK_MAGIC


# ---- what is in it -----------------------------------------------------------------------

@dataclass
class Block:
    seq: int
    boot: int
    t0_us: int
    used: int
    records: int
    skipped: int
    crc32: int
    offset: int          # where it starts in the data
    have: int            # bytes of it in the data (less than used: cut short)
    problem: str = ""    # "" = good; else why it was skipped (or "cut": read as far as it goes)


@dataclass
class LogRec:
    t_us: int
    level: int
    text: str

    @property
    def tag(self) -> str:
        return LEVEL_TAG[self.level] if self.level < len(LEVEL_TAG) else "?"


@dataclass
class Typed:
    """A typed record: its kind (``P.WalkRecord``), its struct (``P.RECORDS``) and its texts by name."""
    t_us: int
    kind: int
    rec: Any
    texts: dict[str, str]
    made: bool = False  # from an older recording's sentences (kernel/mind/record/old_text.h)


# The records of a part of a picture, of which the repository keeps the digest (protocol/streams.toml; kilo.private).
PICTURES = tuple(P.WalkRecord[s.record] for s in STREAMS.values() if s.repository == "DIGEST" and P.WalkRecord[s.record] not in P.RECORDS)


@dataclass
class PicturePart:
    """One record of a picture (PICTURES): the part of it from ``head.offset`` on, or, in the repository's
    copy, its size and SHA-256 (kilo.private puts the bytes back)."""
    t_us: int
    kind: int
    head: Any              # P.RecPicture
    size: int              # of the part's bytes
    data: bytes | None     # None: only its digest is here
    sha256: bytes | None


@dataclass
class RunSpan:
    id: int
    kind: str            # "walk" or "trick"
    begin_us: int | None  # None: its start is not in the data
    end_us: int | None    # None: still running (or its end is not in the data)

    @property
    def label(self) -> str:
        return f"{self.kind} {self.id}"


def _slice(what: Callable[["Stream"], list], at: Callable[[Any], int]) -> Any:
    """A list of a recording's records, made once for the whole recording; a stretch of it (between()) has the
    part of the same objects between its times."""
    def get(self: "Stream") -> list:
        if self._whole is None:
            return what(self)
        rows = getattr(self._whole, what.__name__[1:])
        return rows[bisect.bisect_left(rows, self._lo, key=at):bisect.bisect_right(rows, self._hi, key=at)]
    p = functools.cached_property(get)
    p.__doc__ = what.__doc__
    return p


def _of_record(r: Any) -> int:
    return r.t_us


def _of_pair(r: Any) -> int:
    return r[0]


class Stream:
    """What a recording holds, or a stretch of it (between())."""

    def __init__(self, rec: recording.Recording, meta: dict[str, Any] | None = None, whole: "Stream | None" = None,
                 lo: int = recording.FROM, hi: int = recording.TO) -> None:
        self.rec = rec
        self.meta: dict[str, Any] = dict(meta or {})
        self._whole, self._lo, self._hi = whole, lo, hi

    def _items(self, *kinds: int) -> np.ndarray:
        i = self.rec.items
        return i[np.isin(i["kind"], kinds)]

    def _rows(self, kind: int, cls: Any) -> list[tuple[int, Any]]:
        return list(zip(self._items(kind)["t_us"].tolist(), cls.rows(self.rec.rows(kind))))

    def _frames(self) -> list[walkrec.Frame]:
        """Every link frame (not those made from an older log's sentences), its message decoded where its type is
        known."""
        messages: dict[tuple[int, int, bool], Any] = {}
        out = []
        raw = self.rec.bytes
        for t, at, n, kind, typ, seq, flags in self._items(P.WalkRecord.RX, P.WalkRecord.TX).tolist():
            old, payload = bool(flags & recording.OLD), raw[at:at + n]
            cls = (P.OLD_MESSAGES if old else P.MESSAGES).get(typ)
            alone = cls is not None and (not cls._FMT.size if old else typ in _ALONE)  # (no rows of nothing)
            key = (kind, typ, old)
            if not alone and key not in messages:
                messages[key] = iter(cls.rows(self.rec.rows(*key))) if cls is not None else None
            try:
                msg = cls.unpack(payload) if alone else next(messages[key]) if messages[key] is not None else None
            except P.PayloadError:
                msg = None
            if not flags & recording.MADE:
                out.append(walkrec.Frame(t, "rx" if kind == P.WalkRecord.RX else "tx", typ, seq, payload, msg, old))
        return out

    def _logs(self) -> list[LogRec]:
        raw = self.rec.bytes
        i = self._items(P.WalkRecord.LOG)
        return [LogRec(t, raw[at], raw[at + 1:at + n].decode("utf-8", "replace"))
                for t, at, n in zip(i["t_us"].tolist(), i["at"].tolist(), i["len"].tolist()) if n]

    def _plans(self) -> list[tuple[int, Any]]:
        return self._rows(P.WalkRecord.PLAN, P.WalkPlan)

    def _planner(self) -> list[tuple[int, Any]]:
        return self._rows(P.WalkRecord.PLANNER, P.WalkPlanner)

    def _run_marks(self) -> list[tuple[int, Any]]:
        return self._rows(P.WalkRecord.RUN, P.RunMark)

    def _typed(self) -> list[Typed]:
        out: list[tuple[int, Typed]] = []
        for kind, (cls, names) in P.RECORDS.items():
            where = np.flatnonzero(self.rec.items["kind"] == kind)
            if not len(where):
                continue
            i = self.rec.items[where]
            texts = [dict(zip(names, t)) for t in zip(*(self.rec.texts(kind, k) for k in range(len(names))))] \
                if names else [{}] * len(i)
            out += [(n, Typed(t, int(kind), rec, dict(x), bool(f & recording.MADE))) for n, t, rec, x, f in
                    zip(where.tolist(), i["t_us"].tolist(), cls.rows(self.rec.rows(kind)), texts, i["flags"].tolist())]
        return [r for _, r in sorted(out, key=_of_pair)]

    def _parts(self) -> list[PicturePart]:
        out = []
        raw, head = self.rec.bytes, P.RecPicture.SIZE
        for kind in PICTURES:
            i = self._items(kind)
            for t, at, n, h in zip(i["t_us"].tolist(), i["at"].tolist(), i["len"].tolist(),
                                   P.RecPicture.rows(self.rec.rows(kind))):
                rest = raw[at + head:at + n]
                if h.flags & P.PictureFlags.DIGEST:
                    d = P.PictureDigest.unpack(rest)
                    out.append(PicturePart(t, int(kind), h, d.bytes, None, bytes(d.sha256)))
                else:
                    out.append(PicturePart(t, int(kind), h, len(rest), rest, None))
        out.sort(key=lambda x: (x.t_us, x.head.offset))
        return out

    frames: list[walkrec.Frame] = _slice(_frames, _of_record)
    logs: list[LogRec] = _slice(_logs, _of_record)
    plans: list[tuple[int, Any]] = _slice(_plans, _of_pair)
    planner: list[tuple[int, Any]] = _slice(_planner, _of_pair)
    run_marks: list[tuple[int, Any]] = _slice(_run_marks, _of_pair)  # (t_us, P.RunMark)
    typed: list[Typed] = _slice(_typed, _of_record)
    parts: list[PicturePart] = _slice(_parts, _of_record)

    def records(self, name: str, run: int | None = None) -> list[dict[str, Any]]:
        """The typed records of a kind by its name, each field in its unit (kilo.core.recording records()); run: only
        those of that run."""
        return [r for r in self.rec.records(name) if self._lo <= r["t_us"] <= self._hi and (run is None or r["run"] == run)]

    def whole(self, name: str, field: str, run: int | None = None) -> list[list[Any]]:
        """A field of several numbers, whole and as recorded, for each of records(name, run) (kilo.core.recording whole())."""
        return [v for v, r in zip(self.rec.whole(name, field), self.rec.records(name))
                if self._lo <= r["t_us"] <= self._hi and (run is None or r["run"] == run)]

    @functools.cached_property
    def blocks(self) -> list[Block]:
        return [Block(**b) for b in self.rec.blocks]

    @property
    def bad_records(self) -> int:
        return self.rec.says["bad_records"]

    @property
    def garbage(self) -> int:
        """Bytes between blocks that were not a block."""
        return self.rec.says["garbage"]

    def stream(self, name: str) -> tuple[np.ndarray, np.ndarray]:
        """A named stream's times and values (kilo.core.recording)."""
        t, v = self.rec.stream(name)
        keep = (t >= self._lo) & (t <= self._hi)
        return t[keep], v[keep]

    @property
    def bad_blocks(self) -> list[Block]:
        return [b for b in self.blocks if b.problem and b.problem != "cut"]

    @property
    def skipped(self) -> int:
        return sum(b.skipped for b in self.blocks if not b.problem or b.problem == "cut")

    @property
    def t_first_us(self) -> int | None:
        ts = [b.t0_us for b in self.blocks if not b.problem or b.problem == "cut"]
        return min(ts) if ts else None

    @property
    def t_last_us(self) -> int | None:
        """The last record's time."""
        n = len(self.rec.items)
        return min(self.rec.says["last_us"], self._hi) if n else None

    @property
    def mind_t0_ms(self) -> int:
        """The mind's clock at its start, ms mod 2^32 (for uptimes): the recording's (START), else the meta's, else 0
        (the Circle kernel's clock starts near 0)."""
        start = self.rec.says["start_us"]
        return start // 1000 if start >= 0 else int(self.meta.get("mind_t0_ms", 0))

    @property
    def log_clock(self) -> bool:
        """Its uptimes are the mind's log's."""
        return self.rec.says["start_us"] >= 0 or "mind_t0_ms" in self.meta

    @property
    def partial_to_s(self) -> float | None:
        """A boot fetched while Kilo was in it (kilo.recordings): his uptime at its end; None for a whole one."""
        if not self.meta.get("live"):
            return None
        return self.meta.get("to_s") or (None if self.t_last_us is None else round(self.uptime_s(self.t_last_us), 1))

    def uptime_s(self, t_us: int) -> float:
        """Seconds since the mind started (the ms count wraps as REC_STATUS's)."""
        ms = ((t_us // 1000) - self.mind_t0_ms) & 0xFFFFFFFF
        return ms / 1000 + (t_us % 1000) / 1e6

    def log_ms(self, t_us: int) -> int:
        """The time a line of the mind's log then has: whole ms since the mind started."""
        start = self.rec.says["start_us"]
        return (t_us - start) // 1000 if start >= 0 else int(self.uptime_s(t_us) * 1000)

    @functools.cached_property
    def runs(self) -> list[RunSpan]:
        return [RunSpan(r["id"], "trick" if r["kind"] == P.RunKind.TRICK else "walk", _known(r["begin_us"]), _known(r["end_us"]))
                for r in self.rec.runs(self._lo, self._hi)]

    def run(self, run_id: int) -> RunSpan | None:
        return next((r for r in self.runs if r.id == run_id), None)

    def between(self, t_from: int | None, t_to: int | None) -> "Stream":
        """The records with t_from <= t <= t_to (None: no bound)."""
        lo = self._lo if t_from is None else max(self._lo, t_from)
        hi = self._hi if t_to is None else min(self._hi, t_to)
        return Stream(self.rec, self.meta, self._whole or self, lo, hi)

    def of(self, kind: int) -> list[Typed]:
        """The typed records of one kind (``P.WalkRecord.KEY``, ...), in time order."""
        return [r for r in self.typed if r.kind == kind]

    def telemetry(self) -> list[tuple[int, Any]]:
        return [(f.t_us, f.msg) for f in self.frames
                if f.direction == "rx" and isinstance(f.msg, P.Telemetry)]


def _known(t_us: int) -> int | None:
    return None if t_us == recording.NO_TIME else t_us


def parse_blocks(data: bytes, meta: dict[str, Any] | None = None) -> Stream:
    """Blocks back to back -> a Stream (reader.h says what becomes of damaged ones). ValueError: no block in it."""
    return Stream(recording.Recording(data), meta)


def live(start: bytes, t_us: int, kind: int, data: bytes) -> Stream:
    """One record as Kilo's mind shows it live (LOG_RECORD), as a recording of its own: after the START (its data; b"": none
    yet) that says how it is written."""
    parts = [(P.WalkRecord.START, start)] * (bool(start) and kind != P.WalkRecord.START) + [(kind, data)]
    body = b"".join((P.WalkRecordLongHeader(kind=int(k), len_lo=len(d)) if k >= P.HOST_RECORD_LONG_KIND else
                     P.WalkRecordHeader(kind=int(k), len=len(d))).pack() + d for k, d in parts)
    return parse_blocks(P.RecordBlockHeader(magic=P.HOST_RECORD_BLOCK_MAGIC, used=P.RecordBlockHeader.SIZE + len(body), t0_us_lo=t_us & 0xFFFFFFFF,
                                            t0_us_hi=t_us >> 32, records=len(parts)).pack() + body)


def of_log(text: str) -> Stream:
    """A saved log's text (a card's bN.log) as a Stream: its lines, and what they say as records."""
    return Stream(recording.Recording(log=text))


# ---- runs --------------------------------------------------------------------------------

def span_of(s: Stream, run: RunSpan) -> tuple[int, int]:
    """The run's records: from host.walk_preroll_ms before its start to host.walk_postroll_ms after its end (the data's
    own ends where those are missing)."""
    lo, hi = s.rec.span_of(*(recording.NO_TIME if t is None else t for t in (run.begin_us, run.end_us)))
    return lo, hi if run.end_us is not None else min(hi, s._hi)


def walk_of(s: Stream, run: RunSpan | None = None) -> walkrec.Walk:
    """A walk run as a walkrec.Walk (the kilo log walk analysis), its times
    counting from the start of its span. run: the first walk if None."""
    if run is None:
        run = next((r for r in s.runs if r.kind == "walk"), None)
        if run is None:
            raise ValueError("no walk in this recording")
    lo, hi = span_of(s, run)
    part = s.between(lo, hi)
    w = walkrec.Walk(meta=dict(s.meta), stream=part, run=run.id, lo_us=lo)
    w.meta.setdefault("run", run.id)
    w.frames = [walkrec.Frame(f.t_us - lo, f.direction, f.type, f.seq, f.payload, f.msg, f.old) for f in part.frames]
    w.plans = [(t - lo, p) for t, p in part.plans]
    w.planner = [(t - lo, p) for t, p in part.planner]
    w.bad = s.bad_records + len(s.bad_blocks)
    return w


# ---- the file ----------------------------------------------------------------------------

def write_file(path: str | Path, meta: dict[str, Any], blocks: bytes) -> Path:
    """Blocks as a .krec: what the library makes of them behind the meta (kernel/mind/record/reader.h as_file)."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(recording.as_file(json.dumps(meta, separators=(",", ":"), sort_keys=True), blocks))
    return path


def is_krec(path: str | Path) -> bool:
    return recording.file_kind(path) == "krec"


def read_file(path: str | Path) -> tuple[dict[str, Any], bytes]:
    """A recording's meta and its blocks (a .krec, or raw blocks copied off the card)."""
    s = load(path)
    s.meta.pop("path")
    return s.meta, s.rec.blocks_data


def load(path: str | Path) -> Stream:
    """A .krec, a .kwalk, or raw blocks (a card file). ValueError: none of them."""
    try:
        rec = recording.Recording(Path(path).read_bytes())
        meta = json.loads(rec.meta_json or "{}")
    except ValueError as e:
        raise ValueError(f"{path}: not a flight recording ({e})") from None
    return Stream(rec, dict({"path": str(path)}, **meta))


def recordings(paths: Iterable[str | Path]) -> list[Path]:
    """The .krec files named, and those under the folders named (recursively), sorted."""
    out: set[Path] = set()
    for p in map(Path, paths):
        out.update(q for q in p.rglob("*.krec") if q.is_file()) if p.is_dir() else out.add(p)
    return sorted(out)


def joined(paths: Iterable[str | Path], bad: list[str] | None = None) -> Iterator[tuple[int, bytes, dict[str, Any]]]:
    """Each boot in the recordings named (files, folders), joined: every block of every file once ((boot, seq): the fullest
    copy), so that what several files hold (a whole boot, its runs, copies) is read once. In the boots' order, one at a
    time. meta: its number, when the mind started if a file says (mind_t0_ms), and live when its last block is of a fetch while
    Kilo was in it. bad: the files that could not be
    read, with why."""
    best: dict[int, dict[int, tuple[int, bytes, bool]]] = {}
    began: dict[int, dict[str, int]] = {}
    for p in recordings(paths):
        try:
            meta, data = read_file(p)
        except (ValueError, OSError) as e:
            if bad is not None:
                bad.append(f"{p}: {e}")
            continue
        for b in parse_blocks(data).blocks:
            if b.problem and b.problem != "cut":
                continue
            raw, of = data[b.offset:b.offset + b.have], best.setdefault(b.boot, {})
            if "mind_t0_ms" in meta:
                began.setdefault(b.boot, {"mind_t0_ms": meta["mind_t0_ms"]})
            if b.seq not in of or len(raw) > of[b.seq][0]:
                of[b.seq] = (len(raw), raw, bool(meta.get("live")))
    for boot in sorted(best):
        parts = [x for _, x in sorted(best.pop(boot).items())]
        yield boot, b"".join(raw for _, raw, _ in parts), {"boot": boot, **began.get(boot, {}), **({"live": True} if parts[-1][2] else {})}


def boots(paths: Iterable[str | Path], bad: list[str] | None = None) -> Iterator[tuple[int, Stream]]:
    """... each as it is read (joined)."""
    return ((boot, parse_blocks(raw, meta)) for boot, raw, meta in joined(paths, bad))


def load_boot(path: str | Path, log: str | Path | None = None) -> Stream:
    """load(), its uptimes those of the mind's own log. A recording says when the mind started on its clock (START);
    of an older one the log saved with it does (log; else kilo-card-bN.log beside rec-card-bN.krec)."""
    p = Path(path)
    saved = Path(log) if log is not None else p.with_name(p.name.replace("rec-card-", "kilo-card-")).with_suffix(".log")
    s = load(path)
    return s if s.log_clock or not saved.is_file() else on_log_clock(s, of_log(saved.read_text(encoding="utf-8", errors="replace")))


def on_log_clock(s: Stream, saved: Stream) -> Stream:
    """s, its uptimes those of the log saved with it (of_log), where it does not say itself when the mind started."""
    if not s.log_clock and (t0 := s.rec.start_by_log(saved.rec)) is not None:
        s.meta["mind_t0_ms"] = t0 // 1000
    return s
