"""Kilo's recordings through the library (kernel/host/core/recording.h): the one decoder of them, in C++ beside
the code that writes them. Nothing here or above it knows a record's layout.

    r = Recording(data)               # the bytes of a .krec, a .kwalk or a card's file; ValueError: none of them
    r.items                           # numpy, a row per record in time order: t_us, kind, msg, at, len, flags
    r.rows(P.WalkRecord.KEY)          # that kind's structs back to back, for P.RecKey.rows()
    r.stream("PITCH")                 # (times us, values) of a row of protocol/streams.toml, in its unit
    r.stream("WATCH.ahead_roll")      # ... or of one field of a row
    r.runs(), r.plays()               # each run, each play, put together from their records
    card(r)                           # the run card (kilo.logs.card lays it out)

Times are the mind's clock in microseconds; NO_TIME is "not in the data".
"""

from __future__ import annotations

import ctypes as C
import dataclasses
import functools
import struct
from typing import Any

import numpy as np

from kilo import core
from kilo.protocol import kilo_protocol as P

NO_TIME = -(1 << 63)
FROM, TO = -(1 << 63), (1 << 63) - 1
OLD, MADE = 1, 2  # reader.h Item: a frame of a past protocol; a record made from an old recording's sentences
PROBLEMS = {0: "", 1: "cut", 2: "CRC mismatch", 3: "bad size"}  # reader.h Problem

_PUT = C.CFUNCTYPE(None, C.c_uint32, C.POINTER(C.c_uint8), C.c_uint32, C.POINTER(C.c_uint8))
_GET = C.CFUNCTYPE(C.c_int32, C.c_uint32, C.POINTER(C.c_uint8), C.POINTER(C.c_uint8), C.c_uint32)


@functools.cache
def _dtype(name: str) -> np.dtype:
    """The library's struct as numpy lays it."""
    s = core.struct(name)

    def at(t: Any) -> Any:
        if issubclass(t, C.Array):
            return f"S{t._length_}" if t._type_ is C.c_char else (t._type_, t._length_)
        return t
    return np.dtype({"names": [n for n, _ in s._fields_], "formats": [at(t) for _, t in s._fields_],
                     "offsets": [getattr(s, n).offset for n, _ in s._fields_], "itemsize": C.sizeof(s)})


def _view(at: int, n: int, name: str) -> np.ndarray:
    """n structs at an address, copied out."""
    d = _dtype(name)
    return np.frombuffer(C.string_at(at, n * d.itemsize), d) if n else np.empty(0, d)


def _dicts(rows: np.ndarray) -> list[dict[str, Any]]:
    def plain(v: Any) -> Any:
        return v.decode("utf-8", "replace") if isinstance(v, bytes) else v.tolist() if isinstance(v, np.ndarray) else v
    return [{k: plain(v) for k, v in zip(rows.dtype.names, row)} for row in rows.tolist()]


class Recording:
    def __init__(self, data: bytes = b"", *, log: str | None = None) -> None:
        """A recording's bytes; log: a saved log's text instead, its lines as LOG records."""
        so = core.lib()
        self._h = None
        if log is not None:
            text = log.encode("utf-8", "replace")
            self._h = so.kr_open_log(text, len(text))
        else:
            why = C.create_string_buffer(120)
            self._h = so.kr_open(bytes(data), len(data), why, len(why))
            if not self._h:
                raise ValueError(why.value.decode())
        says = core.struct("kr_says_t")()
        so.kr_say(self._h, C.byref(says))
        self.says: dict[str, int] = {n: getattr(says, n) for n, _ in says._fields_}
        self._records: dict[str, list[dict[str, Any]]] = {}
        self.meta_json = C.string_at(so.kr_meta(self._h), self.says["meta_bytes"]).decode("utf-8", "replace")

    def __del__(self) -> None:
        if getattr(self, "_h", None):
            core.lib().kr_close(self._h)

    def start_by_log(self, log: "Recording") -> int | None:
        """The mind's start on its clock (us) by its saved log; None: the two have no line in common."""
        t = core.lib().kr_start_by_log(self._h, log._h)
        return None if t < 0 else t

    @property
    def must_sense(self) -> bool:
        """Whether STILL and RANGE, and with a camera EXPOSURE, must be in it: its format has them, and it begins with
        the boot, as each of them does (a stretch cut from later on may lie between two changes)."""
        return bool(self.says["senses"]) and bool(self.blocks) and self.blocks[0]["seq"] == 0

    @functools.cached_property
    def bytes(self) -> bytes:
        """Everything items point into: the file as it was opened, then the records made from its sentences."""
        return C.string_at(core.lib().kr_bytes(self._h), self.says["bytes"])

    @property
    def blocks_data(self) -> bytes:
        at = self.says["blocks_at"]
        return self.bytes[at:at + self.says["blocks_bytes"]]

    @functools.cached_property
    def items(self) -> np.ndarray:
        return _view(core.lib().kr_items(self._h), self.says["n_items"], "Item")

    @functools.cached_property
    def blocks(self) -> list[dict[str, Any]]:
        out = _dicts(_view(core.lib().kr_blocks(self._h), self.says["n_blocks"], "Block"))
        for b in out:
            b["problem"] = PROBLEMS[b["problem"]]
        return out

    def rows(self, kind: int, msg: int = 0, old: bool = False) -> bytes:
        n = core.lib().kr_rows(self._h, kind, msg, old, None, 0)
        out = C.create_string_buffer(max(1, n * max(0, core.lib().kr_size(kind, msg, old))))
        core.lib().kr_rows(self._h, kind, msg, old, out, len(out))
        return out.raw[:n * core.lib().kr_size(kind, msg, old)] if n else b""

    def _spans(self, spans: np.ndarray) -> list[str]:
        return [self.bytes[at:at + n].decode("utf-8", "replace") if n else "" for at, n in spans.tolist()]

    def texts(self, kind: int, k: int) -> list[str]:
        """The k-th string of every record of a kind."""
        n = core.lib().kr_texts(self._h, kind, k, None, 0)
        out = np.empty(n, _dtype("kr_span"))
        core.lib().kr_texts(self._h, kind, k, out.ctypes.data, n)
        return self._spans(out)

    def stream(self, name: str) -> tuple[np.ndarray, np.ndarray]:
        n = core.lib().kr_stream(self._h, name.encode(), None, None, 0)
        if n < 0:
            raise KeyError(f"no such stream: {name} (protocol/streams.toml)")
        t, v = np.empty(n, np.int64), np.empty(n, np.float64)
        core.lib().kr_stream(self._h, name.encode(), t.ctypes.data, v.ctypes.data, n)
        return t, v

    def records(self, name: str) -> list[dict[str, Any]]:
        """Every record of a kind by its name ("WALK_GOAL"), in time order: t_us, each field in its unit (a count, an
        enum or a flag as it is), its texts."""
        if name not in self._records:
            self._records[name] = self._read(name)
        return self._records[name]

    def whole(self, name: str, field: str) -> list[list[Any]]:
        """A field that is several numbers (wire.toml `count`), whole and as recorded, for each record of a kind in records()'
        order: records() gives such a field's first number."""
        kind = P.WalkRecord[name]
        return [list(getattr(r, field)) for r in P.RECORDS[kind][0].rows(self.rows(kind))]

    def _read(self, name: str) -> list[dict[str, Any]]:
        kind = P.WalkRecord[name]
        cls, texts = P.RECORDS[kind]
        fields = [f.name for f in dataclasses.fields(cls)]
        raw = cls.rows(self.rows(kind))
        if not raw:
            return []
        cols = [self.items["t_us"][self.items["kind"] == kind].tolist()]
        for f in fields:
            as_is = [getattr(r, f) for r in raw]
            unit = self.stream(f"{name}.{f}")[1].tolist()
            cols.append([a if a == u else round(u, 6) for a, u in zip(as_is, unit)])
        cols += [self.texts(kind, k) for k in range(len(texts))]
        return [dict(zip(("t_us", *fields, *texts), row)) for row in zip(*cols)]

    def _asked(self, call: Any, name: str, lo: int, hi: int) -> list[dict[str, Any]]:
        n = call(self._h, lo, hi, None, 0)
        out = np.zeros(n, _dtype(name))
        call(self._h, lo, hi, out.ctypes.data, n)
        return _dicts(out)

    def runs(self, lo: int = FROM, hi: int = TO) -> list[dict[str, Any]]:
        return self._asked(core.lib().kr_runs, "kr_run", lo, hi)

    def sleeps(self, lo: int = FROM, hi: int = TO) -> list[dict[str, Any]]:
        return self._asked(core.lib().kr_sleeps, "kr_run", lo, hi)

    def span_of(self, begin_us: int, end_us: int) -> tuple[int, int]:
        """The records of a run of those times (NO_TIME: not in the data), with what came just before and after it."""
        run, o = core.struct("kr_run")(begin_us=begin_us, end_us=end_us), core.struct("kr_run")()
        core.lib().kr_span_of(self._h, C.byref(run), C.byref(o))
        return o.begin_us, o.end_us

    def turned(self, walk: int) -> tuple[float, bool]:
        """How far the walk of that run id turned him (deg, + = the nose to the left), and whether the gyro's own
        offset is taken off it."""
        known = C.c_int()
        return core.lib().kr_turned(self._h, walk, C.byref(known)), bool(known.value)

    def body_moves(self) -> list[dict[str, Any]]:
        """The board's own moves: each posture asked outside every play and walk that moved him."""
        return self._asked(lambda h, lo, hi, o, n: core.lib().kr_body_moves(h, o, n), "kr_body_move", FROM, TO)

    def maintenance(self, lo: int = FROM, hi: int = TO) -> list[dict[str, Any]]:
        return self._asked(core.lib().kr_maintenance, "kr_run", lo, hi)

    def plays(self, lo: int = FROM, hi: int = TO) -> list[dict[str, Any]]:
        return self._asked(core.lib().kr_plays, "kr_play", lo, hi)

    def watched(self, lo: int = FROM, hi: int = TO) -> list[dict[str, Any]]:
        return self._asked(core.lib().kr_watch, "kr_watched", lo, hi)

    def moves(self, numbers: dict[str, float] | None = None, limits: dict[str, Any] | None = None) -> list[dict[str, Any]]:
        """Every play that was sent keys, made again by today's planner and put to the one check (moves.cpp kr_move).
        ``numbers``: of the model, others than the spec's, by name. ``limits``: the [limits] of the build that played them, in
        place of today's. ValueError: a number that cannot be set."""
        so, had, loads, plays = core.lib(), None, None, None
        if limits is not None:
            of = [(r, gave) for gave, t in ((0, "load_held"), (1, "load_gave")) for r in limits[t]]
            loads = (core.struct("kr_load_row") * (len(of) + 1))()
            for x, (r, gave) in zip(loads, of):
                x.move, x.group, x.gave, x.plays, x.first_boot, x.last_boot = r["move"].encode(), P.ServoGroup[r["group"]], gave, r["plays"], r["first_boot"], r["last_boot"]
                x.past_s[:] = r["past_s"]
            mine = [r for r in limits["plays"] if r["body"] == limits["body"]]
            plays = (core.struct("kr_balance_row") * (len(mine) + 1))()
            for x, r in zip(plays, mine):
                x.move, x.design, x.held, x.off, x.fell = r["move"].encode(), r["design"], r["held"], r["off"], r["fell"]
                setattr(x, "from", P.Posture[r["from"]] if "from" in r else 255)
            had = C.byref(core.struct("kr_evidence")(len(of), len(mine)))
        rows = np.zeros(256, _dtype("kr_move"))
        n = core.with_numbers(numbers, lambda *set_: so.kr_moves(self._h, had, loads, plays, rows.ctypes.data, len(rows), *set_))
        if n > len(rows):
            rows = np.zeros(n, _dtype("kr_move"))
            core.with_numbers(numbers, lambda *set_: so.kr_moves(self._h, had, loads, plays, rows.ctypes.data, n, *set_))
        return _dicts(rows[:n])

    def makes(self, numbers: dict[str, float] | None = None) -> list[dict[str, Any]]:
        """Every move as it was asked of its maker, made again by the stage move_make (moves.cpp kr_make)."""
        so = core.lib()
        rows = np.zeros(core.with_numbers(numbers, lambda *set_: so.kr_makes(self._h, None, 0, *set_)), _dtype("kr_make"))
        core.with_numbers(numbers, lambda *set_: so.kr_makes(self._h, rows.ctypes.data, len(rows), *set_))
        return _dicts(rows)

    def ask(self, play_us: int, own: bool) -> tuple[dict[str, Any], list[dict[str, Any]], list[tuple[int, int, bytes]]]:
        """A play's keys put to today's predictor (recording.h kr_ask): what it says of the move, of each frame, and
        the records of the watch's inputs, (kind, t_us, payload) each, for the replay (kilo.logs.stages); none for a
        play with nothing to compare. ``own``: with the recording's own model's attitudes where it has them."""
        so, says, n = core.lib(), np.zeros(1, _dtype("kr_asked")), C.c_uint32()
        frames = np.zeros(128, _dtype("kr_asked_frame"))
        at = so.kr_ask(self._h, play_us, own, says.ctypes.data, frames.ctypes.data, len(frames), C.byref(n))
        recs, raw = [], b""
        if at:
            raw = C.string_at(at, n.value)
            so.kr_free(at)
        i = 0
        while i < len(raw):
            kind, t, size = struct.unpack_from("<BqI", raw, i)
            recs.append((kind, t, raw[i + 13:i + 13 + size]))
            i += 13 + size
        o, = _dicts(says)
        return o, _dicts(frames[:o["n"]]), recs


def tally(watched: np.ndarray) -> tuple[dict[str, Any], list[dict[str, Any]]]:
    """A move's readings (``kr_watched`` rows) put together: kr_tally_t's fields, and its frames'."""
    says, frames = np.zeros(1, _dtype("kr_tally_t")), np.zeros(256, _dtype("kr_tally_frame"))
    n = core.lib().kr_tally(watched.ctypes.data, len(watched), says.ctypes.data, frames.ctypes.data, len(frames))
    return _dicts(says)[0], _dicts(frames[:n])


def watched_rows(rows: list[dict[str, Any]]) -> np.ndarray:
    """Readings by their fields as ``kr_watched`` rows; a field that is not there is 0."""
    out = np.zeros(len(rows), _dtype("kr_watched"))
    for i, r in enumerate(rows):
        for k, v in r.items():
            out[k][i] = v
    return out


def file_kind(path: Any) -> str:
    """"krec", "kwalk", "" neither: by the file's first bytes."""
    try:
        with open(path, "rb") as f:
            head = f.read(16)
    except OSError:
        return ""
    return ("", "krec", "kwalk")[core.lib().kr_file_kind(head, len(head))]


def as_file(meta: str, blocks: bytes) -> bytes:
    """Blocks as the .krec they are kept in, behind the meta (JSON)."""
    m, n = meta.encode(), C.c_uint64()
    at = core.lib().kr_as_file(m, len(m), bytes(blocks), len(blocks), C.byref(n))
    if not at:
        raise ValueError("the meta is too long")
    try:
        return C.string_at(at, n.value)
    finally:
        core.lib().kr_free(at)


def joint_travel(arg: int) -> tuple[int, float]:
    """EVENT JOINT_TRAVEL's arg: the joint (0..15) and the cut in degrees (asked - reached, signed)."""
    j = C.c_int()
    cut = core.lib().kr_joint_travel(arg, C.byref(j))
    return j.value, cut


def is_old_frame(msg_type: int, size: int) -> bool:
    """Whether a frame of this type and payload size is one of protocol 2's (Frame.old, for a frame kept alone)."""
    return bool(core.lib().kr_is_old_frame(msg_type, size))


def mark(text: bytes) -> tuple[str, dict[str, str]]:
    """A MARK line as its word and its fields."""
    n = 1 + 2 * text.count(b"=") + 2
    out = np.empty(n, _dtype("kr_span"))
    n = core.lib().kr_mark(text, len(text), out.ctypes.data, n)
    w = ["text" if at == 0xFFFFFFFF and k else text[at:at + k].decode("ascii", "replace") for at, k in out[:n].tolist()]
    return w[0], dict(zip(w[1::2], w[2::2]))


def card(r: Recording, t0_us: int = 0) -> dict[str, Any]:
    """The run card's numbers: its head, and each list (kernel/host/core/run_card.cpp)."""
    so = core.lib()
    h = so.kr_card_of(r._h, t0_us)
    try:
        head = np.zeros(1, _dtype("kr_card"))
        so.kr_card_say(h, head.ctypes.data)
        out: dict[str, Any] = _dicts(head)[0]
        for key, name, struct in (("fells", "kr_fell", "kr_fell"), ("falls", "kr_fall", "kr_fall"),
                                  ("stops", "kr_stop", "kr_off"), ("near", "kr_near", "kr_off"),
                                  ("surprises", "kr_surprise", "kr_off"), ("refused", "kr_refused", "kr_refused"),
                                  ("loads", "kr_load", "kr_load"), ("probes", "kr_probe", "kr_load"), ("health", "kr_health", "kr_health"),
                                  ("maintenance", "kr_maintenance", "kr_run"),
                                  ("not_limp", "kr_not_limp", "kr_not_limp")):
            n = C.c_int()
            at = so.kr_card_list(h, name.encode(), C.byref(n))
            out[key] = _dicts(_view(at, n.value, struct))
        return out
    finally:
        so.kr_card_close(h)


def own_path(move: str) -> bool:
    """Whether a move of this name has a path of its own (the rear-up, the get-up)."""
    return bool(core.lib().kr_own_path(move.encode()))


def tilt_off(pitch: float, roll: float, from_pitch: float, from_roll: float) -> tuple[float, float]:
    """How far one attitude is from another (pitch, roll, deg, as TELEMETRY has them), the shorter way round (util/angle.h)."""
    out = (C.c_double * 2)()
    core.lib().kr_tilt_off(pitch, roll, from_pitch, from_roll, out)
    return out[0], out[1]


def _buffer(call: Any, data: bytes, fn: Any) -> bytes | None:
    n = C.c_uint32()
    at = call(data, len(data), C.cast(fn, C.c_void_p), C.byref(n))
    if not at:
        return None
    try:
        return C.string_at(at, n.value)
    finally:
        core.lib().kr_free(at)


def without_private(blocks: bytes, keep: Any) -> bytes:
    """The blocks as the repository keeps them (kernel/mind/record/private.h): digests in place of the pictures' bytes and of the
    records the room could be drawn from; keep(boot, bytes) stores what is taken out: its SHA-256."""
    def put(boot: int, data: Any, n: int, sha: Any) -> None:
        C.memmove(sha, keep(boot, C.string_at(data, n)), 32)
    out = _buffer(core.lib().kr_without_private, bytes(blocks), _PUT(put))
    assert out is not None
    return out


def with_private(kept: bytes, get: Any) -> bytes | None:
    """The blocks as they were; get(boot, sha256) gives what was kept under it, None: not there."""
    def give(boot: int, sha: Any, data: Any, n: int) -> int:
        got = get(boot, C.string_at(sha, 32))
        if got is None or len(got) != n:
            return 0
        C.memmove(data, got, n)
        return 1
    return _buffer(core.lib().kr_with_private, bytes(kept), _GET(give))


def unpack_raw(data: bytes) -> np.ndarray:
    """A picture's GBRG10P bytes as one 10-bit value a pixel (kernel/mind/camera/camera.h pack's inverse)."""
    px = np.empty(len(data) // 5 * 4, np.uint16)
    core.lib().kr_unpack(data, len(data), px.ctypes.data)
    return px
