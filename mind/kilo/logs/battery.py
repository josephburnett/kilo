"""``kilo log battery FILE|DIR ...``: what each play of a move took from the pack, and the battery each move
needs to start (protocol/learned.toml [battery.pack]).

The rule (kernel power/battery.h move_min_mv): a move may start if the pack at rest is at or above its limit
and at or above empty (the resting curve's first point, ``curve_mv[0]``: the cells must not sit
discharged); a move with no play on this pack needs only that. Each limit starts at empty; after each
recorded play the move's limit moves halfway toward the floor (``move_floor_mv``) plus the dip measured in that play,
when the play has had the move's hardest part: it ran to its end (DONE), or it ended otherwise (stopped by a
key or the watch, fell) after it had played past the frame where the model puts the move's peak servo load
(its verdict's ``load_frame``, ``reached``: how far it got). The draw is the servos' load, so such a play
has dipped the pack as far as the whole move does. A play that ended before that frame is listed, not
counted. The table holds per move its limit, how
many plays it rests on and the move's design they were of; it belongs to one pack ([battery.pack]
``since_boot``: the boot the pack went in), and a new pack starts it empty (``--new-pack BOOT``).

A move's design (spec [designs]) is raised when the move is redesigned under its old name. A play counts
only toward its move's current design: a play of another design is listed, not counted, and a table entry
of an older design is dropped (the kernel already treats that move as unrun): the move's entry starts again
from empty with its first play of the current design.

The floor is the cells' bottom (``cell_floor_mv``, 2.5 V a cell, the board's limp trip) until a failure of a
kind in ``floor_from`` is recorded: then the highest true voltage at which one happened
(kilo.logs.lowpack, [battery.bounds], which the same run writes from every recording given). The limits
were written against the floor in ``[battery.pack] floor_mv``; when the floor moves every limit moves by as
much. Per boot the report gives the lowest true voltage (the board's filter undone), what played then,
every failure sign and how the boot ended (kilo.logs.lowpack).

A play's dip, from a flight recording (.krec, kilo.logs.flight):

- the play: a trick run (its PLAY_BEGIN names the move, as the key table and the battery gate name it: ``hi``,
  ``rear_up``, ``pop``; the face wash, the pee and the stretch by their variant's name, ``paw_wash_sit``, counted
  under the name they are asked for, ``wash_face``; and carries its design: the play reader's,
  kernel/mind/record/plays.cpp) that started on the body (PLAY_START) and whose end is in
  the recording;
- at rest before it: the pack at rest the mind judged it by (``Pack.at``: the mind's PACK_STATE records; in an older
  recording what the mind's stage battery_now makes of its TELEMETRY, and the recording must hold the 20 s that rests
  on, or the boot's start);
- how far it got: the verdict's ``reached`` and ``load_frame`` (the reader has them of older recordings too);
- the lowest: the lowest ``batt_mv`` from the start to ``POST_S`` after the end, or to the next move's start
  if that comes sooner. ``batt_mv`` is the body's filtered reading: the pack sampled 10 times a second (the
  value changes every 0.10 s; TELEMETRY carries it 25 times a second, each frame with its tick) through an
  IIR of time constant about 1.6 s (body/src/core/battery.h), the reading the body's own low-battery trips
  judge, so it lags the load: in the
  recordings the lowest reading came 2.1 s after the end of rear-ups that were stopped, 2.9 s after ones
  that fell (the body righting itself after it). ``POST_S`` is 2.5 time constants past the end. The next move's start cuts it: a
  later play's draw is not this one's.

How a dip is measured, what counts and how a limit moves is the mind's library's (kernel/mind/learn/pack.h; the numbers
are ``[loops.pack]`` in protocol/model.toml), and so is how far each state draws the reading down ([battery.draw], what
the mind expects the pack to read by: kernel/mind/power/draw.h), which the same run writes from the boots of the body he
has.

What each part of a move draws: the play's phases (each keyframe's move and hold at its time from the play's
start on the body, as ``kilo log trick`` times them; from a stop, the landing; after the end, until the window's
end), each with the reading's mean and lowest and the pack's voltage under that phase's load: the mean of the
pack's own samples in it (``pack``). Its draw is the pack at rest less that. Shown, not used by the rule.

A boot's files (its whole recording and its run files, copies in other folders) are joined first, so a play counts
once. Plays are applied in the order of the boot (the block headers' boot number, the card's count) and the mind's
clock at the start. Where the recordings given hold the boots of an entry's
first and last play, the entry is worked out again from its first play (``again``), so a change to how a dip
is measured reaches every play. An entry whose boots are not here is added to: a play at or before its
``last_boot``/``last_ms`` is counted in it already. A recording from before the pack's ``since_boot`` does not
count.

The boot number is the SD card's count, and a new or emptied card starts it again: its plays would all seem
to come before the table's ("counted already", "before the pack"). So when the newest recording read is of
a boot before the table's last (``since_boot`` or a move's ``last_boot``), the report says so and ``--write``
is refused, unless ``--new-pack`` or ``--card-reset`` says where the count stands: either these are older
recordings (nothing in them is new), or the card's count started again. Then ``--card-reset BOOT`` keeps the table for the same pack and counts the plays from boot BOOT of the new
count on (pass only the new card's recordings: the old card's would count again), or ``--new-pack BOOT``
empties it for a new pack.
"""

from __future__ import annotations

import ctypes as C
import json
import re
import sys
import weakref
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from typing import Any, NamedTuple

import numpy as np

from kilo import core, engine
from kilo.core import recording
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

RESTED_S = P.LOOP_BATTERY_RESTED_WINDOW_S  # the pack at rest: the highest reading of this long, as on Kilo
POST_S = P.LOOP_PACK_PLAY_AFTER_S  # after the end: the filtered reading's lag
FOREVER = 1 << 62  # us: later than any recording
LOADS = tuple(x.name.lower() for x in P.PackLoad)  # what draws on the pack (kernel/mind/power/draw.h load_of)


def maintenance(s: Any) -> list[tuple[int, int]]:
    """The spans (from, to; us) Kilo was in maintenance (record/plays.h; to: FOREVER when it was still on at the
    recording's end): charged or worked on. readings() and pack() leave them out, and so does all learned from those."""
    return [(x["begin_us"], FOREVER if x["end_us"] == recording.NO_TIME else x["end_us"]) for x in s.rec.maintenance()]


def outside(spans: list[tuple[int, int]], series: list[tuple[int, int]]) -> list[tuple[int, int]]:
    """The series (t_us, value) without what is in the spans."""
    return [(t, v) for t, v in series if not any(a <= t < b for a, b in spans)] if spans else series


class Pack:
    """The pack in a recording (kernel/mind/learn/pack.h Pack): the mind's own stages run over it. One a recording (of)."""

    _made: "weakref.WeakKeyDictionary[Any, Pack]" = weakref.WeakKeyDictionary()

    def __init__(self, rec: recording.Recording) -> None:
        self._so = core.lib()
        self.h = self._so.kl_pack_of(rec._h)
        self.recorded = bool(self._so.kl_pack_recorded(self.h))  # the pack at rest is the mind's own (PACK_STATE)

    def __del__(self) -> None:
        self._so.kl_pack_free(self.h)

    @classmethod
    def of(cls, s: Any) -> "Pack":
        if s.rec not in cls._made:
            cls._made[s.rec] = cls(s.rec)
        return cls._made[s.rec]

    def table(self) -> np.ndarray:
        """Each TELEMETRY: t_us, mv (0: none), load (P.PackLoad), servos (on)."""
        out = np.zeros(self._so.kl_pack_readings(self.h, None, 0), recording._dtype("kl_pack_reading"))
        self._so.kl_pack_readings(self.h, out.ctypes.data, len(out))
        return out

    def at(self, t_us: int) -> int | None:
        """The pack at rest just before t_us; None if not known (or it rests on readings from maintenance)."""
        return self._so.kl_pack_at(self.h, t_us, 0, C.byref(C.c_int())) or None

    def dip(self, begin: int, end: int, nxt: int | None, boot_start: bool) -> dict[str, Any]:
        """What a play from begin to end took (kl_dip); nxt: the next move's start."""
        d = core.struct("kl_dip")()
        self._so.kl_pack_dip(self.h, begin, end, recording.NO_TIME if nxt is None else nxt, boot_start, C.byref(d))
        return core.as_dict(d)


def readings(s: Any) -> list[tuple[int, int]]:
    """Each TELEMETRY's battery reading (t_us, mV), USB power, no reading and maintenance left out."""
    t = Pack.of(s).table()
    return outside(maintenance(s), [(a, mv) for a, mv in zip(t["t_us"].tolist(), t["mv"].tolist()) if mv and s._lo <= a <= s._hi])


def _array(name: str, rows: list[tuple]) -> Any:
    return (core.board_header().structs[name] * len(rows))(*rows)


def _samples(s: Any, reported: bool) -> list[Any]:
    """What the board said of its battery that reads the pack (kernel/mind/power/battery.h reads_pack), from each start of the board
    to the next: BATTERY_RAW's, or TELEMETRY's readings."""
    call = core.lib().kl_pack_samples
    x = np.zeros(call(s.rec._h, reported, None, 0), recording._dtype("kl_pack_sample"))
    call(s.rec._h, reported, x.ctypes.data, len(x))
    x = x[(x["t_us"] >= s._lo) & (x["t_us"] <= s._hi)]
    return [x[x["restarts"] == k] for k in np.unique(x["restarts"])]


def replayed(s: Any) -> tuple[list[int], list[Any]]:
    """The recording's BATTERY_RAW frames that read the pack as the board's own code reads them (body/test/virtual_board.h
    vb_battery_sample), and when each came (us)."""
    at, out = [], []
    for x in _samples(s, False):
        a = _array("vb_battery_sample", list(zip(x["tick"].tolist(), x["pack_counts"].tolist(), x["supply_counts"].tolist())))
        core.board().vb_battery_replay(a, len(a))
        at += x["t_us"].tolist()
        out += list(a)
    return at, out


def pack(s: Any) -> list[tuple[int, int]]:
    """The pack's own voltage (t_us, mV) at each of the board's samples, before its filter: from BATTERY_RAW; in a
    recording from before that record, the filter undone over TELEMETRY's readings. USB power and maintenance left
    out."""
    at, a = replayed(s)
    if at:
        return outside(maintenance(s), [(t, x.mv) for t, x in zip(at, a) if x.mv >= P.BOARD_BATTERY_NO_BATTERY_BELOW_MV])
    out = []
    for x in _samples(s, True):
        a = _array("vb_battery_reading", list(zip(x["tick"].tolist(), x["mv"].tolist())))
        core.board().vb_battery_undo(a, len(a))
        out += [(t, r.mv) for t, r in zip(x["t_us"].tolist(), a) if r.mv >= 0]
    return outside(maintenance(s), out)


def against_reported(s: Any) -> list[int]:
    """TELEMETRY's battery reading less the board's code over the BATTERY_RAW it was made from (mV), per reading
    (none: no BATTERY_RAW, or none long enough for the filter's start not to show)."""
    _, a = replayed(s)
    off, k = [], 0
    for _, m in s.telemetry() if len(a) else []:
        # the sample this reading was made from: the last at or before its tick
        while k + 1 < len(a) and (m.tick - a[k + 1].tick) & 0xFFFF < 0x8000:
            k += 1
        if a[k].settled and (m.tick - a[k].tick) & 0xFFFF < P.BOARD_BATTERY_SAMPLE_TICKS:
            off.append(int(m.batt_mv) - a[k].filtered_mv)
    return off


@dataclass
class Play:
    move: str
    boot: int
    t_us: int            # the mind's clock at the play's start (its run's begin)
    end_us: int
    reason: str          # its end (DONE, STOPPED, FELL ...)
    rested_mv: int
    low_mv: int
    low_at_s: float      # when the lowest reading came, s after the end (negative: before it)
    cut_by_next: bool    # the window ended at the next move's start
    design: int = 1      # the move's design (spec [designs]) the play was of
    reached: int = -1    # the furthest frame begun before it ended (-1: not known)
    load_frame: int = -1  # the frame the model puts the move's peak servo load in (-1: not known)
    phases: list[dict] = field(default_factory=list)  # what each part drew (_phases)

    @property
    def past_peak(self) -> bool:
        """It played past the frame of the move's peak servo load."""
        return self.load_frame >= 0 and self.reached > self.load_frame

    @property
    def dip_mv(self) -> int:
        return self.rested_mv - self.low_mv

    @property
    def key(self) -> tuple[int, int]:
        return (self.boot, self.t_us)


# Why a play was not measured, by code (the first four: kernel/mind/learn/pack.h DipWhy, in its order from 1).
SKIPS = {"NO_REST": "no pack at rest known before it", "NOT_COVERED": f"the recording holds less than {RESTED_S} s before it",
         "ENDS_EARLY": "the recording ends before the reading recovered", "NO_READING": "no TELEMETRY during it",
         "NO_END": "its end is not in the recording", "BOOTS": "the blocks are not of one boot"}
# Why a play did not count, by code (pack.h NotCounted, in its order).
NOT_COUNTED = {"": "", "NOT_JUDGED": "not a move the battery gate judges", "NOT_WHOLE": "ended before it had the move's hardest part",
               "OTHER_DESIGN": "of another design than the move's now", "BEFORE_THE_PACK": "before the pack", "ALREADY": "counted already"}


@dataclass
class Skip:
    move: str
    boot: int
    t_us: int
    code: str            # SKIPS' key

    @property
    def why(self) -> str:
        return SKIPS[self.code]


@dataclass
class Entry:
    limit_mv: int
    plays: int
    design: int
    first_boot: int
    last_boot: int
    last_ms: int


@dataclass
class Table:
    floor_mv: int          # the floor the rule moves limits toward
    unrun_mv: int          # a move with no play: empty
    since_boot: int
    moves: dict[str, Entry] = field(default_factory=dict)
    pack_floor_mv: int = 0  # the floor the limits were written against (0: floor_mv)

    @property
    def last_boot(self) -> int:
        """The latest boot the table knows of: the pack's, or a move's last play."""
        return max([self.since_boot] + [e.last_boot for e in self.moves.values()])


@dataclass
class Draw:
    """How far each of LOADS draws the reading down, against limp ([battery.draw]; kernel/mind/learn/pack.h Sag)."""
    boots: int
    seconds: list[int]
    sag_mv: list[int]
    sag_sd_mv: list[int]           # 0: not known
    rms_mv: float                  # of the readings about the line of their charge, with it
    rms_without_mv: float          # ... and without

    @classmethod
    def of(cls, sums: dict[int, Any]) -> "Draw":
        Sums, o = core.struct("kl_sag_sums"), core.struct("kl_sag")()
        core.lib().kl_sag_fit((Sums * (len(sums) + 1))(*(sums[b] for b in sorted(sums))), len(sums), C.byref(o))
        whole = lambda v: [round(x) if x == x else 0 for x in v]  # noqa: E731
        return cls(o.boots, whole(o.seconds), whole(o.mv), whole(o.sd), o.rms, o.rms_without)

    def text(self) -> str:
        """[battery.draw] as learned.toml holds it."""
        return (f"[battery.draw]\nbody = {P.BODY}\nboots = {self.boots}\nseconds = {self.seconds}\nsag_mv = {self.sag_mv}\n"
                f"sag_sd_mv = {self.sag_sd_mv}\n")

    def report(self) -> list[str]:
        was = kilo_spec.load()["battery"]["draw"]["sag_mv"]
        out = [f"what each state draws the reading down, against limp ({self.boots} boots of this body; the readings about the "
               f"charge's line: {self.rms_mv:.1f} mV rms with it, {self.rms_without_mv:.1f} without):"]
        for k, s, mv, sd, m in zip(LOADS, self.seconds, self.sag_mv, self.sag_sd_mv, was):
            out.append(f"  {k:9s} " + ("the reference" if k == "limp" else f"{mv:4d} mV" + (f" +- {sd}" if sd else "") + f", {m} in the model"
                                      if mv or sd else "not known") + f" ({s} s)")
        return out


# ---- plays out of one recording ----------------------------------------------------------------

@dataclass
class _Walk:
    """A walk as a play: what plays_of asks of kilo.logs.events' PlayEvent."""
    trick: str
    run: int
    begin_us: int
    play_us: int | None
    reason: str
    design: int = 1
    reached: int = -1
    load_frame: int = -1


def _walks(s: Any) -> list[_Walk]:
    """The walks of one gait in a recording. One is a whole move, DONE, when it ended as planned and he had walked
    long enough for the filtered reading to have caught up with its draw."""
    out = []
    ends = {r["run"]: r for r in s.records("WALK_END")}
    goals: dict[int, list[dict]] = {}
    for r in s.records("WALK_GOAL"):
        goals.setdefault(r["run"], []).append(r)
    for r in s.records("WALK_BEGIN"):
        run, gaits, end = s.run(r["run"]), {g["gait"] for g in goals.get(r["run"], [])}, ends.get(r["run"])
        if run is None or run.begin_us is None or len(gaits) != 1:
            continue
        walked = end is not None and bool(end["streamed"])
        whole = walked and end["ok"] and run.end_us is not None and run.end_us - run.begin_us >= POST_S * 1_000_000
        out.append(_Walk(gaits.pop(), r["run"], run.begin_us, r["t_us"] if walked else None,
                         "DONE" if whole else "SHORT" if walked and end["ok"] else "STOPPED"))
    return out


def plays_of(s: Any) -> tuple[list[Play], list[Skip]]:
    """Every played trick run in a flight recording (kilo.logs.flight.Stream) with its dip and what each part of it
    drew; the trick runs that could not be measured, with why. A run refused before it played is neither."""
    from kilo.logs import events  # (the one reader of the mind's plays: typed records, or an older recording's text)

    boots = {b.boot for b in s.blocks if not b.problem or b.problem == "cut"}
    plays: list[Play] = []
    skips: list[Skip] = []
    every = events.plays(s)
    runs = sorted([p for p in every if p.run] + _walks(s), key=lambda e: e.begin_us)
    if not runs:
        return plays, skips
    if len(boots) != 1:
        for e in runs:
            skips.append(Skip(e.trick, -1, e.begin_us, "BOOTS"))
        return plays, skips
    boot = boots.pop()
    tel, rest = readings(s), Pack.of(s)
    has_boot_start = any(b.seq == 0 and (not b.problem or b.problem == "cut") for b in s.blocks)
    starts = sorted({t for t, r in s.run_marks if r.event == P.RunEvent.BEGIN}
                    | {e.begin_us for e in every if not e.run})  # (the alive layer's small moves: no run)
    for e in runs:
        name = engine.move_of(e.trick)[0]  # the name it is asked for
        run = s.run(e.run)
        begin = run.begin_us if run is not None and run.begin_us is not None else e.begin_us
        end = run.end_us if run is not None else None
        if end is None:
            skips.append(Skip(name, boot, begin, "NO_END"))
            continue
        if e.play_us is None or not begin <= e.play_us <= end:
            continue  # refused or failed before it played: no draw to measure
        d = rest.dip(begin, end, next((t for t in starts if t > begin), None), has_boot_start)
        if d["why"]:
            skips.append(Skip(name, boot, begin, list(SKIPS)[d["why"] - 1]))
            continue
        plays.append(Play(name, boot, begin, end, e.reason, d["rested_mv"], d["low_mv"], round((d["low_us"] - end) / 1e6, 2),
                          bool(d["cut"]), e.design, e.reached, e.load_frame,
                          _phases(s, run, tel, end, d["until_us"], d["rested_mv"]) if run is not None else []))
    return plays, skips


def _under_load(tel: list[tuple[int, int]], own: list[tuple[int, int]], a: int, b: int) -> dict | None:
    """The reading from a to b (us): its mean and lowest, and the pack's own mean then (``pack``)."""
    ys = [v for t, v in tel if a <= t < b]
    xs = [v for t, v in own if a <= t < b]
    if not ys or not xs:
        return None
    return {"mean_mv": round(sum(ys) / len(ys)), "low_mv": min(ys), "load_mv": round(sum(xs) / len(xs))}


def _phases(s: Any, run: Any, tel: list[tuple[int, int]], end: int, stop: int, rested: int) -> list[dict]:
    """The play's phases in play order: each keyframe (its name, from and to, s from the play), the landing
    from a stop, after the end; each with _under_load and its draw (rested less the pack under the load)."""
    from kilo.logs import trickrec  # (it reads the same recordings; imported here to keep this module light)

    try:
        tr = trickrec.trick_run(s, run)
        kfs = trickrec.keyframes(tr)
    except (ValueError, KeyError, IndexError):
        return []
    if tr.play_us is None:
        return []
    cut = tr.stop_us if tr.stop_us is not None else end
    spans = [(k.name, tr.play_us + int(k.start_s * 1e6), min(cut, tr.play_us + int(k.end_s * 1e6)))
             for k in kfs if tr.play_us + k.start_s * 1e6 < cut]
    if tr.stop_us is not None:
        spans.append(("landing", tr.stop_us, end))
    spans.append(("after", end, stop))
    out, own = [], pack(s)
    for name, a, b in spans:
        u = _under_load(tel, own, a, b)
        if u is not None:
            out.append(dict(name=name, from_s=round((a - tr.play_us) / 1e6, 2), to_s=round((b - tr.play_us) / 1e6, 2),
                            draw_mv=rested - u["load_mv"], **u))
    return out


# ---- the stages of [learning] (kilo.logs.learning) ------------------------------------------------

def draws(s: Any, model: Any = None) -> tuple[list[dict[str, Any]], list[dict[str, Any]]]:
    """PLAY_DRAWS and PLAY_UNDRAWN of a boot: each play measured; each that could not be, with why (SKIPS' key)."""
    plays, skips = plays_of(s)
    return [asdict(p) for p in plays], [asdict(k) for k in skips]


def sags(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """PACK_SAGS of a boot: the sums of kernel/mind/learn/pack.h SagSums; none when nothing drew on the pack in it."""
    x = core.struct("kl_sag_sums")()
    core.lib().kl_sag_of(Pack.of(s).h, C.byref(x))
    return [core.as_dict(x)] if x.n else []


def measured(kept: Any) -> list[Play]:
    """PLAY_DRAWS of every boot, in time order."""
    return [Play(**r) for _, rows in sorted(kept.of("PLAY_DRAWS").items()) for r in rows]


def draw_of(kept: Any) -> tuple[Draw, list[int], Any]:
    """What each state draws the reading down, from the boots of the body he has; which those are; their sums."""
    rows = {b: r[0] for b, r in kept.of("PACK_SAGS").items() if kept.bodies[b] == P.BODY}
    sums = {b: core.struct("kl_sag_sums")(**{k: tuple(v) if isinstance(v, list) else v for k, v in r.items()}) for b, r in rows.items()}
    return Draw.of(sums), sorted(sums), sums


def learn_draw(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] draw_learn: [battery.draw]."""
    from kilo.logs import learning

    if behind(read_table(learned), kept):  # (said once: learn_needs)
        return learned, [], []
    draw, boots, sums = draw_of(kept)
    told = kilo_spec.load(learned)["battery"]["draw"]["sag_mv"]
    drawn = [k for k in range(len(LOADS)) if LOADS[k] not in ("limp", "asleep")]
    use = [b for b in boots if any(sums[b].seconds[k] > 0 for k in drawn)]  # (a boot in which nothing drew says nothing of a draw)
    a = (core.struct("kl_sag_sums") * (len(use) + 1))(*(sums[b] for b in use))
    show = learning.Shows("battery.draw", "draw_learn", use, round(sum(draw.seconds[k] for k in drawn)), "seconds of him doing something", "mV",
                          leaves=learning.leaves_sag(a, len(use), told))
    if not draw.boots:  # (none of these recordings has him doing anything on this pack)
        return learned, [], []
    return with_draw(learned, draw), [show], []


def needs(kept: Any, learned: str) -> tuple[Table, Table, list["Applied"], dict[str, Entry]]:
    """The table of learned.toml against the floor it has now, and after the plays; how each counted; the entries dropped."""
    table = read_table(learned)
    table = refloor(table, table.floor_mv)
    return (table, *apply(again(table, set(kept.bodies)), measured(kept)))


def learn_needs(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] need_learn: [battery.pack]: the plays put to the table."""
    if why := behind(read_table(learned), kept):
        return learned, [], [f"battery: {why}"]
    _, new, applied, _ = needs(kept, learned)
    return with_table(learned, new), [needs_show(applied, new, new.floor_mv)], []


def needs_show(applied: list["Applied"], new: Table, floor_mv: int) -> Any:
    """What the table rests on, and how much more a play took than the table said when it came: a limit is a bound that comes
    down from empty, so that it said too much is no error of it."""
    from kilo.logs import learning

    counted = [a for a in applied if a.limit_mv is not None]
    misses = [(a.play.boot, max(0, floor_mv + a.play.dip_mv - a.before_mv), a.play.dip_mv) for a in counted if a.before_mv]
    return learning.Shows("battery.pack", "need_learn", sorted({a.play.boot for a in counted}), sum(e.plays for e in new.moves.values()),
                          "plays that had their move's hardest part", "mV too little", tally=True, leaves=learning.leaves_misses(misses))


# ---- the rule ----------------------------------------------------------------------------------

class Applied(NamedTuple):
    play: Play
    limit_mv: int | None    # after it; None: it did not count ...
    why: str                # ... NOT_COUNTED's key
    before_mv: int = 0      # the limit it met; 0: its move's first


def apply(table: Table, plays: list[Play], designs: dict[str, int] | None = None
          ) -> tuple[Table, list[Applied], dict[str, Entry]]:
    """The table after the plays (in time order), each move's design as in ``designs`` (default the spec's
    [designs]; a name without one is no move the battery judges): kernel/mind/learn/pack.h count. And the entries dropped:
    of an older design than the move's (a play of the current design then starts the move's entry again)."""
    designs = P.MOVE_DESIGNS if designs is None else designs
    kept = {k: v for k, v in table.moves.items() if v.design == designs.get(k)}
    dropped = {k: Entry(**asdict(v)) for k, v in table.moves.items() if k not in kept}
    plays = sorted(plays, key=lambda p: p.key)
    Need, Taken = core.struct("kl_need"), core.struct("kl_taken")
    rows = (Need * (len(kept) + len(plays) + 1))(*(Need(move=k.encode(), **asdict(v)) for k, v in kept.items()))
    asked = (Taken * (len(plays) + 1))(*(Taken(move=p.move.encode()[:31], boot=p.boot, dip_mv=p.dip_mv, design=p.design,
                                               design_now=designs.get(p.move, 0), whole=p.reason == "DONE" or p.past_peak, t_us=p.t_us)
                                         for p in plays))
    says = (core.struct("kl_counted") * (len(plays) + 1))()
    n = core.lib().kl_count(rows, len(kept), len(rows), asked, len(plays), table.floor_mv, table.unrun_mv, table.since_boot, says)
    out = [Applied(p, None if c.why else c.limit_mv, list(NOT_COUNTED)[c.why], c.before_mv) for p, c in zip(plays, says)]
    moves = {r.move.decode(): Entry(r.limit_mv, r.plays, r.design, r.first_boot, r.last_boot, r.last_ms) for r in rows[:n]}
    return Table(table.floor_mv, table.unrun_mv, table.since_boot, dict(sorted(moves.items())), table.floor_mv), out, dropped


def again(table: Table, boots: set[int]) -> Table:
    """The table without the entries that recordings of these boots give whole: ``apply`` starts them afresh. One
    carried over from another card's count (first_boot 0) is given by no recording under this count; one of an
    older design is ``apply``'s to drop."""
    return replace(table, moves={k: e for k, e in table.moves.items()
                                 if not {e.first_boot, e.last_boot} <= boots or e.design != P.MOVE_DESIGNS.get(k)})


def card_reset(table: Table, boot: int) -> Table:
    """The table of the same pack on a card whose count started again: the plays from boot ``boot`` of the
    new count on are after every play in it. Each entry keeps its limit, plays and design; the boots of the
    old count mean nothing on the new one, so ``since_boot`` and each entry's ``last_boot`` become ``boot``
    (``last_ms`` 0: every play of that boot is later), and ``first_boot`` 0: from before the count."""
    return Table(table.floor_mv, table.unrun_mv, boot,
                 {k: Entry(e.limit_mv, e.plays, e.design, 0, boot, 0) for k, e in table.moves.items()},
                 table.pack_floor_mv)


def refloor(table: Table, floor_mv: int) -> Table:
    """The table against a new floor: every limit moves by as much as the floor (the halfway rule's limits
    are the floor plus what the plays drew)."""
    base = table.pack_floor_mv or table.floor_mv
    d = floor_mv - base
    return Table(floor_mv, table.unrun_mv, table.since_boot,
                 {k: Entry(e.limit_mv + d, e.plays, e.design, e.first_boot, e.last_boot, e.last_ms)
                  for k, e in table.moves.items()}, floor_mv)


def behind(table: Table, kept: Any) -> str | None:
    """Why the recordings' newest boot cannot follow the table, or None when it can (or none is known)."""
    newest = max(kept.bodies, default=None)
    if newest is None or newest >= table.last_boot:
        return None
    return (f"the newest recording here is of boot {newest}, before the table's last (boot {table.last_boot}): "
            "these are older recordings (nothing in them is new), or the card's count started again (a new or "
            "emptied card). Same pack, new count: --card-reset BOOT, BOOT the new count's first boot with this "
            "pack, and pass only the new card's recordings (the old card's would count again). A new pack: "
            "--new-pack BOOT.")


# ---- the spec: learned.toml, which this writes ---------------------------------------------------

def read_table(learned: str | None = None) -> Table:
    """The table of the spec, with this learned.toml or as it is now."""
    bt = kilo_spec.load(learned)["battery"]
    pack = bt["pack"]
    moves = {k: Entry(**v) for k, v in pack.get("moves", {}).items()}
    return Table(bt["move_floor_mv"], bt["curve_mv"][0], pack["since_boot"], moves, pack["floor_mv"])


def read_bounds(learned: str) -> tuple[int, list[str], dict[str, Any]]:
    """The spec's cell_floor_mv, floor_from and [battery.bounds] (kilo.logs.lowpack.Bound per kind)."""
    from kilo.logs import lowpack

    bt = kilo_spec.load(learned)["battery"]
    return (bt["cell_floor_mv"], list(bt["floor_from"]),
            {k: lowpack.Bound(**v) for k, v in bt.get("bounds", {}).items()})


_PACK = re.compile(r"^\[battery\.pack\]\n(?:.*\n)*?\[battery\.pack\.moves\]\n(?:[a-z0-9_]+ = \{.*\}\n)*", re.M)
_BOUNDS = re.compile(r"^\[battery\.bounds\]\n(?:[a-z0-9_]+ = \{.*\}\n)*", re.M)
_DRAW = re.compile(r"^\[battery\.draw\]\n(?:[a-z_]+ = .*\n)*", re.M)
_FLOOR = re.compile(r"^move_floor_mv = \d+$", re.M)


def bounds_text(bnd: dict[str, Any]) -> str:
    """[battery.bounds] as learned.toml holds it."""
    lines = ["[battery.bounds]"]
    for k, o in bnd.items():
        lines.append(f"{k} = {{ survived_mv = {o.survived_mv}, survived_boot = {o.survived_boot}, failed_mv = "
                     f"{o.failed_mv}, failed_boot = {o.failed_boot}, failed_ms = {o.failed_ms}, failed_move = "
                     f"{json.dumps(o.failed_move)} }}")
    return "\n".join(lines) + "\n"


def with_bounds(learned: str, bnd: dict[str, Any], floor_mv: int) -> str:
    """learned.toml with its [battery.bounds] and move_floor_mv replaced."""
    m = _BOUNDS.search(learned)
    if m is None or len(_FLOOR.findall(learned)) != 1:
        raise ValueError("no [battery.bounds], or not one move_floor_mv, in learned.toml")
    out = learned[:m.start()] + bounds_text(bnd) + learned[m.end():]
    return _FLOOR.sub(f"move_floor_mv = {floor_mv}", out)


def table_text(t: Table) -> str:
    """[battery.pack] as learned.toml holds it."""
    lines = ["[battery.pack]", f"since_boot = {t.since_boot}", f"floor_mv = {t.pack_floor_mv or t.floor_mv}", "",
             "[battery.pack.moves]"]
    for name, e in t.moves.items():
        lines.append(f"{name} = {{ limit_mv = {e.limit_mv}, plays = {e.plays}, design = {e.design}, "
                     f"first_boot = {e.first_boot}, last_boot = {e.last_boot}, last_ms = {e.last_ms} }}")
    return "\n".join(lines) + "\n"


def with_table(learned: str, t: Table) -> str:
    """learned.toml with its [battery.pack] (and [battery.pack.moves]) replaced by this table."""
    m = _PACK.search(learned)
    if m is None:
        raise ValueError("no [battery.pack] followed by [battery.pack.moves] in learned.toml")
    return learned[:m.start()] + table_text(t) + learned[m.end():]


def with_draw(learned: str, d: Draw) -> str:
    """learned.toml with its [battery.draw] replaced."""
    m = _DRAW.search(learned)
    if m is None:
        raise ValueError("no [battery.draw] in learned.toml")
    return learned[:m.start()] + d.text() + learned[m.end():]


# ---- the command -------------------------------------------------------------------------------

def _when(boot: int, t_us: int) -> str:
    return f"b{boot} {t_us / 1e6:8.2f} s"


def format_report(table: Table, new: Table, applied: list[Applied], skips: list[Skip],
                  bad: list[str], dropped: dict[str, Entry] | None = None, warning: str | None = None,
                  changed: bool | None = None) -> str:
    out = [f"A move's battery: it starts if the pack at rest is at or above its limit and at or above empty "
           f"({table.unrun_mv} mV); each play moves the limit halfway toward the floor ({new.floor_mv} mV) plus its "
           f"dip; the pack since boot {table.since_boot}.",
           f"A play: at rest = the highest batt_mv of the {RESTED_S} s before its start; lowest = from the start to "
           f"{POST_S:g} s after its end or the next move's start; dip = the difference; a play counts once it ran to its "
           "end or past the frame of the move's peak servo load, and only of the move's design (dN: the play's)."]
    by_move: dict[str, list[Applied]] = {}
    for a in applied:
        by_move.setdefault(a.play.move, []).append(a)
    for name in sorted(by_move):
        out.append("")
        out.append(f"{name}:")
        for p, limit, why, _ in by_move[name]:
            low_at = f"{p.low_at_s:+.1f} s" + (" (cut at the next move)" if p.cut_by_next else "")
            tail = f"limit {limit} mV" if limit is not None else f"not counted: {NOT_COUNTED[why]}" + (f" (reached {p.reached}, the peak load in {p.load_frame})" if why == "NOT_WHOLE" and p.load_frame >= 0 else "")
            out.append(f"  {_when(p.boot, p.t_us)}  d{p.design} {p.reason:8s} at rest {p.rested_mv} mV, lowest {p.low_mv} mV "
                       f"(end {low_at}), dip {p.dip_mv:4d} mV  -> {tail}")
            if p.phases:
                out.append("      draw by phase (mV, the pack at rest less the pack under the load): " + ", ".join(
                    f"{ph['name']} {ph['draw_mv']}" for ph in p.phases))
    if skips:
        out.append("")
        out.append("not measured:")
        for k in skips:
            out.append(f"  {k.move:12s} {_when(k.boot, k.t_us)}  {k.why}")
    for b in bad:
        out.append(f"unreadable: {b}")
    if dropped:
        out.append("")
        out.append("dropped (an older design than the move's: the move is unrun until a play of its design):")
        for name, e in sorted(dropped.items()):
            out.append(f"  {name:12s} design {e.design} ({e.plays} play{'' if e.plays == 1 else 's'}, limit "
                       f"{e.limit_mv} mV), the move is of design {P.MOVE_DESIGNS.get(name)}")
    if warning:
        out.append("")
        out.append(f"NOTE: {warning}")
    out.append("")
    if changed is None:
        changed = new.moves != table.moves
    out.append("the table (protocol/learned.toml):" + ("" if changed else " unchanged"))
    out.append(table_text(new).rstrip())
    return "\n".join(out)


def main(args: Any) -> int:
    from kilo.logs import learning, lowpack

    learned = Path(args.learned) if args.learned else kilo_spec.LEARNED
    text = learned.read_text()
    table = read_table(text)
    cell, floor_from, had = read_bounds(text)
    card_boot = args.card_reset
    if args.new_pack is not None and card_boot is not None:
        print("--new-pack and --card-reset: one or the other (a new pack empties the table; a card reset keeps it)",
              file=sys.stderr)
        return 2
    if args.new_pack is not None:
        table = Table(table.floor_mv, table.unrun_mv, args.new_pack, {}, table.pack_floor_mv)
    elif card_boot is not None:
        table = card_reset(table, card_boot)
    if args.new_pack is not None or card_boot is not None:
        text = with_table(text, table)
    kept = learning.over_boots(args.files, text, ("play_draws", "pack_low", "pack_sags"))
    out, shows, held = learning.over_all(kept, text, ("bounds_learn", "need_learn", "draw_learn"))
    boots, skips, warning = lowpack.of_kept(kept), [Skip(**r) for _, rows in sorted(kept.of("PLAY_UNDRAWN").items()) for r in rows], behind(table, kept)
    bnd, floor_mv = lowpack.bounds(boots, had).kinds, read_table(out).floor_mv
    table, new, applied, dropped = needs(kept, out)
    draw, _, _ = draw_of(kept)
    if args.json:
        print(json.dumps({"floor_mv": floor_mv, "cell_floor_mv": cell, "unrun_mv": table.unrun_mv,
                          "since_boot": new.since_boot, "newest_boot": max(kept.bodies, default=None), "behind": warning,
                          "plays": [dict(asdict(p), dip_mv=p.dip_mv, limit_mv=lim, not_counted=why)
                                    for p, lim, why, _ in applied],
                          "not_measured": [asdict(k) for k in skips], "unreadable": kept.bad,
                          "dropped": {k: asdict(v) for k, v in dropped.items()},
                          "moves": {k: asdict(v) for k, v in new.moves.items()},
                          "boots": [b.to_dict() for b in boots],
                          "bounds": {k: asdict(v) for k, v in bnd.items()}, "draw": asdict(draw)}, indent=1))
    else:
        print(format_report(table, new, applied, skips, kept.bad, dropped, warning,
                            table_text(new) != table_text(read_table(text))))
        print()
        print("the pack in each boot (kilo.logs.lowpack: true = the board's filter undone)")
        for b in boots:
            print("\n".join(lowpack.format_boot(b)))
        print()
        print("\n".join(lowpack.format_bounds(bnd, cell, floor_from, floor_mv)))
        print()
        print("\n".join(draw.report()))
    if not args.write:
        return 0
    if held:
        print("\n".join(held), file=sys.stderr)
    if warning is not None:
        print("not written", file=sys.stderr)
        return 1
    out = learning.with_evidence(out, learning.rows_of(shows, kept.bodies, out))
    if out != learned.read_text():
        learned.write_text(out)
        print(f"wrote {learned}: rebuild for Kilo to have it", file=sys.stderr)
    else:
        print(f"{learned}: the table is unchanged", file=sys.stderr)
    return 0
