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
  under the name they are asked for, ``wash_face``; and carries its design: none recorded is design 1, but the
  rear-up on the tail, design 2, told by its frames' names) that started on the body (PLAY_START) and whose end is in
  the recording;
- at rest before it: the pack at rest the mind judged it by (``PackAtRest``: the mind's BATTERY records;
  in an older recording, the highest TELEMETRY ``batt_mv`` of the 20 s before its start, as the kernel's
  RestedBattery took it, and the recording must hold those 20 s or the boot's start);
- how far it got: the verdict's ``reached`` and ``load_frame`` (the reader has them of older recordings too);
- the lowest: the lowest ``batt_mv`` from the start to ``POST_S`` after the end, or to the next move's start
  if that comes sooner. ``batt_mv`` is the body's filtered reading: the pack sampled 10 times a second (the
  value changes every 0.10 s; TELEMETRY carries it 25 times a second, each frame with its tick) through an
  IIR of time constant about 1.6 s (body/src/core/battery.h), the reading the body's own low-battery trips
  judge, so it lags the load: in the
  recordings the lowest reading came 2.1 s after the end of rear-ups that were stopped, 2.9 s after ones
  that fell (the body righting itself after it). ``POST_S`` is 2.5 time constants past the end. The next move's start cuts it: a
  later play's draw is not this one's.

What each part of a move draws: the play's phases (each keyframe's move and hold at its time from the play's
start on the body, as ``kilo log trick`` times them; from a stop, the landing; after the end, until the window's
end), each with the reading's mean and lowest and the pack's voltage under that phase's load: the mean of the
pack's own samples in it (``pack``). Its draw is the pack at rest less that. Shown, not used by the rule.

The same play in several files (a boot's whole recording and its run files, copies in other folders) counts
once: plays are told apart by the boot (the block headers' boot number, the card's count) and the mind's
clock at the start. They are applied in that order. Where the recordings given hold the boots of an entry's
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

import bisect
import json
import re
import sys
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from typing import Any

from kilo import core
from kilo.core import recording
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
from kilo.planner.model import GAITS
from kilo.tricks.skills import ENGINE_MOVE_VARIANTS, ENGINE_MOVES, ENGINE_SKILLS

RESTED_S = P.LOOP_BATTERY_RESTED_WINDOW_S  # the pack at rest: the highest reading of this long, as on Kilo
POST_S = 4.0       # after the end: the filtered reading's lag (2.5 x its 1.6 s time constant)
# The rear-up on the hind feet and the tail tip (its frames: look, crouch, settle, gather, rear, ...) is design 2;
# its first plays came from a build that did not record a design.
REAR_STAND_DESIGN = 2
FOREVER = 1 << 62  # us: later than any recording
COVER_SLACK_S = 1  # the 20 s before a start count as held from 19 s on (TELEMETRY's own spacing)
# The moves the battery gate judges (kernel request/request.h Requests::battery_allows), by the names it judges them by: every move
# asked for by name, whoever asks (a key, the laptop, the behaviour, the random mode): the original's tricks,
# the rear-up, the face wash, the pee and the stretch; and the get-up. The last three of those play under
# their variant's name (ENGINE_MOVE_VARIANTS) and count under the name they are asked for. The walks, by their
# gait, and the ways to standing and sitting, by their move's name, are judged by the same rule. Lying down is not
# (it is where a low battery sends him), nor are the random mode's small moves: shown, not tabled.
GATED = frozenset(ENGINE_SKILLS) | frozenset(ENGINE_MOVES) | {"rear_up", "pop", "be_standing", "be_sitting"} | frozenset(GAITS)


def maintenance(s: Any) -> list[tuple[int, int]]:
    """The spans (from, to; us) Kilo was in maintenance (record/plays.h; to: FOREVER when it was still on at the
    recording's end): charged or worked on. readings() and pack() leave them out, and so does all learned from those."""
    return [(x["begin_us"], FOREVER if x["end_us"] == recording.NO_TIME else x["end_us"]) for x in s.rec.maintenance()]


def outside(spans: list[tuple[int, int]], series: list[tuple[int, int]]) -> list[tuple[int, int]]:
    """The series (t_us, value) without what is in the spans."""
    return [(t, v) for t, v in series if not any(a <= t < b for a, b in spans)] if spans else series


class PackAtRest:
    """The pack at rest in a recording, the one reader of it. A mind that records its battery (the BATTERY
    record, spec now_battery: host.walk_format 5) has it as the mind held it: the last record at or before a
    moment. An older recording: recomputed from its TELEMETRY as the kernel's RestedBattery took it (the
    highest reading of the RESTED_S before the moment)."""

    def __init__(self, s: Any) -> None:
        recs = s.of(P.WalkRecord.BATTERY)
        self.recorded = bool(recs)
        self._t = [r.t_us for r in recs]
        self._mv = [int(r.rec.rested_mv) for r in recs]
        self._bat = [] if self.recorded else readings(s)
        self._first = self._bat[0][0] if self._bat else None
        self._out = maintenance(s)

    def at(self, t_us: int) -> int | None:
        """The pack at rest just before t_us; None if not known (or it rests on readings from maintenance)."""
        if any(a < t_us and b > t_us - RESTED_S * 1_000_000 for a, b in self._out):
            return None
        if self.recorded:
            i = bisect.bisect_right(self._t, t_us) - 1
            return (self._mv[i] or None) if i >= 0 else None
        w = [v for t, v in self._bat if t_us - RESTED_S * 1_000_000 <= t < t_us]
        return max(w) if w else None

    def covers(self, t_us: int, boot_start: bool) -> bool:
        """Whether the recording holds what the pack at rest before t_us rests on: a record before it, or the
        RESTED_S of readings before it (from COVER_SLACK_S short; or the boot's start)."""
        if self.recorded:
            return self.at(t_us) is not None
        if self._first is None or self.at(t_us) is None:
            return False
        return boot_start or self._first <= t_us - (RESTED_S - COVER_SLACK_S) * 1_000_000


def readings(s: Any) -> list[tuple[int, int]]:
    """Each TELEMETRY's battery reading (t_us, mV), USB power, no reading and maintenance left out."""
    return outside(maintenance(s), [(t, int(m.batt_mv)) for t, m in s.telemetry()
                                    if m.batt_mv and not (int(m.flags) & int(P.TelemetryFlags.NO_BATTERY))])


def _array(name: str, rows: list[tuple]) -> Any:
    return (core.board_header().structs[name] * len(rows))(*rows)


def replayed(s: Any) -> Any:
    """The recording's BATTERY_RAW frames as the board's own code reads them (body/test/virtual_board.h
    vb_battery_sample), and when each came (us)."""
    raw = [(f.t_us, f.msg) for f in s.frames if f.direction == "rx" and isinstance(f.msg, P.BatteryRaw)]
    a = _array("vb_battery_sample", [(m.tick, m.pack_counts, m.supply_counts) for _, m in raw])
    core.board().vb_battery_replay(a, len(a))
    return [t for t, _ in raw], a


def pack(s: Any) -> list[tuple[int, int]]:
    """The pack's own voltage (t_us, mV) at each of the board's samples, before its filter: from BATTERY_RAW; in a
    recording from before that record, the filter undone over TELEMETRY's readings. USB power and maintenance left
    out."""
    at, a = replayed(s)
    if at:
        return outside(maintenance(s), [(t, x.mv) for t, x in zip(at, a) if x.mv >= P.BOARD_BATTERY_NO_BATTERY_BELOW_MV])
    tel = [(t, m) for t, m in s.telemetry() if m.batt_mv and not int(m.flags) & int(P.TelemetryFlags.NO_BATTERY)]
    a = _array("vb_battery_reading", [(m.tick, m.batt_mv) for _, m in tel])
    core.board().vb_battery_undo(a, len(a))
    return outside(maintenance(s), [(t, x.mv) for (t, _), x in zip(tel, a) if x.mv >= 0])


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
    source: str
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


@dataclass
class Skip:
    move: str
    boot: int
    t_us: int
    why: str
    source: str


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


def plays_of(s: Any, source: str = "") -> tuple[list[Play], list[Skip]]:
    """Every played trick run in a flight recording (kilo.logs.flight.Stream) with its dip; the trick runs
    that could not be measured, with why. A run refused before it played is neither."""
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
            skips.append(Skip(e.trick, -1, e.begin_us, f"the blocks are of {len(boots)} boots", source))
        return plays, skips
    boot = boots.pop()
    tel = readings(s)
    rest = PackAtRest(s)
    has_boot_start = any(b.seq == 0 and (not b.problem or b.problem == "cut") for b in s.blocks)
    starts = sorted({t for t, r in s.run_marks if r.event == P.RunEvent.BEGIN}
                    | {e.begin_us for e in every if not e.run})  # (the alive layer's small moves: no run)
    for e in runs:
        name = ENGINE_MOVE_VARIANTS.get(e.trick, e.trick)  # the name it is asked for
        run = s.run(e.run)
        begin = run.begin_us if run is not None and run.begin_us is not None else e.begin_us
        end = run.end_us if run is not None else None
        if end is None:
            skips.append(Skip(name, boot, begin, "its end is not in the recording", source))
            continue
        if e.play_us is None or not begin <= e.play_us <= end:
            continue  # refused or failed before it played: no draw to measure
        rested = rest.at(begin)
        if rested is None or not rest.covers(begin, has_boot_start):
            why = ("no pack at rest recorded before it" if rest.recorded
                   else f"the recording holds less than {RESTED_S} s before it")
            skips.append(Skip(name, boot, begin, why, source))
            continue
        nxt = next((t for t in starts if t > begin), None)
        stop = end + int(POST_S * 1_000_000)
        cut = nxt is not None and nxt < stop
        if cut:
            stop = nxt
        if not tel or tel[-1][0] < stop - 100_000:
            skips.append(Skip(name, boot, begin, "the recording ends before the reading recovered", source))
            continue
        during = [(t, v) for t, v in tel if begin <= t < stop or (t == stop and not cut)]
        if not during:
            skips.append(Skip(name, boot, begin, "no TELEMETRY during it", source))
            continue
        t_low, low = min(during, key=lambda x: (x[1], x[0]))
        reason = e.reason
        design = e.design or 1  # none recorded: design 1
        if e.design is None and name == "rear_up" and any(
                f["name"] == "gather" for f in s.records("PLAY_FRAME", e.run)):
            design = REAR_STAND_DESIGN  # the stand on the tail, played by builds that did not record it
        plays.append(Play(name, boot, begin, end, reason, rested, low, round((t_low - end) / 1e6, 2), cut,
                          source, design, e.reached, e.load_frame,
                          _phases(s, run, tel, end, stop, rested) if run is not None else []))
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


def recordings(paths: list[str | Path]) -> list[Path]:
    """The .krec files named, and those under the folders named (recursively), sorted."""
    out: set[Path] = set()
    for p in map(Path, paths):
        if p.is_dir():
            out.update(q for q in p.rglob("*.krec") if q.is_file())
        else:
            out.add(p)
    return sorted(out)


def collect(paths: list[str | Path]) -> tuple[list[Play], list[Skip], list[str], int | None]:
    """Every play in the recordings, each once, in time order (boot, then the mind's clock); the plays that
    could not be measured (and were measured in no other file); the files that could not be read; the newest
    boot any recording read is of (None: no boot number in them)."""
    from kilo.logs import flight

    best: dict[tuple[int, int], Play] = {}
    skipped: dict[tuple[int, int], Skip] = {}
    bad: list[str] = []
    newest: int | None = None
    for path in recordings(paths):
        try:
            s = flight.load(path)
        except (OSError, ValueError) as e:
            bad.append(f"{path}: {e}")
            continue
        for b in s.blocks:  # boot 0: the card not read yet, no number
            if b.boot and (not b.problem or b.problem == "cut"):
                newest = b.boot if newest is None else max(newest, b.boot)
        ps, ss = plays_of(s, str(path))
        for p in ps:
            # copies of one play measure the same; a file with less around it can cut the window: keep the
            # widest, then the first by name (the same answer every time)
            had = best.get(p.key)
            if had is None or (_width(p), _neg(p.source)) > (_width(had), _neg(had.source)):
                best[p.key] = p
        for k in ss:
            skipped.setdefault((k.boot, k.t_us), k)
    skips = [k for key, k in sorted(skipped.items()) if key not in best]
    return [best[k] for k in sorted(best)], skips, bad, newest


def _width(p: Play) -> int:
    return 0 if p.cut_by_next else 1


def _neg(s: str) -> tuple[int, ...]:
    return tuple(-ord(c) for c in s)


# ---- the rule ----------------------------------------------------------------------------------

def step(limit_mv: int, dip_mv: int, floor_mv: int) -> int:
    """One play: the limit moves halfway toward the floor plus the play's dip (rounded up: never under it)."""
    return (limit_mv + floor_mv + dip_mv + 1) // 2


def apply(table: Table, plays: list[Play], designs: dict[str, int] | None = None
          ) -> tuple[Table, list[tuple[Play, int | None, str]], dict[str, Entry]]:
    """The table after the plays (in time order), each move's design as in ``designs`` (default the spec's
    [designs]). Per play: the limit after it, or None and why it did not count (another design, before the
    pack, or at or before the move's last play already counted). And the entries dropped: of an older design
    than the move's (a play of the current design then starts the move's entry again)."""
    designs = P.MOVE_DESIGNS if designs is None else designs
    moves: dict[str, Entry] = {}
    dropped: dict[str, Entry] = {}
    for k, v in table.moves.items():
        if v.design == designs.get(k):
            moves[k] = Entry(**asdict(v))
        else:
            dropped[k] = Entry(**asdict(v))
    out: list[tuple[Play, int | None, str]] = []
    for p in sorted(plays, key=lambda p: p.key):
        if p.move not in GATED:
            out.append((p, None, "not a move the battery gate judges"))
            continue
        if p.reason != "DONE" and not p.past_peak:
            far = (f"before the frame of its peak load (reached {p.reached}, the peak in {p.load_frame})"
                   if p.load_frame >= 0 and p.reached >= 0 else "how far it got is not recorded")
            out.append((p, None, f"ended {p.reason} {far}: less than the whole move"))
            continue
        cur = designs.get(p.move)
        if p.design != cur:
            out.append((p, None, f"of design {p.design}, the move is of design {cur}"))
            continue
        if p.boot < table.since_boot:
            out.append((p, None, f"before the pack (since boot {table.since_boot})"))
            continue
        e = moves.get(p.move)
        if e is not None and (p.boot, p.t_us // 1000) <= (e.last_boot, e.last_ms):
            out.append((p, None, "counted already"))
            continue
        if e is None:
            e = moves[p.move] = Entry(table.unrun_mv, 0, cur, p.boot, p.boot, 0)
        e.limit_mv = step(e.limit_mv, p.dip_mv, table.floor_mv)
        e.plays += 1
        e.last_boot, e.last_ms = p.boot, p.t_us // 1000
        out.append((p, e.limit_mv, ""))
    return (Table(table.floor_mv, table.unrun_mv, table.since_boot, dict(sorted(moves.items())), table.floor_mv), out,
            dropped)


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


def behind(table: Table, newest: int | None) -> str | None:
    """Why the recordings' newest boot cannot follow the table, or None when it can (or none is known)."""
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


# ---- the command -------------------------------------------------------------------------------

def _when(boot: int, t_us: int) -> str:
    return f"b{boot} {t_us / 1e6:8.2f} s"


def format_report(table: Table, new: Table, applied: list[tuple[Play, int | None, str]], skips: list[Skip],
                  bad: list[str], dropped: dict[str, Entry] | None = None, warning: str | None = None,
                  changed: bool | None = None) -> str:
    out = [f"A move's battery: it starts if the pack at rest is at or above its limit and at or above empty "
           f"({table.unrun_mv} mV); each play moves the limit halfway toward the floor ({new.floor_mv} mV) plus its "
           f"dip; the pack since boot {table.since_boot}.",
           f"A play: at rest = the highest batt_mv of the {RESTED_S} s before its start; lowest = from the start to "
           f"{POST_S:g} s after its end or the next move's start; dip = the difference; a play counts once it ran to its "
           "end or past the frame of the move's peak servo load, and only of the move's design (dN: the play's)."]
    by_move: dict[str, list[tuple[Play, int | None, str]]] = {}
    for a in applied:
        by_move.setdefault(a[0].move, []).append(a)
    for name in sorted(by_move):
        out.append("")
        out.append(f"{name}:")
        for p, limit, why in by_move[name]:
            low_at = f"{p.low_at_s:+.1f} s" + (" (cut at the next move)" if p.cut_by_next else "")
            tail = f"limit {limit} mV" if limit is not None else f"not counted: {why}"
            out.append(f"  {_when(p.boot, p.t_us)}  d{p.design} {p.reason:8s} at rest {p.rested_mv} mV, lowest {p.low_mv} mV "
                       f"(end {low_at}), dip {p.dip_mv:4d} mV  -> {tail}   {Path(p.source).name}")
            if p.phases:
                out.append("      draw by phase (mV, the pack at rest less the pack under the load): " + ", ".join(
                    f"{ph['name']} {ph['draw_mv']}" for ph in p.phases))
    if skips:
        out.append("")
        out.append("not measured:")
        for k in skips:
            out.append(f"  {k.move:12s} {_when(k.boot, k.t_us)}  {k.why}   {Path(k.source).name}")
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
    from kilo.logs import lowpack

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
    # the hardware's bounds from every boot given, the spec's for the boots that are not; the floor from them
    boots, _ = lowpack.of_paths(args.files)
    lowpack.attach_restarts(boots)
    bnd = lowpack.bounds(boots, had)
    floor_mv = lowpack.floor(cell, floor_from, bnd)
    table = refloor(table, floor_mv)
    plays, skips, bad, newest = collect(args.files)
    # told where the count stands (a new pack, a card reset): nothing to doubt
    warning = behind(table, newest) if args.new_pack is None and card_boot is None else None
    new, applied, dropped = apply(again(table, {b.boot for b in boots}), plays)
    if args.json:
        print(json.dumps({"floor_mv": floor_mv, "cell_floor_mv": cell, "unrun_mv": table.unrun_mv,
                          "since_boot": new.since_boot, "newest_boot": newest, "behind": warning,
                          "plays": [dict(asdict(p), dip_mv=p.dip_mv, limit_mv=lim, not_counted=why)
                                    for p, lim, why in applied],
                          "not_measured": [asdict(k) for k in skips], "unreadable": bad,
                          "dropped": {k: asdict(v) for k, v in dropped.items()},
                          "moves": {k: asdict(v) for k, v in new.moves.items()},
                          "boots": [b.to_dict() for b in boots],
                          "bounds": {k: asdict(v) for k, v in bnd.items()}}, indent=1))
    else:
        print(format_report(table, new, applied, skips, bad, dropped, warning,
                            table_text(new) != table_text(read_table(text))))
        print()
        print("the pack in each boot (kilo.logs.lowpack: true = the board's filter undone)")
        for b in boots:
            print("\n".join(lowpack.format_boot(b)))
        print()
        print("\n".join(lowpack.format_bounds(bnd, cell, floor_from, floor_mv)))
    if args.write and warning is not None:
        print(f"not written: {warning}", file=sys.stderr)
        return 1
    if args.write:
        out = with_bounds(with_table(text, new), bnd, floor_mv)
        if out != text:
            learned.write_text(out)
            print(f"wrote {learned}: rebuild for Kilo to have it", file=sys.stderr)
        else:
            print(f"{learned}: the table is unchanged", file=sys.stderr)
    return 0
