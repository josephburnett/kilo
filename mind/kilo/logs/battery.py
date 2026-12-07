"""``kilo log battery FILE|DIR ...``: what each play of a move took from the pack, and the battery each move
needs to start (protocol/spec.toml [battery] move_*, [battery.pack]).

The rule (kernel power/battery.h move_min_mv): a move may start if the pack at rest, less the dip the move
causes, stays at or above ``move_floor_mv``. A move with no play on this pack starts at ``move_unrun_mv``.
After each recorded play that ran to its end (DONE) the move's limit moves halfway toward the floor plus the
dip measured in that play. A play that fell, was stopped (a key, the watch: OFF BALANCE) or failed took less
from the pack than the whole move does: it is listed, not counted. A move redesigned under its old name is a
new move: its entry is deleted by hand (nothing in a recording tells the designs apart). The table holds per move its limit and how many plays it rests on; it belongs to one pack ([battery.pack]
``since_boot``: the boot the pack went in), and a new pack starts it empty (``--new-pack BOOT``).

A play's dip, from a flight recording (.krec, kilo.logs.flight):

- the play: a trick run (its ``trick`` MARK names the move, as the key table, the log and the battery gate
  name it: ``hi``, ``rear_up``, ``pop``) that reached its ``play`` MARK and whose end is in the recording;
- at rest before it: the highest TELEMETRY ``batt_mv`` of the 20 s before its start (the kernel's
  RestedBattery, what the gate judged). The recording must hold those 20 s, or the boot's start (then, as
  for the kernel, what there is since the boot);
- the lowest: the lowest ``batt_mv`` from the start to ``POST_S`` after the end, or to the next move's start
  if that comes sooner. ``batt_mv`` is the body's filtered reading (an IIR of time constant about 1.6 s,
  body/src/core/battery.h), the reading the body's own low-battery trips judge, so it lags the load: in the
  recordings the lowest reading came 2.1 s after the end of rear-ups that were stopped, 2.9 s after ones
  that fell (the body righting itself after it). ``POST_S`` is 2.5 time constants past the end. The next move's start cuts it: a
  later play's draw is not this one's.

The same play in several files (a boot's whole recording and its run files, copies in other folders) counts
once: plays are told apart by the boot (the block headers' boot number, the card's count) and the mind's
clock at the start. They are applied in that order. The table's ``last_boot``/``last_ms`` is the last play
applied: a play at or before it is not applied again, so running this again over the same recordings, or
over a machine's share of them, changes nothing it has already counted. A recording from before the pack's
``since_boot`` does not count.
"""

from __future__ import annotations

import json
import re
import sys
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from kilo.protocol import kilo_protocol as P
from kilo.tricks.skills import ENGINE_SKILLS

SPEC = Path(__file__).resolve().parents[3] / "protocol" / "spec.toml"
RESTED_S = 20      # the kernel's RestedBattery::kWindowS
POST_S = 4.0       # after the end: the filtered reading's lag (2.5 x its 1.6 s time constant)
COVER_SLACK_S = 1  # the 20 s before a start count as held from 19 s on (TELEMETRY's own spacing)
# The moves the battery gate judges, by the names it judges them by: the original's tricks (a trick key, the
# laptop's kilo trick: kernel remote.cpp RemoteControl::battery_allows), the rear-up, the get-up
# (Mind::battery_allows). Other plays (the postures, the random mode's moves) are shown, not tabled.
GATED = frozenset(ENGINE_SKILLS) | {"rear_up", "pop"}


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
    first_boot: int
    last_boot: int
    last_ms: int


@dataclass
class Table:
    floor_mv: int
    unrun_mv: int
    since_boot: int
    moves: dict[str, Entry] = field(default_factory=dict)


# ---- plays out of one recording ----------------------------------------------------------------

def plays_of(s: Any, source: str = "") -> tuple[list[Play], list[Skip]]:
    """Every played trick run in a flight recording (kilo.logs.flight.Stream) with its dip; the trick runs
    that could not be measured, with why. A run refused before it played is neither."""
    boots = {b.boot for b in s.blocks if not b.problem or b.problem == "cut"}
    plays: list[Play] = []
    skips: list[Skip] = []
    marks = [m for m in s.marks if m.word == "trick" and m.fields.get("trick")]
    if not marks:
        return plays, skips
    if len(boots) != 1:
        for m in marks:
            skips.append(Skip(m.fields["trick"], -1, m.t_us, f"the blocks are of {len(boots)} boots", source))
        return plays, skips
    boot = boots.pop()
    tel = [(t, int(m.batt_mv)) for t, m in s.telemetry()
           if m.batt_mv and not (int(m.flags) & int(P.TelemetryFlags.NO_BATTERY))]
    has_boot_start = any(b.seq == 0 and (not b.problem or b.problem == "cut") for b in s.blocks)
    starts = sorted({t for t, r in s.run_marks if r.event == P.RunEvent.BEGIN}
                    | {m.t_us for m in s.marks if m.word == "alive"})
    played = [m.t_us for m in s.marks if m.word == "play"]
    for m in marks:
        name = m.fields["trick"]
        try:
            run = s.run(int(m.fields.get("id", "")))
        except ValueError:
            run = None
        begin = run.begin_us if run is not None and run.begin_us is not None else m.t_us
        end = run.end_us if run is not None else None
        if end is None:
            skips.append(Skip(name, boot, begin, "its end is not in the recording", source))
            continue
        if not any(begin <= t <= end for t in played):
            continue  # refused or failed before it played: no draw to measure
        before = [v for t, v in tel if begin - RESTED_S * 1_000_000 <= t < begin]
        first_t = tel[0][0] if tel else None
        if not before or (first_t is not None and first_t > begin - (RESTED_S - COVER_SLACK_S) * 1_000_000
                          and not has_boot_start):
            skips.append(Skip(name, boot, begin, f"the recording holds less than {RESTED_S} s before it", source))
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
        end_mark = next((e for e in s.marks if e.word == "end" and begin <= e.t_us <= end + 1000), None)
        reason = end_mark.fields.get("reason", "?") if end_mark is not None else "?"
        plays.append(Play(name, boot, begin, end, reason, max(before), low, round((t_low - end) / 1e6, 2), cut,
                          source))
    return plays, skips


def recordings(paths: list[str | Path]) -> list[Path]:
    """The .krec files named, and those under the folders named (recursively), sorted."""
    out: set[Path] = set()
    for p in map(Path, paths):
        if p.is_dir():
            out.update(q for q in p.rglob("*.krec") if q.is_file())
        else:
            out.add(p)
    return sorted(out)


def collect(paths: list[str | Path]) -> tuple[list[Play], list[Skip], list[str]]:
    """Every play in the recordings, each once, in time order (boot, then the mind's clock); the plays that
    could not be measured (and were measured in no other file); the files that could not be read."""
    from kilo.logs import flight

    best: dict[tuple[int, int], Play] = {}
    skipped: dict[tuple[int, int], Skip] = {}
    bad: list[str] = []
    for path in recordings(paths):
        try:
            s = flight.load(path)
        except (OSError, ValueError) as e:
            bad.append(f"{path}: {e}")
            continue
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
    return [best[k] for k in sorted(best)], skips, bad


def _width(p: Play) -> int:
    return 0 if p.cut_by_next else 1


def _neg(s: str) -> tuple[int, ...]:
    return tuple(-ord(c) for c in s)


# ---- the rule ----------------------------------------------------------------------------------

def step(limit_mv: int, dip_mv: int, floor_mv: int) -> int:
    """One play: the limit moves halfway toward the floor plus the play's dip (rounded up: never under it)."""
    return (limit_mv + floor_mv + dip_mv + 1) // 2


def apply(table: Table, plays: list[Play]) -> tuple[Table, list[tuple[Play, int | None, str]]]:
    """The table after the plays (in time order). Per play: the limit after it, or None and why it did not
    count (before the pack, or at or before the move's last play already counted)."""
    moves = {k: Entry(**asdict(v)) for k, v in table.moves.items()}
    out: list[tuple[Play, int | None, str]] = []
    for p in sorted(plays, key=lambda p: p.key):
        if p.move not in GATED:
            out.append((p, None, "not a move the battery gate judges"))
            continue
        if p.reason != "DONE":
            out.append((p, None, f"ended {p.reason}: less than the whole move"))
            continue
        if p.boot < table.since_boot:
            out.append((p, None, f"before the pack (since boot {table.since_boot})"))
            continue
        e = moves.get(p.move)
        if e is not None and (p.boot, p.t_us // 1000) <= (e.last_boot, e.last_ms):
            out.append((p, None, "counted already"))
            continue
        if e is None:
            e = moves[p.move] = Entry(table.unrun_mv, 0, p.boot, p.boot, 0)
        e.limit_mv = step(e.limit_mv, p.dip_mv, table.floor_mv)
        e.plays += 1
        e.last_boot, e.last_ms = p.boot, p.t_us // 1000
        out.append((p, e.limit_mv, ""))
    return Table(table.floor_mv, table.unrun_mv, table.since_boot, dict(sorted(moves.items()))), out


# ---- the spec ----------------------------------------------------------------------------------

def read_table(spec_text: str) -> Table:
    import tomllib

    bt = tomllib.loads(spec_text)["battery"]
    pack = bt["pack"]
    moves = {k: Entry(**v) for k, v in pack.get("moves", {}).items()}
    return Table(bt["move_floor_mv"], bt["move_unrun_mv"], pack["since_boot"], moves)


_PACK = re.compile(r"^\[battery\.pack\]\n(?:.*\n)*?\[battery\.pack\.moves\]\n(?:[a-z0-9_]+ = \{.*\}\n)*", re.M)


def table_text(t: Table) -> str:
    """[battery.pack] as the spec holds it."""
    lines = ["[battery.pack]", f"since_boot = {t.since_boot}", "", "[battery.pack.moves]"]
    for name, e in t.moves.items():
        lines.append(f"{name} = {{ limit_mv = {e.limit_mv}, plays = {e.plays}, first_boot = {e.first_boot}, "
                     f"last_boot = {e.last_boot}, last_ms = {e.last_ms} }}")
    return "\n".join(lines) + "\n"


def with_table(spec_text: str, t: Table) -> str:
    """The spec with its [battery.pack] (and [battery.pack.moves]) replaced by this table."""
    m = _PACK.search(spec_text)
    if m is None:
        raise ValueError("no [battery.pack] followed by [battery.pack.moves] in the spec")
    return spec_text[:m.start()] + table_text(t) + spec_text[m.end():]


# ---- the command -------------------------------------------------------------------------------

def _when(boot: int, t_us: int) -> str:
    return f"b{boot} {t_us / 1e6:8.2f} s"


def format_report(table: Table, new: Table, applied: list[tuple[Play, int | None, str]], skips: list[Skip],
                  bad: list[str]) -> str:
    out = [f"A move's battery: it starts if the pack at rest less its dip stays at or above {table.floor_mv} mV; "
           f"a move with no play on this pack needs {table.unrun_mv} mV; the pack since boot {table.since_boot}.",
           f"A play: at rest = the highest batt_mv of the {RESTED_S} s before its start; lowest = from the start to "
           f"{POST_S:g} s after its end or the next move's start; dip = the difference; only a play that ended DONE counts."]
    by_move: dict[str, list[tuple[Play, int | None, str]]] = {}
    for a in applied:
        by_move.setdefault(a[0].move, []).append(a)
    for name in sorted(by_move):
        out.append("")
        out.append(f"{name}:")
        for p, limit, why in by_move[name]:
            low_at = f"{p.low_at_s:+.1f} s" + (" (cut at the next move)" if p.cut_by_next else "")
            tail = f"limit {limit} mV" if limit is not None else f"not counted: {why}"
            out.append(f"  {_when(p.boot, p.t_us)}  {p.reason:8s} at rest {p.rested_mv} mV, lowest {p.low_mv} mV "
                       f"(end {low_at}), dip {p.dip_mv:4d} mV  -> {tail}   {Path(p.source).name}")
    if skips:
        out.append("")
        out.append("not measured:")
        for k in skips:
            out.append(f"  {k.move:12s} {_when(k.boot, k.t_us)}  {k.why}   {Path(k.source).name}")
    for b in bad:
        out.append(f"unreadable: {b}")
    out.append("")
    out.append("the table (protocol/spec.toml):" + ("" if new.moves != table.moves else " unchanged"))
    out.append(table_text(new).rstrip())
    return "\n".join(out)


def main(args: Any) -> int:
    spec = Path(args.spec) if args.spec else SPEC
    text = spec.read_text()
    table = read_table(text)
    if args.new_pack is not None:
        table = Table(table.floor_mv, table.unrun_mv, args.new_pack, {})
    plays, skips, bad = collect(args.files)
    new, applied = apply(table, plays)
    if args.json:
        print(json.dumps({"floor_mv": table.floor_mv, "unrun_mv": table.unrun_mv, "since_boot": new.since_boot,
                          "plays": [dict(asdict(p), dip_mv=p.dip_mv, limit_mv=lim, not_counted=why)
                                    for p, lim, why in applied],
                          "not_measured": [asdict(k) for k in skips], "unreadable": bad,
                          "moves": {k: asdict(v) for k, v in new.moves.items()}}, indent=1))
    else:
        print(format_report(table, new, applied, skips, bad))
    if args.write:
        out = with_table(text, new)
        if out != text:
            spec.write_text(out)
            print(f"wrote {spec}: regenerate the bindings (python protocol/gen.py) and rebuild", file=sys.stderr)
        else:
            print(f"{spec}: the table is unchanged", file=sys.stderr)
    return 0
