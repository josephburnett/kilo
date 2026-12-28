"""What a run of kilo-mind-host recorded (--record-out), as test.sh's sections ask for it. The records are read by
the laptop's reader (kilo.logs), every field in its unit and by the spec's name; a section says which it wants.

    from recorded import P, Run, check
    r = Run("run/recording.blocks")
    r.some("INTENT", event=P.IntentEvent.REACHED, goal=P.EstimateState.STANDING)     # at least one, or it fails
"""

import itertools
import json
import sys
from pathlib import Path
from typing import Any, NoReturn

from kilo.logs import events, flight, said
from kilo.protocol import kilo_protocol as P

__all__ = ["P", "Path", "Run", "brought", "check", "events", "fail", "flight", "holds", "json", "shown", "sys"]


def fail(what: str) -> NoReturn:
    sys.exit(f"FAILED: {what}")


def check(cond: object, what: str) -> None:
    if not cond:
        fail(what)


def holds(path: str, **want: Any) -> dict[str, Any]:
    """The object in a tool's --json output, which has these values (a__b: b in a; a function: true of the value)."""
    top = json.loads(Path(path).read_text())
    for name, value in want.items():
        got: Any = top
        for part in name.split("__"):
            got = got[part]
        check(value(got) if callable(value) else got == value, f"{path}: {name} is {got!r}")
    return top


def brought(own: str, got: str, ms: bool = False) -> None:
    """The log a tool brought is the mind's own (its stderr): the same lines in the same order. ms: the times are the
    saved log's (ms, no point); its lines of metrics (M) are its own."""
    lines = [" ".join(x.split()) for x in Path(own).read_text().splitlines()]
    has = [x for x in (line.split(None, 2) for line in Path(got).read_text().splitlines()) if x[1:2] != ["R"]]  # (shown())
    if ms:
        has = [[f"{int(x[0]) / 1000:.3f}", *x[1:]] for x in has if x[0].isdigit() and x[1] != "M"]
    at = {x: i for i, x in enumerate(lines)}
    where = [at.get(" ".join(" ".join(x).split())) for x in has]
    lost = [" ".join(x) for x, i in zip(has, where) if i is None]
    check(len(has) >= 30 and not lost and where == sorted(where), f"{got}: {len(has)} lines, not in {own}: {lost[:5]}")


def shown(r: "Run", got: str) -> None:
    """The records `kilo log --host` showed (R) are the recording's own, in its order, in the words its reports have, and none
    is missing between the first and the last."""
    start, rows = r.s.rec.says["start_us"], said.rows(r.s)

    def from_row(i: int, most: int) -> list[tuple[str, str]]:
        teller = said.Teller()
        words = ((f"{(t - start) // 1000 / 1000:.3f}", text) for t, kind, row in rows[i:] if (text := teller.line(kind, row)))
        return list(itertools.islice(words, most))
    has = [tuple(x.split(None, 2)[i] for i in (0, 2)) for x in Path(got).read_text().splitlines() if x.split(None, 2)[1:2] == ["R"]]
    first = next((i for i, (t, *_) in enumerate(rows) if has and from_row(i, 1) == has[:1]), None)
    check(first is not None, f"{got}: {len(has)} records shown, the first {has[:1]}; recorded: {from_row(0, 3)}")
    words = from_row(first, len(has))
    check(words == has, f"{got}: shown and recorded differ from {next(((x, y) for x, y in zip(has, words) if x != y), None)} on")


class Run:
    def __init__(self, path: str) -> None:
        self.path = path
        self.s = flight.load(path)
        check(not self.s.bad_blocks and not self.s.garbage and not self.s.bad_records, f"{path}: damaged")

    def all(self, kind: str, **want: Any) -> list[dict[str, Any]]:
        """The records of a kind whose fields have these values (a function: true of the value)."""
        return [x for x in self.s.records(kind)
                if all(v(x[k]) if callable(v) else x[k] == v for k, v in want.items())]

    def some(self, kind: str, **want: Any) -> list[dict[str, Any]]:
        got = self.all(kind, **want)
        if not got:
            fail(f"{self.path}: no {kind} with {want}; there are:" + "".join(f"\n  {x}" for x in self.s.records(kind)))
        return got

    def none(self, kind: str, **want: Any) -> None:
        got = self.all(kind, **want)
        check(not got, f"{self.path}: {kind} with {want}:" + "".join(f"\n  {x}" for x in got))

    def in_order(self, *asked: tuple[str, dict[str, Any]]) -> None:
        """Such records one after another in time (others may lie between)."""
        t = -1
        for kind, want in asked:
            t = min((x["t_us"] for x in self.some(kind, **want) if x["t_us"] >= t), default=None) or fail(
                f"{self.path}: no {kind} with {want} after {t} us: " + "".join(f"\n  {x}" for x in self.all(kind, **want)))

    def keys(self) -> list[tuple[str, str, str]]:
        """Each key's outcome in turn: which key, what became of it, why."""
        return [(k.grid, k.outcome, k.reason) for k in events.keys(self.s) if k.outcome != "ACCEPTED"]

    def body_sent(self, message: type) -> list[Any]:
        return [f.msg for f in self.s.frames if f.direction == "rx" and isinstance(f.msg, message)]

    def mind_sent(self, message: type) -> list[Any]:
        return [f.msg for f in self.s.frames if f.direction == "tx" and isinstance(f.msg, message)]

    def made_again(self, *makers: P.MoveMaker) -> None:
        """What was asked of the makers of moves was made, and the stage move_make makes the same of it again; each of these
        was asked."""
        makes = self.s.rec.makes()
        check({m["maker"] for m in makes} >= set(makers), f"{self.path}: asked of the makers: {makes}")
        check(not [m for m in makes if m["made"] and not m["alike"]], f"{self.path}: not made again alike: {makes}")
        crcs = {m["crc"] for m in self.s.records("MADE") if m["ready"]}
        plays = self.s.records("PLAY_BEGIN")
        check(all(p["crc"] in crcs for p in plays if p["play"]), f"{self.path}: a play of no recorded making: {plays}")

    def link_is_clean(self) -> None:
        """Every byte from the board was a good frame, and the board took every one of the mind's."""
        check(self.s.records("LOOP"), f"{self.path}: no LOOP")
        self.none("LOOP", decode_errors=lambda n: n != 0)
        refused = [a for a in self.body_sent(P.Ack) if a.status != P.AckStatus.OK]
        check(not refused, f"{self.path}: the board refused {refused}")
