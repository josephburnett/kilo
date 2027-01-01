"""What his recordings teach the model, in the form everything else has (docs/how-it-works.md, "Learning"): the stages of
``[learning]`` in protocol/streams.toml, run over the recordings by the one mechanism here.

A stage over a boot reads one boot (its files joined: kilo.logs.flight.boots) and makes named streams of what it shows: how
each play ended and what it asked of his servos, what it took from the pack, how each stretch of a walk turned him, how late
each source was. They are kept, a list of rows a boot, in ``data/learned.json`` (KEPT), so what was learned from which recording
is data: a change of the code or of the model shows there as the rows it changed.

A stage over all boots reads those rows, as they are kept and nothing else, and makes numbers of the model: ``sets`` names
them, and no other stage sets one of them (protocol/gen.py refuses it). Each comes with its evidence (Shows): the boots,
the bodies and how many of what it rests on, and its residual, what it leaves of a boot it was not learned from
(kernel/mind/learn/held_out.h). The evidence is kept beside the numbers, in ``[evidence]`` of protocol/learned.toml.

Two kinds of number, and one rule each for what the residual does ([loops.evidence]):

- a tally (``tally``: what he has been shown to do, what the hardware survived, the battery a move took) says what happened. It is
  written whatever it leaves: a dip nobody expected must raise its move's limit. A residual that got worse is told.
- an estimate (a turn, a ground share, a sag) says what will happen. When what it leaves of the boots left out got worse by
  more than ``worse_sds`` of its own spread, it is told and not written: something changed that the number does not have.
"""

from __future__ import annotations

import ctypes as C
import hashlib
import importlib
import json
import math
import re
from collections.abc import Callable, Iterable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from kilo import core
from kilo.logs.made_with import made_with
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
from kilo.protocol.kilo_streams import LEARNING

KEPT = "learned.json"   # in the recordings folder
TELLS = {s.name for s in LEARNING.values() if s.tells}   # the stages that judge a number and set none
Rows = dict[int, list[dict[str, Any]]]     # a stream's rows, by boot


# ---- what a learned number rests on ----------------------------------------------------------------------

@dataclass
class Shows:
    """What the recordings show of one learned number (or of a table learned whole), and what that rests on."""
    number: str                       # its path in the spec: "model.travel.walk_yaw_dps", "battery.draw"
    by: str                           # the stage
    boots: list[int]
    n: int                            # how many ...
    what: str                         # ... "straight stretches"
    unit: str                         # of the number, or of what it leaves
    told: Any = None                  # the model's now
    value: Any = None                 # the recordings' (None: a table, which the stage writes itself)
    sd: float | None = None           # over the boots
    by_boot: dict[str, float] = field(default_factory=dict)
    tol: float = 0.0                  # this close is the same
    digits: int = 1                   # it is written with
    tally: bool = False               # it says what happened, not what will
    sets: bool = True                 # the refresh may write it (else its file is kept by hand)
    refused: bool = False             # an estimate that got worse, and nobody took (ruled())
    leaves: dict[str, float] = field(default_factory=dict)  # left_out, left_out_sd, told, nothing (held_out.h)
    boots_min: int = 0                # 0: [loops.evidence]'s

    @property
    def off(self) -> float:
        return self.value - self.told

    @property
    def text(self) -> str:
        return f"{self.value:.{self.digits}f}"

    def source(self) -> str:
        """Its [model.about] source: where the number comes from."""
        vals, n = list(self.by_boot.values()), self.digits
        if not vals:
            return f"{self.n} {self.what} in {len(self.boots)} boots" + (f", +- {self.sd:.{n}f}" if self.sd is not None else "") + " (python -m kilo.logs refresh over data/)"
        sd = f", sd {self.sd:.{n}f}" if self.sd is not None else ""
        if len(vals) == 1:  # (its rule takes one boot's: there is no middle)
            return f"{self.n} {self.what} in boot {next(iter(self.by_boot))}: {vals[0]:+.{n}f}{sd} (python -m kilo.logs refresh over data/)"
        return (f"{self.n} {self.what} in {len(self.boots)} boots: {min(vals):+.{n}f} to {max(vals):+.{n}f} by boot{sd}; "
                f"the middle over boots (python -m kilo.logs refresh over data/)")

    def row(self, bodies: dict[int, int]) -> dict[str, Any]:
        """Its row of [evidence] (what the model's number of now leaves is of the report alone: it goes with the number)."""
        return {"by": self.by, "bodies": sorted({bodies[b] for b in self.boots}), "boots": sorted(self.boots), "n": self.n,
                "what": self.what, "unit": self.unit, **{k: v for k, v in self.leaves.items() if k != "told"},
                **self._now(bodies)}

    def _now(self, bodies: dict[int, int]) -> dict[str, Any]:
        """The same of the boots of the body he has alone, where others are among them."""
        now = [v for b, v in self.by_boot.items() if bodies[int(b)] == P.BODY]
        return {"now": round(sum(now) / len(now), self.digits + 1), "now_boots": len(now)} if 0 < len(now) < len(self.by_boot) else {}


def ruled(e: dict[str, Any], was: dict[str, Any] | None = None, x: Shows | None = None, accepted: bool = False) -> Any:
    """What a row of [evidence] allows and what makes little of it (kernel/mind/learn/evidence.h; a kl_ruling): ``was``: the
    row it was last written with; ``x``: the number it is of, with the recordings' value."""
    def rests(r: dict[str, Any], **more: Any) -> Any:
        nan = lambda k: r.get(k, math.nan)  # noqa: E731
        return core.struct("kl_rests")(boots=len(r["boots"]), his_body=P.BODY in r["bodies"], left_out=nan("left_out"),
                                       left_out_sd=nan("left_out_sd"), nothing=nan("nothing"), **{"told": math.nan, "value": math.nan, **more})
    now = rests(e) if x is None else rests(e, tally=x.tally, by_hand=not x.sets, boots_min=x.boots_min, tolerance=x.tol,
                                           **({} if x.value is None else {"told": x.told, "value": x.value}))
    out = core.struct("kl_ruling")()
    core.lib().kl_ruled(C.byref(now), None if was is None else C.byref(rests(was)), accepted, C.byref(out))
    return out


# ---- the residual on what a number was not learned from: the library's -------------------------------------

def leaves_of(o: Any) -> dict[str, float]:
    """The library's kl_held_out as [evidence] has it: what is not known left out."""
    return {k: float(f"{v:.3g}") for k, v in core.as_dict(o).items() if k != "boots" and not math.isnan(v)}


def leaves_middle(by_boot: Iterable[float], told: float, median: bool = False) -> dict[str, float]:
    """Of a number that is the mean (the median) of the boots' own."""
    v, o = list(by_boot), core.struct("kl_held_out")()
    core.lib().kl_held_out_middle(core.doubles(v), len(v), median, told, C.byref(o))
    return leaves_of(o)


def leaves_sag(sums: Any, n: int, told: list[int]) -> dict[str, float]:
    o = core.struct("kl_held_out")()
    core.lib().kl_held_out_sag(sums, n, core.doubles(told), C.byref(o))
    return leaves_of(o)


def spread(v: list[float]) -> float | None:
    """The boots' own, about their mean (kernel/mind/learn/stats.h sd); None: under two."""
    x = core.lib().kl_sd(core.doubles(v), len(v))
    return None if math.isnan(x) else x


def leaves_misses(misses: list[tuple[int, float, float]]) -> dict[str, float]:
    """Of what was told before each came: (boot, how far off it was, how far off with no number)."""
    o = core.struct("kl_held_out")()
    core.lib().kl_held_out_misses((core.struct("kl_miss") * (len(misses) + 1))(*misses), len(misses), C.byref(o))
    return leaves_of(o)


# ---- the mechanism -----------------------------------------------------------------------------------------

def _call(fn: str) -> Callable[..., Any]:
    module, name = fn.split(".")
    return getattr(importlib.import_module(f"kilo.logs.{module}"), name)


def _plain(v: Any) -> Any:
    """As it is kept: seven digits of a number that is not whole, None for one not known."""
    if isinstance(v, float):
        return float(f"{v:.7g}") if math.isfinite(v) else None
    if isinstance(v, dict):
        return {str(k): _plain(x) for k, x in v.items()}
    return [_plain(x) for x in v] if isinstance(v, (list, tuple)) else v


@dataclass
class Kept:
    """What the stages over a boot made: per boot its body, and each stream's rows."""
    bodies: dict[int, int] = field(default_factory=dict)
    rows: dict[str, Rows] = field(default_factory=dict)
    bad: list[str] = field(default_factory=list)         # the files that could not be read (not kept)
    not_run: list[str] = field(default_factory=list)     # the stages that could not be run over a boot, and why: its rows stay as they were

    def of(self, stream: str) -> Rows:
        return self.rows.get(stream, {})

    def text(self) -> str:
        """data/learned.json: a row a line, so that a change shows as the rows it changed."""
        line = lambda x: json.dumps(x, separators=(",", ":"))  # noqa: E731
        out = []
        for boot in sorted(self.bodies):
            streams = [f'  "{name}": [\n   ' + ",\n   ".join(map(line, of[boot])) + "\n  ]"
                       for name, of in sorted(self.rows.items()) if of.get(boot)]
            out.append(f' "{boot}": {{' + ",\n".join([f'\n  "body": {self.bodies[boot]}', *streams]) + "\n }")
        return "{\n" + ",\n".join(out) + "\n}\n"

    @classmethod
    def read(cls, text: str) -> "Kept":
        out = cls()
        for boot, x in json.loads(text).items():
            out.bodies[int(boot)] = x.pop("body")
            for name, rows in x.items():
                out.rows.setdefault(name, {})[int(boot)] = rows
        return out


# The tables of numbers the learning goes by and nothing of the mind does: another choice of them can be tried.
TRIED = ("evidence", "pack", "plays", "held", "rock", "travel", "wall", "fit", "score", "neck", "floor")


def go_by(numbers: dict[str, float]) -> None:
    """The learning goes by these in place of the spec's from here on, in this process (kernel/mind/learn/numbers.h; the few rules
    still in Python read theirs of ``P``). ValueError: one is not the learning's, or there is none."""
    if other := [k for k in numbers if k.split(".")[:1] != ["loops"] or k.split(".")[1] not in TRIED]:
        raise ValueError(f"{', '.join(other)}: not of [loops.{'], [loops.'.join(TRIED)}]; what the mind goes by is tried with kilo.logs stages --set")
    names, values, why = (C.c_char_p * len(numbers))(*(k.encode() for k in numbers)), core.doubles(numbers.values()), C.create_string_buffer(160)
    if not core.lib().kl_go_by(names, values, len(numbers), why, len(why)):
        raise ValueError(why.value.decode())
    core.lib().kcd_go_by(names, values, len(numbers))
    for k, v in numbers.items():
        name = "LOOP_" + k.split(".", 1)[1].replace(".", "_").upper()
        if isinstance(was := getattr(P, name, None), (int, float)):
            setattr(P, name, type(was)(v))


class Learner:
    """Which stages are to be run again, because an input they name is another than their rows were made from, and why
    (kernel/mind/learn/stages.h). ``text``: what the last one knew; nothing: every stage is to be run."""

    RECORDING, ROWS, NUMBER, CODE = range(4)   # enum Input

    def __init__(self, learned: str | None = None, text: str = "", tried: dict[str, float] | None = None) -> None:
        self._so = core.lib()
        self._h = self._so.kl_learner_new(text.encode())
        self.ran: dict[str, dict[str, list[int]]] = {}   # by stage and why: the boots it was run over (none: over all)
        for name, v in kilo_spec.flat(kilo_spec.load(learned)).items():
            self.now(self.NUMBER, name, json.dumps(v))
        for name, x in (tried or {}).items():
            self.now(self.NUMBER, name, json.dumps(x))
        for st in LEARNING.values():
            for file, d in made_with(st.fn).items() if st.fn else ():
                self.now(self.CODE, f"{st.name} {file}", d)

    def __del__(self) -> None:
        self._so.kl_learner_free(self._h)

    def now(self, what: int, name: str, value: str) -> None:
        self._so.kl_learner_now(self._h, what, name.encode(), value.encode())

    def rows(self, stream: str, boot: int, rows: list[dict[str, Any]]) -> None:
        self.now(self.ROWS, f"{stream} {boot}", json.dumps(rows))

    def due(self, stage: Any, boot: int = 0) -> bool:
        why = C.create_string_buffer(400)
        if not self._so.kl_learner_due(self._h, stage.name.encode(), boot, why, len(why)):
            return False
        self.ran.setdefault(stage.name, {}).setdefault(re.sub(rf"\b(recording|rows [A-Z_]+) {boot}\b", r"\1", why.value.decode()), []).extend([boot] if boot else [])
        return True

    def made(self, stage: Any, boot: int = 0) -> None:
        self._so.kl_learner_made(self._h, stage.name.encode(), boot)

    def text(self) -> str:
        out = C.create_string_buffer(self._so.kl_learner_text(self._h, None, 0) + 1)
        self._so.kl_learner_text(self._h, out, len(out))
        return out.value.decode()

    def report(self) -> list[str]:
        """What was run again, and why."""
        return [f"learned again: {stage}" + (f", boot{'s' if len(boots) > 1 else ''} {spans(boots)}" if boots else "") + f": {why}"
                for stage, of in self.ran.items() for why, boots in of.items()]


def over_boots(paths: Iterable[str | Path], learned: str | None = None, stages: Iterable[str] | None = None,
               learner: Learner | None = None, was: Kept | None = None) -> Kept:
    """The stages over a boot, run over every boot in the recordings named; ``stages``: only those. ``learned``: the
    learned.toml whose travel numbers the model has (default the repository's). ``learner``: only what it says is due is run;
    the other rows are ``was``'s."""
    from kilo import private
    from kilo.logs import flight, walks
    from kilo.protocol.kilo_streams import STREAMS

    model, out = walks.live_model(learned), Kept()
    run = [s for s in LEARNING.values() if s.over == "boot" and (stages is None or s.name in stages)]
    for boot, raw, meta in flight.joined(paths, out.bad):
        if not boot:
            continue  # (the card was not read yet: of no boot anybody can name)
        s = gone = None
        if learner is not None and was is not None:
            learner.now(Learner.RECORDING, str(boot), hashlib.sha1(raw + repr(sorted(meta.items())).encode()).hexdigest())
            out.bodies[boot] = was.bodies.get(boot, 0)
        for st in run:
            if learner is not None and was is not None:
                before = {name: was.of(name).get(boot, []) for name in st.makes}
                for name, rows in before.items():
                    learner.rows(name, boot, rows)
                if not learner.due(st, boot) and boot in was.bodies:
                    for name, rows in before.items():
                        if rows:
                            out.rows.setdefault(name, {})[boot] = rows
                    continue
            if s is None:
                s = flight.parse_blocks(raw, meta)
                out.bodies[boot] = s.rec.says["body"]
            of = s
            if gone is None:
                gone = private.apart(s.rec)
            if lacks := sorted(i for i in st.of if i in STREAMS and STREAMS[i].record in gone):
                # (what it reads of this boot is kept outside the repository: run where the store has it, and nowhere else)
                data, missing = private.whole(raw)
                if missing:
                    out.not_run.append(f"{st.name}, boot {boot}: not run: its {', '.join(lacks)} are kept outside the repository, and not here; "
                                       "what it made of them where they are stays")
                    for name in st.makes:
                        if (rows := (was.of(name).get(boot) if was is not None else None)):
                            out.rows.setdefault(name, {})[boot] = rows
                    continue
                of = flight.parse_blocks(data, meta)
            made = _call(st.fn)(of, model)
            for name, rows in zip(st.makes, made if len(st.makes) > 1 else (made,)):
                rows = _plain(rows)
                if rows:
                    out.rows.setdefault(name, {})[boot] = rows
                if learner is not None:
                    learner.rows(name, boot, rows)
            if learner is not None:
                learner.made(st, boot)
        if s is None and boot not in (was.bodies if was else {}):
            out.bodies[boot] = flight.parse_blocks(raw, meta).rec.says["body"]
    return out


def over_all(kept: Kept, learned: str, stages: Iterable[str] | None = None, accept: Iterable[str] = (),
             learner: Learner | None = None) -> tuple[str, list[Shows], list[str]]:
    """The stages over all boots (``stages``: only those): learned.toml with the tables they write, what they show of every
    number, and what is not written, with why. An estimate that got worse is refused, but for those in ``accept``. They take a
    moment and are all run each time, so that what each says is told each time; ``learner`` notes those whose inputs changed."""
    shows: list[Shows] = []
    held: list[str] = []
    was = evidence(learned)
    for st in LEARNING.values():
        if st.over != "all" or not st.fn or (stages is not None and st.name not in stages):
            continue
        if learner is not None:
            learner.due(st)
            learner.made(st)
        out, more, why = _call(st.fn)(kept, learned)
        held += why
        for x in more:
            rule = ruled(x.row(kept.bodies), was.get(x.number), x, x.number in accept)
            x.refused = bool(rule.refused)
            if not rule.worse:
                continue
            held.append(f"{x.number}: off by {x.leaves['left_out']:g} {x.unit} on a boot left out, {was[x.number]['left_out']:g} when it was last "
                        "written: WORSE" + (f"; not written (refresh --accept {x.number} takes it)" if x.refused else ""))
        if not any(x.refused for x in more if x.value is None):  # (a table the stage wrote)
            learned = out
        shows += more
    return learned, shows, held


def rows_of(shows: list[Shows], bodies: dict[int, int], learned: str, written: Iterable[str] = ()) -> dict[str, dict[str, Any]]:
    """[evidence] after these: of a number the recordings still show as it is, or that was just ``written``, or of a table,
    what they are; one they put elsewhere keeps what it was written with (never written: it rests on nothing)."""
    out, written = dict(evidence(learned)), set(written)
    for x in shows:
        if x.refused:
            continue
        row = x.row(bodies)
        if x.value is None and x.boots or not ruled(row, None, x).differs or x.number in written:
            out[x.number] = row
        elif x.number not in out:
            out[x.number] = {"by": x.by, "bodies": [], "boots": [], "n": 0, "what": x.what, "unit": x.unit}
    return out


# ---- [evidence] in learned.toml -----------------------------------------------------------------------------

_HEAD = """[evidence]
"""


def evidence(learned: str | None = None) -> dict[str, dict[str, Any]]:
    return kilo_spec.load(learned).get("evidence", {})


def _toml(v: Any) -> str:
    return "{ " + ", ".join(f"{k} = {_toml(x)}" for k, x in v.items()) + " }" if isinstance(v, dict) else json.dumps(v)


def with_evidence(learned: str, rows: dict[str, dict[str, Any]]) -> str:
    """learned.toml with its [evidence], the last of its tables, replaced."""
    at = learned.index("\n" + _HEAD) + 1
    return learned[:at] + _HEAD + "".join(f'"{k}" = {_toml(rows[k])}\n' for k in sorted(rows))


def cautions(number: str, e: dict[str, Any]) -> list[str]:
    """What makes little of a learned number: told, by [loops.evidence]; nothing goes by it but the reader."""
    r, out = ruled(e), []
    if r.few_boots:
        out.append(f"it rests on {len(e['boots']) or 'no'} boot{'' if len(e['boots']) == 1 else 's'}")
    if r.not_his_body:
        out.append("no boot of the body he has now is among them")
    if r.no_better_than_none:
        out.append(f"it tells a boot left out no better ({e['left_out']:g} {e['unit']}) than no number would ({e['nothing']:g})")
    return out


def no_better(rows: dict[str, dict[str, Any]]) -> list[str]:
    """The learned numbers in force that tell a boot left out no better than no number would: told after every fetch."""
    return [f"NO BETTER THAN NO NUMBER: {k}: off by {e['left_out']:g} {e['unit']} on a boot left out, {e['nothing']:g} with none; it is in force as it is"
            for k, e in rows.items() if "best" not in e and e["by"] not in TELLS and ruled(e).no_better_than_none]


def spans(boots: list[int]) -> str:
    """1, 2, 3, 7 as "1 to 3, 7"."""
    out: list[list[int]] = []
    for b in boots:
        if out and b == out[-1][-1] + 1:
            out[-1].append(b)
        else:
            out.append([b])
    return ", ".join(str(r[0]) if len(r) == 1 else f"{r[0]} to {r[-1]}" for r in out)


def evidence_report(rows: dict[str, dict[str, Any]]) -> list[str]:
    """Every learned number with what it rests on and what it leaves of a boot it was not learned from."""
    from kilo.logs import scores

    out = []
    for k, e in rows.items():
        if "best" in e:
            out.append(scores.line(k, e))
            continue
        boots = f" in boots {spans(e['boots'])} (body {', '.join(map(str, e['bodies']))})" if e["boots"] else ""
        left = f"; {e['past']} past it, all but one in a thousand within {e['usual']:g} {e['unit']}" if "usual" in e else "" if "left_out" not in e else (f"; off by {e['left_out']:g} {e['unit']} on a boot left out"
                                              + (f" (+- {e['left_out_sd']:g})" if "left_out_sd" in e else "")
                                              + (f", {e['nothing']:g} with no number" if "nothing" in e else ""))
        out.append(f"{k}: {e['n']} {e['what']}{boots}{left}")
        if "now" in e:
            out.append(f"  of the body he has now alone: {e['now']:g} {e['unit']}, {e['now_boots']} of the {len(e['boots'])} boots")
        out += [f"  CAUTION: {c}" for c in cautions(k, e)]
    return out
