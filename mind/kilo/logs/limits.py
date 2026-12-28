"""What Kilo has been shown to do: the evidence the mind's limits rest on (kernel/mind/limits/limits.h), from the
recordings.

A limit that refuses a move is not typed: it is what the recorded plays show.

- **Load** ([limits] load_held, load_gave): each play's keys, as they went to the board, are put to the one predictor
  (kernel/host/core/asked.cpp asked_load), which says how long each group of leg servos (enum servo_group) carried more than each of [model.servo]
  load_levels_kgcm. A play that ran to its end with him where the model said shows that every group HOLDS its curve.
  A play in which he did not rise by the watch's own rule (NOT_UP, kernel/mind/watch/stages.h; learn.legs) shows that
  the group that carried the most GAVE under its curve, counted up to that reading. A play stopped for anything else
  says nothing of the servos. Plays with the same curve are one row, with how many they are.
- **Balance** ([limits] plays): per move, body and design, how often he held it (kernel/mind/learn/play.h Outcome: it ran
  to its end, he did not go over and the watch of today would have let it) and how far off the model he then was at most, how
  often he was off balance (the watch stopped it, or would have: he came back by himself), how often he went over (kernel/host/core/falls.h), and how often his legs gave way.

Both are of the same plays, those of the body he has now ([[bodies]]; whose a recording is: record/reader.h body()).
What other bodies did, and other designs, stays in the plays table as history and gives no credit. Their servos' loads
are not in it: the one model is of his body now, and would put its weight on another's plays.

    python -m kilo.logs limits [--json]     each move, what it asks, what the evidence says of it now, and the history

A play counts as today's model sees it: when the model changes, so do the curves. ``shows`` and ``learn`` are stages of
[learning] (protocol/streams.toml; kilo.logs.learning): ``python -m kilo.logs refresh`` writes both tables from the whole
folder every time, so a limit can move either way; nothing else does. How many plays are enough is [loops.evidence]'s; a
limit that rests on fewer than its thin_plays is told as thin, and ``judged`` says how often the evidence of the other boots
was wrong of a play.
"""

from __future__ import annotations

import ctypes as C
import json
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from kilo import core, engine
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

GROUPS = tuple(P.ServoGroup)
_TABLES = re.compile(r"^\[limits\]\n.*?^plays = \[\n.*?^\]\n", re.M | re.S)


@dataclass
class Load:
    """Plays that asked the same of a group of servos."""
    move: str
    group: P.ServoGroup
    past_s: tuple[float, ...]
    boots: list[int] = field(default_factory=list)


@dataclass
class Plays:
    """How a move's plays on one body, of one design, ended."""
    held: int = 0
    off: int = 0
    fell: int = 0
    gave: int = 0
    off_deg: float = 0.0     # the most he was off the model in one that held
    boots: list[int] = field(default_factory=list)


@dataclass
class Evidence:
    held: list[Load] = field(default_factory=list)
    gave: list[Load] = field(default_factory=list)
    plays: dict[tuple[str, int, int], Plays] = field(default_factory=dict)  # (move, body, design)


def shows(s: Any, model: Any = None, of: int = P.BODY) -> list[dict[str, Any]]:
    """PLAY_SHOWS: each play of a boot, how it ended (kernel/mind/learn/play.h) and, where his legs held or gave way, what it
    asked of them (kernel/host/core/learn.h kl_play loads): seconds past each load level, by group. Those only of the body ``of``
    (the one he has): the model is his."""
    from kilo.logs import learn

    out, whose = [], s.rec.says["body"]
    for f in learn.plays_of(s, loads=whose == of):
        row = {"t_us": f.t_us, "move": f.move, "design": f.design if f.move in P.MOVE_DESIGNS else 0, "outcome": f.outcome, "legs": learn.legs(f)}
        if f.past_s:
            row["past_s"] = {g.name: past for g, past in f.past_s.items() if past[0] > 0}
        if f.gave_group is not None:
            row["gave"] = f.gave_group.name
        if f.worst_deg is not None and f.move != "pop":  # (a get-up starts lying: the most he was off is the throw)
            row["off_deg"] = f.worst_deg
        out.append(row)
    return out


def tally(rows: dict[int, list[dict[str, Any]]], bodies: dict[int, int]) -> Evidence:
    """PLAY_SHOWS of every boot as the evidence the mind judges by."""
    ev = Evidence()
    for boot, plays in sorted(rows.items()):
        for r in plays:
            for name, past in r.get("past_s", {}).items():
                if "gave" in r and name != r["gave"]:
                    continue
                to, load = ev.gave if "gave" in r else ev.held, (r["move"], P.ServoGroup[name], tuple(past))
                row = next((x for x in to if (x.move, x.group, x.past_s) == load), None)
                if row is None:
                    to.append(row := Load(*load))
                row.boots.append(boot)
            if r["design"] and r["outcome"] in ("held", "lurched", "off balance", "fell"):
                b = ev.plays.setdefault((r["move"], bodies[boot], r["design"]), Plays())
                b.held += r["outcome"] == "held"
                b.off += r["outcome"] in ("lurched", "off balance")
                b.fell += r["outcome"] == "fell"
                b.gave += r["legs"] == "gave way"
                b.off_deg = max(b.off_deg, r.get("off_deg", 0.0) if r["outcome"] == "held" else 0.0)
                b.boots.append(boot)
    for loads in (ev.held, ev.gave):
        loads.sort(key=lambda r: (r.group, r.past_s, r.move))
    ev.plays = dict(sorted(ev.plays.items()))
    return ev


# ---- the evidence judged by itself --------------------------------------------------------------------

def _shown(rows: dict[int, list[dict[str, Any]]]) -> Any:
    from kilo.logs import learn

    T = core.struct("kl_shown")
    flat = [(boot, r) for boot, plays in sorted(rows.items()) for r in plays]
    out = (T * (len(flat) + 1))()
    for x, (boot, r) in zip(out, flat):
        x.move, x.boot, x.design, x.outcome = r["move"].encode()[:47], boot, r["design"], learn.outcomes()[r["outcome"]]
        legs = "gave way" if "gave" in r else "held" if r.get("past_s") else "-"
        x.legs, x.gave_group = learn.LEGS.index(legs), P.ServoGroup[r["gave"]] if "gave" in r else -1
        for name, past in r.get("past_s", {}).items():
            at = P.ServoGroup[name] * len(past)
            x.past_s[at:at + len(past)] = past
    return out, len(flat)


@dataclass
class Judged:
    """A play put to the evidence of the other boots (kernel/mind/learn/held_out.h)."""
    boot: int
    play: dict[str, Any]      # its row of PLAY_SHOWS
    says: P.LimitSays         # what they say of it
    wrong: bool               # it was refused and held, or was to play as held and failed


def judged(rows: dict[int, list[dict[str, Any]]], bodies: dict[int, int], what: str) -> list[Judged]:
    """what: "loads" (his servos: the body he has) or "balance" (every body by its own plays)."""
    out = []
    for body in sorted(set(bodies.values())) if what == "balance" else [P.BODY]:
        of = {b: r for b, r in rows.items() if bodies[b] == body}
        a, n = _shown(of)
        says, wrong = (C.c_int32 * (n + 1))(), (C.c_int32 * (n + 1))()
        core.lib().kl_judged(a, n, engine._on(None) if what == "loads" else None, says, wrong)
        flat = [(boot, r) for boot, plays in sorted(of.items()) for r in plays]
        out += [Judged(boot, r, P.LimitSays(x), bool(w)) for (boot, r), x, w in zip(flat, says, wrong) if x >= 0]
    return out


def learn(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] limits_learn: [limits] from PLAY_SHOWS, and how often the other boots' evidence was wrong of a play."""
    from kilo.logs.learning import Shows

    rows, out = kept.of("PLAY_SHOWS"), []
    ev = tally(rows, kept.bodies)
    for number, what, of, boots in (
            ("limits.load_held", "loads", "plays whose servos held or gave way", [b for r in ev.held + ev.gave for b in r.boots]),
            ("limits.plays", "balance", "plays that ended on his feet or fell", [b for p in ev.plays.values() for b in p.boots])):
        j = judged(rows, kept.bodies, what)
        out.append(Shows(number, "limits_learn", sorted(set(boots)), len(j), of, "of them judged wrongly", tally=True,
                         leaves={"left_out": round(sum(x.wrong for x in j) / len(j), 3)} if j else {}))
    return with_evidence(learned, ev), out, []


# ---- learned.toml ------------------------------------------------------------------------------

def text(ev: Evidence) -> str:
    out = ["[limits]", f"body = {P.BODY}"]
    for name, rows in (("load_held", ev.held), ("load_gave", ev.gave)):
        out.append(f"{name} = [")
        out += [f'  {{ move = "{r.move}", group = "{r.group.name}", plays = {len(r.boots)}, first_boot = {min(r.boots)}, '
                f"last_boot = {max(r.boots)}, past_s = [{', '.join(f'{x:.2f}' for x in r.past_s)}] }}," for r in rows]
        out.append("]")
    out.append("plays = [")
    out += [f'  {{ move = "{name}", body = {body}, design = {design}, held = {b.held}, off = {b.off}, fell = {b.fell}, '
            f"gave = {b.gave}, off_deg = {b.off_deg:.1f}, first_boot = {min(b.boots)}, last_boot = {max(b.boots)} }}," for (name, body, design), b in ev.plays.items()]
    out.append("]")
    return "\n".join(out) + "\n"


def with_evidence(learned: str, ev: Evidence) -> str:
    """learned.toml with its [limits] replaced by this evidence."""
    m = _TABLES.search(learned)
    if m is None:
        raise ValueError("no [limits] with its plays in learned.toml")
    return learned[:m.start()] + text(ev) + learned[m.end():]


# ---- what each move may do now -------------------------------------------------------------------

def _asked() -> dict[str, dict[str, Any]]:
    """What each named move asks of him by the predictor, as the engine makes it now; the way of a posture that asks most."""
    from kilo.tricks.model import CANONICAL
    from kilo.tricks.skills import ENGINE_SKILLS

    def put(t: Any, start: str) -> dict[str, Any]:
        rows = [(f.dur, f.hold, int(f.easing), [-128 if f.angles[j] is None else round(f.angles[j]) for j in CANONICAL]) for f in t.frames]
        return engine.predict(rows, start)

    out = {name: engine.skill(name)[1] for name in ENGINE_SKILLS}
    for name, (t, _) in (("rear_up", engine.rear()), ("wash_face", engine.paw_wash()), ("pee", engine.pee()), ("stretch", engine.stretch())):
        out[name] = put(t, "stand")
        if name == "rear_up":
            out[name]["tips"] = 0  # (its maker checks its attitudes itself: kernel/mind/engine/maker.h checks_of, Own)
    for name, to, starts in (("be_standing", "stand", ("sit", "rest")), ("be_sitting", "sit", ("stand", "rest")),
                             ("be_resting", "rest", ("stand", "sit"))):
        out[name] = max((put(engine.posture(a, to)[0], a) for a in starts), key=lambda q: q["load_kgcm"])
    return out


def table() -> list[dict[str, Any]]:
    """Per move: what it asks, what the mind says of it by the evidence (limits/limits.h, both checks), its plays."""
    history: dict[str, list[dict[str, Any]]] = {}
    for r in kilo_spec.load()["limits"]["plays"]:
        history.setdefault(r["move"], []).append(r)
    out = []
    for name, q in _asked().items():
        load = engine.limit(q["past_s"])
        bal = engine.balance(name, bool(q["tips"]), q["tip_model"] > 0)
        tips = bool(q["tips"]) and bal["says"] == P.LimitSays.NONE and name in P.MOVE_DESIGNS
        out.append({"move": name, "load_kgcm": round(q["load_kgcm"], 2), "tips": tips, "balance": bal, "load": load,
                    "plays": history.get(name, [])})
    return out


def _words(r: dict[str, Any]) -> str:
    says = P.LimitSays
    bal, load = r["balance"], r["load"]
    if r["tips"]:
        return "refused: the model says he tips over"
    if bal["says"] == says.FAILS:
        return f"refused: fell {bal['gave']} of {bal['gave'] + bal['held']}"
    asks = f"{load['group'].name.lower().replace('_', ' ')} past {load['kgcm']:.1f} for {load['asks_s']:.2f} s"
    if load["says"] in (says.UNTRIED, says.FAILS):
        return f"refused: {'untested' if load['says'] == says.UNTRIED else 'gave way before'} ({asks})"
    if load["says"] == says.PROBE:
        return f"probe: a step past what he has shown ({asks})"
    return "probe: not played yet on this body" if bal["says"] == says.PROBE else "plays"


def _cautions(r: dict[str, Any]) -> list[str]:
    """What makes little of what is said of a move: few plays, and what another body or design showed of it."""
    bal, load = r["balance"], r["load"]
    out = []
    if bal["thin"]:
        out.append(f"his balance in it rests on {bal['held'] + bal['gave']} play{'' if bal['held'] + bal['gave'] == 1 else 's'} of this body")
    if load["thin"]:
        out.append(f"that his servos carry it, on {load['held'] + load['gave']}")
    fell = [f"{h['fell']} of {h['held'] + h['off'] + h['fell']} as body {h['body']} design {h['design']}" for h in r["plays"]
            if h["fell"] and h["fell"] >= h["held"] and (h["body"], h["design"]) != (P.BODY, P.MOVE_DESIGNS.get(r["move"]))]
    if fell and bal["says"] in (P.LimitSays.HELD, P.LimitSays.PROBE, P.LimitSays.NONE):
        out.append(f"he fell in it before, {', '.join(fell)}: no part of what is said of it")
    return out


def wrongly() -> list[dict[str, Any]]:
    """The recorded plays the other boots' evidence was wrong of, of those kept of data/."""
    from kilo.log import DEFAULT_DIR
    from kilo.logs import learning

    kept = learning.Kept.read((Path(DEFAULT_DIR) / learning.KEPT).read_text())
    return [{"boot": j.boot, "t_s": round(j.play["t_us"] / 1e6, 1), "move": j.play["move"], "body": kept.bodies[j.boot], "of": what,
             "says": j.says.name, "outcome": j.play["outcome"]}
            for what in ("loads", "balance") for j in judged(kept.of("PLAY_SHOWS"), kept.bodies, what) if j.wrong]


def main(args: Any) -> int:
    rows = table()
    wrong = wrongly()
    if args.json:
        print(json.dumps({"moves": rows, "wrongly": wrong}, indent=1))
        return 0
    print(f"body {P.BODY}: {P.BODIES[P.BODY]}\n(plays: held/off balance/fell; no credit from another body or design)")
    for r in rows:
        now, before = [], []
        for h in r["plays"]:
            here = h["body"] == P.BODY and h["design"] == P.MOVE_DESIGNS[r["move"]]
            text = f"{h['held']}/{h['off']}/{h['fell']}" + (f", up to {h['off_deg']:g} deg off the model" if h["off_deg"] else "") + ("" if not h["gave"] else f", legs gave way {h['gave']}")
            now.append(text) if here else before.append(f"body {h['body']} design {h['design']}: {text}")
        print(f"{r['move']:13s} {r['load_kgcm']:5.2f} kg cm  {_words(r)}; now {now[0] if now else 'none' if r['move'] in P.MOVE_DESIGNS else 'not counted'}"
              + (f"; before: {'; '.join(before)}" if before else ""))
        for c in _cautions(r):
            print(f"{'':13s} THIN: {c}")
    print(f"recorded plays the evidence of the other boots was wrong of (each body by its own): {len(wrong) or 'none'}")
    for w in wrong:
        print(f"  b{w['boot']} {w['t_s']} s {w['move']} (body {w['body']}): {w['outcome']}, and they said {w['says']} of his {'servos' if w['of'] == 'loads' else 'balance'}")
    return 0
