"""What Kilo has been shown to do: the evidence the mind's limits rest on (kernel/mind/limits/limits.h), from the
recordings.

A limit that refuses a move is not typed: it is what the recorded plays show.

- **Load** ([limits] load_held, load_gave): each play's keys, as they went to the board, are put to the one predictor,
  which says how long each group of leg servos (enum servo_group) carried more than each of [model.servo]
  load_levels_kgcm. A play that ran to its end with him where the model said shows that every group HOLDS its curve.
  A play in which he did not rise by the watch's own rule (NOT_UP, kernel/mind/watch/stages.h; learn.legs) shows that
  the group that carried the most GAVE under its curve, counted up to that reading. A play stopped for anything else
  says nothing of the servos. Plays with the same curve are one row, with how many they are.
- **Balance** ([limits] plays): per move, body and design, how often it ended with him on his feet, how often the
  watch stopped it as off balance, how often he went over (kernel/host/core/falls.h), and how often his legs gave way.

Both are of the same plays, those of the body he has now ([[bodies]]; whose a recording is: record/reader.h body()).
What other bodies did, and other designs, stays in the plays table as history and gives no credit. Their servos' loads
are not in it: the one model is of his body now, and would put its weight on another's plays.

    python -m kilo.logs limits [--json]     each move, what it asks, what the evidence says of it now, and the history

A play counts as today's model sees it: when the model changes, so do the curves. ``python -m kilo.logs refresh``
writes both from the whole folder every time, so a limit can move either way; nothing else does.
"""

from __future__ import annotations

import json
import re
from collections.abc import Iterable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from kilo import engine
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
    boots: list[int] = field(default_factory=list)


@dataclass
class Evidence:
    held: list[Load] = field(default_factory=list)
    gave: list[Load] = field(default_factory=list)
    plays: dict[tuple[str, int, int], Plays] = field(default_factory=dict)  # (move, body, design)


def keys(s: Any, p: Any, to_s: float | None) -> tuple[list[tuple], str]:
    """The play's keyframes from its POSE keys, up to the one he was on the way to at ``to_s`` (None: all), and the
    posture it began in."""
    a = p.asked()
    base, at, out, poses = a.says["base_tick"], 0, [], {}
    for f in s.frames:
        if f.direction == "tx" and isinstance(f.msg, P.Pose) and p.t_us - 100_000 <= f.t_us <= (p.end_us or f.t_us) \
                and (f.msg.flags & 0x0F) == 0x0F:
            poses.setdefault(f.msg.tick, f.msg)
    for f in a.frames:
        if to_s is not None and at * P.TICK_MS / 1000 >= to_s:
            break
        k = poses[(base + f["first"]) & 0xFFFF]
        joints = [-128 if h == P.HEAD_NOT_HELD else round(h / 16) for h in k.head]
        joints += [round(x / 16) for x in (*k.leg[0::2], *k.leg[1::2])]
        out.append((f["first"] - at, f["last"] - f["first"], int(bool(k.flags & int(P.PoseFlags.EASE))), joints))
        at = f["last"]
    return out, P.Posture(a.says["start"]).name.lower()


def curve(frames: list[tuple], start: Any, body: Any = None) -> list[list[float]]:
    """The seconds each group carries more than each load level along the keyframes, by the one predictor (which takes
    a move of so many frames at most: a longer play in parts, each from where the last ended)."""
    total = [[0.0] * len(P.MODEL_SERVO_LOAD_LEVELS_KGCM) for _ in GROUPS]
    for i in range(0, len(frames), engine.MAX_FRAMES):
        part = frames[i:i + engine.MAX_FRAMES]
        q = engine.predict(part, start, body=body)
        total = [[a + b for a, b in zip(t, g)] for t, g in zip(total, q["past_s"])]
        start = [0 if x == -128 else x for x in part[-1][3]]
    return total


def _add(rows: list[Load], move: str, group: P.ServoGroup, past: Iterable[float], boot: int) -> None:
    past_s = tuple(round(x, 2) for x in past)
    if past_s[0] <= 0:
        return  # never past the first level
    row = next((r for r in rows if (r.move, r.group, r.past_s) == (move, group, past_s)), None)
    if row is None:
        rows.append(row := Load(move, group, past_s))
    row.boots.append(boot)


def _loads(ev: Evidence, s: Any, p: Any, fact: Any, body: Any) -> None:
    from kilo.logs import learn

    if p.get_up:
        # his keys go out by his own roll: the curve is the engine's, the side that asks less at each level
        if fact.outcome == "held" and p.event.design == P.MOVE_DESIGNS["pop"]:
            sides = [engine.pop(left, body=body)["load"]["past_s"] for left in (False, True)]
            for g in GROUPS:
                _add(ev.held, p.name, g, map(min, sides[0][g], sides[1][g]), fact.boot)
        return
    if not p.keys or not p.asked().frames:
        return
    legs = learn.legs(fact)
    if legs == "gave way":
        c = curve(*keys(s, p, fact.rule_s), body)
        g = max(GROUPS, key=lambda g: c[g][::-1])  # the one with the most time at the heaviest level reached
        _add(ev.gave, p.name, g, c[g], fact.boot)
    elif legs == "held":
        c = curve(*keys(s, p, None), body)
        for g in GROUPS:
            _add(ev.held, p.name, g, c[g], fact.boot)


def evidence(paths: list[str | Path], body: Any = None, of: int = P.BODY) -> Evidence:
    """All of it, from the recordings in ``paths``, by the model ``body`` (default the one built in); the loads: of the
    body ``of`` ([[bodies]]; default the one he has)."""
    from kilo.logs import battery, flight, learn, watch

    ev, seen = Evidence(), set()
    for path in battery.recordings(paths):
        try:
            s = flight.load(path)
        except (OSError, ValueError):
            continue  # (kilo.logs.battery reports what it cannot read)
        judged = [(p, watch.judged(p)) for p in watch.plays(s)]
        facts = {f.t_us: f for f in learn.plays_of(s, str(path), judged)}
        for p, _ in judged:
            fact = facts.get(p.t_us)
            if fact is None or fact.key in seen:
                continue
            seen.add(fact.key)
            whose = s.rec.says["body"]
            if whose == of:
                _loads(ev, s, p, fact, body)
            if p.name in P.MOVE_DESIGNS and fact.outcome in ("held", "off balance", "fell"):
                b = ev.plays.setdefault((p.name, whose, p.event.design), Plays())
                b.held += fact.outcome == "held"
                b.off += fact.outcome == "off balance"
                b.fell += fact.outcome == "fell"
                b.gave += learn.legs(fact) == "gave way"
                b.boots.append(fact.boot)
    for rows in (ev.held, ev.gave):
        rows.sort(key=lambda r: (r.group, r.past_s, r.move))
    ev.plays = dict(sorted(ev.plays.items()))
    return ev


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
            f"gave = {b.gave}, first_boot = {min(b.boots)}, last_boot = {max(b.boots)} }}," for (name, body, design), b in ev.plays.items()]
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
            out[name]["tips"] = 0  # (its maker checked its attitudes itself: tricks/player.cpp balance_check)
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


def main(args: Any) -> int:
    rows = table()
    if args.json:
        print(json.dumps(rows, indent=1))
        return 0
    print(f"body {P.BODY}: {P.BODIES[P.BODY]}\n(plays: held/stopped off balance/fell; no credit from another body or design)")
    for r in rows:
        now, before = [], []
        for h in r["plays"]:
            here = h["body"] == P.BODY and h["design"] == P.MOVE_DESIGNS[r["move"]]
            text = f"{h['held']}/{h['off']}/{h['fell']}" + ("" if not h["gave"] else f", legs gave way {h['gave']}")
            now.append(text) if here else before.append(f"body {h['body']} design {h['design']}: {text}")
        print(f"{r['move']:13s} {r['load_kgcm']:5.2f} kg cm  {_words(r)}; now {now[0] if now else 'none' if r['move'] in P.MOVE_DESIGNS else 'not counted'}"
              + (f"; before: {'; '.join(before)}" if before else ""))
    return 0
