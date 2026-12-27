"""What Kilo has been shown to do: the evidence the mind's limits rest on (kernel/mind/limits/limits.h), from the
recordings.

A limit that refuses a move is not typed: it is what the recorded plays show.

- **Load** ([limits] load_held, load_gave): each play's keys, as they went to the board, are put to the one predictor,
  which says how long each group of leg servos (enum servo_group) carried more than each of [model.servo]
  load_levels_kgcm. A play that ran to its end with him where the model said shows that every group HOLDS its curve.
  A play in which his nose stayed under the model's while the hind legs carried him (learn.held_or_sagged) shows that
  the group that carried the most GAVE under its curve, counted up to the stop. A play that rolled off or was stopped
  says nothing of the servos. Plays with the same curve are one row, with how many they are.
- **Balance** ([limits.balance]): per move, of its design now, how often it ended with him on his feet, how often the
  watch stopped it as off balance, and how often he went over.

A play counts as today's model sees it: when the model changes, so do the curves. ``python -m kilo.logs refresh``
writes both from the whole folder every time, so a limit can move either way; nothing else does.
"""

from __future__ import annotations

import re
from collections.abc import Iterable
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from kilo import engine
from kilo.protocol import kilo_protocol as P

GROUPS = tuple(P.ServoGroup)
_TABLES = re.compile(r"^\[limits\]\n.*?^\[limits\.balance\]\n(?:[a-z][a-z0-9_]* = .*\n)*", re.M | re.S)


@dataclass
class Load:
    """Plays that asked the same of a group of servos."""
    move: str
    group: P.ServoGroup
    past_s: tuple[float, ...]
    boots: list[int] = field(default_factory=list)


@dataclass
class Balance:
    design: int
    held: int = 0
    off: int = 0
    fell: int = 0
    boots: list[int] = field(default_factory=list)


@dataclass
class Evidence:
    held: list[Load] = field(default_factory=list)
    gave: list[Load] = field(default_factory=list)
    balance: dict[str, Balance] = field(default_factory=dict)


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
    if learn.held_or_sagged(fact) == "sagged":
        end = p.event.watch_stop_us or p.event.stop_us or p.end_us or p.t_us
        c = curve(*keys(s, p, (end - p.t_us) / 1e6), body)
        g = max(GROUPS, key=lambda g: c[g][::-1])  # the one with the most time at the heaviest level reached
        _add(ev.gave, p.name, g, c[g], fact.boot)
    elif fact.outcome == "held":
        c = curve(*keys(s, p, None), body)
        for g in GROUPS:
            _add(ev.held, p.name, g, c[g], fact.boot)


def evidence(paths: list[str | Path], body: Any = None) -> Evidence:
    """All of it, from the recordings in ``paths``, by the model ``body`` (default the one built in)."""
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
            _loads(ev, s, p, fact, body)
            design = P.MOVE_DESIGNS.get(p.name)
            if design is not None and p.event.design == design and fact.outcome in ("held", "off balance", "fell"):
                b = ev.balance.setdefault(p.name, Balance(design))
                b.held += fact.outcome == "held"
                b.off += fact.outcome == "off balance"
                b.fell += fact.outcome == "fell"
                b.boots.append(fact.boot)
    for rows in (ev.held, ev.gave):
        rows.sort(key=lambda r: (r.group, r.past_s, r.move))
    ev.balance = dict(sorted(ev.balance.items()))
    return ev


# ---- learned.toml ------------------------------------------------------------------------------

def text(ev: Evidence) -> str:
    out = ["[limits]"]
    for name, rows in (("load_held", ev.held), ("load_gave", ev.gave)):
        out.append(f"{name} = [")
        out += [f'  {{ move = "{r.move}", group = "{r.group.name}", plays = {len(r.boots)}, first_boot = {min(r.boots)}, '
                f"last_boot = {max(r.boots)}, past_s = [{', '.join(f'{x:.2f}' for x in r.past_s)}] }}," for r in rows]
        out.append("]")
    out += ["", "[limits.balance]"]
    out += [f"{name} = {{ design = {b.design}, held = {b.held}, off = {b.off}, fell = {b.fell}, "
            f"first_boot = {min(b.boots)}, last_boot = {max(b.boots)} }}" for name, b in ev.balance.items()]
    return "\n".join(out) + "\n"


def with_evidence(learned: str, ev: Evidence) -> str:
    """learned.toml with its [limits] replaced by this evidence."""
    m = _TABLES.search(learned)
    if m is None:
        raise ValueError("no [limits] followed by [limits.balance] in learned.toml")
    return learned[:m.start()] + text(ev) + learned[m.end():]
