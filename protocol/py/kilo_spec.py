"""The spec: the link and the one model of Kilo, held in the files below and loaded here as one.

Each file has one kind of thing and one owner, which its head says: ``wire.toml`` what goes over a wire or onto
the card, ``model.toml`` the model of Kilo kept by hand, ``learned.toml`` the part of it his recordings teach
(the only one a tool writes), ``streams.toml`` the streams and the stages, ``standing.toml`` where each number is from. A table may have numbers in two files
([model.travel]: how he turns is learned, the guard's stop is chosen); a key may not: ``load`` refuses it.

This is the only reader of the files: the generator (protocol/gen.py) and the laptop's tools call ``load``.
Standard library only.
"""
from __future__ import annotations

import fnmatch
import math
import tomllib
from collections.abc import Iterable
from pathlib import Path
from typing import Any

DIR = Path(__file__).resolve().parents[1]
FILES = ("wire.toml", "model.toml", "learned.toml", "streams.toml", "standing.toml")
LEARNED = DIR / "learned.toml"


class SpecError(ValueError):
    """What is wrong with the spec, naming the key."""


def paths() -> list[Path]:
    """The spec's files."""
    return [DIR / name for name in FILES]


def merge(into: dict[str, Any], add: dict[str, Any], owner: dict[str, str], name: str, prefix: str = "") -> None:
    """``add``, the file ``name``'s, into ``into``: tables join, a key that is there already is refused."""
    for k, v in add.items():
        key = prefix + k
        if isinstance(v, dict) and isinstance(into.get(k), dict):
            merge(into[k], v, owner, name, key + ".")
        elif k in into:
            raise SpecError(f"{key} is in {name} and in {_owner(owner, key)}: one file defines it")
        else:
            into[k] = {} if isinstance(v, dict) else v
            owner[key] = name
            if isinstance(v, dict):
                merge(into[k], v, owner, name, key + ".")


def _owner(owner: dict[str, str], key: str) -> str:
    return owner.get(key) or next(f for k, f in owner.items() if k.startswith(key + "."))


def in_learned(key: str) -> bool:
    """learned.toml has the key ("model.travel.walk_yaw_dps")."""
    at: Any = tomllib.loads(LEARNED.read_text())
    for k in key.split("."):
        if not isinstance(at, dict) or k not in at:
            return False
        at = at[k]
    return True


def named(number: str, patterns: Iterable[str]) -> bool:
    """Whether a list of numbers names this one: whole, by its table, or with * for a part of a name (a learning stage's
    `sets`, a row of data/plan.toml)."""
    return any(fnmatch.fnmatchcase(number, p) or fnmatch.fnmatchcase(number, p + ".*") for p in patterns)


def load(learned: str | None = None) -> dict[str, Any]:
    """The whole spec, unvalidated (protocol/gen.py validates it). ``learned``: this text in place of
    learned.toml's, as a tool is about to write it."""
    return join({p.name: learned if learned is not None and p == LEARNED else p.read_text() for p in paths()})


def join(texts: dict[str, str]) -> dict[str, Any]:
    """The spec whose files are these: name -> text."""
    spec: dict[str, Any] = {}
    owner: dict[str, str] = {}
    for name, text in texts.items():
        try:
            merge(spec, tomllib.loads(text), owner, name)
        except tomllib.TOMLDecodeError as e:
            raise SpecError(f"{name}: {e}") from None
    within_travel(spec)
    return spec


def within_travel(spec: dict[str, Any]) -> None:
    """[[postures]] that say ``legs = "level"``: both legs of a pair, front or hind, go no further than the servo of either
    does ([model.servo] czp, pulse_us: kernel/mind/planner/model.cpp reach()), a whole degree inside it, so that he is level in it."""
    servo = spec.get("model", {}).get("servo", {})
    driven = [j["id"] for j in spec.get("joints", ()) if j["driven"]]
    ends = [(us - servo["b_us"]) * 1000 / servo["a2p_x1000"] for us in servo["pulse_us"]] if servo else []
    for p in spec.get("postures", ()):
        if p.get("legs") != "level":
            continue
        for a, b in ((3, 4), (5, 6), (7, 8), (9, 10)):  # (canonical order: the shoulders LF RF, RB LB, the knees the same)
            spans = [sorted((e - servo["czp"][j]) * servo["dir"][j] for e in ends) for j in (driven[a], driven[b])]
            lo, hi = math.ceil(max(s[0] for s in spans)), math.floor(min(s[1] for s in spans))
            for k in (a, b):
                p["angles"][k] = min(hi, max(lo, p["angles"][k]))


def goes_by(patterns: Iterable[str], numbers: Iterable[str]) -> set[str]:
    """Of these numbers those a learning stage's `goes_by` names: one after a ! takes away what is named before it."""
    out: set[str] = set()
    for p in patterns:
        of = {n for n in numbers if named(n, [p.removeprefix("!")])}
        out = out - of if p.startswith("!") else out | of
    return out


NUMBERS = ("params", "postures", "joints", "gait", "balance", "fall", "reflex", "head", "alive", "loops", "designs", "board_battery", "board_imu",
           "battery", "sources", "model", "bodies", "limits")   # the tables of the model's numbers


def flat(spec: dict[str, Any]) -> dict[str, Any]:
    """Every number of the spec by its path ("loops.walk.gate_deg", "postures.sit.pitch_deg"): what a learning stage's `numbers`
    names. A list is one; what is said of a number (about, says) is none."""
    out: dict[str, Any] = {}

    def walk(d: dict[str, Any], at: str) -> None:
        for k, v in d.items():
            if k in ("about", "says"):
                continue
            if isinstance(v, list) and v and all(isinstance(r, dict) and "name" in r for r in v):
                v = {str(r["name"]).lower(): r for r in v}
            if isinstance(v, dict):
                walk(v, f"{at}{k}.")
            else:
                out[at + k] = v
    walk({t: spec[t] for t in NUMBERS}, "")
    return out
