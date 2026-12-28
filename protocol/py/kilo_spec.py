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
    return any(fnmatch.fnmatchcase(number, p) or number.startswith(p + ".") for p in patterns)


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
    return spec
