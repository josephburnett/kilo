"""The trick library, stored as JSON in tricks/library/.

The first-version tricks (§5) are generated from legacy/InstinctNybble.h by
`python -m kilo.tricks.import_legacy`; the authored ones (AUTHORED) by
their design module (`python -m kilo.tricks.alive_set`; the rear-up is the engine's, kernel/mind/engine/rear.h). The files are
committed; edit the importer or the design module, not the JSON.
"""

from __future__ import annotations

from pathlib import Path

from .model import Trick

LIBRARY_DIR = Path(__file__).resolve().parent / "library"

# Kilo name -> legacy array name in legacy/InstinctNybble.h, in §5 order.
FIRST_VERSION = {
    # basics
    "sit": "sit",
    "rest": "rest",
    "stand": "up",
    "stretch": "str",
    "balance": "balance",
    # social (the rest of the original's tricks are the movement engine's, made from its own file:
    # kernel/mind/engine/skill.h, docs/tricks.md)
    "wash_face": "wsf",
    "pee": "pee",
}
LEGACY_ALIASES = {legacy: name for name, legacy in FIRST_VERSION.items()}

# The original's tricks the movement engine plays (not files here: the mind makes them from
# legacy/InstinctNybble.h, kernel/mind/engine/skill_table.cpp, docs/tricks.md): Kilo name -> token, in
# that table's order (mind/tests/test_tricks.py holds the two equal).
ENGINE_SKILLS = {
    "angry": "ang", "boxing": "bx", "cheers": "chr", "check_around": "ck", "come_here": "cmh", "dig": "dg",
    "high_five": "fiv", "good_boy": "gdb", "handstand": "hds", "hug": "hg", "hi": "hi", "handshake": "hsk",
    "hands_up": "hu", "kick": "kc", "nod": "nd", "play_dead": "pd", "push_up": "pu", "scratch": "scrh",
    "sniff": "snf", "table": "tbl", "wave_head": "wh", "butt_up": "buttUp",
}

# Tricks written for Kilo: name -> the module that generates the JSON.
AUTHORED = {
    # the random mode's tricks (the remote's A5), from and back to SIT and STAND: legacy skills with
    # the moves there and back (kilo.tricks.alive_set.SET; alive_set.names() is this order); the stretch,
    # the pee and, standing, the face wash are the movement engine's, not files (alive_set.ENGINE)
    **{f"alive_{t}_{b}": "kilo.tricks.alive_set"
       for t in ("wash_face", "sniff", "check_around") for b in ("sit", "stand")
       if (t, b) != ("wash_face", "stand")},
}


def path_for(name: str) -> Path:
    return LIBRARY_DIR / f"{name}.json"


def resolve(name: str) -> str:
    """Kilo name for `name`, which may also be a legacy token (`up`, `wsf`)."""
    if name in FIRST_VERSION or name in AUTHORED:
        return name
    if name in LEGACY_ALIASES:
        return LEGACY_ALIASES[name]
    raise KeyError(f"no trick {name!r} in the library")


def legacy_name(name: str) -> str:
    """The legacy token of a library trick ("" for an authored one)."""
    return FIRST_VERSION.get(resolve(name), "")


def load(name: str) -> Trick:
    return Trick.from_json(path_for(resolve(name)).read_text())


def names() -> list[str]:
    """Every trick: the first version (§5 order), then the authored ones."""
    return list(FIRST_VERSION) + list(AUTHORED)


def load_all() -> dict[str, Trick]:
    return {n: load(n) for n in names()}
