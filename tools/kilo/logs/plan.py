"""``python -m kilo.logs plan [--all] [--json]``: what the model still lacks, as things to do with him: each measurement of
data/plan.toml in plain words, how long it takes, what for, and whether a recording has answered it.

A row says what a recording must hold to answer it (``answered``), over what the boots show (data/learned.json: the streams of
[learning], kilo.logs.learning), so nobody ticks one off: ``refresh`` says after every fetch which are answered now that were not
before. One with no such test waits for a number a person reads off a scale or a tape. ``holds`` is the stage that says what
kinds of records a boot has, which is what most first runs of new code are waited for.
"""

from __future__ import annotations

import json
import tomllib
from collections import Counter
from collections.abc import Iterator
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from kilo.logs.learning import KEPT, Kept
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
from kilo.protocol.kilo_streams import LEARNING

PLAN = "plan.toml"   # in the recordings folder
WITH = {"floor": "on the floor, with the remote", "charge": "on a full battery, off the charger", "camera": "with the camera connected",
        "tools": "with a scale, a tape, a meter or a film", "hand": "with a hand or a helper"}   # in the order they are printed
KEYS = {"items", "what", "do", "minutes", "with", "sets", "tool"}
MAY = {"records", "answered"}
TEST = {"of", "where", "n", "boots", "sum", "any_body", "from_format"}


def holds(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """BOOT_HOLDS of a boot, a stage of [learning] (kilo.logs.learning): the recording's format, how long it is, and how many
    records of each kind and frames of each of the board's messages it has; and how many samples of him still, by how he lay."""
    from kilo.logs import sources

    kinds, n = Counter(s.rec.items["kind"].tolist()), Counter(getattr(f.msg, "NAME", "?") for f in s.frames if f.direction == "rx")
    seconds = ((s.t_last_us or 0) - (s.t_first_us or 0)) / 1e6
    messages: dict[str, Any] = dict(sorted(n.items()))
    if seconds > 1:
        messages["IMU_RAW_a_second"] = round(n["IMU_RAW"] / seconds, 1)
    return [{"format": next((r["walk_format"] for r in s.records("START")), 0), "seconds": round(seconds),
             "records": {P.WalkRecord(k).name: v for k, v in sorted(kinds.items()) if k in set(P.WalkRecord) and k not in (P.WalkRecord.RX, P.WalkRecord.TX)},
             "messages": messages, "still": {x["lies"]: x["n"] for x in sources.gravities(s.rec)}}]


@dataclass
class Row:
    name: str
    items: list[int]
    what: str
    do: str
    minutes: int
    with_: str
    sets: list[str]
    tool: str
    answered: list[dict[str, Any]] = field(default_factory=list)
    records: list[str] = field(default_factory=list)

    def names(self, number: str, of: list[str]) -> bool:
        """Whether ``of`` (sets or records) names it: whole, by its table, or with * for a part of a name."""
        return kilo_spec.named(number, of)


def read(folder: Path) -> list[Row]:
    """The plan. ValueError: a row that is not whole, or asks for a stream nobody makes."""
    streams = {m for s in LEARNING.values() for m in s.makes}
    out = []
    for name, r in tomllib.loads((folder / PLAN).read_text(encoding="utf-8")).items():
        if set(r) - KEYS - MAY or KEYS - set(r) or r["with"] not in WITH:
            raise ValueError(f"plan: {name}: {', '.join(sorted(KEYS))}, and may have {', '.join(sorted(MAY))}; with is one of {', '.join(WITH)}")
        for t in r.get("answered", []):
            if set(t) - TEST or t.get("of", "").split(".")[0] not in streams:
                raise ValueError(f"plan: {name}: answered: {', '.join(sorted(TEST))}; of is a stream of [learning]")
        out.append(Row(name, r["items"], r["what"], r["do"], r["minutes"], r["with"], r["sets"], r["tool"], r.get("answered", []), r.get("records", [])))
    return out


# ---- whether the recordings answer one ------------------------------------------------------------------

def _field(row: dict[str, Any], path: str) -> Any:
    v: Any = row
    for part in path.split("."):
        v = v.get(part) if isinstance(v, dict) else None
    return v


def _is(value: Any, want: Any) -> bool:
    if isinstance(want, dict):
        return value is not None and want.get("least", value) <= value <= want.get("most", value)
    return bool(value == want)


def _rows(kept: Kept, of: str) -> Iterator[tuple[int, dict[str, Any]]]:
    """A stream's rows; "NAME.list": the rows of that list in each."""
    name, _, inner = of.partition(".")
    for boot, rows in kept.of(name).items():
        for r in rows:
            yield from ((boot, x) for x in r[inner]) if inner else [(boot, r)]


def shown(test: dict[str, Any], kept: Kept) -> bool:
    formats = {b: r[0]["format"] for b, r in kept.of("BOOT_HOLDS").items()}
    found = [(b, r) for b, r in _rows(kept, test["of"])
             if (test.get("any_body") or kept.bodies[b] == P.BODY) and formats.get(b, 0) >= test.get("from_format", 0)
             and all(_is(_field(r, k), v) for k, v in test.get("where", {}).items())]
    return (len(found) >= test.get("n", 1) and len({b for b, _ in found}) >= test.get("boots", 1)
            and all(sum(_field(r, k) or 0 for _, r in found) >= v for k, v in test.get("sum", {}).items()))


def answered(row: Row, kept: Kept) -> bool | None:
    """None: no recording can say it."""
    return all(shown(t, kept) for t in row.answered) if row.answered else None


def newly(folder: Path, before: str, now: str) -> list[str]:
    """The measurements the recordings answer now and did not before (both data/learned.json's text)."""
    a, b = (Kept.read(t or "{}") for t in (before, now))
    return [f"answered by a recording: {r.what} ({r.name}, worklist {', '.join(map(str, r.items))}): read it with {r.tool}"
            for r in read(folder) if answered(r, b) and not answered(r, a)] if (folder / PLAN).exists() else []


# ---- the command -----------------------------------------------------------------------------------------

def report(rows: list[Row], kept: Kept, every: bool = False) -> str:
    done = {r.name: answered(r, kept) for r in rows}
    out = []
    for with_, words in WITH.items():
        of = [r for r in rows if r.with_ == with_ and (every or not done[r.name])]
        if not of:
            continue
        out += [f"{words[0].upper()}{words[1:]} ({sum(r.minutes for r in of)} minutes in all):", ""]
        for r in of:
            state = " ANSWERED by a recording." if done[r.name] else " A recording will say when it is done." if r.answered else ""
            out += [f"- {r.do}", f"  It tells {r.what}. About {r.minutes} minutes.{state}",
                    f"  [{r.name}: worklist {', '.join(map(str, r.items))}; read by {r.tool}" + (f"; sets {', '.join(r.sets)}]" if r.sets else "]"), ""]
    n = sum(bool(v) for v in done.values())
    return "\n".join(out + [f"{len(rows) - n} of {len(rows)} measurements still to take" + (f"; {n} answered (--all shows them)" if n and not every else "")])


def main(args: Any) -> int:
    from kilo.log import DEFAULT_DIR

    folder = Path(DEFAULT_DIR)
    rows, kept = read(folder), Kept.read((folder / KEPT).read_text())
    if args.json:
        print(json.dumps([{**{("with" if k == "with_" else k): v for k, v in vars(r).items()}, "is_answered": answered(r, kept)} for r in rows], indent=1))
    else:
        print(report(rows, kept, args.all))
    return 0
