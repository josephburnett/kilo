"""How much of the model is measured: every number of the spec by where it is from (protocol/standing.toml, and
[model.about] and [sources.*.says] beside the numbers themselves).

    python -m kilo.numbers               a line a table: how many of its numbers are measured, learned, given, chosen ...;
                                         then what each chosen one waits for: a run of the floor-run plan (data/plan.toml)
                                         that gives it, one that records what would give it, the laptop, or no planned run
    python -m kilo.numbers CHOSEN        the numbers of that word, each with what would measure it
    python -m kilo.numbers loops.walk    the numbers of that table
    python -m kilo.numbers item 75       the numbers an item of docs/known-gaps-worklist.md is about
"""

from __future__ import annotations

import functools
import re
import sys
from collections import Counter

from kilo.log import DEFAULT_DIR
from kilo.logs import plan
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

WORDS = tuple(P.STANDINGS)


def table_of(key: str) -> str:
    """The table a number is told under: loops.walk, model.head, params."""
    parts = key.split(".")
    return ".".join(parts[:2]) if parts[0] in ("loops", "model", "sources") and len(parts) > 2 else parts[0]


def items(key: str) -> list[int]:
    """The worklist's items a number's standing names."""
    return [int(n) for n in re.findall(r"\(item (\d+)\)", P.STANDING[key][1])]


def counts() -> dict[str, Counter[str]]:
    """Each table's numbers by their word."""
    out: dict[str, Counter[str]] = {}
    for key, (word, _) in P.STANDING.items():
        out.setdefault(table_of(key), Counter())[word] += 1
    return out


# What a chosen number waits for, in the order they are asked.
WAITS = {"set": "a planned run gives them", "laptop": "what the recordings hold (or made-up runs) gives them, on the laptop",
         "recorded": "a planned run records what would give them; the score that works them out is not written",
         "none": "no planned run measures them"}


@functools.cache
def rows() -> tuple[plan.Row, ...]:
    return tuple(plan.read(DEFAULT_DIR))


def waits_for(key: str) -> tuple[str, list[str]]:
    """A chosen number's word of WAITS, and the plan's rows that give or record it."""
    gives = [r.name for r in rows() if kilo_spec.named(key, r.sets)]
    records = [r.name for r in rows() if kilo_spec.named(key, r.records)]
    word = "set" if gives else "laptop" if any(kilo_spec.named(key, [k]) for k in P.ON_THE_LAPTOP) else "recorded" if records else "none"
    return word, gives or records


def chosen() -> dict[str, dict[str, list[str]]]:
    """The chosen numbers by what they wait for, then by the kind of run (or what the laptop goes over; for one nothing is
    planned for, what its standing says would measure it)."""
    out: dict[str, dict[str, list[str]]] = {w: {} for w in WAITS}
    for key, (word, text) in P.STANDING.items():
        if word == "CHOSEN":
            wait, names = waits_for(key)
            how = (", ".join(names) if wait in ("set", "recorded") else
                   next(v for k, v in P.ON_THE_LAPTOP.items() if kilo_spec.named(key, [k])) if wait == "laptop" else
                   text.split("to measure it: ")[-1].split("; evidence: ")[0])
            out[wait].setdefault(how, []).append(key)
    return out


def _short(keys: list[str]) -> str:
    """Keys by their table: "loops.walk (49)"; the few of a table by name."""
    tables: dict[str, list[str]] = {}
    for k in keys:
        tables.setdefault(table_of(k), []).append(k)
    return ", ".join(f"{t} ({len(ks)})" if len(ks) > 4 else ", ".join(ks) for t, ks in tables.items())


def waiting() -> str:
    of = chosen()
    L = []
    for word, what in WAITS.items():
        L += [f"{sum(map(len, of[word].values()))} chosen: {what}" + (":" if of[word] else "")]
        L += [f"  {how}: {_short(keys)}" for how, keys in of[word].items()] + [""]
    return "\n".join(L)


def summary() -> str:
    tables = counts()
    total = sum(tables.values(), Counter())
    n = sum(total.values())
    L = [f"{'':<22}" + "".join(f"{w.lower():>10}" for w in WORDS)]
    L += [f"{t:<22}" + "".join(f"{c[w] or '':>10}" for w in WORDS) for t, c in [*tables.items(), ("all", total)]]
    L += ["", f"{total['MEASURED'] + total['LEARNED']} of {n} numbers are measured or learned from him; {total['CHOSEN']} are chosen and "
              "wait for a measurement.", ""]
    return "\n".join(L + [f"{w.lower():<9} {what}" for w, what in P.STANDINGS.items()] + ["", waiting()])


def listed(keys: list[str]) -> str:
    def plan_says(k: str) -> str:
        if P.STANDING[k][0] != "CHOSEN":
            return ""
        wait, names = waits_for(k)
        return f" [plan: {', '.join(names)}]" if names else "" if wait == "laptop" else " [no planned run measures it]"
    return "\n".join(f"{k:<40} {P.STANDING[k][0]}: {P.STANDING[k][1]}{plan_says(k)}" for k in keys)


def main(argv: list[str]) -> int:
    if not argv:
        print(summary())
        return 0
    if argv[0] == "item" and len(argv) == 2 and argv[1].isdigit():
        keys = [k for k in P.STANDING if int(argv[1]) in items(k)]
    else:
        keys = [k for k, (word, _) in P.STANDING.items() if word == argv[0] or k == argv[0] or k.startswith(argv[0] + ".")]
    if not keys:
        print(f"no number of {' '.join(argv)}: a table, one of {', '.join(WORDS)}, or item N", file=sys.stderr)
        return 1
    print(listed(keys))
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
