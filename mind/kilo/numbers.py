"""How much of the model is measured: every number of the spec by where it is from (protocol/standing.toml, and
[model.about] and [sources.*.says] beside the numbers themselves).

    python -m kilo.numbers               a line a table: how many of its numbers are measured, learned, given, chosen ...
    python -m kilo.numbers CHOSEN        the numbers of that word, each with what would measure it
    python -m kilo.numbers loops.walk    the numbers of that table
    python -m kilo.numbers item 75       the numbers an item of docs/known-gaps-worklist.md is about
"""

from __future__ import annotations

import re
import sys
from collections import Counter

from kilo.protocol import kilo_protocol as P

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


def summary() -> str:
    rows = counts()
    total = sum(rows.values(), Counter())
    n = sum(total.values())
    L = [f"{'':<22}" + "".join(f"{w.lower():>10}" for w in WORDS)]
    L += [f"{t:<22}" + "".join(f"{c[w] or '':>10}" for w in WORDS) for t, c in [*rows.items(), ("all", total)]]
    L += ["", f"{total['MEASURED'] + total['LEARNED']} of {n} numbers are measured or learned from him; {total['CHOSEN']} are chosen and "
              "wait for a measurement.", ""]
    return "\n".join(L + [f"{w.lower():<9} {what}" for w, what in P.STANDINGS.items()])


def listed(keys: list[str]) -> str:
    return "\n".join(f"{k:<40} {P.STANDING[k][0]}: {P.STANDING[k][1]}" for k in keys)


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
