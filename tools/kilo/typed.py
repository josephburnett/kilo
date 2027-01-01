"""The numbers still typed in the code: every literal of the mind (kernel/mind) and of the laptop's tools (tools/kilo) that
decides something, held against the list of those that may stay (protocol/typed.toml), so that a number about Kilo cannot come
back beside the model unnoticed (tools/tests/test_numbers.py runs it).

    python -m kilo.typed            what is typed and not listed, and what is listed and gone
    python -m kilo.typed --all      every literal found, with its line
    python -m kilo.typed --owed     the literals on the list that are about Kilo all the same and wait to be moved (item 343)
    python -m kilo.typed --write    the list made anew: what is gone taken off, what is new put under no reason (""), which fails
                                    until someone writes why it may stay typed

What it finds: a literal compared with (``x > 12``; a whole number up to 4 is taken for a count of legs or axes), one assigned,
a named constant's or a default's (``kWait = 6000``, ``int level = 4``; not 0 or 1), and one with a fraction anywhere (``* 0.9``).
What it does not: a whole number handed to a call or worked with (``ticks(20)``, ``x * 3``), or one in a table written out
(``{37, 70}``); those are read in review. Hexadecimal numbers are bits and codes, powers of ten from 1e6 up and from 1e-6 down mean "none" and
"nearly".
"""

from __future__ import annotations

import ast
import json
import re
import sys
import tomllib
from collections.abc import Iterator
from pathlib import Path

from kilo.protocol.kilo_spec import DIR

LIST = DIR / "typed.toml"
ROOT = DIR.parent
NUM = r"(?<![\w.])(?:\d+\.\d*(?:[eE][-+]?\d+)?|\d+[eE][-+]?\d+|\.\d+|\d+)[uUlLfF]*(?![\w.])"
_SIGN = r"\s*\(*(?:\([\w:]+\)\s*)?-?\s*"
COMPARED = re.compile(r"(?:<=|>=|==|!=|(?<![<>-])<(?!<)|(?<![->])>(?!>))" + _SIGN + f"({NUM})")
GIVEN = re.compile(r"(?<![=<>!+*/|&^-])=" + _SIGN + f"({NUM})" + r"\s*[;,)}/*+]")
ANY = re.compile(f"({NUM})")
_TEXT = re.compile(r'"(?:\\.|[^"\\\n])*"|\'(?:\\.|[^\'\\\n])*\'')
_BLOCK = re.compile(r"/\*.*?\*/", re.S)


def _value(text: str) -> float:
    return float(re.sub(r"[uUlLfF]+$", "", text))


def _counts(v: float, compared: bool, power: bool = False) -> bool:
    """Whether a literal is one to ask about. ``power``: written as one of ten (1e9)."""
    if v == 0 or v == 1 or power and abs(v) >= 1e6 or 0 < abs(v) <= 1e-6:
        return False
    return not (compared and v == int(v) and v <= 4)


def in_cpp(text: str) -> Iterator[tuple[int, float]]:
    """(line, value) of each."""
    text = _BLOCK.sub(lambda m: re.sub(r"[^\n]", " ", m[0]), text)
    for n, line in enumerate(text.split("\n"), 1):
        line = _TEXT.sub('""', line).split("//")[0]
        if line.lstrip().startswith("#include"):
            continue
        at: dict[int, float] = {}
        for rx, compared in ((COMPARED, True), (GIVEN, False)):
            at |= {m.start(1): v for m in rx.finditer(line) if _counts(v := _value(m[1]), compared, "e" in m[1])}
        at |= {m.start(1): v for m in ANY.finditer(line) if (v := _value(m[1])) != int(v) and _counts(v, False, "e" in m[1])}
        yield from ((n, v) for _, v in sorted(at.items()))


def in_python(text: str) -> Iterator[tuple[int, float]]:
    found: dict[tuple[int, int], float] = {}

    def number(e: ast.AST | None) -> list[ast.Constant]:
        if isinstance(e, ast.UnaryOp):
            e = e.operand
        if isinstance(e, (ast.Tuple, ast.List)):
            return [x for y in e.elts for x in number(y)]
        return [e] if isinstance(e, ast.Constant) and type(e.value) in (int, float) else []

    def add(es: list[ast.Constant], compared: bool) -> None:
        for e in es:
            if _counts(float(e.value), compared, isinstance(e.value, float)):
                found[e.lineno, e.col_offset] = float(e.value)

    for node in ast.walk(ast.parse(text)):
        if isinstance(node, ast.Compare):
            add([x for c in (node.left, *node.comparators) for x in number(c)], True)
        elif isinstance(node, (ast.Assign, ast.AnnAssign)):
            add(number(node.value), False)
        elif isinstance(node, ast.arguments):
            add([x for d in (*node.defaults, *node.kw_defaults) for x in number(d)], False)
        elif isinstance(node, ast.Constant) and isinstance(node.value, float) and node.value != int(node.value):
            add([node], False)
    yield from ((line, v) for (line, _), v in sorted(found.items()))


def files() -> Iterator[str]:
    for folder, kinds in (("kernel/mind", (".cpp", ".h")), ("tools/kilo", (".py",))):
        for p in sorted((ROOT / folder).rglob("*")):
            if p.suffix in kinds:
                yield str(p.relative_to(ROOT))


Reasons = dict[str, list[float]]  # of one file: why, and the literals it is the reason of (OWED: about Kilo all the same)
OWED, NONE_YET = "owed", ""


def listed() -> dict[str, Reasons]:
    return tomllib.loads(LIST.read_text())


def found() -> dict[str, list[tuple[int, float]]]:
    out = {}
    for path in files():
        text = (ROOT / path).read_text()
        if of := list(in_python(text) if path.endswith(".py") else in_cpp(text)):
            out[path] = of
    return out


def _held(of: list[tuple[int, float]], reasons: Reasons) -> tuple[Reasons, list[tuple[int, float]], list[float]]:
    """The literals of a file under their reasons; those with none; what the list has and the file does not."""
    left = [(why, float(v)) for why, vs in reasons.items() if why != NONE_YET for v in vs]
    kept: Reasons = {why: [] for why in reasons if why != NONE_YET}
    new = []
    for line, v in of:
        why = next((w for w, x in left if x == v), None)
        if why is None:
            new.append((line, v))
        else:
            left.remove((why, v))
            kept[why].append(v)
    return kept, new, [v for _, v in left]


def differences(have: dict[str, list[tuple[int, float]]], table: dict[str, Reasons]) -> list[str]:
    """What is typed and has no reason on the list (with its line), and what is listed and not there."""
    out = []
    for path in sorted(set(have) | set(table)):
        _, new, gone = _held(have.get(path, []), table.get(path, {}))
        out += [f"{path}:{line}: {v:g} is typed here: a number about Kilo belongs in protocol/model.toml, another in "
                "protocol/typed.toml under a reason of its own" for line, v in new]
        out += [f"{path}: {v:g} is on the list in protocol/typed.toml and not in the file any more" for v in gone]
    return out


def written(have: dict[str, list[tuple[int, float]]], table: dict[str, Reasons], head: str) -> str:
    def value(v: float) -> str:
        return str(int(v)) if v == int(v) and abs(v) < 1e15 else repr(v)

    out = [head.rstrip("\n")]
    for path in sorted(have):
        kept, new, _ = _held(have[path], table.get(path, {}))
        if new:
            kept[NONE_YET] = [v for _, v in new]
        out += ["", f'["{path}"]']
        out += [f"{why if why == OWED else json.dumps(why)} = [{', '.join(value(v) for v in sorted(vs))}]" for why, vs in kept.items() if vs]
    return "\n".join(out) + "\n"


def main(argv: list[str]) -> int:
    table = listed()
    have = found()
    if argv == ["--all"]:
        for path, of in have.items():
            lines = (ROOT / path).read_text().split("\n")
            for line, v in of:
                print(f"{path}:{line}: {v:g}: {lines[line - 1].strip()[:140]}")
        return 0
    if argv == ["--owed"]:
        owed = {k: r[OWED] for k, r in table.items() if OWED in r}
        print("\n".join(f"{k}: {', '.join(f'{v:g}' for v in of)}" for k, of in owed.items()))
        print(f"{sum(map(len, owed.values()))} numbers about Kilo still typed, in {len(owed)} files")
        return 0
    if argv == ["--write"]:
        text = LIST.read_text()
        LIST.write_text(written(have, table, text[:text.index('\n["')] if '\n["' in text else text))
        return 0
    lines = differences(have, table)
    print("\n".join(lines) if lines else f"{sum(map(len, have.values()))} literals in {len(have)} files, each on the list")
    return bool(lines)


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
