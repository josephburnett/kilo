"""The numbers still typed in the code: every literal of the mind (kernel/mind) and of the laptop's tools (mind/kilo) that
decides something, held against the list of those that may stay (protocol/typed.toml), so that a number about Kilo cannot come
back beside the model unnoticed (mind/tests/test_numbers.py runs it).

    python -m kilo.typed            what is typed and not listed, and what is listed and gone
    python -m kilo.typed --all      every literal found, with its line
    python -m kilo.typed --owed     the literals on the list that are about Kilo all the same and wait to be moved (item 343)
    python -m kilo.typed --write    the list made anew: the reasons kept, a new file's to be written by hand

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
    for folder, kinds in (("kernel/mind", (".cpp", ".h")), ("mind/kilo", (".py",))):
        for p in sorted((ROOT / folder).rglob("*")):
            if p.suffix in kinds:
                yield str(p.relative_to(ROOT))


def listed() -> dict[str, dict[str, object]]:
    return tomllib.loads(LIST.read_text())


def left_out(path: str, table: dict[str, dict[str, object]]) -> bool:
    """A folder whose literals are none of Kilo's (``folder = true``)."""
    return any(r.get("folder") and path.startswith(k + "/") for k, r in table.items())


def found(table: dict[str, dict[str, object]]) -> dict[str, list[tuple[int, float]]]:
    out = {}
    for path in files():
        if not left_out(path, table):
            text = (ROOT / path).read_text()
            if of := list(in_python(text) if path.endswith(".py") else in_cpp(text)):
                out[path] = of
    return out


def _values(of: list[tuple[int, float]]) -> list[float]:
    return sorted(v for _, v in of)


def differences(have: dict[str, list[tuple[int, float]]], table: dict[str, dict[str, object]]) -> list[str]:
    """What is typed and not listed (with its line), and what is listed and not there."""
    out = []
    for path in sorted(set(have) | {k for k, r in table.items() if not r.get("folder")}):
        left = [float(v) for v in table.get(path, {}).get("values", [])]  # type: ignore[attr-defined]
        for line, v in have.get(path, []):
            if v in left:
                left.remove(v)
            else:
                out.append(f"{path}:{line}: {v:g} is typed here: a number about Kilo belongs in protocol/model.toml, another on "
                           "the list in protocol/typed.toml with why")
        out += [f"{path}: {v:g} is owed and not on its list of values" for v in table.get(path, {}).get("owed", [])  # type: ignore[attr-defined]
                if v not in table[path]["values"]]  # type: ignore[operator]
        out += [f"{path}: {v:g} is on the list in protocol/typed.toml and not in the file any more" for v in left]
    return out


def written(have: dict[str, list[tuple[int, float]]], table: dict[str, dict[str, object]], head: str) -> str:
    def value(v: float) -> str:
        return str(int(v)) if v == int(v) and abs(v) < 1e15 else repr(v)

    out = [head.rstrip("\n")]
    for path in sorted({k for k, r in table.items() if r.get("folder")} | set(have)):
        r = table.get(path, {})
        out += ["", f'["{path}"]', f"why = {json.dumps(r.get('why', ''))}"]
        if r.get("folder"):
            out.append("folder = true")
            continue
        out.append(f"values = [{', '.join(value(v) for v in _values(have[path]))}]")
        if owed := [v for v in r.get("owed", []) if float(v) in _values(have[path])]:  # type: ignore[attr-defined]
            out.append(f"owed = [{', '.join(value(float(v)) for v in owed)}]")
    return "\n".join(out) + "\n"


def main(argv: list[str]) -> int:
    table = listed()
    have = found(table)
    if argv == ["--all"]:
        for path, of in have.items():
            lines = (ROOT / path).read_text().split("\n")
            for line, v in of:
                print(f"{path}:{line}: {v:g}: {lines[line - 1].strip()[:140]}")
        return 0
    if argv == ["--owed"]:
        owed = {k: r["owed"] for k, r in table.items() if r.get("owed")}
        print("\n".join(f"{k}: {', '.join(f'{v:g}' for v in of)}" for k, of in owed.items()))  # type: ignore[attr-defined]
        print(f"{sum(map(len, owed.values()))} numbers about Kilo still typed, in {len(owed)} files")  # type: ignore[arg-type]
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
