"""The code a learning stage is made with, piece by piece, each with its digest: what kilo.logs.learning holds a stage's kept rows
to, so that they are made again when any of it changed and not when something else did.

From the stage's call: the functions, classes and constants of ours it names, and those they name; the library's calls among
them with the C++ file each is written in, the headers that includes, and what those are the headers of. What a stage is
handed (a boot read: kilo.logs.flight) counts too.
"""

from __future__ import annotations

import ast
import functools
import hashlib
import re
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
_MIND, _CORE, _PY = REPO / "kernel" / "mind", REPO / "kernel" / "host" / "core", REPO / "tools"
Piece = tuple[Path, str]   # a file and a name at its top level; of a C++ file: ""


@functools.cache
def _calls() -> dict[str, Path]:
    """The library's calls: the file each is written in."""
    return {name: p for p in sorted(_CORE.glob("*.cpp")) for name in re.findall(r'^[\w "]+[\w*] \*?(k[lcr]d?_\w+)\(', p.read_text(), re.M)}


def _module(name: str) -> Path | None:
    at = _PY / name.replace(".", "/")
    return next((q for q in (at.with_suffix(".py"), at / "__init__.py") if q.is_file()), None) if name.split(".")[0] == "kilo" else None


def _imported(tree: ast.AST) -> dict[str, tuple[str, str]]:
    """What the imports in it bind: the name -> the module and the name there ("": the module)."""
    out = {}
    for n in ast.walk(tree):
        if isinstance(n, ast.ImportFrom) and n.module and not n.level:
            for x in n.names:
                out[x.asname or x.name] = (f"{n.module}.{x.name}", "") if _module(f"{n.module}.{x.name}") else (n.module, x.name)
        elif isinstance(n, ast.Import):
            for x in n.names:
                out[x.asname or x.name.split(".")[0]] = (x.name if x.asname else x.name.split(".")[0], "")
    return out


@functools.cache
def _read(p: Path) -> tuple[dict[str, list[tuple[str, ast.AST]]], dict[str, tuple[str, str]]]:
    """A Python file's pieces, by the name each defines, with their text; and what its imports bind."""
    text = p.read_text()
    tree, pieces = ast.parse(text), {}
    for n in tree.body:
        targets = n.targets if isinstance(n, ast.Assign) else [n.target] if isinstance(n, ast.AnnAssign) else []
        names = [n.name] if isinstance(n, (ast.FunctionDef, ast.ClassDef)) else [x.id for t in targets for x in ast.walk(t) if isinstance(x, ast.Name)]
        for name in names:
            pieces.setdefault(name, []).append((ast.get_source_segment(text, n) or "", n))
    return pieces, _imported(ast.Module(tree.body, []))


@functools.cache
def _uses(piece: Piece) -> frozenset[Piece]:
    p, name = piece
    out: set[Piece] = set()
    if p.suffix != ".py":
        for h in re.findall(r'^#include "([^"]+)"', p.read_text(), re.M):
            out |= {(q, "") for d in (_MIND, _CORE, p.parent) if (q := (d / h).resolve()).is_file()}
        return frozenset(out | {(q, "") for q in [p.with_suffix(".cpp")] if p.suffix == ".h" and q.is_file()})
    pieces, imported = _read(p)
    for _, tree in pieces.get(name, ()):
        bound = {**imported, **_imported(tree)}
        for n in ast.walk(tree):
            word = n.id if isinstance(n, ast.Name) else n.attr if isinstance(n, ast.Attribute) else n.value if isinstance(n, ast.Constant) else None
            if isinstance(word, str) and word in _calls():
                out.add((_calls()[word], ""))
            if isinstance(n, ast.Name) and n.id in pieces:
                out.add((p, n.id))
            elif isinstance(n, ast.Name) and n.id in bound and bound[n.id][1] and (q := _module(bound[n.id][0])):
                out.add((q, bound[n.id][1]))
            elif isinstance(n, ast.Attribute) and isinstance(n.value, ast.Name) and n.value.id in bound and (q := _module(bound[n.value.id][0])):
                out.add((q, n.attr) if not bound[n.value.id][1] else (q, bound[n.value.id][1]))
    return frozenset(out)


@functools.cache
def _text(piece: Piece) -> str:
    p, name = piece
    return p.read_text() if p.suffix != ".py" else "\n".join(text for text, _ in _read(p)[0].get(name, ()))


@functools.cache
def made_with(fn: str) -> dict[str, str]:
    """All the code a call under kilo.logs ("limits.shows") is made with: the file, a Python file's with the name in it, and its
    digest."""
    logs = _PY / "kilo" / "logs"
    seen: set[Piece] = set()
    todo: list[Piece] = [(logs / f"{fn.split('.')[0]}.py", fn.split(".")[1]), (logs / "flight.py", "joined"), (logs / "flight.py", "parse_blocks")]
    while todo:
        if (piece := todo.pop()) not in seen:
            seen.add(piece)
            todo += _uses(piece)
    return {" ".join(filter(None, (p.relative_to(REPO).as_posix(), name))): hashlib.sha1(text.encode()).hexdigest()
            for p, name in sorted(seen) if (text := _text((p, name)))}
