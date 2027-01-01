"""The C++ headers read as the description of the libraries: their structs and calls are declared there, once,
and the laptop lays out its structs and types its calls from the declarations themselves.

It reads the plain part of the language those headers keep to: ``constexpr int NAME = N;``, a struct's data
members (arrays, several of one type, a struct inside a struct, initialisers; its functions and statics are
passed over) and the functions inside ``extern "C" { }``.

Nothing here is trusted on its word: the libraries' build runs this file (``layout()``) and compiles what it
says of every struct against the headers (kernel/host/Makefile), so a member misread or missed does not build.
"""

from __future__ import annotations

import ctypes as C
import re
import sys
from pathlib import Path

REPO = Path(__file__).resolve().parents[3]
CORE = "kernel/host/core/core.h"
RECORDING = "kernel/host/core/recording.h"
LEARN = "kernel/host/core/learn.h"
CROSS = "kernel/host/core/cross.h"
TRACKS = "kernel/host/core/tracks.h"
ATLAS = "kernel/host/core/atlas.h"
BOARD = "body/test/virtual_board.h"
BOARD_MAIN = "kernel/host/core/board_main.h"
# where each struct the laptop has is declared: header -> the structs (None: all of them)
HEADERS = {CORE: None, "kernel/mind/planner/model.h": ("Mass", "BodyModel"), "kernel/mind/record/reader.h": ("Item", "Block"),
           RECORDING: None, LEARN: None, CROSS: None, TRACKS: None, ATLAS: None}
NUMBERS = "protocol/c/kilo_model.h"  # the spec's numbers (Numbers<real>), whose groups the model has as members
SCALARS = {"float": C.c_float, "double": C.c_double, "char": C.c_char, "bool": C.c_bool, "int": C.c_int,
           "int8_t": C.c_int8, "uint8_t": C.c_uint8, "int16_t": C.c_int16, "uint16_t": C.c_uint16,
           "int32_t": C.c_int32, "uint32_t": C.c_uint32, "int64_t": C.c_int64, "uint64_t": C.c_uint64}


def _split(text: str, at: str) -> list[str]:
    """``text`` cut at ``at`` outside any bracket."""
    out, depth, start = [], 0, 0
    for i, ch in enumerate(text):
        depth += (ch in "([{") - (ch in ")]}")
        if ch == at and depth == 0:
            out.append(text[start:i])
            start = i + 1
    return out + [text[start:]]


def _block(text: str, i: int) -> int:
    """The index past the brace that closes the one at ``i``."""
    depth = 0
    for j in range(i, len(text)):
        depth += (text[j] == "{") - (text[j] == "}")
        if depth == 0:
            return j + 1
    raise ValueError("a brace is not closed")


class Header:
    """One header's constants, structs and calls. ``real``: what the model's number type is (float on the Pi,
    double in the laptop's own build of the same source)."""

    def __init__(self, path: str, real: type = C.c_float, base: "Header | None" = None):
        text = (REPO / path).read_text()
        text = re.sub(r"/\*.*?\*/", "", re.sub(r"//[^\n]*", "", text), flags=re.S)
        self.text = re.sub(r"^\s*#[^\n]*(?:\\\n[^\n]*)*", "", text, flags=re.M)
        self.types: dict[str, type] = dict(base.types if base else SCALARS, real=real, Real=real)
        self.numbers: dict[str, int] = dict(base.numbers) if base else {}
        for name, value in re.findall(r"^constexpr (?:int|size_t) (\w+) = ([^;]+);", self.text, re.M):
            v = self._number(value)
            if v is not None:
                self.numbers[name] = v
        self.structs: dict[str, type[C.Structure]] = {}
        for m in re.finditer(r"^struct (\w+) \{", self.text, re.M):
            body = self.text[m.end():_block(self.text, m.end() - 1) - 1]
            if (s := self._struct(m[1], body)) is not None:
                self.structs[m[1]] = self.types[m[1]] = s

    def _number(self, text: str) -> int | None:
        text = re.sub(r"\b[A-Za-z_]\w*\b", lambda m: str(self.numbers.get(m[0], m[0])), text)
        return int(eval(text)) if re.fullmatch(r"[\d\s()+*-]+", text) else None  # (digits and signs only)

    def _struct(self, name: str, body: str) -> type[C.Structure] | None:
        """The struct as ctypes has it (None: one of its members is not plain data)."""
        out, i = [], 0
        while (m := re.compile(r"\s*([^;{]*)([;{]|$)").match(body, i)) and i < len(body):
            said, i = m[1].strip(), m.end()
            if m[2] == "{" and (inner := re.fullmatch(r"struct (\w+)", said)):
                j = _block(body, m.end() - 1)
                kind = self._struct(f"{name}::{inner[1]}", body[m.end():j - 1])
                end = body.index(";", j)
                i = end + 1
                if kind is None:
                    return None
                self.types[inner[1]] = self.types[f"{name}::{inner[1]}"] = kind
                out += [(n.strip(), kind) for n in body[j:end].split(",") if n.strip()]
                continue
            if m[2] == "{":
                i = _block(body, m.end() - 1)
                if "=" not in said:  # a function's body
                    continue
                said, i = said + body[m.end() - 1:i], body.index(";", i) + 1
            if not said or said.startswith(("static ", "explicit ", "using ")) or "(" in said.split("=")[0]:
                continue
            t, _, rest = said.partition(" ")
            if t == "const" and rest.startswith("char* "):
                t, rest = "const char*", rest[6:]
            kind = C.c_char_p if t == "const char*" else self.types.get(t.replace("<real>", ""))
            if kind is None:
                return None
            for one in _split(rest, ","):
                d = re.fullmatch(r"\s*(\w+)((?:\[[^\]]+\])*)\s*", one.split("=")[0])
                if d is None:
                    return None
                shape = [self._number(n) for n in re.findall(r"\[([^\]]+)\]", d[2])]
                if None in shape:
                    return None
                k = kind
                for n in reversed(shape):
                    k = k * n
                out.append((d[1], k))
        return type(name, (C.Structure,), {"_fields_": out}) if out else None

    def calls(self) -> dict[str, tuple[type | None, list]]:
        """The functions in ``extern "C" { }``: name -> (what it returns, what it takes). A pointer is an
        address, text excepted."""
        out: dict[str, tuple[type | None, list]] = {}
        for m in re.finditer(r'extern "C" \{', self.text):
            body = self.text[m.end():_block(self.text, m.end() - 1) - 1]
            for said in _split(body, ";"):
                f = re.fullmatch(r"\s*([\w\s:*]+?)\s*(\w+)\((.*)\)\s*", said, re.S)
                if f and not f[1].startswith("typedef"):
                    args = [] if f[3].strip() in ("", "void") else _split(f[3], ",")
                    out[f[2]] = (self._passed(f[1] + " "), [self._passed(a.strip()) for a in args])
        return out

    def _passed(self, said: str) -> type | None:
        if "(" in said or "*" in said or "[" in said:
            return C.c_char_p if re.match(r"const char\*[^*]*$", said) else C.c_void_p
        t = said.split()[0]
        return None if t == "void" else self.types[t] if t in SCALARS or t == "real" else C.c_void_p


def headers(real: type) -> list[Header]:
    """The core library's, with the model's numbers as ``real``."""
    out: list[Header] = []
    for path, names in HEADERS.items():
        h = Header(path, real, out[-1] if out else Header(NUMBERS, real))
        if names:
            h.structs = {n: h.structs[n] for n in names}
        out.append(h)
    return out


def layout(paths: dict[str, list[Header]]) -> str:
    """C++ that compiles only if every struct is as read here: its size, and each member's type and place.
    ``paths``: a condition of the preprocessor -> the headers read as they are under it."""
    L = ["// Written by tools/kilo/core/header.py: what the laptop read of the headers, checked by the compiler."]
    for when, hs in paths.items():
        L += [f"#if {when}", "#include <stddef.h>", "#include <type_traits>"]
        names = {t: n for n, t in SCALARS.items() if n != "int"} | {C.c_char_p: "const char*"}

        def said(s: str, kind: type[C.Structure], at: str = "", base: int = 0) -> None:
            for f, t in kind._fields_:
                place, member = base + getattr(kind, f).offset, f"{at}{f}"
                if issubclass(t, C.Structure):
                    said(s, t, member + ".", place)
                    continue
                one = t
                while hasattr(one, "_length_") and issubclass(one, C.Array):
                    one = one._type_
                d = f"decltype((({s}*)nullptr)->{member})"
                L.append(f"static_assert(offsetof({s}, {member}) == {place} && sizeof({d}) == {C.sizeof(t)} && "
                         f"std::is_same_v<std::remove_all_extents_t<{d}>, {names[one]}>);")

        for h in hs:
            for s, kind in h.structs.items():
                L.append(f"static_assert(sizeof({s}) == {C.sizeof(kind)});")
                said(s, kind)
        L.append("#endif")
    return "\n".join(L) + "\n"


if __name__ == "__main__":  # the build's: python header.py core|board FILE
    if sys.argv[1] == "board":
        made = '#include "virtual_board.h"\n' + layout({"1": [Header(BOARD)]})
    else:
        made = ('#include "core/core.h"\n#include "core/recording.h"\n#include "core/learn.h"\n#include "core/cross.h"\n#include "core/tracks.h"\n#include "core/atlas.h"\n#include "engine/solve.h"\nusing namespace kilo::planner;\n'
                "#ifndef KILO_PLANNER_DOUBLE\nusing namespace kilo::engine;\nusing namespace kilo::recording;\n#endif\n"
                + layout({"defined(KILO_PLANNER_DOUBLE)": headers(C.c_double)[:2],
                          "!defined(KILO_PLANNER_DOUBLE)": headers(C.c_float)}))
    out = Path(sys.argv[2])
    if not out.exists() or out.read_text() != made:
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(made)
