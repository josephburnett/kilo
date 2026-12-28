"""The spec's files as one (protocol/py/kilo_spec.py) and what the generator makes of them (protocol/gen.py)."""
from __future__ import annotations

import os
import re
import shutil
import subprocess
import sys
from pathlib import Path

import pytest

import gen
import kilo_spec

PROTOCOL = Path(__file__).resolve().parents[1]


def test_a_key_is_in_one_file_only():
    """No key is in two of the spec's files (load refuses it), at any depth, nor a table where another has a value."""
    kilo_spec.load()
    texts = {p.name: p.read_text() for p in kilo_spec.paths()}
    for first, second, key in (("[a]\nx = 1\n", "[a]\nx = 1\n", "a.x"), ("[a.b]\nx = 1\n", "[a]\nb = 2\n", "a.b"),
                               ("[[rows]]\nn = 1\n", "[[rows]]\nn = 2\n", "rows"), ("[a]\nb = 2\n", "[a.b]\nx = 1\n", "a.b")):
        with pytest.raises(kilo_spec.SpecError, match=rf"^{key} is in two.toml and in one.toml"):
            kilo_spec.join({"one.toml": first, "two.toml": second})
    learned = texts["learned.toml"].replace("[model.tail]\n", "[model.tail]\nlen_mm = 94.0\n", 1)
    with pytest.raises(kilo_spec.SpecError, match="model.tail.len_mm is in learned.toml and in model.toml"):
        kilo_spec.load(learned)


def test_nothing_generated_is_committed():
    names = [str(p.relative_to(PROTOCOL)) for p in gen.render()]
    r = subprocess.run(["git", "ls-files", "--", *names], cwd=PROTOCOL, capture_output=True, text=True)
    if r.returncode:
        pytest.skip("not a git checkout")
    assert r.stdout == ""


def copy_of(tmp_path):
    """The generator and its sources in a folder of their own, generated; and the generator there."""
    p = tmp_path / "protocol"
    shutil.copytree(PROTOCOL, p, ignore=shutil.ignore_patterns("build", "vectors", "__pycache__", "kilo_protocol.*",
                                                               "kilo_streams.*", "kilo_names.h", "kilo_model.h"))

    def run():
        r = subprocess.run([sys.executable, str(p / "gen.py")], capture_output=True, text=True)
        return r.returncode, r.stderr
    assert run()[0] == 0
    return p, run


def test_a_changed_source_reaches_the_outputs_and_an_unchanged_output_is_not_touched(tmp_path):
    p, run = copy_of(tmp_path)
    header, names, py = p / "c" / "kilo_protocol.h", p / "c" / "kilo_names.h", p / "py" / "kilo_protocol.py"
    assert run() == (0, "")
    os.utime(names, (1, 1))
    learned = p / "learned.toml"
    learned.write_text(learned.read_text().replace("servo_tau_ms = 70\n", "servo_tau_ms = 71\n"))
    assert run()[0] == 0
    assert "#define KILO_MODEL_SERVO_TAU_MS 71\n" in header.read_text() and "MODEL_SERVO_TAU_MS = 71\n" in py.read_text()
    assert names.stat().st_mtime == 1  # the same text: make rebuilds nothing for it
    # an output edited or gone is made again
    good = header.read_text()
    header.write_text(good + "// by hand\n")
    py.unlink()
    assert run()[0] == 0 and header.read_text() == good and py.exists()
    # a spec that does not hold together is refused, and the build that asked stops
    learned.write_text(learned.read_text().replace("servo_tau_ms = 71\n", ""))
    code, said = run()
    assert code == 1 and "model" in said and header.read_text() == good


def test_the_struct_holds_what_the_macros_say(tmp_path):
    """kilo_model.h's fields and kilo_protocol.h's macros are one set of numbers: every [model] and [loops] number
    that has a macro (those of gen.HANDED have none) compared by the compiler."""
    spec = gen.load_spec()
    flat = {"model": dict(gen.model_flat(spec["model"], gen.HANDED)), "loop": dict(gen.loops_flat(spec, gen.HANDED))}
    paths = {"model": {**{k.upper(): k for k in gen.MODEL_KEYS},
                       **{f"{t}_{k}".upper(): f"{t}.{k}" for t, ks in gen.MODEL_TABLES.items() for k in ks}},
             "loop": {f"{t}_{k}".upper(): f"{t}.{k}" for t, ks in spec["loops"].items() for k in ks}}
    out = ['#include "kilo_protocol.h"', '#include "kilo_model.h"', "constexpr kilo::Numbers<double> N;"]
    for kind, numbers in flat.items():
        root = "model" if kind == "model" else "loops"
        for name, v in numbers.items():
            field, macro = f"N.{root}.{paths[kind][name]}", f"KILO_{kind.upper()}_{name}"
            if isinstance(v, list):
                out.append(f"constexpr double {kind}_{name}[] = {macro}_INIT;")
                out += [f"static_assert({field}[{i}] == {kind}_{name}[{i}], \"{field}\");" for i in range(len(v))]
            else:
                out.append(f"static_assert({field} == {macro}, \"{field}\");")
    assert len(out) > 200
    # each() names every one of them by the spec's key, and hands the field itself
    out += ["struct Set { int n = 0; template <class T> constexpr void operator()(const char* k, T& v) {",
            "  ++n; if constexpr (sizeof(T) == sizeof(double) && !__is_same(T, int32_t[2])) set(k, v); }",
            "  constexpr void set(const char* k, double& v) { const char* w = \"model.travel.walk_yaw_dps\";",
            "    while (*k && *k == *w) { ++k; ++w; } if (*k == *w) v = 9; }",
            "  template <class T> constexpr void set(const char*, T&) {} };",
            "constexpr double moved() { kilo::Numbers<double> m{}; m.each(Set{}); return m.model.travel.walk_yaw_dps; }",
            'static_assert(moved() == 9, "each");']
    src = tmp_path / "same.cpp"
    src.write_text("\n".join(out) + "\n")
    r = subprocess.run([os.environ.get("CXX", "g++"), "-std=c++17", "-fsyntax-only", "-Wall", "-Wextra", "-Werror",
                        f"-I{PROTOCOL / 'c'}", str(src)], capture_output=True, text=True)
    assert r.returncode == 0, r.stderr[-3000:]


def test_every_number_says_where_it_is_from():
    """No number without a standing, no standing of nothing, no CHOSEN one without what would measure it and an item that
    is on the worklist, and none called LEARNED that no tool writes."""
    spec = gen.load_spec()
    said = gen.standings(spec)
    assert set(said) == set(gen.numbers(spec)) and len(said) > 800
    assert {w for w, _ in said.values()} == set(gen.STANDINGS)
    on_list = {int(n) for n in re.findall(r"^(\d+)\. \*\*", gen.WORKLIST.read_text(), re.M)}
    gone = {k: [int(n) for n in gen.ITEM.findall(text) if int(n) not in on_list] for k, (_, text) in said.items()}
    assert not {k: v for k, v in gone.items() if v}, "standings that name an item no longer on the worklist"
    for key, text, wrong in (("loops.walk", None, "loops.walk.gate_deg: a number without"),
                             ("loops.walk.gait_deg", "STYLE: x", "of no number: loops.walk.gait_deg"),
                             ("loops.walk", "GUESSED: x", "loops.walk.gate_deg: its standing begins"),
                             ("loops.walk", "CHOSEN: by hand", "loops.walk.gate_deg: a CHOSEN number names"),
                             ("loops.walk", "LEARNED: x", "loops.walk.gate_deg: LEARNED, and not in")):
        table = {k: v for k, v in spec["standing"].items() if k != key}
        with pytest.raises(gen.SpecError, match=wrong):
            gen.standings({**spec, "standing": table | ({} if text is None else {key: text})})
