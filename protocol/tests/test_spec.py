"""The spec's files as one (protocol/py/kilo_spec.py) and what the generator makes of them (protocol/gen.py)."""
from __future__ import annotations

import copy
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
    assert "Real servo_tau_ms = (Real)71;" in (p / "c" / "kilo_model.h").read_text() and "MODEL_SERVO_TAU_MS = 71\n" in py.read_text()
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


def test_the_struct_holds_what_the_spec_and_the_macros_say(tmp_path):
    """kilo_model.h's fields are the spec's numbers, and what the board (gen.BOARD_MODEL) and the laptop's readers of
    recordings (gen.LAPTOP_LOOPS) have as macros of kilo_protocol.h is the same: compared by the compiler. The same
    table fills one in another precision (fill), and [built_in] has a reason for each it lists."""
    spec = gen.load_spec()
    out = ['#include "kilo_protocol.h"', '#include "kilo_model.h"', "constexpr kilo::Numbers<double> N;",
           "constexpr kilo::Numbers<float> F = [] { kilo::Numbers<float> f{}; f.loops.walk.fill(N.loops.walk); return f; }();",
           "static_assert(F.loops.walk.trot_swing_step_mm_s == 18.0f && F.loops.walk.hold_max_ticks == N.loops.walk.hold_max_ticks);"]

    def same(field, v, other=None):
        if isinstance(v, list):
            for i, x in enumerate(v):
                same(f"{field}[{i}]", x, other and f"{other}[{i}]")
        else:
            out.append(f"static_assert({field} == {other or repr(v).lower()}, \"{field}\");")

    held = {k: v for k, v in gen.numbers(spec).items() if k.split(".")[0] in gen.number_tables(spec)}
    for key, v in held.items():
        same("N." + ".".join(gen.c_ident(x) for x in key.split(".")), v)
    macros = {f"model.servo.{k.removeprefix('SERVO_').lower()}": f"KILO_MODEL_{k}" for k in gen.BOARD_MODEL}
    macros |= {f"loops.{t}.{k}": f"KILO_LOOP_{t}_{k}".upper() for t in gen.LAPTOP_LOOPS for k in spec["loops"][t]}
    for i, (key, macro) in enumerate(macros.items()):
        if isinstance(held[key], list):
            out.append(f"constexpr double m{i}[] = {macro}_INIT;")
        same("N." + key, held[key], f"m{i}" if isinstance(held[key], list) else macro)
    assert len(out) > 1000 and all(gen.built_in(spec).values())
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


def test_a_built_in_number_is_one_there_is_and_no_number_is_left_without_a_way_in():
    spec = gen.load_spec()
    with pytest.raises(gen.SpecError, match="built_in: of no number: loops.nothing"):
        gen.built_in({**spec, "built_in": {**spec["built_in"], "loops.nothing": "x"}})
    with pytest.raises(gen.SpecError, match="no code can be given stages"):
        gen.built_in({**spec, "built_in": {k: v for k, v in spec["built_in"].items() if k != "stages"}})
    with pytest.raises(gen.SpecError, match="on_the_laptop: of no chosen number: loops.eyes.level"):
        gen.on_the_laptop({**spec, "on_the_laptop": {"loops.eyes.level": "x"}})


def test_the_board_says_all_that_its_program_takes_from_the_spec():
    """KILO_BOARD_SPEC is of every name of kilo_protocol.h the board's code uses, so a posture, a limit or a zero that
    moves makes another board; and of what the messages do not say it is of no name but those, so a number only the mind
    reads does not."""
    spec = gen.load_spec()
    defined = lambda c: set(re.findall(r"#define (KILO_\w+)", c)) | set(re.findall(r"(?m)^ +(KILO_\w+) = ", c))
    body = [p for p in (PROTOCOL.parent / "body").rglob("*") if p.suffix in (".cpp", ".h", ".ino") and "test" not in p.parts and "proto" not in p.parts]
    used = {n for p in body for n in re.findall(r"\bKILO_\w+", p.read_text())}
    assert len(used) > 100
    beside = {"KILO_PROTO_MAJOR", "KILO_PROTO_MINOR", "KILO_BOARD_SPEC"}  # (HELLO's own)
    assert used & defined(gen.gen_c(spec)) - defined(gen.board_part(spec)) == beside
    frames = {n for p in (PROTOCOL / "c").glob("*.c") for n in re.findall(r"\bKILO_\w+", p.read_text())}  # (the board's build has them)
    link = {f"KILO_{k.upper()}": k for k in spec["link"]}
    assert {link[n] for n in link.keys() - used - frames} == gen.LINK_NOT_THE_BOARDS
    tables: list[str] = []
    gen.gen_c_board(spec, tables.append)
    in_a_table = re.compile(r"KILO_(JOINT_\w+_(LO|HI)|POSTURE_ROW_\w+)")  # (each row's own; the board takes the table)
    assert not {n for n in defined("\n".join(tables)) - used if not in_a_table.fullmatch(n)}

    message = lambda s, name: next(m for m in s["messages"] if m["name"] == name)  # noqa: E731
    was = gen.board_spec(spec)
    for change, moves in ((lambda s: s["postures"][0]["angles"].__setitem__(7, -31), True), (lambda s: s["postures"][0].update(roll_deg=1.5), True),
                          (lambda s: s["joints"][0].update(hi=119), True), (lambda s: s["model"]["servo"]["czp"].__setitem__(8, 110), True),
                          (lambda s: message(s, "SET_STREAM").update(kind="goal"), True), (lambda s: message(s, "HELLO_REQ").pop("query"), True),
                          (lambda s: message(s, "SET_HEAD").pop("epoch"), True), (lambda s: s["link"].update(dedup_window_ms=501), True),
                          *((lambda s, k=k: s["link"].update({k: s["link"][k] + 1}), False) for k in gen.LINK_NOT_THE_BOARDS),
                          (lambda s: s["head"].update(max_deg=44), False), (lambda s: message(s, "HELLO_REQ").update(doc="other words"), False),
                          (lambda s: s["fall"].update(deg=74), True), (lambda s: s["loops"]["walk"].update(gate_deg=99), False),
                          (lambda s: s["flags"]["turn_flags"].update(NEW=7), False), (lambda s: s["enums"]["key_reason"].update(NEW=99), False),
                          (lambda s: s["designs"].update(pee=99), False), (lambda s: s["postures"][0].update(roll_deg=0.5), False)):
        other = copy.deepcopy(spec)
        change(other)
        assert (gen.board_spec(other) != was) == moves
