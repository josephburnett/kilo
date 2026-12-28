"""One model: every number that describes
Kilo's body is in protocol/model.toml and learned.toml and reaches code through the generated
bindings and kilo.planner.model.BodyModel.

- no body number is typed again in code;
- every part of the mind that plans on a body reads this one, with no numbers
  of its own that disagree with it;
- the body's fixed-point IK (body/src/core/ik.cpp) and BodyModel.ik are the
  same leg.
"""

from __future__ import annotations

import ctypes
import functools
import itertools
import math
import re
import sys
from dataclasses import replace
from pathlib import Path

import pytest

from kilo import core, engine
from kilo.planner import model as PM
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
from kilo.tricks import dynamics as D

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "protocol"))
import gen  # noqa: E402  protocol/gen.py

REPO = Path(__file__).resolve().parents[2]
M = BodyModel()


def code(path: str) -> str:
    """A source file without its comments and docstrings' prose is too much to ask of a regex:
    the patterns below are assignments and calls, which prose does not contain."""
    return (REPO / path).read_text()


# ---- (a) no body number typed outside the spec again ----------------------------------------------
# file -> patterns that must not come back (each a hand-typed copy of a model number)
TYPED_AGAIN = {
    "mind/kilo/tricks/dynamics.py": [r"(com_d[xyz]|sag|lag_ms|tau_ms|mu)\w*: float = -?\d", r"^STAND = \{", r"^SIT = \{"],
    "kernel/mind/engine/gait.h": [r"kFit\w+", r"(com_x_mm|com_h_mm|extra_ms) = \(?\w*\)?\d"],
    "kernel/mind/engine/gait.cpp": [r"(com_x_mm|com_h_mm|extra_ms) = \(?\w*\)?\d", r"Pendulum\{\(?\w*\)?\d"],
    "kernel/mind/guard/guard.h": [r"kSensorHeightMm = \d", r"kFloorTiltDeg = \d", r"kReact\w* = \d"],
}


@pytest.mark.parametrize("path", sorted(TYPED_AGAIN))
def test_no_body_number_is_typed_again(path):
    text = code(path)
    for pat in TYPED_AGAIN[path]:
        m = re.search(pat, text, re.M)
        assert m is None, f"{path}: {m.group(0)!r}: a body number belongs in protocol/model.toml [model]"


# The kernel's, the core library's and the laptop's own sources (not the generated bindings, not third-party code).
SOURCE_DIRS = ("kernel/mind", "kernel/src", "kernel/host/core", "mind/kilo")


def sources() -> list[Path]:
    skip = {"third_party", "proto", "protocol", "__pycache__"}
    return sorted(p for d in SOURCE_DIRS for p in (REPO / d).rglob("*")
                  if p.suffix in (".cpp", ".h", ".py") and not skip & set(p.relative_to(REPO).parts))


_NUM = r"\s*-?\d+(?:\.\d+)?\s*"
JOINT_LITERAL = re.compile(r"[\{\[\(]" + ",".join([_NUM] * P.JOINT_COUNT) + r"[\}\]\)]")

# Every literal of JOINT_COUNT numbers in the sources, by file: none of them is a pose of the body. A new
# one fails until it is either read from the spec or listed here with why it is not a copy.
JOINT_LITERALS_ALLOWED = {
    # the wire order of the driven joints and the mirror's map: indices, not angles
    "kernel/mind/tricks/model.cpp": 2,
    # the small moves' shapes: each joint's share of a move (-100..100), not a pose
    "kernel/mind/behaviour/alive.cpp": 15,
    # the original firmware's get-up and the slow kick, as the recordings played them
    "mind/kilo/tricks/righting.py": 6,
    # the rear-up study's start: NOT the spec's STAND (the knees' signs differ); see the worklist
    "mind/kilo/measure/hold.py": 1,
}


def test_no_pose_is_typed_again():
    """A joint array typed in the sources is a pose kept beside the spec's [[postures]] (or a copy of
    one): read it from the generated table instead."""
    poses = {tuple(float(v) for v in a) for a in P.POSTURE_ANGLES.values()}
    found: dict[str, int] = {}
    for p in sources():
        rel = str(p.relative_to(REPO))
        for m in JOINT_LITERAL.finditer(p.read_text()):
            vals = tuple(float(v) for v in re.findall(r"-?\d+(?:\.\d+)?", m.group(0)))
            assert vals not in poses, f"{rel}: {m.group(0)}: a copy of a spec posture"
            found[rel] = found.get(rel, 0) + 1
    assert found == JOINT_LITERALS_ALLOWED


GENERIC_WORDS = {"mm", "deg", "min", "max", "ms", "at", "frac", "dps", "kg", "cm", "per", "hz", "the", "of", "and", "s2"}


def _words(name: str) -> set[str]:
    name = re.sub(r"([a-z0-9])([A-Z])", r"\1_\2", name).lower()
    return {w for w in re.split(r"[_.]+", name) if len(w) >= 3 and w not in GENERIC_WORDS}


@functools.cache
def _by_value() -> dict[float, list[tuple[str, str]]]:
    """The [model] numbers: value -> (table, key) of each that has it."""
    spec = kilo_spec.load()["model"]
    by_value: dict[float, list[tuple[str, str]]] = {}
    for k, v in spec.items():
        for table, key, x in ([(k, kk, vv) for kk, vv in v.items()] if isinstance(v, dict) else [("", k, v)]):
            if table != "about" and isinstance(x, (int, float)) and not isinstance(x, bool):
                by_value.setdefault(float(x), []).append((table, key))
    return by_value


def typed_model_numbers(text: str, python: bool) -> list[tuple[str, str, str]]:
    """Named constants (C++ k-names and fields, Python names and dataclass fields) whose value is a
    [model] number and whose name says it is that number: (name, value, model key)."""
    by_value = _by_value()
    num = r"\(?(?:\(\w+\))?\s*(-?\d+(?:\.\d+)?)[fF]?\)?"
    if python:
        rx = re.compile(r"^\s*([A-Za-z_]\w*)\s*(?::\s*[\w\[\], |]+)?\s*=\s*" + num + r"\s*(?:#.*)?$", re.M)
    else:
        rx = re.compile(r"^\s*(?:static\s+)?(?:constexpr\s+|const\s+)?(?:double|float|real|int|u?int\d+_t)\s+(\w+)\s*=\s*"
                        + num + r"\s*[;,]", re.M)
    out = []
    for m in rx.finditer(text):
        v = float(m.group(2))
        if v in (0.0, 1.0, -1.0):
            continue
        weak = v == int(v) and (abs(v) <= 10 or v % 5 == 0)
        name = _words(m.group(1))
        for table, key in by_value.get(v, ()):
            own = _words(key)
            shared = name & (own | _words(table))
            if (own and 2 * len(name & own) >= len(own)) or len(shared) >= 2 or (shared and not weak):
                out.append((m.group(1), m.group(2), f"{table}.{key}" if table else key))
    return out


def test_no_model_number_is_typed_again():
    for p in sources():
        hits = typed_model_numbers(p.read_text(), p.suffix == ".py")
        assert not hits, f"{p.relative_to(REPO)}: {hits}: read the model it is given (BodyModel, ModelNumbers; P.MODEL_*)"


def test_every_loop_number_has_a_reader_and_says_what_it_is():
    """[loops.*]: each number's line in the spec says what it is, and something reads it: the mind as a field of the
    Numbers it is given (kilo_model.h), the laptop's readers of recordings (gen.LAPTOP_LOOPS) as a macro, in one place."""
    spec = code("protocol/model.toml")
    text = "\n".join(p.read_text() for p in sources() if p.suffix in (".cpp", ".h"))
    python = "\n".join(p.read_text() for p in sources() if p.suffix == ".py")
    for loop, numbers in kilo_spec.load()["loops"].items():
        table = spec.split(f"[loops.{loop}]\n", 1)[1].split("\n\n", 1)[0]
        for name, value in numbers.items():
            assert re.search(rf"^{name} = [^#]+# \S", table, re.M), f"loops.{loop}.{name}: no comment saying what it is"
            if loop in gen.LAPTOP_LOOPS:
                macro = f"KILO_LOOP_{loop}_{name}".upper() + ("_INIT" if isinstance(value, list) else "")
                n = len(re.findall(rf"\b{macro}\b", text)) or len(re.findall(rf"\bLOOP_{loop}_{name}\b".upper().replace(r"\B", r"\b"), python))
                assert n == 1, f"{macro}: read in {n} places"
            else:
                assert re.search(rf"(?:\.|->|::){name}\b", text) or f"LOOP_{loop}_{name}".upper() in python, f"loops.{loop}.{name}: nothing reads it"


def test_the_mind_reads_no_number_as_a_macro():
    """Every number reaches the mind by one way, the generated struct (kilo_model.h ModelNumbers, planner/model.h
    BodyModel), so that a replay, a fit or a study can change it. What has macros is the board's and the laptop's readers'."""
    macro = re.compile(r"\bKILO_(?:MODEL|BALANCE|FALL|ALIVE|LOOP(?!_FLAGS)|GAIT|REFLEX|BOARD_BATTERY|BOARD_IMU)_[A-Z]\w*")
    readers = {str(p.relative_to(REPO)): set(macro.findall(p.read_text())) for p in (REPO / "kernel/mind").rglob("*.[ch]*")
               if p.suffix in (".h", ".cpp") and "proto" not in p.parts}
    laptop = tuple(f"KILO_LOOP_{t.upper()}_" for t in gen.LAPTOP_LOOPS)
    assert not {f: m for f, ms in readers.items() if (m := {x for x in ms if not x.startswith(laptop)})}
    header = (REPO / "protocol/c/kilo_protocol.h").read_text()
    made = set(re.findall(r"^#define (KILO_LOOP_\w+)", header, re.M))
    assert {m for m in made if not m.startswith((*laptop, "KILO_LOOP_FLAGS_"))} == set()


def test_the_code_reads_the_specs_own_numbers_only_where_they_are_built_in():
    """kSpec, the numbers as built, in the mind and in the library: only a number [built_in] says cannot be given, or a whole
    table as the default of what is given it. The rest come with the body or the numbers handed in."""
    for p in sources():
        if p.suffix in (".cpp", ".h"):
            for path in re.findall(r"(?<!sizeof )\bkSpec\.([a-z_][\w.]*)", re.sub(r"//.*", "", p.read_text())):
                table = any(k.startswith(path + ".") for k in P.STANDING) and path not in P.STANDING
                assert table or any(kilo_spec.named(path, [k]) for k in P.BUILT_IN), f"{p.relative_to(REPO)}: kSpec.{path}"


def test_every_number_is_either_given_to_the_code_or_built_in():
    """A number of the model is read off what the code is given (kilo_model.h, the body) and can be set for a replay, or is on
    [built_in] with why; never both."""
    code_ = "\n".join(re.sub(r"//.*", "", p.read_text()) for p in sources() if p.suffix in (".cpp", ".h")
                      and p.name != "learn_waits.cpp")  # (which holds each wait against the recordings, the board's too)
    given = re.sub(r"\bkSpec\.[\w.]+", "", code_)
    for key in P.STANDING:
        parts = key.split(".")
        if any(kilo_spec.named(key, [k]) for k in P.BUILT_IN):
            at = parts[1:] if parts[0] == "loops" else parts
            assert len(at) < 2 or not re.search(r"\bn\." + ("loops\\." if parts[0] == "loops" else "") + r"\.".join(map(re.escape, at)) + r"\b", given), \
                f"{key}: on [built_in], and read off the numbers given"
        else:
            assert re.search(rf"(?:\.|->|::){parts[-1]}\b", given), f"{key}: nothing is given it, and [built_in] does not say why"


# Where the rates decide that he is still, and where the distance sensor is filtered: nowhere else, the trick
# dynamics included (which hands the body's bound on).
STILLNESS, RANGE = ("kernel/mind/perception/stillness.cpp", "kernel/mind/perception/stillness.h",
                    "kernel/mind/planner/model.h", "kernel/mind/planner/model.cpp", "kernel/mind/sim/dynamics.cpp"), "kernel/mind/perception/range.cpp"
RATES_JUDGED = re.compile(r"rate_(?:pitch|roll|yaw)\)?\s*(?:<|>)|abs\(\w+\.rate_\w+\)|(?i:still_?(?:dps|a16))")
DISTANCE_READ = re.compile(r"\b[mt]\w*\.dist_mm\b")


def test_still_and_near_are_worked_out_in_one_place():
    """The gyro's rates are compared with a bound in the stillness percept alone (the bound of "at rest" comes
    to it through the body model), and the distance sensor's reading is taken by the range alone: a fit over a recording
    runs it (learn/wall.h, learn/lag.h)."""
    mind = {str(p.relative_to(REPO)): p.read_text() for p in (REPO / "kernel/mind").rglob("*.[ch]*")
            if p.suffix in (".h", ".cpp") and "proto" not in p.parts and "third_party" not in p.parts}
    assert "kernel/mind/sim/dynamics.cpp" in mind
    judged = {f for f, t in mind.items() if RATES_JUDGED.search(re.sub(r"//.*", "", t))}
    assert judged == set(STILLNESS)
    assert {f for f, t in mind.items() if DISTANCE_READ.search(t)} == {RANGE}
    assert mind[RANGE].count("m.dist_mm") == 1 and "Range::filter" in mind[RANGE]


def test_the_scan_finds_a_copy():
    """The scan above sees the copies it is for (each was once in the code)."""
    cpp = ("constexpr double kSensorHeightMm = 80;\nconstexpr int kPopLinkMs = 30;\n"
           "constexpr real kRearShankMm = 5;\nconstexpr double kDecelWalkMmS2 = 400;\n"
           "constexpr real kPopOnBackPitch = -179.4, kPopOnBackRoll = 176.8;\n")
    assert [h[0] for h in typed_model_numbers(cpp, False)] == [
        "kSensorHeightMm", "kPopLinkMs", "kRearShankMm", "kDecelWalkMmS2", "kPopOnBackPitch"]
    py = "lag_ms: float = 50\ntail_len: float = 94.0\nSTILL_YAW_DPS = 3.0\nHEAD_PAN_DEG = 45\n"
    assert [h[0] for h in typed_model_numbers(py, True)] == ["lag_ms", "tail_len"]
    for copy in ("bool quiet = fabs(degrees(b.x)) < still_dps;", "constexpr real kStillDps = 2;", "t.rate_roll < 40"):
        assert RATES_JUDGED.search(copy), copy
    stand = "const int8_t kStand[11] = {0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30};"
    m = JOINT_LITERAL.search(stand)
    assert m and tuple(float(v) for v in re.findall(r"-?\d+", m.group(0))[:]) in {
        tuple(float(v) for v in a) for a in P.POSTURE_ANGLES.values()}


def test_the_moved_numbers_are_the_models():
    """The numbers the guard, the get-up and the rear-up read from the spec, by name, into the one body
    (planner/model.h BodyModel, state/kilo.h Body), which they are given."""
    body = code("kernel/mind/planner/model.cpp")
    for name in ("n.model.travel.walk_stop_decel_mm_s2", "n.model.servo.link_ms", "n.model.lying.on_back_pitch_deg",
                 "n.model.moves.rear_shank_mm", "n.balance.max_corr_deg", "n.fall.still_dps", "n.loops.walk"):
        assert name in body
    assert "m.stop.walk_decel_mm_s2" in code("kernel/mind/guard/guard.cpp")
    assert "m.link_ms" in code("kernel/mind/engine/pop.cpp") and "m.on_back_pitch_deg" in code("kernel/mind/engine/pop.h")
    assert "m.rear_shank_mm" in code("kernel/mind/engine/rear.cpp")
    alive = code("kernel/mind/behaviour/alive.cpp")
    assert "kPostureRows[KILO_POSTURE_ROW_SIT]" in alive and "kPostureRows[KILO_POSTURE_ROW_STAND]" in alive


def test_the_consumers_read_the_model():
    # the dynamics are done on the model itself: nothing of its own but the friction it reads from it
    assert D.NOMINAL.body == M and D.NOMINAL.mu == M.contact.foot_mu and not (D.NOMINAL.mu_at or D.NOMINAL.offsets)
    assert M.czp == tuple(P.MODEL_SERVO_CZP)
    # the trot's pendulum: the model's own centre of mass and trot_rock_extra_ms
    tip = engine.trot_tip_deg(8, 144.0, 20.0)
    assert tip != engine.trot_tip_deg(8, 144.0, 20.0, replace(M, com_dx_mm=M.com_dx_mm + 2))
    assert tip != engine.trot_tip_deg(8, 144.0, 20.0, replace(M, trot_rock_extra_ms=M.trot_rock_extra_ms + 20))
    assert "n.model.travel.trot_rock_extra_ms" in code("kernel/mind/planner/model.cpp")
    assert M.trot_rock_extra_ms == P.MODEL_TRAVEL_TROT_ROCK_EXTRA_MS
    # no part of the mind keeps numbers of its own beside the model
    assert "views" not in kilo_spec.load()["model"]
    assert not any(k.startswith("MODEL_VIEW") for k in dir(P))


def test_every_model_number_says_where_it_comes_from():
    for key, (what, unit, source) in P.MODEL_ABOUT.items():
        assert what and source, key


# ---- (b) the body's IK is the model's leg ----------------------------------------------------------
IK_TOL_DEG = 0.15     # the body's fixed point: 1/16 deg outputs, Q12 cosines (its own test allows 0.25 against
                      # its double reference, body/test/test_ik.cpp)
EDGE_MM = 0.75        # points this close to either model's reach are left out: the body's cap is 243/256 of
                      # L1 + L2 (90.0 mm), the model's 0.95 (90.25 mm)


def test_the_bodys_ik_is_the_models_leg():
    board, sh, kn = core.board(), ctypes.c_int(), ctypes.c_int()
    worst, where, n = 0.0, None, 0
    for leg, x, z in itertools.product(range(4), range(-92, 93, 2), range(-92, 93, 2)):
        d = math.hypot(x, z)
        if not (M.min_reach_mm + EDGE_MM < d < 90.0 - EDGE_MM):
            continue
        assert board.vb_ik(leg, x, z, ctypes.byref(sh), ctypes.byref(kn)), (leg, x, z)
        sh_a16, kn_a16 = sh.value, kn.value
        t1, t2 = M.ik(leg, x, z)
        sigma = 1 if PM.FRONT[leg] else -1
        # core/ik.h: OpenCat shoulder = -theta1, knee = -(theta2 - sigma 90)
        s, k = -math.degrees(t1), -(math.degrees(t2) - sigma * 90.0)
        e = max(abs(s - sh_a16 / 16.0), abs(k - kn_a16 / 16.0))
        n += 1
        if e > worst:
            worst, where = e, (leg, x, z, s, sh_a16 / 16.0, k, kn_a16 / 16.0)
    assert n > 5000
    assert worst <= IK_TOL_DEG, (worst, where)


def test_the_bodys_reach_cap_is_the_models_within_a_quarter_mm():
    full = M.l1_mm + M.l2_mm
    assert abs(P.MODEL_REACH_FRAC * full - (int(full * 4) * 243 // 256) / 4.0) <= 0.26


# ---- kilo model ------------------------------------------------------------------------------------
def test_model_show_says_where_every_number_comes_from():
    from kilo import cli_model

    text = cli_model.show()
    for key, (what, _, source) in P.MODEL_ABOUT.items():
        assert key.split(".")[-1] in text and what in text and source in text, key


def test_the_boards_loop_numbers_are_the_specs():
    """The board's loops (balance, fall reflex, the feed's settling, the battery's reading) take every number from
    the spec: none is typed in body/src/core, and no other place sets the balance's gain."""
    for f in ("balance.h", "reflex.h", "body.h", "stream.h", "stream.cpp", "battery.h", "battery.cpp"):
        typed = re.findall(r"^#define (\w*(?:SLEW|TICKS|SAMPLES|SETTLE_|SHARE|LIMP|ERR_RUN|BELOW|ABOVE|SLACK|_Q8|_DEG)\w*)"
                           r"\s+\(?-?\d", code(f"body/src/core/{f}"), re.M)
        assert not typed, (f, typed)
    assert "KILO_BALANCE_LOWPASS_SHIFT" in code("body/src/core/balance.cpp")
    for f in ("kernel/src/kernel.cpp", "kernel/mind/mind.cpp", "kernel/mind/remote/client.cpp"):
        assert not re.search(r"\w*[bB]alance_?[kK]p\w*\s*=\s*[\d.]", code(f)), f
