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

import functools
import math
import re
import shutil
import subprocess
import sys
from dataclasses import replace
from pathlib import Path

import pytest

from kilo.measure import script as measure_script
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


# The kernel's and the laptop's own sources (not the generated bindings, not third-party code).
SOURCE_DIRS = ("kernel/mind", "kernel/src", "mind/kilo")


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
    # the Python board's fake JOINTS for REST and SIT ("not the body's tables")
    "mind/kilo/vbody/sim.py": 2,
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
        assert not hits, f"{p.relative_to(REPO)}: {hits}: read the generated KILO_MODEL_* / P.MODEL_* instead"


def test_every_loop_number_has_one_reader_and_says_what_it_is():
    """[loops.*]: each number's line in the spec says what it is, and the kernel reads each in one place (its
    loop's own named constant; everything else reads that). One the kernel does not need is read in one place
    on the laptop. Those of a stage it reads from the numbers it is given, by name: they have no constant."""
    spec = code("protocol/model.toml")
    text = "\n".join(p.read_text() for p in sources() if p.suffix in (".cpp", ".h"))
    python = "\n".join(p.read_text() for p in sources() if p.suffix == ".py")
    for loop, numbers in kilo_spec.load()["loops"].items():
        table = spec.split(f"[loops.{loop}]\n", 1)[1].split("\n\n", 1)[0]
        for name, value in numbers.items():
            assert re.search(rf"^{name} = [^#]+# \S", table, re.M), f"loops.{loop}.{name}: no comment saying what it is"
            if loop in gen.STAGE_LOOPS and re.search(rf"\.{name}\b", text):
                continue
            macro = f"KILO_LOOP_{loop}_{name}".upper() + ("_INIT" if isinstance(value, list) else "")
            n = len(re.findall(rf"\b{macro}\b", text))
            if n == 0:
                macro = f"LOOP_{loop}_{name}".upper()
                n = len(re.findall(rf"\b{macro}\b", python))
            assert n == 1, f"{macro}: read in {n} places"


# Where the rates decide that he is still, and where the distance sensor is filtered: nowhere else, the trick
# dynamics included (which hands the body's bound on).
STILLNESS, RANGE = ("kernel/mind/perception/stillness.cpp", "kernel/mind/perception/stillness.h",
                    "kernel/mind/planner/model.h", "kernel/mind/sim/dynamics.cpp"), "kernel/mind/perception/range.cpp"
RATES_JUDGED = re.compile(r"rate_(?:pitch|roll|yaw)\)?\s*(?:<|>)|abs\(\w+\.rate_\w+\)|(?i:still_?(?:dps|a16))")
DISTANCE_READ = re.compile(r"\bt\w*\.dist_mm\b")


def test_still_and_near_are_worked_out_in_one_place():
    """The gyro's rates are compared with a bound in the stillness percept alone (the bound of "at rest" comes
    to it through the body model), and the distance sensor's reading goes into the range alone, by the state estimate."""
    mind = {str(p.relative_to(REPO)): p.read_text() for p in (REPO / "kernel/mind").rglob("*.[ch]*")
            if p.suffix in (".h", ".cpp") and "proto" not in p.parts and "third_party" not in p.parts}
    assert "kernel/mind/sim/dynamics.cpp" in mind
    judged = {f for f, t in mind.items() if RATES_JUDGED.search(re.sub(r"//.*", "", t))}
    assert judged == set(STILLNESS)
    assert [f for f, t in mind.items() if DISTANCE_READ.search(t)] == ["kernel/mind/state/sensed.cpp"]
    assert mind["kernel/mind/state/sensed.cpp"].count("t.dist_mm") == 1 and "Range::filter" in mind[RANGE]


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
    body = code("kernel/mind/planner/model.h")
    for name in ("KILO_MODEL_TRAVEL_WALK_STOP_DECEL_MM_S2", "KILO_MODEL_SERVO_LINK_MS",
                 "KILO_MODEL_LYING_ON_BACK_PITCH_DEG", "KILO_MODEL_MOVES_REAR_SHANK_MM", "KILO_BALANCE_MAX_CORR_DEG",
                 "KILO_FALL_STILL_DPS"):
        assert name in body
    assert "m.stop.walk_decel_mm_s2" in code("kernel/mind/guard/guard.cpp")
    assert "m.link_ms" in code("kernel/mind/engine/pop.cpp") and "m.on_back_pitch_deg" in code("kernel/mind/engine/pop.h")
    assert "m.rear_shank_mm" in code("kernel/mind/engine/rear.cpp")
    # nothing else in the mind reads the model's numbers itself: they come through the body it is given
    readers = sorted(str(p.relative_to(REPO)) for p in (REPO / "kernel/mind").rglob("*.[ch]*")
                     if p.suffix in (".h", ".cpp") and "proto" not in p.parts
                     and re.search(r"\bKILO_(MODEL|BALANCE|FALL)_[A-Z]", p.read_text()))
    assert readers == ["kernel/mind/planner/model.h"], readers
    alive = code("kernel/mind/behaviour/alive.cpp")
    assert "kPostureRows[KILO_POSTURE_ROW_SIT]" in alive and "kPostureRows[KILO_POSTURE_ROW_STAND]" in alive


def test_the_consumers_read_the_model():
    # the dynamics are done on the model itself: nothing of its own but the friction it reads from it
    assert D.NOMINAL.body == M and D.NOMINAL.mu == M.contact.foot_mu and not (D.NOMINAL.mu_at or D.NOMINAL.offsets)
    # Kilo as recorded is the model with the EEPROM's servo zeros, which differ in the right hind shoulder's alone
    assert M.czp == tuple(P.MODEL_SERVO_CZP) and M.czp_reseated[10] == P.MODEL_SERVO_RESEATED_RB_SHOULDER_CZP
    assert D.AS_RECORDED.body.czp_reseated == M.czp and D.AS_RECORDED.with_(czp=M.czp_reseated).body.czp_reseated == \
        M.czp_reseated
    assert [j for j, (a, b) in enumerate(zip(M.czp_reseated, M.czp)) if a != b] == [10]
    # the trot's pendulum: the model's centre of mass at the trot's height and its trot_rock_extra_ms
    gait_cpp = code("kernel/mind/engine/gait.cpp")
    assert "m.com(xs, zs)" in gait_cpp and "m.trot_rock_extra_ms" in gait_cpp and "m.foot_r_mm" in gait_cpp
    assert "KILO_MODEL_TRAVEL_TROT_ROCK_EXTRA_MS" in code("kernel/mind/planner/model.h")
    assert M.trot_rock_extra_ms == P.MODEL_TRAVEL_TROT_ROCK_EXTRA_MS
    # no part of the mind keeps numbers of its own beside the model
    assert "views" not in kilo_spec.load()["model"]
    assert not any(k.startswith("MODEL_VIEW") for k in dir(P))
    # the measurement's home height is the model's STANCE
    assert M.stance_z_mm() == measure_script.HOME_Z


def test_kilo_czp_is_the_body_tests_table():
    src = (REPO / "body" / "test" / "test_kilo_eeprom.cpp").read_text()
    m = re.search(r"CZP\[16\] = \{([\d, ]+)\}", src)
    assert m and tuple(int(x) for x in m.group(1).split(",")) == tuple(P.MODEL_SERVO_CZP)


def test_every_model_number_says_where_it_comes_from():
    for key, (what, unit, source) in P.MODEL_ABOUT.items():
        assert what and source, key


# ---- (b) the body's IK is the model's leg ----------------------------------------------------------
IK_TOL_DEG = 0.15     # the body's fixed point: 1/16 deg outputs, Q12 cosines (its own test allows 0.25 against
                      # its double reference, body/test/test_ik.cpp)
EDGE_MM = 0.75        # points this close to either model's reach are left out: the body's cap is 243/256 of
                      # L1 + L2 (90.0 mm), the model's 0.95 (90.25 mm)


@pytest.fixture(scope="module")
def body_ik(tmp_path_factory):
    if shutil.which("g++") is None or shutil.which("gcc") is None:
        pytest.skip("no g++/gcc")
    out = tmp_path_factory.mktemp("ik") / "ik_dump"
    subprocess.run(["bash", str(REPO / "body" / "tools" / "build_link_harness.sh"), str(out), "ik_dump"],
                   check=True, capture_output=True, timeout=600)
    rows = subprocess.run([str(out)], check=True, capture_output=True, text=True, timeout=60).stdout.split("\n")
    return [tuple(int(v) for v in r.split()) for r in rows if r]


def test_the_bodys_ik_is_the_models_leg(body_ik):
    assert len(body_ik) > 10000
    worst, where, n = 0.0, None, 0
    for leg, x, z, ok, sh_a16, kn_a16 in body_ik:
        d = math.hypot(x, z)
        if not (M.min_reach_mm + EDGE_MM < d < 90.0 - EDGE_MM):
            continue
        assert ok == 1, (leg, x, z)
        t1, t2 = M.ik(leg, x, z)
        sigma = 1 if PM.FRONT[leg] else -1
        # core/ik.h: OpenCat shoulder = -theta1, knee = -(theta2 - sigma 90)
        sh, kn = -math.degrees(t1), -(math.degrees(t2) - sigma * 90.0)
        e = max(abs(sh - sh_a16 / 16.0), abs(kn - kn_a16 / 16.0))
        n += 1
        if e > worst:
            worst, where = e, (leg, x, z, sh, sh_a16 / 16.0, kn, kn_a16 / 16.0)
    assert n > 5000
    assert worst <= IK_TOL_DEG, (worst, where)


def test_the_bodys_reach_cap_is_the_models_within_a_quarter_mm():
    full = M.l1_mm + M.l2_mm
    assert abs(P.MODEL_REACH_FRAC * full - (int(full * 4) * 243 // 256) / 4.0) <= 0.26


# ---- kilo model ------------------------------------------------------------------------------------
FIT = Path(__file__).parent / "fixtures" / "self_measure_2026_11_21.fit.json"  # the first run on Kilo (format 1)


def test_model_show_says_where_every_number_comes_from():
    from kilo import cli_model

    text = cli_model.show(cli_model.load_fit(FIT))
    for word in ("LEG_LB_MM", "stand_com_x_mm", "the owner's ruler, 2026-11-16", "trot_rock_extra_ms",
                 "THE MEASUREMENT AGAINST THE MODEL"):
        assert word in text, word
    assert "DISAGREE" not in text


def test_model_changes_from_the_first_run_and_from_a_script_2_fit():
    import json

    from kilo import cli_model as CM

    learned = kilo_spec.LEARNED.read_text()
    live = kilo_spec.load()["model"]["correction"]  # the spec the change is planned on, not the tests' model
    ch = {c.fit: c for c in CM.plan_changes(CM.load_fit(FIT), learned)}
    assert ch["com_x"].applied and ch["com_x"].new == pytest.approx(live["com_dx_mm"] - 3.1, abs=0.05)
    assert "plausible" in ch["com_z"].why_not      # -40: the fit's limit (format 1 has no at_limit flag)
    assert "error" in ch["lag_ms"].why_not and "no place" in ch["tip_ms"].why_not
    # the keys script 2's fit adds, and its at_limit flag
    fit = json.loads(FIT.read_text())
    fp = fit["parameters"]
    fp["length"] = {"value": 133.2, "sd": 0.6, "model": 123.0, "fitted": True, "significant": True}
    fp["track"] = {"value": 68.7, "sd": 0.5, "model": 65.0, "fitted": True, "significant": True}
    fp["x_scale"] = {"value": 0.98, "sd": 0.02, "model": 1.0, "fitted": True, "significant": False}
    fp["com_z"] = dict(fp["com_z"], value=-6.0, at_limit=True)
    fp["sag"] = dict(fp["sag"], value=2.6, sd=0.4, significant=True)
    fp["lag_ms"] = dict(fp["lag_ms"], value=61.4, sd=2.0, significant=True)
    changes = CM.plan_changes(fit, learned)
    ch = {c.fit: c for c in changes}
    assert (ch["lag_ms"].new, ch["sag"].new) == (61, 2.6)
    # the board's own parameters are model.toml's, kept by hand: named with the value to type, not written
    for name, param, mm in (("length", "LEG_LB_MM", 133), ("track", "LEG_W_MM", 69)):
        assert ch[name].new == mm and not ch[name].applied and param in ch[name].why_not
    assert "limit" in ch["com_z"].why_not and "no place" in ch["x_scale"].why_not
    new = kilo_spec.load(CM.edit_learned(learned, changes, "self-measurement test, applied today"))
    old = kilo_spec.load()
    assert new["params"] == old["params"]
    c = new["model"]["correction"]
    assert (c["com_dx_mm"], c["com_dy_mm"], c["com_dz_mm"], c["sag_deg_per_kg_cm"]) == (
        pytest.approx(live["com_dx_mm"] - 3.1, abs=0.05), pytest.approx(live["com_dy_mm"] - 0.7, abs=0.05),
        old["model"]["correction"]["com_dz_mm"], 2.6)
    assert new["model"]["servo_lag_ms"] == 61 and new["model"]["servo_tau_ms"] == old["model"]["servo_tau_ms"]
    assert new["model"]["about"]["correction.com_dx_mm"][2] == "self-measurement test, applied today"
    assert new["model"]["about"]["correction.com_dz_mm"] == old["model"]["about"]["correction.com_dz_mm"]


def test_each_servo_is_the_robots_until_measured_and_apply_sets_one():
    """[model.correction] servo_*: by legacy joint id, all alike by default (the model and the
    tricks' dynamics as before); a fit's "KIND:joint" numbers land at that joint's id."""
    from kilo import cli_model as CM
    from kilo.tricks import dynamics as D

    m = PM.BodyModel()
    assert m.servos_alike and len(m.servo_give) == len(m.servo_lag_d_ms) == len(m.servo_tau_d_ms) == 16
    assert all(m.joint_lag_ms(j) == m.servo_lag_ms and m.joint_tau_ms(j) == m.servo_tau_ms for j in range(16))
    learned = kilo_spec.LEARNED.read_text()
    fit = {"parameters": {
        "lag_d_ms:lb_knee": {"value": 38.4, "sd": 9.0, "model": 0.0, "fitted": True, "significant": True},
        "give:lb_shoulder": {"value": 1.62, "sd": 0.2, "model": 1.0, "fitted": True, "significant": True},
        "give:rb_shoulder": {"value": 1.05, "sd": 0.2, "model": 1.0, "fitted": True, "significant": False},
        "give:no_such": {"value": 2.0, "sd": 0.2, "model": 1.0, "fitted": True, "significant": True}}}
    ch = {c.fit: c for c in CM.plan_changes(fit, learned)}
    lb_knee, lb_sh = 15, 11  # legacy ids (kilo.tricks.model.JOINT_IDS)
    assert ch["lag_d_ms"].new[lb_knee] == 38.0 and sum(ch["lag_d_ms"].new) == 38.0
    assert ch["give"].new[lb_sh] == 1.62 and ch["give"].new[10] == 1.0  # not significant: left as it is
    new = kilo_spec.load(CM.edit_learned(learned, list(ch.values()), "test"))["model"]["correction"]
    assert new["servo_lag_d_ms"][lb_knee] == 38.0 and new["servo_give"][lb_sh] == 1.62
    b = replace(m, servo_give=tuple(new["servo_give"]), servo_lag_d_ms=tuple(new["servo_lag_d_ms"]))
    assert not b.servos_alike and b.joint_lag_ms(lb_knee) == m.servo_lag_ms + 38.0
    assert b.servo_give == D.per_joint(1.0, lb_shoulder=1.62) and b.servo_lag_d_ms == D.per_joint(lb_knee=38.0)


@pytest.mark.slow
def test_model_apply_dry_run_changes_nothing_and_reports():
    """The first run's fit through the whole of ``kilo model apply --dry-run``:
    the spec and what is made from it are rebuilt in a temporary
    copy, the report says what changed for Kilo, and this checkout is untouched."""
    from kilo import cli_model as CM

    watched = [*kilo_spec.paths(), Path(P.__file__),
               REPO / "kernel" / "host" / "tests" / "measure_vectors.txt"]
    before = [p.read_bytes() for p in watched]
    lines: list[str] = []
    rc = CM.apply(FIT, dry_run=True, say=lines.append)
    text = "\n".join(lines)
    assert rc == 0, text
    assert [p.read_bytes() for p in watched] == before
    assert "centre of mass, standing: 4.4 -> 1.3 mm ahead" in text
    assert "crawl" in text
    assert "Dry run: nothing was changed" in text and "FAILED" not in text
    # the intent layer is made from the model too (kernel/host/test.sh checks gen_intent.py and its vectors)
    assert "gen_intent.py" in text and "the intent golden vectors" in text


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
