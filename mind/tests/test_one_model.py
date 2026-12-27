"""One model: every number that describes
Kilo's body is in protocol/spec.toml and reaches code through the generated
bindings and kilo.planner.model.BodyModel.

- no body number is typed again in code;
- every part of the mind that plans on a body reads this one, with no numbers
  of its own that disagree with it;
- the body's fixed-point IK (body/src/core/ik.cpp) and BodyModel.ik are the
  same leg.
"""

from __future__ import annotations

import math
import re
import shutil
import subprocess
import tomllib
from dataclasses import replace
from pathlib import Path

import pytest

from kilo.measure import script as measure_script
from kilo.planner import model as PM
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_protocol as P
from kilo.tricks import dynamics as D
from kilo.tricks import sagittal as S
from kilo.tricks import stance as T

REPO = Path(__file__).resolve().parents[2]
M = BodyModel()


def code(path: str) -> str:
    """A source file without its comments and docstrings' prose is too much to ask of a regex:
    the patterns below are assignments and calls, which prose does not contain."""
    return (REPO / path).read_text()


# ---- (a) no body number typed outside the spec again ----------------------------------------------
# file -> patterns that must not come back (each a hand-typed copy of a model number)
TYPED_AGAIN = {
    "mind/kilo/tricks/dynamics.py": [r"lag_ms: float = \d", r"tau_ms: float = \d", r"SLEW_DEG_TICK = \d",
                                     r"FITTED = Params\(com_dx=", r"tail_len: float = \d",
                                     r"tail_droop_deg: float = \d", r"(belly|haunch)_z: float = -?\d", r"130 \*\* 2",
                                     r"imu_pitch: float = -?\d", r"^STAND = \{", r"^SIT = \{", r"\b88 if j =="],
    "mind/kilo/tricks/sagittal.py": [r"tail_\w+: float = -?\d", r"(rear_x|belly_z|haunch_z|back_z|pi_rear_x|pi_top_z|nose_x"
                                     r"|nose_z): float = -?\d"],
    "mind/kilo/tricks/stance.py": [r"KILO_CZP = \(", r"half_width: float = \d", r"imu_pitch: float = -?\d"],
    "kernel/mind/engine/gait.h": [r"kFit\w+", r"(com_x_mm|com_h_mm|extra_ms) = \(?\w*\)?\d"],
    "kernel/mind/engine/gait.cpp": [r"(com_x_mm|com_h_mm|extra_ms) = \(?\w*\)?\d", r"Pendulum\{\(?\w*\)?\d"],
    "kernel/mind/guard/guard.h": [r"kSensorHeightMm = \d", r"kFloorTiltDeg = \d", r"kReact\w* = \d"],
}


@pytest.mark.parametrize("path", sorted(TYPED_AGAIN))
def test_no_body_number_is_typed_again(path):
    text = code(path)
    for pat in TYPED_AGAIN[path]:
        m = re.search(pat, text, re.M)
        assert m is None, f"{path}: {m.group(0)!r}: a body number belongs in protocol/spec.toml [model]"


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


def typed_model_numbers(text: str, python: bool) -> list[tuple[str, str, str]]:
    """Named constants (C++ k-names and fields, Python names and dataclass fields) whose value is a
    [model] number and whose name says it is that number: (name, value, model key)."""
    spec = tomllib.loads(code("protocol/spec.toml"))["model"]
    by_value: dict[float, list[tuple[str, str]]] = {}
    for k, v in spec.items():
        for table, key, x in ([(k, kk, vv) for kk, vv in v.items()] if isinstance(v, dict) else [("", k, v)]):
            if table != "about" and isinstance(x, (int, float)) and not isinstance(x, bool):
                by_value.setdefault(float(x), []).append((table, key))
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
    on the laptop."""
    spec = code("protocol/spec.toml")
    text = "\n".join(p.read_text() for p in sources() if p.suffix in (".cpp", ".h"))
    python = "\n".join(p.read_text() for p in sources() if p.suffix == ".py")
    for loop, numbers in tomllib.loads(spec)["loops"].items():
        table = spec.split(f"[loops.{loop}]\n", 1)[1].split("\n\n", 1)[0]
        for name, value in numbers.items():
            assert re.search(rf"^{name} = [^#]+# \S", table, re.M), f"loops.{loop}.{name}: no comment saying what it is"
            macro = f"KILO_LOOP_{loop}_{name}".upper() + ("_INIT" if isinstance(value, list) else "")
            n = len(re.findall(rf"\b{macro}\b", text))
            if n == 0:
                macro = f"LOOP_{loop}_{name}".upper()
                n = len(re.findall(rf"\b{macro}\b", python))
            assert n == 1, f"{macro}: read in {n} places"


# Where the rates decide that he is still, and where the distance sensor is filtered: nowhere else.
STILLNESS, RANGE = "kernel/mind/perception/stillness.cpp", "kernel/mind/perception/range.cpp"
RATES_JUDGED = re.compile(r"rate_(?:pitch|roll|yaw)\)?\s*(?:<|>)|abs\(\w+\.rate_\w+\)")
DISTANCE_READ = re.compile(r"\bt\.dist_mm\b")


def test_still_and_near_are_worked_out_in_one_place():
    """The mind's gyro rates are compared with a bound in the stillness percept alone, and the distance sensor's
    reading is filtered in the range alone (the guard hands it over; the posture asks only whether the floor is
    under his nose)."""
    mind = {str(p.relative_to(REPO)): p.read_text() for p in (REPO / "kernel/mind").rglob("*.cpp")
            if "proto" not in p.parts and "third_party" not in p.parts}
    assert sorted(f for f, t in mind.items() if RATES_JUDGED.search(t)) == [STILLNESS]
    assert sorted(f for f, t in mind.items() if DISTANCE_READ.search(t)) == [
        "kernel/mind/guard/guard.cpp", "kernel/mind/state/posture.cpp"]
    assert mind["kernel/mind/guard/guard.cpp"].count("t.dist_mm") == 1 and "Range::filter" in mind[RANGE]


def test_the_scan_finds_a_copy():
    """The scan above sees the copies it is for (each was once in the code)."""
    cpp = ("constexpr double kSensorHeightMm = 80;\nconstexpr int kPopLinkMs = 30;\n"
           "constexpr real kRearShankMm = 5;\nconstexpr double kDecelWalkMmS2 = 400;\n"
           "constexpr real kPopOnBackPitch = -179.4, kPopOnBackRoll = 176.8;\n")
    assert [h[0] for h in typed_model_numbers(cpp, False)] == [
        "kSensorHeightMm", "kPopLinkMs", "kRearShankMm", "kDecelWalkMmS2", "kPopOnBackPitch"]
    py = "lag_ms: float = 50\ntail_len: float = 94.0\nSTILL_YAW_DPS = 3.0\nHEAD_PAN_DEG = 45\n"
    assert [h[0] for h in typed_model_numbers(py, True)] == ["lag_ms", "tail_len"]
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
    # the tricks' geometry: the model's tail, outline, servo zeros
    g = S.Geometry()
    assert (g.tail_pivot_x, g.tail_pivot_z, g.tail_len, g.tail_droop_deg, g.tail_axis_deg, g.tail_sign, g.tail_g,
            g.tail_com_frac) == (M.tail.pivot_x_mm, M.tail.pivot_z_mm, M.tail.len_mm, M.tail.droop_deg,
                                 M.tail.axis_deg, M.tail.sign, M.tail.g, M.tail.com_frac)
    assert (g.rear_x, g.belly_z, g.haunch_z, g.back_z, g.pi_rear_x, g.pi_top_z, g.nose_x, g.nose_z) == (
        M.outline.rear_x_mm, M.outline.belly_z_mm, M.outline.haunch_z_mm, M.outline.back_z_mm, M.outline.pi_rear_x_mm,
        M.outline.pi_top_z_mm, M.outline.nose_x_mm, M.outline.nose_z_mm)
    assert S.Geometry.of(M) == g and T.Geometry3().half_width == M.outline.half_width_mm
    assert T.KILO_CZP == tuple(P.MODEL_SERVO_CZP) == M.czp
    assert D.DESIGN_CZP == M.czp_reseated and D.DESIGN_CZP[10] == P.MODEL_SERVO_RESEATED_RB_SHOULDER_CZP
    assert [j for j, (a, b) in enumerate(zip(D.DESIGN_CZP, T.KILO_CZP)) if a != b] == [10]
    # the dynamics: the model's servo response and slew; its defaults are the model's corrections
    assert (D.NOMINAL.lag_ms, D.NOMINAL.tau_ms, D.SLEW_DEG_TICK) == (M.servo_lag_ms, M.servo_tau_ms,
                                                                     M.slew_deg_per_tick)
    assert (D.NOMINAL.com_dx, D.NOMINAL.com_dy, D.NOMINAL.com_dz, D.NOMINAL.sag) == (
        M.com_dx_mm, M.com_dy_mm, M.com_dz_mm, M.sag_deg_per_kg_cm)
    # ...all of it: the tricks and the engine's moves are judged on the model itself (no view)
    assert D.NOMINAL == D.Params.of(M)
    assert (D.NOMINAL.imu_pitch, D.NOMINAL.imu_roll, D.NOMINAL.tail_droop_deg) == (
        -M.imu_pitch_deg, M.imu_roll_deg, M.tail.droop_deg)
    assert T.Geometry3().imu_pitch == -M.imu_pitch_deg
    # Kilo as recorded is the model with the EEPROM's servo zeros, nothing else of its own
    assert D.AS_RECORDED == T.Geometry3.of(M, czp=T.KILO_CZP) and D.AS_RECORDED.czp == T.KILO_CZP
    assert D.AS_RECORDED.with_(czp=D.DESIGN_CZP) == D.DESIGN
    # the trot's pendulum: the model's centre of mass at the trot's height and its trot_rock_extra_ms
    gait_cpp = code("kernel/mind/engine/gait.cpp")
    assert "m.com(xs, zs)" in gait_cpp and "m.trot_rock_extra_ms" in gait_cpp and "m.foot_r_mm" in gait_cpp
    assert "KILO_MODEL_TRAVEL_TROT_ROCK_EXTRA_MS" in code("kernel/mind/planner/model.h")
    assert M.trot_rock_extra_ms == P.MODEL_TRAVEL_TROT_ROCK_EXTRA_MS
    # no part of the mind keeps numbers of its own beside the model
    assert "views" not in tomllib.loads(code("protocol/spec.toml"))["model"]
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
    import tomllib

    from kilo import cli_model as CM

    spec = (REPO / "protocol" / "spec.toml").read_text()
    live = tomllib.loads(spec)["model"]["correction"]  # the spec the change is planned on, not the tests' model
    ch = {c.fit: c for c in CM.plan_changes(CM.load_fit(FIT), spec)}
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
    changes = CM.plan_changes(fit, spec)
    ch = {c.fit: c for c in changes}
    assert (ch["length"].new, ch["track"].new, ch["lag_ms"].new, ch["sag"].new) == (133, 69, 61, 2.6)
    assert "limit" in ch["com_z"].why_not and "no place" in ch["x_scale"].why_not
    new = tomllib.loads(CM.edit_spec(spec, changes, "self-measurement test, applied today"))
    old = tomllib.loads(spec)
    params = {p["name"]: p["default"] for p in new["params"]}
    assert (params["LEG_LB_MM"], params["LEG_W_MM"]) == (133, 69)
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
    assert (D.NOMINAL.lag_d, D.NOMINAL.tau_d, D.NOMINAL.give) == (D.Params.of(m).lag_d, D.Params.of(m).tau_d,
                                                                 D.Params.of(m).give)
    spec = (REPO / "protocol" / "spec.toml").read_text()
    fit = {"parameters": {
        "lag_d_ms:lb_knee": {"value": 38.4, "sd": 9.0, "model": 0.0, "fitted": True, "significant": True},
        "give:lb_shoulder": {"value": 1.62, "sd": 0.2, "model": 1.0, "fitted": True, "significant": True},
        "give:rb_shoulder": {"value": 1.05, "sd": 0.2, "model": 1.0, "fitted": True, "significant": False},
        "give:no_such": {"value": 2.0, "sd": 0.2, "model": 1.0, "fitted": True, "significant": True}}}
    ch = {c.fit: c for c in CM.plan_changes(fit, spec)}
    lb_knee, lb_sh = 15, 11  # legacy ids (kilo.tricks.model.JOINT_IDS)
    assert ch["lag_d_ms"].new[lb_knee] == 38.0 and sum(ch["lag_d_ms"].new) == 38.0
    assert ch["give"].new[lb_sh] == 1.62 and ch["give"].new[10] == 1.0  # not significant: left as it is
    new = tomllib.loads(CM.edit_spec(spec, list(ch.values()), "test"))["model"]["correction"]
    assert new["servo_lag_d_ms"][lb_knee] == 38.0 and new["servo_give"][lb_sh] == 1.62
    b = replace(m, servo_give=tuple(new["servo_give"]), servo_lag_d_ms=tuple(new["servo_lag_d_ms"]))
    assert not b.servos_alike and b.joint_lag_ms(lb_knee) == m.servo_lag_ms + 38.0
    assert D.Params.of(b).give == (("lb_shoulder", 1.62),) and D.Params.of(b).lag_d == (("lb_knee", 38.0),)


@pytest.mark.slow
def test_model_apply_dry_run_changes_nothing_and_reports():
    """The first run's fit through the whole of ``kilo model apply --dry-run``:
    the spec, the bindings and the vectors are rebuilt in a temporary
    copy, the report says what changed for Kilo, and this checkout is untouched."""
    from kilo import cli_model as CM

    watched = [REPO / "protocol" / "spec.toml", REPO / "mind" / "kilo" / "protocol" / "kilo_protocol.py",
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


def test_the_balance_the_watch_reads_is_the_boards():
    """[balance] slew_deg_per_tick and lowpass_shift (the mind's watch reads them: what the board takes back
    and how soon) are how the board's balance is written (body/src/core/balance.h, balance.cpp)."""
    h = code("body/src/core/balance.h")
    c = code("body/src/core/balance.cpp")
    slew = int(re.search(r"#define BAL_SLEW_A16 (\d+)", h).group(1))
    shift = int(re.search(r"int32_t step = shr_round\(diff, (\d+)\);", c).group(1))
    assert slew == 16 * P.BALANCE_SLEW_DEG_PER_TICK and shift == P.BALANCE_LOWPASS_SHIFT
