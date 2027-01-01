"""The dynamics (kernel/mind/sim/dynamics.h: what the tricks, the recordings' replay and the simulated runs stand
on) against Kilo's own recordings, and against what any body on a floor must do.

A recording is replayed as kilo.measure.score does it: the keys he was sent through the board's own code, the
joints it gave its servos played on the dynamics, and the tilt they predict against the tilt his sensor read."""

from __future__ import annotations

import json
import math
import subprocess
import sys
from pathlib import Path

import numpy as np
import pytest

from kilo import engine
from kilo.measure import score as S
from kilo.tricks import dynamics as D

DATA = Path(__file__).resolve().parents[2] / "data"
LEVEL = D.NOMINAL.with_(leg_dz_mm=(0.0,) * 4, com_dy_mm=0.0, imu_pitch_deg=0.0, imu_roll_deg=0.0)
STILL = [({}, 1, 150)]  # stay as you are
FEET = ("lf_foot", "rf_foot", "rb_foot", "lb_foot")


# ---- the recordings -------------------------------------------------------------------------------------
# (boot, run): what it is.
RECORDED = {
    (15, 1): "measure", (20, 2): "walk", (20, 3): "crawl", (20, 13): "trick:rear_up", (26, 2): "trot", (26, 16): "trick:come_here",
    (27, 18): "trick:table", (31, 3): "walk", (34, 2): "trick:rear_up", (37, 6): "trick:butt_up",
}


@pytest.fixture(scope="module")
def recorded() -> dict:
    files = [str(DATA / f"rec-card-b{b}.krec") for b in sorted({b for b, _ in RECORDED})]
    return {(s.boot, s.run): s for s in S.load_segments(files, tricks=True) if (s.boot, s.run) in RECORDED}


@pytest.mark.parametrize("run", RECORDED, ids=lambda r: f"b{r[0]} run {r[1]}")
def test_the_dynamics_are_nearer_to_him_than_the_plan(recorded, run):
    seg, what = recorded[run], RECORDED[run]
    assert seg.what == what
    got = S.score(seg, S.replay(seg, D.BODY))
    plan = S.score(seg, seg.plan)
    # (the plan has no servo lag, no give and no tipping (the table is slow and on four feet:
    # there the two are one within a tenth of a degree)
    assert math.hypot(got["rms_pitch"], got["rms_roll"]) < math.hypot(plan["rms_pitch"], plan["rms_roll"]) + 0.1 * (what == "trick:table"), (got, plan)


def test_what_a_prediction_tells_of_his_rocking(recorded):
    """Nothing by his own mean, all of it by what he read; and the crawl's roll is told by the dynamics, with the
    corrections he made and with the balance in the loop, which corrects by what the dynamics' sensor reads."""
    crawl = recorded[20, 3]
    counts = np.isfinite(crawl.meas).all(axis=1) & (np.arange(crawl.n) >= S.P.LOOP_FIT_SKIP_TICKS)
    mean = S.score(crawl, np.tile(crawl.meas[counts].mean(axis=0), (crawl.n, 1)))
    assert (mean["told_pitch"], mean["told_roll"]) == pytest.approx((0, 0), abs=1e-6)
    assert S.score(crawl, crawl.meas)["told_roll"] == 1
    rows = {r["gait"]: r for r in S.steadiness([recorded[20, 2], crawl, recorded[26, 2], recorded[20, 13]], procs=2)}
    assert set(rows) == {"walk", "crawl", "trot"}  # (a play is no walk)
    got = rows["crawl"]
    assert got["predicted"]["told_roll"] > 0.8 and got["balanced"]["told_roll"] > 0.8 and got["off_plan"]["n"] == got["predicted"]["n"]
    assert got["corrected"]["loop"][1] > 0.1  # the loop's balance is on: it leans as he does and is corrected


def test_the_dynamics_are_no_further_from_him_than_was_kept():
    """Every recorded walk and play, a move together: no further off than data/model-accuracy.json has it, and [loops.readers]
    worse_*. Of the model Kilo has, so in a program of its own (the tests have the frozen one). A change that is to
    cost a move something says why and keeps the new figures (kilo model score --keep)."""
    def check(*argv: str) -> dict:
        r = subprocess.run([sys.executable, "-m", "kilo.cli", "model", "score", "--check", "--json", "--procs", "2", *argv], capture_output=True, text=True)
        assert r.stdout, r.stderr
        return json.loads(r.stdout)
    as_it_is = check()
    assert as_it_is["moves"] and as_it_is["worse"] == []
    # it can tell: his mass 6 mm further forward (the model has it at -3), his servos 20 ms later (50), are worse
    for changed in ("com_x=3", "lag=70"):
        got = check("--set", changed)
        rows = {(r["move"], r["from"]): r for r in got["moves"]}
        assert got["worse"], changed
        for w in got["worse"]:  # (of the same runs, and further off than it may be)
            assert w["axis"] in ("pitch", "roll") and rows[w["move"], w["from"]][w["axis"]] == w["off"] > w["most"] > w["kept"], (changed, w)


def test_a_move_that_is_not_the_one_kept_is_told():
    row = {"move": "hi", "from": "stand", "runs": 4, "ticks": 767, "pitch": 1.0, "roll": 1.0}
    assert S.worse([row], [row]) == []
    assert [(w["runs"], w["axis"], w["off"], w["kept"]) for w in S.worse([row | {"runs": 5}], [row])] == [(4, None, None, 1.0), (5, None, 1.0, None)]


# ---- what any body on a floor does -------------------------------------------------------------------------
@pytest.mark.parametrize("start", [D.STAND, D.SIT, D.stance_joints(LEVEL)], ids=["stand", "sit", "stance"])
def test_at_rest_the_floor_carries_his_weight_and_he_stays(start):
    p = D.simulate(STILL, D.NOMINAL, start=start, t_end=3.0)
    last = p.window(2.0, 3.0)
    push = sum(p.load.values())[last]
    assert push == pytest.approx(D.BODY.total_g, rel=0.002)
    assert np.ptp(p.nose_up[last]) < 0.02 and np.ptp(p.roll[last]) < 0.02 and np.abs(p.gyro[last]).max() < 0.1
    assert p.fell is None


def test_at_rest_he_is_where_the_rest_finder_has_him():
    """Two ways to the same rest: this one falls into it in time, the engine's finds it at once."""
    rigid = LEVEL.with_(sag_deg_per_kgcm=0.0)
    for joints in (D.STAND, D.SIT):
        p = D.simulate(STILL, rigid, start=joints, t_end=3.0)
        r = engine.rest([joints[j] for j in D.JOINTS], servos="calibrated", body=rigid.body)
        assert p.nose_up[-1] == pytest.approx(r["pitch"], abs=0.3) and p.roll[-1] == pytest.approx(r["roll"], abs=0.3)


def mirrored(joints: dict) -> dict:
    swap = {"l": "r", "r": "l"}
    out = {}
    for j, a in joints.items():
        if j.startswith(("lf_", "rf_", "lb_", "rb_")):
            out[swap[j[0]] + j[1:]] = a
        else:
            out[j] = a if j == "head_tilt" else -a
    return out


def test_the_mirror_of_a_move_does_the_mirror():
    """A paw lifted: the left on him is the right on his mirror image."""
    paw = dict(D.STAND, lf_shoulder=D.STAND["lf_shoulder"] + 25, lf_knee=D.STAND["lf_knee"] - 20)
    a = D.simulate([(paw, 15, 60)], LEVEL, t_end=2.0)
    b = D.simulate([(mirrored(paw), 15, 60)], LEVEL, start=mirrored(D.STAND), t_end=2.0)
    assert np.ptp(a.roll) > 1  # it does something
    assert np.allclose(a.nose_up, b.nose_up, atol=0.05) and np.allclose(a.roll, -b.roll, atol=0.05)


def test_no_foot_holds_more_than_its_grip():
    for mu in (0.3, 0.75):
        p = D.simulate(_crouch(), D.NOMINAL.with_(mu=mu), t_end=3.0)
        assert max(g[p.load[n] > 5].max(initial=0) for n, g in p.grip.items() if n in FEET) > 0.05
        assert all((load >= -1e-9).all() for load in p.load.values())  # the floor never pulls
        assert set(p.slide) <= {n for n, g in p.grip.items() if g.max() >= mu}  # what slides asked for more


def _crouch() -> list:
    """The front legs swept forward and back: the feet drag."""
    return [(dict(D.STAND, lf_shoulder=D.STAND["lf_shoulder"] + d, rf_shoulder=D.STAND["rf_shoulder"] + d), 10, 10)
            for d in (20, -10, 20, 0)]


def test_less_grip_slides_further():
    slid = [sum(D.simulate(_crouch(), D.NOMINAL.with_(mu=mu), t_end=3.0).slide.values()) for mu in (0.15, 0.3, 1.0)]
    assert slid[0] > slid[1] >= slid[2]


@pytest.mark.parametrize("roll", [80.0, -80.0, 170.0])
def test_dropped_on_his_side_or_back_he_comes_to_rest_there(roll):
    p = D.simulate([({}, 1, 300)], D.NOMINAL, R0=D.lying_at(0.0, roll), lying=True, t_end=6.0)
    last = p.window(5.0, 6.0)
    assert np.abs(p.gyro[last]).max() < 1.0  # nothing drives him: he has stopped
    assert sum(p.load.values())[last] == pytest.approx(D.BODY.total_g, rel=0.01)
    assert p.up[-1][2] < 0.6 and not set(FEET) <= p.contacts[-1]


def test_a_mass_to_the_left_sinks_the_left_legs_and_more_when_one_gives():
    """The legs give under load: his weight to the left, he rolls left side down (roll +)."""
    def roll(**kw) -> float:
        return D.simulate(STILL, LEVEL.with_(**kw), t_end=3.0).roll[-1]
    level, left = roll(), roll(com_dy_mm=5.0)
    softer = roll(com_dy_mm=5.0, servo_give=D.per_joint(1.0, lf_shoulder=2.0, lf_knee=2.0))
    assert abs(level) < 0.1 and left > 0.05 and softer > left + 0.02
    assert roll(com_dy_mm=5.0, sag_deg_per_kgcm=0.0) < 0.6 * left  # rigid legs lean less (the feet still give)


def test_a_longer_leg_tilts_the_body():
    """leg_dz_mm: both front legs 2 mm longer than told lift the nose."""
    longer = LEVEL.with_(leg_dz_mm=(2.0, 2.0, 0.0, 0.0), sag_deg_per_kgcm=0.0)
    stance = D.stance_joints(LEVEL)
    a, b = (D.simulate(STILL, q, start=stance, t_end=2.0).nose_up[-1] for q in (LEVEL.with_(sag_deg_per_kgcm=0.0), longer))
    assert b - a == pytest.approx(math.degrees(math.atan(2.0 / D.BODY.length_mm)), abs=0.1)


def test_a_slower_leg_answers_later():
    def first_tilt(p: D.Params) -> float:
        crouch = dict(D.STAND, lf_knee=D.STAND["lf_knee"] + 15)
        out = D.simulate([(crouch, 1, 50)], p, t_end=1.0)
        return out.t[np.argmax(np.abs(out.roll - out.roll[0]) > 0.3)]
    late = LEVEL.with_(servo_lag_d_ms=D.per_joint(0.0, lf_shoulder=40.0, lf_knee=40.0))
    assert first_tilt(late) - first_tilt(LEVEL) == pytest.approx(0.04, abs=0.021)


def test_a_tick_at_a_time_is_the_whole_play():
    """World, which the simulated runs step under the board, and play, which the tricks are judged on, are one."""
    joints = np.tile([D.STAND[j] for j in D.JOINTS], (100, 1))
    joints[20:, D.JOINTS.index("lf_knee")] += np.minimum(15, np.arange(80))
    whole = D.played(joints, D.NOMINAL)
    settled = np.vstack([np.tile(joints[0], (30, 1)), joints])
    world = D.World(joints[0])
    said = np.array([(s.pitch, s.roll) for s in (world.tick(j) for j in settled)])[30:]
    assert np.allclose(said[:-1, 0], -whole.nose_up[1:], atol=0.1) and np.allclose(said[:-1, 1], whole.roll[1:], atol=0.1)


# ---- the two pictures of a move -------------------------------------------------------------------------
@pytest.mark.parametrize("name", ["hi", "scratch", "table", "check_around", "handshake", "kick", "nod", "wave_head", "butt_up", "cheers"])
def test_where_a_pose_is_held_the_predictor_and_the_dynamics_have_him_alike(name):
    """The predictor (kilo.engine.predict: rigid, at rest at every sample) and the dynamics make the same moment of each frame's
    end: within 2.6 degrees where the pose is held a fifth of a second or more. On the way between poses they differ by more:
    the servos are late and he carries on."""
    t = engine.skill(name, "stand")[0]
    wire = [(k.dur, k.hold, k.to_wire().flags, k.to_wire().ang) for k in t.frames]
    rigid, moving = engine.predict(frames=wire, start="stand")["frames"], D.simulate(t, D.NOMINAL, end=D.STAND).frames
    assert len(moving) == len(rigid) == len(t.frames)
    held = [(a, b) for a, b, k in zip(rigid, moving, t.frames) if k.hold >= 10]
    assert all(abs(a["pitch"] - b["pitch"]) < 2.6 and abs(a["roll"] - b["roll"]) < 2.6 for a, b in held), held


def test_a_play_is_replayed_from_the_posture_the_board_last_held():
    """Boot 32's plays after the first of a stream begin where the one before left him: replayed with the keys as they were
    sent, each is within a degree of what he read in pitch, "hi" and the rear-up apart."""
    segs = [s for s in S.load_segments([str(DATA / "rec-card-b32.krec")], tricks=True) if s.play]
    rows = {(r["move"], r["from"]): r["scores"]["model"] for r in S.by_move(segs, {"model": S.Evaluator(segs, 2).predict(D.BODY)})}
    assert len(rows) >= 5 and all(t["rms_pitch"] < 1.0 for (m, _), t in rows.items() if t["n"] and m not in ("hi", "rear_up")), rows
