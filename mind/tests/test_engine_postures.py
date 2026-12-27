"""The movement engine's postures as goals, as the mind makes them
(kernel/mind/engine/rest.h and posture.h, through kilo.engine):

- the engine's rest finder (where the body comes to rest on its feet, knees, haunches, belly or tail)
  gives the attitude, margin and contacts of the Python rest finder it was ported
  from (fixtures/rests.json) for the postures and for poses on the way between them, with the servos as asked, as
  Kilo's EEPROM has them and with the right hind shoulder re-seated;
- its moves between STAND, SIT and REST, at every tempo it allows: from the posture and exactly to
  the other one, the weight further inside what carries him than the body's own all-at-once change
  all along (the rigid model, Kilo as designed), nothing but the feet, knees, haunches, belly and
  tail on the floor;
- played on the tricks' dynamics (kilo.tricks.dynamics: the servos' lag, the legs' give, friction)
  with the mind's roll limit: no fall, no stop, no leg servo over TORQUE_MAX, ending where the
  state estimate reads the posture asked for, in the fit and at every corner of what the
  recordings allow; and rocking no more than the body's own change does.

Simulation only: nothing here was tried on Kilo.
"""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from kilo import engine as EN
from kilo.intent import estimate as E
from kilo.tricks import dynamics as D
from kilo.tricks import checks as A
from kilo.protocol import kilo_protocol as P
from kilo.tricks.model import CANONICAL, JOINT_NAMES, Keyframe, Trick

POSTURES = ("stand", "sit", "rest")
PAIRS = [(a, b) for a in POSTURES for b in POSTURES if a != b]
STATE = {"stand": E.State.STANDING, "sit": E.State.SITTING, "rest": E.State.RESTING}
CMD = {"stand": E.Cmd.STAND, "sit": E.Cmd.SIT, "rest": E.Cmd.REST}
TEMPOS = (0.5, 1.0, 1.5)
MARGIN_MM = 7.5      # engine/posture.h kPostureMarginMm
ROLL_MAX = 25.0      # a posture move on the dynamics rolls him under this less 10 deg
TORQUE_MAX = 2.4     # kg cm on a leg servo (rear_up.TORQUE_MAX: 80 % of the estimated stall)
ALLOWED = A.ALLOWED | {"belly_l", "belly_r"}  # what may carry him (rest.h kMayCarry)
RESTS = json.loads((Path(__file__).parent / "fixtures" / "rests.json").read_text())["rests"]


def angles(name: str) -> list[float]:
    """The posture's eleven joints (canonical order) as the body holds them."""
    return [float(a) for a in P.POSTURE_ANGLES[name]]


def joints(a) -> dict:
    return {JOINT_NAMES[j]: float(v) for j, v in zip(CANONICAL, a)}


@pytest.fixture(scope="module")
def moves():
    return {(a, b, t): EN.posture(a, b, t) for a, b in PAIRS for t in TEMPOS}


# ---- the rest finder -------------------------------------------------------------------------------
@pytest.mark.parametrize("servos", ("asked", "eeprom", "reseated"))
def test_rest_finder(servos):
    rows = [r for r in RESTS if r["servos"] == servos]
    assert len(rows) == 21  # the postures, and three poses on the way between each two
    for ref in rows:
        mine = EN.rest(ref["joints"], servos)
        assert abs(mine["pitch"] - ref["pitch"]) < 0.1 and abs(mine["roll"] - ref["roll"]) < 0.1, (ref, mine)
        assert abs(mine["margin"] - ref["margin"]) < 0.2, (ref, mine["margin"])
        assert mine["contacts"] == set(ref["contacts"]), (ref, mine)


def test_sitting_and_lying_as_the_recordings_have_them():
    """TELEMETRY's attitude in SIT and REST, by the engine's model, against Kilo's recordings:
    sitting 26.8 nose up (13 runs, 26.1 to 27.2), level;
    lying 1.4 nose down, either level or rolled 7.6 to his right."""
    sit = EN.rest(angles("sit"), "reseated")
    assert abs(-sit["telemetry"][0] - 26.8) < 1.5 and abs(sit["telemetry"][1]) < 2.0
    assert sit["contacts"] == {"lf_foot", "rf_foot", "rb_foot", "lb_foot"}
    rest = EN.rest(angles("rest"), "reseated")
    assert abs(rest["telemetry"][0] - 1.4) < 1.5 and abs(rest["telemetry"][1] + 7.6) < 1.0
    # the haunches: 2.8 mm off the floor sitting (an estimate of the frame's outline; the legs' give
    # may well put them down)
    assert sit["contacts"].isdisjoint({"haunch_l", "haunch_r"})


# ---- the moves ------------------------------------------------------------------------------------
def test_from_the_posture_exactly_to_the_other(moves):
    for (a, b, tempo), (t, info) in moves.items():
        assert t is not None, (a, b, info)
        t.validate()
        assert [t.frames[-1].angles[j] for j in CANONICAL] == angles(b)
        assert info["margin"] >= MARGIN_MM and info["margin"] >= info["direct"], (a, b, info)
    # the tempo: the same way, twice as long at half the pace
    for a, b in PAIRS:
        slow, quick = moves[(a, b, 0.5)][0], moves[(a, b, 1.0)][0]
        assert [f.angles for f in slow.frames] == [f.angles for f in quick.frames]
        assert abs(sum(f.dur for f in slow.frames) - 2 * sum(f.dur for f in quick.frames)) <= 2


def test_the_ways_the_engine_chose(moves):
    info = {(a, b): moves[(a, b, 1.0)][1] for a, b in PAIRS}
    t = {(a, b): moves[(a, b, 1.0)][0] for a, b in PAIRS}
    # stand <-> sit: all at once, over the body's own 25 ticks
    for k in (("stand", "sit"), ("sit", "stand")):
        assert info[k]["stages"] == 1 and t[k].frames[0].dur == 25
    # up from rest: the hind legs first; down to it: the front first
    assert info[("rest", "stand")]["plan"].startswith("hind shoulders+hind knees, then front")
    assert info[("stand", "rest")]["plan"].startswith("front shoulders+front knees, then hind")
    # between sitting and resting: through standing
    assert info[("sit", "rest")]["via"] == "stand" and info[("rest", "sit")]["via"] == "stand"


def _all_at_once(a: str, b: str) -> Trick:
    """The body's own posture change: every joint straight to the posture over POSTURE_TICKS, eased."""
    return Trick(f"body_{a}_to_{b}", (Keyframe.from_joints(joints(angles(b)), dur=25, hold=5),))


@pytest.mark.parametrize("geometry", ["as designed", "as recorded"])
def test_statically_further_inside_than_the_bodys_own_change(moves, geometry):
    servos = "reseated" if geometry == "as designed" else "eeprom"
    for a, b in PAIRS:
        t, _ = moves[(a, b, 1.0)]
        way = A.check(t, a, servos)
        m, touched, old = way.margin, way.contacts, A.check(_all_at_once(a, b), a, servos).margin
        assert touched <= ALLOWED, (a, b, touched - ALLOWED)
        assert m >= old - 0.05, (a, b, m, old)
        if geometry == "as designed":
            assert m >= MARGIN_MM - 0.3, (a, b, m)
        else:
            assert m >= 0, (a, b, m)  # the EEPROM's right hind shoulder (before the re-seat): at rest throughout


def _judge(t: Trick, a: str, b: str, p: D.Params) -> dict:
    pr = D.simulate(t, p, start=joints(angles(a)), end=joints(angles(b)))
    n = len(pr.t)
    tail = slice(max(n - 25, 0), n)
    nose, roll = float(np.mean(pr.nose_up[tail])), float(np.mean(pr.roll[tail]))
    ans = E.classify(E._a16(-nose), E._a16(roll), CMD[b], STATE[a])
    touched = set().union(*pr.contacts) if pr.contacts else set()
    torque = max((v[0] for v in pr.torque.values()), default=0.0)
    return {"fell": pr.fell, "state": ans.state, "touched": touched, "torque": torque,
            "max_roll": float(np.max(np.abs(pr.roll)))}


def _ok(r: dict, b: str) -> list[str]:
    bad = []
    if r["fell"] is not None:
        bad.append(f"fell at {r['fell']:.2f} s")
    if r["state"] != STATE[b]:
        bad.append(f"ends {r['state'].name}")
    if r["touched"] - ALLOWED:
        bad.append(f"touches {sorted(r['touched'] - ALLOWED)}")
    if r["torque"] > TORQUE_MAX:
        bad.append(f"a servo carries {r['torque']:.2f} kg cm")
    return bad


@pytest.mark.parametrize("tempo", TEMPOS)
def test_played_on_the_dynamics(moves, tempo):
    for a, b in PAIRS:
        t, _ = moves[(a, b, tempo)]
        r = _judge(t, a, b, D.NOMINAL)
        assert _ok(r, b) == [], (a, b, tempo, _ok(r, b))
        assert r["max_roll"] < ROLL_MAX - 10, (a, b, tempo, r["max_roll"])
        if tempo == 1.0:
            # rolls about as much as the body's own change: lying down both end rolled 6 deg onto three
            # feet (REST's left hind knee stops short), the engine's way 1.0 deg past that on the way, the
            # same elsewhere
            old = _judge(_all_at_once(a, b), a, b, D.NOMINAL)
            assert r["max_roll"] <= old["max_roll"] + 1.5, (a, b, r["max_roll"], old["max_roll"])


@pytest.mark.slow
def test_played_on_the_dynamics_at_every_corner(moves):
    for tempo in (1.0, 1.5):
        for a, b in PAIRS:
            t, _ = moves[(a, b, tempo)]
            for name, p in D.bands():
                r = _judge(t, a, b, p)
                assert _ok(r, b) == [], (a, b, tempo, name, _ok(r, b))
