"""The movement engine's tricks, as the mind makes them
(kernel/mind/engine/paw.h through kilo.engine), judged on the body
model by the laptop's rigid check (kilo.tricks.checks):

- the paw wash: a front paw lifted on three feet and the face washed with it, at every tempo and
  number of strokes the mind may ask, either paw: from STAND and back to it (and from SIT, standing
  up first and sitting back down after), inside the joints' limits; the rigid quasi-static model on Kilo as designed and as recorded: only the feet on the
  floor, the centre of mass inside them by at least 3 mm all along, no topple; the head at least
  HEAD_CLEAR_MM from the front legs, either way the pan turns (the check the original paw lick
  failed: it bumped his head on Kilo);
- played on the trick dynamics (kilo.tricks.dynamics: the servos' lag, the legs' give, friction)
  with its guard: no fall and no stop, in the fit and at the corners of what the recordings allow;
- the stretch (front down, rear up, held, the shake of the rear, back), from STAND and from SIT, at
  every tempo: the same checks, and at least as far inside his feet, with the head at least as far
  from the front legs, as the recorded stretch it replaced;
- the original's tricks (engine/skill.h): the kernel's predictor and the trick dynamics give one verdict on
  each, he goes over or he does not; sitting back onto the hind shoulders' housings, as the recorded rear-up
  did, is not going over.

Simulation only, but for the recorded rear-up (fixtures/rear_up_2026_12_04_b25.json) and paw washes: nothing else here was tried on Kilo.
"""

from __future__ import annotations

from pathlib import Path

import numpy as np
import pytest

from kilo import engine as E
from kilo.measure import score as S
from kilo.planner.model import BodyModel
from kilo.tricks import checks as A
from kilo.tricks import dynamics as D
from kilo.tricks.legacy import POSTURE_DUR_TICKS
from kilo.tricks.model import CANONICAL, JOINT_NAMES, Posture

# the right hind shoulder re-seated, and as the EEPROM has it (it stops at -57)
GEOMETRIES = {"as designed": "reseated", "as recorded": "eeprom"}


@pytest.fixture(scope="module")
def tricks():
    return {(tempo, n): E.paw_wash(tempo, n) for tempo in (0.5, 1.0, 2.0) for n in (1, 3, 8)}


def test_from_stand_and_back(tricks):
    home = A.base_angles("stand")
    for (tempo, n), (t, info) in tricks.items():
        t.validate()
        assert t.frames[-1].angles == home and t.end_posture == Posture.STAND
        assert t.repeats == n and (t.loop_start, t.loop_end) == (3, 4)
        assert t.frames[-1].dur >= POSTURE_DUR_TICKS and t.stop_ticks == POSTURE_DUR_TICKS
        assert t.frames[2].hold >= 20  # the still hold on three feet
        assert info["margin"] >= 7.0 - 0.06 and info["lean_dx"] < 0 and info["lean_roll"] < 0  # back, onto the right
    quick, slow = tricks[(2.0, 3)][0], tricks[(0.5, 3)][0]
    assert sum(f.dur for f in quick.frames) < sum(f.dur for f in slow.frames) / 2


@pytest.mark.parametrize("tempo", [0.75, 2.0])
def test_from_sit_it_stands_up_first_and_sits_back_down(tempo):
    """The random mode sitting (A5) plays the face wash too: up to STAND, the wash, down to SIT, the
    same checks as from STAND on both of the model's geometries."""
    t, info = E.paw_wash(tempo, 2, base="sit")
    t.validate()
    sit, stand = A.base_angles("sit"), A.base_angles("stand")
    assert t.frames[0].angles == stand and t.frames[-1].angles == sit and t.end_posture == Posture.SIT
    assert (t.loop_start, t.loop_end) == (4, 5)
    for servos in GEOMETRIES.values():
        for u in (t, t.mirror()):
            c = A.check(u, "sit", servos)
            assert c.problems() == [], c.problems()
            assert c.head >= A.HEAD_CLEAR_MM and c.drop <= A.DROP_MAX_MM


@pytest.mark.parametrize("geometry", GEOMETRIES)
@pytest.mark.parametrize("side", ["left", "right"])
def test_statically_safe_and_the_head_clear(tricks, geometry, side):
    servos = GEOMETRIES[geometry]
    for t, _ in (tricks[(1.0, 3)], tricks[(2.0, 1)]):
        t = t if side == "left" else t.mirror()
        c = A.check(t, "stand", servos)
        assert c.problems() == [], c.problems()
        assert c.margin >= 3.0 and c.head >= A.HEAD_CLEAR_MM and c.drop <= A.DROP_MAX_MM
        assert c.contacts <= {"lf_foot", "rf_foot", "rb_foot", "lb_foot"}


def _play(t, p):
    return D.simulate(t, p, start=D.STAND, end=D.STAND)


@pytest.mark.parametrize("band", ["fitted", "com_dx_mm+4", "com_dy_mm-3", "slow servos 70+100ms", "softer, further right"])
def test_played_on_the_dynamics(tricks, band):
    p = dict(D.bands())[band]
    t, info = tricks[(1.0, 3)]
    pr = _play(t, p)
    assert pr.fell is None, pr.fell
    up = [c for c in pr.contacts if "lf_foot" not in c]
    assert len(up) * 0.02 > 1.0  # the paw up over a second
    assert np.max(np.abs(pr.roll)) < abs(info["lean_roll"]) + 2.0


# The corners where the hind foot across from the raised left paw comes off the floor as the paw goes up, and for how
# many samples (20 ms each) at most: the centre of mass forward of the model's or to his left.
ROCKS = {"com_dx_mm+4": 2, "com_dy_mm+3": 5, "mu=1.0": 1, "softer, further forward": 2}


def test_on_the_three_other_feet(tricks):
    """On the model the three other feet carry him all the while a paw is up; raising the left one there are corners
    where he rocks onto two for up to 0.1 s, raising the right one none. Whether Kilo does is not recorded: his two
    recorded washes raise the right paw (docs/known-gaps-worklist.md, "The paw wash's left paw")."""
    t, _ = tricks[(1.0, 3)]
    for tt, paw, across in ((t, "lf_foot", "rb_foot"), (t.mirror(), "rf_foot", "lb_foot")):
        others = {"lf_foot", "rf_foot", "rb_foot", "lb_foot"} - {paw}
        rocks = {}
        for name, p in D.bands():
            off = [others - c for c in _play(tt, p).contacts if paw not in c and not others <= c]
            assert all(o == {across} for o in off), (paw, name, off)
            if off:
                rocks[name] = len(off)
        want = ROCKS if paw == "lf_foot" else {}
        assert set(rocks) <= set(want) and all(n <= want[k] for k, n in rocks.items()), (paw, rocks)


def test_the_recorded_paw_wash():
    """Boots 26 and 27: the right paw up. Kilo holds it without a rock (his roll within 0.2 deg over two seconds) and
    leans 1.0 to 1.4 deg less onto the other three than the model."""
    files = [f for f in S.default_files() if Path(f).name in ("rec-card-b26.krec", "rec-card-b27.krec")]
    segs = [s for s in S.load_segments(files, tricks=True) if s.what.startswith("trick:paw_wash")]
    assert len(segs) == 2
    for s in segs:
        pr = S.replay(s, BodyModel())
        assert np.isfinite(pr).all()
        up = slice(*((200, 300) if s.what.endswith("_sit") else (60, 160)))
        kilo, model = s.meas[up, 1][np.isfinite(s.meas[up, 1])], pr[up, 1]
        assert np.ptp(kilo) <= 0.2 and 0.8 < model.mean() - kilo.mean() < 1.6, (s.name, np.ptp(kilo), model.mean(), kilo.mean())


@pytest.mark.slow
def test_played_on_the_dynamics_at_every_corner(tricks):
    for tempo in (0.5, 2.0):
        t, _ = tricks[(tempo, 3)]
        for name, p in D.bands():
            for tt in (t, t.mirror()):
                pr = _play(tt, p)
                assert pr.fell is None, (tempo, name, pr.fell)


# ---- the stretch (kernel/mind/engine/stretch.h) ----------------------------------------------------------
@pytest.fixture(scope="module")
def stretches():
    return {(base, tempo): E.stretch(base, tempo) for base in A.BASES for tempo in (0.5, 0.75, 1.0, 2.0)}


def test_the_stretch_from_its_base_and_back(stretches):
    for (base, tempo), (t, info) in stretches.items():
        t.validate()
        assert t.frames[-1].angles == A.base_angles(base)
        assert t.end_posture == {"sit": Posture.SIT, "stand": Posture.STAND}[base]
        assert t.frames[-1].dur >= POSTURE_DUR_TICKS and t.repeats == 0
        assert 22 <= info["pitch"] <= 27  # front down, rear up: the original's 25 deg nose down
    quick, slow = stretches[("stand", 2.0)][0], stretches[("stand", 0.5)][0]
    assert sum(f.dur + f.hold for f in quick.frames) < sum(f.dur + f.hold for f in slow.frames) / 2


@pytest.mark.parametrize("base", A.BASES)
def test_the_stretch_shakes_its_rear_gently(stretches, base):
    """At the end of the hold both hind feet go a few mm forward and back together, the tail with them,
    everything else held."""
    t, info = stretches[(base, 1.0)]
    hold = t.frames[info["shake_from"] - 1]
    shake = t.frames[info["shake_from"]:-1]
    assert hold.hold >= 40 and len(shake) == 7

    def foot(a, leg):
        at, _, _, _ = D.shape(D.NOMINAL.with_(leg_dz_mm=(0.0,) * 4), {JOINT_NAMES[j]: a[j] for j in CANONICAL})
        return at[f"{leg}_foot"][0], at[f"{leg}_foot"][2]

    xs = []
    for f in shake:
        for j in CANONICAL:
            if JOINT_NAMES[j] not in ("lb_shoulder", "rb_shoulder", "lb_knee", "rb_knee", "tail"):
                assert f.angles[j] == hold.angles[j]
        (x0, z0), (x1, z1) = foot(hold.angles, "lb"), foot(f.angles, "lb")
        assert foot(f.angles, "rb") == (x1, z1)
        assert abs(z1 - z0) < 1.5
        xs.append(x1 - x0)
    swings = xs[:-1]
    assert all(2.5 < abs(x) < 6.0 for x in swings) and abs(xs[-1]) < 1e-9
    assert all(a * b < 0 for a, b in zip(swings, swings[1:]))


# the recorded stretch it replaced: its least margin and the head's least gap
ORIGINAL = {("as designed", "stand"): 34.4, ("as designed", "sit"): 34.4, ("as recorded", "stand"): 32.4,
            ("as recorded", "sit"): 0.1}


@pytest.mark.parametrize("geometry", GEOMETRIES)
@pytest.mark.parametrize("base", A.BASES)
def test_the_stretch_statically_as_safe_as_the_original(stretches, geometry, base):
    """On the rigid model (kilo.tricks.checks): on his feet, the centre of mass over them, no topple past
    DROP_MAX_MM, the head clear of the front legs; and at least the recorded stretch's margin (ORIGINAL)
    and head gap (27.6 mm)."""
    servos = GEOMETRIES[geometry]
    for tempo in (0.5, 1.0, 2.0):
        t, _ = stretches[(base, tempo)]
        c = A.check(t, base, servos)
        assert c.problems() == [], c.problems()
        assert c.contacts <= {"lf_foot", "rf_foot", "rb_foot", "lb_foot"}
        assert c.head >= 27.6 and c.margin >= ORIGINAL[(geometry, base)] - 0.05, (c.head, c.margin)


@pytest.mark.parametrize("band", ["fitted", "com_dx_mm+4", "com_dy_mm-3", "slow servos 70+100ms", "softer, further right"])
def test_the_stretch_on_the_dynamics(stretches, band):
    p = dict(D.bands())[band]
    for base in A.BASES:
        t, _ = stretches[(base, 0.75)]  # the random mode's pace
        start = D.STAND if base == "stand" else D.SIT
        pr = D.simulate(t, p, start=start, end=start)
        assert pr.fell is None, (base, pr.fell)
        assert np.max(np.abs(pr.roll)) < 3.0
        assert max(v[0] for v in pr.torque.values()) < 2.4


# ---- the original's tricks: one verdict (kernel/mind/engine/predict.h against the trick dynamics) ------------
# The kernel's predictor (the rigid rest finder, the nominal model and the centre of mass 3 mm off each way) and
# the trick dynamics (the servos' lag, the legs' give, momentum, friction; the centre of mass at the edges of
# what the recordings allow) say the same of every one of the original's tricks: he goes over, or he does not.
# The predictor's corners are the centre of mass's uncertainty; the dynamics' are its bands of it.
VERDICT_BANDS = ("fitted", "com_dy_mm+3", "com_dy_mm-3", "com_dx_mm+4", "com_dx_mm-4")


@pytest.mark.slow
@pytest.mark.parametrize("name", sorted(__import__("kilo.tricks.skills", fromlist=["x"]).ENGINE_SKILLS))
def test_the_predictor_and_the_dynamics_agree(name):
    t, pred = E.skill(name)
    start = D.STAND if t.end_posture == Posture.STAND else D.SIT
    over = {}
    for band in VERDICT_BANDS:
        p = dict(D.bands())[band]
        pr = D.simulate(t, p, start=start, end=start, t_end=float(D.starts(t)[-1]) + 1.5)
        o = pr.over
        if o is not None:
            over[band] = o
    print(f"\nverdict {name}: predictor tips {int(pred['tips'])} ({pred['why']}; rock: {pred['rock_why']}); "
          f"dynamics {over or 'holds'}")
    assert pred["tips"] == bool(over), (name, pred["why"], over)


def test_sitting_back_on_the_hind_housings_is_not_going_over():
    """The recorded rear-up (fixtures/rear_up_2026_12_04_b25.json): in "tall" the model sits him on his hind
    shoulders' housings, and Kilo sat there in all three plays without going over: the predictor does not call
    it a tip."""
    import json
    from pathlib import Path

    d = json.loads((Path(__file__).parent / "fixtures" / "rear_up_2026_12_04_b25.json").read_text())
    frames = [(f["dur"], f["hold"], f["easing"], f["angles"]) for f in d["frames"]]
    p = E.predict(frames=frames, start="stand")
    assert not p["tips"], p["why"]


@pytest.mark.parametrize("name", sorted(__import__("kilo.tricks.skills", fromlist=["x"]).ENGINE_SKILLS))
def test_every_frame_says_what_he_stands_on(name):
    # the support every key declares is what of the rest's contacts can push (the board balances through it):
    # a foot on the floor in every frame, but where the model has him lying on his back or a side (his attitude
    # past what POSE carries: pitch +-90, roll +-30), where it says nothing can push (0). The original's tricks
    # play from the laptop even when the model says they tip him (their own path), so every one is checked;
    # every move the mind makes is in kernel/host/tests/test_tricks.cpp test_every_move_says_what_he_stands_on.
    t, pred = E.skill(name)
    frames = pred["frames"]
    assert frames, name
    for i, f in enumerate(frames):
        lying = abs(f["pitch"]) > 90 or abs(f["roll"]) > 30
        assert (f["support"] == 0) if lying else (f["support"] & 0xF), (name, i, f["pitch"], f["roll"], f["support"])
