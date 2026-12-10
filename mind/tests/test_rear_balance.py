"""The board's balance on the hind feet and the tail's tip, played on the trick dynamics with the board's own
code in the loop (kilo.tricks.board: body/test/core_harness.cpp; kilo.tricks.dynamics simulate(board=...)).

The rear-up's stand rests on the two hind feet and the tail's tip. The board corrects the roll there by
drawing the raised side's hind foot up (body/src/core/stream.cpp tripod_leg), at half the mind's Kp
([balance] tripod_share_256). On the stand as planned the hind legs are nearly straight and the left hind
knee is 5 deg from the end of its servo's travel (Kilo's calibration), so the board can take back about a
degree: these tests hold that it acts the right way, stops at the travel without winding up or swinging the
leg, never makes the lean worse, and leaves a leg that gives way to the mind's watch as before. On a stand
whose hind knees can fold (sh 20, kn -70: the same frames otherwise; not a design, a probe of the mechanism)
it takes about half the lean back without overshooting.

Simulation only: nothing here has run on Kilo. The dynamics do not model a servo giving way beyond its
compliance (docs/known-gaps-worklist.md items 2, 7).
"""

from __future__ import annotations

import shutil
from dataclasses import replace

import numpy as np
import pytest

from kilo import engine as E
from kilo.protocol import kilo_protocol as P
from kilo.tricks import dynamics as D
from kilo.tricks import model as M
from kilo.tricks.board import TRIPOD, Board
from kilo.vbody.core import BUILD_SCRIPT

pytestmark = pytest.mark.skipif(
    not BUILD_SCRIPT.exists() or shutil.which("g++") is None or shutil.which("gcc") is None,
    reason="needs g++/gcc for the body core")

N = D.NOMINAL
KP = 0.99  # the mind's SET_BALANCE Kp on Kilo (kernel/src/kernel.cpp)


def _give(x: float) -> tuple:
    g = dict(N.give)
    for j in ("rb_shoulder", "rb_knee"):
        g[j] = g.get(j, 1.0) * x
    return tuple(g.items())


CASES = {"nominal": N, "com 5 right": N.with_(com_dy=N.com_dy - 5), "rb give 1.5": N.with_(give=_give(1.5)),
         "rb give 2": N.with_(give=_give(2.0))}


def _rear(bent: bool):
    t, info = E.rear()
    if bent:
        fr = []
        for kf in t.frames:
            a = list(kf.angles)
            if a[M.JOINT_IDS["rb_knee"]] == -110:
                for n, v in (("rb_shoulder", 20), ("lb_shoulder", 20), ("rb_knee", -70), ("lb_knee", -70)):
                    a[M.JOINT_IDS[n]] = v
            fr.append(replace(kf, angles=tuple(a)))
        t = replace(t, frames=tuple(fr))
    pred = E.predict(frames=[(k.dur, k.hold, k.to_wire().flags, k.to_wire().ang) for k in t.frames], start="stand")
    track = [-f["pitch"] for f in pred["frames"]] if bent else list(info["predicted"])
    return t, pred, track


@pytest.fixture(scope="module")
def planned():
    return _rear(False)


@pytest.fixture(scope="module")
def bent():
    return _rear(True)


def play(rear, case: str, kp: float | None):
    t, pred, track = rear
    p = CASES[case]
    st = D.starts(t)
    b = Board(t, pred, track=track, kp=kp, czp=p.czp)
    try:
        pr = D.simulate(t, p, end=D.STAND, t_end=float(st[6]), board=b, roll_max=9.0)
    finally:
        b.close()
    k = np.array([g["k"] for g in b.log]) * D.TICK_S
    on = (k >= st[4] + t.frames[4].dur * D.TICK_S) & (k < st[5])  # the stand: frame "rear"'s hold
    w = pr.window(st[4] + 0.3, st[5])
    return {"pr": pr, "roll": pr.roll[w], "nose": pr.nose_up[w], "corr": np.array([g["corr"][0] for g in b.log])[on] / 16,
            "cut_lb": np.array([g["limited"] & P.LimitedFlags.LB for g in b.log])[on],
            "out": np.array([g["out"] for g in b.log])[on] / 16, "support": np.array([g["support"] for g in b.log])[on]}


def test_the_stand_asks_for_the_tripods_balance(planned):
    """The predictor has him on the hind feet and the tail alone from the stand to the fold; the keys there
    carry BALANCE and the support RB LB TAIL, and the stand's 59.5 deg nose up (past what POSE once carried)."""
    t, pred, track = planned
    on = [i for i, f in enumerate(pred["frames"]) if f["tripod"]]
    assert on == list(range(4, 11)), on  # rear, stretch, bat_l, unbat, bat_r, unbat, fold
    b = Board(t, pred, track=track, kp=KP)
    try:
        per = {}
        i = 0
        for f, kf in enumerate(t.frames):
            for _ in range(2 if kf.hold else 1):
                per.setdefault(f, []).append(b.keys[i][1])
                i += 1
        for f, keys in per.items():
            for m in keys:
                bal = bool(m.flags & P.PoseFlags.BALANCE)
                if f in on:
                    assert bal and m.support == TRIPOD and m.pitch == round(-track[f] * 16) < -50 * 16, (f, m)
                else:
                    assert m.support == 0 and bal == pred["frames"][f]["four_feet"], (f, m)
    finally:
        b.close()


def test_the_model_exact_the_balance_does_nothing(planned):
    """With the model exact the board corrects nothing on the stand and the play is the one without it."""
    on, off = play(planned, "nominal", KP), play(planned, "nominal", None)
    assert np.all(on["support"] == int(TRIPOD)) and np.all(np.abs(on["corr"]) < 0.07)
    assert np.max(np.abs(on["roll"] - off["roll"])) < 0.05 and on["pr"].fell is None


def test_leaning_right_on_the_planned_stand_the_left_knee_runs_out(planned):
    """The centre of mass 5 mm right of the model's: he leans 4.4 deg right on the stand. The board draws the
    left hind foot up (a positive correction) until the left knee reaches the end of its servo's travel, about
    1 mm up; there the correction stops (no wind-up), and the lean is no worse, about a degree better."""
    on, off = play(planned, "com 5 right", KP), play(planned, "com 5 right", None)
    lean_on, lean_off = on["roll"][-25:].mean(), off["roll"][-25:].mean()
    assert lean_off < -4
    assert on["corr"].max() > 0.3 and on["corr"].min() >= -0.07 and on["corr"].max() < 1.5
    assert on["cut_lb"].mean() > 0.5  # TELEMETRY limited LB most of the stand: the knee at its travel
    lb_knee = on["out"][:, 10]
    assert lb_knee.min() > -116.5  # never past the travel's end (about -115 with Kilo's calibration)
    assert lean_off - 0.05 <= lean_on <= lean_off + 1.5


def test_a_right_leg_that_gives_way_is_stopped_as_before(planned):
    """The right hind leg twice as soft: he goes over to his right with or without the balance (it has no
    room to stop it), and the mind's roll guard stops the play at the same moment."""
    on, off = play(planned, "rb give 2", KP), play(planned, "rb give 2", None)
    assert on["pr"].stopped is not None and off["pr"].stopped is not None
    assert abs(on["pr"].stopped[0] - off["pr"].stopped[0]) <= 0.04


def test_with_room_to_fold_the_lean_is_taken_back(bent):
    """A stand whose hind knees can fold (a probe, not the planned stand): the centre of mass 5 mm right, the
    lean on the stand is taken back by more than a third; the right hind leg 1.5 times as soft, by more than
    a third, without overshooting to the other side."""
    for case in ("com 5 right", "rb give 1.5"):
        on, off = play(bent, case, KP), play(bent, case, None)
        lean_on, lean_off = on["roll"][-25:].mean(), off["roll"][-25:].mean()
        assert lean_off < -3, case
        assert lean_on > lean_off * 2 / 3 and on["roll"].max() < 1.0 and on["pr"].fell is None, (case, lean_on, lean_off)
        assert not np.any(on["cut_lb"]), case
