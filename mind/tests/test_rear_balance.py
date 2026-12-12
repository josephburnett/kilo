"""The board's balance on the hind feet and the tail's tip, played on the trick dynamics with the board's own
code in the loop (kilo.tricks.board: body/test/core_harness.cpp; kilo.tricks.dynamics simulate(board=...)).

The rear-up's stand rests on the two hind feet and the tail's tip. The board corrects the roll there by
drawing the raised side's hind foot up (body/src/core/stream.cpp tripod_leg), at half the mind's Kp
([balance] tripod_share_256), outside its dead band ([balance] deadband_deg). The planner keeps the stand's
hind joints room to do that for the lean the model says he stands with ([model.correction] tripod_lean_deg;
engine/rear.h). On the stand as planned (hind legs 45 / -80, 68.5 deg nose up) these tests hold that the
balance takes about half of that lean back on either side, never overshoots, keeps the leaned-on hind servo
under what it holds, and that the board's own fall reflex (on the tripod: [fall] tripod_pitch_deg) never
trips; and that a leg that gives way is still left to the mind's watch. On the stand it replaced (hind legs
45 / -110, the knees folded back near the end of their travel: the planner refuses it now) the balance can
take back about a degree before the left knee's servo runs out.

Simulation only: nothing here has run on Kilo. The dynamics do not model a servo giving way beyond its
compliance (docs/known-gaps-worklist.md items 2, 3).
"""

from __future__ import annotations

import shutil
from dataclasses import replace

import numpy as np
import pytest

from kilo import engine as E
from kilo.planner.model import BodyModel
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
MODEL = BodyModel()
LEVEL = 0.5  # the roll TELEMETRY reads on the stand with the model exact (the IMU's offset)


def _give(x: float) -> tuple:
    g = dict(N.give)
    for j in ("rb_shoulder", "rb_knee"):
        g[j] = g.get(j, 1.0) * x
    return tuple(g.items())


# the centre of mass 6 mm aside leans the stand as planned about 4.3 deg off level without the balance (more
# than tripod_lean_deg, the most seen), either way
CASES = {"nominal": N, "com 6 right": N.with_(com_dy=N.com_dy - 6), "com 6 left": N.with_(com_dy=N.com_dy + 6),
         "com 5 right": N.with_(com_dy=N.com_dy - 5), "rb give 2": N.with_(give=_give(2.0))}


def _rear(old: bool):
    t, info = E.rear()
    if old:  # the stand it replaced: the hind knees folded back to -110 on the same frames
        stand = t.frames[info["top_frame"]].angles
        fr = []
        for kf in t.frames:
            a = list(kf.angles)
            if all(a[M.JOINT_IDS[n]] == stand[M.JOINT_IDS[n]] for n in ("rb_shoulder", "rb_knee")):
                for n, v in (("rb_knee", -110), ("lb_knee", -110)):
                    a[M.JOINT_IDS[n]] = v
            fr.append(replace(kf, angles=tuple(a)))
        t = replace(t, frames=tuple(fr))
    pred = E.predict(frames=[(k.dur, k.hold, k.to_wire().flags, k.to_wire().ang) for k in t.frames], start="stand")
    track = [-f["pitch"] for f in pred["frames"]] if old else list(info["predicted"])
    return t, info, pred, track


@pytest.fixture(scope="module")
def planned():
    return _rear(False)


@pytest.fixture(scope="module")
def old():
    return _rear(True)


def play(rear, case: str, kp: float | None):
    t, info, pred, track = rear
    p = CASES[case]
    st = D.starts(t)
    b = Board(t, pred, track=track, kp=kp, czp=p.czp)
    try:
        pr = D.simulate(t, p, end=D.STAND, t_end=float(st[-1]) + 0.5, board=b, roll_max=9.0)
    finally:
        b.close()
    k = np.array([g["k"] for g in b.log]) * D.TICK_S
    top, down = info["top_frame"], info["down_frame"]
    arrive = st[top] + t.frames[top].dur * D.TICK_S
    on = (k >= arrive) & (k < st[top + 1])  # the stand: frame "rear"'s hold
    w = pr.window(st[top] + 0.3, st[top + 1])
    stand = pr.window(arrive, st[down])  # from the stand's key to the way down
    settled = pr.window(st[top + 1], st[down])  # the stretch, the bats and the fold
    return {"pr": pr, "roll": pr.roll[w], "nose": pr.nose_up[w], "corr": np.array([g["corr"][0] for g in b.log])[on] / 16,
            "cut_lb": np.array([g["limited"] & P.LimitedFlags.LB for g in b.log])[on],
            "out": np.array([g["out"] for g in b.log])[on] / 16, "support": np.array([g["support"] for g in b.log])[on],
            "board_fell": max(g["fall"] for g in b.log), "stand_roll": pr.roll[stand],
            "over_s": {j: float(np.sum(v[stand] > MODEL.hold_kgcm)) * 0.02 for j, v in pr.servo.items()
                       if j[:2] in ("rb", "lb")},
            "settled": {j: float(v[settled].max()) for j, v in pr.servo.items() if j[:2] in ("rb", "lb")},
            "end_roll": float(pr.roll[settled][-10:].mean())}


def test_every_key_says_what_he_stands_on(planned):
    """Every key declares what the model has him on there (the board balances through it): the hind feet and the
    tail alone from the stand to the fold (the support RB LB TAIL, the stand's 68.5 deg nose up), the feet
    (and the tail's tip) everywhere else; no key declares nothing."""
    t, info, pred, track = planned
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
                # every key says what the model has him on there; never nothing
                assert m.support == pred["frames"][f]["support"] and m.support & 0xF, (f, m)
                if f in on:
                    assert m.support == TRIPOD and m.pitch == round(-track[f] * 16) < -66 * 16, (f, m)
    finally:
        b.close()


def test_the_model_exact_the_balance_does_nothing(planned):
    """With the model exact the board corrects nothing on the stand and the play is the one without it; the
    board's fall reflex (on the tripod, past [fall] tripod_pitch_deg nose up) never trips, though the stand is
    past [fall] deg's 75 with the rise's overshoot and the watch's band."""
    on, off = play(planned, "nominal", KP), play(planned, "nominal", None)
    assert np.all(on["support"] == int(TRIPOD)) and np.all(np.abs(on["corr"]) < 0.07)
    assert np.max(np.abs(on["roll"] - off["roll"])) < 0.05 and on["pr"].fell is None and on["board_fell"] == 0
    assert 63 < on["nose"].mean() < 68  # the legs' give: 2 to 5 deg under the model's 68.5


@pytest.mark.parametrize("case", ["com 6 right", "com 6 left"])
def test_the_lean_he_stands_with_is_taken_back(planned, case):
    """The centre of mass 6 mm aside: without the balance he stands leaned about 4.3 deg off level (more than
    tripod_lean_deg) for the whole stand, and the hind shoulder he leans to carries 0.92 kg cm, past hold_kgcm
    for 2.7 s (on Kilo it would give way: hold_over_s). With the balance the raised side's foot comes up, the
    lean is taken back by about half (to about 2 deg: the dead band), never past level by more than a degree,
    the knee never runs to the end of its travel, the shoulder he leans to carries 0.65 once settled and is
    past hold_kgcm only in the rise's last 0.3 s; nothing stops the play and the board's reflex never trips."""
    on, off = play(planned, case, KP), play(planned, case, None)
    side = -1 if "right" in case else 1
    loaded = "rb_shoulder" if side < 0 else "lb_shoulder"
    lean_off, lean_on = side * (off["end_roll"] - LEVEL), side * (on["end_roll"] - LEVEL)
    assert lean_off > MODEL.tripod_lean_deg, lean_off
    assert lean_on < lean_off * 0.6 and lean_on > 0.5, (lean_on, lean_off)
    assert side * (on["stand_roll"] - LEVEL).min() > -1.0  # no overshoot past level
    assert not np.any(on["cut_lb"]) and np.all(on["support"] == int(TRIPOD))
    assert off["over_s"][loaded] > MODEL.hold_over_s and off["settled"][loaded] > MODEL.hold_kgcm
    assert on["over_s"][loaded] < 0.4 and on["settled"][loaded] < MODEL.hold_kgcm - 0.15
    for r in (on, off):
        assert r["pr"].stopped is None and r["pr"].fell is None and r["board_fell"] == 0


def test_a_right_leg_that_gives_way_is_stopped_as_before(planned):
    """The right hind leg twice as soft: he rolls past the mind's roll watch in the rise, before the stand's
    key (the balance on the tripod acts from it), with or without the balance, and the watch stops the play at
    the same moment. The dynamics then have him go over onto his back on the way down; the board's reflex
    calls it a fall, as before, and the mind's get-up follows on Kilo."""
    on, off = play(planned, "rb give 2", KP), play(planned, "rb give 2", None)
    assert on["pr"].stopped is not None and off["pr"].stopped is not None
    assert abs(on["pr"].stopped[0] - off["pr"].stopped[0]) <= 0.04


def test_without_the_room_the_knee_runs_out(old):
    """The stand it replaced (hind legs 45 / -110, 59.5 deg nose up): the centre of mass 5 mm right of the
    model's, he leans 4.4 deg right on the stand. The board draws the left hind foot up (a positive
    correction) until the left knee reaches the end of its servo's travel, about 1 mm up; there the correction
    stops (no wind-up), and the lean is no worse, about a degree better. The planner refuses that stand now
    (engine/rear.h: under a degree of room, E.tripod's room)."""
    t, info, pred, track = old
    stand = [t.frames[4].angles[j] for j in M.CANONICAL]
    assert E.tripod(stand)["room"] < 1.0 < MODEL.tripod_lean_deg
    on, off = play(old, "com 5 right", KP), play(old, "com 5 right", None)
    lean_on, lean_off = on["roll"][-25:].mean(), off["roll"][-25:].mean()
    assert lean_off < -4
    assert on["corr"].max() > 0.3 and on["corr"].min() >= -0.07 and on["corr"].max() < 1.5
    assert on["cut_lb"].mean() > 0.5  # TELEMETRY limited LB most of the stand: the knee at its travel
    lb_knee = on["out"][:, 10]
    assert lb_knee.min() > -116.5  # never past the travel's end (about -115 with Kilo's calibration)
    assert lean_off - 0.05 <= lean_on <= lean_off + 1.5
