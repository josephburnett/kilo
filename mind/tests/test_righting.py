"""kilo.tricks.righting: Kilo lying down in the dynamics on the one body model, the recorded falls and get-ups,
and what the model reproduces of them."""

import math
from pathlib import Path

import numpy as np
import pytest

from kilo.calibration import POSTURES
from kilo.tricks import dynamics as D
from kilo.tricks import righting as R

REPO = Path(__file__).resolve().parents[2]


# ---- the body's rc ----------------------------------------------------------------------------------
def test_rc_ticks_are_the_old_bodys():
    """RC_TICKS: the dur and hold of the three rc rows posture.cpp had until protocol 3.0 (the body's
    get-up is gone; the recordings of its tries are what kilo.tricks.righting studies)."""
    assert R.RC_TICKS == ((11, 30), (5, 25), (18, 0))
    assert R.RC_MOVES_S == pytest.approx(1.78)


def test_rc_mirrored_swaps_the_sides():
    a, b = R.rc_frames(False), R.rc_frames(True)
    for (ja, da, ha), (jb, db, hb) in zip(a, b):
        assert (da, ha) == (db, hb)
        assert jb["head_pan"] == -ja["head_pan"] and jb["tail"] == -ja["tail"] and jb["head_tilt"] == ja["head_tilt"]
        for x, y in (("lf", "rf"), ("lb", "rb")):
            for part in ("shoulder", "knee"):
                assert jb[f"{x}_{part}"] == ja[f"{y}_{part}"] and jb[f"{y}_{part}"] == ja[f"{x}_{part}"]
    # as written it lifts the RIGHT legs (the body: "pushes with the right legs", for the right side down)
    assert a[1][0]["rf_shoulder"] == -99 and a[1][0]["rb_shoulder"] == 115


# ---- TELEMETRY's attitude as a vector -----------------------------------------------------------------
@pytest.mark.parametrize("pitch,roll,what", [
    (2.0, -0.4, "upright"), (-172.7, -177.5, "on his back"), (178.6, -115.8, "on his right side, rolled toward his back"),
    (176.6, 118.4, "on his left side, rolled toward his back"), (1.9, 51.4, "leaning on his left side, feet down"),
    (0.0, 90.0, "on his left side"), (80.0, 0.0, "nose down"), (-80.0, 0.0, "tail down")])
def test_up_of_and_lying(pitch, roll, what):
    up = R.up_of(pitch, roll)
    assert np.linalg.norm(up) == pytest.approx(1.0)
    assert R.lying(up) == what
    p2, r2 = R.telemetry_of(up)
    assert R.angle(R.up_of(p2, r2), up) < 1e-6          # the round trip (the angles wrap at 180)


def test_up_conventions():
    assert R.up_of(0, 0) == pytest.approx([0, 0, 1])
    assert R.up_of(0, 90)[1] < -0.99                      # left side down: up points to his right (y is left)
    assert R.up_of(30, 0)[0] < 0                          # nose down: up points toward the tail
    assert R.up_of(-180, 180)[2] == pytest.approx(-1.0)   # on his back
    assert R.upright(R.up_of(5, -15)) and not R.upright(R.up_of(5, -25))
    for up in (R.up_of(-172.7, -177.5), R.up_of(176.6, 118.4), np.array([0.0, 0.0, 1.0])):
        Rm = R.r0_for(up)
        assert Rm @ Rm.T == pytest.approx(np.eye(3), abs=1e-9) and np.linalg.det(Rm) == pytest.approx(1.0)
        assert Rm[2] == pytest.approx(up / np.linalg.norm(up))


# ---- the recorded falls ----------------------------------------------------------------------------
def test_the_fixture_is_what_the_docs_say():
    fx = R.fixture()
    falls = fx["falls"]
    assert len(falls) == 9
    tries = [(f, t) for f in falls for t in f["tries"]]
    assert len(tries) == 12
    floor = [(f, t) for f, t in tries if f["floor"]]
    assert len(floor) == 6 and all(t["start_lying"] != "upright" for _, t in floor)
    assert sum(t["righted"] for _, t in floor) == 4
    # every try that began upright, and nothing else that ended upright after a failed try, is in a hand
    assert all(not f["floor"] for f, t in tries if t["start_lying"] == "upright")
    # a pitch fall is not tried
    assert [f["ended"] for f in falls if f["fell_arg"] in (2, -2)] == ["RECOVERY_FAILED"]
    # the two that began alike and ended differently
    a = next(t for f, t in floor if f["uptime_s"] == 119.82 and t["n"] == 1)
    b = next(t for f, t in floor if f["uptime_s"] == 119.82 and t["n"] == 3)
    assert R.angle(R.up_of(*a["start"]), R.up_of(*b["start"])) < 2.0 and a["mirrored"] and b["mirrored"]
    assert not a["righted"] and b["righted"]
    # a successful try is over as soon as the body can say so: 1.78 s of moves and 0.5 s level
    assert all(t["lasted_s"] == pytest.approx(2.24, abs=0.05) for _, t in floor if t["righted"])
    assert "floor" in R.falls_table() or "IN A HAND" in R.falls_table()


# ---- the simulator lying down --------------------------------------------------------------------
def test_simulate_is_unchanged_without_a_lying_start():
    """R0 and kin default to what dynamics.simulate always did (the tricks' checks rest on it)."""
    fr = [(dict(D.STAND, lf_knee=40.0), 5, 5)]
    a = D.simulate(fr, D.NOMINAL, t_end=0.3)
    b = D.simulate(fr, D.NOMINAL, t_end=0.3, R0=None, kin=D.Kin(D.NOMINAL))
    assert np.array_equal(a.nose_up, b.nose_up) and np.array_equal(a.roll, b.roll)
    assert len(a.up) == len(a.t) and a.up[0][2] > 0.99


def test_kin_lying_has_a_head_that_moves_and_hips():
    kin = R.KinLying(D.NOMINAL)
    q = dict(D.STAND)
    P, c, I = kin.state(q)
    assert len(P) == kin.n == len(kin.labels) == len(kin.radius)
    assert not any(lb.startswith("nose_") for lb in kin.labels)
    for lb in R.HEAD_LABELS + ("lf_hip", "rb_hip"):
        assert lb in kin.labels
    i = kin.labels.index("muzzle_l")
    j = kin.labels.index("ear_l")
    P2, c2, _ = kin.state(dict(q, head_pan=60.0))
    assert P2[i][1] - P[i][1] > 20.0                                  # the muzzle swings left...
    assert 0.3 < c2[1] - c[1] < 3.0 and c2[0] < c[0]                  # ...and the head's mass with it
    assert kin.internal and not D.Kin(D.NOMINAL).__dict__.get("internal", False)
    P3, _, _ = kin.state(dict(q, head_tilt=-70.0))
    assert P3[i][2] < P[i][2] - 20.0 and P3[j][0] > P[j][0]          # nose down, ears forward
    # the feet, knees and tail are dynamics.Kin's own; the hips, the knees and the top edges the model's
    P0, _, _ = D.Kin(D.NOMINAL).state(q)
    assert P[:9] == pytest.approx(P0[:9])
    from kilo.planner.model import BodyModel
    o = BodyModel().outline
    assert kin.radius[kin.labels.index("lf_hip")] == o.hip_r_mm and kin.radius[kin.labels.index("rb_knee")] == o.knee_r_mm
    top = P[kin.labels.index("top_l")]
    assert top[1] == pytest.approx(o.top_half_width_mm) and top[2] == pytest.approx(o.pi_top_z_mm)
    assert R.LYING.mu == o.floor_mu


def test_on_his_back_the_model_lies_as_kilo_lay():
    """The rear-up falls ended on his back, 7 degrees nose up: the model stays there."""
    fall = R.fixture()["falls"][0]
    tr = fall["tries"][0]
    up0 = R.up_of(*tr["start"])
    st = R.start_joints(fall, 1)
    pr = D.simulate([(st, 1, 0)], R.LYING, start=st, settle_s=1.0, t_end=0.1, R0=R.r0_for(up0),
                    kin=R.KinLying(R.LYING))
    assert R.angle(np.array(pr.up[-1]), up0) < 8.0
    assert R.lying(np.array(pr.up[-1])) == "on his back"


def test_start_joints():
    fx = R.fixture()
    assert R.start_joints(fx["falls"][0], 1) == R.REAR_UP_READY
    b8 = next(f for f in fx["falls"] if f["uptime_s"] == 114.44)
    assert R.start_joints(b8, 1)["rb_shoulder"] == -80            # he was sitting (SIT's hind shoulders at their limit)
    b8b = next(f for f in fx["falls"] if f["uptime_s"] == 119.82)
    assert R.start_joints(b8b, 1)["lf_knee"] == 30                # standing
    assert R.start_joints(b8b, 2) == R.rc_frames(True)[-1][0]     # after a try: rc's last frame, as mirrored
    sj = R.stance_joints()
    assert sj["lf_shoulder"] == pytest.approx(sj["rf_shoulder"]) and abs(sj["lf_shoulder"]) < 60


# ---- the slow kick of boots 16 and 19, kept for its recordings ----------------------------------------
def test_the_kick_is_the_one_played_on_kilo():
    """KICK_ROWS: the back move B1 played on boots 16 and 19 (the quasi-static righting move the get-up
    replaced), and how far the model turns him with it: about twice what Kilo turned (31-33 deg): a thing
    the model does not reproduce."""
    assert R.KICK_ROWS[0] == (0, 0, 0, -90, 30, -30, 90, 70, 30, -30, -70)
    assert R.KICK_ROWS[1][7] == 0 and R.KICK_ROWS[1][10] == 0 and R.KICK_TICKS == ((30, 25), (3, 25), (25, 25))
    turn, end = R.kick_replay()
    assert 50.0 < turn < 75.0 and turn > 1.5 * R.KICK_TURN_DEG[1]


# ---- the model against every recorded floor try ----------------------------------------------------------
def test_the_model_against_the_recordings():
    """The fit's numbers in [model], pinned: the pop's six tries end as Kilo's did (over his left he stalls, 58
    short of upright where Kilo stalled 88.6 short; over his right he gets up, five of five), the roll through
    each throw within 8 deg rms of Kilo's; the push's fastest turn faster than Kilo's on every try (the model
    320 to 343 deg/s, Kilo 260 to 327: the throw is stronger in the model) and within 25 % of it; rc's four
    floor get-ups get him up; what it does NOT reproduce: rc's two mirrored failures of boot 8 (the model gets
    him up) and the slow kick (twice Kilo's turn)."""
    c = R.check(workers=4)
    assert [(x["left"], x["righted"], x["kilo_righted"]) for x in c["pops"]] == \
        [(True, False, False)] + [(False, True, True)] * 5
    left, *right = c["pops"]
    assert 45 <= left["best"] <= 100 and all(x["best"] < 5 for x in right)
    for x in c["pops"]:
        assert x["rms"] < 8.0 and 0 < x["push"] - x["kilo_push"] < 0.25 * x["kilo_push"]
    rc = c["rc"]
    assert len(rc) == 6 and all(r.righted for r in rc if r.recorded_righted)
    assert [r.righted for r in rc if not r.recorded_righted] == [True, True]
    assert max(r.rest_err for r in rc) < 10.0 and max(r.torque for r in rc) < 1.0
    assert 50.0 < c["kick"][0] < 75.0
    assert "the slow kick" in R.check_table(c)


# ---- the pop's tries on Kilo, left against right (boot 20) ------------------------------------------------
def test_the_recorded_pops():
    """POPS (boot 20, from his back leaning 3 deg left): over his left side he stalled 88.6 short of upright,
    over his right he got up. The two throws turned him alike, within 3 deg, until 0.52 s after the throw began,
    and parted from 0.6 s: when the throwing legs finish their last degrees (16 ticks, then the servos' 50 + 70
    ms). Boots 26 and 28: over his right four times more, up every time. The pack does not decide it: the left
    failure was on the fullest pack of all six (7934 mV before it), the right ones up from 7397 to 7740."""
    ps = R.pops()
    assert [(p["left"], p["righted"]) for p in ps] == [(True, False)] + [(False, True)] * 5
    assert ps[0]["best_to_go"] == pytest.approx(88.6, abs=0.1) and all(p["best_to_go"] < 5.0 for p in ps[1:])
    assert ps[0]["batt_mv"][0] == max(p["batt_mv"][0] for p in ps) and min(p["batt_mv"][0] for p in ps[1:]) < 7400
    left, right = (R.kilo_pop_to_go(p) for p in ps[:2])
    for t, a, b in zip(R.POP_TRACE_S, left, right):
        if t <= 0.52:
            assert abs(a - b) < 3.5
        elif t >= 0.6:
            assert a - b > 5.0
    assert 250 < R.push_rate(R.POP_TRACE_S, left) < R.push_rate(R.POP_TRACE_S, right) < 330


def test_the_left_hind_stops_short():
    """The throw asks the throwing hind shoulder for 97 (as far as the re-seated right one reaches); mirrored onto
    the left, Kilo's calibration's pulse window stops that servo at 91.3 ([model.servo] czp 82 for joint 11), so the
    left throw's hind leg ends 6 degrees short. In the fitted model that decides boot 20's left try: with the left
    hind reaching 97 the same throw gets him up."""
    from kilo import engine as E
    from kilo.tricks import stance as T
    assert E.pop(windup=1.0)["frames"][2][0]["rb_shoulder"] == 97.0
    # the engine builds each side to the reach of the servos that play it: over his left the
    # throw asks the left hind for 91 (and the left front for -99, rc's); boot 20 asked it for 97
    left_thr = E.pop(left=True, windup=1.0)["frames"][2][0]
    assert (left_thr["rb_shoulder"], left_thr["rf_shoulder"]) == (91.0, -99.0)
    assert R.pop_frames(True, 1.0, as_boot20=True)[0][2][0]["lb_shoulder"] == 97.0
    assert E.pop(left=True, windup=1.0, czp={11: R.LB_97_CZP})["frames"][2][0]["rb_shoulder"] == 97.0
    assert T.reach(10, D.NOMINAL.czp)[1] == pytest.approx(97.1, abs=0.1)
    assert T.reach(11, D.NOMINAL.czp)[1] == pytest.approx(91.3, abs=0.1)
    assert T.reach(11, tuple(R.LB_97_CZP if j == 11 else c for j, c in enumerate(D.NOMINAL.czp)))[1] >= 97.0
    left = R.pops()[0]
    assert not R.pop_replay(left)["righted"]
    p97 = R.LYING.with_(czp=tuple(R.LB_97_CZP if j == 11 else c for j, c in enumerate(R.LYING.czp)))
    assert R.pop_replay(left, p97)["righted"]


# ---- the engine's get-up (kernel/mind/engine/pop.h) ---------------------------------------------------
def test_the_engines_pop():
    """rc's three poses as the engine makes them (the wind-up held twice: its settling is what the watch looks
    at): inside what every joint reaches, the head clear of the front legs (rc's turn kept, since it looks away
    from the throwing legs; capped when not known), the gates; the model's attitude at each pose and the load."""
    from kilo import engine as E
    p = E.pop()
    kin = R.KinLying(D.NOMINAL)
    assert len(p["frames"]) == 4 and not p["mirror"] and p["head_clear"] > 0 and p["lead_ms"] == 80
    for js, _, _, _ in p["frames"]:
        assert kin.clamp(js) == pytest.approx(js, abs=1.0)
    wind, settle, thr, catch = (f[0] for f in p["frames"])
    assert settle == wind and p["frames"][1][1:3] == (1, 15)
    assert (wind["head_pan"], thr["head_pan"], wind["head_tilt"], thr["head_tilt"]) == (30.0, 62.0, -74.0, 0.0)
    assert thr["rf_shoulder"] == -90.0 and thr["lf_shoulder"] == -3.0 and catch["head_tilt"] == 17.0
    assert p["gates"] == [(1, 1, 0.0, 0, 25), (2, 2, 85.0, 80, 40)]
    assert E.pop(windup=1.0)["throw_ticks"] > p["throw_ticks"] == 13
    assert E.pop(left=True)["mirror"]
    assert 0 < E.pop(pan_sign=0.0)["frames"][2][0]["head_pan"] < 62.0
    # where the model has him: on his back (pitch reflected about +-180), the wind-up there, the throw's mark on
    # his right side, the catch standing; the load, counted per foot, passes what a servo holds only for an instant
    (lp, lr), att = p["lie"], p["attitudes"]
    assert abs(lr) > 170 and abs(lp) > 165 and att[0] == att[1] and abs(att[0][1]) > 170
    assert att[2] == (pytest.approx(2.31, abs=0.01), -85.0) and abs(att[3][1]) < 1.0
    assert 0.1 < p["load"]["kgcm"] < 1.2 and p["load"]["over_s"] < 0.1
    # from his right side (boot 8) the model rolls him onto his back with the wind-up, as rc's first pose did
    assert abs(E.pop(start=(178.6, -115.8))["attitudes"][0][1]) > 170


def test_the_gates_in_the_dynamics():
    """The trick player's gates in the lying model: from his back the throw carries him past his side and the
    catch's gate opens there; started on his belly (nearly upright), it opens as soon as it can; with the head
    turned the other way (the head unknown's cap) the throw stalls on his back and so does the gate."""
    rest = dict(zip(R.JOINTS, map(float, POSTURES["rest"])))
    r = R.play_pop(R.up_of(-172.7, -177.4), rest)
    assert r.righted and [e[1].split(" after")[0] for e in r.events] == ["gate 0 met", "gate 1 met"]
    r = R.play_pop(R.up_of(0.0, -10.0), rest)
    assert r.events[-1][1] == "gate 1 met after 0 ms" and r.best_to_go < 30.0
    r = R.play_pop(R.up_of(-172.7, -177.4), rest, frames=R.pop_frames(False, 1.0, True, pan_sign=0.0))
    assert not r.righted and [e[1].split(" after")[0] for e in r.events] == ["gate 0 met", "gate 1 stalled"]


def test_the_pop_on_the_model():
    """Pinned: from his back as on boot 2, the get-up as built rights him over either
    side; the same poses at fixed times (rc's way, no gates) do not."""
    rest = dict(zip(R.JOINTS, map(float, POSTURES["rest"])))
    up0 = R.up_of(-172.7, -177.4)
    assert R.play_pop(up0, rest, windup=1.0).righted and R.play_pop(up0, rest, left=True, windup=1.0).righted
    assert not R.play_pop(up0, rest, windup=1.0, gated=False).righted
