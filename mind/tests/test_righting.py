"""kilo.tricks.righting: Kilo lying down in the trick simulator, the recorded falls, and the
criterion the model is held to before a getting-up is designed in it (docs/righting.md)."""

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
    # the feet, knees and tail are dynamics.Kin's own
    P0, _, _ = D.Kin(D.NOMINAL).state(q)
    assert P[:9] == pytest.approx(P0[:9])


def test_on_his_back_the_model_lies_as_kilo_lay():
    """The rear-up falls of 2026-11-17 ended on his back, 7 degrees nose up: the model stays there
    (the ears' height was set on it; the side attitudes are in rest_check, slower)."""
    fall = R.fixture()["falls"][0]
    tr = fall["tries"][0]
    up0 = R.up_of(*tr["start"])
    st = R.start_joints(fall, 1)
    pr = D.simulate([(st, 1, 0)], D.NOMINAL, start=st, settle_s=1.0, t_end=0.1, R0=R.r0_for(up0),
                    kin=R.KinLying(D.NOMINAL))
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


# ---- the criterion ----------------------------------------------------------------------------------
def _r(label, rec, got, floor=True, lying="on his back", rest=3.0, rms=10.0, side=(1.4, 1.4)):
    return R.Replay(label=label, floor=floor, start_lying=lying, mirrored=False, recorded_righted=rec, righted=got,
                    rest_err=rest, trace_rms=rms, side_t=side[1], side_t_rec=side[0], end_lying="upright", torque=1.0)


def test_verdict():
    good = [_r("a", True, True), _r("b", True, True), _r("b8@120s try 1", False, False), _r("b8@120s try 3", True, True)]
    v = R.verdict(good)
    assert v.rest_ok and v.outcome_ok and v.motion_ok and v.knife_edge_flips is None and not v.credible
    banded = {"x": good, "y": [_r("b8@120s try 1", False, True), _r("b8@120s try 3", True, True)]}
    assert R.verdict(good, banded).credible
    # a hand's tries do not count either way
    assert R.verdict(good + [_r("h", True, False, floor=False)]).outcome_ok
    # one recorded getting-up the model does not make
    assert not R.verdict(good + [_r("c", True, False)]).outcome_ok
    assert not R.verdict(good + [_r("c", False, True)]).outcome_ok
    assert not R.verdict(good + [_r("c", True, True, rest=20.0)]).rest_ok
    assert not R.verdict(good + [_r("c", True, True, rms=40.0)]).motion_ok
    assert not R.verdict(good + [_r("c", True, True, side=(1.4, 1.9))]).motion_ok
    # the knife edge that never flips (always or never upright) is not credible
    same = {"x": good, "y": good}
    assert R.verdict(good, {k: [_r("b8@120s try 1", False, False), _r("b8@120s try 3", True, False)] for k in same}).knife_edge_flips is False


def test_bands_cover_the_estimates():
    names = [n for n, _, _ in R.bands()]
    assert "fitted" in names and "mu=0.3" in names and "mu=0.8" in names
    for k in ("hip_r", "knee_r", "top_z", "ear_z", "head_len"):
        assert f"{k} x0.75" in names and f"{k} x1.25" in names
    assert "pan the other way" in names and "no head" in names
    assert math.isclose(R.Lying().hip_r, 18.0)


def test_the_verdict_today():
    """What docs/righting-results.md reports, pinned: on the one body model (2026-11-22; until then
    the tricks' own numbers, with which the model lay as Kilo lay) the model no longer lies as Kilo
    lay (up to 64 deg off), and rc gets him up in none of the four floor tries where it got Kilo up.
    If a measurement changes this, the doc's verdict changes with it."""
    rs = R.replay_all(workers=1, floor_only=True)
    assert len(rs) == 6 and all(r.floor for r in rs)
    v = R.verdict(rs)
    assert not v.rest_ok and not v.outcome_ok and not v.motion_ok and not v.credible
    assert sum(r.righted for r in rs if r.recorded_righted) == 0
    assert sum(r.righted for r in rs if not r.recorded_righted) == 0
    # the one thing it followed on the tricks' numbers (from his right side through "on his side" when
    # Kilo did) it does not on the one model: it stays on his back there
    b8 = next(r for r in rs if r.label == "b8@114s try 1")
    assert b8.side_t is None and b8.side_t_rec is not None
    # the leg servos' load stays far under the stall estimate (3 kg cm)
    assert max(r.torque for r in rs) < 2.0
    assert "upright" in R.table(rs)


def test_the_phases_today():
    """docs/righting-results.md, pinned (2026-11-22, the one body model): from a side, where Kilo
    rolled onto his back at rc's first frame 3 times of 3, the model stays on his side in 2 of them."""
    rows = R.phases()
    assert len(rows) == 6
    sides = [r for r in rows if abs(r["kilo"][0]) > 150 and "side" in next(
        t["start_lying"] for f in R.fixture()["falls"] for t in f["tries"]
        if f"{f['file'].replace('rec-card-', '').replace('.krec', '')}@{f['uptime_s']:.0f}s try {t['n']}" == r["try"])]
    assert len(sides) == 3                                     # Kilo: from a side onto his back, 3 of 3
    assert sum(abs(r["model"][0]) < 140 for r in sides) == 2  # the model: still on his side in 2
    assert "Kilo after frame" in R.phases_table(rows)


# ---- the slow kick of boots 16 and 19, kept for its recordings ----------------------------------------
def test_the_kick_is_the_one_played_on_kilo():
    """KICK_ROWS: the back move B1 played on boots 16 and 19 (intent.gen.cpp's kRightingBack until
    2026-12-01), and how far the model turns him with it: about twice what Kilo turned (31-33 deg), on the
    one body model as on every fitted variant that gets rc right (docs/righting-results.md)."""
    assert R.KICK_ROWS[0] == (0, 0, 0, -90, 30, -30, 90, 70, 30, -30, -70)
    assert R.KICK_ROWS[1][7] == 0 and R.KICK_ROWS[1][10] == 0 and R.KICK_TICKS == ((30, 25), (3, 25), (25, 25))
    turn, end = R.kick_replay()
    assert 50.0 < turn < 75.0 and turn > 1.5 * R.KICK_TURN_DEG[1]


# ---- the fit (lying_fit.json) ----------------------------------------------------------------------
def test_the_fit_is_what_the_file_says():
    """docs/righting-results.md (2026-12-01, the refit with boot 20's two tries of the pop): every fitted variant
    reproduces both pops (the left try stalls near his side, 85-95 to go where Kilo stalled at 88.6; the right gets
    him up), the roll through the throw within 8 deg rms of Kilo's, the left hind leg 1.3 to 2.1 times as soft as
    the others; all of rc's six floor tries end upright (two of them wrong: rc's mirrored failures) and the kick
    is still twice Kilo's. Every fitted variant has a positive head turn looking left ([model.head] pan_sign)."""
    rows = __import__("json").loads(R.FIT.read_text())["variants"]
    assert len(rows) == 6 and all(r["v"]["pan_sign"] == 1.0 for r in rows)
    for x in rows:
        assert x["pop_up"] == [False, True] and 80 <= x["pop_best"][0] <= 100 and x["pop_rms"] < 8.0
        assert 1.3 <= x["v"]["give_lb"] <= 2.1 and x["rc_up"] == [True] * 6
    r = R.fit_one(rows[0]["v"])
    assert r["rc_up"] == rows[0]["rc_up"] and abs(r["rms"] - rows[0]["rms"]) < 0.5
    assert r["pop_up"] == rows[0]["pop_up"] and abs(r["pop_rms"] - rows[0]["pop_rms"]) < 0.5
    assert abs(r["kick"] - rows[0]["kick"]) < 1.0 and r["kick"] > 50.0
    assert r["score"] == pytest.approx(R.fit_score(r)) and [x["score"] for x in rows] == sorted(
        (x["score"] for x in rows), reverse=True)
    assert len(R.fit_variants()) == 6
    from kilo.planner.model import BodyModel
    assert BodyModel().head.pan_sign == 1.0 and R.Lying().pan_sign == 1.0


# ---- the pop's tries on Kilo, left against right (boot 20) ------------------------------------------------
def test_the_recorded_pops():
    """POPS (boot 20, from his back leaning 3 deg left): over his left side he stalled 88.6 short of upright,
    over his right he got up. The two throws turned him alike, within 3 deg, until 0.52 s after the throw began,
    and parted from 0.6 s: when the throwing legs finish their last degrees (16 ticks, then the servos' 50 + 70
    ms)."""
    ps = R.pops()
    assert [(p["left"], p["righted"]) for p in ps] == [(True, False), (False, True)]
    assert ps[0]["best_to_go"] == pytest.approx(88.6, abs=0.1) and ps[1]["best_to_go"] < 5.0
    left, right = (R.kilo_pop_to_go(p) for p in ps)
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
    assert E.pop(windup=1.0)["frames"][1][0]["rb_shoulder"] == 97.0
    # since 2026-12-02 the engine builds each side to the reach of the servos that play it: over his left the
    # throw asks the left hind for 91 (and the left front for -99, rc's); boot 20 asked it for 97
    left_thr = E.pop(left=True, windup=1.0)["frames"][1][0]
    assert (left_thr["rb_shoulder"], left_thr["rf_shoulder"]) == (91.0, -99.0)
    assert R.pop_frames(True, 1.0, as_boot20=True)[0][1][0]["lb_shoulder"] == 97.0
    assert E.pop(left=True, windup=1.0, czp={11: R.LB_97_CZP})["frames"][1][0]["rb_shoulder"] == 97.0
    assert T.reach(10, D.NOMINAL.czp)[1] == pytest.approx(97.1, abs=0.1)
    assert T.reach(11, D.NOMINAL.czp)[1] == pytest.approx(91.3, abs=0.1)
    assert T.reach(11, tuple(R.LB_97_CZP if j == 11 else c for j, c in enumerate(D.NOMINAL.czp)))[1] >= 97.0
    name, p, ly = R.fit_variants()[0]
    left = R.pops()[0]
    assert not R.pop_replay(left, p, ly)["righted"]
    p97 = p.with_(czp=tuple(R.LB_97_CZP if j == 11 else c for j, c in enumerate(p.czp)))
    assert R.pop_replay(left, p97, ly)["righted"]


# ---- the engine's get-up (kernel/mind/engine/pop.h) ---------------------------------------------------
def test_the_engines_pop():
    """rc's three poses as the engine makes them: inside what every joint reaches, the head clear of the front
    legs (rc's turn kept, since it looks away from the throwing legs; capped when not known), the gates."""
    from kilo import engine as E
    p = E.pop()
    kin = R.KinLying(D.NOMINAL)
    assert len(p["frames"]) == 3 and not p["mirror"] and p["head_clear"] > 0 and p["lead_ms"] == 80
    for js, _, _, _ in p["frames"]:
        assert kin.clamp(js) == pytest.approx(js, abs=1.0)
    wind, thr, catch = (f[0] for f in p["frames"])
    assert (wind["head_pan"], thr["head_pan"], wind["head_tilt"], thr["head_tilt"]) == (30.0, 62.0, -74.0, 0.0)
    assert thr["rf_shoulder"] == -90.0 and thr["lf_shoulder"] == -3.0 and catch["head_tilt"] == 17.0
    assert p["gates"] == [(0, 1, 0.0, 0, 25), (1, 2, 85.0, 80, 40)]
    assert E.pop(windup=1.0)["throw_ticks"] > p["throw_ticks"] == 13
    assert E.pop(left=True)["mirror"]
    assert 0 < E.pop(pan_sign=0.0)["frames"][1][0]["head_pan"] < 62.0


def test_the_gates_in_the_dynamics():
    """The trick player's gates in the lying model: on the one body model nothing turns him from his back,
    so the catch's gate sees him stall; started on his belly (nearly upright), it opens as soon as it can."""
    rest = dict(zip(R.JOINTS, map(float, POSTURES["rest"])))
    r = R.play_pop(R.up_of(-172.7, -177.4), rest)
    assert not r.righted and [e[1].split(" after")[0] for e in r.events] == ["gate 0 met", "gate 1 stalled"]
    r = R.play_pop(R.up_of(0.0, -10.0), rest)
    assert r.events[-1][1] == "gate 1 met after 0 ms" and r.best_to_go < 30.0


def test_the_pop_on_the_fit():
    """docs/righting-results.md, pinned (2026-12-01): on the best fitted variant, from his back as on boot 2,
    the get-up as built rights him; the same poses at fixed times (rc's way, no gates) and the head's turn as
    it would be if its direction were not known do not."""
    rest = dict(zip(R.JOINTS, map(float, POSTURES["rest"])))
    name, p, ly = R.fit_variants()[0]
    up0 = R.up_of(-172.7, -177.4)
    assert R.play_pop(up0, rest, p, ly, windup=1.0).righted
    assert not R.play_pop(up0, rest, p, ly, windup=1.0, gated=False).righted
    assert not R.play_pop(up0, rest, p, ly, frames=R.pop_frames(False, 1.0, True, pan_sign=0.0)).righted
