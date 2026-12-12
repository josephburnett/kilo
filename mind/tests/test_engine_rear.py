"""The rear-up as the mind's engine makes it (kernel/mind/engine/rear.h, through kernel/host's engine-judge,
kilo.engine.rear), judged on the trick dynamics (kilo.tricks.dynamics: the servos' lag, the legs' give,
friction, every contact including the tail tip and the haunches), and the body model with the servo load
([model.servo] hold_kgcm, hold_over_s; kilo.measure.hold) held against the recorded plays of the designs it
replaced: boot 20's staged rear-up, boot 21's continuous one, boot 22's and boot 25's (mind/tests/fixtures).
The move now: onto the hind feet with the tail centred under him as a prop, a stretch and two
bats, and down the way it went up, ending standing. The three plays of its first stand on the floor
(fixtures/rear_up_stand_2026_12_10_b28.json) all leaned to his right on the stand, and two went over: the
body model counts that lean ([model.correction] tripod_lean_deg), and the engine stands him on the stand the
hind servos hold least loaded with it that leaves the board's balance room to take it back, near its cap
(about 70 deg nose up: the board's fall reflex on the tripod, [fall] tripod_pitch_deg, less the pitch watch).

Simulation only, except the fixtures.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from kilo import engine as E
from kilo.measure import hold as H
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_protocol as P
from kilo.tricks import dynamics as D
from kilo.tricks.model import CANONICAL, Trick

FIXTURE = Path(__file__).parent / "fixtures" / "rear_up_2026_12_01_b20.json"
LAG_S = 0.12  # tricks/model.h kTrackLagUs
SOFT_LEFT = (("lb_shoulder", 1.5), ("lb_knee", 1.5), ("rb_shoulder", 0.5), ("rb_knee", 0.5))
MODEL = BodyModel()
# A study: the body model without the lean on the hind feet and the tail ([model.correction] tripod_lean_deg 0):
# his weight shared level, as the trick dynamics stands him.
STUDY = {"tripod_lean": 0}


@pytest.fixture(scope="module")
def rear():
    t, info = E.rear()
    assert t is not None, info
    return t, info


def predicted(t: Trick, info: dict, ts: np.ndarray, start: float) -> np.ndarray:
    """The path watch's prediction (GuardWatch::predicted): each frame's predicted nose up at its move's
    end, eased as the frame is, held over its hold, LAG_S late; before frame 0 the first reading."""
    st = D.starts(t)
    out = np.empty_like(ts)
    for i, x in enumerate(ts - LAG_S):
        for f, kf in enumerate(t.frames):
            if x >= st[f + 1] and f + 1 < len(t.frames):
                continue
            a = start if f == 0 else info["predicted"][f - 1]
            b = info["predicted"][f]
            mv = kf.dur * D.TICK_S
            u = 1.0 if x >= st[f] + mv or mv <= 0 else max(0.0, (x - st[f]) / mv)
            if int(kf.easing) == 1:
                u = (1 - math.cos(math.pi * u)) / 2
            out[i] = a + (b - a) * u
            break
    return out


def play(t: Trick, p) -> D.Prediction:
    return D.simulate(t, p, end=D.STAND, t_end=float(D.starts(t)[-1]) + 1.0)


def test_the_move_as_made(rear):
    t, info = rear
    t.validate()
    names = info["names"]
    assert names[:5] == ["look", "crouch", "settle", "gather", "rear"] and names[-4:] == ["lower", "resettle",
                                                                                         "recrouch", "stand"]
    assert info["top_frame"] == 4 and info["down_frame"] == names.index("lower")
    top = info["top"]
    # the stand (the model): near 70 deg nose up (TELEMETRY) on the hind feet and the tail tip
    # alone, the centre of mass 12 mm or more inside them, the paws folded over 20 cm off the floor and
    # stretched higher, every hind servo under what it holds there, the hip carrying more than the knee; room
    # for the board's balance to take back the lean he stands with; the pitch watch short of going over
    # backward and of the board's fall reflex on the tripod
    assert 66 < top["pitch"] <= top["cap"] == 70 and top["top_margin"] >= 12 and top["paw"] > 200
    assert top["reach"] > top["paw"]
    assert top["sh"] <= MODEL.hold_kgcm and top["kn"] <= MODEL.hold_kgcm and top["kn"] < top["sh"]
    assert top["room"] >= MODEL.tripod_lean_deg and top["back"] > info["watch"]["pitch_max"] - top["pitch"]
    assert info["watch"]["pitch_max"] < P.FALL_TRIPOD_PITCH_DEG
    # the tail: centred in every frame, its servo next to nothing (the floor's push goes through its shaft)
    assert all(f.angles[2] == 0 for f in t.frames), [f.angles[2] for f in t.frames]  # joint 2: the tail
    assert top["tail_kgcm"] < 0.01 and 10 < top["tail_g"] < 100
    # the crouch (the hind feet under the knees), on all four feet
    assert abs(top["crouch_shank"]) <= 5 and top["crouch_sh"] <= MODEL.hold_kgcm and top["crouch_kn"] <= MODEL.hold_kgcm
    # the settle puts the tail down with the front feet still on the floor; the gather is no higher (the
    # front legs reach down, the weight goes back over the hind feet and the tail tip)
    assert abs(top["gather_pitch"] - top["settle_pitch"]) < 5 and top["gather_margin"] >= 12
    # along the whole move: never nearer than 3 mm (the centre of mass's uncertainty) to the edge of what
    # carries him, no topple over the posture moves' 6 mm, the servos past hold_kgcm at most hold_over_s in
    # all (the quick gather and lower), the most a hind shoulder in those
    assert info["edge"] >= 3 and info["drop"] <= 6 and info["stop_drop"] <= 6
    assert info["load_peak"] > MODEL.hold_kgcm  # the quick rise and lower: past it, within hold_over_s in all
    assert 0 < info["over_up"] + info["over_down"] <= MODEL.hold_over_s
    assert info["pawed"] and {"stretch", "bat_l", "bat_r"} <= set(names)
    assert info["watch"]["band"] == 12 and info["watch"]["roll_max"] == 9
    assert info["watch"]["from"] == 1
    assert abs(info["watch"]["rate_max"] - (90 + top["rate_plan"])) < 0.1
    # every eased move inside the body's slew at its fastest (pi/2 x its mean): boot 22's "up" was cut
    for a, b in zip(t.frames, t.frames[1:]):
        big = max(abs((b.angles[j] or 0) - (a.angles[j] or 0)) for j in CANONICAL)
        assert math.pi / 2 * big / b.dur <= D.SLEW_DEG_TICK + 1e-6, (b, big)


def test_the_one_predictor_plays_it():
    """The predictor every trick is judged by (engine/predict.h), with the centre of mass's corners: he does
    not tip; the same servo time past hold_kgcm as the planner counts."""
    t, info = E.rear()
    fr = [(k.dur, k.hold, int(k.easing), [k.angles[j] for j in CANONICAL]) for k in t.frames]
    p = E.predict(frames=fr, start="stand")
    assert not p["tips"], p["why"]
    assert p["spread"] < 5 and p["edge"] >= 3
    assert abs(p["over_s"] - (info["over_up"] + info["over_down"])) < 0.02


def test_the_old_path_loaded_the_hind_servos_far_longer():
    """Boot 21's move (the fixture's frames), followed the same way: the hind shoulders past hold_kgcm from
    the rock back to the top, a peak load of 1.57 kg cm (leaned), for over 3 s; the stand a peak of 1.44, under
    1 s in all."""
    old = [H.Frame(f["name"], f["angles"], f["dur"], f["hold"], f["easing"] == 1)
           for f in json.loads(H.B21.read_text())["frames"]]
    lo = H.path_loads(old, MODEL.hold_kgcm, until="top")
    assert lo["peak"] > 1.35 and lo["over_s"] > 3
    t, info = E.rear()
    assert info["load_peak"] < lo["peak"] - 0.1 and info["over_up"] < lo["over_s"] / 5


def _path_and_contacts(t, info, pr):
    up = pr.window(0.0, float(D.starts(t)[-1]))
    st = D.starts(t)
    watch = (pr.t >= st[info["watch"]["from"]]) & (pr.t < st[info["watch"]["until"]])
    pred = predicted(t, info, pr.t, float(pr.nose_up[0]))
    off = np.abs(pr.nose_up - pred)[watch & up]
    return off, up


def _on_the_stand(t, info, pr):
    st = D.starts(t)
    k = info["top_frame"]
    return pr.contacts[int(np.argmin(np.abs(pr.t - (st[k + 1] - 0.05))))]


@pytest.mark.parametrize("band", ["fitted", "com_dx+4", "com_dy+3", "com_dz-10", "sag+1.5", "slow servos 70+100ms",
                                  "softer, further right"])
def test_played_on_the_dynamics(rear, band):
    """No fall, the roll inside the roll watch, the path inside the path watch's band (it would not stop
    him), on the hind feet and the tail tip alone at the end of the stand's hold, the hind servos at most
    what the load model says, and he ends standing on all four feet."""
    t, info = rear
    p = dict(D.bands())[band]
    pr = play(t, p)
    off, up = _path_and_contacts(t, info, pr)
    assert pr.fell is None
    assert np.max(np.abs(pr.roll[up])) < info["watch"]["roll_max"]
    assert off.max() < info["watch"]["band"], (band, off.max())
    assert pr.nose_up.max() < info["watch"]["pitch_max"]
    c = _on_the_stand(t, info, pr)
    assert {"rb_foot", "lb_foot", "tail"} <= c and not (c & {"lf_foot", "rf_foot", "lf_knee", "rf_knee", "butt_l",
                                                            "butt_r"}), c
    # the kernel's peak load 1.25 (both sides alike); the dynamics up to 1.54 with the centre of mass aside
    assert max(v[0] for kk, v in pr.torque.items() if "b_" in kk) < 1.6
    assert {"lf_foot", "rf_foot", "rb_foot", "lb_foot"} <= pr.contacts[-1]


@pytest.mark.slow
def test_played_on_the_dynamics_at_every_corner(rear):
    t, info = rear
    for name, p in D.bands():
        pr = play(t, p)
        off, up = _path_and_contacts(t, info, pr)
        assert pr.fell is None and np.max(np.abs(pr.roll[up])) < info["watch"]["roll_max"], name
        assert off.max() < info["watch"]["band"], (name, off.max())
        assert "tail" in _on_the_stand(t, info, pr), name


@pytest.mark.parametrize("frm", ["settle", "gather", "rear", "stretch", "bat_l", "lower"])
def test_a_stop_lands_the_planned_way(rear, frm):
    """A stop at the end of a frame from the settle on (a key, the roll or the path watch): the player goes on
    from its landing (the way down). Played on the dynamics: no fall, he ends standing."""
    t, info = rear
    f = info["names"].index(frm)
    land = info["land"][f]
    assert land is not None
    frames = list(t.frames[:f + 1]) + list(t.frames[land if land > f else f + 1:])
    pr = D.simulate(Trick("rear_up_landed", tuple(frames)), D.NOMINAL, end=D.STAND,
                    t_end=float(D.starts(frames)[-1]) + 1.0)
    assert pr.fell is None and np.max(np.abs(pr.roll)) < 9
    assert {"lf_foot", "rf_foot", "rb_foot", "lb_foot"} <= pr.contacts[-1]


@pytest.mark.parametrize("frm", ["look", "crouch"])
def test_a_stop_before_the_settle_stands(rear, frm):
    """Before the settle a stop is the straight line to STAND over the trick's stop_ticks: no fall."""
    t, info = rear
    f = info["names"].index(frm)
    assert info["land"][f] is None
    stop_tick = int(sum(k.dur + k.hold for k in t.frames[:f + 1]))
    pr = D.simulate(t, D.NOMINAL, stop_tick=stop_tick, stop_ticks=info["watch"]["stop_ticks"], end=D.STAND,
                    t_end=stop_tick * D.TICK_S + info["watch"]["stop_ticks"] * D.TICK_S + 1.0)
    assert pr.fell is None and np.max(np.abs(pr.roll)) < 9
    assert {"lf_foot", "rf_foot", "rb_foot", "lb_foot"} <= pr.contacts[-1]


# ---- boots 20 and 21: the model with the servo load against the recordings --------------------------------
def test_the_servo_load_predicts_boot_20_and_21():
    """Seven recorded plays (boot 20's staged rear-up, boot 21's continuous one), from the paws folding to
    the guard's stop. Without the servo load the model holds him up where his hind legs gave way (rms 5.5
    deg; boot 20 7.0); with it (hold_kgcm, and hold_over_s fitted here: 1.0 s) within 2.7 deg rms, boot 21
    within 2.3 (before the rear corners went up 24 mm for boots 22 and 25: 1.9 and 1.6). The fit's best is
    still the model's value."""
    before = H.score(None)
    now = H.score(MODEL.hold_over_s)
    assert before["all"] > 5 and before[20] > 6
    assert now["all"] < 3.0 and now[20] < 3.5 and now[21] < 2.6
    h, best = H.fit(np.arange(0.6, 1.41, 0.1))
    assert abs(h - MODEL.hold_over_s) < 0.15


def test_boot21_the_hind_legs_gave_way_in_rise2():
    """Boot 21 (recorded, the fixture): every play rose 3 to 6 deg in rise1 (the model 5.6), then in rise2
    three of them fell back within 0.4 s to where he sat on his folded legs (10.8 to 12.3) and the path
    watch stopped them; the fourth rolled past the roll watch instead (12.8 deg). The battery stayed at
    7.7 V or more. The load model has the hind shoulders at 1.3 kg cm from rise1 on, the front well off
    the floor, and the legs giving 1.0 s after rise1 began: 2.9 s into the play."""
    fx = json.loads(H.B21.read_text())
    names = [f["name"] for f in fx["frames"]]
    st = H.starts([H.Frame(f["name"], f["angles"], f["dur"], f["hold"], True) for f in fx["frames"]])
    r2 = st[names.index("rise2")]
    for p in fx["plays"]:
        a = np.array(p["t_nose_up_roll_mv"])
        t, nose, roll, mv = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
        peak = nose[(t > st[names.index("rise1")]) & (t < r2 + 0.3)].max()
        assert 13.5 < peak < 17.0
        assert mv.min() >= 7700
        if p["stopped_by"].startswith("roll"):
            assert np.abs(roll[t <= p["stopped_s"] + 0.05]).max() > 9
            continue
        after = nose[(t > r2 + 0.3) & (t <= p["stopped_s"] + 0.1)]
        assert after.min() < 12.5 and peak - after.min() > 2.5
    states = H.frame_states([H.Frame(f["name"], f["angles"], f["dur"], f["hold"], f["easing"] == 1)
                             for f in fx["frames"]])
    r1 = names.index("rise1")
    assert states[r1]["load"] > 1.25 and states[r1]["clear"] > 40


# ---- one servo load (engine/rest.h leg_load, worst_load): its peak, its give, and the dynamics' ---------------
def _boot_frames(boot: int) -> list:
    return next(p.frames for p in H.plays() if p.boot == boot)


@pytest.mark.parametrize("boot,stop,give_at,give", [(20, "up", "up", 1.47), (21, "rise2", "rise1", 1.48)])
def test_the_peak_load_and_the_give_load(boot, stop, give_at, give):
    """Two readings of the one load in the same plays. The peak load (the most any leg servo carries along the
    move: what the predictor gives, the player logs and kilo.logs.learn's strength table lists) is 1.57 kg cm
    in "back" (1.43 level; the model rests him on the hind feet and the tail there, so the hind foot he leans
    to counts, [model.correction] tripod_lean_deg), where boot 21's video has the front knees on the floor and
    the model has them 18 mm up; there the hind servos held. The give load (the hind servos in the first pose
    past hold_kgcm with nothing in front of the hips on the floor: kilo.measure.hold) is lower and later, where
    the legs gave way: 1.47 and 1.48 (1.25 and 1.29 level). The predictor and kilo.measure.hold's following
    give the same peak."""
    fr = _boot_frames(boot)
    names = [f.name for f in fr]
    lo = H.path_loads(fr, MODEL.hold_kgcm, until=stop)
    assert lo["at"] == "back" and abs(lo["peak"] - 1.57) < 0.01
    k = names.index(stop)
    p = E.predict(frames=[(f.dur, f.hold, int(f.cosine), [round(a) for a in f.angles]) for f in fr[:k + 1]],
                  start="stand")
    assert abs(p["load_kgcm"] - lo["peak"]) < 0.01 and names[p["load_frame"]] == "back", p
    g = H.give_loads(MODEL.hold_kgcm)[boot]
    assert g["at"] == give_at and abs(g["load"] - give) < 0.01
    assert g["load"] < lo["peak"] - 0.05


def test_the_dynamics_load_is_the_kernels_at_rest(rear):
    """The trick dynamics' load on a leg servo (the virtual work of the contact forces on it, kilo.tricks.dynamics)
    and the kernel's (engine/rest.h leg_load) are one quantity of one model. Settled on the hind feet and the
    tail, where statics alone fix the share, started at the rest finder's attitude: every hind servo's is at
    most 0.02 kg cm over the kernel's and at most 0.08 under it. The kernel's is the larger by what the legs'
    give (the dynamics has it, the rest finder does not) and the feet's grip take off: at the stand of hind
    legs 45 / -110 the dynamics sits him 2 degrees lower and the hind shoulders carry 0.64 against the kernel's
    0.71; in boot 21's "back" 1.38 against 1.43. On four feet the share depends on the give and the grip too,
    and the two differ by up to 0.1 kg cm (SIT), far under hold_kgcm: not held here. The kernel's here is the
    level share (the study model: no lean on the tripod, as the dynamics stands him).

    The stand near 70 deg (hind legs 45 / -80) is where the two part: put down at rest the dynamics' hind
    shoulders carry 0.34 against the kernel's 0.47, and on the stand the move reaches (the feet's grip holding
    what the rise left them) 0.65 (test_rear_balance.py): the floor's grip shares the weight there, which
    neither model fixes (docs/known-gaps-worklist.md item 17)."""
    t, info = rear
    top = list(t.frames[info["top_frame"]].angles[j] for j in CANONICAL)
    old_stand = top[:9] + [-110, -110]
    # each pose put down from about the nose up the move before it leaves him at (the rest finder follows)
    near = {"back": 9.0, "rise1": 17.0, "rise2": 26.0, "top": 44.0}
    poses = [(f.angles, near[f.name]) for f in _boot_frames(21) if f.name in near]
    poses += [(next(f.angles for f in _boot_frames(20) if f.name == "up"), 23.0), (old_stand, 57.0)]
    r = E.rest(top, "reseated", start_pitch=68.0, sets=STUDY)
    th = math.radians(r["pitch"])
    R0 = np.array([[math.cos(th), 0, -math.sin(th)], [0, 1, 0], [math.sin(th), 0, math.cos(th)]])
    pose = dict(zip(D.JOINTS, top))
    pr = D.simulate([(pose, 1, 50)], start=pose, end=pose, settle_s=1.5, t_end=1.0, R0=R0)
    assert pr.contacts[-1] == {"rb_foot", "lb_foot", "tail"} and pr.fell is None
    assert -0.2 < pr.torque["rb_shoulder"][0] - r["hind"][1] < -0.08
    for a, start_pitch in poses:
        r = E.rest(a, "reseated", start_pitch=start_pitch, sets=STUDY)
        assert r["contacts"] == {"rb_foot", "lb_foot", "tail"}, r["contacts"]
        th = math.radians(r["pitch"])
        R0 = np.array([[math.cos(th), 0, -math.sin(th)], [0, 1, 0], [math.sin(th), 0, math.cos(th)]])
        pose = dict(zip(D.JOINTS, a))
        pr = D.simulate([(pose, 1, 50)], start=pose, end=pose, settle_s=1.5, t_end=1.0, R0=R0)
        assert pr.contacts[-1] == {"rb_foot", "lb_foot", "tail"} and pr.fell is None
        for side in ("rb", "lb"):
            for joint, kernel in (("shoulder", r["hind"][1]), ("knee", r["hind"][2])):
                dyn = pr.torque[f"{side}_{joint}"][0]
                assert -0.08 <= dyn - kernel <= 0.02, (a, side, joint, dyn, kernel)


# ---- boot 22: the engine's rear-up on the floor, rolled right as he rocked back in "tall" ------------------
@pytest.fixture(scope="module")
def boot22():
    return json.loads(H.B22.read_text())


def test_boot22_rolled_right_as_he_rocked_back_onto_his_rear(boot22):
    """Recorded (the fixture). Both plays alike: the crouch on the model's
    path (+17.4 against +18.0); in "tall" (1.66 to 2.26 s, 0.12 s late) the nose first dips to +14 (the rest
    finder's path dips to +13.9 there) and then, from about 2.0 s, rises at 170 to 180 deg/s to +38..39 by
    2.25 s, 8 deg past the model's +30.4: he fell back onto his rear. The roll stays level until the nose
    arrives (2.1 s) and then goes right, past -8 by 2.24 s; the roll guard (9 deg) fires at 2.30 s. "up" was
    already queued (the keys go 3 ticks ahead), so it played before the landing: the paws folded and the hind
    legs opened, +43 nose up, the roll to -22; the board cut both front legs to its slew in "up" and "down"
    (TELEMETRY.limited); then he sat level. The nose never sank back (the old failure)."""
    for p in boot22["plays"]:
        a = np.array(p["t_nose_up_roll_yaw_limited"])
        t, nose, roll, lim = a[:, 0], a[:, 1], a[:, 2], a[:, 4].astype(int)
        at = lambda x, col=nose: float(np.interp(x, t, col))  # noqa: E731
        assert abs(at(1.62) - 17.5) < 0.6
        assert 13.5 < nose[(t > 1.8) & (t < 2.0)].min() < 15.0
        rate = np.diff(nose) / np.diff(t)
        assert rate[(t[1:] > 2.0) & (t[1:] < 2.2)].max() > 150
        assert 37 < at(2.26) < 40
        assert np.abs(roll[(t > 0) & (t < 2.1)]).max() < 3.5 and at(2.24, roll) < -8
        assert 2.28 < p["guard_s"] < 2.33 and p["stopped_by"].startswith("roll -1")
        assert roll[(t > 2.4) & (t < 2.8)].min() < -20 and 42 < nose[(t > 2.4) & (t < 2.8)].max() < 44
        assert (lim[(t > 2.3) & (t < 2.65)] & 3 == 3).any()
        assert abs(roll[t > 3.3]).max() < 4 and np.all(nose[t > 3.4] > 24)  # sitting, level


def test_boot22_the_model_rolls_him_right_only_with_the_tail_on_his_left():
    """The two plays replayed on the trick dynamics (kilo.measure.hold.boot22). The model before boot 25 (the
    rear corners 24 mm lower) rocks him back only to +30 (the haunches stop him): nose up rms 6.0. The body
    model rocks him back to +38.8, as recorded (nose up rms 4.2), and never rolls him; with the tail's tip (at
    -60) on his LEFT (the owner's report) it is the first thing behind him to touch: he rolls right
    to -14 (recorded -22 after "up" opened his hind legs too), roll rms 5.1. With the tip on his right he does
    not roll right (below)."""
    old = H.boot22(**H.OLD_HAUNCH)
    body = H.boot22()
    left = H.boot22(**H.B22_TAIL_LEFT)
    assert old["tall"] < 32 and body["nose_rms"] < old["nose_rms"] - 1.5 and abs(body["tall"] - body["rec_tall"]) < 2
    assert body["roll_min"] > -1 and body["roll_rms"] > 8
    assert left["roll_min"] < -10 and left["roll_rms"] < body["roll_rms"] - 3


@pytest.mark.slow
def test_boot22_the_tail_on_his_right_does_not_roll_him_right():
    right = H.boot22(**{**H.B22_TAIL_LEFT, "tail_sign": 1.0})
    assert right["roll_min"] > -1 and right["roll_rms"] > 9


@pytest.mark.parametrize("band", ["tail on his left", "further right"])
def test_the_new_move_on_the_boot22_bodies(rear, band):
    """The move as it is now on the bodies that reproduce boot 22, the tail's tip on his left (the owner's
    report: the model's tail sign wrong) or on his right: the tail is centred in every frame (servo 0), so its
    sign does not move it: inside the path watch's band and under the pitch guard, level, and he ends standing."""
    t, info = rear
    p = D.NOMINAL.with_(**H.B22_TAIL_LEFT)
    if band != "tail on his left":
        p = p.with_(tail_sign=1.0, com_dy=-3.0)
    pr = play(t, p)
    off, up = _path_and_contacts(t, info, pr)
    assert pr.fell is None and np.max(np.abs(pr.roll[up])) < info["watch"]["roll_max"]
    assert off.max() < info["watch"]["band"] and pr.nose_up.max() < info["watch"]["pitch_max"]
    assert {"lb_foot", "rb_foot", "lf_foot", "rf_foot"} <= pr.contacts[-1]


# ---- boot 25: the move on the floor, three plays, stopped by the watch -----------------
@pytest.fixture(scope="module")
def boot25():
    return json.loads(H.B25.read_text())


def test_boot25_sat_back_further_than_the_model_of_then(boot25):
    """Recorded (the fixture). Every play: the crouch on the model's
    path (+17.6 against +18.0); in "tall" a dip to +14 and then the fall back onto his rear at 160 to 230
    deg/s to +43..45, held at +42..43 to the end of "tall" (the model then: +30.3, so the path watch stopped
    the first two "off the path in tall" as "up" began); the third went on, rose at 128 deg/s in "up" (the
    rate guard fired) and sat STILL at +59.6 for a second (the model then: +52.1), its roll -12.4."""
    tall = []
    for p in boot25["plays"]:
        a = np.array(p["t_nose_up_roll_rate"])
        t, nose, roll, rate = a[:, 0], a[:, 1], a[:, 2], a[:, 3]
        at = lambda x, col=nose: float(np.interp(x, t, col))  # noqa: E731
        assert abs(at(1.85) - 17.6) < 0.8
        assert 13.5 < nose[(t > 2.0) & (t < 2.3)].min() < 15.5
        assert rate[(t > 2.25) & (t < 2.45)].max() > 150
        tall.append(at(2.48))
        assert 42 < at(2.48) < 46
    assert boot25["plays"][0]["stopped_by"].startswith("off the path in tall")
    third = np.array(boot25["plays"][2]["t_nose_up_roll_rate"])
    still = (third[:, 0] > 2.9) & (third[:, 0] < 3.85)
    assert np.all(np.abs(third[still, 1] - 59.6) < 1.0) and np.all(third[still, 2] < -11)
    assert boot25["plays"][2]["stopped_by"].startswith("nose rising 128")


def test_boot25_the_corrected_model_predicts_how_far_back_he_sat():
    """The rest finder on boot 25's poses: "tall" +30.2 and the top +52.0 with the rear corners where they were
    (at the battery's underside); +39.6 (on the hind servos' housings) and +59.8 with them 24 mm higher
    ([model.outline] haunch_z_mm): recorded +43..45 and +59.6. On the trick dynamics, the plays from the
    crouch to the end of "up": nose up rms 7.2 deg before, 4.3 now."""
    old = H.b25_static({"haunch_z": -24})
    now = H.b25_static()
    assert abs(old["tall"] - 30.3) < 1 and abs(old["up"] - 52.1) < 1
    assert 38 < now["tall"] < 45 and abs(now["up"] - 59.6) < 1.5
    before, after = H.boot25(**H.OLD_HAUNCH), H.boot25()
    assert after["nose_rms"] < before["nose_rms"] - 2 and after["nose_rms"] < 5
    assert abs(after["tall"] - np.mean(after["rec_tall"])) < 5 and abs(before["tall"] - np.mean(before["rec_tall"])) > 10


def test_the_new_move_on_the_boot25_model_runs_to_its_end(rear):
    """The move made on the corrected model, played on its trick dynamics: no guard of the player's would stop
    it (the path within its band, the nose under the pitch guard and rising slower than the rate guard, the
    roll inside 9), and he ends standing on all four feet."""
    t, info = rear
    pr = play(t, D.NOMINAL)
    off, up = _path_and_contacts(t, info, pr)
    assert pr.fell is None and np.max(np.abs(pr.roll[up])) < info["watch"]["roll_max"]
    assert off.max() < info["watch"]["band"] and pr.nose_up.max() < info["watch"]["pitch_max"]
    st = D.starts(t)
    w = (pr.t >= st[info["watch"]["from"]]) & (pr.t < st[info["watch"]["until"]])
    rate = np.diff(pr.nose_up) / np.diff(pr.t)
    assert rate[w[1:]].max() < info["watch"]["rate_max"]
    assert {"lf_foot", "rf_foot", "rb_foot", "lb_foot"} <= pr.contacts[-1]


# ---- boot 20: the model against the recording ------------------------------------------------------------
@pytest.fixture(scope="module")
def boot20():
    fx = json.loads(FIXTURE.read_text())
    return Trick.from_dict(fx["trick"]), fx


def _rec_at(play, x, col):
    a = np.array(play["t_nose_up_roll"])
    return float(np.interp(x, a[:, 0], a[:, col]))


def test_boot20_the_model_predicts_the_rise_not_the_slump(boot20):
    """Boot 20 (recorded): on the folded hind legs with the paws up +10.8..10.9 nose up, onto the tripod
    +20.4..20.9, held 0.4 s, then the nose sank 18 deg/s to +12.1..12.2 while nothing was commanded (the
    hind legs gave way), and the guard stopped it. The engine's rigid tripod with the legs' give predicts
    the sitting pitch within a degree and the tripod within 3; the trick dynamics within 5 and 2.5;
    neither predicts the slump."""
    t, fx = boot20
    plays = fx["plays"]
    names = fx["trick"]["source"]["keyframes"]
    paws = t.frames[names.index("paws")].angles
    up = t.frames[names.index("up")].angles
    ja = lambda a: [a[j] if a[j] is not None else 0 for j in CANONICAL]  # noqa: E731
    sit_rest = E.rest(ja(paws), "reseated")
    pred_paws = -sit_rest["telemetry"][0]
    for p in plays:
        assert abs(_rec_at(p, 2.44, 1) - pred_paws) < 1.0
    tri = E.tripod(ja(up))
    pred_up = tri["given"] - D.BODY.imu_pitch_deg
    for p in plays:
        assert 20.0 < _rec_at(p, 3.2, 1) < 21.5 and abs(_rec_at(p, 3.2, 1) - pred_up) < 3.0
        assert _rec_at(p, 4.5, 1) < 13.0  # the slump: off the model's path by 10 deg
    pr = D.simulate(t, D.NOMINAL, t_end=5.0)
    dyn = lambda x: float(np.interp(x, pr.t, pr.nose_up))  # noqa: E731
    for p in plays:
        assert abs(_rec_at(p, 2.44, 1) - dyn(2.44)) < 5.5 and abs(_rec_at(p, 3.2, 1) - dyn(3.2)) < 2.5
        assert dyn(4.5) - _rec_at(p, 4.5, 1) > 9  # the model holds; Kilo sank
    # the new path watch would have stopped boot 20's slump (more than 10 deg off the given prediction)
    assert pred_up - 12.2 > 10


def test_boot20_roll_rejects_a_much_softer_left_hind_leg(boot20):
    """Recorded on the tripod: the roll +1.5..+3.6 (from +0.1 and -0.6 standing). With the left hind leg
    1.5 times as soft and the right 0.5 (a fit's guess) the dynamics roll him +13 to
    +14 there: boot 20 rules that out. Both legs alike (the model) reads +0.5 throughout: Kilo leans a
    little more to the left than that, 1 to 3 degrees."""
    t, fx = boot20
    soft = D.simulate(t, D.NOMINAL.with_(give=SOFT_LEFT), t_end=3.5)
    alike = D.simulate(t, D.NOMINAL, t_end=3.5)
    for p in fx["plays"]:
        rec = _rec_at(p, 3.3, 2)
        assert 1.0 < rec < 4.0
        assert float(np.interp(3.3, soft.t, soft.roll)) - rec > 8
        assert abs(float(np.interp(3.3, alike.t, alike.roll)) - rec) < 3.5


# ---- the stand on the floor: three plays (fixtures/rear_up_stand_2026_12_10_b28.json) ----------------------
B28 = Path(__file__).parent / "fixtures" / "rear_up_stand_2026_12_10_b28.json"


@pytest.fixture(scope="module")
def stand_plays():
    fx = json.loads(B28.read_text())
    return fx, {p["play"]: (np.array(p["t_nose_up_roll_rates_mv_corr"]), p) for p in fx["plays"]}


def _played(fx: dict, n: int) -> Trick:
    """The fixture's first n frames as played, a trick for the dynamics."""
    from kilo.tricks.model import Easing, Keyframe

    kfs = []
    for f in fx["frames"][:n]:
        a: list = [None] * 16
        for k, j in enumerate(CANONICAL):
            a[j] = f["angles"][k]
        kfs.append(Keyframe(tuple(a), dur=f["dur"], hold=f["hold"], easing=Easing(f["easing"])))
    return Trick("rear_up_played", tuple(kfs))


def _onset(a: np.ndarray) -> float:
    """When the roll began the run it did not come back from: the first reading after 3.0 s from which it
    only falls (or stays) until it is past -9."""
    t, roll = a[:, 0], a[:, 2]
    k = int(np.argmax((t > 3.0) & (roll < -9)))
    while k > 0 and t[k - 1] > 3.0 and roll[k - 1] >= roll[k]:
        k -= 1
    return float(t[k])


def test_the_stand_on_the_floor(stand_plays):
    """Recorded. All three reached the stand 53 deg nose up (the model: 57.0) and sat 3.7 deg further nose up
    than the model at the end of the settle (26.4 against 22.7); on the stand each leaned to his right (roll
    right side up +; the model, level, reads +0.5): play A -1.4 to -2.2, B -0.6 to -1.4, C -2.8 to -3.2. A and C
    then went over to the right with no new frame (still in the stand's hold), the roll falling from about
    3.36 s on, past -9 by 3.70 s, and the watch stopped them: both ended on the back. B held the stand, the
    stretch and both bats (to 5.5 s) and rolled to -17 in "lower"; it landed standing. The board corrected
    nothing from the settle on (up to 2.3 deg in the crouch, on four feet)."""
    fx, plays = stand_plays
    assert [p["ended"] for p in fx["plays"]] == ["PREEMPTED", "STOPPED", "PREEMPTED"]
    for a, p in plays.values():
        t, nose, roll = a[:, 0], a[:, 1], a[:, 2]
        assert 52.5 < float(np.interp(3.2, t, nose)) < 53.8 and fx["predicted"][4] == 57.0
        assert 25.8 < float(np.interp(2.15, t, nose)) < 26.7 and abs(fx["predicted"][2] - 22.75) < 0.1
        assert roll[(t > 3.0) & (t < 3.3)].max() < -0.5
        assert np.all(a[(t >= 1.4) & (t < p["stop_s"]), 7:9] == 0)  # no balance correction from the settle on
        assert p["stopped_by"].startswith("roll -") and p["stopped_by"].endswith("past 9.0")
    for name in ("A", "C"):
        a, p = plays[name]
        assert 3.3 <= _onset(a) <= 3.45 and 3.65 < p["stop_s"] < 3.75
    a, p = plays["B"]
    t, roll = a[:, 0], a[:, 2]
    held = roll[(t > 3.0) & (t < 5.55)]
    assert np.all((held > -1.7) & (held < -0.5))
    assert roll[(t > 5.5) & (t < 6.0)].min() < -15 and abs(roll[t > 6.4]).max() < 1.5


def test_the_stand_the_corrected_model_holds(stand_plays):
    """On the body model he leans up to tripod_lean_deg (3.7) either way on the hind feet and the tail, and the
    hind shoulder on that side carries the more. The stand played (hind shoulders 40, knees -110, 57 deg nose
    up) then carries 0.93 kg cm, past hold_kgcm (0.71 level), and under 58 deg no stand passes: refused. Its
    hind knees, folded back to 5 deg from the end of the left one's travel, leave the board's balance under a
    degree of roll to take back. The engine stands him on the one the servos hold least loaded among those
    that leave the balance room to take back tripod_lean_deg: hips 45, knees -80, 68.5 deg nose up (the hips 5
    mm higher than the stand played, the muzzle 17), 0.64 kg cm on the shoulder he leans to (0.47 level) and
    0.26 on its knee, the knees 20 deg of room; the move past hold_kgcm 0.81 s in all (the lower slower than
    from the stand it replaced), its peak in the rise and the lower. The stand of hips 45, knees -110 (59.5 deg, 0.86 kg cm) and the less loaded one of hips 60,
    knees -105 (69.1, 0.60) are passed over for want of that room."""
    fx, _ = stand_plays
    t, info = E.rear(pitch_max=58)
    assert t is None and info["why"] == "no rear-up: no stand on the hind feet and the tail that the servos hold"
    played = fx["frames"][4]["angles"]
    leaned = E.rest(played, "reseated", start_pitch=55.0)
    level = E.rest(played, "reseated", start_pitch=55.0, sets=STUDY)
    assert leaned["contacts"] == level["contacts"] == {"rb_foot", "lb_foot", "tail"}
    assert abs(level["hind"][1] - 0.709) < 0.005 and MODEL.hold_kgcm < leaned["hind"][1] < 0.94
    assert leaned["hind"][0] == pytest.approx(level["hind"][0])  # the two feet carry what they do level
    assert E.tripod(played)["room"] < 1.0
    t, info = E.rear()
    top = info["top"]
    assert (top["stand_sh"], top["stand_kn"]) == (45, -80) and 68 < top["pitch"] <= 69
    assert 0.6 < top["sh"] < 0.7 and top["kn"] < 0.3 and top["paw"] > 250 and top["hip"] > 94
    assert top["room"] >= MODEL.tripod_lean_deg
    assert info["over_up"] + info["over_down"] < 0.85 and info["load_peak"] < 1.45
    stand = list(t.frames[info["top_frame"]].angles[j] for j in CANONICAL)
    for sh, kn, pitch in ((45, -110, 59.5), (60, -105, 69.1)):
        a = stand[:3] + [stand[3], stand[4], sh, sh, stand[7], stand[8], kn, kn]
        r = E.rest(a, "reseated", start_pitch=pitch)
        assert abs(-r["telemetry"][0] - pitch) < 0.1 and r["contacts"] == {"rb_foot", "lb_foot", "tail"}
        assert E.tripod(a)["room"] < MODEL.tripod_lean_deg
        if sh == 60:
            assert r["hind"][1] < top["sh"] - 0.03  # less loaded than the stand chosen


def test_the_corrected_model_gives_way_where_two_plays_went_over(stand_plays):
    """The body model's predictor on the frames as played: the right hind shoulder (the side he leaned to)
    past what it holds from the rise on, 3.6 s in all (the planner refuses it; the player would warn
    OVERLOAD). By hold_over_s it gives way 0.65 s into the stand's hold, 3.39 s into the play: within 0.1 s of
    where A's and C's runaway began. B held at its own lean (1.7 deg off the model's level: 0.81 kg cm by the
    model): the lean differs from play to play, and the model's is the most seen."""
    fx, plays = stand_plays
    fr = [(f["dur"], f["hold"], f["easing"], f["angles"]) for f in fx["frames"]]
    k = [f["name"] for f in fx["frames"]].index("rear")
    whole = E.predict(frames=fr, start="stand")
    assert whole["over_s"] > 3 and whole["load_joint"] == 5  # the rb shoulder
    level = E.predict(frames=fr, start="stand", sets=STUDY)
    assert abs(level["over_s"] - 0.64) < 0.02
    move = E.predict(frames=fr[:k] + [(fr[k][0], 0, fr[k][2], fr[k][3])], start="stand")
    starts = np.cumsum([0] + [(f["dur"] + f["hold"]) * D.TICK_S for f in fx["frames"]])
    gives = starts[k] + fx["frames"][k]["dur"] * D.TICK_S + (MODEL.hold_over_s - move["over_s"])
    for name in ("A", "C"):
        assert abs(gives - _onset(plays[name][0])) < 0.1, (name, gives, _onset(plays[name][0]))


def test_the_rigid_stand_is_high_and_the_dynamics_has_the_legs_give(stand_plays):
    """The stand: the rest finder (rigid) 57.0 nose up, recorded 52.5 to 53.8; the trick dynamics, with the
    legs' give, within 1.5 deg. The settle's 3.7 deg more nose up than the model is not the give: the dynamics
    has the settle where the rest finder has it."""
    fx, plays = stand_plays
    pr = D.simulate(_played(fx, 5), D.NOMINAL, t_end=3.4)
    rec_stand = np.mean([float(np.interp(3.2, a[:, 0], a[:, 1])) for a, _ in plays.values()])
    rec_settle = np.mean([float(np.interp(2.15, a[:, 0], a[:, 1])) for a, _ in plays.values()])
    assert abs(float(np.interp(3.2, pr.t, pr.nose_up)) - rec_stand) < 1.5
    assert rec_settle - float(np.interp(2.15, pr.t, pr.nose_up)) > 2.5


def test_the_lean_on_the_tripod_has_no_one_cause(stand_plays):
    """On the trick dynamics the stand's lean to his right is reproduced by the centre of mass 2.5 mm to his
    right, the right hind shoulder 1.3 times as soft, or its zero 1 deg off; each of them leans boot 20's
    tripod (an older design, recorded 1.1 and 3.0 deg to his LEFT of the model) to his right as well. No one
    of these numbers fits both: it is bounded, not measured (docs/known-gaps-worklist.md, "Centre of mass to
    the side")."""
    fx, _ = stand_plays
    b20 = json.loads(FIXTURE.read_text())
    t20 = Trick.from_dict(b20["trick"])
    assert min(_rec_at(p, 3.3, 2) for p in b20["plays"]) > 1.0
    for p in (D.NOMINAL.with_(com_dy=-2.5), D.NOMINAL.with_(give=(("rb_shoulder", 1.3),)),
              D.NOMINAL.with_(offsets=(("rb_shoulder", -1.0),))):
        pr = D.simulate(_played(fx, 5), p, t_end=3.4)
        assert -3.6 < float(np.interp(3.3, pr.t, pr.roll)) < -1.0
        pr20 = D.simulate(t20, p, t_end=3.5)
        assert float(np.interp(3.3, pr20.t, pr20.roll)) < -1.0
