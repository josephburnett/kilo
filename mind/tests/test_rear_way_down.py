"""The rear-up's stand on the hind feet and the tail's tip (hind legs 45 / -80) and its way down, as boot 31 played
it (fixtures/rear_up_stand_b31.json: every TELEMETRY and every POSE key the mind sent), against the trick
dynamics with the board's own code playing those keys (kilo.tricks.board Board(sent=...), the current core: the
support each key declared says what boot 31's BALANCE flag said).

What the play shows: he held the stand 66 to 67 deg nose up, leaned 4 to 5 deg to his left (roll right side up
+), the board's correction at -1.6 to -2.1. As "lower" began the correction let go, and within 0.05 s he turned
about the vertical to his right, at up to 57 deg/s, still 66 deg nose up; by the stop he had turned 12 deg and
rolled from 4.4 left to 13.5 right as his nose came down. The dynamics reproduce the rise and the stand's nose
up, but not the turn nor the roll: no one physical change tried here does (docs/known-gaps-worklist.md, "The
rear-up's way down rolls him to his right"); these tests hold that, and what each candidate does.

Boot 32 (fixtures/rear_up_stand_b32.json, the same frames, with the watch's own sample of each reading and the
board's JOINTS) played it again with the balance kept on through "lower": the same swing to his right. With boot
28's falls, three boots, both sides of lean and the correction let go or kept, all go to his right.

Simulation only, except the fixture: nothing here has run on Kilo.
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from kilo.tricks import dynamics as D
from kilo.tricks.board import Board
from kilo.tricks.model import CANONICAL, Easing, Keyframe, Trick

FIXTURE = Path(__file__).parent / "fixtures" / "rear_up_stand_b31.json"
B28 = Path(__file__).parent / "fixtures" / "rear_up_stand_2026_12_10_b28.json"
RECORDING = Path(__file__).resolve().parents[2] / "data" / "run-b31-27s-trick-2.krec"
N = D.NOMINAL.with_(leg_dz_mm=(0.0,) * 4)  # the plan's own body: his legs alike, as the planner has them
LOWER = 5.50     # s: "lower" begins (the fold's hold ends)
STOP = 6.03      # s: the watch stopped the play on the roll


@pytest.fixture(scope="module")
def fx():
    return json.loads(FIXTURE.read_text())


@pytest.fixture(scope="module")
def rec(fx):
    """The play's TELEMETRY: t, nose up, roll, rate pitch, rate roll, rate yaw, mV, corr pitch, corr roll, support,
    limited."""
    return np.array(fx["plays"][0]["t_nose_up_roll_rates_mv_corr_support_limited"], float)


def trick_of(frames) -> Trick:
    kfs = []
    for f in frames:
        a: list = [None] * 16
        for k, j in enumerate(CANONICAL):
            a[j] = f["angles"][k]
        kfs.append(Keyframe(tuple(a), dur=f["dur"], hold=f["hold"], easing=Easing(f["easing"])))
    return Trick("rear_up_b31", tuple(kfs))


def at(a: np.ndarray, x: float, col: int) -> float:
    return float(np.interp(x, a[:, 0], a[:, col]))


def turned(t: np.ndarray, rate: np.ndarray, lo: float, hi: float) -> float:
    """How far he turned about the vertical between lo and hi (deg, to his left +)."""
    m = (t >= lo) & (t <= hi)
    return float(np.sum(rate[m] * np.diff(t, prepend=t[0])[m]))


def _turned(w: np.ndarray, dt: float) -> np.ndarray:
    """The turn at rate w (rad/s) for dt."""
    n = float(np.linalg.norm(w))
    if n * dt < 1e-12:
        return np.eye(3)
    a = w / n
    K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    return np.eye(3) + math.sin(n * dt) * K + (1 - math.cos(n * dt)) * (K @ K)


def rec_turn(a: np.ndarray) -> np.ndarray:
    return D.turn_rate(a[:, 1], a[:, 2], a[:, 3:6])


def replay(fx: dict, p=N, t_end: float = 6.1):
    """The play on the dynamics, the board playing the keys boot 31's mind sent: (prediction, its turn rate, the
    board's log)."""
    b = Board(None, None, czp=p.body.czp_reseated, sent=fx["plays"][0]["keys"])
    pr = D.simulate(trick_of(fx["frames"]), p, end=D.STAND, t_end=t_end, board=b)
    return pr, D.turn_rate(pr.nose_up, pr.roll, pr.gyro), b.log


def lower_of(pr, turn) -> dict:
    """What the way down did up to the stop: the turn (deg), the roll at the stop, the most yaw rate."""
    m = (pr.t >= LOWER) & (pr.t <= STOP)
    return {"turn": turned(pr.t, turn, LOWER, STOP), "roll": float(np.interp(STOP, pr.t, pr.roll)),
            "yaw": float(pr.gyro[m, 2][np.argmax(np.abs(pr.gyro[m, 2]))])}


def test_the_fixture_is_the_recording(fx, rec):
    """The fixture holds what data/run-b31-27s-trick-2.krec says (every TELEMETRY from 0.5 s before the play to
    1.5 s after the stop, every POSE key) and its frames are the ones the play's marks name."""
    if not RECORDING.exists():
        pytest.skip("the recording is not in this checkout")
    from kilo.logs import flight, trickrec as TR

    s = flight.load(RECORDING)
    tr = TR.trick_run(s)
    got = [((t - tr.play_us) / 1e6, -m.pitch / 16, m.roll / 16, m.rate_yaw / 16, m.corr_roll / 16, m.support)
           for t, m in tr.telemetry]
    got = [g for g in got if -0.5 <= g[0] <= (tr.stop_us - tr.play_us) / 1e6 + 1.5]
    assert len(got) == len(rec)
    assert np.allclose(np.array(got), rec[:, [0, 1, 2, 5, 8, 9]], atol=1e-3)
    keys = [f.msg for f in s.frames if type(f.msg).__name__ == "Pose"]
    assert [(k.flags, k.support, list(k.leg)) for k in keys] == [(k[2], k[3], k[4]) for k in fx["plays"][0]["keys"]]
    assert [f["dur"] for f in fx["frames"]] == [int(x) for x in tr.frames_mark["dur"].split(",")]
    assert [f["name"] for f in fx["frames"]] == tr.path["names"].split(",")


def test_the_play_as_recorded(fx, rec):
    """Recorded. The rise ended turning to his left (5 to 9 deg) as the lean to his left came (roll -0.9 at 2.75 s
    to +4.0 at 3.0). On the stand: 66 to 67.4 nose up, roll 3.8 to 5.2, the board's correction -1.6 to -2.1
    through the hind legs (support RB LB TAIL). In "lower" the support went to none and the correction let go
    (to 0 by 5.75 s); by 5.6 s he was turning to his right at over 40 deg/s with the nose still past 66; he
    turned 11 to 13 deg to his right by the stop, the yaw rate reaching -55 to -62, and rolled from 4.4 left
    to 13.5 right, the nose within 9 deg of the plan. The IMU's rates, integrated from the stand, give the
    recorded attitude within 2 deg: the turn is his, not the sensor's."""
    t = rec[:, 0]
    turn = rec_turn(rec)
    p = fx["plays"][0]
    assert p["ended"] == "STOPPED" and p["stopped_by"] == "roll -13.5 deg past 9.0" and abs(p["stop_s"] - STOP) < 0.01
    assert 5 < turned(t, turn, 2.45, 3.0) < 9 and at(rec, 2.75, 2) < -0.5 and at(rec, 3.0, 2) > 3.5
    st = (t > 3.1) & (t < 5.47)
    assert np.all((rec[st, 1] > 65.5) & (rec[st, 1] < 67.5)) and np.all((rec[st, 2] > 3.7) & (rec[st, 2] < 5.3))
    held = (t > 3.5) & (t < 5.47)  # the correction built up over the stand's first 0.4 s
    assert np.all((rec[held, 8] > -2.2) & (rec[held, 8] < -1.5)) and np.all(rec[st, 9] == 28)
    low = (t > LOWER) & (t <= STOP + 0.01)
    assert np.all(rec[low, 9] == 0) and at(rec, 5.76, 8) == 0
    assert turn[(t > 5.58) & (t < 5.6)][0] < -40 and at(rec, 5.6, 1) > 66
    assert -13 < turned(t, turn, LOWER, STOP) < -11 and -62 < rec[low, 5].min() < -55
    assert rec[t <= STOP + 0.01][-1, 2] == pytest.approx(-13.5, abs=0.1)
    # the rates integrated from the stand's attitude
    i0 = int(np.argmin(abs(t - 5.47)))
    nu, ro = math.radians(rec[i0, 1]), math.radians(rec[i0, 2])
    R = (np.array([[math.cos(-nu), 0, math.sin(-nu)], [0, 1, 0], [-math.sin(-nu), 0, math.cos(-nu)]]) @
         np.array([[1, 0, 0], [0, math.cos(-ro), -math.sin(-ro)], [0, math.sin(-ro), math.cos(-ro)]]))
    for i in range(i0 + 1, int(np.argmin(abs(t - STOP))) + 1):
        w = np.radians(0.5 * (rec[i, [4, 3, 5]] + rec[i - 1, [4, 3, 5]]) * np.array([-1, 1, 1]))
        R = R @ _turned(w, t[i] - t[i - 1])
        pitch, roll = math.degrees(math.asin(R[2, 0])), math.degrees(math.atan2(-R[2, 1], R[2, 2]))
        assert abs(pitch - rec[i, 1]) < 2.0 and abs(roll - rec[i, 2]) < 2.0, (t[i], pitch, roll, rec[i, 1:3])


def test_the_dynamics_against_the_play(fx, rec):
    """Frame by frame, the board playing boot 31's keys on the body model: the support it played is the recorded
    one; the rise's nose up within 3.3 deg; the stand's within 1 (66.6 against 66.2 to 67.4); the settle 3.5 deg
    and the gather 3 under the recording (docs/known-gaps-worklist.md, "more nose up than the model before the
    rise"); "lower" pitches 3 to 6 deg behind it. On the model exact he stands level, the board corrects nothing,
    and the way down neither turns nor rolls him: the dynamics do not reproduce the play's turn and roll."""
    pr, turn, log = replay(fx)
    t = rec[:, 0]
    bk = np.array([g["k"] for g in log]) * D.TICK_S
    sup = np.array([g["support"] for g in log])
    for x in np.arange(0.1, 6.0, 0.04):
        if abs(x - 2.75) > 0.05 and abs(x - LOWER) > 0.05:  # the moments a key's support takes over, a tick apart
            assert sup[int(np.argmin(abs(bk - x)))] == int(rec[int(np.argmin(abs(t - x))), 9]), x
    nose = lambda x: float(np.interp(x, pr.t, pr.nose_up)) - at(rec, x, 1)  # noqa: E731
    assert all(abs(nose(x)) < 3.3 for x in np.arange(2.6, 2.9, 0.04))
    assert all(abs(nose(x)) < 1.0 for x in np.arange(3.1, 5.45, 0.04))
    assert -4.0 < nose(2.2) < -3.0 and -3.5 < nose(2.45) < -2.5
    assert all(2.5 < nose(x) < 6.5 for x in (5.75, 5.85, 5.95))
    low = lower_of(pr, turn)
    assert abs(low["turn"]) < 0.5 and abs(low["roll"] - 0.5) < 0.5 and abs(low["yaw"]) < 1
    assert max(abs(g["corr"][0]) for g in log) == 0


@pytest.mark.parametrize("name, p, why", [
    # a slower right hind knee: the right signs (the rise turns him left and leans him left, the lower turns him
    # right and rolls him right), at a quarter of the size; and it leans boot 28's stand to his left, which leaned right
    ("right hind knee 60 ms slower", N.with_(servo_tau_d_ms=D.per_joint(rb_knee=60.0)), "small"),
    # a hind shoulder 5 ms late: the rise rolls him past what was recorded before the way down turns him at all
    ("left hind shoulder 5 ms late", N.with_(servo_lag_d_ms=D.per_joint(lb_shoulder=5.0)), "rise"),
    # a hind foot that grips at 0.15 (low for plastic on wood): nothing turns him; it slides
    ("left hind foot mu 0.15", N.with_(mu_at=(("lb_foot", 0.15),)), "small"),
    # the lean to his left as the stand's start (the centre of mass 6 mm left): the turn goes to his left
    ("centre of mass 6 mm left", N.with_(com_dy_mm=N.body.com_dy_mm + 6), "wrong way"),
])
def test_no_one_cause_turns_him_as_he_turned(fx, rec, name, p, why):
    """The candidates, each a physical change with a number, on the play as sent. None turns him the 12 deg he
    turned or rolls him the 13.5: the most any gives is 3.5 deg of turn and 3.4 of roll. A slow right hind knee and a
    late left hind shoulder turn and roll him the right way, and roll the rise more than he rolled."""
    pr, turn, _ = replay(fx, p)
    low = lower_of(pr, turn)
    assert abs(low["turn"]) < 6 and low["roll"] > -4.5, low
    if why == "rise":
        assert float(pr.roll[(pr.t > 2.6) & (pr.t < 3.1)].max()) > at(rec, 3.0, 2) + 1.8
    elif why == "wrong way":
        assert low["turn"] > 0
    elif name.startswith("right hind knee"):
        assert low["turn"] < -2 and low["yaw"] < -15 and low["roll"] < -2 and turned(pr.t, turn, 2.45, 3.0) > 4
        assert float(pr.roll[(pr.t > 2.6) & (pr.t < 3.1)].max()) > 8  # the rise: recorded 4.3 at most
        b28 = json.loads(B28.read_text())
        a = D.simulate(trick_of(b28["frames"][:5]), p, t_end=3.4)
        assert float(np.interp(3.3, a.t, a.roll)) > 2  # boot 28's stand leaned to his right


def test_the_tail_tip_is_dragged_on_the_way_down(fx):
    """On the body model the tail's tip carries 34 to 80 g in "lower" and asks for up to 15 times that in
    friction as he pitches forward over the hind feet: it slides 0.2 m over the play at any grip up to 0.9, and
    the hind feet's share of friction stays under 0.15. A tip gripping at 1.1 tips him forward on his nose
    (the nose 6 deg down at the stop): what the tail's tip does on the way down depends on its grip, which is
    not measured."""
    pr = D.simulate(trick_of(fx["frames"]), N, end=D.STAND, t_end=6.1)
    m = (pr.t > 5.7) & (pr.t < 6.0)
    assert pr.grip["tail"][m].max() > 5 and pr.slide["tail"] > 150
    assert pr.grip["rb_foot"][m].max() < 0.15 and pr.grip["lb_foot"][m].max() < 0.15
    grippy = D.simulate(trick_of(fx["frames"]), N.with_(mu_at=(("tail", 1.1),)), end=D.STAND, t_end=6.1)
    assert float(np.interp(STOP, grippy.t, grippy.nose_up)) < 0


def test_the_tripod_balance_rocks_the_model_not_kilo(fx, rec):
    """The board's law on the hind feet (gain 0.5 of the mind's 0.99, past the 2 deg dead band, the residual the
    roll less the correction) gives the recorded correction from the recorded roll within 0.1 deg (-1.84
    against -1.81, the stand's mean). Kilo stood still there (roll within 1.4 deg, the correction within 0.5).
    On the body model a lean past the band (the centre of mass 4 mm left) makes the same loop rock: the roll
    swings 4 deg and the correction 1.7, the drawn-up foot rolling him more, or sooner, than it rolled Kilo."""
    t = rec[:, 0]
    st = (t > 3.5) & (t < 5.4)
    roll, corr = rec[st, 2].mean(), rec[st, 8].mean()
    k = round(0.99 * 256) * 128 / 256 / 256
    assert abs(-k * (roll - corr - 0.5 - 2.0) - corr) < 0.1
    assert np.ptp(rec[st, 2]) < 1.4 and np.ptp(rec[st, 8]) < 0.55
    pr, _, log = replay(fx, N.with_(com_dy_mm=N.body.com_dy_mm + 4), t_end=5.45)
    w = (pr.t > 3.5) & (pr.t < 5.4)
    bk = np.array([g["k"] for g in log]) * D.TICK_S
    bc = np.array([g["corr"][0] for g in log])[(bk > 3.5) & (bk < 5.4)] / 16
    assert np.ptp(pr.roll[w]) > 3.5 and np.ptp(bc) > 1.2


def test_the_settle_rests_on_the_tail(fx):
    """The settle (front 40 / 80, hind -75 / 0, the tail's tip on the floor) is 3.5 deg more nose up on Kilo
    than on the body model in both stands' plays (boot 28 26.4, boot 31 26.6; the model 23.1). Of the model's
    numbers only the tail's moves it: the centre of mass 3 mm either way, 10 mm up or down, the rear corner 6
    mm, every leg's zero 4 deg, the legs' give, move it under 1 deg. The tail 9 deg less drooped than the ruler's
    18 gives both settles and boot 31's gather within 0.5 deg, but boot 28's stand 3.8 deg over its record."""
    t31 = trick_of(fx["frames"][:5])
    b28 = json.loads(B28.read_text())
    t28 = trick_of(b28["frames"][:5])
    settle = lambda p: float(np.interp(2.2, (pr := D.simulate(t31, p, t_end=2.5)).t, pr.nose_up))  # noqa: E731
    base = settle(N)
    assert 22.6 < base < 23.6
    for p in (N.with_(com_dx_mm=N.body.com_dx_mm + 3), N.with_(com_dx_mm=N.body.com_dx_mm - 3), N.with_(com_dz_mm=N.body.com_dz_mm + 10),
              N.with_(offsets=(("rb_knee", 4.0), ("lb_knee", 4.0))), N.with_(offsets=(("rf_shoulder", 4.0), ("lf_shoulder", 4.0))),
              N.with_(sag_deg_per_kgcm=N.body.sag_deg_per_kgcm + 1.5)):
        assert abs(settle(p) - base) < 1.0
    tail = N.with_(tail__droop_deg=N.body.tail.droop_deg - 9)
    pr = D.simulate(t28, tail, t_end=3.4)
    assert abs(settle(tail) - 26.5) < 0.5 and abs(float(np.interp(2.15, pr.t, pr.nose_up)) - 26.4) < 0.5
    assert float(np.interp(3.2, pr.t, pr.nose_up)) - 53.0 > 3.0


def test_a_hind_knee_leans_both_stands_the_same_way(fx):
    """Boot 28's stand (knees -110) leaned 1 to 3 deg to his right, boot 31's (knees -80) 4 to his left. On the
    body model a hind knee's zero 2 deg off, or one hind knee twice as soft, leans both stands to the same side:
    it is not what changed the side (the board's balance off here, as boot 28 had it)."""
    b28 = json.loads(B28.read_text())
    t28, t31 = trick_of(b28["frames"][:5]), trick_of(fx["frames"][:5])
    for p in (N.with_(offsets=(("rb_knee", 2.0),)), N.with_(offsets=(("lb_knee", -2.0),)),
              N.with_(servo_give=D.per_joint(1.0, lb_knee=2.0)), N.with_(servo_give=D.per_joint(1.0, rb_knee=2.0))):
        r28 = float(np.interp(3.3, (a := D.simulate(t28, p, t_end=3.4)).t, a.roll)) - 0.5
        r31 = float(np.interp(3.5, (b := D.simulate(t31, p, t_end=3.6)).t, b.roll)) - 0.5
        assert r28 * r31 > 0 and min(abs(r28), abs(r31)) > 0.5, (p, r28, r31)


# ---- boot 32: the same way down with the balance kept on through "lower" -------------------------------------
FIXTURE32 = Path(__file__).parent / "fixtures" / "rear_up_stand_b32.json"
RECORDING32 = Path(__file__).resolve().parents[2] / "data" / "rec-card-b32.krec"
LOWER32 = 5.4955  # s: "lower" begins (the fold's hold ends: its key's tick)
STOP32 = 6.056


@pytest.fixture(scope="module")
def fx32():
    return json.loads(FIXTURE32.read_text())


@pytest.fixture(scope="module")
def rec32(fx32):
    return np.array(fx32["plays"][0]["t_nose_up_roll_rates_mv_corr_support_limited"], float)


def test_the_b32_fixture_is_the_recording(fx32, rec32):
    """The fixture holds what data/rec-card-b32.krec says: every TELEMETRY from 0.5 s before the play to 1.5 s after
    the stop, every POSE key, the frames the play's marks name and the watch's own sample of each reading."""
    if not RECORDING32.exists():
        pytest.skip("the recording is not in this checkout")
    from kilo.logs import flight, trickrec as TR, watch as W
    from kilo.protocol import kilo_protocol as P

    s = flight.load(RECORDING32)
    p = next(p for p in W.plays(s) if p.name == "rear_up")
    tr = next(x for x in (TR.trick_run(s, r) for r in s.runs if r.kind == "trick") if x.play_us == p.t_us)
    got = [((t - p.t_us) / 1e6, -m.pitch / 16, m.roll / 16, m.rate_yaw / 16, m.corr_roll / 16, m.support)
           for t, m in tr.telemetry]
    got = np.array([g for g in got if -0.5 <= g[0] <= STOP32 + 1.5])
    assert got.shape[0] == len(rec32) and np.allclose(got, rec32[:, [0, 1, 2, 5, 8, 9]], atol=2e-3)
    assert [round((w.t_us - p.t_us) / 1e6, 3) for w in p.samples] == [w[0] for w in fx32["plays"][0]["watch"]]
    eased = [[h // 16 for h in m.head] + [a // 16 for a in m.leg[0::2]] + [a // 16 for a in m.leg[1::2]]
             for t, m in ((f.t_us, f.msg) for f in s.frames if f.direction == "tx" and isinstance(f.msg, P.Pose))
             if p.t_us - 100_000 <= t <= p.end_us and m.flags & P.PoseFlags.EASE]
    eased = [a for i, a in enumerate(eased) if i == 0 or a != eased[i - 1]]  # the stop re-sends "lower"
    assert eased == [f["angles"] for f in fx32["frames"]] == [f["angles"] for f in json.loads(FIXTURE.read_text())["frames"]]


def test_b32_as_recorded(fx32, rec32):
    """Recorded (boot 32, build d057cb46). The stand 66 to 67.6 nose up against the model's 68.5. Over the half
    second before "lower" the roll climbs from 2 to 6.9 deg to his left while the board's correction goes to -2.8;
    the balance stays on through "lower" (support RB LB TAIL), so the correction is carried into it, not let go
    as in boot 31. 0.12 s into "lower", the nose still 67 up, he starts to swing about the axis through his
    belly (yaw rate -21, then to -83 deg/s): the roll goes from 6.9 left to 18.2 right at the stop, 0.56 s in,
    where the watch, which expected 0.5, stopped him."""
    t = rec32[:, 0]
    p = fx32["plays"][0]
    assert p["ended"] == "STOPPED" and p["stopped_by"].startswith("OFF BALANCE at 6.05 s in frame 11: the roll -18.7")
    st = (t > 3.2) & (t < LOWER32 + 0.1)
    assert np.all((rec32[st, 1] > 65.8) & (rec32[st, 1] < 67.8))
    assert at(rec32, LOWER32 - 0.5, 2) < 2.5 and at(rec32, LOWER32 + 0.08, 2) > 6.5
    assert rec32[(t > LOWER32) & (t < LOWER32 + 0.2), 8].min() < -2.5
    low = (t > LOWER32) & (t <= STOP32 + 0.01)
    assert np.all(rec32[low, 9] == 28)
    first = t[low][np.argmax(rec32[low, 5] < -15)]
    assert first - LOWER32 < 0.15 and at(rec32, first, 1) > 66.5
    assert rec32[low, 5].min() < -75 and rec32[low][-1, 2] == pytest.approx(-18.25, abs=0.1)
    w = np.array(p["watch"], float)
    assert np.all(w[w[:, 1] == 11, 4] == 0.5)


def test_three_boots_go_right_whatever_the_lean_and_the_correction(rec, rec32):
    """Recorded. Boot 28 (knees -110, no balance on the tripod) leaned 1.1 deg to his right on the stand, boot 31
    4.3 to his left with the correction let go in "lower", boot 32 6.9 to his left with it kept: each way down
    swung him to his right, the yaw rate past -55 deg/s, the roll 13.5 to 18.2 right at the stop. Boot 28's two
    other plays went over to his right on the stand itself with the same swing (yaw rate -54 to -58), where its
    video has his right hind leg folding first. Neither the lean's side nor the correction sets the side he
    goes to (inference: something of his right hind leg does)."""
    b28 = json.loads(B28.read_text())
    for q in b28["plays"]:
        a = np.array(q["t_nose_up_roll_rates_mv_corr"], float)
        s = q["stop_s"]
        m = (a[:, 0] > s - 0.6) & (a[:, 0] <= s + 0.01)
        assert a[m, 5].min() < -50 and a[m][-1, 2] < -11 and np.abs(a[:, 8]).max() < 0.25, q["play"]
    bq = next(q for q in b28["plays"] if q["play"] == "B")
    a = np.array(bq["t_nose_up_roll_rates_mv_corr"], float)
    assert -1.3 < float(a[(a[:, 0] > 4.9) & (a[:, 0] < 5.5), 2].mean()) < -0.9
    for r, lo, stop, lean in ((rec, LOWER, STOP, 4.0), (rec32, LOWER32, STOP32, 6.0)):
        t = r[:, 0]
        m = (t > lo) & (t <= stop + 0.01)
        assert at(r, lo, 2) > lean and r[m, 5].min() < -55 and r[m][-1, 2] < -13


def test_the_dynamics_do_not_reproduce_b32(fx32, rec32):
    """The board playing boot 32's keys on the body model: the stand's nose up within 2 deg, and the way down
    neither turns nor rolls him. The tail's tip 14 mm to his left (the tail 10 deg off centre; the front video
    has it within about 4 mm of the middle) turns and rolls him the right way, but by 2 deg where he went 12 and
    19: the tail is not the cause on this model."""
    def run(p):
        b = Board(None, None, czp=p.body.czp_reseated, sent=fx32["plays"][0]["keys"])
        pr = D.simulate(trick_of(fx32["frames"]), p, end=D.STAND, t_end=STOP32 + 0.05, board=b)
        turn = D.turn_rate(pr.nose_up, pr.roll, pr.gyro)
        return pr, turned(pr.t, turn, LOWER32, STOP32), float(np.interp(STOP32, pr.t, pr.roll))
    pr, turn, roll = run(N)
    assert all(abs(float(np.interp(x, pr.t, pr.nose_up)) - at(rec32, x, 1)) < 2.0 for x in np.arange(3.2, 5.4, 0.1))
    assert abs(turn) < 0.5 and abs(roll - 0.5) < 0.5
    _, turn, roll = run(N.with_(offsets=(("tail", 10.0),)))
    assert -3.0 < turn < -1.0 and -3.0 < roll < -1.0
