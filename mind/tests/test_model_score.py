"""The body model judged by prediction (kilo.measure.score): recorded walks and tricks
replayed on the model against what the tilt sensor read."""

from __future__ import annotations

from dataclasses import replace
from pathlib import Path

import numpy as np
import pytest

from kilo import engine
from kilo.measure import score as S
from kilo.planner.model import BodyModel

FIXTURE = Path(__file__).parent / "fixtures" / "model_score_2026_11_22.json"
M = BodyModel()


@pytest.fixture(scope="module")
def segs():
    return S.load_segments([FIXTURE])


def test_the_fixture_round_trips(segs, tmp_path):
    p = S.save_segments(segs, tmp_path / "s.json")
    again = S.load_segments([p])
    assert [s.name for s in again] == [s.name for s in segs]
    for a, b in zip(segs, again):
        assert a.k0 == b.k0 and a.keys == b.keys
        assert np.allclose(np.nan_to_num(a.meas), np.nan_to_num(b.meas))


def test_the_model_predicts_the_held_out_recordings():
    """The pinned score of the model in the spec on every recording the fit never saw (score.HOLDOUT: 17 walks and
    self-measurements, 13,761 ticks): it may get better; worse is a model change that has to say why."""
    held = {f"rec-card-b{b:02d}.krec" for b, _ in S.HOLDOUT}
    segs = [s for s in S.load_segments([f for f in S.default_files() if Path(f).name in held]) if s.held_out]
    t = S.total([S.score(s, S.replay(s, M)) for s in segs])
    assert t["n"] > 13_000
    assert t["rms_pitch"] < SCORE_PITCH and t["rms_roll"] < SCORE_ROLL, t
    # ...and better than the planner's own rigid prediction (no lag, no tipping) in both
    plan = S.total([S.score(s, p) for s, p in zip(segs, S.plan_preds(segs, M))])
    assert t["rms_pitch"] < plan["rms_pitch"] and t["rms_roll"] < plan["rms_roll"], (t, plan)


def test_the_imu_offset_is_what_makes_the_pitch(segs):
    """Without the model's IMU offset the pitch is predicted about 2 degrees worse: it is the one number
    every recording shows the same way."""
    seg = max(segs, key=lambda s: s.n)
    flat = replace(M, imu_pitch_deg=0.0, imu_roll_deg=0.0)
    a = S.score(seg, S.replay(seg, M))
    b = S.score(seg, S.replay(seg, flat))
    assert b["rms_pitch"] > a["rms_pitch"] + 1.0


def test_the_fit_finds_the_imu_offset_and_its_spread(segs):
    """Started half a degree off, the fit goes back to the IMU offset these four recordings show (2 to 3 deg nose
    down), and every boot has its own best value near it."""
    ev = S.Evaluator(segs, procs=1)
    out = S.fit(ev, replace(M, imu_pitch_deg=1.8), ["imu_pitch"])
    assert out.cost < out.cost0 and 2.0 < out.values["imu_pitch"] < 3.0, out.values
    sp = S.spread(ev, M, "imu_pitch", [2.0, 2.15, 2.3, 2.45, 2.6])
    assert len(sp["boots"]) >= 3 and 2.0 < sp["median"] < 2.9 and sp["pm"] < 0.3, sp


def test_values_by_name_round_trip():
    v = S.values_of(M)
    m2 = S.with_values(M, {"com_x": 1.5, "give_lf": 1.4, "lag_lf": 20.0, "dz_rb": -0.5})
    w = S.values_of(m2)
    assert (w["com_x"], w["give_lf"], w["lag_lf"], w["dz_rb"]) == (1.5, 1.4, 20.0, -0.5)
    assert m2.servo_give[8] == m2.servo_give[12] == 1.4 and m2.servo_lag_d_ms[12] == 20.0
    assert all(w[k] == v[k] for k in v if k not in ("com_x", "give_lf", "lag_lf", "dz_rb", "twist"))


def _trick_stream():
    """A trick run as the flight recorder keeps it: the `trick` MARK, a POSE per keyframe with every leg as
    joint angles (the front shoulders forward, held, then stand), and STREAM telemetry."""
    from kilo.logs import flight
    from kilo.protocol import kilo_protocol as P
    from test_flight import T0, TEL_US, blocks, frame, mark, run_mark, tel

    stand = [30, 30, -30, -30, 30, 30, -30, -30]  # shoulders LF RF RB LB, knees LF RF RB LB (OpenCat degrees)
    lean = [45, 45, -30, -30, 30, 30, -30, -30]

    def legs(a):
        return [int(v * 16) for pair in zip(a[:4], a[4:]) for v in pair]
    recs = [run_mark(T0, 4, P.RunKind.TRICK, P.RunEvent.BEGIN),
            mark(T0 + 1, "trick id=4 format=2 trick=nod tid=3 crc=abcd frames=3 speed=64 mirror=0 by=remote")]
    for j, (tick, a) in enumerate(((1010, lean), (1030, lean), (1050, stand))):
        msg = P.Pose(epoch=4, tick=tick, flags=0xF, leg=legs(a), head=[-32768] * 3, pitch=-32 if j < 2 else 0, roll=0)
        recs.append(frame(P.WalkRecord.TX, T0 + 2 + j * 20 * TEL_US, msg))
    for j in range(80):
        recs.append(tel(T0 + 3 + j * TEL_US, 1000 + j, mode=P.Mode.STREAM))
    recs.append(run_mark(T0 + 90 * TEL_US, 4, P.RunKind.TRICK, P.RunEvent.END))
    return flight.parse_blocks(blocks(recs))


def test_a_protocol_3_0_key_is_replayed():
    """The board of today refuses a key with protocol 3.0's BALANCE flag (bit 4), and the pose with it: the replay
    asks for the pose without it."""
    old = S.P.Pose(tick=5, flags=0x5F, leg=[1] * 8)
    assert S.pose_of(old) == replace(old, flags=0x4F) and S.pose_of(replace(old, flags=0x6F)).flags == 0x6F


def test_trick_runs_are_fitting_data_when_asked(tmp_path):
    s = _trick_stream()
    assert S.segments_of(30, s) == []  # the default: walks only, as before
    segs = S.segments_of(30, s, tricks=True)
    assert len(segs) == 1
    seg = segs[0]
    assert seg.what == "trick:nod" and len(seg.keys) == 3 and seg.n == 80
    assert seg.plan[15][0] == pytest.approx(-2.0) and seg.plan[-1][0] == 0.0  # the keys' predicted pitch
    pred = S.replay(seg, M)
    assert np.isfinite(pred).all()
    again = S.load_segments([S.save_segments(segs, tmp_path / "t.json")])
    assert again[0].keys.keys() == seg.keys.keys() and again[0].what == "trick:nod"
    assert np.allclose(S.replay(again[0], M), pred)


def _measure_stream(n: int = 80):
    """A self-measurement as the kernel records it (boot 23, build 8760b01f: kernel/mind/record/recorder.cpp
    measure_begin): a run of kind TRICK labelled by its "measure" MARK, its POSE keys every tick with four feet
    (flags 0, not joint angles), STREAM telemetry, the "end" MARK."""
    from kilo.logs import flight
    from kilo.protocol import kilo_protocol as P
    from test_flight import T0, TEL_US, blocks, frame, mark, run_mark, tel

    recs = [run_mark(T0, 2, P.RunKind.TRICK, P.RunEvent.BEGIN),
            mark(T0 + 1, "measure id=2 format=1 mind_build=8760b01f body_build=8760b01f script=3 tick0=1000 "
                         "steps=306 max_ticks=6331 home_z=76 lift_mm=5"),
            mark(T0 + 2, "model com_x=4.43 com_y=0.00 com_z=0.57 mass_g=358.00 lag_ms=50 tau_ms=70")]
    for j in range(n):
        z = 76 * 4 + (8 if j >= n // 2 else 0)  # q2: the front legs 2 mm longer half way
        msg = P.Pose(epoch=4, tick=1000 + j, flags=0, leg=[0, z, 0, z, 0, 304, 0, 304], head=[-32768] * 3,
                     pitch=0, roll=0, support=15)
        recs.append(frame(P.WalkRecord.TX, T0 + 3 + j * TEL_US, msg))
        recs.append(tel(T0 + 4 + j * TEL_US, 1000 + j, mode=P.Mode.STREAM))
    recs.append(mark(T0 + (n + 1) * TEL_US, f"end reason=DONE ticks={n} sent={n} late=0 tips=0 battery_mv=7602 why=done"))
    recs.append(run_mark(T0 + (n + 2) * TEL_US, 2, P.RunKind.TRICK, P.RunEvent.END))
    return flight.parse_blocks(blocks(recs))


def test_the_self_measurement_is_a_segment_of_its_own():
    """Boot 23: `kilo model fit` said "no self-calibration run" of the first two ever recorded:
    the kernel records the self-measurement as a TRICK run, and the segments skipped every trick run unless
    asked for tricks (and as a trick it has no joint-angle keys). It is the measure segment, tricks or not."""
    s = _measure_stream()
    for tricks in (False, True):
        segs = S.segments_of(23, s, tricks=tricks)
        assert [g.what for g in segs] == ["measure"], tricks
        g = segs[0]
        assert g.n == 80 and len(g.keys) == 80
        assert g.keys[g.k0 + 79].leg[1] == 78 * 4 and np.isfinite(g.meas).all()



# ---- the trot's rock ------------------------------------------------------------------------------
TROT_ROCK = Path(__file__).parent / "fixtures" / "trot_rock.json"


def _trot_groups(fitted: bool = True) -> list[dict]:
    """The fixture's groups: those trot_rock_extra_ms is fitted to (an 8-tick swing lifting 8 mm), or the
    others (the longer swings, and the 6 mm lift)."""
    import json

    from kilo.logs import learn
    gs = json.loads(TROT_ROCK.read_text())["groups"]
    return [g for g in gs if ((g["swing_ticks"], g["lift_mm"]) == learn.ROCK_FITTED) == fitted]


def _trot_rms(m: BodyModel, extra_ms: float) -> tuple[float, float]:
    """(rms, catch) over the fitted groups: the tips the pendulum gives (kilo.engine.trot_tip_deg, at the
    pairs' recorded landing) against the recorded ones, with the catch that fits them best (the feet's
    catch is the referee's own: the engine lands each pair where the tip is 0, which no catch changes)."""
    from kilo.logs import learn
    return learn.rock_catch(_trot_groups(), m, extra_ms)


def test_the_trot_pendulum_predicts_the_recorded_rock():
    """The trot lands each pair where its pendulum ends the diagonal upright, on the model's centre of
    mass and trot_rock_extra_ms. On every recorded 8-tick trot (eleven groups of three kernels' trots,
    forward and back, 355 diagonals) that pendulum predicts the tip each diagonal ended with within
    0.9 deg rms, and the number that fits them best is within 12 ms of the model's (the boots disagree
    with each other by more than the diagonals within a boot: resampling the builds puts the best
    number between 67 and 90 ms). The servos' dead time and response (50 + 70 ms) in its place miss by
    more than half as much again: it is a number of its own. The longer swings are not fitted by any
    number (worklist "The trot's rock")."""
    # the tip is 0 at one landing, rising with how far short of it the pair lands, and it is where the engine lands
    # a pair: further ahead the faster the walk
    lands = []
    for w, v in ((8, 144.0), (11, 201.6), (8, -57.6)):
        a, b = engine.trot_tip_deg(w, v, 0.0), engine.trot_tip_deg(w, v, 10.0)
        lands.append(10.0 * a / (a - b))
        assert a > b and abs(engine.trot_tip_deg(w, v, lands[-1])) < 1e-3
    assert lands[1] > lands[0] > M.stance_com()[0] > lands[2]
    rms, catch = _trot_rms(M, M.trot_rock_extra_ms)
    assert rms < 0.9 and 1.5 < catch < 4.0, (rms, catch)
    best = min((_trot_rms(M, float(e))[0], e) for e in range(0, 201, 2))
    assert abs(best[1] - M.trot_rock_extra_ms) <= 12, best
    assert _trot_rms(M, M.servo_lag_ms + M.servo_tau_ms)[0] > 1.5 * rms


# The pinned score (degrees rms) of the spec's model on the held-out recordings (0.83 / 1.22).
SCORE_PITCH = 0.84
SCORE_ROLL = 1.23
