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
from kilo.protocol import kilo_protocol as P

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
        assert a.k0 == b.k0 and [k[1:] for k in a.keys] == [k[1:] for k in b.keys]
        assert np.allclose(np.nan_to_num(a.meas), np.nan_to_num(b.meas))


def test_the_model_predicts_the_held_out_recordings():
    """The pinned score of the model in the spec on every recording the fit never saw ([loops.fit] held_out_*: 17 walks and
    self-measurements, 13,761 ticks): it may get better; worse is a model change that has to say why."""
    held = {f"rec-card-b{b:02d}.krec" for b in (*P.LOOP_FIT_HELD_OUT_BOOTS, P.LOOP_FIT_HELD_OUT_RUN[0])}
    segs = [s for s in S.load_segments([f for f in S.default_files() if Path(f).name in held]) if s.held_out]
    t = S.total([S.score(s, S.replay(s, M)) for s in segs])
    assert t["n"] > 13_000
    assert t["rms_pitch"] < SCORE_PITCH and t["rms_roll"] < SCORE_ROLL, t
    # ...and better than the planner's own rigid prediction (no lag, no tipping) in both
    plan = S.total([S.score(s, p) for s, p in ((s, s.plan) for s in segs)])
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
        recs.append(tel(T0 + 3 + j * TEL_US, 1000 + j, nose_up=-2.3, roll=0.5, mode=P.Mode.STREAM))
    recs.append(run_mark(T0 + 90 * TEL_US, 4, P.RunKind.TRICK, P.RunEvent.END))
    return flight.parse_blocks(blocks(recs))


def test_trick_runs_are_fitting_data_when_asked(tmp_path):
    s = _trick_stream()
    assert S.segments_of(30, s) == []  # the default: walks only, as before
    segs = S.segments_of(30, s, tricks=True)
    assert len(segs) == 1
    seg = segs[0]
    assert seg.what == "trick:nod" and len(seg.keys) == 3 and seg.n == 80
    assert seg.start == "STAND" and seg.plan[-1][0] == 0.0  # the board's reference as TELEMETRY had it
    pred = S.replay(seg, M)
    assert np.isfinite(pred).all()
    again = S.load_segments([S.save_segments(segs, tmp_path / "t.json")])
    assert [k for _, k, _ in again[0].keys] == [k for _, k, _ in seg.keys] and again[0].what == "trick:nod"
    assert np.allclose(S.replay(again[0], M), pred)


def _measure_stream(n: int = 80):
    """A self-measurement as the kernel records it (boot 23, build 8760b01f: kernel/mind/record/recorder.cpp
    measure_begin): a run of kind TRICK labelled by its "measure" MARK, its POSE keys every tick with four feet
    (flags 0, not joint angles), STREAM telemetry, the "end" MARK."""
    from kilo.logs import flight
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
        assert g.keys[-1][1] == g.k0 + 79 and g.keys[-1][2].leg[1] == 78 * 4 and np.isfinite(g.meas).all()


# The pinned score (degrees rms) of the spec's model on the held-out recordings (0.83 / 1.22).
SCORE_PITCH = 0.84
SCORE_ROLL = 1.23
