"""Every recorded walk against the model's travel ([model.travel]; kilo.logs.walks).

The walks are read from data/ itself (walks.data_facts). These tests hold that the spec's turning numbers and
the walk's ground fraction are what the step clock's walks there say, within their spread between boots; that
each gait's own turn is their mean over boots is test_data.py's test_data_is_refreshed (kilo.logs.refresh).
"""

from __future__ import annotations

import math

import numpy as np
import pytest

from kilo.logs import walks
from kilo.protocol import kilo_protocol as P

M = walks.live_model()  # what Kilo has learned of his travel, from the spec itself (not the tests' frozen body)
FACTS = walks.data_facts()
FIT = walks.fit(FACTS, M)


def _turning(gait: str, motion: str) -> dict:
    return next(g for g in FIT["turning"] if g["gait"] == gait and g["motion"] == motion)


def test_the_wheels_read_the_turn_and_the_hold_s_trim_from_the_feet():
    """Boot 31's walk turning right at 58 mm/s with the heading hold's trim at -0.27: each side's stride is
    turn_stride_frac of the gait's, bent by the trim, so the feet ask (1 + 0.27) x 2 x that x 58 / track of
    two wheels; the gyro saw -15.5 deg/s, the model's share of those wheels and the walk's own turn
    in place within 1 deg/s of it."""
    (f,) = [f for f in FACTS if f.boot == 31 and f.run == 3]
    (r,) = f.rows
    assert (r.kernel, r.gait, r.dir, r.speed) == ("engine", "walk", "right", 58.0)
    trim = f.heading["trim"]
    want = -math.degrees((1 - trim) * 2 * P.LOOP_HEADING_TURN_STRIDE_FRAC * 58.0 / M.track_mm)
    assert r.wheels_dps == pytest.approx(want, abs=1.0)
    assert r.yaw_dps == pytest.approx(-15.5, abs=0.3)
    assert abs(r.yaw_dps - walks.model_yaw(M, "walk", "turn", r.wheels_dps)) < 1.0


def test_only_the_step_clock_s_walks_are_fitted():
    """The tuned planner's gaits (no cadence in their WALK_TIMING) had other periods: their stretches are
    in the table, counted apart, and fit nothing."""
    kinds = {r.kernel for f in FACTS for r in f.rows}
    assert kinds == {"engine", "planner"}
    for g in FIT["turning"]:
        if g["stretches"]:
            assert min(g["boots"]) >= 19, g   # the step clock's first walks are boot 19's


def test_the_turn_in_place_shares_are_the_model_s():
    """Turning in place the walk turns 0.196 and the trot 0.140 of the wheels, each fitted over left and right
    turns in several boots; the model's are within twice the spread over the boots drawn again (and 0.01)."""
    for gait in ("walk", "trot"):
        g = _turning(gait, "turn")
        fit = g["fit"]
        assert fit is not None and fit["frac_sd"] < 0.02, g
        assert abs(g["model_frac"] - fit["frac"]) <= max(2 * fit["frac_sd"], 0.01), g


def test_the_trot_s_steer_share_is_the_model_s():
    """Walking straight the trot's steers both ways spread its wheels enough to fit the share: 0.10, against
    the 0.13 the walk's steering once gave every gait. The walk's straight walks spread too little (the hold
    keeps them near one trim) to fit a share of their own: the model takes its turn's."""
    g = _turning("trot", "straight")
    assert g["fit"] is not None and abs(g["model_frac"] - g["fit"]["frac"]) <= 2 * g["fit"]["frac_sd"], g
    assert _turning("walk", "straight")["fit"] is None
    assert dict(M.steer_frac)["walk"] == dict(M.turn_frac)["walk"]


@pytest.mark.parametrize("gait,motion", [("walk", "straight"), ("walk", "turn"), ("trot", "straight"),
                                         ("trot", "turn"), ("crawl", "straight")])
def test_each_gait_s_turn_misses_no_more_than_the_boots_differ(gait, motion):
    """With its own turn the mean over boots (what he turns that the feet do not ask: the left pull walking
    straight; kilo.logs.refresh holds it there), the model's turn misses every stretch by no more than the
    boots differ."""
    g = _turning(gait, motion)
    spread = g["own_sd_dps"] if g["own_sd_dps"] is not None else 0.5
    assert abs(g["model_off_dps"]) < spread and g["model_rms_dps"] < spread + 1.0, g


def test_the_left_pull_is_the_walk_s_and_not_the_pack_s_or_the_speed_s():
    """Walking straight the walk turns left (+4.3 deg/s over six boots, every boot +0.9 or more); the trot does
    not (-0.2, boots either side). Neither shows a trend with speed beyond its spread over the boots."""
    w, t = _turning("walk", "straight"), _turning("trot", "straight")
    assert all(v > 0.5 for v in w["own_by_boot"].values()) and w["own_mean_dps"] > 3.0
    assert abs(t["own_mean_dps"]) < t["own_sd_dps"]
    for g in (w, t):
        s = g["own_by_speed"]
        assert s is not None and abs(s["dps_per_mm_s"]) < 2 * s["dps_per_mm_s_sd"], g


def test_a_gait_s_ground_fraction_is_the_model_s_once_measured():
    """A gait whose walks toward a wall count three times or more has the model's ground fraction at their
    mean; with fewer the model keeps its number and the worklist says it is unmeasured."""
    for g in FIT["ground"]:
        if g["counted"] >= 3:
            assert M.ground_frac_of(g["gait"]) == pytest.approx(g["mean"], abs=0.005), g


def test_the_plan_predicts_no_swing_in_the_trot():
    """The trot rocks 3 to 6 deg of roll per cycle at every speed; the plan's prediction is flat (the
    pendulum places the feet, the prediction does not carry its rock): worklist "The trot's rock"."""
    for g in FIT["rock"]:
        if g["kernel"] == "engine" and g["gait"] == "trot":
            assert g["roll_swing"] > 3.0 and g["roll_swing_model"] == 0.0, g


def test_learn_reports_every_walk():
    """`kilo log learn` (and the boot check) report each stretch with the model's turn and its own turn."""
    from kilo.logs import learn

    d = walks.report(FACTS, M)
    row = next(r for r in d["rows"] if r["boot"] == 31 and r["run"] == 3)
    assert row["own_dps"] == pytest.approx(row["yaw_dps"] - 0.2 * row["wheels_dps"], abs=0.01)
    text = learn.format_report({"walks": d}, ("walks",))
    assert "| b31 | 3 | engine | walk | right | 58.0 |" in text and "| trot | straight |" in text
    assert "walks" in learn.SECTIONS


def test_the_sway_says_how_he_rocks():
    """What the watch compares a walk with (kernel/mind/engine/sway.h) follows him: over the readings of each gait's
    walks, however the boots differ, he is nearer to it on both axes than to his own mean attitude, which is all the
    attitude of the feet says of a trot; and the rules that stop a play name next to none of them (every one of these
    walks went on)."""
    from kilo.logs import events, flight
    from kilo.log import DEFAULT_DIR

    by: dict[str, list[tuple[np.ndarray, np.ndarray]]] = {}
    for boot in (21, 26, 44):
        s = flight.load(DEFAULT_DIR / f"rec-card-b{boot}.krec")
        for run in (r for r in s.runs if r.kind == "walk"):
            seen = [w for w in events.watch(s, P.WatchMove.WALK) if run.begin_us <= w.t_us <= (run.end_us or w.t_us)]
            timing = s.records("WALK_TIMING", run.id)
            if len(seen) < 100 or len({t["gait"] for t in timing}) != 1:
                continue
            assert all(w.predicted == (True, True) for w in seen)
            off = np.array([w.off for w in seen])
            by.setdefault(timing[0]["gait"], []).append((off + [w.expected for w in seen], off))
    assert {"walk", "trot"} <= set(by)
    for gait, walks_ in by.items():
        his, off = (np.concatenate([x[i] - x[i].mean(axis=0) for x in walks_]) for i in (0, 1))
        assert (off.std(axis=0) < 0.95 * his.std(axis=0)).all(), (gait, off.std(axis=0), his.std(axis=0))
    readings = sum(g["readings"] for g in FIT["sway"])
    assert readings > 0 and sum(sum(g["would_stop"].values()) for g in FIT["sway"]) <= readings / 1000
