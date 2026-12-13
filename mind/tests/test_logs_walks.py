"""Every recorded walk against the model's travel ([model.travel]; kilo.logs.walks).

The fixture (mind/tests/fixtures/walks.json) is every stretch of every walk in data/, rebuilt by
``python -m kilo.logs walks --write``. These tests hold that it is what the recordings give, and that the
spec's turning numbers and the walk's ground fraction are what the step clock's walks in it say, within
their spread between boots.
"""

from __future__ import annotations

import json
import math
import tomllib
from dataclasses import replace
from pathlib import Path

import pytest

from kilo.logs import walks
from kilo.planner.model import BodyModel



def _live_travel(m: BodyModel) -> BodyModel:
    """The model with the live spec's [model.travel] numbers: these tests hold what Kilo has learned of his
    travel to the recordings, so they read the spec itself, not the tests' frozen body."""
    t = tomllib.loads((Path(__file__).resolve().parents[2] / "protocol" / "spec.toml").read_text())["model"]["travel"]
    return replace(m, **{field: tuple((g, float(t[f"{g}_{key}"])) for g, _ in getattr(m, field))
                         for field, key in (("ground_frac", "ground_frac"), ("steer_frac", "steer_frac"),
                                            ("turn_frac", "turn_frac"), ("yaw_dps", "yaw_dps"),
                                            ("turn_yaw_dps", "turn_yaw_dps"))})


M = _live_travel(BodyModel())
FACTS = walks.load_fixture()
FIT = walks.fit(FACTS, M)


def _turning(gait: str, motion: str) -> dict:
    return next(g for g in FIT["turning"] if g["gait"] == gait and g["motion"] == motion)


def test_the_fixture_is_what_the_recordings_give():
    """Rebuilt from data/ (every boot's recordings joined, each walk once), the table is the fixture."""
    files = walks.data_files()
    if not files:
        pytest.skip("no recordings in data/")
    got = walks.table(walks.collect(files))
    want = json.loads(walks.FIXTURE.read_text())
    assert got["columns"] == want["columns"]
    assert len(got["rows"]) == len(want["rows"]) and len(got["walls"]) == len(want["walls"])
    for a, b in zip(got["rows"], want["rows"]):
        assert a == pytest.approx(b, abs=0.011), (a, b)
    assert [(w["boot"], w["run"], w["ground_frac"]) for w in got["walls"]] == \
           [(w["boot"], w["run"], w["ground_frac"]) for w in want["walls"]]


def test_the_wheels_read_the_turn_and_the_hold_s_trim_from_the_feet():
    """Boot 31's walk turning right at 58 mm/s with the heading hold's trim at -0.27: each side's stride is
    kTurnFrac (0.8) of the gait's, bent by the trim, so the feet ask (1 + 0.27) x 2 x 0.8 x 58 / track of
    two wheels; the gyro saw -15.5 deg/s, the model's share of those wheels and the walk's own turn
    in place within 1 deg/s of it."""
    (f,) = [f for f in FACTS if f.boot == 31 and f.run == 3]
    (r,) = f.rows
    assert (r.kernel, r.gait, r.dir, r.speed) == ("engine", "walk", "right", 58.0)
    trim = float(f.heading["trim"])
    want = -math.degrees((1 - trim) * 2 * 0.8 * 58.0 / M.track_mm)
    assert r.wheels_dps == pytest.approx(want, abs=1.0)
    assert r.yaw_dps == pytest.approx(-15.5, abs=0.3)
    assert abs(r.yaw_dps - walks.model_yaw(M, "walk", "turn", r.wheels_dps)) < 1.0


def test_only_the_step_clock_s_walks_are_fitted():
    """The tuned planner's gaits (no cadence in their stream marks) had other periods: their stretches are
    in the table, counted apart, and fit nothing."""
    assert walks.kernel_of({"cadence": "1.00"}) == "engine" and walks.kernel_of({"lead": "3"}) == "planner"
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
def test_each_gait_s_own_turn_is_the_mean_over_boots(gait, motion):
    """The own turn (what he turns that the feet do not ask: the left pull walking straight) at the model's
    share, averaged per boot then over the boots, is the model's within 0.1 deg/s; the model's turn misses
    every stretch by no more than the boots differ."""
    g = _turning(gait, motion)
    assert g["model_own_dps"] == pytest.approx(g["own_mean_dps"], abs=0.1), g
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


def test_the_walk_s_ground_fraction_is_the_model_s():
    """Three of the step clock's walks toward a wall at 58 mm/s went 0.81, 0.78 and 0.69 of the feet's push;
    the model's 0.76 is their mean. The trot and the crawl have no measurement that counts."""
    gr = {g["gait"]: g for g in FIT["ground"]}
    assert gr["walk"]["counted"] == 3 and M.ground_frac_of("walk") == pytest.approx(gr["walk"]["mean"], abs=0.005)
    assert gr["trot"]["counted"] == 0 and gr["crawl"]["counted"] == 0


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
