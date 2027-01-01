"""The self-measurement's fit (kilo.measure.calib; kilo model fit) and the kitchen-scale run (kilo.measure.scale;
kilo model scale)."""

import math

import numpy as np

from kilo import cli
from kilo.measure import calib as CB
from kilo.measure import scale as SK
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_spec

M = BodyModel()


def test_the_routines_script_turns_the_head_and_swings_the_tail_with_the_legs_still():
    """Read through the library as the mind plays it (kernel/mind/measure/script.h)."""
    keys, names, phases = CB.script(M)
    for name, joint in (("head", 0), ("tail", 2)):
        held = [k for k, n in zip(keys, names) if n == name and k.head[0] != -32768]
        turns = [k.head[joint] / 16 for k in held]
        assert max(turns) == -min(turns) == 45
        assert all(k.head[j] == 0 for k in held for j in range(3) if j != joint)
        assert len({tuple(k.leg) for k in held}) == 1  # the legs do not move
        assert max(abs(np.diff(turns))) <= 6  # a turn is a ramp (300 deg/s; the board's slew 500)
        assert {"plus", "minus"} <= {p for p, n in zip(phases, names) if n == name}
    assert all(k.head[0] == -32768 for k, n in zip(keys, names) if n not in ("head", "tail"))


def test_swing_signs_from_the_roll():
    names, phases, meas = [], [], []
    rng = np.random.default_rng(1)
    for which, d in (("head", +0.10), ("tail", -0.05)):
        for _ in range(3):
            for ph, r in (("plus", d / 2), ("minus", -d / 2)):
                names += [which] * 25
                phases += [ph] * 25
                meas.append(np.column_stack([np.zeros(25), np.round((0.4 + r + rng.normal(0, 0.03, 25)) * 16) / 16]))
    s = CB.swing_signs(names, phases, np.vstack(meas))
    assert s["head"]["sign"] == 1 and abs(s["head"]["diff_deg"] - 0.10) < 0.03
    assert s["tail"]["sign"] == -1 and abs(s["tail"]["diff_deg"] + 0.05) < 0.03
    # nothing but the noise: not called
    flat = np.column_stack([np.zeros(len(names)), np.round((0.4 + rng.normal(0, 0.03, len(names))) * 16) / 16])
    assert CB.swing_signs(names, phases, flat)["head"]["sign"] in (0,)


def test_the_fit_finds_what_was_planted():
    """A run made on a body that is not the model's: the fit gets its numbers back, says which differ, and calls the
    head's and the tail's signs."""
    truth = {"imu_pitch": 1.5, "imu_roll": -1.0, "com_x": -5.0, "com_y": -2.0, "sag": 5.0, "twist": 1.0, "lag": 60.0,
             "tau": 60.0}
    seg, names, phases = CB.synth_segment(truth, seed=2, swing={"head": 0.08, "tail": -0.04})
    assert np.isfinite(seg.meas).all()
    s = CB.swing_signs(names, phases, seg.meas)
    assert s["head"]["sign"] == 1 and s["tail"]["sign"] == -1
    res = CB.fit([seg], names=tuple(truth))
    for k, within in (("imu_pitch", 0.05), ("imu_roll", 0.05), ("com_x", 0.5), ("com_y", 0.5), ("sag", 0.3),
                      ("twist", 0.2), ("lag", 5.0), ("tau", 5.0)):
        assert abs(res.values[k] - truth[k]) < within, (k, res.values[k], truth[k])
        assert res.significant(k), (k, res.values[k], res.pm[k])
    assert res.score1["rms"] < 0.05 < res.score0["rms"]


def test_the_legs_shared_give_is_the_sag():
    v = CB.shared({"sag": 4.0, "give_lf": 1.5, "give_rf": 1.5, "give_rb": 1.0, "give_lb": 1.0})
    assert v == {"sag": 5.0, "give_lf": 1.2, "give_rf": 1.2, "give_rb": 0.8, "give_lb": 0.8}


def test_proposal_writes_only_what_is_significant():
    learned = kilo_spec.LEARNED.read_text()
    old = kilo_spec.load()
    now = old["model"]["correction"]
    names = {"give_lf": (1.0, 1.6, 0.1), "give_rb": (1.0, 1.05, 0.1), "lag": (50.0, 52.0, 4.0), "tau": (70.0, 61.4, 2.0),
             "com_x": (now["com_dx_mm"], 1.23, 0.3), "com_z": (now["com_dz_mm"], 20.0, 0.1), "track": (70.0, 74.0, 0.5),
             "twist": (0.34, 1.34, 0.1), "lag_lf": (0.0, 30.0, 1.0)}
    res = CB.Result(list(names), *({k: v[i] for k, v in names.items()} for i in range(3)), 1.0, 0.5, {}, {},
                    signs={"head": {"sign": -1, "diff_deg": -0.1, "pm": 0.01, "verdict": "x"},
                           "tail": {"sign": 0, "diff_deg": 0.0, "pm": 0.01, "verdict": "not called"}})
    text, notes = CB.proposal(res, learned, "a test")
    new = kilo_spec.load(text)
    c, about = new["model"]["correction"], new["model"]["about"]
    assert [c["servo_give"][j] for j in (8, 12, 10, 14)] == [1.6, 1.6, 1.0, 1.0]  # LF's two; RB within its error
    assert (new["model"]["servo_tau_ms"], new["model"]["servo_lag_ms"]) == (61, old["model"]["servo_lag_ms"])
    assert c["com_dx_mm"] == 1.2 and about["correction.com_dx_mm"][2] == "LEARNED: a test"
    assert c["com_dz_mm"] == now["com_dz_mm"]  # at the edge of what is plausible
    assert np.allclose(np.subtract(c["leg_dz_mm"], now["leg_dz_mm"]), [0.5, -0.5, 0.5, -0.5])
    assert new["params"] == old["params"] and any("LEG_W_MM's default in protocol/model.toml to 74" in n for n in notes)
    assert new["model"]["head"]["pan_sign"] == -1.0 and new["model"]["tail"]["sign"] == old["model"]["tail"]["sign"]
    assert sum(n.endswith("proposed") for n in notes) == 5


def test_scale_gets_a_planted_height_back():
    W, T = 358.0, M.track_mm
    h, y = SK.model_height(M) + 6.0, -1.0
    rs = []
    for side, s in (("left", 1), ("right", -1)):
        for roll in (0.0, 8.0 * s):
            t = math.tan(math.radians(roll))
            rs.append(SK.Reading(side, round(W * (0.5 + s * (y + h * t) / T)), roll + M.imu_roll_deg))
    f = SK.fit(rs, W)
    assert abs(f.h_mm - h) < 1.0 and abs(f.y_mm - y) < 0.3 and f.h_pm < 2.0
    assert abs(f.com_dz_mm - (M.com_dz_mm + 6.0)) < 1.0


def test_cli_scale(capsys):
    assert cli.main(["model", "scale", "--weight", "358", "--reading", "left,180,0.5", "--reading", "left,232,8.5",
                     "--reading", "right,178,0.5", "--reading", "right,126,8.5"]) == 0
    out = capsys.readouterr().out
    assert "above the floor in the calibration posture" in out and "com_dz_mm" in out
