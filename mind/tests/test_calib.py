"""The self-calibration's own numbers (kilo.measure.calib: script 3's quick lifts, head and tail; kilo model fit)
and the kitchen-scale run (kilo.measure.scale; kilo model scale). The full replay fit takes minutes: it is
checked by ``kilo model fit --simulate``, here only its parts."""

import math
from dataclasses import replace

import numpy as np

from kilo import cli
from kilo.measure import calib as CB
from kilo.measure import scale as SK
from kilo.measure import script as SC
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_spec
from kilo.vbody.physics import Physics

M = BodyModel()


def test_script_3_turns_the_head_and_swings_the_tail_with_the_legs_still():
    ticks = SC.poses()
    E = SC.SCRIPT.index
    for name, joint, deg in (("head", 0, SC.HEAD_PAN_DEG), ("tail", 2, SC.TAIL_SWING_DEG)):
        ts = [t for t in ticks if SC.STEPS[t.step].exp == E(name)]
        held = [t.head for t in ts if t.head is not None]
        assert max(h[joint] for h in held) == deg and min(h[joint] for h in held) == -deg
        assert all(h[k] == 0 for h in held for k in range(3) if k != joint)
        assert all(t.x == (0, 0, 0, 0) and t.z == (SC.HOME_Z,) * 4 for t in ts)  # the legs do not move
        plus = [st for st in SC.STEPS if st.exp == E(name) and st.phase == "plus"]
        assert len(plus) == SC.HEAD_REPEATS and all(st.head[joint] == deg for st in plus)
        # a turn is a ramp, not a jump: at most 90 / 15 = 6 degrees a tick (300 deg/s; the safety slew 500)
        steps = [abs(b.head[joint] - a.head[joint]) for a, b in zip(ts, ts[1:]) if a.head and b.head]
        assert max(steps) <= math.ceil(2 * deg / SC.HEAD_MOVE)
    assert all(t.head is None for t in ticks if SC.STEPS[t.step].exp not in (E("head"), E("tail")))
    assert ticks[-1].head is None


def test_script_3_lifts_each_foot_quickly_on_the_tripods_side():
    E = SC.SCRIPT.index
    for name, leg in (("quick_lf", 0), ("quick_rf", 1), ("quick_rb", 2), ("quick_lb", 3)):
        ups = [st for st in SC.STEPS if st.exp == E(name) and st.phase == "up"]
        assert len(ups) == 2 * SC.QUICK_REPEATS and all(st.ticks == SC.QUICK_UP_TICKS for st in ups)
        assert all(st.dz[leg] == -SC.LIFT_MM and sum(st.dz) == -SC.LIFT_MM for st in ups)
        assert {st.dx[0] for st in ups} == set(SC.QUICK_X[leg])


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


def test_synthetic_run_carries_the_planted_signs():
    seg, names, phases = CB.synth_segment(CB.TRUTH, seed=2, swing={"head": 0.08, "tail": -0.04})
    assert seg.n == SC.max_ticks() and np.isfinite(seg.meas).all()
    s = CB.swing_signs(names, phases, seg.meas)
    assert s["head"]["sign"] == 1 and s["tail"]["sign"] == -1


def test_proposal_writes_only_what_is_significant():
    learned = kilo_spec.LEARNED.read_text()
    res = CB.Result(["give_lf", "give_rb", "sway_r_hz", "lag"], {"give_lf": 1.0, "give_rb": 1.0, "sway_r_hz": 0.0,
                                                                "lag": 50.0},
                    {"give_lf": 1.6, "give_rb": 1.05, "sway_r_hz": 4.6, "lag": 52.0},
                    {"give_lf": 0.1, "give_rb": 0.1, "sway_r_hz": 0.3, "lag": 4.0}, 1.0, 0.5, {}, {},
                    signs={"head": {"sign": -1, "diff_deg": -0.1, "pm": 0.01, "verdict": "x"},
                           "tail": {"sign": 0, "diff_deg": 0.0, "pm": 0.01, "verdict": "not called"}})
    new, notes = CB.proposal(res, learned)
    d = CB.learned_diff(learned, new)
    assert "+servo_give = [1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.0, 1.6, 1.0, 1.0, 1.0, 1.6, 1.0, 1.0, 1.0]" in d
    assert "+sway_roll_hz = 4.6" in d and "+pan_sign = -1.0" in d
    assert "servo_lag_ms" not in d and "\n+sign =" not in d  # within 2 +-, and the tail not called
    assert sum("proposed" in n for n in notes) == 3


def test_the_sway_rings_and_settle_does_not():
    """Physics with the model's sway (sway=True) overshoots a roll step and comes back; without it, it does
    not overshoot."""
    def roll_step(model, sway):
        ph = Physics(model, inset_mm=0.0, sway=sway, lag_ms=0.0, tau_ms=10.0)
        z = [76.0] * 4
        out = []
        for k in range(60):
            dz = 3.0 if k >= 5 else 0.0
            ph.command([0.0] * 4, [z[0] - dz, z[1] + dz, z[2] + dz, z[3] - dz])
            ph.step()
            out.append(ph.roll)
        return np.array(out)
    flat = replace(M, leg_dz_mm=(0.0, 0.0, 0.0, 0.0))  # no twist: one rest on four feet, not a wobbly table
    swayed = replace(flat, sway_roll_hz=5.0, sway_roll_damp=0.2, sway_pitch_hz=8.0, sway_pitch_damp=0.6)
    a, b = roll_step(flat, False), roll_step(swayed, True)
    assert abs(a[-1] - b[-1]) < 0.05 and a[-1] > 3.0
    assert a.max() <= a[-1] + 0.01 and b.max() > b[-1] * 1.05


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
