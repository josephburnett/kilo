"""Every move is watched (kilo.logs.watch, kernel/mind/engine/predict.h): the boot-21 pee, which tipped him
over while the log said DONE, is flagged OFF BALANCE now, and the model refuses it; the engine's pee is not
refused and stays on the model's path in the trick dynamics."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from kilo import engine
from kilo.logs import watch

FIXTURE = Path(__file__).parent / "fixtures" / "pee_2026_12_01_b21.json"


def _play():
    return watch.from_fixture(json.loads(FIXTURE.read_text()))


def test_the_boot_21_pee_is_flagged_off_balance():
    p = _play()
    assert p.reason == "DONE" and len(p.keys) == 10  # what the mind said of it then
    j = watch.judge(p)
    assert j["off_balance"], j
    o = j["onset"]
    # over to his right (roll -) and the nose up, against the model's lean the other way
    assert o["roll"] < -15 and o["model_roll"] > 0 and o["nose_up"] > 15, o
    assert 1.0 < o["at_s"] < 2.0
    assert j["worst"]["off"] > 30
    # the model (the predictor asked again with the keys he was sent) says the move tips him
    assert j["tips"] and "uncertainty" in j["why"]
    text = watch.format_report([dict(j, t_s=232.0)], "b21")
    assert "1 OFF BALANCE" in text and "!!! OFF BALANCE" in text and "THE MODEL SAYS HE TIPS" in text


def _lie_down(knot: str | None) -> watch.Play:
    """Boot 23's lie-down, simplified: one eased move of 30 ticks, level until 5/6 of the way (the left front knee
    at the end of its travel), then over 7 degrees onto his right side; the mind's model marks, with or without
    the knot (`model knot=0:833:213:5`: frame 0, 0.833 of the way, pitch 21.3 nose down, roll 0.5)."""
    from kilo.protocol import kilo_protocol as P

    p = watch.Play("be_resting", 0, end_us=1_400_000, reason="DONE", base_tick=1000)
    ang = [-30, -80, -45, 60, 60, -30, -30, -45, -45, -30, -30]
    p.keys = [watch.Key(1030, 0x4F, ang, round(21.3 * 16), round(-7.0 * 16)),
              watch.Key(1035, 0x0F, ang, round(21.3 * 16), round(-7.0 * 16))]
    p.model = {"pitch": [21.3], "roll": [-7.0], "wide": [0.0]}
    if knot is not None:
        p.model["knot"] = {0: (0.833, 21.3, 0.5)} if knot else {}
    for i in range(0, 40):
        at = i - watch.LAG_TICKS
        u = min(1.0, max(0.0, at / 30))
        u = (1 - np.cos(np.pi * u)) / 2  # the move's ease
        roll = 0.5 if u <= 0.833 else 0.5 + (-7.0 - 0.5) * (u - 0.833) / (1 - 0.833)
        m = P.Telemetry(tick=1000 + i, pitch=round(2.3 * 16), roll=round(roll * 16), mode=3)
        p.telemetry.append((i * 20_000, m))
    return p


def test_the_watch_follows_the_models_bend():
    """Boot 23: every lie-down and stand-up 5 to 6 degrees of roll "off the model" for a moment,
    because the watch drew a straight line between the frame ends where the model's path bends (the left front
    knee reaching the end of its servo's travel). Through the knot the same readings are on the model."""
    bent = watch.judge(_lie_down("0:833:213:5"))
    straight = watch.judge(_lie_down(""))
    assert abs(straight["axes"]["roll"]["worst"]) > 4.0, straight["axes"]
    assert abs(bent["axes"]["roll"]["worst"]) < 1.0, bent["axes"]
    assert bent["axes"]["roll"]["rms"] < 0.3 < straight["axes"]["roll"]["rms"]


def test_a_play_near_the_model_is_not_flagged():
    # the same boot's sitting face wash (a front paw up beside the face): within a few degrees of the model
    p = watch.from_fixture(json.loads((FIXTURE.parent / "wash_face_2026_12_01_b21.json").read_text()))
    j = watch.judge(p)
    assert not j["off_balance"] and not j["tips"], j
    assert j["worst"]["off"] < watch.BAND_DEG


def test_the_engine_pee_is_not_refused_and_holds_in_the_dynamics():
    from kilo.tricks import dynamics as D

    for base in ("stand", "sit"):
        t, info = engine.pee(base, tempo=0.75)
        pr = info["prediction"]
        assert not pr["tips"] and pr["margin"] >= 7.0, pr
        assert info["margin"] >= 9.5  # kPeeMarginMm on the feet's model
        # the leg up: the model's roll is the lean away from it, a few degrees, the same in the dynamics
        lifted = [f for f in pr["frames"] if not f["four_feet"]]
        assert lifted and all(2 < f["roll"] < 10 for f in lifted[1:]), pr["frames"]
    t, info = engine.pee("stand", tempo=0.75)
    for label, p in D.bands():
        if label not in ("fitted", "com_dy-3", "com_dy+3", "softer, further right", "slow servos 70+100ms"):
            continue
        sim = D.simulate(t, p, start=D.STAND, end=D.STAND)
        assert sim.fell is None, label
        assert float(np.min(sim.roll)) > -3 and float(np.max(sim.roll)) < 10, (label, sim.roll.min(), sim.roll.max())


@pytest.mark.parametrize("name,base", [("sniff", "sit"), ("sniff", "stand"), ("check_around", "sit"),
                                       ("check_around", "stand")])
def test_the_random_modes_own_tricks_are_not_refused(name, base):
    """The random mode's sniff and check around (the original's, as the engine makes them from the posture he
    holds): neither tips him nor overloads a servo by the predictor."""
    p = engine.predict(name, start=base)
    assert not p["tips"] and p["over_s"] == 0 and p["load_kgcm"] < 0.9


def test_the_play_line_with_and_without_its_design():
    """The mind's play line carries the move's design number (spec [designs]) when it has one."""
    for text, name, mirrored, tick in [
        ("trick hi: playing (id 3, speed 64/64, design 1), from body tick 812", "hi", None, "812"),
        ("trick rear_up: playing (id 4, speed 64/64, mirrored, design 2), from body tick 9", "rear_up", ", mirrored", "9"),
        ("trick be_standing: playing (id 215, speed 64/64), from body tick 7", "be_standing", None, "7"),
    ]:
        m = watch._PLAY.search(text)
        assert m is not None and m.group(1) == name and m.group(4) == mirrored and m.group(5) == tick
