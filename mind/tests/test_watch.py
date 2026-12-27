"""Every move is watched (kilo.logs.watch, kernel/mind/engine/predict.h): the boot-21 pee, which tipped him
over while the log said DONE, is flagged OFF BALANCE now, and the model refuses it; the engine's pee is not
refused and stays on the model's path in the trick dynamics. The watch's one rule: what the board takes
back and how soon, from the spec; past the room the model leaves him, not behind the move."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from kilo import engine
from kilo.logs import events, flight, watch

FIXTURE = Path(__file__).parent / "fixtures" / "pee_2026_12_01_b21.json"


def _play():
    return watch.from_fixture(json.loads(FIXTURE.read_text()))


def test_the_boot_21_pee_is_flagged_off_balance():
    p = _play()
    assert p.reason == "DONE" and len(p.keys) == 10  # what the mind said of it then
    j = watch.judge(p)
    assert j["off_balance"], j
    o = j["onset"]
    # over to his right (roll -) and the nose up, against the model's lean the other way, going at 150 deg/s:
    # past the room that way (the landing on the lifted right hind foot, and that landing's own edge)
    assert o["roll"] < -15 and o["model_roll"] > 0 and o["nose_up"] > 10 and o["axis"] == "roll", o
    assert o["rate"] < -100 and abs(o["ahead"]) > o["room"], o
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
    def path(at: float) -> float:
        u = min(1.0, max(0.0, at / 30))
        u = (1 - np.cos(np.pi * u)) / 2  # the move's ease
        return 0.5 if u <= 0.833 else 0.5 + (-7.0 - 0.5) * (u - 0.833) / (1 - 0.833)

    # the body's answer: the servos' dead time, then their lag, as the watch has it
    roll, x = path(-watch.DEAD_TICKS), -watch.DEAD_TICKS
    for i in range(0, 40):
        while x < i - watch.DEAD_TICKS:
            x += 0.25
            roll += (path(x) - roll) * (1 - np.exp(-0.25 * P.TICK_MS / P.MODEL_SERVO_TAU_MS))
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


def test_how_soon_anything_acts_comes_from_the_spec():
    """The board's correction: its low-pass (1/4 a tick: 69.5 ms) and the servos (50 + 70 ms); a stop: the
    next reading (40 ms), a tick, the servos. Its reach 15 deg, its rate 50 deg/s."""
    assert abs(watch.BOARD_S - 0.1895) < 0.001 and abs(watch.STOP_S - 0.18) < 1e-9
    assert watch.REACH_DEG == 15 and watch.FOLLOW_DPS == 50
    assert watch.lead(5, 20, 15, 0) == (watch.BOARD_S, True)       # four feet: both axes
    assert watch.lead(5, 20, 15, 1) == (watch.BOARD_S, True)
    assert watch.lead(5, 20, 4 | 8 | 16, 0)[1] and not watch.lead(5, 20, 4 | 8 | 16, 1)[1]  # hind feet: roll
    assert not watch.lead(5, 20, 1 | 2 | 4, 0)[1]                  # three feet: nothing
    assert watch.lead(16, 20, 15, 0) == (watch.STOP_S, False)      # past its reach
    assert watch.lead(5, 60, 15, 0) == (watch.STOP_S, False)       # faster than it follows
    assert watch.room_that_way((1, 2, 3, 4), 0, 1) == 1 and watch.room_that_way((1, 2, 3, 4), 1, -1) == 4
    assert watch.room_that_way(None, 0, 1) == 90


def _still(roll_of, path_roll=0.0) -> watch.Play:
    """A still stand, two keys of one move to `path_roll` over 0.5 s; the readings' roll roll_of(s), every 40 ms."""
    from kilo.protocol import kilo_protocol as P

    p = watch.Play("still", 0, end_us=3_000_000, reason="DONE", base_tick=1000)
    ang = [0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30]
    p.keys = [watch.Key(1025, 0x4F, ang, round(2.3 * 16), round(path_roll * 16)),
              watch.Key(1150, 0x0F, ang, round(2.3 * 16), round(path_roll * 16))]
    p.model = {"pitch": [2.3], "roll": [path_roll], "wide": [0.0], "knot": {}}
    for i in range(75):
        m = P.Telemetry(tick=1000 + 2 * i, pitch=round(2.3 * 16), roll=round(roll_of(i * 0.04) * 16), mode=3)
        p.telemetry.append((i * 40_000, m))
    return p


def test_the_one_rule_stops_what_goes_past_the_room():
    """Standing (the model's room: 21.7 deg roll each way): leaning slowly to 12 deg is not stopped; going
    over at 60 deg/s is, as its roll carried on for 180 ms passes the room; behind the move (the model rolls
    him to 15, he stays level) is not."""
    assert not watch.judge(_still(lambda s: min(12.0, 4 * s)))["off_balance"]
    j = watch.judge(_still(lambda s: 0.0 if s < 1 else 60 * (s - 1)))
    o = j["onset"]
    assert j["off_balance"] and o["axis"] == "roll" and 1.1 < o["at_s"] < 1.3, o
    assert abs(o["ahead"] - (o["error"] + o["rate"] * o["lead_s"])) < 0.6 and o["ahead"] > o["room"]
    assert not watch.judge(_still(lambda s: 0.0, path_roll=15.0))["off_balance"]


def test_a_play_near_the_model_is_not_flagged():
    # the same boot's sitting face wash (a front paw up beside the face): within a few degrees of the model
    p = watch.from_fixture(json.loads((FIXTURE.parent / "wash_face_2026_12_01_b21.json").read_text()))
    j = watch.judge(p)
    assert not j["off_balance"] and not j["tips"], j
    assert j["worst"]["off"] < 8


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
        if label not in ("fitted", "com_dy_mm-3", "com_dy_mm+3", "softer, further right", "slow servos 70+100ms"):
            continue
        sim = D.simulate(t, p, start=D.STAND, end=D.STAND)
        assert sim.fell is None, label
        assert float(np.min(sim.roll)) > -3 and float(np.max(sim.roll)) < 10, (label, sim.roll.min(), sim.roll.max())


@pytest.mark.parametrize("name,base", [("sniff", "sit"), ("sniff", "stand"), ("check_around", "sit"),
                                       ("check_around", "stand")])
def test_the_random_modes_own_tricks_are_not_refused(name, base):
    """The random mode's sniff and check around (the original's, as the engine makes them from the posture he
    holds): neither tips him nor overloads a servo by the predictor."""
    _, p = engine.skill(name, at=base)
    assert not p["tips"] and p["over_s"] == 0 and p["load_kgcm"] < 0.9


def test_the_play_line_with_and_without_its_design():
    """The mind's play line carries the move's design number (spec [designs]) when it has one (an older
    recording's play, read by kilo.logs.events)."""
    for text, name, mirrored, design, tick in [
        ("trick hi: playing (id 3, speed 64/64, design 1), from body tick 812", "hi", False, 1, 812),
        ("trick rear_up: playing (id 4, speed 64/64, mirrored, design 2), from body tick 9", "rear_up", True, 2, 9),
        ("trick be_standing: playing (id 215, speed 64/64), from body tick 7", "be_standing", False, None, 7),
    ]:
        (p,) = events.plays(flight.of_log(f"1 I {text}\n"))
        assert (p.trick, p.mirror, p.design, p.base_tick) == (name, mirrored, design, tick)
