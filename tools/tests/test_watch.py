"""Every move is watched (kilo.logs.watch, kernel/mind/engine/predict.h): the boot-21 pee, which tipped him
over while the log said DONE, is flagged OFF BALANCE now, and the model refuses it; the engine's pee is not
refused and stays on the model's path in the trick dynamics. The watch's one rule: what the board takes
back and how soon, from the spec; past the room the model leaves him, not behind the move."""

from __future__ import annotations

from pathlib import Path

import pytest

from kilo import engine
from kilo.logs import boot, card, events, flight, watch
from kilo.logs.stages import expected
from kilo.protocol import kilo_protocol as P
from built import Tape

B21 = Path(__file__).resolve().parents[2] / "data" / "rec-card-b21.krec"


@pytest.fixture(scope="module")
def b21():
    return watch.plays(flight.load(str(B21)))


def test_the_boot_21_pee_is_flagged_off_balance(b21):
    p = next(p for p in b21 if p.name == "alive_pee_sit")
    assert p.reason == "DONE" and p.keys == 10  # what the mind said of it then
    j = watch.judge(p)
    assert j["off_balance"], j
    o = j["onset"]
    # over to his right (roll -) and the nose up, against the model's lean the other way, going at 150 deg/s:
    # past the room that way (the landing on the lifted right hind foot, and that landing's own edge)
    assert o["roll"] < -9 and o["model_roll"] > 5 and o["nose_up"] > 5 and o["axis"] == "roll" and o["at_s"] < 1.25, o
    assert o["rate"] < -100 and abs(o["ahead"]) > o["room"], o
    assert 1.0 < o["at_s"] < 2.0
    assert j["worst"]["off"] > 30 and o["rule"] == "ROOM"
    # the model (the predictor asked again with the keys he was sent) says the move tips him
    assert j["tips"] and "uncertainty" in j["why"]
    text = watch.format_report([dict(j, t_s=232.0)], "b21")
    assert "1 OFF BALANCE" in text and "!!! OFF BALANCE" in text and "THE MODEL SAYS HE TIPS" in text


def _play(name: str, keys: list[P.Pose], model: dict[str, str], readings: list[P.Telemetry], every_us: int) -> watch.Play:
    """A play as a mind before the PATH records recorded it: its keys, its MARKs of the model, its readings."""
    s, t0 = Tape(boot=99), 1_000_000
    s.log(t0, 1, f"trick {name}: playing (id 215, speed 64/64), from body tick 1000")
    for k, v in model.items():
        s.mark(t0, "model", {k: v})
    for k in keys:
        s.frame(t0 + 1000, "tx", k)
    for i, m in enumerate(readings):
        s.frame(t0 + i * every_us, "rx", m)
    end = t0 + len(readings) * every_us
    s.log(end, 1, f"trick {name}: DONE after {(end - t0) // 1000} ms (expected 150 ticks)")
    s.mark(end, "end", {"reason": "DONE", "why": ""})
    p, = watch.plays(s.stream())
    return p


def _key(tick: int, eased: bool, ang: list[int], nose_down: float, roll: float) -> P.Pose:
    return P.Pose(epoch=7, tick=tick, flags=0x4F if eased else 0x0F, head=[a * 16 for a in ang[:3]],
                  leg=[a * 16 for i in range(4) for a in (ang[3 + i], ang[7 + i])], pitch=round(nose_down * 16),
                  roll=round(roll * 16), support=0xF)


def _lie_down(knot: str) -> watch.Play:
    """Boot 23's lie-down, simplified: one eased move of 30 ticks, level until 5/6 of the way (the left front knee
    at the end of its travel), then over 7 degrees onto his right side; the mind's model marks, with or without
    the knot (`model knot=0:833:213:5`: frame 0, 0.833 of the way, pitch 21.3 nose down, roll 0.5)."""
    ang = [-30, -80, -45, 60, 60, -30, -30, -45, -45, -30, -30]
    frame = {"dur": 30, "hold": 5, "eased": 1, "pitch": 21.3, "roll": -7.0, "knot_u": 0.833, "knot_pitch": 21.3,
             "knot_roll": 0.5}
    tel = [P.Telemetry(tick=1000 + i, pitch=round(21.3 * 16), roll=round(roll * 16), mode=3)
           for i, (_, roll) in enumerate(expected([frame], range(40), -21.3, 0.5))]
    return _play("be_resting", [_key(1030, True, ang, 21.3, -7.0), _key(1035, False, ang, 21.3, -7.0)],
                 {"pitch": "213", "roll": "-70", "knot": knot}, tel, 20_000)


def test_the_watch_follows_the_models_bend():
    """Boot 23: every lie-down and stand-up 5 to 6 degrees of roll "off the model" for a moment,
    because the watch drew a straight line between the frame ends where the model's path bends (the left front
    knee reaching the end of its servo's travel). Through the knot the same readings are on the model."""
    bent = watch.judged(_lie_down("0:833:213:5"))
    straight = watch.judged(_lie_down(""))
    assert abs(straight["axes"]["roll"]["worst"]) > 4.0, straight["axes"]
    assert abs(bent["axes"]["roll"]["worst"]) < 1.0, bent["axes"]
    assert bent["axes"]["roll"]["rms"] < 0.3 < straight["axes"]["roll"]["rms"]


def _still(roll_of, path_roll=0.0) -> watch.Play:
    """A still stand, two keys of one move to `path_roll` over 0.5 s; the readings' roll roll_of(s), every 40 ms."""
    ang = [0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30]
    tel = [P.Telemetry(tick=1000 + 2 * i, pitch=round(2.3 * 16), roll=round(roll_of(i * 0.04) * 16), mode=3,
                       rate_roll=round((roll_of(i * 0.04) - roll_of(max(0, i - 1) * 0.04)) / 0.04 * 16)) for i in range(75)]
    return _play("still", [_key(1025, True, ang, 2.3, path_roll), _key(1150, False, ang, 2.3, path_roll)],
                 {"pitch": "23", "roll": str(round(path_roll * 10)), "knot": ""}, tel, 40_000)


def test_the_one_rule_stops_what_goes_past_the_room():
    """Standing (the model's room: 21.7 deg roll each way): leaning slowly to 12 deg is not stopped; going
    over at 60 deg/s is, as its roll carried on for 180 ms passes the room; behind the move (the model rolls
    him to 15, he stays level) is not."""
    assert not watch.judged(_still(lambda s: min(12.0, 4 * s)))["off_balance"]
    j = watch.judged(_still(lambda s: 0.0 if s < 1 else 60 * (s - 1)))
    o = j["onset"]
    assert j["off_balance"] and o["axis"] == "roll" and 1.1 < o["at_s"] < 1.3, o
    assert o["rule"] == "ROOM" and not o["board_takes_back"]  # past its reach: a stop's 180 ms are what counts
    assert abs(o["ahead"] - (o["error"] + o["rate"] * 0.18)) < 0.6 and o["ahead"] > o["room"]
    assert not watch.judged(_still(lambda s: 0.0, path_roll=15.0))["off_balance"]


def test_a_play_near_the_model_is_not_flagged(b21):
    # the same boot's sitting face wash (a front paw up beside the face): within a few degrees of the model
    p = [p for p in b21 if p.name == "alive_wash_face_sit"][-1]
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
        assert sim.roll.min() > -3 and sim.roll.max() < 10, (label, sim.roll.min(), sim.roll.max())


def test_the_pee_waits_for_the_foot_it_puts_down():
    """Boot 51: he fell over the right hind corner as the weight went back onto the foot he had just put down; the model has
    that foot off the floor still when the servos' lag is not waited for. When the weight goes back it carries its share."""
    from kilo.tricks import dynamics as D

    t, _ = engine.pee("stand", tempo=0.75)
    back = len(t.frames) - 1  # the way back to STAND
    at = D.starts(t)[back]
    for label, p in D.bands():
        sim = D.simulate(t, p, start=D.STAND, end=D.STAND)
        i = int(abs(sim.t - at).argmin())
        four = [sim.load[f"{leg}_foot"][i] for leg in D.LEGS]
        assert min(four) > 0.1 * sum(four), (label, four)


@pytest.mark.parametrize("name,base", [("sniff", "sit"), ("sniff", "stand"), ("check_around", "sit"),
                                       ("check_around", "stand")])
def test_the_random_modes_own_tricks_are_not_refused(name, base):
    """The random mode's sniff and check around (the original's, as the engine makes them from the posture he
    holds): neither tips him nor overloads a servo by the predictor."""
    _, p = engine.skill(name, at=base)
    assert not p["tips"] and p["over_s"] == 0 and p["load_kgcm"] < 0.9


def test_the_play_line_with_and_without_its_design():
    """The mind's play line carries the move's design number (spec [designs]) when it has one, else 1 (an older
    recording's play, read by kilo.logs.events)."""
    for text, name, mirrored, design, tick in [
        ("trick hi: playing (id 3, speed 64/64, design 1), from body tick 812", "hi", False, 1, 812),
        ("trick rear_up: playing (id 4, speed 64/64, mirrored, design 2), from body tick 9", "rear_up", True, 2, 9),
        ("trick be_standing: playing (id 215, speed 64/64), from body tick 7", "be_standing", False, 1, 7),
    ]:
        (p,) = events.plays(flight.of_log(f"1 I {text}\n"))
        assert (p.trick, p.mirror, p.design, p.base_tick) == (name, mirrored, design, tick)


def test_the_count_is_the_run_cards():
    """Boot 21: four rear-ups the watch stopped on Kilo; two pees nobody stopped, which the rule of today would. One count."""
    s = flight.load(str(B21))
    stops = watch.stopped(card.of_stream(s))
    rows = watch.judge_all(s)
    moves = {r["t_s"]: r for r in boot.trick_moves(s, [(p, watch.judged(p)) for p in watch.plays(s)], stops)}
    assert [r["trick"] for r in rows if r["off_balance"]] == ["rear_up"] * len(stops) and len(stops) == 4
    assert [r["trick"] for r in rows if r["would_stop"]] == ["rear_up"] + ["alive_pee_sit"] * 2
    assert all(moves[r["t_s"]]["off_balance"] == r["off_balance"] for r in rows)
    assert "4 OFF BALANCE" in watch.format_report(rows)
