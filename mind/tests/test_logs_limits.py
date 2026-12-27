"""The evidence of what he has been shown to do (kilo.logs.limits): from recordings whose plays are known, and its text in
learned.toml."""

import pytest

from kilo import engine
from kilo.logs import limits
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

DATA = kilo_spec.DIR.parent / "data"
HIND = P.ServoGroup.HIND_SHOULDER
LEVELS = len(P.MODEL_SERVO_LOAD_LEVELS_KGCM)


def test_plays_whose_legs_gave_are_evidence_against():
    """Boot 20's rear-ups: in three he did not rise (the watch's NOT_UP). The hind shoulders are what gave, and no play
    of it is evidence that they hold."""
    ev = limits.evidence(sorted(DATA.glob("run-b20-*-trick-*.krec")), of=1)
    assert {(r.move, r.group) for r in ev.gave} == {("rear_up", HIND)}
    assert sum(len(r.boots) for r in ev.gave) == 3 and {b for r in ev.gave for b in r.boots} == {20}
    assert not any(r.move == "rear_up" for r in ev.held)
    for r in ev.gave + ev.held:
        assert len(r.past_s) == LEVELS and list(r.past_s) == sorted(r.past_s, reverse=True) and r.past_s[0] > 0


def test_a_play_stopped_on_the_way_up_says_nothing_of_the_servos():
    """Boot 21's rear-ups were stopped before the rise was over: no evidence of what the hind shoulders hold."""
    ev = limits.evidence(sorted(DATA.glob("run-b21-*-trick-*.krec")), of=1)
    assert not ev.gave and not any(r.move == "rear_up" for r in ev.held)


def test_a_play_that_ran_to_its_end_is_evidence_for():
    """Boot 34's rear-up ran to its end: his balance held, and his hind shoulders held what the predictor says of the
    keys that were played; the same asked again is held, and no more than that is claimed."""
    ev = limits.evidence([DATA / "rec-card-b34.krec"], of=1)
    assert not ev.gave
    b = ev.plays["rear_up", 1, P.MOVE_DESIGNS["rear_up"]]
    assert (b.held, b.off, b.fell, b.gave) == (1, 0, 0, 0) and b.boots == [34]
    row, = [r for r in ev.held if r.move == "rear_up" and r.group == HIND]
    rows = [(r.group, 0, len(r.boots), r.past_s) for r in ev.held]
    asks = [[0.0] * LEVELS for _ in P.ServoGroup]
    asks[HIND] = list(row.past_s)
    assert engine.limit(asks, rows)["says"] == P.LimitSays.HELD
    asks[HIND] = [x + 2 for x in row.past_s]
    assert engine.limit(asks, rows)["says"] == P.LimitSays.UNTRIED


def test_another_body_s_plays_are_history_and_no_credit():
    """Boot 34 is of the body before the new pack: its plays are counted under that body, and what its servos carried
    is no evidence for the one he has."""
    ev = limits.evidence([DATA / "rec-card-b34.krec"])
    assert P.BODY != 1 and not ev.held and not ev.gave
    assert {body for _, body, _ in ev.plays} == {1}
    ev = limits.evidence([DATA / "rec-card-b37.krec"])
    assert {body for _, body, _ in ev.plays} == {2} and any(r.move == "rear_up" for r in ev.held)


def test_a_fall_after_the_stop_is_the_play_s():
    """Boot 26's first "hi" was stopped and went over 1.6 s after it had ended, never upright between: it fell."""
    ev = limits.evidence([DATA / "rec-card-b26.krec"])
    assert sum(b.fell for (move, _, _), b in ev.plays.items() if move == "hi") == 2


def test_the_same_play_in_two_files_counts_once():
    one = limits.evidence([DATA / "rec-card-b34.krec"])
    assert limits.evidence([DATA / "rec-card-b34.krec", *sorted(DATA.glob("run-b34-*-trick-*.krec"))]) == one


def test_it_is_written_in_place():
    learned = kilo_spec.LEARNED.read_text()
    ev = limits.Evidence([limits.Load("hi", HIND, (1.0,) + (0.0,) * (LEVELS - 1), [3, 5])], [],
                         {("hi", 1, 1): limits.Plays(1, 0, 1, 0, [3, 5])})
    out = limits.with_evidence(learned, ev)
    spec = kilo_spec.load(out)
    assert spec["limits"]["load_held"] == [{"move": "hi", "group": "HIND_SHOULDER", "plays": 2, "first_boot": 3,
                                            "last_boot": 5, "past_s": [1.0] + [0.0] * (LEVELS - 1)}]
    assert spec["limits"]["load_gave"] == [] and spec["limits"]["body"] == P.BODY
    assert spec["limits"]["plays"] == [{"move": "hi", "body": 1, "design": 1, "held": 1, "off": 0, "fell": 1, "gave": 0,
                                        "first_boot": 3, "last_boot": 5}]
    assert limits.with_evidence(out, limits.Evidence()) == limits.with_evidence(learned, limits.Evidence())
    assert spec["battery"] == kilo_spec.load(learned)["battery"]
    with pytest.raises(ValueError):
        limits.with_evidence("[model]\n", ev)
