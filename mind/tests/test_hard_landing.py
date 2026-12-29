"""That he came down hard (kernel/mind/cross/landing.h) over his recordings: one definition, read by the run card, by whose fall
a fall is and by the evidence of his limits."""

from pathlib import Path

import pytest

from built import Tape
from kilo.core import recording
from kilo.logs import card, flight, learn, limits
from kilo.protocol import kilo_protocol as P

DATA = Path(__file__).resolve().parents[2] / "data"
S = 1_000_000


@pytest.fixture(scope="module")
def b52():
    return flight.load_boot(DATA / "rec-card-b52.krec")


def test_the_three_falls_onto_his_face_are_told(b52):
    """Boot 52's rear-ups: the board said FELL of the first and the fourth, once he was over on his side; the first three came down
    on his face, two of them with no word of the board."""
    falls = recording.card(b52.rec)["falls"]
    assert [(f["move"], f["hard"], f["fells"] > 0) for f in falls] == [("rear_up", 1, True), ("rear_up", 1, False), ("rear_up", 1, False), ("rear_up", 1, True)]
    for f in falls[:3]:
        assert f["turn_nose_down"] > P.LOOP_LANDING_TURN_DPS and abs(f["turn_roll"]) < 60 and f["jolt_g"] > 2.5
    assert falls[3]["turn_roll"] < -P.LOOP_LANDING_TURN_DPS
    text = card.text(card.of_stream(b52))
    assert len(text.splitlines()) <= card.LINES


def test_a_play_that_ends_in_one_has_failed(b52):
    plays = [p for p in b52.rec.plays() if p["trick"] == "rear_up"]
    assert all(p["play_us"] < p["fell_us"] < p["play_us"] + 5 * S for p in plays) and len(plays) == 4
    assert [f.outcome for f in learn.plays_of(b52) if f.asked == "rear_up"] == ["fell"] * 4
    ev = limits.tally({52: limits.shows(b52)}, {52: b52.rec.says["body"]})
    row, = [r for r in ev.plays if r["move"] == "rear_up"]
    assert (row["held"], row["off"], row["fell"]) == (0, 0, 4)


def test_what_he_stands_through_is_none():
    """Boot 51: a rear-up to its end (2.2 g as his front feet came down), walks, two get-ups thrown onto his feet at 3 g; and
    the two times he went over."""
    c = recording.card(flight.load_boot(DATA / "rec-card-b51.krec").rec)
    assert c["lands"] and [(f["move"], f["hard"]) for f in c["falls"]] == [("alive_stand", 1), ("pee_sit", 1)]


def test_a_recording_that_cannot_tell_says_so():
    c = card.of_stream(flight.load_boot(DATA / "rec-card-b37.krec"))
    assert not c["lands"] and card.NO_JOLTS in card.text(c)


def test_his_own_record_is_the_one_read():
    """A recording of today's format has HARD_LANDING: nothing is worked out again."""
    t = Tape()
    t.typed(1 * S, P.WalkRecord.START, P.RecStart(walk_format=P.HOST_WALK_FORMAT))
    t.typed(9 * S, P.WalkRecord.HARD_LANDING, P.RecHardLanding(tick=450, rate_pitch=400, rate_roll=30, jolt=2900))
    c = recording.card(t.stream().rec)
    f, = c["falls"]
    assert c["lands"] and (f["hard"], f["fells"], f["mind"], f["turn_nose_down"], f["jolt_g"]) == (1, 0, 0, 400, 2.9)
