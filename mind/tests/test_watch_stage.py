"""The mind's watch (kernel/mind/watch/stages.h) run through the library over recorded plays (watchstage.py): it
stops the rear-ups that fell while a landing still saved him, leaves the ones that held alone, and never stops a
way down."""

from __future__ import annotations

from pathlib import Path

import pytest
import watchstage as S

from kilo.logs import flight
from kilo.logs import watch as W
from kilo.protocol import kilo_protocol as P

DATA = Path(__file__).resolve().parents[2] / "data"


@pytest.fixture(scope="module")
def b44():
    return S.rear_ups(DATA / "rec-card-b44.krec")


def stopped_at(p: W.Play) -> float:
    return (p.event.stop_us - p.t_us) / 1e6


def test_the_rear_up_that_fell_is_stopped_half_a_second_sooner(b44):
    held, fell = b44
    w = S.first_stop(S.run(fell))
    assert w is not None and w.rule == "LOSING"
    assert w.at_ms / 1000 < stopped_at(fell) - 0.4
    assert -10 < S.off(fell, w) < 0  # to his right (TELEMETRY's roll: right side up +), under 10 deg off
    assert S.first_stop(S.run(held)) is None


def test_the_falls_of_boot_28_are_stopped_no_later():
    plays = S.rear_ups(DATA / "rec-card-b28.krec")
    fell = [p for p in plays if p.reason in ("PREEMPTED", "FELL")]
    assert len(fell) == 2
    for p in fell:
        w = S.first_stop(S.run(p))
        assert w is not None and w.at_ms / 1000 < stopped_at(p)


def test_rear_ups_that_held_are_left_alone():
    n = 0
    for boot in (26, 27, 34, 35, 37):
        for p in S.rear_ups(DATA / f"rec-card-b{boot}.krec"):
            if p.reason == "DONE":
                assert S.first_stop(S.run(p)) is None, (boot, p.t_us)
                n += 1
    assert n >= 5


def test_a_way_down_is_compared_and_never_stopped(b44):
    _, fell = b44
    seen = S.run(fell, move=P.WatchMove.LANDING)
    assert not any(w.action == "STOP" for w in seen)
    assert any(w.rule != "NONE" for w in seen) and max(abs(S.off(fell, w)) for w in seen) > 20  # it saw it all the same


def test_a_late_fall_onto_the_lifted_foot_is_not_a_fall_off_it():
    """butt_up, boot 37: he stays level while the model leans him, then drops the 16 degrees at 140 deg/s and is
    caught where the model has him. The attitudes alone still say 110 deg/s when the gyro says 74 and he is slowing."""
    p, = [p for p in W.plays(flight.load(str(DATA / "rec-card-b37.krec"))) if p.name == "butt_up"]
    assert p.reason == "DONE" and S.first_stop(S.run(p)) is None


def test_a_move_of_more_frames_than_a_trick_holds():
    """come_here plays its loop five times: 107 frames, every reading compared to its end."""
    p, = [p for p in W.plays(flight.load(str(DATA / "rec-card-b27.krec"))) if p.name == "come_here"]
    seen = S.run(p)
    assert len(W._frames(p.keys)) > 100 and seen[-1].frame > 100 and S.first_stop(seen) is None
