"""The mind's watch (kernel/mind/watch/stages.h) run through the library over recorded plays (watchstage.py): it
stops the rear-ups that fell while a landing still saved him, leaves the ones that held alone, and never stops a
way down."""

from __future__ import annotations

from pathlib import Path

import pytest
import watchstage as S

from kilo.logs import watch as W
from kilo.protocol import kilo_protocol as P

DATA = Path(__file__).resolve().parents[2] / "data"
LOSING, STOP = int(P.WatchRule.LOSING), int(P.WatchAction.STOP)


@pytest.fixture(scope="module")
def b44():
    return S.rear_ups(DATA / "rec-card-b44.krec")


def stopped_at(p: W.Play) -> float:
    return (p.event.stop_us - p.t_us) / 1e6


def test_the_rear_up_that_fell_is_stopped_half_a_second_sooner(b44):
    held, fell = b44
    w = S.first_stop(S.run(fell))
    assert w is not None and w.rule == LOSING
    assert w.at_ms / 1000 < stopped_at(fell) - 0.4
    assert w.off[0] < 0 and abs(w.off[0]) < 10  # to his right (TELEMETRY's roll: right side up +), under 10 deg off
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
    seen = S.run(fell, move=int(P.WatchMove.LANDING))
    assert not any(w.action == STOP for w in seen)
    assert any(w.rule for w in seen) and max(abs(w.off[0]) for w in seen) > 20  # it saw it all the same
