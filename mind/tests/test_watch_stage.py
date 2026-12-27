"""The mind's watch (kernel/mind/watch/stages.h) run through the library over recorded plays (watchstage.py): it
stops every fall no later than the watch that recorded it, leaves the plays that held alone, and never stops a way
down."""

from __future__ import annotations

from collections import Counter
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
    assert -10 < w.off[0] < 0  # to his right (TELEMETRY's roll: right side up +), under 10 deg off
    assert S.first_stop(S.run(held)) is None


# Plays that ended DONE and are stopped all the same, because he was going over: the three pees leaned 16 to 19 deg
# past the model at once; the "hi" crept 17 deg toward the lifted paw and came to rest there. Up to where it is stopped
# (11 deg off, 12 deg/s) it is the same as the "hi" of boot 26 that fell.
TIPPED = {("20", "alive_pee_sit"): 1, ("21", "alive_pee_sit"): 2, ("32", "hi"): 1}


def boots():
    """Every recording from the card, once each: its boot's number and its watched plays (POSE keys, not a get-up)."""
    for f in sorted(DATA.glob("rec-card-b*.krec")):
        s = flight.load(str(f))
        ps = [p for p in W.plays(s) if p.keys and not p.get_up and p.telemetry]
        if ps:
            yield f.stem.removeprefix("rec-card-b"), s, ps


@pytest.fixture(scope="module")
def replayed():
    """(boot, play, when he fell in it or in the 2 s after, the watch's first stop) of every play, us on the clock."""
    out = []
    for boot, s, ps in boots():
        falls = [f.t_us for f in s.frames
                 if f.direction == "rx" and isinstance(f.msg, P.Event) and f.msg.code == P.EventCode.FELL]
        for p in ps:
            fell = next((t for t in falls if p.t_us < t < (p.end_us or p.t_us) + 2_000_000), None)
            out.append((boot, p, fell, S.first_stop(p.asked().run())))
    return out


def test_every_fall_is_stopped_no_later_than_it_was(replayed):
    """Where he fell, the watch stops him no later than Kilo's own did in the recording, or than the fall."""
    fell = [(boot, p, t, w) for boot, p, t, w in replayed if t is not None]
    assert {("26", "hi"), ("28", "rear_up"), ("44", "rear_up")} <= {(boot, p.name) for boot, p, _, _ in fell}
    assert len(fell) >= 5
    was = [p.event.watch_stop_us or p.event.stop_us for _, p, _, _ in fell]
    assert all(was)
    late = [(boot, p.name, p.t_us, w and w.t_us, stop) for (boot, p, t, w), stop in zip(fell, was)
            if w is None or w.t_us > min(t, stop)]
    assert not late


def test_plays_that_held_are_left_alone(replayed):
    done = [(boot, p.name) for boot, p, _, w in replayed if p.reason == "DONE"]
    assert len(done) >= 190
    stopped = Counter((boot, p.name) for boot, p, _, w in replayed if p.reason == "DONE" and w is not None)
    assert stopped == TIPPED


def test_a_way_down_is_compared_and_never_stopped(b44):
    _, fell = b44
    seen = S.run(fell, move=P.WatchMove.LANDING)
    assert not any(w.action == "STOP" for w in seen)
    assert any(w.rule != "NONE" for w in seen) and max(abs(w.off[0]) for w in seen) > 20  # it saw it all the same


def test_a_move_of_more_frames_than_a_trick_holds():
    """come_here plays its loop five times: 107 frames, every reading compared to its end."""
    p, = [p for p in W.plays(flight.load(str(DATA / "rec-card-b27.krec"))) if p.name == "come_here"]
    seen = S.run(p)
    assert len(p.asked().frames) > 100 and seen[-1].frame > 100 and S.first_stop(seen) is None
