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
    """(boot, play, when he fell in it (kernel/host/core/falls.h), the watch's first stop) of every play, us on the clock."""
    out = []
    for boot, s, ps in boots():
        for p in ps:
            out.append((boot, p, p.event.fell_us, S.first_stop(p.asked().run())))
    return out


# Falls the watch stops only after the board has said FELL (worklist 673).
AFTER_THE_FALL = {("60", "play_dead"), ("61", "angry")}


def test_every_fall_is_stopped_no_later_than_it_was(replayed):
    """Where he fell, the watch stops him no later than Kilo's own did in the recording, and than the fall."""
    fell = [(boot, p, t, w) for boot, p, t, w in replayed if t is not None]
    assert {("26", "hi"), ("28", "rear_up"), ("44", "rear_up")} <= {(boot, p.name) for boot, p, _, _ in fell}
    assert len(fell) >= 5
    was = [p.event.watch_stop_us or p.event.stop_us for _, p, _, _ in fell]
    assert all(was)
    late = {(boot, p.name): (p.t_us, w and w.t_us, t, stop) for (boot, p, t, w), stop in zip(fell, was)
            if w is None or w.t_us > min(t, stop)}
    assert late.keys() == AFTER_THE_FALL, late
    assert all(at is not None and at <= stop for _, at, _, stop in late.values())  # (no later than his own watch was)


def test_plays_that_held_are_left_alone(replayed):
    done = [(boot, p.name) for boot, p, _, w in replayed if p.reason == "DONE"]
    assert len(done) >= 190
    stopped = Counter((boot, p.name) for boot, p, _, w in replayed if p.reason == "DONE" and w is not None)
    assert stopped == TIPPED


def test_a_rise_that_did_not_come_is_stopped(replayed):
    """Boot 20's rear-ups stayed at 12 deg where the model has 26 and its front feet up: each is stopped a second before
    the guard of its own mind did it, and no other recorded play is by this rule."""
    short = [(boot, p, w) for boot, p, _, w in replayed if w is not None and w.rule == "NOT_UP"]
    assert [(boot, p.name) for boot, p, _ in short] == [("20", "rear_up")] * 3
    assert all(w.t_us < p.event.watch_stop_us - 1_000_000 for _, p, w in short)


def raised(s: flight.Stream, p: W.Play) -> bool:
    """He was up after it: a reading's roll within 20 deg of level in 1.5 to 5 s of its end."""
    return any(abs(m.roll) < 20 * 16 for t, m in s.telemetry() if p.end_us + 1_500_000 <= t <= p.end_us + 5_000_000)


@pytest.fixture(scope="module")
def get_ups():
    """(boot, play, whether he was up after it, the watch's samples: none where the recording does not say what the
    get-up expected of itself) of every recorded get-up."""
    out = []
    for f in sorted(DATA.glob("rec-card-b*.krec")):
        s = flight.load(str(f))
        for p in W.plays(s):
            if p.get_up:
                out.append((f.stem.removeprefix("rec-card-b"), p, raised(s, p), p.asked().run()))
    return out


def test_get_ups_that_worked_are_left_alone(get_ups):
    """Every recorded get-up with its own path in the recording got him up, and is not stopped by the band as it is now;
    they came within half of it. The band has never stopped one on Kilo: what it catches is below."""
    judged = [(boot, p, up, seen) for boot, p, up, seen in get_ups if seen]
    assert len(judged) >= 5 and all(up for _, _, up, _ in judged)
    for boot, p, _, seen in judged:
        looked = [w for w in seen if w.watched]
        assert len(looked) >= P.LOOP_WATCH_GET_UP_OVER_READINGS and S.first_stop(seen) is None, (boot, p.t_us)
        assert max(max(map(abs, w.off)) for w in looked) < looked[0].room[0] / 2
    assert all(p.event.watch_stop_us is None for _, p, _, _ in get_ups)
    # without one: the design before this one, and boot 20's
    assert {(boot, p.name) for boot, p, _, seen in get_ups if not seen} == {("19", "intent_righting_back"), ("20", "pop")}


def test_a_get_up_that_lies_elsewhere_is_stopped(get_ups):
    """The same get-ups' readings, turned from where they lay: within the band they play on, past it they are stopped
    before the throw, on the third reading."""
    for boot, p, _, seen in (g for g in get_ups if g[3]):
        off = [w.off[0] for w in seen if w.watched]
        band = next(w.room[0] for w in seen if w.watched)
        inside, past = band - 1 - max(off), band + 1 - min(off)
        assert S.first_stop(S.turned(p, inside)) is None, boot
        w = S.first_stop(S.turned(p, past))
        first = next(w for w in seen if w.watched)
        assert w is not None and w.rule == "GET_UP_BAND" and w.frame == 1, boot
        assert w.tick - first.tick <= 2 * (P.LOOP_WATCH_GET_UP_OVER_READINGS - 1)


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
