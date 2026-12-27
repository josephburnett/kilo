"""A recorded play run through the mind's own watch (kernel/mind/watch/stages.h, by kilo.logs.watch): its keys as
the frames they were, with what the predictor says of each now, and its readings."""

from __future__ import annotations

from kilo.logs import events, flight
from kilo.logs import watch as W
from kilo.protocol import kilo_protocol as P


def run(p: W.Play, move: P.WatchMove = P.WatchMove.PLAY) -> list[events.WatchSample]:
    first = p.telemetry[0][1]
    pred, _ = W.predict_keys(p, p.start or W.start_posture(-first.pitch / 16, first.roll / 16))
    end = p.end_us if p.end_us is not None else 1 << 62
    return W.asked_again(p, pred, [(t, m) for t, m in p.telemetry if p.t_us <= t <= end], move)


def off(p: W.Play, w: events.WatchSample) -> float:
    """The roll's difference from the model there, deg."""
    return next(m.roll for _, m in p.telemetry if m.tick == w.tick) / 16 - w.expected[0]


def first_stop(seen: list[events.WatchSample]) -> events.WatchSample | None:
    return next((w for w in seen if w.action == "STOP"), None)


def rear_ups(path) -> list[W.Play]:
    return [p for p in W.plays(flight.load(str(path))) if p.name == "rear_up" and p.keys]
