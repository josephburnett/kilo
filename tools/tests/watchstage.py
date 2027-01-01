"""A recorded play run through the mind's own watch (kernel/mind/watch/stages.h, by the replay): its keys as
the frames they were, with what the predictor says of each now, and its readings (kilo.logs.watch Play.asked)."""

from __future__ import annotations

from kilo.logs import events, flight, stages
from kilo.logs import watch as W
from kilo.protocol import kilo_protocol as P


def run(p: W.Play, move: P.WatchMove = P.WatchMove.PLAY) -> list[events.WatchSample]:
    a = p.asked()
    if move == P.WatchMove.PLAY:
        return a.run()

    def moved(kind, t, data):  # the same inputs, said to be that move's
        if kind not in (P.WalkRecord.PATH, P.WalkRecord.EXPECTED):
            return kind, t, data
        r = P.RECORDS[kind][0].unpack(data)
        r.move = int(move)
        return kind, t, r.pack()

    return events.watched_again(stages.watched(moved(*r) for r in a.records))


def turned(p: W.Play, roll_deg: float) -> list[events.WatchSample]:
    """Its watch, on readings with the roll turned by so much."""
    def by(kind, t, data):
        if kind != P.WalkRecord.RX:
            return kind, t, data
        head, m = data[:2], P.Telemetry.unpack(data[2:])
        a = m.roll + round(roll_deg * 16)
        m.roll = (a + 2880) % 5760 - 2880
        return kind, t, head + m.pack()

    return events.watched_again(stages.watched(by(*r) for r in p.asked().records))


def first_stop(seen: list[events.WatchSample]) -> events.WatchSample | None:
    return next((w for w in seen if w.action == "STOP"), None)


def rear_ups(path) -> list[W.Play]:
    return [p for p in W.plays(flight.load(str(path))) if p.name == "rear_up" and p.keys]
