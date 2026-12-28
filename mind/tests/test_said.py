"""One record in words (kilo.logs.said): the rows `kilo log --host` and the reports go by, and that nothing shown live is left
without words, whatever its codes are."""

from __future__ import annotations

import dataclasses
from typing import Any

from built import Tape
from kilo.logs import flight, said
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STREAMS

START = P.RecStart(walk_format=P.HOST_WALK_FORMAT)
# What a person at the laptop must see as it happens: keys and what became of them, the guard, the postures he is asked into, the
# get-ups, what is refused, a fall, a stop, what he perceives, whether his attitude is to be believed.
MUST = {"KEY", "GUARD", "INTENT", "INTENT_STEP", "GET_UP", "REQUEST", "PACK_REFUSAL", "PLAY_STOP", "PERCEPT", "SETTLED", "SIGNAL", "SILENCE"}


def every(kind: str) -> list[Any]:
    """A record of the kind for each value of each of its enums."""
    cls, _ = P.RECORDS[P.WalkRecord[kind]]
    first = {k: int(next(iter(e))) for k, e in P.RECORD_ENUMS.get(kind, {}).items()}
    return [cls(**first)] + [cls(**{**first, k: int(v)}) for k, e in P.RECORD_ENUMS.get(kind, {}).items() for v in e]


def test_every_record_shown_live_has_words():
    live = {s.record for s in STREAMS.values() if s.live and not s.msg}
    assert MUST <= live and live | {"EVENT"} == set(said.WORDS)
    assert STREAMS["BOARD_EVENT"].live and not STREAMS["KEY_PRESS"].live  # (each is a KEY of the mind's)
    t, n = Tape(), 0
    t.typed(0, P.WalkRecord.START, START)
    for kind in sorted(live - {"START"}):
        for r in every(kind):
            n += 1
            t.typed(n * 1000, P.WalkRecord[kind], r, {x: x for x in P.RECORDS[P.WalkRecord[kind]][1]})
    for code in P.EventCode:
        n += 1
        t.frame(n * 1000, "rx", P.Event(code=int(code), arg=1))
    rows = said.rows(t.stream())
    assert len(rows) == n  # (START for the IR_KEY that is left out)
    for _, kind, row in rows:
        words = said.line(kind, row)
        assert words is None or (words and "\n" not in words), (kind, row)
    assert [said.line("REQUEST", r) for _, k, r in rows if k == "REQUEST" and r["reason"] == "NO_SENSOR"] != [None]
    faults = [said.line(k, r) for _, k, r in rows if r.get("how") == "FAULT" or r.get("code") in ("IMU_FAULT", "FELL")]
    assert len(faults) == 3 and all(faults)


def test_what_he_is_is_said_once():
    S = P.EstimateState
    teller = said.Teller()
    rows = [said.named("POSTURE", dataclasses.asdict(P.NowPosture(state=int(x)))) for x in (S.MOVING, S.STANDING, S.STANDING, S.MOVING)]
    assert [teller.line("POSTURE", r) is None for r in rows] == [False, False, True, False]


def test_a_record_shown_live_is_the_recordings_own():
    """LOG_RECORD: the START, then each record by itself, read by the one reader: the same rows as of the whole recording."""
    t = Tape()
    at = 5_000_000_000  # (past 32 bits of microseconds)
    t.typed(at, P.WalkRecord.START, dataclasses.replace(START, clock_lo=at & 0xFFFFFFFF, clock_hi=at >> 32))
    t.typed(at + 1000, P.WalkRecord.KEY, P.RecKey(arg=0x68, outcome=int(P.KeyOutcome.REFUSED), reason=int(P.KeyReason.DISTANCE_GUARD)),
            {"grid": "A4", "label": "trot", "detail": "holding: red, 80 mm ahead"})
    t.typed(at + 2000, P.WalkRecord.SETTLED, P.RecSettled(how=int(P.SettledHow.TAKEN), waited_ms=10_000, compared=250, failed=240, off_roll=-7 * 256))
    t.frame(at + 3000, "rx", P.Event(code=int(P.EventCode.FELL), arg=-1))
    whole = said.rows(t.stream())
    start = START.pack()
    alone = [r for t_us, kind, data in sorted(t.records) for r in said.rows(flight.live(start, t_us, kind, data))
             if r[1] != "START"]
    assert [(a, k) for a, k, _ in whole] == [(at, "START"), (at + 1000, "KEY"), (at + 2000, "SETTLED"), (at + 3000, "EVENT")]
    assert alone == whole[1:]
    key = whole[1][2]
    assert (key["grid"], key["outcome"], key["reason"], key["detail"]) == ("A4", "REFUSED", "DISTANCE_GUARD", "holding: red, 80 mm ahead")
    words = said.line("KEY", key)
    assert words is not None and all(x in words for x in ("A4", "refused", "distance guard", "80 mm"))
