"""What was asked of the board against what it answered (kilo.logs.board), and what the mind did of itself
(kilo.logs.boot account), on recordings built record by record: numbers and names, not words."""

from __future__ import annotations

from built import Tape, frame
from kilo.logs import board, boot
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import BOARD_STAGES

MS = 1000


def _t() -> Tape:
    return Tape(boot=9)


def _put(t: Tape, ms: float, direction: str, msg: object, seq: int = 0) -> None:
    kind = P.WalkRecord.RX if direction == "rx" else P.WalkRecord.TX
    t.records.append(frame(kind, round(ms * MS), msg, seq))


def test_each_request_against_its_answer():
    t = _t()
    _put(t, 0, "tx", P.HelloReq(), 1)
    _put(t, 50, "tx", P.HelloReq(), 2)           # again: no answer yet
    _put(t, 70, "rx", P.Hello())
    _put(t, 100, "tx", P.SetStream(telem_div=2), 3)
    _put(t, 104, "rx", P.Ack(seq=3, type=P.MsgId.SET_STREAM, status=int(P.AckStatus.BAD_ARG)))
    _put(t, 200, "tx", P.StatsReq(), 4)          # never answered: the next request follows
    _put(t, 1200, "tx", P.StatsReq(), 5)
    _put(t, 1210, "rx", P.Ack(seq=5, type=P.MsgId.STATS_REQ))  # a query's OK is not its answer
    _put(t, 1212, "rx", P.Stats())
    _put(t, 1300, "tx", P.CalGet(), 6)
    a = board.of_stream(t.stream())["asked"]
    assert a["HELLO_REQ"] == {"sent": 2, "again": 1, "refused": 0, "unanswered": 0, "answer_ms": {"n": 1, "median": 70, "max": 70}}
    assert (a["SET_STREAM"]["refused"], a["SET_STREAM"]["answer_ms"]["max"]) == (1, 4)
    assert (a["STATS_REQ"]["sent"], a["STATS_REQ"]["answer_ms"]["n"]) == (2, 1)
    assert a["CAL_GET"]["unanswered"] == 1 and a["CAL_GET"]["answer_ms"] is None


def test_the_link_the_owners_and_the_eyes():
    t = _t()
    green, dark = P.SetEyes(led_mask=0x3F, g=40), P.SetEyes(led_mask=0x3F)
    for ms, look in ((0, dark), (100, green), (300, green), (1100, dark)):
        _put(t, ms, "tx", look, ms // 100)
    for i in range(30):  # a reading each 40 ms: the board's newest frame, and a reflex holding the legs for a while
        newest = max(x for x in (0, 1, 3, 11) if x * 100 <= i * 40)
        _put(t, i * 40 + 12, "rx", P.Telemetry(tick=2 * i, last_rx_seq=newest, owners=int(P.Owner.REFLEX) if 10 <= i < 20 else 0))
    b = board.of_stream(t.stream())
    assert b["link_ms"] == {"n": 4, "median": 32, "max": 32} or b["link_ms"]["n"] == 4 and b["link_ms"]["max"] <= 52
    assert b["owners"] == {"legs": {"REFLEX": 0.4}}
    assert [(e["rgb"], e["times"], e["for_s"]) for e in b["eyes"]][0] == ([0, 40, 0], 1, 1.0)
    assert board.lines(b)


def test_the_boards_tick_and_what_its_mode_does_not_say():
    F, t = P.TelemetryFlags, _t()
    _put(t, 0, "rx", P.Hello(proto_major=3, proto_minor=8))
    limits = P.BoardStage.BOARD_LIMITS
    budget = BOARD_STAGES[limits].budget_us
    for k, (longest, total) in enumerate(((900, 40000), (budget + 100, 50000))):
        _put(t, 1000 * k + 500, "rx", P.BoardTimes(stage=int(limits), runs=50, max_us=longest, sum_us=total))
    for i in range(100):
        flags = (F.SETTLING if i < 20 else 0) | (F.DOWN if 50 <= i < 80 else 0)
        mode = P.Mode.LOW_BATT if 60 <= i < 80 else P.Mode.CALIB if i >= 90 else P.Mode.IDLE
        _put(t, 40 * i, "rx", P.Telemetry(tick=2 * i, flags=int(flags), mode=int(mode)))
    for code in (P.EventCode.POSE_REACHED, P.EventCode.POSE_REACHED, P.EventCode.POSE_UNDERRUN):
        _put(t, 4100, "rx", P.Event(code=int(code)))
    b = board.of_stream(t.stream())
    x = b["tick"]["board_limits"]
    assert (x["runs"], x["mean_us"], x["max_us"], x["budget_us"], x["over"]) == (100, 900.0, budget + 100, budget, 1)
    told = b["told"]
    assert told["settling"] == [{"t_s": 0.0, "s": 0.8}] and told["down_unsaid"] == [{"t_s": 2.4, "s": 0.8}]
    assert [x["t_s"] for x in told["calib"]] == [3.6] and (told["reached"], told["underruns"]) == (2, 1)
    assert board.lines(b)
    old = _t()
    _put(old, 0, "rx", P.Hello(proto_major=3, proto_minor=7))
    _put(old, 40, "rx", P.Telemetry(tick=2))
    assert board.of_stream(old.stream())["told"] is None  # (it never said)


def test_what_he_perceived_and_what_was_set_aside_is_data():
    t = _t()
    t.typed(1_000_000, P.WalkRecord.PERCEPT, P.RecPercept(percept=int(P.Percept.TILTED), direction=int(P.TiltDirection.NOSE_DOWN)))
    t.typed(2_000_000, P.WalkRecord.OWN_MOVE, P.RecOwnMove(for_ms=500))
    t.typed(3_000_000, P.WalkRecord.WAY_TIPS, P.RecWayTips(state=int(P.EstimateState.RESTING), to=int(P.EstimateState.STANDING), tried=1,
                                                           none=1, shift=int(P.ComShift.FORWARD), off=90, frame=1), {"point": "nose_l"})
    t.typed(4_000_000, P.WalkRecord.TOO_FAST, P.RecTooFast(run=1, frame=3, rate=-140, follows=100), {"trick": "kick"})
    a = boot.account(t.stream())
    (p,), (m,), (w,), (f,) = a["PERCEPT"], a["OWN_MOVE"], a["WAY_TIPS"], a["TOO_FAST"]
    assert (p["percept"], p["direction"], p["t_s"]) == ("TILTED", "NOSE_DOWN", 1.0) and m["for_ms"] == 500
    assert (w["state"], w["to"], w["shift"], w["off"], w["point"], w["none"]) == ("RESTING", "STANDING", "FORWARD", 9.0, "nose_l", 1)
    assert (f["trick"], f["frame"], f["rate"], f["follows"]) == ("kick", 3, -140, 100)
    assert set(a) == {"PERCEPT", "OWN_MOVE", "WAY_TIPS", "TOO_FAST"} and len(boot.account_lines(a)) >= 4
