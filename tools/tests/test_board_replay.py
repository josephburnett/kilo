"""A recording through the board's own code (body/test/board_replay.h, kilo.logs.board replayed): what the same code
reported comes out of it again to the last bit, and what is not its own is found, with its time."""

from __future__ import annotations

import pytest

from built import OnTape, standing_nose_up
from kilo.logs import board
from kilo.protocol import kilo_protocol as P
from kilo.vbody.core import CoreBody

S = 1_000_000


def _apart(t: OnTape) -> dict:
    return board.against_itself(board.replayed(t.stream().rec))


def _keys(t: OnTape, frames: list[tuple[int, int, int]]) -> None:
    """A move of joint keys: (ticks from now, the shoulders' turn off STAND, the pitch predicted there), deg."""
    now = t.core.state()["tick"]
    for at, turn, pitch in frames:
        leg = [a * 16 for k in range(4) for a in (P.POSTURE_ANGLES["stand"][3 + k] + turn, P.POSTURE_ANGLES["stand"][7 + k])]
        t.send(P.Pose(epoch=t.core.state()["epoch"], tick=(now + at) & 0xFFFF, flags=0x0F, leg=leg, head=[0, 0, 0], pitch=pitch * 16,
                      roll=0, support=0xF))


def _moves() -> OnTape:
    """Limp, up, a move of three keys on a floor that tips him, a fall, laid down."""
    t = OnTape(CoreBody(), boot=99)
    t.send(P.SetStream(telem_div=1, joints_div=10, imu_raw_div=0))
    t.send(P.SetBalance(enable=1, **P.BALANCE_DEFAULTS))
    t.step(20)
    t.send(P.SetPosture(epoch=0, posture=P.Posture.STAND, transition_ticks=20, flags=0))
    for i in range(300):
        if i % 10 == 0:
            t.send(P.Heartbeat())
        if i == 60:
            _keys(t, [(20, 10, 0), (50, -10, 5), (80, 0, 0)])
        if 60 <= i < 200:
            t.core.set_attitude(6 * ((i // 7) % 3 - 1), 4 * ((i // 11) % 3 - 1), 40 * ((i // 5) % 2), -30)
        if i == 200:
            t.core.set_attitude(0, 100)
        t.step()
    return t


def test_the_boards_code_gives_its_reports_back():
    r = _apart(_moves())
    assert r["counts"]["lost"] == 0 and r["counts"]["begun"] == 1 and r["counts"]["held"] == r["counts"]["readings"] - 1 > 300
    assert not r["apart"] and not [n for n, v in r["values"].items() if v["unlike"]]
    assert {"corr_pitch", "corr_roll", "ref_pitch", "limited", "support", "joint LF knee"} <= set(r["values"])
    assert r["events"]["both"] >= 3 and not r["events"]["alone"]  # the underrun, the stream's end, the fall ...


def test_a_report_that_is_not_its_codes_is_found_where_it_is():
    t = _moves()
    rx = [k for k, (_, kind, p) in enumerate(t.tape.records) if kind == P.WalkRecord.RX and p[0] == P.Telemetry.ID]
    for k in rx[120:125]:
        at, kind, p = t.tape.records[k]
        m = P.Telemetry.unpack(p[2:])
        m.corr_roll += 32
        m.limited ^= 1
        t.tape.records[k] = (at, kind, p[:2] + m.pack())
    r = _apart(t)
    assert {(x["what"], x["readings"]) for x in r["apart"]} == {("corr_roll", 5), ("limited", 5)}
    assert all(x["t_s"] == pytest.approx(t.tape.records[rx[120]][0] / S, abs=0.01) for x in r["apart"])
    assert r["values"]["corr_roll"]["worst"] == 2.0


def test_the_correction_of_a_tilt_held():
    r = _apart(standing_nose_up(0))
    assert not r["apart"] and r["values"]["corr_pitch"]["n"] > 100
