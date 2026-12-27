"""python -m kilo.logs boot: a whole boot's check in one table (kilo.logs.boot), on a small made-up recording:
two plays of a move (one stopped by a key, its correction and a servo-travel cut reported), the keys (an
ignored press marked, a repeat counted), and a run file's own run picked by `run` (boot 22's walk files began
with the previous trick's end)."""

from __future__ import annotations

import math

from kilo.logs import boot, flight, walkrec, watch
from kilo.logs import __main__ as logs_main
from kilo.protocol import kilo_protocol as P
from built import Tape

S = 1_000_000


def _tel(tick: int, nose_up: float, roll: float = 0.0, corr: float = 0.0, limited: int = 0) -> P.Telemetry:
    return P.Telemetry(tick=tick, pitch=round(-nose_up * 16), roll=round(roll * 16), rate_pitch=0, rate_roll=0,
                       rate_yaw=0, dist_mm=500, batt_mv=7600, mode=3, owners=0, flags=0, last_rx_seq=0,
                       limited=limited, ref_pitch=0, ref_roll=0, corr_pitch=round(corr * 16), corr_roll=0,
                       pose_queued=1, support=0, tick_load=0, rx_err=0, epoch=7)


def _play(s: Tape, t0: int, tick0: int, end: str, end_after_ticks: int, nose_off: float) -> None:
    """A sit-to-stand move: one key 30 ticks on (model nose up 26 -> -2), readings nose_off from the model."""
    s.log(t0, 1, f"trick be_standing: playing (id 215, speed 64/64), from body tick {tick0}")
    s.mark(t0, "model", {"pitch": "23"})
    s.mark(t0, "model", {"roll": "0"})
    s.mark(t0, "model", {"knot": ""})  # a straight move: no knot (engine/predict.h)
    s.frame(t0 + 1000, "tx", P.Pose(epoch=7, tick=tick0 + 30, flags=0x1F, leg=[0] * 8, head=[0, 0, 0],
                                    pitch=round(2 * 16), roll=1, support=0))
    # the body's answer to the model's path (26 -> -2 nose up over 30 ticks), as the watch has it: the servos'
    # dead time, then their first-order lag
    model, x_prev = 26.0, -watch.DEAD_TICKS
    for i in range(0, end_after_ticks + 1, 2):
        while x_prev < i - watch.DEAD_TICKS:
            dt = min(0.05, i - watch.DEAD_TICKS - x_prev)
            x_prev += dt
            path = 26.0 + (-2.0 - 26.0) * min(1.0, max(0.0, x_prev / 30))
            model += (path - model) * (1 - math.exp(-dt * P.TICK_MS / P.MODEL_SERVO_TAU_MS))
        off = nose_off if i else 0.0  # the first reading is where he starts: the watch starts the model there
        s.frame(t0 + i * 20_000, "rx", _tel(tick0 + i, model + off, corr=12.0 if i < 20 else 0))
    t_end = t0 + end_after_ticks * 20_000
    if end == "STOPPED":
        s.frame(t_end - 30_000, "rx", P.Event(code=int(P.EventCode.IR_KEY), arg=0x0002, tick=tick0, epoch=7))
        s.frame(t_end - 25_000, "rx", P.Event(code=int(P.EventCode.JOINT_TRAVEL),
                                              arg=((12 << 12) | (0x1000 - 11)) - 0x10000, tick=tick0, epoch=7))
    s.log(t_end, 1, f"trick be_standing: {end} after {end_after_ticks * 20} ms "
          f"(expected 30 ticks, 2 keys); off the model at most 1.0 deg")
    s.mark(t_end, "end", {"reason": end, "why": ""})


def _stream() -> Tape:
    s = Tape(boot=99)
    s.log(1 * S, 1, "remote B6 (0x02, stand): posture stand")
    s.log(1 * S + 100_000, 0, "remote B6 (0x02, stand) repeat: ignored")
    s.log(2 * S, 1, "remote C6 (0xC2, turn right): ignored (behaviour runner active)")
    s.log(3 * S, 1, "remote A5 (0xE0, behaviour): random mode: dig now")
    # a label with parentheses (boot 24: the three A3 presses were missing)
    s.log(4 * S, 1, "remote A3 (0x30, hi (wave)): hi refused: battery 6700 mV at rest "
          "(needs 7400: no play on this pack)")
    _play(s, 10 * S, 500, "DONE", 36, nose_off=-2.0)
    _play(s, 20 * S, 1000, "STOPPED", 12, nose_off=-6.0)
    return s


def test_every_move_and_key_in_one_table():
    c = boot.check(_stream().stream())
    rows = [r for r in c["moves"] if r["move"] == "be_standing"]
    assert len(rows) == 2
    assert rows[0]["ended"] == "DONE" and rows[1]["ended"] == "STOPPED"
    assert rows[1]["why"].startswith("a key (0x02)")
    # measured - model, per axis: the nose 2 and 6 degrees low, the roll on the model
    assert abs(rows[0]["nose_up"]["worst"] + 2.0) < 0.3 and abs(rows[1]["nose_up"]["worst"] + 6.0) < 0.3
    assert abs(rows[0]["roll"]["worst"]) < 0.3
    assert rows[1]["travel_worst"] == {12: -2.75} and rows[0]["corr_max_deg"] == 12.0
    (t,) = [x for x in c["table"] if x["move"] == "be_standing"]
    assert t["plays"] == 2 and t["worst_nose_up"] == 6.0
    assert t["verdict"] == "off but inside band"  # more than MATCH_DEG, never OFF BALANCE
    assert "1 DONE, 1 STOPPED" in t["ended"]
    assert "j12 -2.8" in t["note"] and "balance correction up to 12.0" in t["note"]
    k = c["keys"]
    assert [p["key"] for p in k["presses"]] == ["B6", "C6", "A5", "A3"] and k["repeats"] == {"B6": 1}
    assert k["presses"][1]["flag"] == "IGNORED"
    assert k["presses"][3]["what"] == "hi (wave)" and k["presses"][3]["flag"] == "REFUSED"
    text = boot.format_check(c, "b99")
    assert "| be_standing | 2 | 6.0 / 0.1 | off but inside band |" in text
    assert "<-- IGNORED" in text


def test_a_run_file_is_read_for_its_own_run():
    t = Tape(run=11)
    t.run(1, 9, P.RunKind.TRICK, P.RunEvent.END)
    t.run(2, 10, P.RunKind.TRICK, P.RunEvent.BEGIN)
    t.run(3, 11, P.RunKind.WALK, P.RunEvent.BEGIN)
    s = t.stream()
    assert logs_main._default_run(s, s.runs).id == 11
    s.meta = {}
    assert logs_main._default_run(s, s.runs).id == 10  # the first that begins in the file, not run 9's end


def test_a_walks_turn_less_the_gyro_offset():
    """Boot 25's walk: the raw gyro summed to -3 deg, the mind (its resting offset -0.24 deg/s taken off) +5.7:
    the turn is the gyro less the offset the walk's heading mark carries."""
    s = Tape(boot=99)
    for i in range(0, 501):  # 10 s at 50 Hz, the gyro reading -0.25 deg/s (-4 a16) while he turns 0
        m = _tel(100 + i, 0.0)
        m.rate_yaw = -4
        s.frame(i * 20_000, "rx", m)
    assert boot._yaw(s.stream(), 0, 10 * S) == -2.5
    assert boot._yaw(s.stream(), 0, 10 * S, -0.25) == 0.0
