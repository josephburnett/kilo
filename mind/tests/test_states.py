"""The state estimate over a recording (kilo.logs.states): the mind's own code on a stream made here. What it
calls each attitude is tested on the mind's side (kernel/host/tests/test_intent.cpp)."""

from kilo.logs import flight, proto2, states
from kilo.logs.walkrec import Frame
from kilo.protocol import kilo_protocol as P


def _stream(*parts) -> flight.Stream:
    """(seconds, attitude) of TELEMETRY at 25 Hz, or a message sent at that moment."""
    frames, t, tick = [], 1_000_000, 0
    for part in parts:
        if not isinstance(part, tuple):
            frames.append(Frame(t, "tx", int(part.ID), 0, part.pack(), part))
            continue
        seconds, (pitch, roll) = part
        for _ in range(round(seconds * 25)):
            t, tick = t + 40_000, tick + 2
            m = P.Telemetry(tick=tick, mode=P.Mode.IDLE, pitch=round(pitch * 16), roll=round(roll * 16))
            frames.append(Frame(t, "rx", int(m.ID), 0, m.pack(), m))
    return flight.Stream(frames=frames)


def _rest(posture: str, asked: str) -> tuple[float, float]:
    """The attitude the mind expects of the posture: what a level reading is off by, taken away."""
    s = _stream(P.SetPosture(epoch=0, posture=P.Posture[posture]), (6.0, (0.0, 0.0)))
    r = states.said(s)[-1]
    assert r.asked == asked
    return -r.err_pitch, -r.err_roll


def test_names_come_from_the_mind():
    assert "STANDING" in states.state_names() and len(set(states.state_names())) == len(states.state_names())
    assert states.meant("rest") == "RESTING" and states.meant("stand") == "STANDING" and states.meant("none") is None


def test_a_posture_asked_and_held_and_one_he_fell_out_of():
    level = _rest("STAND", "stand")
    s = _stream(P.SetPosture(epoch=0, posture=P.Posture.STAND), (8.0, level), (8.0, (0.0, 85.0)))
    rows = states.said(s)
    assert len(rows) == 400 and {r.asked for r in rows} == {"stand"}
    held, side = rows[199], rows[-1]
    assert held.state == "STANDING" and held.judged and not held.wrong
    assert side.state in ("ON_LEFT_SIDE", "ON_RIGHT_SIDE") and side.wrong
    assert states.classify(0.0, 85.0, "stand", "STANDING") == side.state
    table = states.Table()
    table.add("made", s, rows)
    (name, _, first, last), = table.wrong
    assert name == "made" and first.state == last.state == side.state and last is side
    assert table.counts[("stand", "STANDING")] >= 100
    assert "wrong: 1 stretches" in table.format()


def test_a_protocol_2_tricks_end_posture_is_what_was_asked():
    done = P.Event(code=proto2.EVENT_TRICK_DONE, arg=0)
    begin = proto2.TrickBegin(end_posture=int(P.Posture.SIT))
    s = _stream((1.0, (0.0, 0.0)))
    s.frames.append(Frame(s.frames[-1].t_us, "tx", 0x20, 0, b"", begin))
    s.frames.append(Frame(s.frames[-1].t_us, "rx", int(done.ID), 0, done.pack(), done))
    s.frames += [Frame(f.t_us + 1_000_000, f.direction, f.type, 0, f.payload, f.msg) for f in s.frames[:25]]
    rows = states.said(s)
    assert (rows[0].asked, rows[-1].asked) == ("none", "sit")
