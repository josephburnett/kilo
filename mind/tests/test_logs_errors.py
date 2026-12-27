"""kilo.logs.errors: one account of how wrong the model was on each boot. The map from each quantity to the model
numbers and worklist items holds to the spec and the worklist; a made-up play read off the model by a known
offset (through the servos' dead time and lag, as the watch has the body answer) gives that offset back,
frame by frame; the board's law replayed gives its own corrections back; surprises and the scores' moves
are told against the earlier boots of the family; two of data/'s boots run through the command."""

from __future__ import annotations

import json
import math
import re
import shutil
from pathlib import Path

import pytest

from kilo.logs import boot, errors, flight, watch
from kilo.logs import __main__ as logs_main
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
from built import Tape
from kilo.vbody.core import CoreBody
from kilo.logs import events, stages

REPO = Path(__file__).resolve().parents[2]
DATA = REPO / "data"
S = 1_000_000
R = P.WalkRecord


# ---- the map ---------------------------------------------------------------------------------------

def test_every_quantity_points_at_numbers_the_spec_has_and_items_the_worklist_has():
    spec = kilo_spec.load()
    worklist = (REPO / "docs" / "known-gaps-worklist.md").read_text()
    for name, q in errors.QUANTITIES.items():
        assert q.area in errors.AREAS, name
        assert q.unit in errors.FLOOR, name
        for key in q.spec:
            for k in ([key.replace("{gait}", g) for g in errors.GAITS] if "{gait}" in key else [key]):
                d = spec
                for part in k.split("."):
                    assert isinstance(d, dict) and part in d, f"{name}: {k} is not in the spec"
                    d = d[part]
        for n, title in q.items:
            assert re.search(rf"^{n}\. \*\*{re.escape(title)}\.?\*\*", worklist, re.M), \
                f"{name}: worklist item {n} is not '{title}'"
    assert {q.area for q in errors.QUANTITIES.values()} == set(errors.AREAS)


# ---- a made-up play off the model by a known offset ------------------------------------------------

NOSE_OFF, ROLL_OFF = -2.5, 1.5
KEYS = [(25, 0), (75, 0), (100, 1), (150, 1)]  # tick after the start, the angles


def _tel(tick: int, nose_up: float, roll: float) -> P.Telemetry:
    return P.Telemetry(tick=tick & 0xFFFF, pitch=round(-nose_up * 16), roll=round(roll * 16), rate_pitch=0,
                       rate_roll=0, rate_yaw=0, dist_mm=500, batt_mv=7600, mode=3, owners=0, flags=0, last_rx_seq=0,
                       limited=0, ref_pitch=0, ref_roll=0, corr_pitch=0, corr_roll=0, pose_queued=1, support=0xF,
                       tick_load=0, rx_err=0, epoch=7)


def _tape(attitudes: list[tuple[float, float]], readings: list[tuple[float, float]], tick0: int) -> flight.Stream:
    """One play of KEYS, each carrying its (nose down, roll) of the model, and the readings (nose up, roll), a
    reading every other tick."""
    s, t0 = Tape(boot=99), 10 * S
    s.log(t0, 1, f"trick be_standing: playing (id 215, speed 64/64), from body tick {tick0}")
    s.mark(t0, "model", {"pitch": ",".join(str(round(p * 10)) for p, _ in attitudes)})
    for (t, a), (p, r) in zip(KEYS, attitudes):
        s.frame(t0 + 1000, "tx", P.Pose(epoch=7, tick=tick0 + t, flags=0x1F, leg=[a * 16] * 8, head=[0, 0, 0],
                                        pitch=round(p * 16), roll=round(r * 16), support=0xF))
    for i, (n, r) in enumerate(readings):
        s.frame(t0 + i * 40_000, "rx", _tel(tick0 + 2 * i, n, r))
    end = t0 + len(readings) * 40_000
    s.log(end, 1, "trick be_standing: DONE after 3200 ms (expected 150 ticks)")
    s.mark(end, "end", {"reason": "DONE", "why": ""})
    return s.stream()


def _offset_stream(tick0: int = 1000, falls: bool = False) -> flight.Stream:
    """One play by the model as it is today: its keys carry the attitudes the predictor gives them, the readings are
    where the watch expects him (the servos' dead time, then their first-order lag) plus NOSE_OFF nose up and
    ROLL_OFF roll, from the second reading on (the first is where he starts: the watch starts there). ``falls``: from
    2 s on he goes over at 60 deg/s as well."""
    level = [(0.0, 0.0)] * 80
    p, = watch.plays(_tape([(0.0, 0.0)] * 4, level, tick0))  # what the model says of the keys
    f = p.asked().frames
    model = [(e.pitch / 16, e.roll / 16) for _, e, _, _ in stages.watched(p.asked().records)]
    readings = [(0.0, 0.0)] + [(-n + NOSE_OFF, r + ROLL_OFF + (60 * max(0.0, i * 0.04 - 1.96) if falls else 0.0))
                               for i, (n, r) in enumerate(model[1:], 1)]
    return _tape([(f[k // 2]["pitch"], f[k // 2]["roll"]) for k in range(4)], readings, tick0)


def test_a_known_offset_comes_back_frame_by_frame():
    s = _offset_stream()
    p, = watch.plays(s)
    j = watch.judged(p)
    assert j["by"] == "mind" and not j["off_balance"]
    assert [f["frame"] for f in j["frames"]] == [0, 1]
    rs = errors.trick_residuals(s, [(p, j)], [], 99)
    nose = [r for r in rs if r.quantity == "trick_nose_up"]
    roll = [r for r in rs if r.quantity == "trick_roll"]
    assert len(nose) == len(roll) == 2
    for r in nose:  # the first reading (no offset) is one of 40 in frame 0
        assert abs(r.value - NOSE_OFF) < 0.1 and abs(r.own - NOSE_OFF) < 0.1, r
        assert r.group == f"be_standing design 1 frame {r.group[-1]}"
    for r in roll:
        assert abs(r.value - ROLL_OFF) < 0.1 and abs(r.own - ROLL_OFF) < 0.1, r


def test_past_the_room_says_which_way_and_how_far():
    s = _offset_stream(falls=True)
    p, = watch.plays(s)
    j = watch.judged(p)
    assert j["off_balance"]
    rs = errors.trick_residuals(s, [(p, j)], [], 99)
    room, = [r for r in rs if r.quantity == "past_room"]
    # measured against today's model (the predictor asked again), and beside it the mind's own
    on = watch.judge(p)["onset"]
    assert room.value == pytest.approx(abs(on["ahead"]) - on["room"], abs=0.01) and room.value > 0
    assert room.own == pytest.approx(abs(j["onset"]["ahead"]) - j["onset"]["room"], abs=0.01)
    assert on["axis"] == "roll" and errors._way(on["axis"], on["ahead"]) == "right side up" and "right side up" in room.group
    # the frames are read up to where it went off balance, not past it
    assert sum(f["readings"] for f in j["frames"]) < j["readings"]


def test_what_the_watch_compares_outside_a_play_is_read_from_its_records():
    """A landing's RESIDUAL records give its mean off the model; a walk's roll, which its plan does not predict, none."""
    s, E = Tape(boot=99), P.ExpectedFlags
    for k, (move, flags) in enumerate(((P.WatchMove.LANDING, E.ROLL | E.PITCH), (P.WatchMove.WALK, E.PITCH))):
        for i in range(10):
            t, tick = (10 + 10 * k) * S + i * 40_000, 1000 + 500 * k + 2 * i
            s.typed(t, R.EXPECTED, P.RecExpected(tick=tick, at_ms=40 * i, move=int(move), flags=int(flags)))
            s.typed(t, R.RESIDUAL, P.RecResidual(tick=tick, roll=-3 * 16, pitch=2 * 16))
    st = s.stream()
    assert len(events.watch(st, None)) == 20
    got = {r.quantity: (r.value, r.group) for r in errors.way_residuals(st, 99)}
    assert got == {"way_nose_up": (-2.0, "landing"), "way_roll": (-3.0, "landing"), "walk_nose_up": (-2.0, "walk")}


# ---- the board's law -------------------------------------------------------------------------------

def _law_stream(bump_a16: int) -> flight.Stream:
    """The board standing (kilo.vbody.core), nose up 10 deg for 4 s, as its TELEMETRY has it; from there on with its
    correction ``bump_a16`` off."""
    core = CoreBody()
    core.step(20)
    core.send(P.SetBalance(enable=1, kp_q8=128, kd_ms=30, deadband_deg=2, max_corr_deg=15))
    core.send(P.SetPosture(epoch=0, posture=P.Posture.STAND, transition_ticks=1, flags=0))
    for i in range(400):
        if i % 10 == 0:
            core.send(P.Heartbeat())
        if i in (80, 280):  # (between two readings: the replay holds each to the next)
            assert len(core.frames("TELEMETRY")) and core.state()["tick"] % 2 == 0
            core.set_attitude(-10.0 if i == 80 else 0.0)
        core.step()
    s = Tape(boot=99)
    # the law's gains, sent
    s.frame(0, "tx", P.SetBalance(enable=1, kp_q8=128, kd_ms=30, deadband_deg=2, max_corr_deg=15))
    tel = core.frames("TELEMETRY")
    off = 160 + tel[-1][1].ref_pitch - 32  # nose up past the dead band: half of it corrected (balance.cpp)
    assert abs(max(m.corr_pitch for _, m in tel) - off / 2) <= 1
    assert tel[-1][1].corr_pitch == max(0, (tel[-1][1].ref_pitch - 32 + 1) // 2)  # rounded away from zero
    for t, m in tel:
        m.corr_pitch += bump_a16 if t > tel[len(tel) // 2][0] else 0
        s.frame(int(t * 1e6), "rx", m)
    return s.stream()


def test_the_boards_law_replayed_gives_its_corrections_back():
    rows = errors.board_law(_law_stream(0))
    assert len(rows) == 1 and rows[0]["pitch"]["rms"] == 0.0 and rows[0]["roll"]["rms"] == 0.0
    assert rows[0]["pitch"]["largest"] == pytest.approx(5.2, abs=0.1)  # half of 10 + 2.3 (the stand's) - 2 deg
    off = errors.board_law(_law_stream(16))   # the board's correction 1 deg off its law for half the stretch
    assert 0.6 < off[0]["pitch"]["rms"] < 0.8
    rs = errors.board_residuals(_law_stream(16), 99)
    assert {r.quantity for r in rs} == {"board_roll", "board_pitch"}


# ---- expectations, surprises, scores ---------------------------------------------------------------

def _r(boot: int, v: float, q: str = "trick_nose_up", g: str = "be_standing design 1 frame 0") -> errors.Residual:
    return errors.Residual(boot, q, g, f"b{boot}", v)


def test_a_surprise_is_far_outside_the_earlier_boots_and_too_few_say_so():
    history = {b: ("protocol 3", [_r(b, 0.1 * (b % 3)), _r(b, -0.1)]) for b in (20, 21, 22)}
    history[18] = ("protocol 2", [_r(18, 50.0)])     # another family: not counted
    x = errors.account([_r(23, 4.0), _r(23, 0.2), _r(23, 9.0, g="other")], 23, "abc", "protocol 3", history)
    e = x.expected
    assert e[0]["surprise"] and e[0]["n"] == 6 and e[0]["boots"] == 3
    assert e[1]["surprise"] is False and e[1]["band"] == errors.FLOOR["deg"]  # the floor, not 3 x a tiny spread
    assert e[2]["surprise"] is None and "too few" in e[2]["why"]
    assert [r.value for r, _ in x.surprises] == [4.0]
    assert x.moved["tricks"]["way"] == "worse"
    text = errors.format_boot(x)
    assert "1 surprises" in text and "worklist 11 (Each servo's own behaviour, and the sway)" in text
    assert "tricks: " in text and "worse" in text


def test_a_wrong_verdict_surprises_where_the_earlier_ones_were_right():
    history = {b: ("protocol 3", [_r(b, 0.0, "verdict", "pee design 1")] * 3) for b in (24, 25)}
    x = errors.account([_r(26, 1.0, "verdict", "pee design 1"), _r(26, 0.0, "verdict", "pee design 1")], 26, None,
                       "protocol 3", history)
    assert [e["surprise"] for e in x.expected] == [True, False]
    assert x.scores["verdicts"] == {"score": 0.5, "n": 2, "unit": "share wrong"}
    assert "the verdict was wrong; earlier 0% wrong" in errors.format_boot(x)


def test_the_whole_boot_check_ends_with_what_the_run_says_about_the_model():
    c = boot.check(_offset_stream())
    assert c["errors"]["history"] is False
    assert any(r["quantity"] == "trick_nose_up" for r in c["errors"]["residuals"])
    text = boot.format_check(c, "b99")
    tail = text.split("what this run says about the model (kilo.logs.errors)", 1)[1]
    assert "no earlier boots given" in tail and "scores: tricks" in tail
    assert len(tail.splitlines()) < 30


# ---- on data/ --------------------------------------------------------------------------------------

def _two_boots(tmp: Path) -> Path:
    idx = json.loads((DATA / "index.json").read_text())
    keep = [b for b in idx["boots"] if b["boot"] in (30, 31)]
    for b in keep:
        b["files"] = {f: n for f, n in b["files"].items() if f.startswith("rec-card-")}
        for f in b["files"]:
            shutil.copy(DATA / f, tmp / f)
    (tmp / "index.json").write_text(json.dumps({"boots": keep, "sets": []}))
    return tmp


@pytest.mark.skipif(not (DATA / "rec-card-b31.krec").exists(), reason="data/ is not here")
def test_two_recorded_boots_through_the_command(tmp_path, monkeypatch, capsys):
    (tmp_path / "data").mkdir()
    d = _two_boots(tmp_path / "data")
    monkeypatch.setattr(errors, "CACHE_DIR", tmp_path / "cache")
    assert logs_main.main(["errors", str(d)]) == 0
    out = capsys.readouterr().out
    assert "| b30 | 6ccc5a92 | protocol 3 |" in out and "| b31 | 6ccc5a92 | protocol 3 |" in out
    assert "kilo log battery --write" in out
    assert list((tmp_path / "cache").glob("*.json"))  # cached: the second run reads them
    assert logs_main.main(["errors", str(d), "--boot", "31", "--json"]) == 0
    j = json.loads(capsys.readouterr().out)
    (b,) = j["boots"]
    assert b["boot"] == 31 and b["family"] == "protocol 3"
    assert {r["quantity"] for r in b["residuals"]} <= set(errors.QUANTITIES)
    assert all(math.isfinite(r["value"]) for r in b["residuals"])
    # one earlier boot of the family is too few to expect anything from: it says so, and calls no surprise
    assert all(r["expected"]["surprise"] is None and "too few" in r["expected"]["why"] for r in b["residuals"])
