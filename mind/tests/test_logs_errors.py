"""kilo.logs.errors: one account of how wrong the model was on each boot. The map from each quantity to the model
numbers and worklist items holds to the spec and the worklist; a made-up play read off the model by a known
offset (through the servos' dead time and lag, as the watch has the body answer) gives that offset back,
frame by frame; the board's law replayed gives its own corrections back; surprises and the scores' moves
are told against the earlier boots of the family; two of data/'s boots run through the command."""

from __future__ import annotations

import dataclasses
import json
import math
import re
import shutil
import tomllib
from pathlib import Path

import pytest

from kilo.logs import boot, errors, flight, walkrec, watch
from kilo.logs import __main__ as logs_main
from kilo.protocol import kilo_protocol as P

REPO = Path(__file__).resolve().parents[2]
DATA = REPO / "data"
S = 1_000_000


# ---- the map ---------------------------------------------------------------------------------------

def test_every_quantity_points_at_numbers_the_spec_has_and_items_the_worklist_has():
    spec = tomllib.loads((REPO / "protocol" / "spec.toml").read_text())
    worklist = (REPO / "docs" / "known-gaps-worklist.md").read_text()
    for name, q in errors.QUANTITIES.items():
        assert q.area in errors.AREAS, name
        assert q.unit in errors.FLOOR, name
        for key in q.spec:
            for k in ([key.replace("{gait}", g) for g in errors.GAITS] if "{gait}" in key else [key]):
                d = spec
                for part in k.split("."):
                    assert isinstance(d, dict) and part in d, f"{name}: {k} is not in protocol/spec.toml"
                    d = d[part]
        for n, title in q.items:
            assert re.search(rf"^{n}\. \*\*{re.escape(title)}\.?\*\*", worklist, re.M), \
                f"{name}: worklist item {n} is not '{title}'"
    assert {q.area for q in errors.QUANTITIES.values()} == set(errors.AREAS)


# ---- a made-up play off the model by a known offset ------------------------------------------------

NOSE_OFF, ROLL_OFF = -2.5, 1.5
KEYS = [(25, 10.0, 0), (75, 10.0, 0), (100, 0.0, 1), (150, 0.0, 1)]  # tick after the start, nose up, angles


def _tel(tick: int, nose_up: float, roll: float) -> P.Telemetry:
    return P.Telemetry(tick=tick & 0xFFFF, pitch=round(-nose_up * 16), roll=round(roll * 16), rate_pitch=0,
                       rate_roll=0, rate_yaw=0, dist_mm=500, batt_mv=7600, mode=3, owners=0, flags=0, last_rx_seq=0,
                       limited=0, ref_pitch=0, ref_roll=0, corr_pitch=0, corr_roll=0, pose_queued=1, support=0xF,
                       tick_load=0, rx_err=0, epoch=7)


def _model_at(at: float) -> float:
    """The model's nose up at tick `at` after the start, as the watch reads the keys: straight from one to the
    next (no EASE), from the start's attitude (0)."""
    prev_t, prev_v = 0, 0.0
    for t, v, _ in KEYS:
        if at < t:
            return prev_v + (v - prev_v) * max(0.0, at - prev_t) / (t - prev_t)
        prev_t, prev_v = t, v
    return prev_v


def _offset_stream(tick0: int = 1000) -> flight.Stream:
    """One play: its keys carry the model's attitude (the mind's own, as from 2026-12-02 on), the readings are
    the body's answer to that path (the servos' dead time, then their first-order lag) less NOSE_OFF nose up
    and plus ROLL_OFF roll, from the second reading on (the first is where he starts: the watch starts there)."""
    s = flight.Stream(meta={"boot": 99})
    t0 = 10 * S
    s.logs.append(flight.LogRec(t0, 1, f"trick be_standing: playing (id 215, speed 64/64), from body tick {tick0}"))
    s.marks.append(walkrec.Mark(t0, "model", {"pitch": ",".join(str(round(-v * 10)) for _, v, _ in KEYS)}))
    s.marks.append(walkrec.Mark(t0, "model", {"roll": "0,0,0,0"}))
    s.marks.append(walkrec.Mark(t0, "model", {"knot": ""}))
    for t, v, a in KEYS:
        s.frames.append(walkrec.Frame(t0 + 1000, "tx", 0, 0, b"", P.Pose(
            epoch=7, tick=tick0 + t, flags=0x1F, leg=[a * 16] * 8, head=[0, 0, 0], pitch=round(-v * 16), roll=1,
            support=0xF)))
    dead = watch.DEAD_TICKS
    y = 0.0
    x_prev = -dead
    for i in range(0, 161, 2):
        x = i - dead
        while x_prev < x:  # the lag, stepped finely
            dt = min(0.05, x - x_prev)
            x_prev += dt
            y += (_model_at(x_prev) - y) * (1 - math.exp(-dt * P.TICK_MS / P.MODEL_SERVO_TAU_MS))
        n, r = (y + NOSE_OFF, ROLL_OFF) if i else (0.0, 0.0)
        s.frames.append(walkrec.Frame(t0 + i * 20_000, "rx", 0, 0, b"", _tel(tick0 + i, n, r)))
    s.logs.append(flight.LogRec(t0 + 160 * 20_000, 1, "trick be_standing: DONE after 3200 ms (expected 150 ticks)"))
    s.marks.append(walkrec.Mark(t0 + 160 * 20_000, "end", {"reason": "DONE", "why": ""}))
    return s


@pytest.fixture
def predictor_as_the_keys(monkeypatch):
    """Today's predictor, asked again, says what the keys say (the test is of the reading, not the model)."""

    def asked(p, start):
        frames = []
        for k, f in zip(p.keys, watch._key_frames(p.keys)):
            if len(frames) == f:
                frames.append({"pitch": k.pitch / 16, "roll": 0.0, "support": 0xF, "room": [30.0] * 4})
        return frames, {"source": "the predictor, asked again (engine-judge)", "tips": False,
                        "numbers": {"margin": 20.0, "margin_frame": 0, "load_kgcm": 0.3, "load_joint": 7,
                                    "over_s": 0.0}}

    monkeypatch.setattr(watch, "_asked", asked)


def test_a_known_offset_comes_back_frame_by_frame(predictor_as_the_keys):
    s = _offset_stream()
    p, = watch.plays(s)
    j = watch.judge(p)
    assert j["source"].startswith("the mind's") and not j["off_balance"]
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


def test_past_the_room_says_which_way_and_how_far(predictor_as_the_keys, monkeypatch):
    s = _offset_stream()
    real = watch._asked

    def tight(p, start):
        frames, v = real(p, start)
        for f in frames:
            f["room"] = [0.5, 0.5, 0.5, 0.5]  # roll right side up, left side up, pitch nose down, nose up
        return frames, v

    monkeypatch.setattr(watch, "_asked", tight)
    p, = watch.plays(s)
    j = watch.judge(p)
    assert j["off_balance"]
    rs = errors.trick_residuals(s, [(p, j)], [], 99)
    room, = [r for r in rs if r.quantity == "past_room"]
    # measured against today's model (the predictor asked again), and beside it the mind's own
    on = watch.judge(dataclasses.replace(p, model={}, path=[]))["onset"]
    assert room.value == pytest.approx(abs(on["ahead"]) - on["room"], abs=0.01) and room.value > 0
    assert room.own == pytest.approx(abs(j["onset"]["ahead"]) - j["onset"]["room"], abs=0.01)
    way = errors._way(on["axis"], on["ahead"])
    assert way in room.group and way in ("nose up", "right side up")
    # the frames are read up to where it went off balance, not past it
    assert sum(f["readings"] for f in j["frames"]) < j["readings"]


# ---- the board's law -------------------------------------------------------------------------------

def test_the_law_settles_where_the_board_says():
    """balance.cpp's worked example: nose up 10 deg (pitch -10, ref 0) -> e -8 past the band -> corr +4 deg."""
    lp = c = 0
    for _ in range(200):
        lp, c = errors.law_step(lp, c, True, -160, 0, 0, 128, 30, 2, 15)
    assert c == 64
    for _ in range(200):  # off: it decays to exactly 0
        lp, c = errors.law_step(lp, c, False, -160, 0, 0, 128, 30, 2, 15)
    assert c == 0


def _law_stream(bump_a16: int) -> flight.Stream:
    s = flight.Stream(meta={"boot": 99})
    flags = int(P.TelemetryFlags.BALANCE_ACTIVE | P.TelemetryFlags.SERVOS_POWERED)
    lp = [0, 0]
    c = [0, 0]
    s.frames.append(walkrec.Frame(0, "tx", 0, 0, b"", P.SetBalance(enable=1, kp_q8=128, kd_ms=30, deadband_deg=2,
                                                                   max_corr_deg=15)))  # the law's gains, sent
    for i in range(200):
        pitch = -160 if 20 <= i < 120 else 0
        for _ in range(2):  # the board's ticks between two readings
            lp[1], c[1] = errors.law_step(lp[1], c[1], True, pitch, 0, 0, 128, 30, 2, 15)
            lp[0], c[0] = errors.law_step(lp[0], c[0], True, 0, 0, 0, 128, 30, 2, 15)
        m = _tel(500 + 2 * i, -pitch / 16, 0.0)
        m.flags, m.mode = flags, int(P.Mode.IDLE)
        m.corr_pitch = c[1] + (bump_a16 if i > 100 else 0)
        m.corr_roll = c[0]
        s.frames.append(walkrec.Frame(i * 40_000, "rx", 0, 0, b"", m))
    return s


def test_the_boards_law_replayed_gives_its_corrections_back():
    rows = errors.board_law(_law_stream(0))
    assert len(rows) == 1 and rows[0]["pitch"]["rms"] == 0.0 and rows[0]["roll"]["rms"] == 0.0
    assert rows[0]["pitch"]["largest"] == 4.0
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


def test_the_whole_boot_check_ends_with_what_the_run_says_about_the_model(predictor_as_the_keys):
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
