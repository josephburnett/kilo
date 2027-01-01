"""The flight recorder on the laptop: kilo.logs.flight (blocks, runs, the
.krec file), kilo.logs.trickrec (a trick against its design's prediction,
the tip-over onset), kilo.logs.decode (the readable rows), and the CLI
over a fake mind (kilo runs, record, bench sd, metrics, status, log).
The recordings are built (built.py)."""

from __future__ import annotations

import csv
import json
import math
import socket
from typing import Any

import pytest

from kilo import cli, cli_host, cli_record, recordings
from kilo.core import recording
from kilo.logs import decode, flight, proto2, said, trickrec, walkrec
from kilo.protocol import kilo_protocol as P
from pathlib import Path

from kilo.tricks.model import Keyframe, Trick, phase_ticks, pose
from built import HEADER, bare_walk, blocks, frame, log, mark, rec, run_mark, typed
from test_hostlink import FakeMind
from test_walks import synthetic, walk_records

T0 = 5_000_000  # the mind's clock at the first block, us
TEL_US = 20000
R = P.WalkRecord


# ---- building blocks as the mind does --------------------------------------------------

def tel(t_us: int, tick: int, nose_up: float = 0.0, roll: float = 0.0, mode: int = P.Mode.IDLE, batt: int = 7900,
        frame_k: int = 0xFF, rate_pitch: float = 0.0) -> tuple[int, int, bytes]:
    m = P.Telemetry(tick=tick & 0xFFFF, pitch=int(round(-nose_up * 16)), roll=int(round(roll * 16)), mode=int(mode),
                    batt_mv=batt, limited=frame_k, rate_pitch=int(round(rate_pitch * 16)), epoch=4,
                    flags=int(P.TelemetryFlags.SERVOS_POWERED))
    return frame(P.WalkRecord.RX, t_us, m, tick)


def watched(t_us: int, tick: int, nose_up: float, off: float, roll: float = 0.0, roll_off: float = 0.0) -> list:
    """The watch's account of a reading: where the model had him (deg), how far off he was."""
    return [typed(t_us + 1, R.EXPECTED, P.RecExpected(tick=tick, move=int(P.WatchMove.PLAY), flags=int(
                P.ExpectedFlags.ROLL | P.ExpectedFlags.PITCH), roll=round(roll * 16), pitch=round(-nose_up * 16))),
            typed(t_us + 2, R.RESIDUAL, P.RecResidual(tick=tick, roll=round(roll_off * 16), pitch=round(-off * 16)))]


def event(t_us: int, code: int, arg: int = 0) -> tuple[int, int, bytes]:
    return frame(P.WalkRecord.RX, t_us, P.Event(code=int(code), arg=arg, tick=0, epoch=4))


# ---- a trick run: rear_up_2, tipping over backwards at "rise" --------------------------
# (as protocol 2 recorded it: TRICK_PLAY, mode TRICK, the body's keyframe in
# TELEMETRY's trick_frame byte, now `limited`: kilo.logs.proto2). The staged rear-up's tricks are not
# made any more (the engine makes the rear-up): their definitions as played are
# fixtures, and the run carries the watch's readings. Without `path`: a run of MARKs, no prediction in it.
FIXTURES = Path(__file__).parent / "fixtures"
OLD_TRICKS = {"rear_up_2": lambda: json.loads((FIXTURES / "trick_rear_up_2_2026_11_22.json").read_text()),
              "rear_up": lambda: json.loads((FIXTURES / "rear_up_2026_12_01_b20.json").read_text())["trick"]}


def old_trick(name: str) -> Trick:
    if name in OLD_TRICKS:
        return Trick.from_dict(OLD_TRICKS[name]())
    up = (0, 0, 0, 0, 0, 0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30)
    return Trick(name, tuple(Keyframe(pose(up), dur=10 + i, hold=5) for i in range(4)))


def trick_records(name: str = "rear_up_2", run_id: int = 3, tip_at: str | None = "rise", end: str = "FELL",
                  key: str | None = None, path: bool = True) -> tuple[list, float]:
    t = old_trick(name)
    src = t.source
    durs = [f.dur for f in t.frames]
    holds = [f.hold for f in t.frames]
    names = list(src.get("keyframes") or [])
    pred = list(src.get("predicted_pitch_deg") or [0.0] * len(durs))
    out = []
    begin = T0 + 2_000_000
    play = begin + 300_000
    out.append(log(T0 + 1_000_000, "remote B2 (0x0E, rear_up_2): trick rear_up_2 started"))
    out.append(event(begin - 50_000, P.EventCode.IR_KEY, 0x0E))
    out.append(run_mark(begin, run_id, P.RunKind.TRICK, P.RunEvent.BEGIN))
    if path:
        out += [typed(T0, R.START, P.RecStart(clock_lo=1_000_000, walk_format=P.HOST_WALK_FORMAT)),
                typed(begin, R.PLAY_BEGIN, P.RecPlayBegin(run=run_id, by=int(P.PlayBy.REMOTE), speed=64, frames=len(durs),
                                                          battery_mv=7900), {"trick": name})]
        out += [typed(begin + 1 + k, R.PLAY_FRAME, P.RecPlayFrame(run=run_id, frame=k, dur=d, hold=h), {"name": n})
                for k, (d, h, n) in enumerate(zip(durs, holds, names))]
        out.append(typed(play, R.PLAY_START, P.RecPlayStart(run=run_id, speed=64)))
    else:
        out += [mark(begin, f"trick id={run_id} format=2 trick={name} stage=2 tid=77 crc=beef frames={len(durs)} "
                            f"speed=64 mirror=0 mind_build=12345678 body_build=45524f43 battery_mv=7900 mode=IDLE "
                            f"by=remote"),
                mark(begin + 10, "frames dur=" + ",".join(map(str, durs)) + " hold=" + ",".join(map(str, holds))
                     + " loop=0,0,0"),
                mark(play, "play speed=64")]
    # the keyframes' times and the model's path over them
    starts, tt = [], 0
    for d, h in zip(durs, holds):
        starts.append((tt, tt + phase_ticks(d), tt + phase_ticks(d) + phase_ticks(h)))
        tt += phase_ticks(d) + phase_ticks(h)
    total_s = tt * 0.02
    tip_s = None if tip_at is None else starts[names.index(tip_at)][0] * 0.02 + 0.05
    end_s = total_s if tip_s is None else tip_s + 1.0
    tick = 1000
    t_us = T0
    while t_us < play + int((end_s + 2.5) * 1e6):
        s = (t_us - play) / 1e6
        if s < 0:
            nu = 0.0
            fk = 0xFF
        else:
            prev, nu, fk = 0.0, pred[-1], len(durs) - 1
            for k, (a, b, c) in enumerate(starts):
                if s < c * 0.02:
                    fk = k
                    if s < b * 0.02:
                        x = (s - a * 0.02) / ((b - a) * 0.02)
                        nu = prev + (pred[k] - prev) * (1 - math.cos(math.pi * x)) / 2
                    else:
                        nu = pred[k]
                    break
                prev = pred[k]
        rate, model = 0.0, nu
        if tip_s is not None and s > tip_s:
            nu += 30 * (s - tip_s)  # over backwards
            rate = 30.0
        mode = proto2.MODE_TRICK if 0 <= s <= end_s else P.Mode.IDLE
        out.append(tel(t_us, tick, nu, mode=mode, batt=7900 - int(max(0, s) * 10), frame_k=fk if mode == proto2.MODE_TRICK
                       else 0xFF, rate_pitch=rate))
        if path and 0 <= s <= end_s:
            out += watched(t_us, tick, model, nu - model)
            if nu - model > 8:
                out.append(typed(t_us + 3, R.JUDGED, P.RecJudged(tick=tick, action=int(P.WatchAction.STOP),
                                                                 rule=int(P.WatchRule.ROOM), axis=1)))
        tick += 1
        t_us += TEL_US
    end_us = play + int(end_s * 1e6)
    if key is not None:
        out.append(event(end_us - 100_000, P.EventCode.IR_KEY, 0x02))
        out.append(typed(end_us - 90_000, R.KEY, P.RecKey(arg=0x02, outcome=int(P.KeyOutcome.ACCEPTED)), {"grid": key, "label": "stand"}))
    if end == "FELL":
        out.append(event(end_us - 20_000, P.EventCode.FELL))
    out.append(rec(P.WalkRecord.TX, play - 20_000, bytes([0x23, 0, 4, 77, 64, 0])))  # TRICK_PLAY (protocol 2)
    if path:
        out.append(typed(end_us, R.PLAY_END, P.RecPlayEnd(run=run_id, reason=int(P.PlayEnd[end]), battery_mv=7850,
                                                          elapsed_ms=int(end_s * 1000), expected_ticks=tt),
                         {"trick": name, "why": "the body fell"}))
    else:
        out.append(mark(end_us, f"end reason={end} elapsed_ms={int(end_s * 1000)} expected_ticks={tt} battery_mv=7850 "
                                f"mode=FALLEN why=the body fell"))
    out.append(run_mark(end_us + 10, run_id, P.RunKind.TRICK, P.RunEvent.END))
    out.append(log(end_us + 20, f"trick {name}: TRICK_DONE {end}"))
    return out, tip_s


def test_blocks_parse_times_crc_and_a_cut_last_block():
    recs = [tel(T0 + i * TEL_US, i, nose_up=i * 0.01) for i in range(2000)] + [log(T0 + 7, "hello")]
    data = blocks(recs)
    s = flight.parse_blocks(data)
    assert len(s.blocks) > 2 and not s.bad_blocks and s.garbage == 0
    tl = s.telemetry()
    assert len(tl) == 2000 and tl[0][0] == T0 and tl[-1][0] == T0 + 1999 * TEL_US
    assert s.logs[0].text == "hello" and s.logs[0].t_us == T0 + 7 and s.logs[0].tag == "I"
    assert s.skipped == 3 * len(s.blocks)
    # a damaged block: skipped, named; the others still read
    bad = bytearray(data)
    bad[HEADER + 40] ^= 0xFF
    s2 = flight.parse_blocks(bytes(bad))
    assert [b.problem for b in s2.bad_blocks] == ["CRC mismatch"] and len(s2.telemetry()) < 2000
    # the last block cut short (it was still being written): read as far as it goes
    s3 = flight.parse_blocks(data[:-100])
    assert s3.blocks[-1].problem == "cut" and 1990 < len(s3.telemetry()) < 2000
    # garbage in front: skipped up to the first block
    s4 = flight.parse_blocks(b"\x00" * 17 + data)
    assert s4.garbage == 17 and len(s4.telemetry()) == 2000


def test_frames_of_past_protocols_are_told_by_the_spec():
    """Every `old_msg` of the spec: a type no message has today is old at any length, one that is another's since at its
    own length only; and the reader decodes them."""
    out, old = [], []
    for typ, cls in P.OLD_MESSAGES.items():
        n = cls._FMT.size
        assert recording.is_old_frame(typ, n)
        assert recording.is_old_frame(typ, n + 5) == (typ not in P.MESSAGES), P.OLD_NAMES[typ]
        old.append((typ, cls._from_fixed(cls._FMT.unpack(bytes(range(1, n + 1))))))
        out.append((T0 + len(out), P.WalkRecord.RX if typ >= 0x80 else P.WalkRecord.TX,
                    bytes((typ, 0)) + bytes(range(1, n + 1))))
    assert not any(recording.is_old_frame(t, c._FMT.size) for t, c in P.MESSAGES.items() if hasattr(c, "_FMT"))
    fs = flight.parse_blocks(blocks(out)).frames
    assert [(f.type, f.msg) for f in fs] == old and all(f.old for f in fs)
    assert {proto2.type_name(f.type, f.old) for f in fs} == set(P.OLD_NAMES.values())


def test_a_walk_in_blocks_reads_as_before():
    """The synthetic walk of test_walks, as format-2 blocks with RUN marks:
    the same summary as from its format-1 records."""
    w1 = bare_walk(synthetic(300))
    recs = [run_mark(T0 + 1_000_000, 7, P.RunKind.WALK, P.RunEvent.BEGIN)]
    recs += [rec(kind, T0 + 1_000_000 + t, payload) for t, kind, payload in walk_records(300)]
    recs.append(run_mark(recs[-1][0] + 1, 7, P.RunKind.WALK, P.RunEvent.END))
    recs += [tel(T0 + j * TEL_US, j) for j in range(40)]  # the pre-roll's idle telemetry
    w2 = walkrec.walk_in(flight.parse_blocks(blocks(recs)))
    s1, s2 = walkrec.summarize(w1), walkrec.summarize(w2)
    assert s2["error"]["rms_pitch"] == s1["error"]["rms_pitch"] == 2.0
    assert s2["error"]["offset_roll"] == s1["error"]["offset_roll"] and s2["ticks_planned"] == 300
    assert s2["end"]["reason"].startswith("stopped")


def test_where_the_watch_stopped_a_trick_is_found_at_its_keyframe():
    recs, tip_s = trick_records()
    s = flight.parse_blocks(blocks(recs))
    assert [r.label for r in s.runs] == ["trick 3"]
    tr = trickrec.trick_run(s)
    assert tr.name == "rear_up_2" and tr.play_us is not None
    a = trickrec.analyze(tr)
    assert a["has_prediction"] and a["played"]
    kf = {k["name"]: k for k in a["keyframes"]}
    # before the tip the measurement follows the design: the errors are small
    for n in ("look", "crouch", "back", "paw_l", "paws", "up"):
        assert kf[n]["reached"] and abs(kf[n]["max_err_deg"]) < 0.5, (n, kf[n])
    src = old_trick("rear_up_2").source
    assert kf["up"]["pred_end_deg"] == pytest.approx(src["predicted_pitch_deg"][src["keyframes"].index("up")], abs=0.05)
    tip = a["watch_stop"]
    assert (tip["keyframe_name"], tip["axis"], tip["rule"]) == ("rise", "pitch", "ROOM") and 8 < tip["err_deg"] < 10
    assert tip["since_play_s"] == pytest.approx(tip_s + 8 / 30, abs=0.06)  # 8 deg at 30 deg/s
    assert a["end"]["reason"] == "FELL" and a["fell_events"] and a["peak"]["rate_pitch_dps"] == 30.0
    assert a["battery"]["min_mv"] < 7900
    text = trickrec.format_analysis(a)
    assert "THE WATCH stops it" in text and "rise" in text and "FELL: the body fell" in text
    rows = trickrec.rows(tr)
    both = [r for r in rows if r["since_play_s"] is not None and 0 < r["since_play_s"] < tip_s
            and r["body_keyframe"] is not None]
    same = sum(r["body_keyframe"] == r["keyframe"] for r in both)  # the clock's keyframe is the body's (but at edges)
    assert both and same >= 0.95 * len(both)


def test_trick_without_a_tip_and_stopped_by_a_key(tmp_path):
    recs, _ = trick_records(name="rear_up", run_id=5, tip_at=None, end="STOPPED",
                            key="B6")
    s = flight.parse_blocks(blocks(recs))
    a = trickrec.analyze(trickrec.trick_run(s, s.run(5)))
    assert a["watch_stop"] is None and a["end"]["reason"] == "STOPPED"
    assert a["stopped_by"] == "B6 (0x02, stand)"
    assert abs(a["error"]["max_deg"]) < 0.5
    p = trickrec.write_csv(trickrec.rows(trickrec.trick_run(s)), tmp_path / "t.csv")
    hdr = next(csv.reader(open(p)))
    assert tuple(hdr) == trickrec.CSV_FIELDS


def scratch(run_id: int, end: str, stop_tick: int | None = None, roll: float = 2.0) -> tuple[list, int]:
    """A run of three frames (in, r0, back; r0 leans 10 deg nose up, 5 to the side), level but for `roll`; stopped by
    the watch at that tick, its landing to the end."""
    begin = T0 + 1_000_000
    play = begin + 200_000
    recs = [run_mark(begin, run_id, P.RunKind.TRICK, P.RunEvent.BEGIN),
            typed(begin, R.PLAY_BEGIN, P.RecPlayBegin(run=run_id, frames=3, speed=64, battery_mv=7900), {"trick": "scratch"}),
            *(typed(begin + 1 + i, R.PLAY_FRAME, P.RecPlayFrame(run=run_id, frame=i, dur=10, hold=h), {"name": n})
              for i, (n, h) in enumerate((("in", 0), ("r0", 5), ("back", 0)))),
            typed(play, R.PLAY_START, P.RecPlayStart(run=run_id, speed=64))]
    end_us, stop = play + 35 * TEL_US, None if stop_tick is None else play + stop_tick * TEL_US
    for j in range(80):
        t = begin - 400_000 + j * TEL_US
        recs.append(tel(t, j, roll=roll, mode=P.Mode.STREAM if play <= t <= end_us else P.Mode.IDLE))
        if play <= t <= (stop or end_us):
            at = 10 <= (t - play) // TEL_US < 25
            recs += watched(t, j, 10.0 * at, -10.0 * at, 5.0 * at, roll - 5.0 * at)
    if stop is not None:
        recs.append(typed(stop, R.PLAY_STOP, P.RecPlayStop(run=run_id, cause=int(P.StopCause.WATCH)), {"trick": "scratch"}))
    recs += [typed(end_us, R.PLAY_END, P.RecPlayEnd(run=run_id, reason=int(P.PlayEnd[end])), {"trick": "scratch"}),
             run_mark(end_us + 1, run_id, P.RunKind.TRICK, P.RunEvent.END)]
    return recs, stop


def test_a_trick_against_the_watch_s_readings_on_both_axes():
    tr = trickrec.trick_run(flight.parse_blocks(blocks(scratch(7, "DONE")[0])))
    assert [(f["name"], f["dur"], f["hold"]) for f in tr.frames] == [("in", 10, 0), ("r0", 10, 5), ("back", 10, 0)]
    a = trickrec.analyze(tr)
    assert a["has_prediction"] and a["has_roll_prediction"]
    kf = {k["name"]: k for k in a["keyframes"]}
    assert kf["r0"]["pred_end_deg"] == 10.0 and kf["r0"]["pred_roll_end_deg"] == 5.0
    assert kf["r0"]["meas_roll_end_deg"] == 2.0 and kf["r0"]["max_err_deg"] == -10.0
    rows = [r for r in trickrec.rows(tr) if r["keyframe_name"] == "r0"]
    assert len(rows) == 15 and all(r["pred_roll_deg"] == 5.0 and r["roll_err_deg"] == -3.0 for r in rows)
    assert a["roll_error"]["max_deg"] == -3.0


def test_a_stopped_trick_s_landing_is_not_its_keyframes():
    """The TELEMETRY after a stop is the landing's, not the frames' at their times from the play (a slow landing
    runs past the last frames' times: they were not reached)."""
    recs, stop = scratch(8, "STOPPED", stop_tick=12)  # in r0 (from 10 ticks)
    tr = trickrec.trick_run(flight.parse_blocks(blocks(recs)))
    assert tr.stop_us == stop
    kf = {k["name"]: k for k in trickrec.analyze(tr)["keyframes"]}
    assert kf["in"]["reached"] and kf["r0"]["reached"] and not kf["back"]["reached"]
    assert all(r["keyframe"] is None and r["pred_nose_up_deg"] is None for r in trickrec.rows(tr)
               if r["since_play_s"] is not None and r["since_play_s"] > 12 * TEL_US / 1e6)


def test_an_old_recording_without_a_prediction():
    """A run of MARKs with neither the watch's readings nor POSE keys: the keyframes are numbered, nothing is predicted."""
    recs, _ = trick_records(name="wash_face", run_id=5, tip_at=None, end="STOPPED", path=False)
    s = flight.parse_blocks(blocks(recs))
    a = trickrec.analyze(trickrec.trick_run(s, s.run(5)))
    assert not a["has_prediction"]
    assert [k["name"] for k in a["keyframes"]][:2] == ["frame 0", "frame 1"]


def test_a_refused_trick():
    recs = [run_mark(T0, 9, P.RunKind.TRICK, P.RunEvent.BEGIN),
            mark(T0, "trick id=9 format=2 trick=rear_up stage=1 tid=5 crc=0 frames=12 speed=64 mirror=0 "
                     "battery_mv=7100 mode=IDLE by=remote"),
            mark(T0 + 5, "end reason=REFUSED elapsed_ms=0 expected_ticks=0 battery_mv=7100 mode=IDLE "
                         "why=battery 7100 mV (needs 7400)"),
            run_mark(T0 + 6, 9, P.RunKind.TRICK, P.RunEvent.END)] + [tel(T0 + i * TEL_US, i) for i in range(10)]
    s = flight.parse_blocks(blocks(recs))
    a = trickrec.analyze(trickrec.trick_run(s))
    assert not a["played"] and a["end"]["why"] == "battery 7100 mV (needs 7400)"
    text = trickrec.format_analysis(a)
    assert "REFUSED: battery 7100 mV (needs 7400)" in text and "not played" in text


def test_decode_rows_json_and_the_file(tmp_path, capsys):
    recs, _ = trick_records()
    meta = {"mind": "x", "mind_t0_ms": 1000}
    path = flight.write_file(tmp_path / "r.krec", meta, blocks(recs))
    assert recording.file_kind(path) == "krec"
    s = flight.load(path)
    rows = list(decode.rows(s))
    assert len(rows) == len(s.telemetry()) and rows[0]["uptime_s"] == pytest.approx(4.0)
    keyed = [r for r in rows if r["key"]]
    assert keyed and keyed[0]["key"].startswith("IR_KEY 0x000e")
    inrun = [r for r in rows if r["run"] == "trick 3"]
    assert inrun and any(r["pred_nose_up_deg"] is not None for r in inrun)
    assert any(r["event"] == "FELL" for r in rows)
    assert any(r["command"].startswith("TRICK_PLAY") for r in rows)
    js = list(decode.json_rows(s))
    types = {d["type"] for d in js}
    assert {"telemetry", "log", "key", "event", "command", "run"} <= types
    assert [d["t_s"] for d in js] == sorted(d["t_s"] for d in js)
    # the CLI, offline
    assert cli.main(["record", "decode", str(path), "--csv", str(tmp_path / "o.csv")]) == 0
    assert tuple(next(csv.reader(open(tmp_path / "o.csv")))) == decode.CSV_FIELDS
    assert cli.main(["record", "decode", str(path), "--log"]) == 0
    out = capsys.readouterr().out
    assert s.logs and all(x.text in out for x in s.logs)
    assert cli.main(["record", "decode", str(path), "--json", "--from", "3", "--to", "3.1"]) == 0
    lines = [json.loads(x) for x in capsys.readouterr().out.splitlines()]
    assert lines and all(3 <= d["t_s"] <= 3.1 + 1e-9 for d in lines)
    # kilo log trick / run on the file
    assert cli.main(["log", "trick", str(path), "--json"]) == 0
    assert json.loads(capsys.readouterr().out)["watch_stop"]["keyframe_name"] == "rise"
    assert cli.main(["log", "run", str(path), "--json"]) == 0
    assert json.loads(capsys.readouterr().out)["trick"] == "rear_up_2"
    assert cli.main(["log", "walk", str(path)]) == 1  # no walk in it


def test_joint_travel_decoded(tmp_path, capsys):
    """EVENT JOINT_TRAVEL (protocol 3.1): the joint and the cut in the rows, the JSON, the summary and the
    trick report; TELEMETRY.limited by name. The arg: joint id << 12 | the cut in quarter degrees, signed."""
    assert decode.joint_travel((11 << 12) | 22) == (11, 5.5)
    assert decode.joint_travel(-20458) == (11, 5.5)  # the same, as the int16 the frame carries
    assert decode.joint_travel((9 << 12) | (0x1000 - 35)) == (9, -8.75)
    assert decode.event_text(P.EventCode.JOINT_TRAVEL, (11 << 12) | 22) == "JOINT_TRAVEL(joint 11 +5.50 deg)"
    assert decode.event_text(P.EventCode.FELL, 1) == "FELL"
    arg = ((11 << 12) | 22) - 0x10000
    begin = T0 + 100_000
    recs = [run_mark(begin, 4, P.RunKind.TRICK, P.RunEvent.BEGIN),
            mark(begin, "trick id=4 format=2 trick=pop tid=9 crc=0 frames=3 speed=64 mirror=1 mind_build=1 "
                        "body_build=2 battery_mv=7900 mode=FALLEN by=other"),
            mark(begin + 10, "frames dur=11,16,18 hold=30,0,0 loop=0,0,0"),
            mark(begin + 20, "play speed=64")]
    for i in range(20):
        lim = int(P.LimitedFlags.LB) if 5 <= i < 15 else 0
        m = P.Telemetry(tick=100 + i, mode=int(P.Mode.STREAM), limited=lim, epoch=4,
                        flags=int(P.TelemetryFlags.SERVOS_POWERED))
        recs.append(frame(P.WalkRecord.RX, T0 + i * TEL_US, m, i))
    recs.append(event(T0 + 9 * TEL_US + 5, P.EventCode.JOINT_TRAVEL, arg))
    recs.append(mark(T0 + 19 * TEL_US + 10, "end reason=DONE elapsed_ms=300 expected_ticks=45 battery_mv=7900 "
                                            "mode=STREAM why="))
    recs.append(run_mark(T0 + 19 * TEL_US + 20, 4, P.RunKind.TRICK, P.RunEvent.END))
    path = flight.write_file(tmp_path / "t.krec", {"mind": "x", "mind_t0_ms": 1000}, blocks(recs))
    s = flight.load(path)
    rows = list(decode.rows(s))
    assert [r["limited"] for r in rows[4:7]] == ["-", "LB", "LB"] and rows[15]["limited"] == "-"
    assert [r["event"] for r in rows if r["event"]] == ["JOINT_TRAVEL(joint 11 +5.50 deg)"]
    ev = [d for d in decode.json_rows(s) if d["type"] == "event"]
    assert ev == [{"type": "event", "t_s": ev[0]["t_s"], "name": "JOINT_TRAVEL", "arg": arg, "joint": 11,
                   "cut_deg": 5.5}]
    assert decode.travel_events(s) == [{"t_s": ev[0]["t_s"], "joint": 11, "cut_deg": 5.5}]
    assert "1 JOINT_TRAVEL (a joint asked past the end of its servo's travel, stopped there): " in decode.summary(s)
    assert "joint 11 +5.50 deg" in decode.summary(s)
    a = trickrec.analyze(trickrec.trick_run(s))
    assert [x[1:] for x in a["travel_events"]] == [(11, 5.5)]
    assert "TRAVEL  " in trickrec.format_analysis(a) and "joint 11 asked +5.50 deg past the end of its servo's" \
        in trickrec.format_analysis(a)
    assert cli.main(["record", "decode", str(path)]) == 0
    assert "joint 11 +5.50 deg" in capsys.readouterr().out


def test_record_commands_need_host(capsys):
    for argv in (["runs", "--json"], ["record", "status", "--json"], ["bench", "sd", "--json"]):
        assert cli.main(argv) == 1
        assert [s["step"] for s in json.loads(capsys.readouterr().out)["steps"]] == ["NOT_FOUND"]
    assert cli.main(["metrics"]) == 1


# ---- the CLI against a fake mind -------------------------------------------------------

class RecMind(FakeMind):
    """A fake mind with a flight recorder: one walk-less trick run this boot
    (id 3), one run of boot 6 on the card, REC_*, METRICS, the bench."""

    def __init__(self, keys: list[bytes]) -> None:
        super().__init__(keys)
        recs, _ = trick_records()
        self.data = blocks(recs)
        self.fetches: list[Any] = []
        self.no_blocks = False
        self.history_from = 100  # the first history line's seq: 100 older lines dropped
        self.prev_log = b"1000 I Kilo mind, build 12345678\n2500 W remote B2: refused\n3000 M keys: total=1\n"

    def info(self, i: int) -> Any:
        if i == 0:
            return P.HostWalkInfo(found=1, kept=2, recording=0, capacity=64 << 20, used=len(self.data), id=3,
                                  start_ms=2000, duration_ms=12000, bytes=len(self.data), records=900,
                                  flags=int(P.WalkFlags.TRICK | P.WalkFlags.STREAMED),
                                  text=b"trick=rear_up_2 stage=2 end=FELL")
        return P.HostWalkInfo(found=1, kept=2, recording=0, capacity=64 << 20, used=len(self.data),
                              id=(6 << 20) | 2, start_ms=50000, duration_ms=9000, bytes=0, records=0,
                              flags=int(P.WalkFlags.TRICK | P.WalkFlags.SAVED | P.WalkFlags.EARLIER_BOOT
                                        | P.WalkFlags.ENDED_OK | P.WalkFlags.STREAMED),
                              text=b"trick=rear_up_3 stage=1 of=3 end=DONE")

    def _stream(self, c: socket.socket, wid: int, data: bytes, total: int) -> None:
        off = 0
        while off < len(data):
            chunk = data[off:off + P.HOST_WALK_CHUNK_MAX]
            self._send(c, P.HostWalkData(id=wid, offset=off, total=total, status=0, data=chunk), 0)
            off += len(chunk)
        self._send(c, P.HostWalkData(id=wid, offset=off, total=total, status=int(P.WalkDataStatus.END)), 0)

    def _handle(self, c: socket.socket, seq: int, m: Any) -> None:
        if isinstance(m, P.HostWalkList):
            order = [0, 3, (6 << 20) | 2]
            nxt = next((k for k, v in enumerate(order[1:]) if v > m.after), None)
            if nxt is None:
                self._send(c, P.HostWalkInfo(found=0, kept=2, capacity=64 << 20, used=len(self.data)), seq)
            else:
                self._send(c, self.info(nxt), seq)
        elif isinstance(m, P.HostWalkFetch):
            self._ok(c, seq, m)
            self._stream(c, m.id, self.data, 0 if m.id >> 20 else len(self.data))  # from the card: total unknown
        elif isinstance(m, P.HostRecStatusReq):
            self._send(c, P.HostRecStatus(clock_ms=900_000, boot=7, capacity=64 << 20, used=3 << 20,
                                          block_bytes=16384, blocks=192, first_seq=0, next_seq=191, oldest_ms=1000,
                                          records=50000, skipped=9000, runs=1, card_state=int(P.RecordCardState.IDLE),
                                          save_on=1, saved_seq=180, unsaved_bytes=180_000, card_bytes=5 << 20,
                                          card_files=9, card_boots=2, writes=300, write_max_us=42000), seq)
        elif isinstance(m, P.HostRecFetch):
            self.fetches.append(m)
            if m.what == P.RecFetchWhat.LOG:
                if m.boot != 6:
                    self._ok(c, seq, m, int(P.HostResultCode.BAD_ARG), b"no log for that boot")
                    return
                self._ok(c, seq, m)
                self._stream(c, 0, self.prev_log, 0)
                return
            if self.no_blocks:
                self._ok(c, seq, m, int(P.HostResultCode.BAD_ARG), b"nothing there")
                return
            self._ok(c, seq, m, 0, b"blocks 0..3")
            self._stream(c, 0, self.data, len(self.data))
        elif isinstance(m, P.HostMetricsReq):
            lines = [b"keys: total=4 acted=3 ignored=1 refused=0", b"tricks: started=1 FELL=1"]
            text = lines[m.index] if m.index < len(lines) else b""
            self._send(c, P.HostMetrics(index=m.index, count=len(lines), text=text), seq)
        elif isinstance(m, P.HostRecBench):
            if not self.controller:
                self._ok(c, seq, m, int(P.HostResultCode.NOT_CONTROLLER), b"take control first")
                return
            self._ok(c, seq, m)
            for size in (512, 4096):
                self._send(c, P.HostBenchResult(write_bytes=size, count=m.count, min_us=800, mean_us=1500,
                                                max_us=9000 if size == 512 else 150_000, sync_us=3000), 0)
            self._send(c, P.HostBenchResult(write_bytes=0, close_us=2000, remove_us=1500), 0)
        elif isinstance(m, (P.HostRecSave, P.HostRecDelete)):
            ok = self.controller
            self._ok(c, seq, m, 0 if ok else int(P.HostResultCode.NOT_CONTROLLER), b"ok" if ok else b"take control")
        elif isinstance(m, P.HostLogSub):
            self._ok(c, seq, m)
            n = 5 if m.tail == 255 else m.tail
            base = self.history_from if m.tail == 255 else 0
            for i in range(n):
                s_ = base + i + (2 if i >= 3 else 0)  # a gap of 2 after the third
                self._send(c, P.HostLogLine(seq=s_, t_ms=1000 * i, level=1, text=f"line {i}".encode()), i)
            self._send(c, P.HostLogLine(seq=0x80000000 | 7, t_ms=9000, level=1, text=b"link: status"), 9)
        else:
            super()._handle(c, seq, m)


@pytest.fixture
def rmind(host_key):
    m = RecMind([host_key.public])
    yield m
    m.close()


def test_cli_runs_list_and_fetch(rmind, tmp_path, capsys):
    assert cli.main(["--host", rmind.addr, "runs"]) == 0
    assert len(capsys.readouterr().out.splitlines()) == 2 + 2  # the counts, the columns, a row a run
    assert cli.main(["walks", "--host", rmind.addr, "--json"]) == 0
    js = json.loads(capsys.readouterr().out)
    assert js[0]["kind"] == "trick" and js[0]["trick"] == "rear_up_2" and js[1]["boot"] == 6
    assert (js[0]["boot"], js[0]["run"], js[0]["end"]) == (None, 3, "FELL") and (js[1]["run"], js[1]["saved"]) == (2, True)
    assert cli.main(["--host", rmind.addr, "runs", "--fetch", "last", "--out", str(tmp_path), "--json"]) == 0
    files = sorted(tmp_path.glob("run-b7-*s-trick-3.krec"))  # the name a whole fetch of boot 7 gives it
    assert len(files) == 1 and json.loads(capsys.readouterr().out) == {"files": [str(files[0])], "running": [], "failed": []}
    meta, data = flight.read_file(files[0])
    # what the data says, and that it is from the boot Kilo is in: nothing of the fetch (kilo.recordings)
    assert data == rmind.data and meta == {"boot": 7, "what": "blocks",
                                           "kind": "trick", "run": 3, "live": True}
    # an earlier boot's run (from the card: total 0)
    assert cli.main(["--host", rmind.addr, "runs", "--fetch", "b6:2", "--out", str(tmp_path), "-q"]) == 0
    # the fake sends run 3's blocks: run 2's marks are not in them, so no run-b6-... name (that is the whole
    # boot's layout, kilo.recordings): this computer's time names it
    assert sorted(tmp_path.glob("run-2*-trick-2.krec")) and not sorted(tmp_path.glob("run-b6-*"))
    assert cli.main(["--host", rmind.addr, "runs", "--delete", "6"]) == 0
    assert any(isinstance(m, P.HostRecDelete) and m.boot == 6 for m in rmind.got)
    assert cli.main(["--host", rmind.addr, "runs", "--delete", "all"]) == 0
    assert any(isinstance(m, P.HostRecDelete) and m.boot == 0xFFFFFFFF for m in rmind.got)


def test_cli_record_status_fetch_save(rmind, tmp_path, capsys):
    assert cli.main(["--host", rmind.addr, "record", "status"]) == 0
    assert capsys.readouterr().out
    assert cli.main(["--host", rmind.addr, "record", "fetch", "--last", "10m", "--out", str(tmp_path)]) == 0
    f = rmind.fetches[-1]
    assert (f.boot, f.from_ms, f.to_ms, f.what) == (0, 300_000, 0xFFFFFFFF, 0)
    got = sorted(tmp_path.glob("rec-*.krec"))
    assert got and [(r.id, r.kind) for r in flight.load(got[0]).runs] == [(3, "trick")]
    assert cli.main(["--host", rmind.addr, "record", "fetch", "--since", "20m", "--until", "5m",
                     "--out", str(tmp_path)]) == 0
    f = rmind.fetches[-1]
    assert (f.from_ms, f.to_ms) == (0, 600_000)  # 20 min ago is before the clock began: from 0
    assert cli.main(["--host", rmind.addr, "record", "fetch", "--boot", "6", "--out", str(tmp_path)]) == 0
    assert rmind.fetches[-1].boot == 6 and sorted(tmp_path.glob("rec-*-b6.krec"))
    assert cli.main(["--host", rmind.addr, "record", "save"]) == 0
    assert any(isinstance(m, P.HostRecSave) and m.mode == 2 for m in rmind.got)


def test_cli_bench_metrics_status(rmind, capsys):
    assert cli.main(["--host", rmind.addr, "bench", "sd", "--count", "8", "--json"]) == 0
    d = json.loads(capsys.readouterr().out)
    assert [m.count for m in rmind.got if isinstance(m, P.HostRecBench)] == [8]
    assert [(r["write_bytes"], r["count"], r["min_us"], r["mean_us"], r["max_us"], r["sync_us"]) for r in d["sizes"]] == [
        (512, 8, 800, 1500, 9000, 3000), (4096, 8, 800, 1500, 150_000, 3000)]
    assert (d["close_us"], d["remove_us"], d["error"]) == (2000, 1500, 0)
    assert d["slowest_us"] == 150_000 and d["limit_us"] == P.HOST_RECORD_SLOW_WRITE_MS * 1000 and d["over"]
    under = cli_record.bench_dict([P.HostBenchResult(write_bytes=512, max_us=9000, sync_us=3000), P.HostBenchResult(close_us=20_000)])
    assert under["slowest_us"] == 20_000 and not under["over"]  # (the close is a call like the others)
    # what a power cut now would lose, and the card's own part, from the one structure the words are made of
    assert cli.main(["--host", rmind.addr, "record", "status", "--json"]) == 0
    d = json.loads(capsys.readouterr().out)
    assert (d["unsaved_bytes"], d["saved_seq"], d["card_state"], d["write_max_us"]) == (180_000, 180, "IDLE", 42000)
    assert "loses 176 KB" in cli_record.recorder_line(d) and any("loses 176 KB" in x for x in cli_record.status_lines(d))
    assert cli.main(["--host", rmind.addr, "metrics"]) == 0
    assert capsys.readouterr().out.splitlines() == ["keys: total=4 acted=3 ignored=1 refused=0",
                                                    "tricks: started=1 FELL=1"]
    assert cli.main(["--host", rmind.addr, "status"]) == 0
    assert "tricks: started=1 FELL=1" in capsys.readouterr().out
    assert cli.main(["--host", rmind.addr, "status", "--json"]) == 0
    d = json.loads(capsys.readouterr().out)
    assert d["recorder"]["card_state"] == "IDLE" and len(d["metrics"]) == 2 and d["recorder"]["capacity"] == 64 << 20


def test_cli_log_history_dropped_gaps_save_previous(rmind, tmp_path, capsys, monkeypatch):
    assert cli.main(["log", "--host", rmind.addr, "--no-follow", "--save", str(tmp_path)]) == 0
    out = capsys.readouterr().out.splitlines()
    assert out[0] == "(the mind dropped 100 older lines; it keeps the last 4096)"
    assert any("2 lines lost here" in ln for ln in out) and out[-1].endswith("link: status")
    saved = sorted(tmp_path.glob("kilo-*.log"))
    assert len(saved) == 1 and saved[0].read_text().splitlines() == out
    # --lines N: no claim about dropped lines (the tail was asked short)
    assert cli.main(["log", "--host", rmind.addr, "-n", "2", "--no-follow"]) == 0
    assert not capsys.readouterr().out.startswith("(the mind dropped")
    # --previous: boot 7 runs now, so boot 6's log from the card, and what it recorded among the lines
    def previous(*more):
        rmind.fetches.clear()
        assert cli.main(["log", "--host", rmind.addr, "--previous", *more]) == 0
        return capsys.readouterr().out.splitlines()[1:], [(f.boot, f.what) for f in rmind.fetches]

    lines, whole = flight.of_log(rmind.prev_log.decode()), P.RecFetchWhat.BLOCKS
    got, fetched = previous()
    assert got == said.view(flight.parse_blocks(rmind.data), lines) and fetched == [(6, P.RecFetchWhat.LOG), (6, whole)]
    assert {ln.split()[1] for ln in got} == {"I", "W", "R"}
    # from warnings on: the lines alone, and no recording is fetched for it
    assert previous("--level", "warn") == (["     2.500 W remote B2: refused"], [(6, P.RecFetchWhat.LOG)])
    # the repository has this very boot: nothing more is fetched; another boot of the number is not taken for it
    monkeypatch.setattr(cli_host, "DEFAULT_DIR", tmp_path / "data")
    recordings.write_boot(tmp_path / "data", 6, rmind.data, rmind.prev_log)
    assert previous() == (got, [(6, P.RecFetchWhat.LOG)])
    recordings.log_file(tmp_path / "data", 6).write_text("1000 I another card's boot 6\n")
    assert previous()[1] == [(6, P.RecFetchWhat.LOG), (6, whole)]
    # no recording of it on the card: the lines alone
    rmind.no_blocks = True
    assert previous()[0] == said.view(None, lines)
    assert cli.main(["log", "--host", rmind.addr, "--previous", "4"]) == 1
    assert "no saved log for boot 4" in capsys.readouterr().err


def test_parse_duration_and_run_ids():
    from kilo.cli_record import parse_duration, parse_run_id

    assert parse_duration("10m") == 600 and parse_duration("90s") == 90 and parse_duration("2h") == 7200
    assert parse_duration("1.5") == 1.5
    with pytest.raises(ValueError):
        parse_duration("soon")
    assert parse_run_id("7") == 7 and parse_run_id("b6:3") == (6 << 20) | 3
