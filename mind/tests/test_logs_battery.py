"""kilo.logs.battery: a play's dip from a flight recording, the halving rule, the spec's table."""

from __future__ import annotations

from pathlib import Path

import pytest

from kilo.logs import battery as B
from kilo.logs import flight, walkrec
from kilo.protocol import kilo_protocol as P
from kilo.tricks.skills import ENGINE_MOVE_VARIANTS, ENGINE_MOVES

S = 1_000_000
SPEC = Path(__file__).resolve().parents[2] / "protocol" / "spec.toml"


def _stream(boot: int = 5, seq0: bool = False) -> flight.Stream:
    s = flight.Stream(meta={"boot": boot})
    s.blocks.append(flight.Block(0 if seq0 else 3, boot, 0, 100, 1, 0, 0, 0, 100))
    return s


def _tel(s: flight.Stream, t0: float, t1: float, mv, no_battery: bool = False) -> None:
    """TELEMETRY every 40 ms from t0 to t1 (s), batt_mv = mv(t) (or the constant)."""
    t = t0
    while t < t1:
        v = mv(t) if callable(mv) else mv
        flags = int(P.TelemetryFlags.NO_BATTERY) if no_battery else 0
        s.frames.append(walkrec.Frame(int(t * S), "rx", 0, 0, b"", P.Telemetry(batt_mv=int(v), flags=flags)))
        t += 0.04


def _play(s: flight.Stream, run_id: int, name: str, t0: float, t1: float, played: bool = True,
          reason: str = "DONE", design: int | None = None) -> None:
    s.run_marks.append((int(t0 * S), P.RunMark(run_id, P.RunKind.TRICK, P.RunEvent.BEGIN)))
    fields = {"id": str(run_id), "trick": name, "by": "remote"}
    if design is not None:
        fields["design"] = str(design)
    s.marks.append(walkrec.Mark(int(t0 * S), "trick", fields))
    if played:
        s.marks.append(walkrec.Mark(int(t0 * S) + 20_000, "play", {"speed": "64"}))
    s.marks.append(walkrec.Mark(int(t1 * S), "end", {"reason": reason, "why": ""}))
    s.run_marks.append((int(t1 * S), P.RunMark(run_id, P.RunKind.TRICK, P.RunEvent.END)))


def _sorted(s: flight.Stream) -> flight.Stream:
    s.frames.sort(key=lambda f: f.t_us)
    s.marks.sort(key=lambda m: m.t_us)
    s.run_marks.sort(key=lambda r: r[0])
    return s


def _sag(t: float) -> int:
    """8000 mV at rest, 7900 for 30 s before (walking), a dip to 7700 at 33 s (1 s after a play's end), back."""
    if t < 10:
        return 8000
    if t < 30:
        return 7900
    if t < 33:
        return int(7900 - (t - 30) / 3 * 200)
    return int(min(7950, 7700 + (t - 33) * 100))


def test_a_play_dip_is_the_highest_of_20s_before_less_the_lowest_after():
    s = _stream()
    _tel(s, 0, 45, _sag)
    _play(s, 1, "hi", 30, 32)
    ps, skips = B.plays_of(_sorted(s), "x.krec")
    assert not skips and len(ps) == 1
    p = ps[0]
    # the 20 s before 30 s: from 10 s on, 7900 (the 8000 before 10 s is older than 20 s)
    assert p.move == "hi" and p.boot == 5 and p.rested_mv == 7900
    assert p.low_mv == 7700 and p.dip_mv == 200 and abs(p.low_at_s - 1.0) < 0.05
    assert p.reason == "DONE" and not p.cut_by_next


def _battery(s: flight.Stream, t: float, rested_mv: int, level: str = "OK") -> None:
    """The mind's BATTERY record at t (s): its pack at rest (spec now_battery)."""
    s.typed.append(flight.Typed(int(t * S), int(P.WalkRecord.BATTERY),
                                P.NowBattery(level=int(P.PackLevel[level]), rested_mv=rested_mv), {}))


def test_the_pack_at_rest_is_the_mind_s_record_when_the_recording_has_one():
    """PackAtRest: a recording with BATTERY records gives the pack at rest the mind held (the last record at
    or before the moment), not one recomputed from TELEMETRY; an older one is recomputed as the kernel did."""
    s = _stream()
    _tel(s, 0, 45, _sag)
    old = B.PackAtRest(_sorted(s))
    assert not old.recorded and old.at(30 * S) == 7900 and old.covers(30 * S, False)
    _battery(s, 0.5, 8000)
    _battery(s, 25.0, 7850)
    rest = B.PackAtRest(s)
    assert rest.recorded and rest.at(0) is None and rest.at(10 * S) == 8000 and rest.at(30 * S) == 7850
    assert rest.covers(30 * S, False) and not rest.covers(0, True)
    # USB power recorded: no pack at rest
    _battery(s, 40.0, 0, "USB")
    assert B.PackAtRest(s).at(41 * S) is None


def test_the_window_ends_post_s_after_the_end_or_at_the_next_move():
    s = _stream()
    # the reading falls until 40 s: only what falls within POST_S of the end counts
    _tel(s, 0, 50, lambda t: 8000 if t < 30 else 8000 - (t - 30) * 50)
    _play(s, 1, "hi", 30, 32)
    p = B.plays_of(_sorted(s))[0][0]
    assert p.low_mv == pytest.approx(8000 - (32 + B.POST_S - 30) * 50, abs=3)
    # the next move 1 s after the end cuts it
    s2 = _stream()
    _tel(s2, 0, 50, lambda t: 8000 if t < 30 else 8000 - (t - 30) * 50)
    _play(s2, 1, "hi", 30, 32)
    _play(s2, 2, "kick", 33, 35)
    ps = B.plays_of(_sorted(s2))[0]
    hi = next(p for p in ps if p.move == "hi")
    assert hi.cut_by_next and hi.low_mv == pytest.approx(8000 - 3 * 50, abs=3)
    # ...and an alive move as well
    s3 = _stream()
    _tel(s3, 0, 50, lambda t: 8000 if t < 30 else 8000 - (t - 30) * 50)
    _play(s3, 1, "hi", 30, 32)
    s3.marks.append(walkrec.Mark(int(34 * S), "alive", {"trick": "alive_stand"}))
    assert B.plays_of(_sorted(s3))[0][0].low_mv == pytest.approx(8000 - 4 * 50, abs=3)


def test_what_is_not_a_measurable_play():
    # refused before it played: nothing at all
    s = _stream()
    _tel(s, 0, 45, 7900)
    _play(s, 1, "hi", 30, 30, played=False, reason="REFUSED")
    assert B.plays_of(_sorted(s)) == ([], [])
    # less than 20 s before it in the recording (a run file's short pre-roll), not from the boot's start
    s = _stream()
    _tel(s, 25, 45, 7900)
    _play(s, 1, "hi", 30, 32)
    ps, skips = B.plays_of(_sorted(s))
    assert not ps and "less than 20 s" in skips[0].why
    # ...from the boot's start: what there is, as the kernel had it
    s = _stream(seq0=True)
    _tel(s, 1, 45, 7900)
    _play(s, 1, "hi", 8, 10)
    ps, skips = B.plays_of(_sorted(s))
    assert len(ps) == 1 and not skips
    # the recording ends before the window does
    s = _stream()
    _tel(s, 0, 33, 7900)
    _play(s, 1, "hi", 30, 32)
    ps, skips = B.plays_of(_sorted(s))
    assert not ps and "ends before" in skips[0].why
    # its end not in the recording
    s = _stream()
    _tel(s, 0, 45, 7900)
    s.run_marks.append((30 * S, P.RunMark(1, P.RunKind.TRICK, P.RunEvent.BEGIN)))
    s.marks.append(walkrec.Mark(30 * S, "trick", {"id": "1", "trick": "hi"}))
    ps, skips = B.plays_of(_sorted(s))
    assert not ps and "end is not" in skips[0].why
    # USB power: no reading counts
    s = _stream()
    _tel(s, 0, 45, 0, no_battery=True)
    _play(s, 1, "hi", 30, 32)
    ps, skips = B.plays_of(_sorted(s))
    assert not ps and skips


def test_the_halving_rule():
    assert B.step(7400, 200, 6000) == 6800
    assert B.step(6800, 200, 6000) == 6500
    assert B.step(6500, 201, 6000) == 6351  # rounded up
    # from the unrun limit, it converges on the floor plus the dip
    lim = 7400
    for _ in range(30):
        lim = B.step(lim, 250, 6000)
    assert lim == 6251  # a millivolt above it: rounded up, never under the rule


def _p(move: str, boot: int, t_s: float, dip: int, reason: str = "DONE", design: int = 1, reached: int = -1,
       load_frame: int = -1) -> B.Play:
    return B.Play(move, boot, int(t_s * S), int(t_s * S) + S, reason, 8000, 8000 - dip, 1.0, False, "f", design,
                  reached, load_frame)


D1 = {name: 1 for name in B.GATED}  # every move of design 1


def test_a_play_counts_once_it_had_the_hardest_part():
    # a play that ran to its end counts; one that fell, was stopped or failed counts once it played past the
    # frame of the move's peak servo load (the hardest part: the dip is the whole move's), else not
    t = B.Table(6000, 7400, 1, {})
    plays = [_p("rear_up", 2, 10, 300, "FELL"), _p("rear_up", 2, 20, 200, "STOPPED", reached=3, load_frame=4),
             _p("hi", 2, 30, 100, "FAILED"), _p("hi", 2, 40, 150),
             _p("rear_up", 2, 50, 691, "STOPPED", reached=11, load_frame=4)]
    new, applied, _ = B.apply(t, plays, D1)
    assert list(new.moves) == ["hi", "rear_up"] and new.moves["hi"].plays == 1 and new.moves["hi"].limit_mv == 6775
    assert new.moves["rear_up"].plays == 1 and new.moves["rear_up"].limit_mv == 7046
    why = [w for _, lim, w in applied if lim is None]
    assert why == ["ended FELL how far it got is not recorded: less than the whole move",
                   "ended STOPPED before the frame of its peak load (reached 3, the peak in 4): less than the whole move",
                   "ended FAILED how far it got is not recorded: less than the whole move"]
    # the reason comes from the play's end mark, how far it got from the watch mark
    s = _stream()
    _tel(s, 0, 45, 7900)
    _play(s, 1, "rear_up", 30, 32, reason="STOPPED")
    s.marks.append(walkrec.Mark(int(32 * S), "watch", {"off_balance": "0", "reached": "3", "load": "143",
                                                        "load_frame": "4"}))
    ps = B.plays_of(_sorted(s))[0]
    assert ps[0].reason == "STOPPED" and (ps[0].reached, ps[0].load_frame) == (3, 4)
    assert B.apply(t, ps, D1)[0].moves == {}
    s.marks[-1].fields["reached"] = "11"
    ps = B.plays_of(_sorted(s))[0]
    assert B.apply(t, ps, D1)[0].moves["rear_up"].plays == 1


def test_how_far_an_older_recording_got_from_its_log():
    # before the watch mark carried them: the load line's frame and the landing's
    s = _stream()
    _tel(s, 0, 45, 7900)
    _play(s, 1, "rear_up", 30, 32, reason="STOPPED")
    s.marks.append(walkrec.Mark(int(30 * S), "path", {"names": "look,crouch,settle,gather,rear,lower,stand"}))
    s.logs.append(flight.LogRec(int(30 * S) + 1000, 2, "trick rear_up: servo load: at most 1.43 kg cm (the rb "
                                                       "shoulder, frame 4): MORE THAN A SERVO HOLDS; past 0.90 for 0.81 s"))
    s.logs.append(flight.LogRec(int(31 * S), 1, "trick rear_up: landing: from lower the planned way down, from lower"))
    ps = B.plays_of(_sorted(s))[0]
    assert (ps[0].reached, ps[0].load_frame) == (5, 4) and ps[0].past_peak


def test_apply_in_time_order_per_move_once():
    t = B.Table(6000, 7400, 3, {})
    plays = [_p("hi", 4, 50, 300), _p("hi", 4, 10, 200), _p("rear_up", 5, 1, 400), _p("hi", 2, 99, 999),
             _p("alive_stand", 4, 20, 50)]
    new, applied, _ = B.apply(t, plays, D1)
    assert new.moves["hi"] == B.Entry(B.step(6800, 300, 6000), 2, 1, 4, 4, 50_000)
    assert new.moves["hi"].limit_mv == 6550 and new.moves["rear_up"].limit_mv == 6900
    assert "alive_stand" not in new.moves
    why = {(p.move, p.boot): w for p, lim, w in applied if lim is None}
    assert why[("hi", 2)].startswith("before the pack") and why[("alive_stand", 4)].startswith("not a move")
    # again over the same plays: nothing changes (each counted already)
    again, applied2, _ = B.apply(new, plays, D1)
    assert again == new and all(lim is None for _, lim, _ in applied2)
    # a later play adds to it
    more, _, _ = B.apply(new, plays + [_p("hi", 6, 1, 100)], D1)
    assert more.moves["hi"].plays == 3 and more.moves["hi"].limit_mv == B.step(6550, 100, 6000)


def test_collect_counts_a_play_once_across_copies(tmp_path, monkeypatch):
    # a boot's whole recording, a copy of it in a folder, and a run file with a short pre-roll
    whole, run_file = _stream(), _stream()
    _tel(whole, 0, 45, _sag)
    _play(whole, 1, "hi", 30, 32)
    _tel(run_file, 28, 45, _sag)
    _play(run_file, 1, "hi", 30, 32)
    streams = {"rec-b5.krec": _sorted(whole), "copy/rec-b5.krec": whole, "run-b5-30s-trick-1.krec": _sorted(run_file)}
    for name in streams:
        (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / name).write_bytes(b"")
    monkeypatch.setattr(flight, "load", lambda p: streams[str(Path(p).relative_to(tmp_path))])
    plays, skips, bad, newest = B.collect([tmp_path])
    assert len(plays) == 1 and plays[0].dip_mv == 200 and not skips and not bad and newest == 5


def test_the_spec_table_round_trips():
    text = SPEC.read_text()
    t = B.read_table(text)
    assert t.unrun_mv == P.BATTERY_EMPTY_MV and t.pack_floor_mv > 0
    assert t.since_boot == P.BATTERY_PACK_SINCE_BOOT
    assert {k: (e.limit_mv, e.plays, e.design) for k, e in t.moves.items()} == P.BATTERY_MOVES
    assert B.with_table(text, t) == text  # the spec holds the table exactly as the command writes it
    assert set(t.moves) <= B.GATED
    assert all(1 <= e.design <= P.MOVE_DESIGNS[k] for k, e in t.moves.items())
    t2 = B.Table(t.floor_mv, t.unrun_mv, t.since_boot,
                 {"hi": B.Entry(6700, 2, P.MOVE_DESIGNS["hi"], t.since_boot, t.since_boot + 1, 5)}, t.floor_mv)
    out = B.with_table(text, t2)
    assert B.read_table(out) == t2
    # a new pack: since_boot set, the table empty, the rest of the spec as it was
    t3 = B.Table(t.floor_mv, t.unrun_mv, 40, {}, t.floor_mv)
    out3 = B.with_table(out, t3)
    assert B.read_table(out3) == t3
    assert out3.replace(B.table_text(t3), "") == text.replace(B.table_text(t), "")


def test_every_gated_move_has_a_design():
    """The spec's [designs] names every move the battery gate judges (the engine's own moves, the face wash,
    the pee and the stretch, among them): nothing else."""
    assert set(ENGINE_MOVES) <= B.GATED
    assert set(P.MOVE_DESIGNS) == B.GATED
    assert all(isinstance(d, int) and d >= 1 for d in P.MOVE_DESIGNS.values())


def test_the_engine_moves_count_under_the_name_they_are_asked_for():
    # the random mode's face wash plays as paw_wash_sit (its trick MARK), the gate judges it as wash_face
    s = _stream()
    _tel(s, 0, 60, 7900)
    _play(s, 1, "paw_wash_sit", 25, 27)
    _play(s, 2, "stretch_stand", 40, 42)
    ps = B.plays_of(_sorted(s))[0]
    assert [p.move for p in ps] == ["wash_face", "stretch"]
    new, applied, _ = B.apply(B.Table(6000, 7400, 1, {}), ps, D1)
    assert set(new.moves) == {"wash_face", "stretch"} and all(lim is not None for _, lim, _ in applied)
    # every variant name is one the kernel's engine sets (engine/paw.cpp, pee.cpp, stretch.cpp)
    engine = Path(__file__).resolve().parents[2] / "kernel" / "mind" / "engine"
    src = "".join((engine / f).read_text() for f in ("paw.cpp", "pee.cpp", "stretch.cpp"))
    for variant, asked in ENGINE_MOVE_VARIANTS.items():
        assert f'"{variant}"' in src and asked in ENGINE_MOVES


def test_the_play_carries_its_design():
    # the trick MARK's design=N; without the field, design 1
    s = _stream()
    _tel(s, 0, 60, 7900)
    _play(s, 1, "hi", 25, 27)
    _play(s, 2, "rear_up", 40, 42, design=3)
    ps = B.plays_of(_sorted(s))[0]
    assert [(p.move, p.design) for p in ps] == [("hi", 1), ("rear_up", 3)]


def test_only_plays_of_the_moves_design_count():
    d = dict(D1, rear_up=2)
    t = B.Table(6000, 7400, 1, {})
    plays = [_p("rear_up", 2, 10, 300, design=1), _p("rear_up", 2, 20, 200, design=2), _p("hi", 2, 30, 100)]
    new, applied, dropped = B.apply(t, plays, d)
    assert new.moves["rear_up"] == B.Entry(B.step(7400, 200, 6000), 1, 2, 2, 2, 20_000)
    assert new.moves["hi"].design == 1 and not dropped
    why = [w for p, lim, w in applied if lim is None]
    assert why == ["of design 1, the move is of design 2"]
    # a play of a design the tree does not have yet (a newer branch's) does not count either
    new2, applied2, _ = B.apply(t, [_p("hi", 2, 30, 100, design=2)], D1)
    assert new2.moves == {} and applied2[0][2] == "of design 2, the move is of design 1"


def test_an_entry_of_an_older_design_starts_again():
    # the rear-up's table entry is of design 1; the move is of design 2 now
    old = B.Entry(6600, 5, 1, 3, 9, 40_000)
    t = B.Table(6000, 7400, 3, {"rear_up": old, "hi": B.Entry(6500, 2, 1, 3, 4, 1000)})
    d = dict(D1, rear_up=2)
    # no play of the new design: the entry is dropped (the kernel treats the move as unrun already)
    new, applied, dropped = B.apply(t, [], d)
    assert "rear_up" not in new.moves and new.moves["hi"] == t.moves["hi"] and dropped == {"rear_up": old}
    # a play of the new design starts a fresh entry from the unrun limit, even one before the old entry's last
    new, applied, dropped = B.apply(t, [_p("rear_up", 5, 10, 300, design=2), _p("rear_up", 12, 1, 250, design=1)], d)
    assert new.moves["rear_up"] == B.Entry(B.step(7400, 300, 6000), 1, 2, 5, 5, 10_000)
    assert [w for _, lim, w in applied if lim is None] == ["of design 1, the move is of design 2"]
    assert dropped == {"rear_up": old}
    report = B.format_report(t, new, applied, [], [], dropped)
    assert "dropped" in report and "rear_up      design 1 (5 plays, limit 6600 mV), the move is of design" in report


def test_a_card_whose_count_started_again():
    t = B.Table(6000, 7400, 10, {"hi": B.Entry(6500, 2, 1, 10, 14, 1000)})
    assert t.last_boot == 14
    # the newest recording before the table's last boot: a card reset or older recordings
    assert B.behind(t, 14) is None and B.behind(t, 20) is None and B.behind(t, None) is None
    why = B.behind(t, 3)
    assert why is not None and "boot 3" in why and "boot 14" in why and "--card-reset" in why and "--new-pack" in why
    assert B.behind(B.Table(6000, 7400, 10, {}), 9) is not None  # before the pack's boot as well
    # --card-reset 1: the same pack on the new count, its plays from boot 1 on after every play in the table
    r = B.card_reset(t, 1)
    assert r.since_boot == 1 and r.moves["hi"] == B.Entry(6500, 2, 1, 1, 1, 0) and B.behind(r, 1) is None
    new, applied, _ = B.apply(r, [_p("hi", 1, 30, 100), _p("hi", 2, 5, 100)], D1)
    assert new.moves["hi"].plays == 4 and all(lim is not None for _, lim, _ in applied)
    out = B.with_table(SPEC.read_text(), new)
    back = B.read_table(out)
    assert (back.since_boot, back.moves, back.pack_floor_mv) == (new.since_boot, new.moves, new.floor_mv)


def _args(tmp_path, files, **kw):
    import argparse

    spec = tmp_path / "spec.toml"
    if not spec.exists():
        spec.write_text(SPEC.read_text())
    base = dict(spec=str(spec), files=files, new_pack=None, card_reset=None, json=False, write=True)
    base.update(kw)
    return argparse.Namespace(**base)


def test_write_is_refused_when_the_recordings_are_behind_the_table(tmp_path, monkeypatch, capsys):
    s = _stream(boot=2)
    _tel(s, 0, 45, _sag)
    _play(s, 1, "hi", 30, 32)
    (tmp_path / "rec-card-b2.krec").write_bytes(b"")
    monkeypatch.setattr(flight, "load", lambda p: _sorted(s))
    args = _args(tmp_path, [str(tmp_path / "rec-card-b2.krec")])
    text = SPEC.read_text()
    t = B.read_table(text)
    behind = B.Table(t.floor_mv, t.unrun_mv, 30, {})
    Path(args.spec).write_text(B.with_table(text, behind))
    before = Path(args.spec).read_text()
    assert B.main(args) == 1
    assert Path(args.spec).read_text() == before
    err = capsys.readouterr().err
    assert "not written" in err and "--card-reset" in err
    # told the count started again: written, the play counted
    assert B.main(_args(tmp_path, args.files, card_reset=1)) == 0
    after = B.read_table(Path(args.spec).read_text())
    assert after.since_boot == 1 and after.moves["hi"].plays == 1 and after.moves["hi"].last_boot == 2
    # both at once: refused
    assert B.main(_args(tmp_path, args.files, card_reset=1, new_pack=1)) == 2


def test_the_pack_under_a_phase_s_load_undoes_the_body_s_filter():
    # the body samples the pack 10 times a second through an IIR of alpha 1/16; TELEMETRY carries it 25 times
    # a second: the pack at 8000 mV, 7500 under a load from 2.0 to 2.6 s, 7800 from 2.6 to 3.2 s
    def raw(t):
        return 7500 if 2.0 <= t < 2.6 else 7800 if 2.6 <= t < 3.2 else 8000
    y, tel, n = 8000.0, [], 0
    for i in range(0, 1000):  # 4 ms steps
        t = i * 0.004
        if i % 25 == 0:  # a 10 Hz sample
            y += (raw(t) - y) / 16
        if i % 10 == 0:  # a 25 Hz TELEMETRY
            tel.append((int(t * S), round(y)))
    u = B._under_load(tel, int(2.0 * S), int(2.6 * S))
    assert abs(u["load_mv"] - 7500) <= 15 and u["mean_mv"] > 7800, u  # the reading lags; the load does not
    u = B._under_load(tel, int(2.6 * S), int(3.2 * S))
    assert abs(u["load_mv"] - 7800) <= 15, u


def test_the_recordings_in_data_give_the_spec_s_battery_table_and_bounds():
    """`kilo log battery --write data` on the repository's recordings leaves the spec as it is: the bounds, the
    floor and every move's limit come back exactly. A reader that sees a restart, a play or a dip that is not
    there (or misses one) changes them; the battery refresh after every fetch keeps the spec equal to data/."""
    from kilo.logs import lowpack

    data = Path(__file__).resolve().parents[2] / "data"
    if not any(data.glob("rec-card-b*.krec")):
        pytest.skip("no recordings in data/")
    text = SPEC.read_text()
    table = B.read_table(text)
    cell, floor_from, had = B.read_bounds(text)
    boots, _ = lowpack.of_paths([data])
    lowpack.attach_restarts(boots)
    bnd = lowpack.bounds(boots, had)
    floor_mv = lowpack.floor(cell, floor_from, bnd)
    assert floor_mv == table.floor_mv
    plays, _, _, newest = B.collect([data])
    assert B.behind(table, newest) is None
    new, _, _ = B.apply(B.refloor(table, floor_mv), plays)
    assert B.with_bounds(B.with_table(text, new), bnd, floor_mv) == text
