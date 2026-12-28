"""kilo.logs.battery: a play's dip from a flight recording, the halving rule, the spec's table."""

from __future__ import annotations

from pathlib import Path

import pytest

from kilo.logs import battery as B
from kilo.logs import flight, walkrec
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
from kilo.planner.model import GAITS
from kilo.tricks.skills import ENGINE_MOVE_VARIANTS, ENGINE_MOVES, ENGINE_SKILLS
from built import Tape

S = 1_000_000
LEARNED = kilo_spec.LEARNED


def _stream(boot: int = 5, seq0: bool = False) -> Tape:
    return Tape(0 if seq0 else 3, boot=boot)


def _tel(s: Tape, t0: float, t1: float, mv, no_battery: bool = False) -> None:
    """TELEMETRY every 40 ms from t0 to t1 (s), batt_mv = mv(t) (or the constant)."""
    t = t0
    while t < t1:
        v = mv(t) if callable(mv) else mv
        flags = int(P.TelemetryFlags.NO_BATTERY) if no_battery else 0
        s.frame(int(t * S), "rx", P.Telemetry(batt_mv=int(v), flags=flags))
        t += 0.04


def _play(s: Tape, run_id: int, name: str, t0: float, t1: float, played: bool = True,
          reason: str = "DONE", design: int | None = None) -> None:
    s.run(int(t0 * S), run_id, P.RunKind.TRICK, P.RunEvent.BEGIN)
    fields = {"id": str(run_id), "trick": name, "by": "remote"}
    if design is not None:
        fields["design"] = str(design)
    s.mark(int(t0 * S), "trick", fields)
    if played:
        s.mark(int(t0 * S) + 20_000, "play", {"speed": "64"})
    s.mark(int(t1 * S), "end", {"reason": reason, "why": ""})
    s.run(int(t1 * S), run_id, P.RunKind.TRICK, P.RunEvent.END)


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
    ps, skips = B.plays_of(s.stream(), "x.krec")
    assert not skips and len(ps) == 1
    p = ps[0]
    # the 20 s before 30 s: from 10 s on, 7900 (the 8000 before 10 s is older than 20 s)
    assert p.move == "hi" and p.boot == 5 and p.rested_mv == 7900
    assert p.low_mv == 7700 and p.dip_mv == 200 and abs(p.low_at_s - 1.0) < 0.05
    assert p.reason == "DONE" and not p.cut_by_next


def _battery(s: Tape, t: float, rested_mv: int, level: str = "OK") -> None:
    """The mind's BATTERY record at t (s): its pack at rest (before host.walk_format 22; PACK_STATE since)."""
    s.typed(int(t * S), int(P.WalkRecord.BATTERY),
            P.RecBattery(level=int(P.PackLevel[level]), rested_mv=rested_mv))


def test_the_pack_at_rest_is_the_mind_s_record_when_the_recording_has_one():
    """Pack: a recording with PACK_STATE (or BATTERY) records gives the pack at rest the mind held (the last record at
    or before the moment), not one recomputed from TELEMETRY; an older one is recomputed as the kernel did."""
    s = _stream()
    _tel(s, 0, 45, _sag)
    old = B.Pack.of(s.stream())
    assert not old.recorded and old.at(30 * S) == 7900
    _battery(s, 0.5, 8000)
    _battery(s, 25.0, 7850)
    rest = B.Pack.of(s.stream())
    assert rest.recorded and rest.at(0) is None and rest.at(10 * S) == 8000 and rest.at(30 * S) == 7850
    # USB power recorded: no pack at rest
    _battery(s, 40.0, 0, "USB")
    assert B.Pack.of(s.stream()).at(41 * S) is None


def _holder(s: Tape, t: float, holder: P.Activity) -> None:
    s.typed(int(t * S), int(P.WalkRecord.ACTIVITY), P.NowActivity(holder=int(holder)))


def test_maintenance_teaches_nothing_about_the_pack():
    """What the battery reads in maintenance is left out, reading by reading and at rest; the rest of the boot stays."""
    s = _stream()
    _tel(s, 0, 100, lambda t: 8400 if 30 <= t < 60 else 7900)
    _holder(s, 30, P.Activity.MAINTENANCE)
    _holder(s, 60, P.Activity.IDLE)
    x = s.stream()
    assert B.maintenance(x) == [(30 * S, 60 * S)]
    ts = [t for t, _ in B.readings(x)]
    assert ts[0] < 30 * S and ts[-1] > 60 * S and not any(30 * S <= t < 60 * S for t in ts)
    rest = B.Pack.of(x)
    assert rest.at(29 * S) == 7900 and rest.at(90 * S) == 7900
    assert rest.at(45 * S) is None and rest.at(65 * S) is None  # (its 20 s reach back into it)
    _holder(s, 90, P.Activity.MAINTENANCE)  # on to the recording's end
    assert B.maintenance(s.stream())[-1] == (90 * S, B.FOREVER)


def test_the_window_ends_post_s_after_the_end_or_at_the_next_move():
    s = _stream()
    # the reading falls until 40 s: only what falls within POST_S of the end counts
    _tel(s, 0, 50, lambda t: 8000 if t < 30 else 8000 - (t - 30) * 50)
    _play(s, 1, "hi", 30, 32)
    p = B.plays_of(s.stream())[0][0]
    assert p.low_mv == pytest.approx(8000 - (32 + B.POST_S - 30) * 50, abs=3)
    # the next move 1 s after the end cuts it
    s2 = _stream()
    _tel(s2, 0, 50, lambda t: 8000 if t < 30 else 8000 - (t - 30) * 50)
    _play(s2, 1, "hi", 30, 32)
    _play(s2, 2, "kick", 33, 35)
    ps = B.plays_of(s2.stream())[0]
    hi = next(p for p in ps if p.move == "hi")
    assert hi.cut_by_next and hi.low_mv == pytest.approx(8000 - 3 * 50, abs=3)
    # ...and an alive move as well
    s3 = _stream()
    _tel(s3, 0, 50, lambda t: 8000 if t < 30 else 8000 - (t - 30) * 50)
    _play(s3, 1, "hi", 30, 32)
    s3.mark(int(34 * S), "alive", {"trick": "alive_stand"})
    assert B.plays_of(s3.stream())[0][0].low_mv == pytest.approx(8000 - 4 * 50, abs=3)


def test_what_is_not_a_measurable_play():
    # refused before it played: nothing at all
    s = _stream()
    _tel(s, 0, 45, 7900)
    _play(s, 1, "hi", 30, 30, played=False, reason="REFUSED")
    assert B.plays_of(s.stream()) == ([], [])
    # less than 20 s before it in the recording (a run file's short pre-roll), not from the boot's start
    s = _stream()
    _tel(s, 25, 45, 7900)
    _play(s, 1, "hi", 30, 32)
    ps, skips = B.plays_of(s.stream())
    assert not ps and "less than 20 s" in skips[0].why
    # ...from the boot's start: what there is, as the kernel had it
    s = _stream(seq0=True)
    _tel(s, 1, 45, 7900)
    _play(s, 1, "hi", 8, 10)
    ps, skips = B.plays_of(s.stream())
    assert len(ps) == 1 and not skips
    # the recording ends before the window does
    s = _stream()
    _tel(s, 0, 33, 7900)
    _play(s, 1, "hi", 30, 32)
    ps, skips = B.plays_of(s.stream())
    assert not ps and "ends before" in skips[0].why
    # its end not in the recording
    s = _stream()
    _tel(s, 0, 45, 7900)
    s.run(30 * S, 1, P.RunKind.TRICK, P.RunEvent.BEGIN)
    s.mark(30 * S, "trick", {"id": "1", "trick": "hi"})
    ps, skips = B.plays_of(s.stream())
    assert not ps and "end is not" in skips[0].why
    # USB power: no reading counts
    s = _stream()
    _tel(s, 0, 45, 0, no_battery=True)
    _play(s, 1, "hi", 30, 32)
    ps, skips = B.plays_of(s.stream())
    assert not ps and skips


def _limit(limit: int, *dips: int, floor: int = 6000) -> int:
    """The limit of an entry after plays that dipped so much."""
    table = B.Table(floor, limit, 1, {})
    return B.apply(table, [_p("hi", 1, 10 + i, d) for i, d in enumerate(dips)], {"hi": 1})[0].moves["hi"].limit_mv


def test_the_halving_rule():
    assert _limit(7400, 200) == 6800 and _limit(6800, 200) == 6500
    assert _limit(6500, 201) == 6351  # rounded up
    # from the unrun limit, it converges on the floor plus the dip
    assert _limit(7400, *[250] * 30) == 6251  # a millivolt above it: rounded up, never under the rule


def _p(move: str, boot: int, t_s: float, dip: int, reason: str = "DONE", design: int = 1, reached: int = -1,
       load_frame: int = -1) -> B.Play:
    return B.Play(move, boot, int(t_s * S), int(t_s * S) + S, reason, 8000, 8000 - dip, 1.0, False, "f", design,
                  reached, load_frame)


D1 = {name: 1 for name in P.MOVE_DESIGNS}  # every move of design 1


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
    for reached, counts in ((3, 0), (11, 1)):
        s = _stream()
        _tel(s, 0, 45, 7900)
        _play(s, 1, "rear_up", 30, 32, reason="STOPPED")
        s.mark(int(32 * S), "watch", {"off_balance": 0, "reached": reached, "load": 143, "load_frame": 4})
        ps = B.plays_of(s.stream())[0]
        assert ps[0].reason == "STOPPED" and (ps[0].reached, ps[0].load_frame) == (reached, 4)
        assert len(B.apply(t, ps, D1)[0].moves) == counts


def test_how_far_an_older_recording_got_from_its_log():
    # before the watch mark carried them: the load line's frame and the landing's
    s = _stream()
    _tel(s, 0, 45, 7900)
    _play(s, 1, "rear_up", 30, 32, reason="STOPPED")
    s.mark(int(30 * S), "path", {"names": "look,crouch,settle,gather,rear,lower,stand"})
    s.log(int(30 * S) + 1000, 2, "trick rear_up: servo load: at most 1.43 kg cm (the rb "
          "shoulder, frame 4): MORE THAN A SERVO HOLDS; past 0.90 for 0.81 s")
    s.log(int(31 * S), 1, "trick rear_up: landing: from lower the planned way down, from lower")
    ps = B.plays_of(s.stream())[0]
    assert (ps[0].reached, ps[0].load_frame) == (5, 4) and ps[0].past_peak


def test_apply_in_time_order_per_move_once():
    t = B.Table(6000, 7400, 3, {})
    plays = [_p("hi", 4, 50, 300), _p("hi", 4, 10, 200), _p("rear_up", 5, 1, 400), _p("hi", 2, 99, 999),
             _p("alive_stand", 4, 20, 50)]
    new, applied, _ = B.apply(t, plays, D1)
    assert new.moves["hi"] == B.Entry(_limit(6800, 300), 2, 1, 4, 4, 50_000)
    assert new.moves["hi"].limit_mv == 6550 and new.moves["rear_up"].limit_mv == 6900
    assert "alive_stand" not in new.moves
    why = {(p.move, p.boot): w for p, lim, w in applied if lim is None}
    assert why[("hi", 2)].startswith("before the pack") and why[("alive_stand", 4)].startswith("not a move")
    # again over the same plays: nothing changes (each counted already)
    again, applied2, _ = B.apply(new, plays, D1)
    assert again == new and all(lim is None for _, lim, _ in applied2)
    # a later play adds to it
    more, _, _ = B.apply(new, plays + [_p("hi", 6, 1, 100)], D1)
    assert more.moves["hi"].plays == 3 and more.moves["hi"].limit_mv == _limit(6550, 100)


def test_an_entry_whose_recordings_are_here_is_worked_out_again():
    """A dip measured otherwise than when its play was counted: with the boots of the entry's first and last play
    given it is worked out from the first play on; with only a later boot given, the plays after it are added."""
    d = P.MOVE_DESIGNS["hi"]
    plays = [_p("hi", 4, 10, 200, design=d), _p("hi", 5, 50, 300, design=d)]
    right = B.apply(B.Table(6000, 7400, 3, {}), plays)[0]
    wrong = B.Table(6000, 7400, 3, {"hi": B.Entry(7111, 9, d, 4, 5, 50_000)}, 6000)
    assert B.apply(B.again(wrong, {4, 5}), plays)[0] == right != wrong
    assert B.again(wrong, {5, 6}) == wrong
    # one carried over from another card's count, or of an older design, is not this one's to work out
    carried = B.card_reset(wrong, 4)
    assert B.again(carried, {4, 5}) == carried
    older = B.Table(6000, 7400, 3, {"hi": B.Entry(7111, 9, d - 1, 4, 5, 50_000)}, 6000)
    assert B.again(older, {4, 5}) == older


def test_collect_counts_a_play_once_across_copies(tmp_path, monkeypatch):
    # a boot's whole recording, a copy of it in a folder, and a run file with a short pre-roll
    whole, run_file = _stream(), _stream()
    _tel(whole, 0, 45, _sag)
    _play(whole, 1, "hi", 30, 32)
    _tel(run_file, 28, 45, _sag)
    _play(run_file, 1, "hi", 30, 32)
    streams = {"rec-b5.krec": whole.stream(), "copy/rec-b5.krec": whole.stream(),
               "run-b5-30s-trick-1.krec": run_file.stream()}
    for name in streams:
        (tmp_path / name).parent.mkdir(parents=True, exist_ok=True)
        (tmp_path / name).write_bytes(b"")
    monkeypatch.setattr(flight, "load", lambda p: streams[str(Path(p).relative_to(tmp_path))])
    plays, skips, bad, newest, _ = B.collect([tmp_path])
    assert len(plays) == 1 and plays[0].dip_mv == 200 and not skips and not bad and newest == 5


def test_the_spec_table_round_trips():
    text = LEARNED.read_text()
    t = B.read_table(text)
    assert t.unrun_mv == P.BATTERY_EMPTY_MV and t.pack_floor_mv > 0
    assert t.since_boot == P.BATTERY_PACK_SINCE_BOOT
    assert {k: (e.limit_mv, e.plays, e.design) for k, e in t.moves.items()} == P.BATTERY_MOVES
    assert B.with_table(text, t) == text  # learned.toml holds the table exactly as the command writes it
    assert all(1 <= e.design <= P.MOVE_DESIGNS[k] for k, e in t.moves.items())
    t2 = B.Table(t.floor_mv, t.unrun_mv, t.since_boot,
                 {"hi": B.Entry(6700, 2, P.MOVE_DESIGNS["hi"], t.since_boot, t.since_boot + 1, 5)}, t.floor_mv)
    out = B.with_table(text, t2)
    assert B.read_table(out) == t2
    # a new pack: since_boot set, the table empty, the rest of learned.toml as it was
    t3 = B.Table(t.floor_mv, t.unrun_mv, 40, {}, t.floor_mv)
    out3 = B.with_table(out, t3)
    assert B.read_table(out3) == t3
    assert out3.replace(B.table_text(t3), "") == text.replace(B.table_text(t), "")


def test_every_move_asked_for_by_name_has_a_design():
    """The battery judges a move by its name when [designs] has it: every one the engine makes by name."""
    assert set(ENGINE_MOVES) | set(ENGINE_SKILLS) | set(GAITS) <= set(P.MOVE_DESIGNS)
    assert all(isinstance(d, int) and d >= 1 for d in P.MOVE_DESIGNS.values())


def test_the_engine_moves_count_under_the_name_they_are_asked_for():
    # the random mode's face wash plays as paw_wash_sit (its trick MARK), the gate judges it as wash_face
    s = _stream()
    _tel(s, 0, 60, 7900)
    _play(s, 1, "paw_wash_sit", 25, 27)
    _play(s, 2, "stretch_stand", 40, 42)
    ps = B.plays_of(s.stream())[0]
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
    ps = B.plays_of(s.stream())[0]
    assert [(p.move, p.design) for p in ps] == [("hi", 1), ("rear_up", 3)]


def test_only_plays_of_the_moves_design_count():
    d = dict(D1, rear_up=2)
    t = B.Table(6000, 7400, 1, {})
    plays = [_p("rear_up", 2, 10, 300, design=1), _p("rear_up", 2, 20, 200, design=2), _p("hi", 2, 30, 100)]
    new, applied, dropped = B.apply(t, plays, d)
    assert new.moves["rear_up"] == B.Entry(_limit(7400, 200), 1, 2, 2, 2, 20_000)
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
    assert new.moves["rear_up"] == B.Entry(_limit(7400, 300), 1, 2, 5, 5, 10_000)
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
    assert r.since_boot == 1 and r.moves["hi"] == B.Entry(6500, 2, 1, 0, 1, 0) and B.behind(r, 1) is None
    new, applied, _ = B.apply(r, [_p("hi", 1, 30, 100), _p("hi", 2, 5, 100)], D1)
    assert new.moves["hi"].plays == 4 and all(lim is not None for _, lim, _ in applied)
    out = B.with_table(LEARNED.read_text(), new)
    back = B.read_table(out)
    assert (back.since_boot, back.moves, back.pack_floor_mv) == (new.since_boot, new.moves, new.floor_mv)


def _args(tmp_path, files, **kw):
    import argparse

    learned = tmp_path / "learned.toml"
    if not learned.exists():
        learned.write_text(LEARNED.read_text())
    base = dict(learned=str(learned), files=files, new_pack=None, card_reset=None, json=False, write=True)
    base.update(kw)
    return argparse.Namespace(**base)


def test_write_is_refused_when_the_recordings_are_behind_the_table(tmp_path, monkeypatch, capsys):
    s = _stream(boot=2)
    _tel(s, 0, 45, _sag)
    _play(s, 1, "hi", 30, 32)
    (tmp_path / "rec-card-b2.krec").write_bytes(b"")
    monkeypatch.setattr(flight, "load", lambda p: s.stream())
    args = _args(tmp_path, [str(tmp_path / "rec-card-b2.krec")])
    text = LEARNED.read_text()
    t = B.read_table(text)
    behind = B.Table(t.floor_mv, t.unrun_mv, 30, {})
    Path(args.learned).write_text(B.with_table(text, behind))
    before = Path(args.learned).read_text()
    assert B.main(args) == 1
    assert Path(args.learned).read_text() == before
    err = capsys.readouterr().err
    assert "not written" in err and "--card-reset" in err
    # told the count started again: written, the play counted
    assert B.main(_args(tmp_path, args.files, card_reset=1)) == 0
    after = B.read_table(Path(args.learned).read_text())
    assert after.since_boot == 1 and after.moves["hi"].plays == 1 and after.moves["hi"].last_boot == 2
    # both at once: refused
    assert B.main(_args(tmp_path, args.files, card_reset=1, new_pack=1)) == 2


def test_what_each_state_draws_round_trips():
    """[battery.draw] is written as the spec holds it, a number for each of enum pack_load, limp the reference."""
    text = LEARNED.read_text()
    d = kilo_spec.load(text)["battery"]["draw"]
    was = B.Draw(d["boots"], d["seconds"], d["sag_mv"], d["sag_sd_mv"], 0.0, 0.0)
    assert B.with_draw(text, was) == text and len(was.sag_mv) == len(B.LOADS)
    assert was.sag_mv[P.PackLoad.LIMP] == 0
    other = B.Draw(3, [1] * 7, [5] * 7, [1] * 7, 0.0, 0.0)
    assert kilo_spec.load(B.with_draw(text, other))["battery"]["draw"]["sag_mv"] == [5] * 7


def test_a_steady_boot_says_what_standing_draws():
    """Limp, then standing, then limp: the reading falls through the board's filter by what standing draws."""
    s = _stream(seq0=True)
    s.frame(0, "tx", P.SetPosture(posture=int(P.Posture.STAND), transition_ticks=50))
    mv = 8000.0
    for k in range(2500):
        up = 750 <= k < 1750
        mv += ((8000 - 90 if up else 8000) - mv) * (1 - 2.718281828 ** (-0.04 / 1.55))
        s.frame(k * 40_000, "rx", P.Telemetry(batt_mv=round(mv), mode=int(P.Mode.IDLE if up else P.Mode.LIMP),
                                              flags=int(P.TelemetryFlags.SERVOS_POWERED) if up else 0))
    x = B.core.struct("kl_sag_sums")()
    B.core.lib().kl_sag_of(B.Pack.of(s.stream()).h, B.C.byref(x))
    d = B.Draw.of({1: x})
    assert d.sag_mv[P.PackLoad.STANDING] == pytest.approx(90, abs=2) and d.boots == 1 and d.sag_sd_mv == [0] * 7
