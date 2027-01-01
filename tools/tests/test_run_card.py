"""The run card (kilo.logs.card, computed by kernel/host/core/run_card.cpp): on real boots in data/, that nothing
which mattered in them is missing from it and what it says is what the records say; on built recordings, each
count's edge; and that it always fits one screen. The numbers are checked, not the wording."""

from __future__ import annotations

from pathlib import Path

import pytest

import test_card
from built import MAGIC, Tape, blocks
from kilo.core import recording
from kilo.logs import card, flight, said
from kilo.protocol import kilo_protocol as P
from test_flight import T0, log, tel, trick_records

DATA = Path(__file__).resolve().parents[2] / "data"
S = 1_000_000
BOOTS = sorted(int(p.stem.removeprefix("rec-card-b")) for p in DATA.glob("rec-card-b*.krec"))


def of_boot(boot: int) -> dict:
    return card.of_stream(flight.load_boot(DATA / f"rec-card-b{boot}.krec"))


def health(c: dict, what: str) -> dict:
    (h,) = [h for h in c["health"] if h["what"] == what]
    return h


def test_boot_44_shows_its_fall_the_stop_the_near_miss_the_get_up_and_the_overload():
    c = of_boot(44)
    (f,) = c["falls"]
    assert f["t_us"] / 1e6 == pytest.approx(207.4, abs=0.05) and f["mind"]
    assert f["fells"] == 2 and len(c["fells"]) == 2  # one tumble, the reflex twice
    assert f["move"] == "rear_up" and f["lay"] == "ON_BACK"
    assert (f["up_by"], f["up_as"], f["tries"], f["over_left"]) == ("HIMSELF", "STANDING", 1, 0)
    assert f["up_us"] / 1e6 == pytest.approx(216.7, abs=0.1)
    (s,) = c["stops"]
    assert s["move"] == "rear_up" and s["move_us"] == f["move_us"]  # the second one
    assert (s["t_us"] - s["move_us"]) / 1e6 == pytest.approx(4.65, abs=0.01)
    assert s["off_deg"] == pytest.approx(-22.9, abs=0.05) and s["room_deg"] == pytest.approx(27.6, abs=0.05)
    assert s["rule"] == "ROOM" and s["share"] == pytest.approx(1.11, abs=0.01) and not s["todays"]
    (n,) = c["near"]  # (the "hi" leaned 8.6 deg past its way as well: on its way down, where LOSING does not look)
    assert n["move"] == "rear_up" and n["move_us"] < s["move_us"] and n["rule"] == "LOSING"
    assert n["share"] >= c["near_share"] and n["grown_deg"] >= n["grown_room_deg"] > 0
    assert n["todays"]  # that build's watch had no such rule
    # one share: the same moment has the same one in every list, and it is what the numbers beside it say
    (same,) = [o for o in c["surprises"] if o["t_us"] == s["t_us"]]
    assert same["share"] == s["share"]
    for o in c["stops"] + c["surprises"]:
        if o["rule"] in ("", "ROOM") and o["room_deg"]:
            assert o["share"] == pytest.approx(max(abs(o["off_deg"]), abs(o["ahead_deg"])) / o["room_deg"], abs=0.01)
    assert [(o["move"], round(o["load_kgcm"], 2)) for o in c["loads"]] == [("rear_up", 1.43)] * 2
    assert {card._joint(o["joint"]) for o in c["loads"]} == {"right hind shoulder"}
    (o,) = [o for o in c["observations"] if o["file"].startswith("b44-")]
    assert o["play"] == "202.3 s, rear_up"


@pytest.mark.parametrize("boot", BOOTS)
def test_every_boot_fits_one_screen_and_no_board_fall_is_missing(boot):
    s = flight.load_boot(DATA / f"rec-card-b{boot}.krec")
    c = card.of_stream(s)
    lines = card.text(c).splitlines()
    assert len(lines) <= card.LINES and max(map(len, lines)) <= card.WIDTH
    felt = sum(f.type == P.MsgId.EVENT and f.direction == "rx" and f.msg.code == P.EventCode.FELL for f in s.frames)
    assert len(c["fells"]) == sum(f["fells"] for f in c["falls"]) == felt
    line = next(ln for ln in lines if ln.startswith("falls"))
    assert not felt or f"{felt} FELL" in line
    # every section is there whatever it holds
    for title in ("battery", "falls", "stopped", "near misses", "refused", "overloads", "probes", "data health", "surprises",
                  "observations"):
        assert sum(ln.startswith(title) for ln in lines) == 1, title


def test_no_fall_loses_its_row_to_what_else_a_boot_has_to_say():
    """Boot 51 has more to say than one screen: both its falls are told whole, the knock and the one in the pee."""
    c = of_boot(51)
    text = card.text(c)
    falls = text[text.index("\nfalls"):text.index("\nstopped")]
    assert [f["move"] for f in c["falls"]] == ["alive_stand", "pee_sit"]
    assert all(f"{card._s(f['t_us'])}  {f['move']}" in falls for f in c["falls"])


def test_a_boot_with_many_fells_in_one_tumble_shows_each():
    c = of_boot(16)
    assert len(c["fells"]) == 10 and len(c["falls"]) == 1
    text = card.text(c).replace("\n", " ")
    assert all(card._s(f["t_us"]) in text for f in c["fells"])


def test_an_observation_is_named_not_judged():
    (o,) = [o for o in of_boot(31)["observations"] if o["file"] == "b31-rear-up-stand-held.md"]
    assert set(o) == {"file", "play"} and o["play"] == "26.9 s, rear_up"


def test_blocks_missing_from_a_recording_are_counted_and_every_none_says_so():
    """The boot's middle cut out: what fell in it is not known, and no line may read as if it were."""
    s = flight.load(DATA / "rec-card-b20.krec")
    data, n = s.rec.blocks_data, P.HOST_RECORD_BLOCK_BYTES
    at = [i for i in range(0, len(data)) if data.startswith(MAGIC, i)] if len(data) % n else list(range(0, len(data), n))
    whole = len(s.rec.blocks)
    lo, hi = at[whole // 3], at[whole // 3 + 7]
    c = card.of_stream(flight.parse_blocks(data[:lo] + data[hi:]))
    assert c["blocks_missing"] == 7 and c["blocks_read"] == whole - 7
    h = health(c, "blocks missing")
    assert (h["count"], h["of"]) == (7, whole)
    assert c["health"][0] is h or c["health"][0] == h  # first of all
    lines = card.text(c).splitlines()
    none = [ln for ln in lines if "none in " in ln]
    assert none and all("7 MISSING" in ln for ln in none) and any("7" in ln and "MISSING" in ln for ln in lines[:3])
    assert "MISSING" not in card.text(of_boot(20))


def test_a_partial_boot_says_so_and_up_to_when():
    s = _watched(0).stream()
    whole = card.of_stream(s)
    assert whole["partial_to_s"] is None and "PARTIAL" not in card.text(whole) and "so far" not in card.text(whole)
    for meta, to_s in (({"live": True, "to_s": 7.5}, 7.5), ({"live": True}, round(whole["last_us"] / 1e6, 1))):
        s.meta.update(meta)
        c = card.of_stream(s)
        assert c["partial_to_s"] == to_s
        lines = card.text(c).splitlines()
        assert len(lines) <= card.LINES and sum(f"up to {to_s:.1f} s" in ln for ln in lines[:3]) == 1
        none = [ln for ln in lines if "none in " in ln or ln.lstrip().startswith("so far 0 of")]
        assert len(none) >= 6 and all("so far" in ln for ln in none)
        s.meta.clear()


HIND = 0b1100  # on the hind feet (POSE support bits)


# ---- built recordings -----------------------------------------------------------------------------------

def _watched(ahead: float, count: int = 1, end: str = "DONE") -> Tape:
    """A play of 2 s, readings on the model, the watch seeing `ahead` deg coming of 20 of room in `count` of them."""
    t = Tape(boot=5)
    t.typed(10 * S, P.WalkRecord.PLAY_BEGIN, P.RecPlayBegin(run=1, by=int(P.PlayBy.REMOTE), battery_mv=8000), {"trick": "hi"})
    t.typed(10 * S, P.WalkRecord.PLAY_START, P.RecPlayStart(run=1, tick=100, speed=64))
    for i in range(50):
        t.frame(10 * S + i * 40_000, "rx", P.Telemetry(tick=100 + 2 * i, batt_mv=8000))
        t.typed(10 * S + i * 40_000 + 1, P.WalkRecord.WATCH, P.RecWatch(
            tick=100 + 2 * i, watch_ms=40 * i, flags=int(P.WatchFlags.WATCHED | P.WatchFlags.ROLL_MODELLED),
            ahead_roll=round(ahead * 16) if i < count else 0, room_roll=20 * 16, room_pitch=20 * 16))
    t.typed(12 * S, P.WalkRecord.PLAY_END, P.RecPlayEnd(run=1, reason=int(P.PlayEnd[end])), {"trick": "hi"})
    return t


def _judged(grown: list[float], off: float, lost: bool = False) -> Tape:
    """A play the watch let go on, his error grown by so many degrees at each reading while the board acted; lost: one RESIDUAL and the VERDICT
    name a reading that is not there."""
    t = Tape(boot=5)
    t.typed(9 * S, P.WalkRecord.START, P.RecStart(walk_format=P.HOST_WALK_FORMAT))  # (every block's first record)
    t.typed(10 * S, P.WalkRecord.PLAY_BEGIN, P.RecPlayBegin(run=1, by=int(P.PlayBy.REMOTE), battery_mv=8000), {"trick": "rear_up"})
    t.typed(10 * S, P.WalkRecord.PLAY_START, P.RecPlayStart(run=1, tick=100, speed=64))
    both = int(P.ExpectedFlags.ROLL | P.ExpectedFlags.PITCH)
    t.typed(10 * S, P.WalkRecord.PATH, P.RecPath(
        n=1, move=int(P.WatchMove.PLAY), flags=int(P.PathFlags.ROLL | P.PathFlags.PITCH | P.PathFlags.ROOMS)))
    t.typed(10 * S, P.WalkRecord.WAY, P.RecWay(support=HIND, stay_ms=5000))
    for i, g in enumerate(grown):
        at, tick = 10 * S + i * 40_000, 100 + 2 * i
        here = off if i else 0.0  # (his way starts where he was at the first)
        t.frame(at, "rx", P.Telemetry(tick=tick, batt_mv=8000, roll=round(here * 16), support=HIND))
        t.typed(at + 1, P.WalkRecord.EXPECTED, P.RecExpected(tick=tick, at_ms=40 * i, move=int(P.WatchMove.PLAY), frame=6, flags=both))
        t.typed(at + 2, P.WalkRecord.RESIDUAL, P.RecResidual(tick=tick, roll=round(here * 16), grown_roll=round(g * 16)))
        t.typed(at + 3, P.WalkRecord.JUDGED, P.RecJudged(tick=tick, flags=int(P.JudgedFlags.WATCHED), room_roll=60 * 16, room_pitch=60 * 16))
    if lost:
        t.typed(at + 4, P.WalkRecord.RESIDUAL, P.RecResidual(tick=9999))
    t.typed(at + 5, P.WalkRecord.VERDICT, P.RecVerdict(run=1, has_worst=1, worst=round(off * 16), worst_tick=9999 if lost else tick),
            {"trick": "rear_up"})
    t.typed(at + 6, P.WalkRecord.PLAY_END, P.RecPlayEnd(run=1, reason=int(P.PlayEnd.DONE)), {"trick": "rear_up"})
    return t


def test_a_near_miss_by_the_rule_that_he_is_losing_it():
    """Far inside the room, past the losing band, his error growing by most of what the rule allows: its own numbers."""
    c = card.of_stream(_judged([0], 0).stream())
    band, least = P.LOOP_WATCH_LOSING_BAND_DEG, P.LOOP_WATCH_LOSING_GROWN_DEG
    (n,) = card.of_stream(_judged([0, 0.5, 3 * least], 2 * band).stream())["near"]
    assert n["rule"] == "LOSING" and (n["grown_deg"], n["grown_room_deg"]) == (3 * least, least)
    assert n["share"] == pytest.approx(2) and n["room_deg"] == pytest.approx(band)
    for most, off in ((least, 2 * band), (3 * least, None)):  # either of the two short of the share: no near miss
        for share, near in ((c["near_share"] - 0.1, 0), (c["near_share"] + 0.1, 1)):
            t = _judged([0, 0, least * share if off else most], off or band * share)
            assert len(card.of_stream(t.stream())["near"]) == near, (share, off)


def test_a_record_that_names_a_reading_that_is_not_there_is_counted():
    named = "watch readings not found"
    assert health(card.of_stream(_judged([0, 0], 2).stream()), named)["count"] == 0
    assert health(card.of_stream(_judged([0, 0], 2, lost=True).stream()), named)["count"] == 2


def test_a_near_miss_is_a_large_share_of_the_room():
    assert not card.of_stream(_watched(15.5).stream())["near"]
    (n,) = card.of_stream(_watched(17, count=3).stream())["near"]
    assert n["share"] == pytest.approx(17 / 20) and n["count"] == 3 and n["move"] == "hi"


def test_a_stop_is_shown_at_the_reading_the_watch_stopped_it_on():
    """EXPECTED, JUDGED and VERDICT: losing him on the hind feet, inside the room."""
    t = Tape(boot=5)
    t.typed(10 * S, P.WalkRecord.PLAY_BEGIN, P.RecPlayBegin(run=1, by=int(P.PlayBy.REMOTE), battery_mv=8000), {"trick": "rear_up"})
    t.typed(10 * S, P.WalkRecord.PLAY_START, P.RecPlayStart(run=1, tick=100, speed=64))
    t.typed(10 * S, P.WalkRecord.PATH, P.RecPath(n=1, move=int(P.WatchMove.PLAY), flags=int(P.PathFlags.ROLL | P.PathFlags.PITCH | P.PathFlags.ROOMS)))
    t.typed(10 * S, P.WalkRecord.WAY, P.RecWay(support=HIND, stay_ms=5000))
    for i in range(5):
        at, tick = 10 * S + i * 40_000, 100 + 2 * i
        stop = i == 3
        t.frame(at, "rx", P.Telemetry(tick=tick, batt_mv=8000, roll=-i * 3 * 16, support=HIND))
        t.typed(at + 1, P.WalkRecord.EXPECTED, P.RecExpected(
            tick=tick, at_ms=40 * i, move=int(P.WatchMove.PLAY), frame=7, flags=int(P.ExpectedFlags.ROLL | P.ExpectedFlags.PITCH)))
        t.typed(at + 1, P.WalkRecord.RESIDUAL, P.RecResidual(tick=tick, roll=-i * 3 * 16, grown_roll=i * 16))
        t.typed(at + 2, P.WalkRecord.JUDGED, P.RecJudged(
            tick=tick, action=int(P.WatchAction.STOP if stop else P.WatchAction.NONE), rule=int(P.WatchRule.LOSING if stop else 0),
            flags=int(P.JudgedFlags.WATCHED), ahead_roll=-i * 4 * 16, room_roll=27 * 16, room_pitch=27 * 16))
    t.typed(at + 3, P.WalkRecord.PLAY_STOP, P.RecPlayStop(run=1, cause=int(P.StopCause.WATCH)), {"trick": "rear_up", "why": "losing"})
    t.typed(at + 4, P.WalkRecord.VERDICT, P.RecVerdict(run=1, off_balance=1, has_worst=1, worst=-9 * 16, worst_tick=106,
                                                       worst_at_ms=120, worst_frame=7), {"trick": "rear_up"})
    t.typed(at + 5, P.WalkRecord.PLAY_END, P.RecPlayEnd(run=1, reason=int(P.PlayEnd.STOPPED)), {"trick": "rear_up"})
    c = card.of_stream(t.stream())
    (o,) = c["stops"]
    assert (o["rule"], o["frame"], o["off_deg"], o["worst_deg"]) == ("LOSING", 7, -9, 9)
    assert o["room_deg"] == pytest.approx(P.LOOP_WATCH_LOSING_BAND_DEG)  # the rule's own band, not the room
    assert c["plays_watched"] == 1 and not c["near"]


def test_a_probe_is_shown_with_what_it_rested_on_and_how_it_ended():
    """A move a step past what his servos have been shown to hold: listed however light its load, apart from the
    overloads; one the evidence refused did not play, and is under the refused with that evidence."""
    t = Tape(boot=5)
    ends = ((1, "dig", P.LimitSays.PROBE, P.MoveCheck.NONE, P.PlayEnd.DONE), (2, "kick", P.LimitSays.HELD, P.MoveCheck.NONE, P.PlayEnd.DONE),
            (3, "high_five", P.LimitSays.UNTRIED, P.MoveCheck.UNTRIED, P.PlayEnd.REFUSED))
    for run, move, says, check, end in ends:
        t.typed(run * S, P.WalkRecord.PLAY_BEGIN, P.RecPlayBegin(run=run, play=run), {"trick": move})
        t.typed(run * S, P.WalkRecord.PLAY_START, P.RecPlayStart(run=run, tick=100, speed=64))
        t.typed(run * S + 1, P.WalkRecord.VERDICT, P.RecVerdict(
            run=run, refused=int(check), loaded=1, load=77, limit=int(says), limit_group=int(P.ServoGroup.FRONT_KNEE),
            limit_held=3, limit_gave=1, limit_level=60, limit_asks=118), {"trick": move})
        t.typed(run * S + 2, P.WalkRecord.PLAY_END, P.RecPlayEnd(run=run, reason=int(end)), {"trick": move})
    c = card.of_stream(t.stream())
    (o,), (r,) = c["probes"], c["refused"]
    assert not c["loads"] and (r["what"], r["check"]) == ("high_five", P.MoveCheck.UNTRIED)
    assert (o["move"], o["limit"], o["limit_group"], o["limit_held"], o["end"]) == (
        "dig", P.LimitSays.PROBE, P.ServoGroup.FRONT_KNEE, 3, "DONE")
    for x in (o, r):
        assert (x["limit_held"], x["limit_gave"]) == (3, 1)
        assert x["limit_kgcm"] == pytest.approx(0.6) and x["limit_s"] == pytest.approx(1.18)
    lines = card.text(c).splitlines()
    for move in ("dig", "high_five"):  # on the screen with its plays
        (ln,) = [ln for ln in lines if f"{move}:" in ln]
        assert "front knees" in ln


def test_zero_counts_say_what_they_were_looked_for_in():
    c = card.of_stream(_watched(0).stream())
    assert (c["falls"], c["stops"], c["near"], c["refused"], c["loads"], c["probes"]) == ([], [], [], [], [], [])
    assert c["plays"] == 1 and c["plays_watched"] == 1
    lines = card.text(c).splitlines()
    for title in ("falls", "stopped", "near misses", "refused", "overloads", "probes"):
        (ln,) = [ln for ln in lines if ln.startswith(title)]
        assert "none in boot 5 (0 of " in ln


def test_light_sleep_is_not_a_slow_loop():
    """Asleep, a pass waits 10 ms by design and a wake takes longer: only the seconds awake count."""
    t = Tape(boot=9)
    for k, longest in ((20, 1094), (31, 95859)):
        t.typed(k * S, P.WalkRecord.LOOP, P.RecLoop(passes=900, period_max=longest))
    t.typed(21 * S, P.WalkRecord.ACTIVITY, P.NowActivity(flags=int(P.ActivityFlags.ASLEEP)))
    for k in range(22, 30):
        t.typed(k * S, P.WalkRecord.LOOP, P.RecLoop(passes=99, period_max=30_000))
    t.typed(30 * S, P.WalkRecord.ACTIVITY, P.NowActivity())
    h = health(card.of_stream(t.stream()), "seconds with a loop pass over 20 ms")
    assert (h["count"], h["of"], h["worst_us"]) == (1, 2, 31 * S) and h["worst"] == pytest.approx(95.859)


def test_maintenance_is_shown_and_left_out():
    """A line with its spans; the battery's readings and the missing pictures of them do not count; the end of a hold
    is no request, a refusal is shown with its reason."""
    t = Tape(boot=9)
    held = lambda k, a, f=0: t.typed(k * S, P.WalkRecord.ACTIVITY, P.NowActivity(holder=int(a), flags=int(f)))  # noqa: E731
    for k in range(20, 60):
        t.frame(k * S, "rx", P.Telemetry(tick=50 * k & 0xFFFF, batt_mv=8400 if 30 <= k < 50 else 7600))
        if not 30 <= k < 50:
            t.typed(k * S + 1, P.WalkRecord.FRAME, P.RecFrame(seq=k))
    held(30, P.Activity.MAINTENANCE)
    held(34, P.Activity.MAINTENANCE, P.ActivityFlags.LIMP)
    held(50, P.Activity.IDLE)
    t.typed(31 * S, P.WalkRecord.REQUEST, P.RecRequest(what=int(P.RequestWhat.RELEASE), accepted=1), {"name": "walk"})
    t.typed(35 * S, P.WalkRecord.REQUEST, P.RecRequest(asker=int(P.RequestAsker.GUARD), what=int(P.RequestWhat.POSTURE),
                                                       reason=int(P.KeyReason.MAINTENANCE)), {"name": "sit"})
    c = card.of_stream(t.stream())
    assert [(m["begin_us"], m["end_us"]) for m in c["maintenance"]] == [(30 * S, 50 * S)]
    assert (c["battery_first_mv"], c["battery_low_mv"], c["battery_last_mv"]) == (7600, 7600, 7600)
    assert health(c, "camera frames missed")["count"] == 0
    (r,) = c["refused"]
    assert c["requests"] == 1 and (r["key"], r["what"], r["reason"]) == ("GUARD", "sit", "MAINTENANCE")
    assert any(ln.startswith("maintenance") and "30.00 s to 50.00 s" in ln for ln in card.text(c).splitlines())
    (up,) = c["not_limp"]
    assert (up["begin_us"], up["end_us"], up["stopped"], up["reason"]) == (30 * S, 34 * S, 0, "NONE")


def test_maintenance_he_was_not_limp_in():
    """A7 on the way down: his servos stay on to the end, and the card says who left them so."""
    t = Tape(boot=9)
    t.typed(30 * S, P.WalkRecord.ACTIVITY, P.NowActivity(holder=int(P.Activity.MAINTENANCE)))
    t.typed(31 * S, P.WalkRecord.KEY, P.RecKey(arg=0xA2, outcome=int(P.KeyOutcome.DONE)), {"grid": "A7", "label": "sleep"})
    t.typed(31 * S, P.WalkRecord.WANT, P.NowWant(step=int(P.WantStep.CLEARED), reason=int(P.KeyReason.STOPPED)))
    (up,) = card.of_stream(t.stream())["not_limp"]
    assert (up["begin_us"], up["end_us"], up["stopped"]) == (30 * S, recording.NO_TIME, 1)


def test_a_replaced_key_is_not_refused():
    t = Tape(boot=9)
    for k, (key, how) in enumerate((("A2", P.KeyOutcome.REPLACED), ("B2", P.KeyOutcome.REFUSED), ("C2", P.KeyOutcome.DONE))):
        t.typed((30 + k) * S, P.WalkRecord.KEY, P.RecKey(arg=0x10 + k, outcome=int(how)), {"grid": key, "label": "a trick"})
    c = card.of_stream(t.stream())
    assert c["replaced"] == 1 and [r["key"] for r in c["refused"]] == ["B2"]


def test_the_times_are_the_logs_when_it_is_there(tmp_path):
    rec = flight.write_file(tmp_path / "rec-card-b3.krec", {"boot": 3}, blocks([log(T0, "a line"), tel(T0, 1)], boot=3))
    assert not card.of_stream(flight.load_boot(rec))["log_clock"]
    (tmp_path / "kilo-card-b3.log").write_text(f"{T0 // 1000 - 770} I a line\n")
    s = flight.load_boot(rec)
    assert s.mind_t0_ms == 770 and card.of_stream(s)["log_clock"]


def test_a_fetch_prints_the_card_of_each_new_boot(tmp_path, capsys):
    sd = test_card.make_card(tmp_path)
    (sd / "kilorec").mkdir()
    records, _ = trick_records(run_id=3)
    (sd / "kilorec" / "b000004-s00000000.krc").write_bytes(blocks(records, boot=4, open_last=False))
    fetch = lambda: test_card.kcard(str(sd), "--force-dir", "--fetch", "--out", str(tmp_path / "logs"))  # noqa: E731
    assert fetch() == 0
    out = capsys.readouterr().out
    assert out.count("RUN CARD boot 4:") == 1 and "\nfalls        1 FELL" in out  # (the built play ends in one)
    assert fetch() == 0
    assert "RUN CARD" not in capsys.readouterr().out, "not again for a boot already there"
    assert MAGIC in (tmp_path / "logs" / "rec-card-b4.krec").read_bytes()


def test_the_readers_streams_by_name():
    s = _watched(17).stream()
    t, v = s.stream("WATCH.ahead_roll")
    assert len(t) == 50 and v[0] == 17 and v[1] == 0
    t, v = s.stream("BATTERY_MV")
    assert t[0] == 10 * S and set(v) == {8000}
    with pytest.raises((KeyError, ValueError)):
        s.stream("NO_SUCH")
    assert recording.joint_travel((11 << 12) | 22) == (11, 5.5)


def samples(tick, gyro_x=0, n=2):
    """What the board sends of a tick's motion samples."""
    return P.ImuRaw(tick=tick, taken=n, samples=[P.ImuSample(gyro_x=gyro_x if k == n - 1 else 0) for k in range(n)])


def test_the_motion_samples_missing_and_clipped():
    """Every sample due by the rate the board was asked for; none is due before it is asked, across a restart of the
    board, or at another rate than an old mind's."""
    def card_of(ticks, div, clipped=(), restart=None):
        t = Tape(boot=9)
        t.frame(S, "tx", P.SetStream(telem_div=2, joints_div=50, imu_raw_div=div))
        for k in ticks:
            x = 32767 if k in clipped else 100
            t.frame(2 * S + 20_000 * k, "rx", samples(k if restart is None or k < restart else k - restart, x))
        c = card.of_stream(t.stream())
        return health(c, "motion samples missed"), health(c, "motion samples clipped")

    missed, clipped = card_of(range(100), 1)
    assert (missed["count"], missed["of"], clipped["count"], clipped["of"]) == (0, 100, 0, 200)
    missed, clipped = card_of([k for k in range(100) if k not in (40, 41, 70)], 1, clipped=(5, 6))
    assert (missed["count"], missed["of"], clipped["count"]) == (3, 100, 2)
    assert missed["at_us"][:missed["n_at"]] == [2 * S + 20_000 * 42, 2 * S + 20_000 * 71]
    assert card_of(range(0, 1000, 50), 50)[0]["count"] == 0  # (once a second, as older minds asked)
    assert card_of([k for k in range(100) if k != 50], 1, restart=51)[0]["count"] == 0
    missed, _ = card_of([], 1)
    assert missed["of"] == 0  # (nothing heard of the board at all: other counts say so)


@pytest.mark.parametrize("came, missed", [(0, 97), (30, 68), (100, 0)])
def test_motion_samples_that_never_come_or_stop_are_counted(came, missed):
    """Asked for at every tick, TELEMETRY goes on, and no sample comes, or none after the first 30: what the board's
    ticks say was due and is not there is the count. All of them there: none, with the last still on its way."""
    t = Tape(boot=9)
    t.typed(0, P.WalkRecord.START, P.RecStart(walk_format=P.HOST_WALK_FORMAT))
    t.frame(S, "tx", P.SetStream(telem_div=2, joints_div=50, imu_raw_div=1))
    for k in range(100):
        at = 2 * S + 20_000 * k
        if k % 2 == 0:
            t.frame(at, "rx", P.Telemetry(tick=(65500 + k) & 0xFFFF))  # (the board's tick comes round)
        if k < came:
            t.frame(at + 1, "rx", samples((65500 + k) & 0xFFFF))
    t.typed(4 * S, P.WalkRecord.BOARD_ASK, P.RecBoardAsk(msg=int(P.MsgId.SET_STREAM), answered=1, status=int(P.AckStatus.BAD_ARG)))
    c = card.of_stream(t.stream())
    h = health(c, "motion samples missed")
    # from the tick after the first heard (after the last sample) to the one before the last heard
    assert (h["count"], h["of"], bool(h["detail"])) == (missed, came + missed, came == 0)
    asked = health(c, "board requests not granted")
    assert asked["count"] == 1 and "SET_STREAM BAD_ARG" in asked["detail"]


def test_samples_lost_while_the_loop_stood_still_are_counted():
    """The Pi hears nothing for 2.2 s, then the first of what the board sent, late, then what it sends now: the ticks
    between are the board's own, and it did not start again."""
    t = Tape(boot=9)
    t.frame(S, "tx", P.SetStream(telem_div=2, joints_div=50, imu_raw_div=1))
    for k in [*range(50), *range(150, 160), *range(250, 300)]:
        at = 2 * S + 20_000 * k if k < 50 or k >= 250 else 2 * S + 20_000 * 249 + k  # (150..159: held in the line till then)
        t.frame(at, "rx", P.Telemetry(tick=1000 + k))
        t.frame(at + 1, "rx", samples(1000 + k))
    h = health(card.of_stream(t.stream()), "motion samples missed")
    assert (h["count"], h["of"]) == (190, 300)


def test_a_tick_without_a_fresh_sample_is_told():
    """The board says when the sensor had none for it; a board from before protocol 3.8 sent the last one again and did not."""
    for old in (False, True):
        t = Tape(boot=9)
        t.frame(S, "tx", P.SetStream(telem_div=2, joints_div=50, imu_raw_div=1))
        for k in range(100):
            t.frame(2 * S + 20_000 * k, "rx", P.OldImuRaw(tick=k) if old else samples(k, n=0 if k in (30, 31) else 2))
        c = card.of_stream(t.stream())
        none, missed, full = (health(c, w) for w in ("ticks without a fresh motion sample", "motion samples missed", "motion samples clipped"))
        assert (none["count"], none["of"], missed["count"], missed["of"], full["of"]) == ((0, 0, 0, 100, 100) if old else (2, 100, 0, 100, 196))


def test_a_restart_of_the_board_owes_no_samples_until_they_are_asked_again():
    t = Tape(boot=9)
    ask = P.SetStream(telem_div=2, joints_div=50, imu_raw_div=1)
    t.frame(S, "tx", ask)
    for k in range(400):  # it starts again at 4 s, is asked again 0.6 s on, and sends them from then
        tick = 5000 + k if k < 100 else k - 100
        t.frame(2 * S + 20_000 * k, "rx", P.Telemetry(tick=tick))
        if k < 100 or k >= 131:
            t.frame(2 * S + 20_000 * k + 1, "rx", samples(tick))
    t.frame(2 * S + 20_000 * 130, "tx", ask)
    h = health(card.of_stream(t.stream()), "motion samples missed")
    assert (h["count"], h["of"]) == (0, 369)


def test_frames_the_board_left_out_are_counted():
    """An EVENT for each second that had some, its arg how many of them."""
    t = Tape(boot=9)
    for k in range(100):
        t.frame(2 * S + 40_000 * k, "rx", P.Telemetry(tick=2 * k))
    what = "frames the board dropped"
    assert (health(card.of_stream(t.stream()), what)["count"], health(card.of_stream(t.stream()), what)["of"]) == (0, 100)
    for at, n in ((3, 2), (5, 1)):
        t.frame(at * S + 1, "rx", P.Event(code=P.EventCode.TX_DROPPED, arg=n))
    h = health(card.of_stream(t.stream()), what)
    assert (h["count"], h["of"], h["at_us"][:h["n_at"]]) == (3, 102, [3 * S + 1, 5 * S + 1])
    s = flight.load_boot(DATA / "rec-card-b45.krec")
    h = health(card.of_stream(s), what)
    assert h["count"] == sum(f.msg.arg for f in s.frames if f.type == P.MsgId.EVENT and f.msg.code == P.EventCode.TX_DROPPED)
    assert h["of"] == sum(f.direction == "rx" for f in s.frames)


def test_a_refusal_says_what_it_needed_or_why_the_move_was_not_made():
    """PACK_REFUSAL beside the REQUEST refused for BATTERY: the pack's reading and the move's; MADE beside one for MODEL."""
    t = Tape(boot=9)
    for at, reason in ((3, P.KeyReason.BATTERY), (60, P.KeyReason.MODEL)):
        if reason == P.KeyReason.BATTERY:
            t.typed(at * S, P.WalkRecord.PACK_REFUSAL, P.RecPackRefusal(mv=6300, at_rest=1, need_mv=6700, plays=2), {"move": "hi"})
        else:
            t.typed(at * S, P.WalkRecord.MADE, P.RecMade(id=5, ready=0, why_not=int(P.NotMade.DROPS), misses=31),
                    {"trick": "rear_up", "why": "a fall", "where": "rise"})
        t.typed(at * S + 1, P.WalkRecord.REQUEST, P.RecRequest(
            asker=int(P.RequestAsker.IDLE), what=int(P.RequestWhat.PLAY), accepted=0, reason=int(reason)), {"name": "hi"})
    assert [(r["reason"], r["pack_mv"], r["need_mv"], r["not_made"], r["where"], r["made_value"])
            for r in card.of_stream(t.stream())["refused"]] == [("BATTERY", 6300, 6700, "", "", 0), ("MODEL", 0, 0, "DROPS", "rise", 31)]


def test_a_core_of_sights_that_failed_is_counted_and_said():
    """CORE_FAULT (host.walk_format 37): which core, what it was, in which stage; an older recording has no such count."""
    for fmt in (36, 37):
        t = Tape(boot=5)
        t.typed(0, P.WalkRecord.START, P.RecStart(walk_format=fmt))
        if fmt == 37:
            t.typed(9 * S, P.WalkRecord.CORE_FAULT, P.RecCoreFault(core=3, kind=int(P.CoreFaultKind.DATA), stage=int(P.Stage.WHERE_NOW), pc=0x8124, at=0xDEAD0000))
        c = card.of_stream(t.stream())
        rows = [h for h in c["health"] if h["what"] == "cores of sight that failed"]
        assert [(h["count"], h["of"], h["at_us"][0], h["detail"]) for h in rows] == ([] if fmt == 36 else [(1, 2, 9 * S, "3 data in WHERE_NOW at 0x8124")])
        assert fmt == 36 or ("cores of sight that failed: 1 of 2" in card.text(c) and "FAILED" in (said.line(*said.rows(t.stream())[-1][1:]) or ""))


def test_what_sights_cores_draw_is_read_off_the_pack():
    """The pack against the model (PACK_RESIDUAL) with the points and the map worked on and without, under one load; nothing where
    either is not there."""
    for both in (True, False):
        t = Tape(boot=5)
        t.typed(0, P.WalkRecord.START, P.RecStart(walk_format=P.HOST_WALK_FORMAT))
        for i in range(1, 41):
            at, on = i * S, i <= 20 or not both
            if on:
                t.typed(at - 40_000, P.WalkRecord.TIMING, P.RecTiming(stage=int(P.Stage.FOLLOW), result=int(P.StageResult.RAN), seq=i, took_us=9000))
            load = P.PackLoad.LIMP if i % 10 else P.PackLoad.MOVE
            t.typed(at, P.WalkRecord.PACK_EXPECTED, P.RecPackExpected(tick=i, load=int(load), open_mv=8000, mv=8000))
            t.typed(at + 1, P.WalkRecord.PACK_RESIDUAL, P.RecPackResidual(tick=i, off_mv=-500 if load == P.PackLoad.MOVE else -35 if on else 5))
        c = card.of_stream(t.stream())
        got = (c["power_on_mv"], c["power_off_mv"], c["power_on"], c["power_off"])
        assert got == ((-35, 5, 18, 18) if both else (0, 0, 0, 0)) and ("sight's draw" in card.text(c)) == both
        assert not both or (c["power_load"] == P.PackLoad.LIMP and "-40 mV" in card.text(c))


def test_a_board_that_is_not_his_minds_is_counted():
    """START says what of the spec the mind and its board must have alike, each HELLO what the board has; a recording from
    before START said it has no such count."""
    what = "boards not built from his mind's spec"
    for own, count in ((0, None), (77, 1)):
        t = Tape(boot=5)
        t.typed(0, P.WalkRecord.START, P.RecStart(walk_format=P.HOST_WALK_FORMAT, board_spec=own))
        for at, spec in ((1, 78), (30, 77)):  # (flashed between the two)
            t.frame(at * S, "rx", P.Hello(proto_major=P.PROTO_MAJOR, proto_minor=P.PROTO_MINOR, board_spec=spec))
        c = card.of_stream(t.stream())
        rows = [h for h in c["health"] if h["what"] == what]
        assert [(h["count"], h["of"]) for h in rows] == ([] if count is None else [(count, 2)])


def test_a_start_whose_attitude_was_never_confirmed_is_counted():
    """SETTLED (host.walk_format 29): of the starts of the motion sensor, those the time ran out for; an older recording
    has no such count, never one of zero."""
    H, what = P.SettledHow, "attitudes never confirmed"
    for fmt in (28, 29):
        t = Tape(boot=5)
        t.typed(0, P.WalkRecord.START, P.RecStart(walk_format=fmt))
        for at, how, off in ((1, H.WAITS, 0), (4, H.AGREED, 9), (50, H.WAITS, 0), (60, H.TAKEN, -7 * 256), (90, H.PROVEN, -7 * 256)):
            t.typed(at * S, P.WalkRecord.SETTLED, P.RecSettled(how=int(how), waited_ms=10_000, compared=250, failed=240, off_roll=off))
        c = card.of_stream(t.stream())
        if fmt == 28:
            assert what not in {h["what"] for h in c["health"]}
            continue
        h = health(c, what)
        assert (h["count"], h["of"], h["worst"], h["at_us"][0]) == (1, 2, 7, 60 * S)
        assert "240 of 250" in h["detail"] and "confirmed" in h["detail"]
        assert " deg" in next(x for x in card.text(c).splitlines() if what in x)


def test_a_motion_sensor_that_failed_is_counted():
    """SETTLED FAULT: how often, and whether it was started again; and a wait nobody saw the end of counts as never confirmed
    only when nothing confirmed it later."""
    H = P.SettledHow

    def card_of(*hows: tuple[int, P.SettledHow]) -> dict[str, Any]:
        t = Tape(boot=5)
        t.typed(0, P.WalkRecord.START, P.RecStart(walk_format=31))
        for at, how in hows:
            t.typed(at * S, P.WalkRecord.SETTLED, P.RecSettled(how=int(how)))
        return card.of_stream(t.stream())

    c = card_of((1, H.UNSEEN), (2, H.PROVEN), (60, H.FAULT), (75, H.WAITS), (79, H.AGREED))
    f, n = health(c, "gyro faults"), health(c, "attitudes never confirmed")
    assert (f["count"], f["of"], f["at_us"][0], n["count"], n["of"]) == (1, 2, 60 * S, 0, 2) and "15.0 s" in f["detail"]
    c = card_of((1, H.FAULT))
    f = health(c, "gyro faults")
    assert (f["count"], f["of"]) == (1, 1) and "not started again" in f["detail"]
    c = card_of((1, H.WAITS), (9, H.UNSEEN))
    assert (health(c, "attitudes never confirmed")["count"], health(c, "gyro faults")["of"]) == (1, 1)


def test_a_way_down_without_the_motion_sensor_is_held_to_its_time():
    """From SETTLED FAULT to the end of the first move since, which lays him down; not when he was held up meanwhile."""
    least, most = P.LOOP_READERS_SENSOR_DOWN_S

    def down(took_s: float, held: bool = False) -> tuple[int, int, float]:
        t = Tape(boot=5)
        t.typed(0, P.WalkRecord.START, P.RecStart(walk_format=31))
        t.typed(60 * S, P.WalkRecord.SETTLED, P.RecSettled(how=int(P.SettledHow.FAULT)))
        if held:
            t.typed(60 * S + 1, P.WalkRecord.REQUEST, P.RecRequest(asker=int(P.RequestAsker.MIND), what=int(P.RequestWhat.POSTURE), accepted=0), {"name": "rest"})
        for at, kind, r in ((200_000, P.WalkRecord.PLAY_BEGIN, P.RecPlayBegin(run=1)), (300_000, P.WalkRecord.PLAY_START, P.RecPlayStart(run=1)),
                            (round(took_s * S), P.WalkRecord.PLAY_END, P.RecPlayEnd(run=1, reason=int(P.PlayEnd.DONE)))):
            t.typed(60 * S + at, kind, r, {"trick": "be_resting"})
        h = health(card.of_stream(t.stream()), "blind ways down out of their time")
        return h["count"], h["of"], h["worst"]

    assert down(3.0) == (0, 1, pytest.approx(3000))
    assert down(most + 0.1)[:2] == (1, 1) and down(least - 0.1)[:2] == (1, 1)
    assert down(60.0, held=True)[:2] == (0, 0)


def test_a_silence_of_the_minds_is_counted_with_its_length():
    W, what = P.SilenceWhy, "silences past the board's wait"
    for fmt in (30, 31):
        t = Tape(boot=5)
        t.typed(0, P.WalkRecord.START, P.RecStart(walk_format=fmt))
        t.typed(20 * S, P.WalkRecord.SILENCE, P.RecSilence(why=int(W.PASS), ms=572, part_ms=571), {"part": "the posture intent"})
        t.typed(90 * S, P.WalkRecord.SILENCE, P.RecSilence(why=int(W.UPDATE), ms=3320, part_ms=48), {"part": ""})
        c = card.of_stream(t.stream())
        if fmt == 30:
            assert what not in {h["what"] for h in c["health"]}
            continue
        h = health(c, what)
        assert (h["count"], h["worst"], h["at_us"][:2]) == (2, 3320, [20 * S, 90 * S])
        assert "1 update" in h["detail"] and "1 pass in the posture intent" in h["detail"]


def test_a_battery_reading_far_off_the_model_is_counted():
    """PACK_RESIDUAL past [loops.card] pack_off_mv: how many, the furthest, and what drew then; not what was read in
    maintenance."""
    s = Tape(boot=9)
    off = P.LOOP_CARD_PACK_OFF_MV
    for t, load, mv in ((1, P.PackLoad.LIMP, 10), (2, P.PackLoad.WALKING, -off), (3, P.PackLoad.WALKING, 1 - off),
                        (4, P.PackLoad.STANDING, off + 60), (7, P.PackLoad.LIMP, 900)):
        s.typed(t * 1_000_000, P.WalkRecord.PACK_EXPECTED, P.RecPackExpected(tick=t, load=int(load), open_mv=8000, mv=7900))
        s.typed(t * 1_000_000, P.WalkRecord.PACK_RESIDUAL, P.RecPackResidual(tick=t, off_mv=mv))
        if t == 4:
            s.typed(6_000_000, P.WalkRecord.ACTIVITY, P.NowActivity(holder=int(P.Activity.MAINTENANCE)))
    h = next(h for h in card.of_stream(s.stream())["health"] if h["what"] == "battery readings off the model")
    assert (h["count"], h["of"], h["worst"], h["n_at"]) == (2, 4, off + 60, 2)
    assert h["detail"] == "1 standing, 1 walking"


def test_what_did_not_get_onto_the_card_is_counted_where_it_is_recorded():
    """CARD (host.walk_format 22): BEHIND said each minute is one time; an older recording has no such count at all,
    never one of zero."""
    counts = {"times the saving fell behind": 2, "card calls that failed": 1, "card calls too slow": 1,
              "blocks lost before they were saved": 7, "flash results not on the card": 1}
    for fmt in (21, 22):
        t = Tape(boot=5)
        t.typed(0, P.WalkRecord.START, P.RecStart(walk_format=fmt))
        for at, event, more in ((40, "BEHIND", {"why": int(P.CardWhy.CALLS_FAIL)}), (100, "BEHIND", {}), (130, "SAVING_AGAIN", {}),
                                (200, "BEHIND", {}), (210, "BLOCKS_LOST", {"first": 3, "count": 7}), (220, "CALL_SLOW", {"took": 240}),
                                (5, "RESULT_LOST", {}), (20, "CALL_FAILED", {"count": 1})):
            t.typed(at * S, P.WalkRecord.CARD, P.RecCard(event=int(P.CardEvent[event]), **more), {"what": "writing blocks"})
        c = card.of_stream(t.stream())
        got = {h["what"]: h["count"] for h in c["health"] if h["what"] in counts}
        assert got == (counts if fmt == 22 else {})
        if fmt == 22:
            assert health(c, "card calls too slow")["worst"] == 240
            assert "calls_fail" not in health(c, "card calls too slow")["detail"].lower()


def test_a_start_that_ended_at_the_map_is_counted():
    """CARD MAP_NEXT is on the card before the map's file is touched: a recording with no MAP_FILE after it is of a start
    that got no further; one with it is a start as any; a recording without MAP_NEXT has no such count. A boot whose
    estimator's core stopped before the file came says no MAP_FILE either (nobody took the file): CORE_FAULT of that core
    says how it went, and it is not counted; a fault of sight's other core says nothing of the map."""
    for said, count in ((None, None), ((), 1), (("LOADED",), 0), (("LOAD_FAILED",), 0), ((3,), 0), ((2,), 1)):
        t = Tape(boot=5)
        t.typed(0, P.WalkRecord.START, P.RecStart(walk_format=P.HOST_WALK_FORMAT))
        for core in (c for c in said or () if isinstance(c, int)):  # (its core stopped before the card was read)
            t.typed(1 * S, P.WalkRecord.CORE_FAULT, P.RecCoreFault(core=core, kind=int(P.CoreFaultKind.DATA), stage=255))
        if said is not None:
            t.typed(2 * S, P.WalkRecord.CARD, P.RecCard(event=int(P.CardEvent.MAP_NEXT)), {"what": "kilomap/map.kmap"})
        for event in (e for e in said or () if isinstance(e, str)):
            t.typed(3 * S, P.WalkRecord.MAP_FILE, P.RecMapFile(event=int(P.MapFileEvent[event]), bytes=37150))
        rows = [h for h in card.of_stream(t.stream())["health"] if h["what"] == "starts that ended at the map's file"]
        assert [(h["count"], h["of"]) for h in rows] == ([] if count is None else [(count, 1)])


def test_the_card_says_why_a_flash_was_refused():
    t = Tape(boot=5)
    t.typed(3 * S, P.WalkRecord.FLASH, P.RecFlash(by=int(P.FlashBy.CARD), outcome=int(P.FlashOutcome.REFUSED),
                                                 error=int(P.FlashError.BATTERY)), {"why": "6.4 V"})
    c = card.of_stream(t.stream())
    assert (c["flash"], c["flash_error"], c["flash_why"]) == ("REFUSED", "BATTERY", "6.4 V")


def test_a_rise_that_did_not_come_says_how_far_short_it_was():
    """A stop by NOT_UP: his nose against where the frame has it, by the rule's own band. The frame leads 60 deg nose up
    off four feet; he stays 5 deg up."""
    t = Tape(boot=5)
    t.typed(9 * S, P.WalkRecord.START, P.RecStart(walk_format=P.HOST_WALK_FORMAT))
    t.typed(10 * S, P.WalkRecord.PLAY_BEGIN, P.RecPlayBegin(run=1, by=int(P.PlayBy.REMOTE), battery_mv=8000), {"trick": "rear_up"})
    t.typed(10 * S, P.WalkRecord.PLAY_START, P.RecPlayStart(run=1, tick=100, speed=64))
    t.typed(10 * S, P.WalkRecord.PATH, P.RecPath(n=2, move=int(P.WatchMove.PLAY), flags=int(P.PathFlags.ROLL | P.PathFlags.PITCH | P.PathFlags.ROOMS)))
    t.typed(10 * S, P.WalkRecord.WAY, P.RecWay(i=0, support=0b1111, way_ms=100, stay_ms=100))
    t.typed(10 * S, P.WalkRecord.WAY, P.RecWay(i=1, frame=1, support=HIND, from_ms=200, way_ms=400, stay_ms=5000, pitch=-60 * 16))
    for i in range(40):
        at, tick, ms = 10 * S + i * 40_000, 100 + 2 * i, 40 * i
        stop = i == 39
        want = 0 if ms < 200 else -60 * min(1.0, (ms - 200) / 400)
        t.frame(at, "rx", P.Telemetry(tick=tick, batt_mv=8000, pitch=-5 * 16, support=HIND))
        t.typed(at + 1, P.WalkRecord.EXPECTED, P.RecExpected(
            tick=tick, at_ms=ms, move=int(P.WatchMove.PLAY), frame=int(ms >= 200), pitch=round(want * 16),
            flags=int(P.ExpectedFlags.ROLL | P.ExpectedFlags.PITCH)))
        t.typed(at + 2, P.WalkRecord.RESIDUAL, P.RecResidual(tick=tick, pitch=round((-5 - want) * 16)))
        t.typed(at + 3, P.WalkRecord.JUDGED, P.RecJudged(
            tick=tick, action=int(P.WatchAction.STOP if stop else P.WatchAction.NONE), rule=int(P.WatchRule.NOT_UP if stop else 0),
            axis=1, flags=int(P.JudgedFlags.WATCHED), room_roll=70 * 16, room_pitch=70 * 16))
    t.typed(at + 4, P.WalkRecord.PLAY_STOP, P.RecPlayStop(run=1, cause=int(P.StopCause.WATCH)), {"trick": "rear_up", "why": "not up"})
    t.typed(at + 5, P.WalkRecord.PLAY_END, P.RecPlayEnd(run=1, reason=int(P.PlayEnd.STOPPED)), {"trick": "rear_up"})
    (o,) = card.of_stream(t.stream())["stops"]
    assert o["rule"] == "NOT_UP" and not o["roll_axis"] and o["off_deg"] == pytest.approx(-55, abs=0.1)
    assert o["room_deg"] == pytest.approx(P.LOOP_WATCH_NOT_UP_DEG) and o["share"] > 1
