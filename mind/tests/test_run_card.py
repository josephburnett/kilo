"""The run card (kilo.logs.card, computed by kernel/host/core/run_card.cpp): on real boots in data/, that nothing
which mattered in them is missing from it and what it says is what the records say; on built recordings, each
count's edge; and that it always fits one screen. The numbers are checked, not the wording."""

from __future__ import annotations

from pathlib import Path

import pytest

import test_card
from built import MAGIC, Tape, blocks
from kilo.core import recording
from kilo.logs import card, flight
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
    assert f["t_us"] / 1e6 == pytest.approx(207.4, abs=0.05) and f["board"] and f["mind"]
    assert f["move"] == "rear_up" and f["lay"] == "ON_BACK"
    assert (f["up_by"], f["up_as"], f["tries"], f["over_left"]) == ("HIMSELF", "STANDING", 1, 0)
    assert f["up_us"] / 1e6 == pytest.approx(216.7, abs=0.1)
    (s,) = c["stops"]
    assert s["move"] == "rear_up" and s["move_us"] == f["move_us"]  # the second one
    assert (s["t_us"] - s["move_us"]) / 1e6 == pytest.approx(4.65, abs=0.01)
    assert s["off_deg"] == pytest.approx(-22.9, abs=0.05) and s["room_deg"] == pytest.approx(27.6, abs=0.05)
    (n,) = c["near"]
    assert n["move"] == "rear_up" and n["move_us"] < s["move_us"] and n["off_deg"] == pytest.approx(-10.5, abs=0.05)
    assert c["near_share"] < n["share"] < 1
    assert [(o["move"], round(o["load_kgcm"], 2)) for o in c["loads"]] == [("rear_up", 1.43)] * 2
    assert {card._joint(o["joint"]) for o in c["loads"]} == {"right hind shoulder"}
    (o,) = [o for o in c["observations"] if o["file"].startswith("b44-")]
    assert len(o["says"]) >= 2 and all(ok for _, ok in o["says"])


@pytest.mark.parametrize("boot", BOOTS)
def test_every_boot_fits_one_screen_and_no_board_fall_is_missing(boot):
    s = flight.load_boot(DATA / f"rec-card-b{boot}.krec")
    c = card.of_stream(s)
    lines = card.text(c).splitlines()
    assert len(lines) <= card.LINES and max(map(len, lines)) <= card.WIDTH
    felt = sum(f.type == P.MsgId.EVENT and f.direction == "rx" and f.msg.code == P.EventCode.FELL for f in s.frames)
    assert sum(f["board"] + f["more"] for f in c["falls"]) == felt
    # every section is there whatever it holds
    for title in ("battery", "falls", "stopped", "near misses", "refused", "overloads", "data health", "surprises",
                  "observations"):
        assert sum(ln.startswith(title) for ln in lines) == 1, title


def test_the_observations_are_held_against_the_recording():
    said = {o["file"]: o["says"] for o in of_boot(31)["observations"]}
    assert [ok for _, ok in said["b31-rear-up-stand-held.md"]] == [True, True]  # its play is there; he did not fall
    c = of_boot(31)
    c["falls"] = of_boot(44)["falls"]  # a recording with a fall in that play: the file's "did not fall over" is wrong
    c["falls"][0]["t_us"] = 33 * S
    (o,) = card.observations(c, [DATA / "observations" / "b31-rear-up-stand-held.md"])
    assert [ok for _, ok in o["says"]] == [True, False]
    c = of_boot(44)
    c["falls"] = []
    (o,) = card.observations(c, [DATA / "observations" / "b44-rear-up-fell.md"])
    assert not any(ok for _, ok in o["says"])


# ---- built recordings -----------------------------------------------------------------------------------

def _watched(ahead: float, count: int = 1, end: str = "DONE") -> Tape:
    """A play of 2 s, readings on the model, the watch seeing `ahead` deg coming of 20 of room in `count` of them."""
    t = Tape(boot=5)
    t.typed(10 * S, P.WalkRecord.PLAY_BEGIN, P.RecPlayBegin(run=1, by=int(P.PlayBy.REMOTE), battery_mv=8000), {"trick": "hi"})
    t.mark(10 * S, "play", {"speed": 64, "tick": 100})
    for i in range(50):
        t.frame(10 * S + i * 40_000, "rx", P.Telemetry(tick=100 + 2 * i, batt_mv=8000))
        t.typed(10 * S + i * 40_000 + 1, P.WalkRecord.WATCH, P.RecWatch(
            tick=100 + 2 * i, watch_ms=40 * i, flags=int(P.WatchFlags.WATCHED | P.WatchFlags.ROLL_MODELLED),
            ahead_roll=round(ahead * 16) if i < count else 0, room_roll=20 * 16, room_pitch=20 * 16))
    t.typed(12 * S, P.WalkRecord.PLAY_END, P.RecPlayEnd(run=1, reason=int(P.PlayEnd[end])), {"trick": "hi"})
    return t


def test_a_near_miss_is_a_large_share_of_the_room():
    assert not card.of_stream(_watched(15.5).stream())["near"]
    (n,) = card.of_stream(_watched(17, count=3).stream())["near"]
    assert n["share"] == pytest.approx(17 / 20) and n["count"] == 3 and n["move"] == "hi"


def test_a_stop_is_shown_at_the_reading_the_watch_stopped_it_on():
    """EXPECTED, JUDGED and VERDICT: losing him on the hind feet, inside the room."""
    t = Tape(boot=5)
    t.typed(10 * S, P.WalkRecord.PLAY_BEGIN, P.RecPlayBegin(run=1, by=int(P.PlayBy.REMOTE), battery_mv=8000), {"trick": "rear_up"})
    t.mark(10 * S, "play", {"speed": 64, "tick": 100})
    for i in range(5):
        at, tick = 10 * S + i * 40_000, 100 + 2 * i
        stop = i == 3
        t.frame(at, "rx", P.Telemetry(tick=tick, batt_mv=8000, roll=-i * 3 * 16))
        t.typed(at + 1, P.WalkRecord.EXPECTED, P.RecExpected(
            tick=tick, at_ms=40 * i, move=int(P.WatchMove.PLAY), frame=7, flags=int(P.ExpectedFlags.ROLL | P.ExpectedFlags.PITCH)))
        t.typed(at + 2, P.WalkRecord.JUDGED, P.RecJudged(
            tick=tick, action=int(P.WatchAction.STOP if stop else P.WatchAction.NONE), rule=int(P.WatchRule.LOSING if stop else 0),
            flags=int(P.JudgedFlags.WATCHED), ahead_roll=-i * 4 * 16, room_roll=27 * 16, room_pitch=27 * 16))
    t.typed(at + 3, P.WalkRecord.PLAY_STOP, P.RecPlayStop(run=1, cause=int(P.StopCause.WATCH)), {"trick": "rear_up", "why": "losing"})
    t.typed(at + 4, P.WalkRecord.VERDICT, P.RecVerdict(run=1, off_balance=1, has_worst=1, worst=-9 * 16, worst_tick=106,
                                                       worst_at_ms=120, worst_frame=7), {"trick": "rear_up"})
    t.typed(at + 5, P.WalkRecord.PLAY_END, P.RecPlayEnd(run=1, reason=int(P.PlayEnd.STOPPED)), {"trick": "rear_up"})
    c = card.of_stream(t.stream())
    (o,) = c["stops"]
    assert (o["frame"], o["off_deg"], o["ahead_deg"], o["room_deg"], o["worst_deg"]) == (7, -9, -12, 27, 9)
    assert c["plays_watched"] == 1 and not c["near"]


def test_zero_counts_say_what_they_were_looked_for_in():
    c = card.of_stream(_watched(0).stream())
    assert (c["falls"], c["stops"], c["near"], c["refused"], c["loads"]) == ([], [], [], [], [])
    assert c["plays"] == 1 and c["plays_watched"] == 1
    lines = card.text(c).splitlines()
    for title in ("falls", "stopped", "near misses", "refused", "overloads"):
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
    assert out.count("RUN CARD boot 4:") == 1 and "\nfalls        1\n" in out  # (the built play ends in one)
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
