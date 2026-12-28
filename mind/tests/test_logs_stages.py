"""A recording run through the mind's stages again (kilo.logs.stages, kernel/host/core/replay.h). That what he recorded
comes out the same is the kernel's own test (test_record, test_vision, check_sight.py); here: his recordings."""

from pathlib import Path

import pytest

from kilo.core import recording
from kilo.logs import card, flight, pictures, stages, states
from kilo.protocol import kilo_protocol as P
from built import Tape

BOOT = Path(__file__).resolve().parents[2] / "data" / "rec-card-b45.krec"


@pytest.fixture(scope="module")
def data() -> bytes:
    return flight.read_file(BOOT)[1]


def test_every_reading_goes_through(data):
    r = stages.report(data)
    assert r["readings"] == len(flight.parse_blocks(data).telemetry())
    assert r["records"]["POSTURE"] and r["records"]["PACK_STATE"] and r["moved"] == 0  # (the pictures are not here)
    # most of what he recorded is what today's numbers make of it, whatever has been tuned since
    assert len(r["unlike"]) <= 0.2 * sum(r["records"].values())


def test_other_numbers_give_other_beliefs(data):
    r = stages.report(data, {"loops.battery.rested_window_s": 1})
    assert any(u["record"] == "PACK_STATE" for u in r["unlike"])
    with pytest.raises(ValueError, match="loops.battery.no_such"):
        stages.report(data, {"loops.battery.no_such": 1})


def test_how_still_he_is_is_the_minds_word(data):
    """Each reading by itself: held under both bounds' rates, by the model's numbers."""
    tel = flight.parse_blocks(data).telemetry()
    says = [(bool(r.still_level), bool(r.still_held)) for r in stages.readings(tel)]
    tilt = [max(abs(m.rate_pitch), abs(m.rate_roll)) / 16 for _, m in tel]
    assert says == [(x < P.LOOP_STILL_LEVEL_DPS, x < P.LOOP_STILL_HELD_DPS) for x in tilt] and len(set(says)) == 3


def test_the_floor_is_no_reading_where_the_head_was_held_down():
    """The recorded PRIOR reaches the stage: the same readings are something ahead with the head level, the floor
    with it held down, and what was asked is what kilo.logs.states says it was."""
    for tilt, floor in ((0, False), (-40, True)):
        tape = Tape()
        for i in range(100):
            tape.frame(1_000_000 + 40_000 * i, "rx", P.Telemetry(tick=2 * i, mode=P.Mode.IDLE, dist_mm=400,
                                                                 flags=P.TelemetryFlags.DIST_FRESH))
            if i == 0:
                tape.typed(1_000_001, P.WalkRecord.PRIOR, P.RecPrior(asked=P.EstimateCmd.STAND, head_tilt=tilt * 16))
        s = tape.stream()
        *_, last = stages.replay(stages.records(s.rec))
        says = last[3]
        assert says.count == 100 and (says.floor_mm > 0) == floor and says.range_mm == (0 if floor else 400)
        said = states.said(s)
        assert len(said) == 100 and {r.asked for r in said} == {"stand"} and said[-1].state == "STANDING"


def test_a_change_he_did_not_record_is_told():
    """STILL and RANGE on a change only: one missing, or one that says something else than the stage, is unlike; a
    recording whose format (START) is from before them has none to miss, and one cut from later in a boot may lie
    between two changes."""
    def tape(*leave_out: int, wrong: bool = False, none: bool = False, fmt: int = 0, seq0: int = 0) -> dict:
        t, n = Tape(seq0=seq0), 60
        if fmt:
            t.typed(999_999, P.WalkRecord.START, P.RecStart(walk_format=fmt))
        for i in range(n):
            at = 1_000_000 + 40_000 * i
            t.frame(at, "rx", P.Telemetry(tick=2 * i, mode=P.Mode.IDLE, dist_mm=60 if 30 <= i else 1000,
                                          rate_roll=1600 if 10 <= i < 20 else 0, flags=P.TelemetryFlags.DIST_FRESH))
        if none:
            return stages.report(t.stream().rec.blocks_data)
        last: dict[int, bytes] = {}
        at_of: dict[int, tuple[int, bytes]] = {}
        for _, _, _, says, _ in stages.replay(stages.records(t.stream().rec)):
            for k in (P.WalkRecord.STILL, P.WalkRecord.RANGE):
                p = bytes(getattr(says, stages.SENSED[k])) if says is not None else b""
                if p[2:] != last.get(k, b""):
                    last[k] = p[2:]
                    at_of[len(at_of)] = (says.at_us + 1, int(k), p)
        for i, (at, k, p) in at_of.items():
            if i not in leave_out:
                rec = P.RECORDS[k][0].unpack(p)
                if wrong and k == P.WalkRecord.STILL:
                    rec.still ^= 1
                t.typed(at, k, rec)
        r = stages.report(t.stream().rec.blocks_data)
        r["made"] = len(at_of)
        return r

    whole = tape()
    assert not whole["unlike"] and whole["records"]["STILL"] >= 3 and whole["records"]["RANGE"] >= 3
    (gone,) = tape(whole["made"] - 1)["unlike"]
    assert gone["record"] in ("STILL", "RANGE") and gone["recorded_replayed"]
    assert {u["record"] for u in tape(wrong=True)["unlike"]} == {"STILL"}
    assert not tape(fmt=19)["unlike"] and tape(fmt=19)["records"] == whole["records"]
    for old in (tape(none=True), tape(none=True, fmt=18)):
        assert not old["senses"] and not old["unlike"] and old["readings"] == 60 and not old["records"]["STILL"]
    gone = tape(none=True, fmt=19)  # he should have recorded each change, the first reading's too
    assert gone["senses"] and len(gone["unlike"]) == whole["made"] and gone["unlike"][0]["t_us"] == 1_000_000
    assert {u["record"] for u in gone["unlike"]} == {"STILL", "RANGE"} and stages.report_text(gone)
    cut = tape(none=True, fmt=19, seq0=5)
    assert cut["senses"] and not cut["unlike"]


def test_his_recordings_from_before_he_recorded_what_he_senses():
    """Boot 45 is not asked for stillness, range or exposure it could not have, and its motion samples are judged at
    the rate its mind asked for."""
    r = recording.Recording(flight.read_file(BOOT)[1])
    assert not r.says["senses"]
    again = stages.report(r.blocks_data)
    assert not {u["record"] for u in again["unlike"]} & {"STILL", "RANGE"} and not again["records"]["RANGE"]
    s = flight.load(BOOT)
    p = pictures.report(s)
    assert (p["exposure"], p["exposure_none"], p["receiver"]) == (None, "BEFORE", None) and p["frames"]
    missed = next(h for h in card.of_stream(s)["health"] if h["what"] == "motion samples missed")
    n = sum(isinstance(f.msg, P.OldImuRaw) for f in s.frames)
    assert missed["of"] == n + missed["count"] and n > 100 and missed["count"] < 0.05 * n


def test_the_percepts_know_where_the_head_was_held(tmp_path):
    """The same readings: something near with the head level, the floor with it held down."""
    from kilo.logs import analysis, reader

    for tilt, near in ((0, 1), (-40, 0)):
        t = Tape()
        for i in range(100):
            t.frame(1_000_000 + 40_000 * i, "rx", P.Telemetry(tick=2 * i, mode=P.Mode.IDLE, dist_mm=140 if i >= 50 else 0,
                                                              flags=P.TelemetryFlags.DIST_FRESH))
            if i == 0:
                t.typed(1_000_001, P.WalkRecord.PRIOR, P.RecPrior(asked=P.EstimateCmd.STAND, head_tilt=tilt * 16))
        f = tmp_path / f"{tilt}.krec"
        f.write_bytes(t.stream().rec.blocks_data)
        d = reader.LogData(f, "recording")
        d.samples = [reader.sample_from_fields(m[0] / 1e6, m[1]) for m in t.stream().telemetry()]
        ev = analysis.replay(d)
        assert sum(e.name == "near" for e in ev) == near and all(e.t >= 1.0 for e in ev)


def _owners(boot: int) -> dict:
    return stages.owners(recording.Recording(flight.read_file(BOOT.with_name(f"rec-card-b{boot}.krec"))[1]))


@pytest.mark.parametrize("boot", [33, 34, 36, 37, 38, 42])
def test_the_arbiter_gives_him_to_who_had_him(boot):
    """Recordings from before TURN: what the arbiter was told is made of their other records; who had him then comes out."""
    o = _owners(boot)
    assert not o["turns"] and o["activities"] >= 7 and o["requests"] >= 3
    assert not o["unlike"] and not o["ruled"], (o["unlike"][:3], o["ruled"][:3])


def test_an_idle_move_no_longer_takes_him_from_a_posture_move():
    """Boot 44, at 126 s: the behaviour was standing him up and an idle move took him. The arbiter refuses that now."""
    o = _owners(44)
    assert o["activities"] > 100 and not o["unlike"]
    taken = [u for u in o["ruled"] if u["asker"] == "IDLE"]
    assert [round(u["t_us"] / 1e6, 1) for u in taken] == [126.0]
    was, now = taken[0]["recorded_replayed"]["answer"]
    assert was == "ACCEPTED" and now.startswith("HELD")


def test_a_wrong_account_of_who_had_him_is_told():
    """TURN and ACTIVITY as the mind writes them: a walk granted and over; an ACTIVITY that says otherwise is unlike, a
    request the arbiter would refuse and he recorded as granted too."""
    G, W, K = P.TurnEvent, P.RequestWhat.WALK, P.RequestAsker.KEY

    def tape(holder: int = P.Activity.WALK, asker: int = K, granted: int = 0, seq0: int = 0) -> dict:
        t, at = Tape(seq0=seq0), 1_000_000
        t.frame(at, "rx", P.Telemetry(mode=P.Mode.IDLE, flags=P.TelemetryFlags.SERVOS_POWERED))
        def turn(event: int, **k) -> None:
            nonlocal at
            at += 1000
            t.typed(at, P.WalkRecord.TURN, P.RecTurn(event=event, **{"asker": 255, "posture": 255, **k}), {"name": "trot"})
        turn(G.BOARD, flags=P.TurnFlags.ON)
        turn(G.ASKED, what=W, asker=K)
        turn(G.GIVEN, what=W, asker=K)
        t.typed(at + 1, P.WalkRecord.REQUEST, P.RecRequest(asker=K, what=W, accepted=1, posture=255, id=1), {"name": "trot"})
        t.typed(at + 2, P.WalkRecord.ACTIVITY, P.NowActivity(holder=holder, asker=asker, flags=P.ActivityFlags.WALK), {"name": "trot"})
        idle = P.RequestAsker.IDLE
        turn(G.ASKED, what=P.RequestWhat.WALK, asker=idle)
        t.typed(at + 1, P.WalkRecord.REQUEST, P.RecRequest(asker=idle, what=W, accepted=granted, posture=255,
                                                           reason=0 if granted else P.KeyReason.HELD),
                {"name": "trot", "detail": "" if granted else "a walk"})
        turn(G.OVER, what=P.Activity.WALK, id=1)
        t.typed(at + 1, P.WalkRecord.ACTIVITY, P.NowActivity(holder=P.Activity.IDLE, asker=255))
        return stages.report(t.stream().rec.blocks_data)

    r = tape()
    assert r["owner"]["turns"] and not r["unlike"] and r["records"]["ACTIVITY"] == 2 and r["owner"]["requests"] == 2
    assert [u["record"] for u in tape(asker=P.RequestAsker.GUARD)["unlike"]] == ["ACTIVITY"]
    assert [u["record"] for u in tape(granted=1)["unlike"]] == ["REQUEST"]
    cut = tape(granted=1, seq0=5)  # who had him before it is not known
    assert not cut["unlike"] and "not compared" in stages.report_text(cut)
