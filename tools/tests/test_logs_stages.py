"""A recording run through the mind's stages again (kilo.logs.stages, kernel/host/core/replay.h). That what he recorded
comes out the same is the kernel's own test (test_record, test_vision, check_sight.py); here: his recordings."""

from pathlib import Path

import pytest

from kilo.core import recording
from kilo.logs import board, card, flight, pictures, stages, states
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


UP = 1000  # the board's tick once it has been up a while: its attitude has settled


def _head(tape: Tape, t_us: int, tilt: float) -> None:
    """The head held at a tilt, as the mind says it again every second."""
    tape.frame(t_us, "tx", P.SetHead(mode=P.HeadMode.HOLD, pan=0, tilt=round(tilt * 16), tail=-32768))


def test_the_floor_is_no_reading_where_the_head_was_held_down():
    """Where the commands had the head reaches the stage: the same readings are something ahead with the head level, the
    floor with it held down (a reading from where the floor's echo is expected then, by the one rule: state/view.h
    floor_echo), and what was asked is what kilo.logs.states says it was."""
    for tilt, floor in ((0, False), (-40, True)):
        tape = Tape()
        for i in range(100):
            tape.frame(1_000_000 + 40_000 * i, "rx", P.Telemetry(tick=UP + 2 * i, mode=P.Mode.IDLE, dist_mm=100,
                                                                 flags=P.TelemetryFlags.DIST_FRESH))
            if i == 0:
                tape.typed(1_000_001, P.WalkRecord.PRIOR, P.RecPrior(asked=P.EstimateCmd.STAND))
            if i % 25 == 0:
                _head(tape, 1_000_002 + 40_000 * i, tilt)
        s = tape.stream()
        *_, last = stages.replay(stages.records(s.rec))
        says = last[3]
        assert says.count == 100 and (says.floor_mm > 0) == floor and says.range_mm == (0 if floor else 100)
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
            t.frame(1_000_000 + 40_000 * i, "rx", P.Telemetry(tick=UP + 2 * i, mode=P.Mode.IDLE, dist_mm=140 if i >= 50 else 0,
                                                              flags=P.TelemetryFlags.DIST_FRESH))
            if i == 0:
                t.typed(1_000_001, P.WalkRecord.PRIOR, P.RecPrior(asked=P.EstimateCmd.STAND))
            if i % 25 == 0:
                _head(t, 1_000_002 + 40_000 * i, tilt)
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


def _touched(boot: int) -> list[tuple[int, int, bytes]]:
    out: list[tuple[int, int, bytes]] = []
    rec = recording.Recording(flight.read_file(BOOT.with_name(f"rec-card-b{boot}.krec"))[1])
    for _ in stages.replay(stages.records(rec), touched=out):
        pass
    return out


@pytest.mark.parametrize("boot, lie_downs", [(52, 1), (51, 4)])
def test_no_red_for_the_floor_as_he_lies_down(boot, lie_downs):
    """His recorded lie-downs, through the stages again: as he goes down his head comes as near the floor as lying has it,
    and what the sensor then reads (the floor, once or twice over: 31 to 80 mm) is not something close before him. From a
    second before he is asked to lie until a second after, the range says near or red only where the recording's own
    RANGE did (boot 52 at 138 s and boot 51's lie-downs read 54 to 80 mm with nothing there)."""
    rec = recording.Recording(flight.read_file(BOOT.with_name(f"rec-card-b{boot}.krec"))[1])
    recs = list(stages.records(rec))
    said_red = [t for k, t, p in recs if k == P.WalkRecord.RANGE and (P.RecRange.unpack(p).ahead == 2 or P.RecRange.unpack(p).stand == 2)]
    lies, reds, asked = [], [], None
    for k, t, p, says, _ in stages.replay(recs):
        if says is None or k != P.WalkRecord.RX or p[0] != P.MsgId.TELEMETRY:
            continue
        if says.asked == P.EstimateCmd.REST and asked not in (None, P.EstimateCmd.REST, P.EstimateCmd.LIMP):
            lies.append(t)
        asked = says.asked
        if says.ahead == 2 or says.stand == 2:
            reds.append(t)
    assert len(lies) >= lie_downs
    S = 1_000_000
    new = [(t - recs[0][1]) / S for t in reds if any(lie - S <= t <= lie + S for lie in lies) and not any(abs(t - r) <= S for r in said_red)]
    assert not new, f"red at a lie-down where the recording had none: {new[:8]}"


@pytest.mark.parametrize("boot", [35, 37, 44])
def test_the_head_is_where_the_commands_have_it(boot):
    """JOINTS against the commands, the head's three at every one of them: held, streamed, in a posture, leaned by the
    balance. (Boot 44 at 139 s: held 44 degrees from where the keys had left it, while they played on.)"""
    rec = recording.Recording(flight.read_file(BOOT.with_name(f"rec-card-b{boot}.krec"))[1])
    off = [x / 16 for *_, made in stages.replay(stages.records(rec)) if made and P.WalkRecord.JOINTS_RESIDUAL in made
           for x in P.RecJointsResidual.unpack(made[P.WalkRecord.JOINTS_RESIDUAL]).off[:2] if x != -32768]
    assert len(off) >= 50 and max(map(abs, off)) < 3 and sum(abs(x) < 1 for x in off) >= 0.9 * len(off)


def test_nothing_is_felt_before_the_attitude_has_settled():
    """Boot 22: the board's attitude began 54 degrees off, and he took himself for tilted."""
    first = [P.RecPercept.unpack(p) for k, t, p in _touched(22) if k == P.WalkRecord.PERCEPT and t < 13_000_000]
    assert not [x for x in first if x.percept in (P.Percept.TILTED, P.Percept.PICKED_UP, P.Percept.STARTLE)]


@pytest.mark.parametrize("boot, fell_s, ups", [(16, 111.28, 1), (19, 143.54, 0), (26, 139.01, 0), (28, 139.74, 0), (28, 207.18, 0), (11, 281.32, 1)])
def test_a_fall_is_not_a_hand(boot, fell_s, ups):
    """What the falls of these boots did to him was read as a pick-up: tumbling, or rocking on his back past 180 degrees. In
    two of them somebody then did turn him: boot 11 within a second, 16 as he lay limp."""
    up = [t / 1e6 for k, t, p in _touched(boot) if k == P.WalkRecord.PERCEPT and P.RecPercept.unpack(p).percept == P.Percept.PICKED_UP]
    assert not [t for t in up if fell_s - 0.2 <= t < fell_s + 0.8]
    assert len([t for t in up if fell_s <= t < fell_s + 8]) == ups


def test_what_he_felt_is_held_to_what_is_made_of_the_readings_again():
    """The loop of touch as he would have recorded it is alike; a percept missing, or one he did not have, is told; a
    recording from before the loop is not asked for it."""
    quiet = {"mode": P.Mode.IDLE, "flags": P.TelemetryFlags.SERVOS_POWERED}

    def tape(leave_out: P.WalkRecord | None = None, fmt: int = P.HOST_WALK_FORMAT) -> dict:
        t = Tape()
        t.typed(999_999, P.WalkRecord.START, P.RecStart(walk_format=fmt))
        for i in range(300):
            t.frame(1_000_000 + 40_000 * i, "rx", P.Telemetry(tick=UP + 2 * i, roll=20 * 16 if 100 <= i < 200 else 0, **quiet))
        t.typed(1_000_000 + 40_000 * 249 + 1000, P.WalkRecord.OWN_MOVE, P.RecOwnMove(for_ms=300))
        made: list[tuple[int, int, bytes]] = []
        for _ in stages.replay(stages.records(t.stream().rec), touched=made):
            pass
        last = b""
        for k, at, p in made:
            if k == P.WalkRecord.TOUCH_EXPECTED:
                if p[2:] == last:
                    continue
                last = p[2:]
            if k != leave_out:
                tick = int.from_bytes(p[:2], "little")
                t.typed(1_000_000 + 20_000 * (tick - UP) + 1, k, P.RECORDS[k][0].unpack(p))
        return stages.report(t.stream().rec.blocks_data)

    def of(r: dict, *names: str) -> list:
        return [u for u in r["unlike"] if u["record"] in names]

    r = tape()
    names = ("PERCEPT", "TOUCH_EXPECTED", "TOUCH_RESIDUAL")
    assert not of(r, *names) and all(r["records"][n] for n in names) and r["percepts"]["STARTLE"] and r["percepts"]["PICKED_UP"]
    for k in (P.WalkRecord.PERCEPT, P.WalkRecord.TOUCH_RESIDUAL):
        assert {u["recorded_replayed"]["recorded"] for u in of(tape(k), k.name)} == {(0, 1)}
    old = tape(P.WalkRecord.PERCEPT, 23)
    assert not of(old, *names) and old["percepts"] and "percepts" in stages.report_text(old)


def test_a_run_over_its_budget_is_told_with_the_rest():
    """Boot 51: a stage of the loop over its budget is a record of its own (TIMING), beside the seconds' TIMES of the others: the
    runs, the worst and how many were over are of all of them, and today's budgets hold what was measured there."""
    raw = flight.read_file(BOOT.with_name("rec-card-b51.krec"))[1]
    times, s = stages.report(raw)["times"], flight.parse_blocks(raw)
    for name in ("walk_plan", "move_make", "move_predict"):
        over = [r["took_us"] for r in s.records("TIMING") if r["stage"] == P.Stage[name.upper()] and r["result"] == P.StageResult.OVERRAN]
        within = [r for r in s.records("TIMES") if r["stage"] == P.Stage[name.upper()]]
        x = times[name]
        assert x["over"] == len(over) > 400 and x["runs"] == len(over) + sum(r["runs"] for r in within)
        assert x["worst_us"] == max(over) <= x["budget_us"]
    assert all(x["worst_us"] <= x["budget_us"] for x in times.values())
    assert all(x["over"] == 0 for x in board._tick(s).values())
