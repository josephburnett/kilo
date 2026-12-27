"""kilo.logs.events, the one reader of what the mind decided: the same events from a recording made before the
typed records (its sentences and MARKs) and from one that holds them as data; and what the mind's watch
recorded on each reading against the laptop's watch asked again with the same build's model.

Two sources of a typed recording: an old boot in data/ re-written as the typed records a mind of today
writes for the same events (the reader's mapping, on every play, key, state and choice of a real boot), and
the recordings the kernel's host tests make (kernel/host/tests/test_record.cpp, written to $KILO_RECORD_OUT
by kernel/host/test.sh: a played trick, a stop, a refused key, a behaviour choice). Without those the tests
on them are skipped (the Python suite alone has no kernel build)."""

from __future__ import annotations

import os
from dataclasses import asdict, replace
from pathlib import Path

import pytest

from kilo.logs import events, flight, stages, watch
from kilo.protocol import kilo_protocol as P
import built
from test_flight import blocks, rec

R = P.WalkRecord
DATA = Path(__file__).resolve().parents[2] / "data"
HOST_RECORDS = Path(os.environ.get("KILO_RECORD_OUT") or
                    Path(__file__).resolve().parents[2] / "kernel" / "host" / "build" / "integration" / "records")
OLD_BOOTS = (24, 26, 31)  # text-only recordings: refused plays, the alive layer, stops by the watch and by keys


def _old(boot: int) -> flight.Stream:
    path = DATA / f"rec-card-b{boot}.krec"
    if not path.exists():
        pytest.skip(f"{path} not in this checkout")
    return flight.load(path)


def _typed(kind: int, t_us: int, struct: object, *texts: str) -> tuple[int, int, bytes]:
    return built.typed(t_us, kind, struct, dict(zip(P.RECORDS[kind][1], (x[:60] for x in texts))))


def _enum(cls: type, name: str | None, default: int = 0) -> int:
    return int(cls[name]) if name in cls.__members__ else default


def _verdict(run: int, v: dict) -> P.RecPlayVerdict:
    a16 = lambda x: int(round((x or 0.0) * 16))  # noqa: E731
    return P.RecPlayVerdict(
        run=run, off_balance=int(v["off_balance"]), refused=int(v["refused"]), reached=v.get("reached") or 0,
        has_worst=int("worst_deg" in v), worst=a16(v.get("worst_deg")), worst_roll_axis=0,
        worst_frame=v.get("frame", 0), worst_at_ms=v.get("at_ms", 0), roll=a16(v.get("roll")),
        model_roll=a16(v.get("model_roll")), nose_up=a16(v.get("nose_up")), model_nose_up=a16(v.get("model_nose_up")),
        predicted=int("load_kgcm" in v), overload=int(v.get("overload", False)), adapted=v.get("adapted", 0),
        load_joint=v.get("joint") or 0, load_frame=v.get("load_frame") or 0, load=int(round((v.get("load_kgcm") or 0) * 100)),
        over=int(round((v.get("over_s") or 0) * 100)), margin=int(round((v.get("margin_mm") or 0) * 10)))


def _typed_twin(s: flight.Stream) -> flight.Stream:
    """The recording as a mind with the typed records would have written the same events: its frames, its
    PLAY_* KEY POSTURE CHOICE records, PLAY_START among them; none of the sentences or MARKs the old
    reader takes them from."""
    out = []
    for f in s.frames:
        out.append(rec(R.RX if f.direction == "rx" else R.TX, f.t_us, bytes([f.type, f.seq & 0xFF]) + f.payload))
    for p in events.plays(s):
        by = {"remote": P.PlayBy.REMOTE, "laptop": P.PlayBy.LAPTOP}.get(p.by, P.PlayBy.OTHER)
        mode = 0xFF if p.mode is None else _enum(P.Mode, p.mode, 0xFF)
        out.append(_typed(R.PLAY_BEGIN, p.begin_us, P.RecPlayBegin(
            run=p.run, play=1, tid=0, frames=0, speed=p.speed or 0, mirror=int(p.mirror), crc=0, design=p.design or 0,
            by=int(by), mode=mode, battery_mv=p.battery_mv or 0, mind_build=0, body_build=0), p.trick))
        if p.play_us is not None:
            out.append(_typed(R.PLAY_START, p.play_us, P.RecPlayStart(run=p.run, tick=p.base_tick or 0, speed=p.speed or 64)))
        if p.stop_us is not None or p.watch_stop_us is not None:
            cause = P.StopCause.WATCH if p.stop_cause == "WATCH" else P.StopCause.ASKED
            at = p.watch_stop_us if cause == P.StopCause.WATCH and p.watch_stop_us is not None else p.stop_us
            out.append(_typed(R.PLAY_STOP, at, P.RecPlayStop(run=p.run, cause=int(cause), off_balance=0, landing=0,
                                                              land_from=0, land_to=0), p.trick, p.stop_why))
        if p.verdict is not None:
            out.append(_typed(R.PLAY_VERDICT, (p.end_us or p.begin_us) - 1, _verdict(p.run, p.verdict), p.trick))
        if p.end_us is not None and p.reason != "?":
            out.append(_typed(R.PLAY_END, p.end_us, P.RecPlayEnd(
                run=p.run, reason=_enum(P.PlayEnd, p.reason), mode=0xFF, battery_mv=p.end_battery_mv or 0,
                elapsed_ms=p.elapsed_ms or 0, expected_ticks=p.expected_ticks or 0), p.trick, p.why))
    for k in events.keys(s):
        out.append(_typed(R.KEY, k.t_us, P.RecKey(arg=(k.arg or 0) | (0x100 if k.repeat else 0),
                                                  outcome=_enum(P.KeyOutcome, k.outcome),
                                                  reason=_enum(P.KeyReason, k.reason)), k.grid, k.label, k.detail))
    for e in events.states(s):
        asked = _enum(P.EstimateCmd, e.asked.upper())
        posture = {1: P.Posture.STAND, 2: P.Posture.SIT, 3: P.Posture.REST, 4: P.Posture.LIMP}.get(asked, 255)
        out.append(_typed(R.POSTURE, e.t_us, P.NowPosture(
            state=_enum(P.EstimateState, e.state), before=_enum(P.EstimateState, e.before), confidence=e.confidence,
            resting=_enum(P.EstimateState, e.state), posture=int(posture), asked=asked,
            source=int(P.PostureSource.GOAL if asked else P.PostureSource.NONE), asker=255,
            pitch=int(round(e.pitch_deg * 16)), roll=int(round(e.roll_deg * 16)))))
    for c in events.choices(s):
        out.append(_typed(R.CHOICE, c.t_us, P.RecChoice(energy=c.energy, curiosity=c.curiosity,
                                                        sociability=c.sociability, arousal=c.arousal),
                          c.chosen, c.reason))
    return flight.parse_blocks(blocks(out, boot=s.meta.get("boot", 0) or 0))


def _play_facts(p: events.PlayEvent) -> tuple:
    v = p.verdict or {}
    return (p.trick, p.run, p.begin_us, p.play_us, p.base_tick, p.end_us if p.reason != "?" else None, p.reason,
            p.why[:60], p.speed, p.mirror, p.design, p.by, p.battery_mv, p.end_battery_mv, p.elapsed_ms,
            p.expected_ticks, p.stop_cause, p.stop_why[:60], bool(v.get("off_balance")),
            round(v.get("worst_deg") or 0, 1), round(v.get("load_kgcm") or 0, 2))


@pytest.mark.parametrize("boot", OLD_BOOTS)
def test_an_old_recording_and_its_typed_twin_give_the_same_events(boot: int) -> None:
    old = _old(boot)
    assert not events.typed(old)
    new = _typed_twin(old)
    assert events.typed(new) and not new.logs
    a, b = events.plays(old), events.plays(new)
    assert len(a) > 10 and [_play_facts(p) for p in a] == [_play_facts(p) for p in b]
    ka, kb = events.keys(old), events.keys(new)
    assert len(ka) > 50
    assert [(k.t_us, k.grid, k.label[:60], k.outcome, k.reason, k.detail[:60], k.arg & 0xFF, k.repeat) for k in ka] == \
           [(k.t_us, k.grid, k.label, k.outcome, k.reason, k.detail, k.arg & 0xFF, k.repeat) for k in kb]
    sa, sb = events.states(old), events.states(new)
    assert len(sa) > 10 and [(e.t_us, e.state, e.before, e.asked, e.confidence) for e in sa] == \
           [(e.t_us, e.state, e.before, e.asked, e.confidence) for e in sb]
    assert all(abs(x.pitch_deg - y.pitch_deg) < 0.05 and abs(x.roll_deg - y.roll_deg) < 0.05 for x, y in zip(sa, sb))
    assert events.choices(old) == events.choices(new)
    # what the analyses read from it: the watch's plays (their play, end, verdict) alike from either
    wa, wb = watch.plays(old), watch.plays(new)
    assert [(p.name, p.t_us, p.end_us, p.reason, p.mirrored) for p in wa] == \
           [(p.name, p.t_us, p.end_us, p.reason, p.mirrored) for p in wb]


def test_an_old_recording_s_refusals_and_stops() -> None:
    """Boot 26's sentences as events: the battery's refusals with their reason, a key refused by the battery,
    the watch's stops with its words."""
    s = _old(26)
    ps = events.plays(s)
    refused = [p for p in ps if p.reason == "REFUSED"]
    assert refused and all(p.why.startswith("battery ") for p in refused)
    assert any(k.outcome == "REFUSED" and k.reason == "BATTERY" for k in events.keys(s))
    assert all(p.stop_cause in ("WATCH", "ASKED") for p in ps if p.stop_us is not None or p.watch_stop_us is not None)


# ---- the recordings the kernel's host tests make -------------------------------------------------

def _host(name: str) -> flight.Stream:
    path = HOST_RECORDS / f"{name}.blocks"
    if not path.exists():
        pytest.skip(f"{path}: made by kernel/host/test.sh (test_record with KILO_RECORD_OUT)")
    s = flight.parse_blocks(path.read_bytes())
    assert s.bad_records == 0 and not s.bad_blocks
    return s


def test_a_played_trick_a_stop_and_a_refused_key_are_records() -> None:
    s = _host("tricks")
    assert events.typed(s)
    runs = [p for p in events.plays(s) if p.run]
    assert [(p.trick, p.reason, p.by) for p in runs] == [("rear_up", "DONE", "remote"), ("rear_up", "STOPPED", "remote"),
                                                         ("rear_up", "REFUSED", "remote")]
    done, stopped, refused = runs
    assert done.verdict is not None and done.battery_mv == 8000 and done.play_us is not None and done.base_tick is not None
    assert stopped.stop_cause == "REPLACED" and stopped.stop_us is not None  # B6: a newer wish and stopped.end_us > stopped.stop_us
    assert refused.why.startswith("battery ") and refused.play_us is None
    ks = events.keys(s)
    assert any(k.grid == "A1" and k.outcome == "REFUSED" and k.reason == "BATTERY" for k in ks)
    assert any(k.grid == "B6" and k.outcome == "ACCEPTED" and stopped.begin_us < k.t_us < stopped.end_us for k in ks)
    # the alive layer's small moves are plays too (no run)
    assert any(p.run == 0 and p.trick.startswith("alive_") for p in events.plays(s))


def test_every_move_asked_is_a_request() -> None:
    """The request path's records (host.walk_format 4): the key's rear-up made and played, the battery's
    refusal of the third with its reason (the key's words say "refused:" like every trick key's), B6 as a
    posture the intent plans, the alive layer's small moves as the idle layer's plays."""
    s = _host("tricks")
    rq = events.requests(s)
    assert rq and [q.t_us for q in rq] == sorted(q.t_us for q in rq)
    plays = [q for q in rq if q.what == "PLAY" and q.accepted]
    assert any(q.asker == "KEY" and q.name == "rear_up" and q.check == "PLANNED" and q.id > 0 for q in plays)
    made = [q for q in rq if q.what == "MAKE" and q.asker == "KEY" and q.name == "rear_up"]
    assert any(q.accepted for q in made) and any(not q.accepted and q.reason == "BATTERY" and q.detail for q in made)
    assert any(q.asker == "IDLE" and q.name.startswith("alive_") for q in plays)
    assert any(q.asker == "KEY" and q.what == "POSTURE" and q.posture == "STAND" and q.check == "PLANNED" for q in rq)
    over = {q.id for q in rq if q.what == "RELEASE"}  # each says how what had the body ended (its reason)
    assert all(q.reason == "NONE" for q in rq if q.accepted and q.what != "RELEASE")
    assert all(q.accepted for q in rq if q.what == "RELEASE")
    assert {q.id for q in plays[:-1]} <= over  # every play but one still on at the recording's end was released
    assert not any("rear_up failed" in k.detail for k in events.keys(s))


def test_a_behaviour_choice_and_the_state_estimate_are_records() -> None:
    s = _host("behaviour")
    cs = events.choices(s)
    assert cs and cs[0].chosen == "idle" and cs[0].reason == "free"
    st = events.states(s)
    assert st and all(e.state != e.before for e in st)
    # the posture as the mind held it, and who had the body: the behaviour runner from its start
    ps = events.postures(s)
    assert ps and not any(p.down for p in ps) and {p.state for p in ps} >= {e.state for e in st}
    assert events.posture_at(ps, ps[-1].t_us + 1) is ps[-1] and events.posture_at(ps, ps[0].t_us - 1) is None
    acts = events.activities(s)
    assert acts and any("BEHAVIOUR" in a.flags for a in acts)
    assert all(a.holder == (a.flags[0] if a.flags else "IDLE") for a in acts)


def test_posture_and_activity_records_read_back() -> None:
    """A POSTURE and an ACTIVITY record as the kernel writes them, read back by events (the reader's names)."""
    p = P.NowPosture(state=int(P.EstimateState.ON_LEFT_SIDE), before=int(P.EstimateState.STANDING), confidence=90,
                     resting=int(P.EstimateState.ON_LEFT_SIDE), down=1, reflex=1, posture=int(P.Posture.REST),
                     asked=int(P.EstimateCmd.REST), source=int(P.PostureSource.REFLEX), asker=255,
                     pitch=16, roll=-89 * 16)
    a = P.NowActivity(holder=int(P.Activity.GET_UP), asker=int(P.RequestAsker.KEY),
                      flags=int(P.ActivityFlags.GET_UP | P.ActivityFlags.TRICK))
    s = flight.parse_blocks(blocks([_typed(R.POSTURE, 1000, p), _typed(R.ACTIVITY, 2000, a, "pop")], boot=1))
    (e,) = events.postures(s)
    assert (e.state, e.before, e.down, e.reflex, e.posture, e.asked, e.source, e.asker) == \
           ("ON_LEFT_SIDE", "STANDING", True, True, "rest", "rest", "REFLEX", None)
    assert e.is_posture() is None and abs(e.roll_deg + 89) < 1e-9
    (x,) = events.activities(s)
    assert (x.holder, x.asker, x.flags, x.name) == ("GET_UP", "KEY", ["GET_UP", "TRICK"], "pop")
    st = events.states(s)
    assert [(q.state, q.before) for q in st] == [("ON_LEFT_SIDE", "STANDING")]


def test_the_camera_reads_back() -> None:
    def cam(state: str, error: str = "NONE") -> P.NowCamera:
        return P.NowCamera(state=int(P.CameraState[state]), error=int(P.CameraError[error]), sensor=0x5647,
                           format=int(P.CameraFormat.GBRG10P), fps=15, width=640, height=480)
    s = flight.parse_blocks(blocks([_typed(R.CAMERA, 1000, cam("STARTING")), _typed(R.CAMERA, 2000, cam("CAPTURING")),
                                    _typed(R.CAMERA, 9000, cam("FAILED", "NO_FRAMES"))], boot=1))
    es = events.cameras(s)
    assert [(e.t_us, e.state, e.error) for e in es] == [
        (1000, "STARTING", "NONE"), (2000, "CAPTURING", "NONE"), (9000, "FAILED", "NO_FRAMES")]
    assert (es[0].sensor, es[0].format, es[0].width, es[0].height, es[0].fps) == (0x5647, "GBRG10P", 640, 480, 15)


def test_the_wish_and_a_replaced_trick_read_back() -> None:
    """The wish (WANT, host.walk_format 7): A3 asked, on its way, replaced by B3, which started; B3 stopped the
    hi playing (PLAY_STOP cause REPLACED, PLAY_END STOPPED): the readers say a key replaced it (not FAILED, not
    off balance), and the KEY outcome REPLACED reads back with the newer key's grid."""
    def want(step: str, kind: str, arg: int, since_ms: int) -> P.NowWant:
        return P.NowWant(step=int(P.WantStep[step]), kind=int(P.WantKind[kind]), asker=int(P.RequestAsker.KEY),
                         reason=0, arg=arg, pad=0, since_ms=since_ms)
    recs = [
        _typed(R.PLAY_BEGIN, 1000, P.RecPlayBegin(run=1, play=1, tid=0, frames=0, speed=64, mirror=0, crc=0, design=0,
                                                   by=int(P.PlayBy.REMOTE), mode=0xFF, battery_mv=0, mind_build=0,
                                                   body_build=0), "hi"),
        _typed(R.PLAY_START, 1100, P.RecPlayStart(run=1, tick=10, speed=64)),
        _typed(R.WANT, 2000, want("ASKED", "TRICK", 0x30, 2), "A3", "hi", ""),
        _typed(R.WANT, 2100, want("REPLACED", "TRICK", 0x30, 2), "A3", "hi", "replaced by B3"),
        _typed(R.KEY, 2100, P.RecKey(arg=0x30, outcome=int(P.KeyOutcome.REPLACED), reason=0), "A3", "hi (wave)",
               "replaced by B3"),
        _typed(R.WANT, 2100, want("ASKED", "TRICK", 0x18, 2), "B3", "table", ""),
        _typed(R.WANT, 2200, want("STOPPING", "TRICK", 0x18, 2), "B3", "table", ""),
        _typed(R.PLAY_STOP, 2200, P.RecPlayStop(run=1, cause=int(P.StopCause.REPLACED), off_balance=0, landing=0,
                                                 land_from=0, land_to=0), "hi", ""),
        _typed(R.PLAY_END, 3000, P.RecPlayEnd(run=1, reason=int(P.PlayEnd.STOPPED), mode=0xFF, battery_mv=0,
                                               elapsed_ms=1900, expected_ticks=250), "hi", ""),
        _typed(R.WANT, 4000, want("STARTED", "TRICK", 0x18, 2), "B3", "table", "table started"),
    ]
    s = flight.parse_blocks(blocks(recs, boot=1))
    ws = events.wants(s)
    assert [(w.step, w.grid, w.name) for w in ws] == [
        ("ASKED", "A3", "hi"), ("REPLACED", "A3", "hi"), ("ASKED", "B3", "table"), ("STOPPING", "B3", "table"),
        ("STARTED", "B3", "table")]
    assert ws[1].ended and ws[1].detail == "replaced by B3" and not ws[3].ended and ws[0].since_us == 2000
    (k,) = events.keys(s)
    assert (k.outcome, k.detail) == ("REPLACED", "replaced by B3")
    (p,) = events.plays(s)
    assert (p.reason, p.stop_cause, p.watch_stop_us) == ("STOPPED", "REPLACED", None)
    (wp,) = watch.plays(s)
    assert watch.recorded(wp)["reason"] == "REPLACED" and not watch.recorded(wp)["off_balance"]
    # an older recording's words: a key dropped from the queue still reads as DROPPED
    old = flight.of_log("5 I remote A3 (0x30, hi (wave)): dropped (4 keys waiting)\n"
                        "9 I remote A3 (0x30, hi (wave)): replaced by B3\n")
    assert [k.outcome for k in events.keys(old)] == ["DROPPED", "REPLACED"]


def test_the_laptop_watch_is_the_minds() -> None:
    """The mind's own records of the watch, on the tests' body: run again over what they say it was given they come
    back byte for byte; and the same build's model asked again of the keys gives the same path, up to a stop."""
    seen = 0
    for name in ("tricks", "rear_up", "behaviour"):
        s = _host(name)
        r = stages.report((HOST_RECORDS / f"{name}.blocks").read_bytes())
        assert not [u for u in r["unlike"] if u["record"] in ("EXPECTED", "RESIDUAL", "JUDGED")] and r["unwatched"] == 0
        assert r["records"]["RESIDUAL"] == r["records"]["EXPECTED"] >= len(events.watch(s))
        for p in watch.plays(s):
            again = {w.tick: w for w in p.asked().run()} if p.samples else {}
            for w in p.samples:
                a = again.get(w.tick)
                if a is None or abs(a.at_ms - w.at_ms) > 40:  # (a hold, or the board's ticks skipped by the test)
                    continue
                seen += 1
                assert max(abs(x - y) for x, y in zip(a.expected, w.expected)) <= 0.2, (name, p.name, w, a)
            rec = watch.recorded(p)
            assert rec["off_balance"] == bool(p.watch and p.watch.get("off_balance"))
    assert seen > 300


@pytest.mark.parametrize("name,down,watched", [("rear_up", 4, True), ("hi", 4, False)])
def test_the_path_rebuilt_from_the_keys_is_the_one_kilo_made(name: str, down: int, watched: bool) -> None:
    """The laptop asks the predictor again and has the mind's own code make the path of its answer: for a play to its end
    every field of it (when, the attitude and its bend, the support, the rooms, the widening, the way down, the watch's
    window) is what the mind recorded. Only a hold is not asked for again: the keys lie where it put them."""
    s = _host("hi" if name == "hi" else "tricks")
    p, = [p for p in watch.plays(s) if p.name == name and p.reason == "DONE"]
    ran = [P.RECORDS[k][0].unpack(d) for k, t, d in stages.records(s.rec)
           if k in (R.PATH, R.WAY) and t >= p.t_us]
    asked = p.asked()
    again = [P.RECORDS[k][0].unpack(d) for k, _, d in asked.records if k in (R.PATH, R.WAY)]
    ran = ran[:1 + ran[0].n]
    hold = P.PathFlags.MAY_HOLD
    assert [asdict(replace(r, flags=r.flags & ~hold) if i == 0 else r) for i, r in enumerate(again)] == [
        asdict(replace(r, flags=r.flags & ~hold) if i == 0 else r) for i, r in enumerate(ran)]
    ways = again[1:]
    assert asked.says["named"] and len(ways) == ran[0].n
    assert [bool(w.flags & P.WayFlags.DOWN) for w in ways] == [False] * (len(ways) - down) + [True] * down
    assert (again[0].watch_from_ms > 0) == (again[0].watch_until_ms > 0) == watched
    assert len({w.support for w in ways}) > 1 and any(w.room[0] > 0 for w in ways)
