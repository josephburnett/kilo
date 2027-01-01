"""A recording run through the stages again: what he is (state_estimate), his battery (battery_now), the pack against what
draws on it (pack_expect, pack_residual), who has the body
(arbiter: owners()), what he does against the model (the watch: play_expect, play_residual, play_judge), a walk's plan and its loops (walk_plan,
walk_sway, walk_lean, walk_hold, gyro_offset), what touched him and what he saw (touch_expect, touch_residual, percepts) and how his picture moved (self_motion), by the mind's own code (kernel/host/core/replay.h) over the recorded TELEMETRY, POSE, SET_HEAD, SET_POSTURE, EVENT, PRIOR, OWN_MOVE, TURN, WANT, PATH, WALK_ASK and REDUCED pictures. The pictures, and what the map is made of, come from the store outside the repository (kilo.private); the stages that read what is not there are not run, and are named.

    python -m kilo.logs stages FILE.krec [--set loops.posture.side_deg=50 ...] [--json]

With the source's numbers it says where the recording's POSTURE, POSTURE_ERROR, BOARD_DOWN, STILL, RANGE, APPROACH, PACK_STATE, PACK_EXPECTED, PACK_RESIDUAL, ACTIVITY, EXPECTED, RESIDUAL,
JUDGED, PLAN, SWAY, LEAN, HEADING, GYRO_OFFSET, TOUCH_EXPECTED, TOUCH_RESIDUAL, PERCEPT, MOTION, BLOCKS and the checks' (CHECKS) records differ from what the stages make of the same readings today (of STILL and RANGE also
a change he should have recorded and did not; a recording whose format is from before them has none to compare); with --set, what other numbers of the model (protocol/model.toml, by table and
name, one of a list as loops.gaits.cycle_ticks.0) would have made of them. The marks of the battery (what a key's move needs) are today's. Then what the
control loop's stages cost on Kilo (TIMES; sight's: kilo.logs pictures). In a recording from before PRIOR the
posture asked is that of its POSTURE records. In one from before TURN what
the arbiter was told is made of its other records (kernel/host/core/turns.h), and the modes are ACTIVITY's own.
"""

from __future__ import annotations

import argparse
import ctypes as C
import dataclasses
import json
import sys
from collections import Counter
from pathlib import Path
from typing import Any, Iterable, Iterator

import numpy as np

from kilo import core, private
from kilo.core import recording
from kilo.logs import flight
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STAGES

R = P.WalkRecord
POSTURE = ("state", "resting", "down", "reflex")
PACK_STATE = ("level", "tired", "rested_mv")
SENSED = {R.STILL: "still", R.RANGE: "range", R.APPROACH: "approach", R.POSTURE_ERROR: "error", R.BOARD_DOWN: "board_down"}  # each as kc_stages_says has it
WATCH = (R.EXPECTED, R.RESIDUAL, R.JUDGED)
PACK = {R.PACK_EXPECTED: "pack_expected", R.PACK_RESIDUAL: "pack_residual"}  # ... and these
WALK = (R.LEAN, R.HEADING, R.PLAN, R.SWAY, R.GYRO_OFFSET)  # as kc_replay_walked has them ...
WALK_SAYS = (1, 2, 4, 4, 8)  # ... and the bit of its answer that says each is there
STRUCTS = {**{k: c for k, (c, _) in P.RECORDS.items()}, R.PLAN: P.WalkPlan}  # what a record of a kind starts with
CHECKS = (R.BOARD_CLOCK, R.SETTLED, R.HARD_LANDING, R.TILT_EXPECTED, R.TILT_RESIDUAL, R.JOINTS_EXPECTED, R.JOINTS_RESIDUAL, R.SIGHT_EXPECTED, R.SIGHT_RESIDUAL)
SIGHT = CHECKS[-2:]
TOUCH = (R.TOUCH_EXPECTED, R.TOUCH_RESIDUAL, R.PERCEPT)
# where he is and the map, the grid of the floor and what he would best do next: what the estimator's stages make
# (kernel/mind/map/), and its file's word
MAP = (R.WHERE, R.SEEN_RESIDUAL, R.STEP_RESIDUAL, R.HEADING_RESIDUAL, R.RANGE_MAP_RESIDUAL, R.KEYFRAME, R.LANDMARK, R.FOUND, R.MAP_ADJUSTED, R.MOVING, R.MAP_FILE,
       R.GRID_AT, R.GRID_CELLS, R.RANGE_GRID_RESIDUAL, R.FOOTING, R.ACT_CHOICE)


def of_the_estimator(kind: int, p: bytes) -> bool:
    """Whether a record is one the estimator's worker makes (that the card took the map is the loop's to say)."""
    return kind in MAP and not (kind == R.MAP_FILE and P.RecMapFile.unpack(p).event in (P.MapFileEvent.SAVED, P.MapFileEvent.SAVE_FAILED, P.MapFileEvent.LOAD_FAILED))


def records(rec: recording.Recording, made: bool = False) -> Iterator[tuple[int, int, bytes]]:
    """(kind, t_us, payload) of every record in the order they were made (a frame's: its type and sequence number,
    then its payload), without what a mind of before the typed records said otherwise; made: with it, by its time."""
    items, raw = rec.items[(rec.items["flags"] & (recording.OLD if made else recording.OLD | recording.MADE)) == 0], rec.bytes
    for i in items if made else items[np.argsort(items["at"])]:
        t, at, n, kind = i.tolist()[:4]
        yield kind, t, raw[at - 2 * (kind in (R.RX, R.TX)):at + n]


def replay(recs: Iterable[tuple[int, int, bytes]], numbers: dict[str, float] | None = None,
           felt: list[dict[str, Any]] | None = None, owner: Any | None = None,
           touched: list[tuple[int, int, bytes]] | None = None, mapped: list[tuple[int, int, bytes]] | None = None,
           map_file: bytes = b"") -> Iterator[
        tuple[int | None, int, bytes, Any | None, dict[int, bytes] | None]]:
    """The records, each with what the stages say after it (a kc_stages_says, the same one each time; None before the
    first reading), and the records the stages make of it by kind: MOTION and BLOCKS for one that makes a reduced picture
    whole, EXPECTED, RESIDUAL and JUDGED for an EXPECTED (its clock is taken, and the PATH before it), PLAN and SWAY for a
    PLAN (its SWAY lies before it), LEAN, HEADING and GYRO_OFFSET each for its own, what the checks of
    his sources against each other say (CHECKS) for the TELEMETRY, JOINTS or MOTION they ran on. A
    TELEMETRY is run when the next frame or belief comes (what was asked follows it), the last one at the end, after
    the last record: kind None. felt: takes what the mind's detectors felt and saw (each a kc_percept as a dict); owner:
    a kc_owner, who has the body after each record; touched: takes the records of the loop of touch (kind, t_us, payload):
    TOUCH_EXPECTED at each reading, TOUCH_RESIDUAL when its second is full, each PERCEPT; mapped: takes the records of
    the estimator of where he is (kind, t_us, payload: MAP), run from the TRACKS and the body's streams as the recording
    says he ran it (kernel/host/core/mapped.h), begun with map_file, the map the card had at the start (none: without)."""
    so = core.lib()
    run = core.with_numbers(numbers, so.kc_replay_new)
    says, any_, t = core.struct("kc_stages_says")(), False, 0
    sight = [(k, C.create_string_buffer(P.RECORDS[k][0].SIZE)) for k in (R.MOTION, R.BLOCKS)]
    tracked = [(k, C.create_string_buffer(P.RECORDS[k][0].SIZE)) for k in (R.POINTS, R.TRACKS, R.TRACKS_RESIDUAL, R.SIGHT_LIGHT, R.EXPOSE)]
    watch = [(k, C.create_string_buffer(P.RECORDS[k][0].SIZE)) for k in WATCH]
    walk = [(k, C.create_string_buffer(STRUCTS[k].SIZE)) for k in WALK]
    check, size = C.create_string_buffer(64), C.c_int()
    events = (core.struct("kc_percept") * 8)()
    touch = [(k, C.create_string_buffer(n * P.RECORDS[k][0].SIZE)) for k, n in ((R.TOUCH_EXPECTED, 1), (R.TOUCH_RESIDUAL, 1), (R.PERCEPT, 8))]

    def feel() -> None:
        if felt is not None:
            felt.extend(core.as_dict(e) for e in events[:so.kc_replay_felt(run, events, len(events))])
        if touched is not None and (n := so.kc_replay_touched(run, *(b for _, b in touch), 8, C.byref(size))) >= 0:
            for (k, b), many in zip(touch, (1, size.value, n)):
                one = P.RECORDS[k][0].SIZE
                touched.extend((int(k), t, b.raw[i * one:(i + 1) * one]) for i in range(many))

    def placed() -> None:
        k = 0
        while mapped is not None and (kind_ := so.kc_replay_mapped(run, k, check, len(check), C.byref(size))):
            mapped.append((kind_, t, check.raw[:size.value]))
            k += 1

    try:
        if mapped is not None and not so.kc_replay_maps(run, map_file, len(map_file)):
            raise ValueError("the map given is none he would load")
        for kind, t, p in recs:
            any_ = bool(so.kc_replay_feed(run, int(kind), t, p, len(p), C.byref(says))) or any_
            feel()
            placed()
            if owner is not None:
                so.kc_replay_owner(run, C.byref(owner))
            made = (sight if so.kc_replay_moved(run, *(b for _, b in sight)) else
                    tracked if so.kc_replay_tracked(run, *(b for _, b in tracked)) else
                    watch if so.kc_replay_watched(run, *(b for _, b in watch)) else ())
            if not made and (there := so.kc_replay_walked(run, *(b for _, b in walk))):
                made = [x for x, bit in zip(walk, WALK_SAYS) if there & bit]
            recs_made = {k: b.raw for k, b in made}
            if kind in (R.RX, R.MOTION):
                while k := so.kc_replay_checked(run, sum(c in recs_made for c in CHECKS), check, len(check), C.byref(size)):
                    recs_made[k] = check.raw[:size.value]
            yield kind, t, p, says if any_ else None, recs_made or None
        if so.kc_replay_finish(run, C.byref(says)):
            feel()
            placed()
            yield None, t, b"", says, None
        else:
            placed()
    finally:
        so.kc_replay_free(run)


def readings(tel: Iterable[tuple[int, P.Telemetry]]) -> Iterator[Any]:
    """What the stages make of each TELEMETRY (t_us, message) by itself, nothing told besides: how still he is, how
    far off what is ahead of him is. The same kc_stages_says each time."""
    n = 0
    for *_, says, _ in replay((R.RX, t, bytes((m.ID, 0)) + m.pack()) for t, m in tel):
        if says is not None and says.count > n:
            n = says.count
            yield says


def path(frames: Iterable[dict[str, Any]], move: P.WatchMove = P.WatchMove.PLAY) -> list[tuple[int, int, bytes]]:
    """The PATH and WAY records of a move nobody recorded: each frame's dur and hold (ticks), eased, pitch and roll at
    its end and, when it bends, knot_u (0..1), knot_pitch, knot_roll (TELEMETRY's, deg), on all four feet."""
    def a16(f: dict[str, Any], k: str) -> int:
        return round(f.get(k, 0.0) * 16)

    ways, at = [], 0
    for i, f in enumerate(frames):
        u, way, stay = round(f.get("knot_u", 0.0) * 255), f["dur"] * P.TICK_MS, f["hold"] * P.TICK_MS
        ways.append((int(R.WAY), 0, P.RecWay(
            i=i, frame=i, flags=int(P.WayFlags.EASED) if f.get("eased") else 0, support=0xF, from_ms=at, way_ms=way, stay_ms=stay,
            roll=a16(f, "roll"), pitch=a16(f, "pitch"), knot_u_roll=u, knot_u_pitch=u, knot_roll=a16(f, "knot_roll"),
            knot_pitch=a16(f, "knot_pitch"), room=[90 * 16] * 4).pack()))
        at += way + stay
    G = P.PathFlags
    return [(int(R.PATH), 0, P.RecPath(move=int(move), n=len(ways), flags=int(G.ROLL | G.PITCH | G.ROOMS | G.FRESH)).pack())] + ways


def expected(frames: Iterable[dict[str, Any]], ticks: Iterable[int], nose_up: float, roll: float) -> list[tuple[float, float]]:
    """(nose up, roll), deg, where the watch expects him at each tick of a move (path's frames) that began with him at
    ``nose_up`` and ``roll``."""
    recs = path(frames)
    for t in ticks:
        m = P.Telemetry(tick=t & 0xFFFF, pitch=round(-nose_up * 16), roll=round(roll * 16))
        recs += [(int(R.RX), 0, bytes((m.ID, 0)) + m.pack()),
                 (int(R.EXPECTED), 0, P.RecExpected(tick=t & 0xFFFF, at_ms=t * P.TICK_MS, move=int(P.WatchMove.PLAY)).pack())]
    return [(-e.pitch / 16, e.roll / 16) for _, e, _, _ in watched(recs)]


def expected_nose_up(frames: Iterable[tuple[int, int, bool, float]], ts: Iterable[float], start: float) -> list[float]:
    """The nose up (deg) the watch expects at each time (s since the play, rising; before it: at it) of a move whose frames (dur, hold
    in ticks, eased, nose up) end there; ``start``: the reading it began with."""
    fs = [{"dur": d, "hold": h, "eased": e, "pitch": -n} for d, h, e, n in frames]
    return [n for n, _ in expected(fs, [0] + [max(0, round(1000 * t / P.TICK_MS)) for t in ts], start, 0.0)[1:]]


# What only the arbiter answers a request with.
RULED = (P.KeyReason.LAPTOP, P.KeyReason.FROZEN, P.KeyReason.HELD, P.KeyReason.MAINTENANCE, P.KeyReason.LEFT_LYING)
NEAR_US = 5000  # an ACTIVITY's making in a recording from before TURN: what ended is recorded a pass later


def owners(rec: recording.Recording) -> dict[str, Any]:
    """Who had the body, by the arbiter run over the recording, against what the mind recorded of it: each ACTIVITY (its
    holder, asker, flags, name), each REQUEST the arbiter ruled on (refused, and why). In a recording from before TURN an
    ACTIVITY is compared at the end of the time it held, and one that held no longer than two passes is not (brief)."""
    at = core.struct("kc_owner")()
    out: dict[str, Any] = {"turns": False, "activities": 0, "requests": 0, "brief": 0, "unlike": [], "ruled": []}
    asks: list[tuple[tuple[int, int, int], int, str]] = []  # asked and not answered yet, the last one on top
    states: list[tuple[int, tuple[Any, ...]]] = []
    said: list[tuple[int, tuple[Any, ...]]] = []

    def unlike(t: int, a: tuple[Any, ...], b: tuple[Any, ...]) -> None:
        out["activities"] += 1
        if any(x is not None and x != y for x, y in zip(a, b)):
            out["unlike"].append({"t_us": t, "record": "ACTIVITY", "recorded_replayed": {
                k: (x, y) for k, x, y in zip(("holder", "asker", "flags", "name"), a, b) if x is not None and x != y}})

    def answered(t: int, q: P.RecRequest, why: str) -> None:
        for i in range(len(asks) - 1, -1, -1):
            if asks[i][0] == (q.asker, q.what, q.posture):
                _, reason, words = asks.pop(i)
                break
        else:
            return  # (nobody asked the arbiter: the tree's own refusal, a posture that waits)
        out["requests"] += 1
        if words if q.accepted or q.reason not in RULED else (reason, words) != (q.reason, why):
            out["ruled"].append({"t_us": t, "record": "REQUEST", "recorded_replayed": {
                "answer": (("ACCEPTED" if q.accepted else P.KeyReason(q.reason).name) + (f" ({why})" if why else ""),
                           f"{P.KeyReason(reason).name} ({words})" if words else "ACCEPTED")}, "what": P.RequestWhat(q.what).name,
                "asker": P.RequestAsker(q.asker).name})

    for kind, t, p, _, _ in replay(records(rec, made=True), owner=at):
        out["turns"] = out["turns"] or bool(at.turns)
        if kind == R.REQUEST:
            q, why = P.RecRequest.unpack(p[:P.RecRequest.SIZE]), p[P.RecRequest.SIZE:].decode("utf-8", "replace").split("\0")
            if q.what in (P.RequestWhat.MAKE, P.RequestWhat.RELEASE):
                continue
            if at.ruled:
                asks.append(((q.asker, q.what, q.posture), at.reason, at.why.decode()))
            answered(t, q, why[1] if len(why) > 1 else "")
        elif kind == R.TURN and at.ruled:
            q = P.RecTurn.unpack(p[:P.RecTurn.SIZE])
            asks.append(((q.asker, q.what, q.posture), at.reason, at.why.decode()))
        now = (at.holder, at.asker, at.flags, at.name.decode("utf-8", "replace"))
        if not states or states[-1][1] != now:
            states.append((t, now))
        if kind == R.ACTIVITY:
            a = P.NowActivity.unpack(p[:P.NowActivity.SIZE])
            rec = (a.holder, a.asker, a.flags, p[P.NowActivity.SIZE:].decode("utf-8", "replace").rstrip("\0"))
            if out["turns"]:
                unlike(t, rec, now)
            else:
                said.append((t, rec if rec[3] != "key" else (*rec[:3], None)))  # (what older minds called any wish)
        end = t
    if said:
        i = 0
        for (t, rec), (till, _) in zip(said, said[1:] + [(end + NEAR_US + 1, ())]):
            if till - t <= 2 * NEAR_US:
                out["brief"] += 1
                continue
            while i + 1 < len(states) and states[i + 1][0] <= till - NEAR_US:
                i += 1
            unlike(t, rec, states[i][1])
    return out


def watched(recs: Iterable[tuple[int, int, bytes]], numbers: dict[str, float] | None = None) -> Iterator[
        tuple[int, P.RecExpected, P.RecResidual, P.RecJudged]]:
    """What the watch makes of each reading that has its path and its clock in the records (replay): t_us, its records."""
    for _, t, _, _, made in replay(recs, numbers):
        if made is not None and R.EXPECTED in made:
            yield (t, *(P.RECORDS[k][0].unpack(made[k]) for k in WATCH))


def report(data: bytes, numbers: dict[str, float] | None = None, map_file: bytes = b"") -> dict[str, Any]:
    out: dict[str, Any] = {"readings": 0, "priors": 0, "records": Counter(), "unlike": [], "times": {}, "pack": {}, "moved": 0, "unwatched": 0, "doubts": Counter(),
                           "tracked": {"pictures": 0, "tracks": 0, "begun": 0, "dropped": 0, "says": Counter()}, "tracks_recorded": {"pictures": 0, "tracks": 0},
                           "light": {"pictures": 0, "recorded": 0, "unlike": 0, "asks": Counter()}}
    lit: dict[int, Any] = {}  # SIGHT_LIGHT as he recorded it, by the picture's frame
    at = 0
    seen: dict[tuple[int, int], tuple[int, bytes]] = {}  # (kind, the picture's frame): the record
    made: dict[tuple[int, int], bytes] = {}
    watch: dict[int, bytes] = {}  # the watch's records of the reading at hand
    said: dict[int, tuple[int, bytes]] = {}  # STILL, RANGE as recorded last: at which reading, the record
    now: dict[int, tuple[int, bytes, bytes]] = {}  # ... and as the stages have it: when, the record, the one before it
    sway = b""  # the last one recorded: its PLAN follows
    source = recording.Recording(data)
    checked: dict[int, list[tuple[int, bytes]]] = {}  # CHECKS: when and what, still to be met with its record
    looked: dict[tuple[int, int], tuple[int, bytes]] = {}  # SIGHT's as recorded, by the picture
    whole = bool(source.says["checks"]) and source.must_sense
    out["checks"] = bool(source.says["checks"])
    out["senses"], must = bool(source.says["senses"]), source.must_sense
    out["feels"] = bool(source.says["feels"])
    out["approaches"], comes = [], None  # what came at him, by the bound he goes by and by the measured one (APPROACH)
    touched: list[tuple[int, int, bytes]] = []
    felt_said: list[tuple[int, int, bytes]] = []
    mapped: list[tuple[int, int, bytes]] = []
    mapped_said: list[tuple[int, int, bytes]] = []

    def hold(kind: int, when: int, again: bytes | None, said: bytes | None) -> None:
        """A check's record as the stage makes it again and as he recorded it."""
        name, cls = R(kind).name, P.RECORDS[kind][0]
        out["records"][name] += said is not None
        if again is not None and said is not None:
            a, b = cls.unpack(said), cls.unpack(again)
            if _far(a, b):
                out["unlike"].append({"t_us": when, "record": name, "recorded_replayed": _apart(a, b)})
        elif whole and source.says[{R.SETTLED: "settles", R.HARD_LANDING: "lands"}.get(kind, "checks")]:  # (cut from later in a boot: a window may have begun elsewhere)
            out["unlike"].append({"t_us": when, "record": name, "recorded_replayed": {"recorded": (int(said is not None), int(again is not None))}})

    def ran(stage: int, runs: int, sum_us: int, worst_us: int, over: bool = False) -> None:
        name = P.Stage(stage).name.lower()
        x = out["times"].setdefault(name, {"runs": 0, "sum_us": 0, "worst_us": 0, "over": 0, "budget_us": STAGES[name].budget_us})
        x["runs"], x["sum_us"], x["over"] = x["runs"] + runs, x["sum_us"] + sum_us, x["over"] + over
        x["worst_us"] = max(x["worst_us"], worst_us)

    def untold() -> None:
        """A change the stages make at the reading just done, that is in no record of it."""
        for k, (when, p, before) in now.items():
            if (k in said or must) and said.get(k, (0,))[0] != at and p[2:] != before[2:]:
                out["unlike"].append({"t_us": when, "record": R(k).name, "recorded_replayed": _apart(
                    *(P.RECORDS[k][0].unpack(x) if x else None for x in (said.get(k, (0, b""))[1], p)))})

    for kind, t, p, says, again in replay(records(source), numbers, touched=touched, mapped=mapped, map_file=map_file):
        if kind in TOUCH:
            felt_said.append((int(kind), t, p))
        if kind is not None and of_the_estimator(kind, p):
            mapped_said.append((int(kind), t, p))
        if kind == R.EXPECTED:
            watch = again or {}
            out["unwatched"] += again is None  # its PATH, its tick or its reading is not there
        elif again is not None and any(k in WALK for k in again):
            for k, p_ in again.items():
                theirs = sway if k == R.SWAY else p
                out["records"][R(k).name] += 1
                if theirs != p_:
                    a, b = (STRUCTS[k].unpack(x) for x in (theirs, p_))
                    out["unlike"].append({"t_us": t, "record": R(k).name, "recorded_replayed": _apart(a, b)})
        elif again is not None and R.MOTION in again:
            m = P.RecMotion.unpack(again[R.MOTION])
            made[R.MOTION, m.seq], made[R.BLOCKS, m.seq] = again[R.MOTION], again[R.BLOCKS]
            out["moved"] += 1
            out["doubts"][P.MotionDoubt(m.doubt).name if m.quality == 0 else "used"] += 1
        elif again is not None and R.TRACKS in again:
            # (the tracks of a recording begin where its first whole picture is, his own where he began: counted, not held
            # one to one)
            tr, said_tr = P.RecTracks.unpack(again[R.TRACKS]), out["tracked"]
            said_tr["pictures"] += 1
            said_tr["tracks"] += tr.n
            said_tr["begun"] += tr.begun
            said_tr["dropped"] += tr.dropped
            said_tr["says"][P.TracksSay(tr.say).name] += 1
            # the light of the same picture: what was measured of it is the picture's alone, and is held one to one; what
            # the loop would ask goes by the pictures before as well, which a recording seldom has: counted
            li, was = P.RecSightLight.unpack(again[R.SIGHT_LIGHT]), lit.get(tr.seq)
            out["light"]["pictures"] += 1
            out["light"]["asks"][P.LightWhy(P.RecExpose.unpack(again[R.EXPOSE]).why).name] += 1
            if was is not None:
                out["light"]["recorded"] += 1
                out["light"]["unlike"] += (li.level, li.dark, li.bright, li.clipped) != (was.level, was.dark, was.bright, was.clipped)
        if kind == R.SIGHT_LIGHT:
            lit[P.RecSightLight.unpack(p).seq] = P.RecSightLight.unpack(p)
        if kind == R.TRACKS:
            out["tracks_recorded"]["pictures"] += 1
            out["tracks_recorded"]["tracks"] += P.RecTracks.unpack(p).n
        if kind == R.SWAY:
            sway = p
        for k in CHECKS:
            if again is not None and k in again:
                checked.setdefault(k, []).append((t, again[k]))
        if kind in SIGHT:  # (sight's worker has said it before the MOTION it came with is recorded: met at the end)
            looked[kind, P.RECORDS[kind][0].unpack(p).seq] = t, p
        elif kind in CHECKS:
            waiting = checked.setdefault(kind, [])
            while waiting and waiting[0][1][:2] != p[:2] and any(x[:2] == p[:2] for _, x in waiting):  # (its tick)
                hold(kind, *waiting.pop(0), None)
            hold(kind, t, waiting.pop(0)[1] if waiting and waiting[0][1][:2] == p[:2] else None, p)
        if kind in (R.MOTION, R.BLOCKS):
            seen[kind, P.RECORDS[kind][0].unpack(p).seq] = t, p
        out["priors"] += kind == R.PRIOR
        if says is not None and says.count != at:
            untold()
            at = says.count
            out["readings"] += 1
            d = P.RecBoardDown.unpack(bytes(says.board_down))
            a = P.RecApproach.unpack(bytes(says.approach))
            rush = a.state == P.ApproachState.APPROACHING
            if rush or a.hourly:
                if comes is None:
                    out["approaches"].append(comes := {"t_us": says.at_us, "range_mm": a.range_mm, "left_mm_s": 0, "acted_on": False, "hourly": False})
                comes["left_mm_s"] = max(comes["left_mm_s"], a.closing_mm_s - a.own_mm_s)
                comes["acted_on"], comes["hourly"] = comes["acted_on"] or rush, comes["hourly"] or bool(a.hourly)
            else:
                comes = None
            if says.has_pack:
                e = P.RecPackExpected.unpack(bytes(says.pack_expected))
                off = P.RecPackResidual.unpack(bytes(says.pack_residual)).off_mv
                x = out["pack"].setdefault(P.PackLoad(e.load).name.lower(), {"readings": 0, "sum": 0, "squares": 0, "worst": 0})
                x["readings"] += 1
                x["sum"] += off
                x["squares"] += off * off
                x["worst"] = max(x["worst"], off, key=abs)
            for k in (R.STILL, R.RANGE):
                p_ = bytes(getattr(says, SENSED[k]))
                now[k] = (says.at_us, p_, now[k][1] if k in now else b"" if must else p_)  # (the first is recorded)
        if kind in (R.POSTURE, R.PACK_STATE, R.BATTERY) and says is not None:
            name, fields = ("POSTURE", POSTURE) if kind == R.POSTURE else ("PACK_STATE", PACK_STATE)  # (BATTERY: before it)
            rec = P.RECORDS[kind][0].unpack(p)
            out["records"][name] += 1
            d = {f: (int(getattr(rec, f)), int(getattr(says, f))) for f in fields if getattr(rec, f) != getattr(says, f)}
            if d:
                out["unlike"].append({"t_us": t, "record": name, "recorded_replayed": d})
        elif kind in SENSED and says is not None:
            again_, name = bytes(getattr(says, SENSED[kind])), R(kind).name
            out["records"][name] += 1
            said[kind] = at, p
            if p != again_:
                a, b = (P.RECORDS[kind][0].unpack(x) for x in (p, again_))
                out["unlike"].append({"t_us": t, "record": name, "recorded_replayed": _apart(a, b)})
        elif kind in PACK and says is not None:
            again_, name = bytes(getattr(says, PACK[kind])), R(kind).name
            out["records"][name] += 1
            if p != again_:
                a, b = (P.RECORDS[kind][0].unpack(x) for x in (p, again_))
                out["unlike"].append({"t_us": t, "record": name, "recorded_replayed": _apart(a, b)})
        elif kind in watch:
            out["records"][P.WalkRecord(kind).name] += 1
            if p != watch[kind]:
                a, b = (P.RECORDS[kind][0].unpack(x) for x in (p, watch[kind]))
                out["unlike"].append({"t_us": t, "record": P.WalkRecord(kind).name, "recorded_replayed": _apart(a, b)})
        elif kind == R.TIMES:
            r = P.RecTimes.unpack(p)
            ran(r.stage, r.runs, r.sum_us, r.max_us)
        elif kind == R.TIMING:  # (every run of a stage of the camera's; of the loop's one over its budget, which TIMES leaves out)
            r = P.RecTiming.unpack(p[:P.RecTiming.SIZE])
            if r.result in (P.StageResult.RAN, P.StageResult.OVERRAN):
                ran(r.stage, 1, r.took_us, r.took_us, r.result == P.StageResult.OVERRAN)
    untold()
    for kind, waiting in checked.items():
        for when, p in waiting:
            if kind not in SIGHT:
                hold(kind, when, p, None)
                continue
            when, said = looked.pop((kind, P.RECORDS[kind][0].unpack(p).seq), (when, None))
            hold(kind, when, p, said)
    for (kind, _), (when, p) in looked.items():
        hold(kind, when, None, p)
    for (kind, seq), (t, p) in seen.items():
        cls, again = P.RECORDS[kind][0], made.get((kind, seq))
        a, b = cls.unpack(p), cls.unpack(again) if again is not None else None
        if b is None or a.before != b.before:
            continue  # one of its two pictures is not in the recording
        out["records"][P.WalkRecord(kind).name] += 1
        if p != again:
            out["unlike"].append({"t_us": t, "record": P.WalkRecord(kind).name, "recorded_replayed": _apart(a, b)})
    out["not_run"] = private.not_run(source)
    _mapped(out, mapped_said, [] if "where_now" in out["not_run"] else [m for m in mapped if of_the_estimator(m[0], m[2])], bool(map_file))
    _touches(out, felt_said, touched, must)
    out["owner"] = who = owners(source)
    out["records"]["ACTIVITY"] = who["activities"]
    who["whole"] = bool(source.blocks) and source.blocks[0]["seq"] == 0  # (cut from later on: who had him then is not known)
    if who["turns"] and who["whole"]:  # (else what he was told is made up of other records: said by itself)
        out["unlike"] += who["unlike"] + who["ruled"]
    return out


def _mapped(out: dict[str, Any], said: list[tuple[int, int, bytes]], again: list[tuple[int, int, bytes]], given: bool) -> None:
    """Where he is and the map as he recorded them against the same made again from the recording's TRACKS and the body's
    streams: the estimator's records, one after another in the order it made them. A boot that began with the card's
    map gives the same only when it is gone over with that map (given); without it the two are counted and not held
    against each other."""
    began = next((P.RecMapFile.unpack(p).event for k, _, p in said if k == R.MAP_FILE), None)
    out["map"] = m = {"recorded": len(said), "again": len(again), "began": P.MapFileEvent(began).name if began is not None else None,
                      "held": "where_now" not in out["not_run"] and (began != P.MapFileEvent.LOADED or given), "unlike": 0}
    if not said or not m["held"]:
        return
    # (that there was none to begin with, and why, is the card's to say, not the estimator's)
    said, again = ([x for x in v if x[0] != R.MAP_FILE or P.RecMapFile.unpack(x[2]).event in (P.MapFileEvent.LOADED, P.MapFileEvent.CLEARED)] for v in (said, again))
    for (k, t, p), (k2, _, p2) in zip(said, again):
        out["records"][R(k).name] += 1
        if (k, p) != (k2, p2):
            m["unlike"] += 1
            a, b = P.RECORDS[k][0].unpack(p), P.RECORDS[k2][0].unpack(p2)
            out["unlike"].append({"t_us": t, "record": R(k).name, "recorded_replayed": _apart(a, b) if k == k2 else {"record": (R(k).name, R(k2).name)}})
    if len(said) != len(again):
        out["unlike"].append({"t_us": said[min(len(said), len(again)) - 1][1] if again else said[0][1], "record": "WHERE",
                              "recorded_replayed": {"records": (len(said), len(again))}})


def _touches(out: dict[str, Any], said: list[tuple[int, int, bytes]], again: list[tuple[int, int, bytes]], whole: bool) -> None:
    """The loop of touch as he recorded it against the same made again: TOUCH_EXPECTED where it changes, the seconds'
    TOUCH_RESIDUAL, each PERCEPT; met by their reading. In a recording cut from later on only what he recorded is asked for."""
    made: dict[tuple[int, bytes], list[tuple[int, bytes]]] = {}  # (a tick comes again after 22 minutes)
    last = b""
    for k, t, p in again:
        if k == R.TOUCH_EXPECTED:
            if p[2:] == last:
                continue
            last = p[2:]
        # (a percept by what it is, the others by their reading)
        made.setdefault((k, p[:3] if k == R.PERCEPT else p[:2]), []).append((t, p))
    out["percepts"] = Counter(P.Percept(p[2]).name for (k, _), v in made.items() for _, p in v if k == R.PERCEPT)
    if not out["feels"]:
        return
    for k, t, p in said:
        name, cls = R(k).name, P.RECORDS[k][0]
        out["records"][name] += 1
        at = made.get((k, p[:3] if k == R.PERCEPT else p[:2]))
        q = at.pop(0)[1] if at else None
        if q != p and (q is None or _far(cls.unpack(p), cls.unpack(q))):
            out["unlike"].append({"t_us": t, "record": name, "recorded_replayed":
                                  _apart(cls.unpack(p), cls.unpack(q)) if q else {"recorded": (1, 0)}})
    if whole:
        out["unlike"] += [{"t_us": t, "record": R(k).name, "recorded_replayed": {"recorded": (0, 1)}} for (k, _), v in made.items() for t, _ in v]


def _far(a: Any, b: Any) -> bool:
    """Whether two records of a check differ by more than the last place of a number: the Pi's sine is not the laptop's to the
    last bit."""
    def flat(r: Any) -> list[int]:
        return [x for f in dataclasses.fields(r) for v in [getattr(r, f.name)] for x in (v if isinstance(v, list) else [v])]
    return any(abs(x - y) > 1 for x, y in zip(flat(a), flat(b)))


def _apart(a: Any, b: Any) -> dict[str, tuple[Any, Any]]:
    """The fields that differ (a None: no such record)."""
    return {f: (getattr(a, f, None), getattr(b, f)) for f in b.__dataclass_fields__ if f.islower() and not f.startswith("_") and getattr(a, f, None) != getattr(b, f)}


def _words(d: dict[str, tuple[int, int]]) -> str:
    def say(f: str, v: int) -> str:
        e = {"state": P.EstimateState, "resting": P.EstimateState, "level": P.PackLevel, "holder": P.Activity, "against": P.EstimateState}.get(f)
        return e(v).name if e is not None and v in e._value2member_map_ else str(v)
    return ", ".join(f"{f} differs" if isinstance(a, list) else f"{f} {say(f, a)} recorded, {say(f, b)} replayed" for f, (a, b) in d.items())


def report_text(r: dict[str, Any], most: int = 20) -> str:
    n = sum(r["records"].values())
    out = [f"readings    {r['readings']} through the stages, {r['priors']} changes of what was asked",
           f"records     {', '.join(f'{r["records"][k]} {k}' for k in ('POSTURE', 'STILL', 'RANGE', 'APPROACH', 'PACK_STATE', 'PACK_EXPECTED', 'PACK_RESIDUAL', 'POSTURE_ERROR', 'BOARD_DOWN', 'ACTIVITY', 'EXPECTED', 'RESIDUAL', 'JUDGED', 'PLAN', 'SWAY', 'LEAN', 'HEADING', 'GYRO_OFFSET', 'MOTION', 'BLOCKS', *(c.name for c in (*TOUCH, *CHECKS, *MAP))) if r['records'][k])}: "
           f"{n - len(r['unlike'])} alike, {len(r['unlike'])} not"]
    if not r["senses"]:
        out.append("no STILL, RANGE   the recording is from before them: worked out here, with none of his own to compare")
    if r["percepts"]:
        out.append("percepts    " + ", ".join(f"{k.lower()} {v}" for k, v in r["percepts"].most_common()) + ("" if r["feels"] else
                   ": worked out here (the recording is from before OWN_MOVE: his own moves are taken from his postures and looks)"))
    for load, x in r["pack"].items():
        out.append(f"pack        {load}: {x['readings']} readings, off what the model expects by {x['sum'] / x['readings']:+.0f} mV "
                   f"on average, {(x['squares'] / x['readings']) ** 0.5:.0f} rms, {x['worst']:+d} at most")
    if r["moved"]:
        out.append(f"pictures    {r['moved']} against the one before: {r['doubts']['used']} motions to be used; not: "
                   + (", ".join(f"{k} {v}" for k, v in r["doubts"].most_common() if k != "used") or "none"))
    if (tr := r["tracked"])["pictures"]:
        was = r["tracks_recorded"]
        out.append(f"tracks      {tr['pictures']} whole pictures through points and follow: {tr['tracks'] / tr['pictures']:.0f} tracks a picture, "
                   f"{tr['begun']} begun, {tr['dropped']} dropped; said: " + ", ".join(f"{k} {v}" for k, v in tr["says"].most_common())
                   + (f"; he recorded {was['tracks'] / was['pictures']:.0f} a picture in {was['pictures']}" if was["pictures"] else ""))
    if (li := r["light"])["pictures"]:
        out.append(f"light       {li['pictures']} whole pictures through the stage light"
                   + (f": the brightness he recorded of {li['recorded']} of them (SIGHT_LIGHT), {li['unlike']} not alike" if li["recorded"] else
                      ": he recorded none of it (the recording is from before the mind set the camera)"))
    if (m := r["map"])["recorded"] or m["again"]:
        out.append(f"where       {m['again']} records of where he is and the map made again from the tracks and the body's streams; he recorded {m['recorded']}"
                   + (f": {m['unlike']} not alike" if m["held"] and m["recorded"] else "")
                   + ("" if m["held"] or "where_now" in r["not_run"] else "; not held against each other: he began with the card's map, which is not given (--map FILE)"))
    if r["not_run"]:
        out.append("not run     " + ", ".join(f"{k} (of {', '.join(v)})" for k, v in r["not_run"].items()) + ": what they read is kept outside the repository"
                   + (f"; {r['missing']}" if r.get("missing") else ""))
    if r["unwatched"]:
        out.append(f"watch       {r['unwatched']} readings without their path: not run")
    who = r["owner"]
    if who["turns"] and not who["whole"]:
        out.append("ACTIVITY    not compared: the recording begins later than the boot, and who had him then is not in it")
    if not who["turns"] and who["activities"]:
        out.append(f"no TURN     who had the body, made of its other records: {who['activities']} ACTIVITY compared, "
                   f"{len(who['unlike'])} not alike ({who['brief']} too brief); {who['requests']} requests, "
                   f"{len(who['ruled'])} today's arbiter answers otherwise")
        out += [f"  {u['t_us'] / 1e6:9.3f} s {u['record']}: {_words(u['recorded_replayed'])}" for u in (who["unlike"] + who["ruled"])[:most]]
    if not r["priors"]:
        out.append("no PRIOR    the posture asked is that of the POSTURE records; that he lies with the head down is not known")
    for u in r["unlike"][:most]:
        out.append(f"  {u['t_us'] / 1e6:9.3f} s {u['record']}: {_words(u['recorded_replayed'])}")
    if len(r["unlike"]) > most:
        out.append(f"  ... and {len(r['unlike']) - most} more (--json has all)")
    if came := r["approaches"]:
        out.append(f"approach    {len(came)} came at him, {sum(a['hourly'] for a in came)} by the measured bound (approach_hourly_mm_s) too: "
                   + ", ".join(f"{a['t_us'] / 1e6:.1f} s at {a['left_mm_s']} mm/s" + ("" if a["hourly"] else " (not)") for a in came[:most]))
    for name, x in r["times"].items():
        out.append(f"stage       {name}: {x['runs']} runs, mean {x['sum_us'] / x['runs']:.1f} us, worst {x['worst_us']} us "
                   f"of {x['budget_us']}" + (f"; {x['over']} runs over the budget of the build that ran" if x["over"] else ""))
    return "\n".join(out)


def main(args: argparse.Namespace) -> int:
    try:
        numbers = core.set_of(args.set)
        data, missing = private.whole(flight.read_file(args.file)[1])
        r = {**report(data, numbers, Path(args.map).read_bytes() if args.map else b""), "missing": missing}
    except (OSError, ValueError) as e:
        print(f"stages: {e}", file=sys.stderr)
        return 1
    print(json.dumps(r, indent=1) if args.json else report_text(r))
    return 0
