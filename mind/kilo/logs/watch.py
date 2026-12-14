"""Every trick a flight recording holds, against the one body model's attitude (the mind's watch, on the
laptop), so that the analysis of a boot cannot miss a move that went over again.

Why: a trick can end DONE in the log while he hung 23 deg over to one side and the model had him leaning
the other way. Only a comparison of every play with the model shows it.

A recording with the typed records holds what the mind's watch compared on every reading (its WATCH
records: the attitude it expected, the projection, the room): ``recorded()`` reads that, what ran on Kilo,
and ``judged()`` takes it where it is there. ``judge()`` asks the watch again on the laptop: for recordings
before the typed records, and to ask what today's model would have said (kilo.logs.errors).

What judge() does, per trick play (kilo.logs.events' plays, the POSE keys sent between their start and end,
every TELEMETRY):

1. the model's attitude at each key: the mind's own prediction when the recording has it (its "model"
   MARKs and the keys' attitude, from 2026-12-02 on), else the same predictor asked again on the laptop
   (``kilo.engine.predict``: kernel/mind/engine/predict.h through engine-judge) with the keys' joint
   angles, from the posture he started in (as the mind held it, its POSTURE records; in a recording before
   them, the posture whose predicted attitude is nearest the first reading: start_posture); and from the
   predictor asked again, per frame, what he stands on and how far he can be tipped each way before his
   centre of mass is over its edge (the room; engine/rest.h tilt_room, a landing that way unlimited);
2. between two keys the prediction moves along the key's ease, through the move's knot where the model's
   path bends, and the body answers it as the model's servos do: their dead time (50 ms), then their lag
   (a first-order 70 ms), as the mind's watch has it (tricks/model.h GuardWatch). A move whose keys step
   faster than the servos answer is followed where the body can be, not where the keys jump
   (engine/predict.h: the mind's "model knot=" MARK, or for a recording without it the predictor asked
   again for the knots alone; lying down, the roll comes only once the left front knee is at the
   end of its travel, five sixths of the way through the move);
3. OFF BALANCE, the mind's one rule (tricks/model.h GuardWatch): on either axis the attitude, carried on
   at the error's rate for as long as nothing can act on it yet (``lead()``: the board's correction where
   it takes the error back, else the stop), past the attitudes the move passes through (its ends and its
   knot) by more than the room that way, on WATCH_OVER readings in a row. Behind the move (where the
   model had him a moment ago) is not past it. The worst difference, and the model's verdict (it tips) are reported too. A play
   with no keys (protocol 2 recordings, boots up to 18) has no model to judge it by: its roll from where
   it started is reported.

    python -m kilo.logs tricks FILE.krec [--json]      every trick, OFF BALANCE ones loudly
    python -m kilo.logs summary FILE.krec              ... at the end of the summary
    python -m kilo.logs trick FILE.krec --run N        ... for that run
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass, field
from typing import Any

from kilo.logs import events, flight
from kilo.protocol import kilo_protocol as P

DEAD_TICKS = P.MODEL_SERVO_LAG_MS / P.TICK_MS  # the servos' dead time (then their lag, MODEL_SERVO_TAU_MS)
MAX_FRAMES = 24         # the predictor's frames at once
# The one rule (tricks/model.h GuardWatch), from the spec: what the board's balance takes back and how soon.
WATCH_OVER = 2                                                     # readings in a row past the room
REACH_DEG = float(P.BALANCE_DEFAULTS["max_corr_deg"])              # the correction's clamp
FOLLOW_DPS = P.BALANCE_SLEW_DEG_PER_TICK * 1000.0 / P.TICK_MS      # its slew: 50 deg/s
FILTER_S = -(P.TICK_MS / 1000) / math.log(1 - 2.0 ** -P.BALANCE_LOWPASS_SHIFT)  # its low-pass: 70 ms
SERVO_S = (P.MODEL_SERVO_LAG_MS + P.MODEL_SERVO_TAU_MS) / 1000     # the servos' dead time and lag
BOARD_S = FILTER_S + SERVO_S                                       # the board's correction acts: 190 ms
STOP_S = 1 / P.TELEMETRY_DEFAULT_HZ + P.TICK_MS / 1000 + SERVO_S   # a stop acts (the next reading's): 180 ms
OWN_PATH = ("rear_up",)

@dataclass
class Key:
    tick: int          # unwrapped body tick
    flags: int
    angles: list       # eleven whole degrees, canonical order (-128: left to the posture)
    pitch: int         # a16, as sent
    roll: int


@dataclass
class Play:
    name: str
    t_us: int
    end_us: int | None = None
    reason: str = "?"
    mirrored: bool = False
    base_tick: int | None = None
    keys: list[Key] = field(default_factory=list)
    telemetry: list[tuple[int, Any]] = field(default_factory=list)
    model: dict[str, Any] = field(default_factory=dict)  # the mind's "model" marks (deg; knot: frame -> (u, p, r))
    path: list[float] = field(default_factory=list)  # a move's own path, its "path predicted=" mark (nose up, deg)
    watch: dict[str, Any] = field(default_factory=dict)          # what the mind's watch saw at worst (events verdict)
    samples: list[Any] = field(default_factory=list)  # each reading the mind's watch compared (events.WatchSample)
    event: Any = None  # the play as kilo.logs.events reads it (its run, who asked, why it stopped and ended)
    start: str | None = None  # the posture it starts from as the mind held it (its POSTURE records), None without


def _reason(p: Play) -> str:
    """How the play ended for a reader: its end (DONE, STOPPED, FELL ...), and REPLACED for a stop a newer key's
    move asked (PLAY_STOP cause REPLACED, host.walk_format 7): ended the safe way, nothing about his balance."""
    if p.reason == "STOPPED" and p.event is not None and p.event.stop_cause == "REPLACED":
        return "REPLACED"
    return p.reason


def _unwrap(t16: int, near: int) -> int:
    return near + ((t16 - near + 0x8000) & 0xFFFF) - 0x8000


def plays(s: flight.Stream) -> list[Play]:
    """The trick plays in a recording (kilo.logs.events: the typed records, or the old recordings' lines),
    each with its POSE keys, its TELEMETRY (from the play to its end, and 0.5 s after), the mind's model
    MARKs and, in a typed recording, what its watch compared on each reading."""
    out: list[Play] = []
    for e in events.plays(s):
        if e.play_us is None:
            continue  # refused or failed before it played
        p = Play(e.trick, e.play_us, e.end_us, e.reason if e.end_us is not None else "?", e.mirror, e.base_tick)
        p.watch = e.verdict or {}
        p.event = e
        out.append(p)
    samples = events.watch(s)
    all_tel = s.telemetry()
    held = events.postures(s)
    for p in out:
        p.start = recorded_start(held, p.t_us)
        end = p.end_us if p.end_us is not None else p.t_us + 30_000_000
        p.samples = [w for w in samples if p.t_us <= w.t_us <= end]
        tel = [(t, m) for t, m in all_tel if p.t_us - 200_000 <= t <= end + 500_000]
        p.telemetry = tel
        near = tel[0][1].tick if tel else (p.base_tick or 0)
        for f in s.frames:
            if f.direction == "tx" and isinstance(f.msg, P.Pose) and p.t_us - 100_000 <= f.t_us <= end:
                k = f.msg
                if (k.flags & 0x0F) != 0x0F:
                    continue  # a walk's feet: not a trick's
                ang = [(-128 if v == -32768 else round(v / 16)) for v in k.head]
                ang += [round(k.leg[2 * leg] / 16) for leg in range(4)]
                ang += [round(k.leg[2 * leg + 1] / 16) for leg in range(4)]
                p.keys.append(Key(_unwrap(k.tick, near), k.flags, ang, k.pitch, k.roll))
        for mk in s.marks:
            if p.t_us - 100_000 <= mk.t_us <= end + 100_000:
                if mk.word == "model":
                    for kk, v in mk.fields.items():
                        if kk in ("pitch", "roll", "wide"):
                            p.model[kk] = [int(x) / 10 for x in v.split(",") if x.strip().lstrip("-").isdigit()]
                        elif kk == "knot":  # frame:thousandths of the way:pitch:roll (tenths), the bent moves only
                            p.model["knot"] = {int(f): (int(u) / 1000, int(a) / 10, int(b) / 10)
                                               for f, u, a, b in (x.split(":") for x in v.split(",") if x.count(":") == 3)}
                elif mk.word == "path" and "predicted" in mk.fields:
                    p.path = [int(x) / 10 for x in mk.fields["predicted"].split(",") if x.strip().lstrip("-").isdigit()]
    return out


def _frames(keys: list[Key]) -> list[tuple[int, int, int, list]]:
    """The keys as the predictor's frames: a pose per change (a hold's key is the same pose), its move's
    ticks, eased or not."""
    out: list[tuple[int, int, int, list]] = []
    prev_tick = keys[0].tick - 1 if keys else 0
    for k in keys:
        dur = max(1, k.tick - prev_tick)
        prev_tick = k.tick
        if out and out[-1][3] == k.angles:
            d, h, fl, a = out[-1]
            out[-1] = (d, h + dur, fl, a)
            continue
        out.append((dur, 0, 1 if k.flags & int(P.PoseFlags.EASE) else 0, k.angles))
    return out


def recorded_start(held: list[Any], t_us: int) -> str | None:
    """The posture a move starts from as the mind held it just before (kilo.logs.events.postures: what the
    state estimate had him, else what was asked), None when the recording has no POSTURE records (host
    walk_format before 6) or neither names one."""
    e = events.posture_at(held, t_us - 1)
    if e is None:
        return None
    if e.is_posture() is not None:
        return e.is_posture()
    return {"stand": "stand", "stance": "stand", "sit": "sit", "rest": "rest"}.get(e.posture or "")


def start_posture(nose_up: float, roll: float) -> str:
    """The posture a move starts from by its first reading, for a recording without the mind's own
    (recorded_start): the one whose attitude the model predicts (kilo_protocol POSTURE_ATTITUDE: on Kilo
    REST has the right side 8 deg down, the left front knee short of its pose) is nearest."""
    names = ("stand", "sit", "rest")
    return min(names, key=lambda n: math.hypot(nose_up + P.POSTURE_ATTITUDE[n][0], roll - P.POSTURE_ATTITUDE[n][1]))


def _key_frames(keys: list[Key]) -> list[int]:
    """Each key's frame (a pose per change)."""
    idx, f = [], -1
    prev = None
    for k in keys:
        if prev is None or k.angles != prev:
            f += 1
        idx.append(f)
        prev = k.angles
    return idx


Pred = tuple[float, float, Any, int, Any]  # TELEMETRY pitch, roll (deg), the knot into it or None, the support, the room


def _asked(p: Play, start: str | None) -> tuple[list[dict[str, Any]], dict[str, Any]]:
    """The predictor asked again for the keys' frames (in chunks of MAX_FRAMES): its frames, its verdict,
    and the numbers the mind's watch MARK carries (``numbers``: the least margin, mm, and its frame; the most a
    leg servo carries, kg cm, which (canonical id) and the seconds past hold_kgcm)."""
    from kilo import engine

    frames = _frames(p.keys)
    out: list[dict[str, Any]] = []
    verdict: dict[str, Any] = {"source": "the predictor, asked again (engine-judge)", "tips": False}
    nums: dict[str, Any] = {"margin": None, "margin_frame": None, "load_kgcm": 0.0, "load_joint": None,
                            "over_s": 0.0}
    first = True
    for lo in range(0, len(frames), MAX_FRAMES):
        chunk = frames[lo:lo + MAX_FRAMES]
        frm: Any = start if first else frames[lo - 1][3]
        r = engine.predict(frames=chunk, start=frm, mirror=False)
        if r.get("tips") and not verdict["tips"]:
            verdict.update(tips=True, why=r.get("why"), at_frame=lo + int(r.get("margin_frame", 0)))
        if r.get("margin") is not None and (nums["margin"] is None or r["margin"] < nums["margin"]):
            nums["margin"], nums["margin_frame"] = r["margin"], lo + int(r.get("margin_frame", 0))
        if r.get("load_kgcm", 0.0) > nums["load_kgcm"]:
            nums["load_kgcm"], nums["load_joint"] = r["load_kgcm"], r.get("load_joint")
        nums["over_s"] += r.get("over_s", 0.0)
        first = False
        out += r["frames"]
    verdict["numbers"] = nums
    return out, verdict


def predict_keys(p: Play, start: str | None) -> tuple[list[Pred], dict[str, Any]]:
    """(per key: TELEMETRY pitch, roll, deg, the knot of the move into it, what he stands on (POSE support
    bits) and the room each way) and the predictor's verdict, from the recording's own prediction or the
    predictor asked again (the support and the room always the predictor's, asked again: no recording
    carries them). A knot belongs to the first key of its frame, the move into it. A move with its own path
    sent before POSE carried more than 30 deg (protocol 3.1): its keys at 30 nose up carry the path's stand
    instead (its "path predicted=" mark; the stand's frames all have the one value)."""
    idx = _key_frames(p.keys)
    first_of = [i == 0 or idx[i] != idx[i - 1] for i in range(len(idx))]
    per_frame, verdict = _asked(p, start)
    sup = [f.get("support", 0) for f in per_frame]
    room = [f.get("room") for f in per_frame]
    if p.model.get("pitch") and p.keys and all(k.pitch or k.roll for k in p.keys[:1]):
        mine: dict[str, Any] = {"source": "the mind's, the room the predictor's asked again"}
        mine.update({k: v for k, v in verdict.items() if k != "source"})
        knots = p.model.get("knot")
        if knots is None:  # recorded before the knots (boots up to 23): the predictor's, asked again
            knots = {f: x["knot"] for f, x in enumerate(per_frame) if x.get("knot")}
        elif idx and idx[-1] + 1 != len(p.model["pitch"]):
            knots = {}  # the keys' poses are not the trick's frames one to one (a loop played out): not placed
        stand = max(p.path) if p.path else None
        out = []
        for i, k in enumerate(p.keys):
            pitch = k.pitch / 16
            if stand is not None and stand > 30 and abs(k.pitch) == 30 * 16:
                pitch = -stand
            out.append((pitch, k.roll / 16, knots.get(idx[i]) if first_of[i] else None, sup[idx[i]], room[idx[i]]))
        return out, mine
    return [(per_frame[i]["pitch"], per_frame[i]["roll"], per_frame[i].get("knot") if first_of[n] else None,
             sup[i], room[i]) for n, i in enumerate(idx)], verdict


def corrects(support: int, axis: int) -> bool:
    """The board's balance corrects this axis (0 roll, 1 pitch) on this support (POSE support bits): all four
    feet both, a hind foot and no front one the roll alone, anything else neither (held, or nothing)."""
    front = support & (int(P.SupportFlags.LF) | int(P.SupportFlags.RF))
    hind = support & (int(P.SupportFlags.RB) | int(P.SupportFlags.LB))
    four = (support & 0xF) == 0xF
    return four or (axis == 0 and bool(hind) and not front)


def lead(err: float, rate: float, support: int, axis: int) -> tuple[float, bool]:
    """How long the error goes on at its rate before anything acts on it (s), and whether the board takes it
    back: where it corrects this axis, the error within its reach and its rate within what the correction
    follows, its low-pass and the servos (BOARD_S); else the stop's (STOP_S)."""
    takes = corrects(support, axis) and abs(err) <= REACH_DEG and abs(rate) <= FOLLOW_DPS
    return (BOARD_S if takes else STOP_S), takes


def room_that_way(room: Any, axis: int, ahead: float) -> float:
    """The room (deg) the way the error `ahead` goes on this axis; none known: unlimited."""
    if not room:
        return 90.0
    return room[(0 if ahead >= 0 else 1) + 2 * axis]


def judge(p: Play, over: int = WATCH_OVER, rows: list[dict[str, Any]] | None = None) -> dict[str, Any]:
    """The play against the model: the worst difference, OFF BALANCE (when, how far, the room it passed),
    the verdict. ``rows``, when given, gets each reading's comparison (its tick, the model's attitude and
    the rule's projection), as the mind's WATCH records hold it."""
    tel = [(t, m) for t, m in p.telemetry if p.end_us is None or t <= p.end_us]
    out: dict[str, Any] = {"trick": p.name, "reason": _reason(p), "t_us": p.t_us, "keys": len(p.keys),
                           "readings": len(tel), "off_balance": False}
    if p.watch:
        out["mind_watch"] = p.watch
    if not tel:
        return out
    t0 = tel[0][1]
    nose0 = -t0.pitch / 16
    out["start"] = {"nose_up": round(nose0, 1), "roll": round(t0.roll / 16, 1)}
    if not p.keys:  # no prediction possible: the roll from its start
        worst = max(tel, key=lambda r: abs(r[1].roll / 16 - t0.roll / 16))
        d = worst[1].roll / 16 - t0.roll / 16
        out.update(source="none (no POSE keys): the roll from its start, not judged", worst=round(abs(d), 1),
                   worst_roll=round(worst[1].roll / 16, 1), worst_at_s=round((worst[0] - p.t_us) / 1e6, 2))
        return out
    if any(k.flags & int(P.PoseFlags.FALL_OK) for k in p.keys):
        out["source"] = "a get-up from lying: not watched (its gates are its closed loop)"
        return out
    start = p.start or start_posture(nose0, t0.roll / 16)
    try:
        pred, verdict = predict_keys(p, start)
    except Exception as e:  # noqa: BLE001 - no engine-judge here: say so, judge nothing
        out["source"] = f"no prediction ({e})"
        return out
    out.update(verdict)
    if out.get("tips") and (p.name in OWN_PATH or any(k.flags & int(P.PoseFlags.FALL_OK) for k in p.keys)):
        # the mind does not refuse these (tricks/player.h): the verdict is the corners' rock, for the record
        out["tips"] = False
        out["corners_note"] = verdict.get("why")
    keys = p.keys
    run = 0
    onset = None
    worst: dict[str, Any] | None = None
    prev: tuple[float, float, float] | None = None  # the last reading's time (s) and errors (nose down, roll)
    axes: dict[str, dict[str, Any]] = {"nose_up": {"worst": 0.0, "at_s": 0.0, "sq": 0.0},
                                       "roll": {"worst": 0.0, "at_s": 0.0, "sq": 0.0}}
    def path(at: float) -> tuple[float, float, int, int]:
        """The model's TELEMETRY pitch and roll at tick `at` (as commanded: from the key before, or the first
        reading, to the next along its ease), the key it moves to, and what the board balances through there."""
        j = next((i for i, k in enumerate(keys) if k.tick > at), None)
        if j is None:
            return pred[-1][0], pred[-1][1], len(keys) - 1, pred[-1][3]
        a = (-nose0 if j == 0 else pred[j - 1][0], t0.roll / 16 if j == 0 else pred[j - 1][1])
        b = (pred[j][0], pred[j][1])
        prev_tick = keys[j - 1].tick if j > 0 else (p.base_tick and _unwrap(p.base_tick, keys[0].tick)) or keys[0].tick - 1
        span = max(1, keys[j].tick - prev_tick)
        u = min(1.0, max(0.0, (at - prev_tick) / span))
        if keys[j].flags & int(P.PoseFlags.EASE):
            u = (1 - math.cos(math.pi * u)) / 2
        kn = pred[j][2]
        if kn is not None:  # the move's knot (tricks/model.cpp GuardWatch::path_at): through it
            ku = kn[0]
            if u <= ku:
                b, u = (kn[1], kn[2]), u / ku
            else:
                a, u = (kn[1], kn[2]), (u - ku) / (1 - ku)
        # what the board balances through: what both keys of the segment declare
        return (a[0] + (b[0] - a[0]) * u, a[1] + (b[1] - a[1]) * u, j,
                pred[j][3] & (pred[j - 1][3] if j > 0 else pred[j][3]))

    def span(j: int) -> tuple[tuple[float, float], tuple[float, float]]:
        """The attitudes the model passes through in the move into key j (roll, pitch: low, high): its ends
        and its knot."""
        r = [t0.roll / 16 if j == 0 else pred[j - 1][1], pred[j][1]]
        q = [-nose0 if j == 0 else pred[j - 1][0], pred[j][0]]
        if pred[j][2] is not None:
            q.append(pred[j][2][1])
            r.append(pred[j][2][2])
        return (min(r), max(r)), (min(q), max(q))

    # the body's answer to that path: the servos' dead time, then their lag (first order), stepped in quarter ticks
    frame_of = _key_frames(keys)
    per_frame: dict[int, list[float]] = {}  # frame -> [readings, sum nose up error, sum roll error]
    fx: float | None = None
    fy = (0.0, 0.0)
    for t, m in tel:
        x = _unwrap(m.tick, keys[0].tick) - DEAD_TICKS
        if fx is None:
            fy, fx = path(x)[:2], x
        while fx < x:
            dt = min(0.25, x - fx)
            fx += dt
            c, k = path(fx)[:2], 1 - math.exp(-dt * P.TICK_MS / P.MODEL_SERVO_TAU_MS)
            fy = (fy[0] + (c[0] - fy[0]) * k, fy[1] + (c[1] - fy[1]) * k)
        mp, mr = fy
        _, _, jj, support = path(x)
        ranges = span(jj)
        room = pred[jj][4]
        dn = (-m.pitch / 16) - (-mp)
        dr = m.roll / 16 - mr
        d = max(abs(dn), abs(dr))
        if onset is None:  # up to where it went off balance: after it, the stop's and the fall's
            pf = per_frame.setdefault(frame_of[jj], [0, 0.0, 0.0])
            pf[0] += 1
            pf[1] += dn
            pf[2] += dr
        for ax, v in (("nose_up", dn), ("roll", dr)):
            a = axes[ax]
            a["sq"] += v * v
            if abs(v) > abs(a["worst"]):
                a["worst"], a["at_s"] = round(v, 1), round((t - p.t_us) / 1e6, 2)
        row = {"at_s": round((t - p.t_us) / 1e6, 2), "roll": round(m.roll / 16, 1), "model_roll": round(mr, 1),
               "nose_up": round(-m.pitch / 16, 1), "model_nose_up": round(-mp, 1), "off": round(d, 1)}
        if worst is None or d > worst["off"]:
            worst = row
        # the rule: each axis's error (TELEMETRY's: roll, pitch nose down), carried on at its rate until
        # anything can act on it, past the attitudes the move passes through by more than the room that way
        ts = t / 1e6
        errs = (dr, -dn)
        meas = (m.roll / 16, m.pitch / 16)
        past = None
        for axis in (0, 1):
            e = errs[axis]
            rate = (e - prev[1 + axis]) / (ts - prev[0]) if prev is not None and ts > prev[0] else 0.0
            ld, takes = lead(e, rate, support, axis)
            q = meas[axis] + rate * ld
            lo, hi = ranges[axis]
            ahead = q - hi if q > hi else q - lo if q < lo else 0.0
            r = room_that_way(room, axis, ahead)
            if abs(ahead) > r and past is None:
                past = {"axis": "roll" if axis == 0 else "pitch", "error": round(e, 1), "rate": round(rate, 1),
                        "ahead": round(ahead, 1), "room": round(r, 1), "lead_s": round(ld, 2),
                        "board_takes_back": takes, "support": support}
        prev = (ts, errs[0], errs[1])
        if rows is not None:
            rows.append(dict(row, tick=m.tick, frame=frame_of[jj], past=past is not None))
        if past is not None:
            run += 1
            if run >= over and onset is None:
                onset = dict(row, **past)
        else:
            run = 0
    out["worst"] = worst
    # each axis on its own (measured - model, deg): the largest (signed, and when) and the rms over the play
    for a in axes.values():
        a["rms"] = round(math.sqrt(a.pop("sq") / len(tel)), 2)
    out["axes"] = axes
    # each frame (the readings while the model moves into it and holds it, up to where the play went off
    # balance): the mean measured - model per axis
    out["frames"] = [{"frame": f, "readings": n, "nose_up": round(a / n, 2), "roll": round(b / n, 2)}
                     for f, (n, a, b) in sorted(per_frame.items())]
    if onset is not None:
        out["off_balance"] = True
        out["onset"] = onset
    return out


def recorded(p: Play) -> dict[str, Any]:
    """The play as the mind's watch judged it on Kilo: its recorded samples (events.WatchSample: what it
    expected, the projection, the room) against the TELEMETRY each judged, in judge()'s terms. After a stop
    the watch goes on comparing the readings with the stopped move's path while the way down plays: those
    readings count for OFF BALANCE (the rule judged them) but not in the differences from the model."""
    tel = {m.tick: (t, m) for t, m in p.telemetry}
    stop = p.event.stop_us if p.event is not None and p.event.stop_us is not None else None
    out: dict[str, Any] = {"trick": p.name, "reason": _reason(p), "t_us": p.t_us, "keys": len(p.keys),
                           "readings": 0, "off_balance": False, "source": "the mind's watch, as it ran on Kilo"}
    if p.watch:
        out["mind_watch"] = p.watch
    axes: dict[str, dict[str, Any]] = {"nose_up": {"worst": 0.0, "at_s": 0.0, "sq": 0.0},
                                       "roll": {"worst": 0.0, "at_s": 0.0, "sq": 0.0}}
    per_frame: dict[int, list[float]] = {}
    worst: dict[str, Any] | None = None
    onset: dict[str, Any] | None = None
    prev: tuple[float, float, float] | None = None
    n = k = 0  # the readings judged, and compared with the move's path (up to a stop)
    for w in p.samples:
        tm = tel.get(w.tick)
        if tm is None:
            continue
        t, m = tm
        n += 1
        dn = (-m.pitch / 16) - w.nose_model
        dr = m.roll / 16 - w.roll_model
        d = max(abs(dn), abs(dr))
        compared = stop is None or t <= stop
        if onset is None and compared:
            pf = per_frame.setdefault(w.frame, [0, 0.0, 0.0])
            pf[0] += 1
            pf[1] += dn
            pf[2] += dr
        for ax, v in (("nose_up", dn), ("roll", dr)) if compared else ():
            a = axes[ax]
            a["sq"] += v * v
            if abs(v) > abs(a["worst"]):
                a["worst"], a["at_s"] = round(v, 1), round((t - p.t_us) / 1e6, 2)
        k += compared
        row = {"at_s": round((t - p.t_us) / 1e6, 2), "roll": round(m.roll / 16, 1), "model_roll": round(w.roll_model, 1),
               "nose_up": round(-m.pitch / 16, 1), "model_nose_up": round(w.nose_model, 1), "off": round(d, 1),
               "frame": w.frame}
        if w.watched and compared and (worst is None or d > worst["off"]):
            worst = row
        ts, errs = w.watch_ms / 1000, (dr, -dn)
        if w.past and w.over >= WATCH_OVER and onset is None and not w.own_band:
            axis = 0 if abs(w.ahead_roll) > w.room_roll else 1
            ahead = (w.ahead_roll, w.ahead_pitch)[axis]
            rate = (errs[axis] - prev[1 + axis]) / (ts - prev[0]) if prev is not None and ts > prev[0] else 0.0
            takes = (w.takes_roll, w.takes_pitch)[axis]
            onset = dict(row, axis="roll" if axis == 0 else "pitch", error=round(errs[axis], 1), rate=round(rate, 1),
                         ahead=round(ahead, 1), room=round((w.room_roll, w.room_pitch)[axis], 1),
                         lead_s=round(BOARD_S if takes else STOP_S, 2), board_takes_back=takes)
        prev = (ts, errs[0], errs[1])
    out["readings"] = n
    if n == 0:
        return out
    out["worst"] = worst
    for a in axes.values():
        a["rms"] = round(math.sqrt(a.pop("sq") / max(1, k)), 2)
    out["axes"] = axes
    out["frames"] = [{"frame": f, "readings": c, "nose_up": round(a / c, 2), "roll": round(b / c, 2)}
                     for f, (c, a, b) in sorted(per_frame.items())]
    if onset is not None:
        out["off_balance"] = True
        out["onset"] = onset
    return out


def judged(p: Play) -> dict[str, Any]:
    """What ran on Kilo where the recording has it (the mind's watch samples: recorded()), else the watch
    asked again on the laptop (judge()). judge() alone answers what today's model would have said."""
    return recorded(p) if p.samples else judge(p)


def judge_all(s: flight.Stream) -> list[dict[str, Any]]:
    res = []
    for p in plays(s):
        j = judged(p)
        j["t_s"] = round(s.uptime_s(p.t_us), 2)
        res.append(j)
    return res


def format_report(rs: list[dict[str, Any]], path: str = "") -> str:
    off = [r for r in rs if r.get("off_balance")]
    tips = [r for r in rs if r.get("tips")]
    L = [f"{path}: {len(rs)} trick plays, {len(off)} OFF BALANCE, {len(tips)} the model says tip him over"
         + ("" if not off else "   <<<<<<<<<< OFF BALANCE")]
    for r in rs:
        w = r.get("worst") or {}
        tag = "OFF BALANCE" if r.get("off_balance") else "ok" if w else "-"
        line = f"  {r.get('t_s', 0):8.2f}s  {r['trick']:26s} {r['reason']:9s} {tag:11s}"
        if isinstance(w, dict) and w:
            line += (f" worst {w['off']:.1f} deg off at +{w['at_s']:.2f}s: roll {w['roll']:+.1f} (model "
                     f"{w['model_roll']:+.1f}), nose up {w['nose_up']:+.1f} (model {w['model_nose_up']:+.1f})")
        elif "worst" in r:
            line += f" roll {r.get('worst_roll', 0):+.1f} at +{r.get('worst_at_s', 0):.2f}s ({r.get('source')})"
        elif r.get("source"):
            line += f" {r['source']}"
        if r.get("tips"):
            line += f"; THE MODEL SAYS HE TIPS: {r.get('why')}"
        L.append(line)
        if r.get("off_balance") and r.get("onset"):
            o = r["onset"]
            L.append(f"  {'':8s}   !!! OFF BALANCE at +{o['at_s']:.2f}s: roll {o['roll']:+.1f} against the model's "
                     f"{o['model_roll']:+.1f}, nose up {o['nose_up']:+.1f} against {o['model_nose_up']:+.1f}: the "
                     f"{o['axis']} {o['error']:+.1f} deg off at {o['rate']:+.0f} deg/s, {o['ahead']:+.1f} in "
                     f"{o['lead_s']:.2f} s, past its room {o['room']:.1f}")
    return "\n".join(L)


def to_json(rs: list[dict[str, Any]]) -> str:
    return json.dumps(rs, indent=1, default=str)


@dataclass
class Reading:
    """The TELEMETRY fields the watch reads (a fixture's)."""
    tick: int
    pitch: int
    roll: int


def to_fixture(p: Play, note: str = "") -> dict[str, Any]:
    """A play as a small JSON fixture (mind/tests/fixtures/): its keys and its readings' tick, pitch, roll."""
    return {"note": note, "name": p.name, "t_us": p.t_us, "end_us": p.end_us, "reason": p.reason,
            "base_tick": p.base_tick, "mirrored": p.mirrored,
            "keys": [[k.tick, k.flags, k.angles, k.pitch, k.roll] for k in p.keys],
            "telemetry": [[t, m.tick, m.pitch, m.roll] for t, m in p.telemetry]}


def from_fixture(d: dict[str, Any]) -> Play:
    p = Play(d["name"], d["t_us"], d["end_us"], d["reason"], d["mirrored"], d["base_tick"])
    p.keys = [Key(k[0], k[1], list(k[2]), k[3], k[4]) for k in d["keys"]]
    p.telemetry = [(t, Reading(tick, pitch, roll)) for t, tick, pitch, roll in d["telemetry"]]
    return p
