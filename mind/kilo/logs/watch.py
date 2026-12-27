"""Every trick a flight recording holds, against the one body model's attitude (the mind's watch, on the
laptop), so that the analysis of a boot cannot miss a move that went over again.

Why: a trick can end DONE in the log while he hung 23 deg over to one side and the model had him leaning
the other way. Only a comparison of every play with the model shows it.

A recording with the typed records holds what the mind's watch compared on every reading (its WATCH
records: the attitude it expected, the projection, the room): ``recorded()`` reads that, what ran on Kilo,
and ``judged()`` takes it where it is there. ``judge()`` asks the watch again on the laptop: for recordings
before the typed records, and to ask what today's model would have said (kilo.logs.errors).

What judge() does, per trick play (kilo.logs.events' plays, the POSE keys sent between their start and end,
every TELEMETRY): the model's attitude at each key is the mind's own prediction when the recording has it (its
"model" MARKs and the keys' attitude), else the same predictor asked again (``kilo.engine.predict``) with the
keys' joint angles, from the posture he started in (as the mind held it, its POSTURE records; in a recording
before them, the posture whose predicted attitude is nearest the first reading: start_posture); what he stands
on and the room each way are always the predictor's, asked again. Those frames and the readings go to the mind's
own watch (``kilo.engine.watch``: kernel/mind/tricks/model.h GuardWatch, which says what the rule is), whose
answer per reading is what a WATCH record holds. From there both ways are one: ``recorded()``'s table.

A play with no keys (protocol 2 recordings, boots up to 18) has no model to judge it by: its roll from where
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

MAX_FRAMES = 24         # the predictor's frames at once
WATCH_OVER = P.LOOP_WATCH_OVER_READINGS  # readings in a row past the room: OFF BALANCE
OWN_PATH = ("rear_up",)
NO_EDGE = (90.0,) * 4   # the room each way (deg) where the predictor gives none: no edge to pass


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
    verdict: dict[str, Any] = {"source": "the predictor, asked again", "tips": False}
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


def judge(p: Play) -> dict[str, Any]:
    """The play against the model: the mind's watch asked again on the laptop, its samples in recorded()'s
    table, with the predictor's verdict."""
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
    try:
        pred, verdict = predict_keys(p, p.start or start_posture(nose0, t0.roll / 16))
        samples = asked_again(p, pred, tel)
    except (RuntimeError, ValueError) as e:  # no core library here, or no move the watch can hold: judge nothing
        out["source"] = f"no prediction ({e})"
        return out
    out.update(verdict)
    if out.get("tips") and p.name in OWN_PATH:
        # the mind does not refuse these (tricks/player.h): the verdict is the corners' rock, for the record
        out["tips"] = False
        out["corners_note"] = verdict.get("why")
    out.update(_table(p, samples, tel, None))
    return out


def asked_again(p: Play, pred: list[Pred], tel: list[tuple[int, Any]]) -> list[events.WatchSample]:
    """What the mind's watch says of the play's readings on this prediction (predict_keys')."""
    from kilo import engine

    base = _unwrap(p.base_tick, p.keys[0].tick) if p.base_tick else p.keys[0].tick - 1
    frames: list[dict[str, Any]] = []
    at = base
    for k, f, (pitch, roll, knot, support, room) in zip(p.keys, _key_frames(p.keys), pred):
        ticks, at = max(1, k.tick - at), k.tick
        if f < len(frames):  # the hold's key: the frame's pose again
            frames[f]["hold"] += ticks
            continue
        u, kp, kr = knot or (0.0, 0.0, 0.0)
        frames.append({"dur": ticks, "hold": 0, "eased": int(bool(k.flags & int(P.PoseFlags.EASE))),
                       "support": support, "pitch": pitch, "roll": roll, "knot_u": u, "knot_pitch": kp,
                       "knot_roll": kr, "room": room or NO_EDGE})
    seen = engine.watch(frames, [(_unwrap(m.tick, base) - base, m.tick, m.pitch, m.roll) for _, m in tel])
    return [events.watch_sample(t, w) for (t, _), w in zip(tel, seen)]


def recorded(p: Play) -> dict[str, Any]:
    """The play as the mind's watch judged it on Kilo: its recorded samples. After a stop
    the watch goes on comparing the readings with the stopped move's path while the way down plays: those
    readings count for OFF BALANCE (the rule judged them) but not in the differences from the model."""
    stop = p.event.stop_us if p.event is not None and p.event.stop_us is not None else None
    out: dict[str, Any] = {"trick": p.name, "reason": _reason(p), "t_us": p.t_us, "keys": len(p.keys),
                           "off_balance": False, "source": "the mind's watch, as it ran on Kilo"}
    if p.watch:
        out["mind_watch"] = p.watch
    out.update(_table(p, p.samples, p.telemetry, stop))
    return out


def _table(p: Play, samples: list[events.WatchSample], telemetry: list[tuple[int, Any]], stop: int | None) -> dict:
    """The watch's samples against the TELEMETRY each judged: the worst difference from the model, each axis's
    (measured - model, deg: the largest, signed, and when; the rms over the play), each frame's mean (the readings
    while the model moves into it and holds it, up to where the play went off balance), and OFF BALANCE: when, how
    far, the room it passed."""
    from kilo import engine

    acts = engine.acts_in()
    tel = {m.tick: (t, m) for t, m in telemetry}
    out: dict[str, Any] = {}
    axes: dict[str, dict[str, Any]] = {"nose_up": {"worst": 0.0, "at_s": 0.0, "sq": 0.0},
                                       "roll": {"worst": 0.0, "at_s": 0.0, "sq": 0.0}}
    per_frame: dict[int, list[float]] = {}
    worst: dict[str, Any] | None = None
    onset: dict[str, Any] | None = None
    prev: tuple[float, float, float] | None = None
    n = k = 0  # the readings judged, and compared with the move's path (up to a stop)
    for w in samples:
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
                         lead_s=round(acts.board_s if takes else acts.stop_s, 2), board_takes_back=takes)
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
