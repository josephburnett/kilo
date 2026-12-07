"""Every trick a flight recording holds, against the one body model's attitude (the mind's watch, on the
laptop), so that the analysis of a boot cannot miss a move that went over again.

Why: a trick can end DONE in the log while he hung 23 deg over to one side and the model had him leaning
the other way. Only a comparison of every play with the model shows it.

What it does, per trick play (the mind's "trick NAME: playing ..." and end lines, the POSE keys sent
between them, every TELEMETRY):

1. the model's attitude at each key: the mind's own prediction when the recording has it (its "model"
   MARKs and the keys' attitude, from 2026-12-02 on), else the same predictor asked again on the laptop
   (``kilo.engine.predict``: kernel/mind/engine/predict.h through engine-judge) with the keys' joint
   angles, from the posture he started in (sitting when the nose was up more than 15 deg);
2. between two keys the prediction moves along the key's ease, kLagTicks (120 ms) late, as the mind's
   watch has it (tricks/model.h GuardWatch), through the move's knot where the model's path bends
   (engine/predict.h: the mind's "model knot=" MARK, or for a recording without it the predictor asked
   again for the knots alone; lying down, the roll comes only once the left front knee is at the
   end of its travel, five sixths of the way through the move);
3. OFF BALANCE: WATCH_OVER readings in a row with roll or nose up more than BAND_DEG (plus the
   prediction's widening for that key) off the model. The worst difference, and the model's verdict
   (it tips) are reported too. A play with no keys (protocol 2 recordings, boots up to 18) is judged
   by its roll alone: more than BAND_DEG from where it started.

    python -m kilo.logs tricks FILE.krec [--json]      every trick, OFF BALANCE ones loudly
    python -m kilo.logs summary FILE.krec              ... at the end of the summary
    python -m kilo.logs trick FILE.krec --run N        ... for that run
"""

from __future__ import annotations

import json
import math
import re
from dataclasses import dataclass, field
from typing import Any

from kilo.logs import flight
from kilo.protocol import kilo_protocol as P

BAND_DEG = 8.0          # tricks/model.h kWatchBandA16
WATCH_OVER = 5          # tricks/model.h kWatchOver: readings in a row (0.2 s at 25 a second)
LAG_TICKS = 6           # tricks/model.h kTrackLagUs: 120 ms
MAX_FRAMES = 24         # the predictor's frames at once
# Moves with their own path, planned on the model with their own checks (engine/rear.h): the mind does
# not refuse them on the predictor's corners (a rock back onto the haunches is their design), and the
# get-up (its keys FALL_OK) is not watched at all.
OWN_PATH = ("rear_up",)

_PLAY = re.compile(r"trick (\S+): playing \(id (\d+), speed (\d+)/64(, mirrored)?(?:, design \d+)?\)"
                   r"(?:, from body tick (\d+))?")
_END = re.compile(r"trick (\S+): (DONE|STOPPED|PREEMPTED|FELL|TRICK_DONE \w+) after (\d+) ms")
_FAIL = re.compile(r"trick (\S+): (refused: .*|no link.*|the body .*|POSE .*)")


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
    watch: dict[str, str] = field(default_factory=dict)          # the mind's "watch" mark


def _unwrap(t16: int, near: int) -> int:
    return near + ((t16 - near + 0x8000) & 0xFFFF) - 0x8000


def plays(s: flight.Stream) -> list[Play]:
    """The trick plays in a recording, from the mind's log lines, each with its POSE keys, its TELEMETRY
    (from the play to its end, and 0.5 s after) and the mind's model and watch MARKs."""
    out: list[Play] = []
    cur: Play | None = None
    for g in s.logs:
        m = _PLAY.search(g.text)
        if m:
            if cur is not None and cur.end_us is None:
                cur.end_us, cur.reason = g.t_us, "?"
            cur = Play(m.group(1), g.t_us, mirrored=bool(m.group(4)),
                       base_tick=int(m.group(5)) if m.group(5) else None)
            out.append(cur)
            continue
        if cur is None or cur.end_us is not None:
            continue
        e = _END.search(g.text)
        if e and e.group(1) == cur.name:
            cur.end_us, cur.reason = g.t_us, e.group(2).replace("TRICK_DONE ", "")
            continue
        f = _FAIL.search(g.text)
        if f and f.group(1) == cur.name:
            cur.end_us, cur.reason = g.t_us, "FAILED"
    all_tel = s.telemetry()
    for p in out:
        end = p.end_us if p.end_us is not None else p.t_us + 30_000_000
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
                elif mk.word == "watch":
                    p.watch = dict(mk.fields)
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


def start_posture(nose_up: float, roll: float) -> str:
    """The posture a move starts from, by the first reading: the one whose attitude the model predicts
    (kilo_protocol POSTURE_ATTITUDE: on Kilo REST has the right side 8 deg down, the left front knee short
    of its pose) is nearest."""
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


Pred = tuple[float, float, float, Any]  # TELEMETRY pitch, roll, the band's widening (deg), the knot into it or None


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
    """(per key: TELEMETRY pitch, roll, the band's widening, deg, and the knot of the move into it) and the
    predictor's verdict, from the recording's own prediction or the predictor asked again. A knot belongs
    to the first key of its frame, the move into it."""
    idx = _key_frames(p.keys)
    first_of = [i == 0 or idx[i] != idx[i - 1] for i in range(len(idx))]
    if p.model.get("pitch") and p.keys and all(k.pitch or k.roll for k in p.keys[:1]):
        wide = p.model.get("wide") or []
        # the keys carry the mind's prediction (per key); the widening is per frame: the largest
        w = max(wide) if wide else 0.0
        verdict: dict[str, Any] = {"source": "the mind's"}
        knots = p.model.get("knot")
        if knots is None:  # recorded before the knots (boots up to 23): the predictor's, asked again
            try:
                fr, _ = _asked(p, start)
                knots = {f: x["knot"] for f, x in enumerate(fr) if x.get("knot")}
                verdict["source"] = "the mind's, its knots the predictor's asked again"
            except Exception:  # noqa: BLE001 - no engine-judge here: straight lines
                knots = {}
        elif idx and idx[-1] + 1 != len(p.model["pitch"]):
            knots = {}  # the keys' poses are not the trick's frames one to one (a loop played out): not placed
        return [(k.pitch / 16, k.roll / 16, w, knots.get(idx[i]) if first_of[i] else None)
                for i, k in enumerate(p.keys)], verdict
    per_frame, verdict = _asked(p, start)
    return [(per_frame[i]["pitch"], per_frame[i]["roll"], per_frame[i]["wide"],
             per_frame[i].get("knot") if first_of[n] else None) for n, i in enumerate(idx)], verdict


def judge(p: Play, band: float = BAND_DEG, over: int = WATCH_OVER) -> dict[str, Any]:
    """The play against the model: the worst difference, OFF BALANCE (when, how far), the verdict."""
    tel = [(t, m) for t, m in p.telemetry if p.end_us is None or t <= p.end_us]
    out: dict[str, Any] = {"trick": p.name, "reason": p.reason, "t_us": p.t_us, "keys": len(p.keys),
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
        run = best = 0
        for _, m in tel:
            run = run + 1 if abs(m.roll / 16 - t0.roll / 16) > band else 0
            best = max(best, run)
        out.update(source="none (no POSE keys): the roll from its start", worst=round(abs(d), 1),
                   worst_roll=round(worst[1].roll / 16, 1), worst_at_s=round((worst[0] - p.t_us) / 1e6, 2),
                   off_balance=best >= over)
        return out
    if any(k.flags & int(P.PoseFlags.FALL_OK) for k in p.keys):
        out["source"] = "a get-up from lying: not watched (its gates are its closed loop)"
        return out
    start = start_posture(nose0, t0.roll / 16)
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
    axes: dict[str, dict[str, Any]] = {"nose_up": {"worst": 0.0, "at_s": 0.0, "sq": 0.0},
                                       "roll": {"worst": 0.0, "at_s": 0.0, "sq": 0.0}}
    for t, m in tel:
        at = _unwrap(m.tick, keys[0].tick) - LAG_TICKS
        # the prediction at `at`: from the key before (or the first reading) to the next along its ease
        j = next((i for i, k in enumerate(keys) if k.tick > at), None)
        if j is None:
            mp, mr, w, _ = pred[-1]
        else:
            a = (-nose0 if j == 0 else pred[j - 1][0], t0.roll / 16 if j == 0 else pred[j - 1][1])
            b = (pred[j][0], pred[j][1])
            prev_tick = keys[j - 1].tick if j > 0 else (p.base_tick and _unwrap(p.base_tick, keys[0].tick)) or keys[0].tick - 1
            span = max(1, keys[j].tick - prev_tick)
            u = min(1.0, max(0.0, (at - prev_tick) / span))
            if keys[j].flags & int(P.PoseFlags.EASE):
                u = (1 - math.cos(math.pi * u)) / 2
            kn = pred[j][3]
            if kn is not None:  # the move's knot (tricks/model.cpp GuardWatch::path_at): through it
                ku = kn[0]
                if u <= ku:
                    b, u = (kn[1], kn[2]), u / ku
                else:
                    a, u = (kn[1], kn[2]), (u - ku) / (1 - ku)
            mp = a[0] + (b[0] - a[0]) * u
            mr = a[1] + (b[1] - a[1]) * u
            w = pred[j][2]
        dn = (-m.pitch / 16) - (-mp)
        dr = m.roll / 16 - mr
        d = max(abs(dn), abs(dr))
        for ax, v in (("nose_up", dn), ("roll", dr)):
            a = axes[ax]
            a["sq"] += v * v
            if abs(v) > abs(a["worst"]):
                a["worst"], a["at_s"] = round(v, 1), round((t - p.t_us) / 1e6, 2)
        row = {"at_s": round((t - p.t_us) / 1e6, 2), "roll": round(m.roll / 16, 1), "model_roll": round(mr, 1),
               "nose_up": round(-m.pitch / 16, 1), "model_nose_up": round(-mp, 1), "off": round(d, 1)}
        if worst is None or d > worst["off"]:
            worst = row
        if d > band + w:
            run += 1
            if run >= over and onset is None:
                onset = row
        else:
            run = 0
    out["worst"] = worst
    # each axis on its own (measured - model, deg): the largest (signed, and when) and the rms over the play
    for a in axes.values():
        a["rms"] = round(math.sqrt(a.pop("sq") / len(tel)), 2)
    out["axes"] = axes
    if onset is not None:
        out["off_balance"] = True
        out["onset"] = onset
    return out


def judge_all(s: flight.Stream, band: float = BAND_DEG) -> list[dict[str, Any]]:
    res = []
    for p in plays(s):
        j = judge(p, band)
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
            L.append(f"  {'':8s}   !!! OFF BALANCE from +{o['at_s']:.2f}s: roll {o['roll']:+.1f} against the model's "
                     f"{o['model_roll']:+.1f}, nose up {o['nose_up']:+.1f} against {o['model_nose_up']:+.1f}")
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
