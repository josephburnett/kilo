"""Every trick a flight recording holds, against the one body model's attitude (the mind's watch, on the
laptop), so that the analysis of a boot cannot miss a move that went over again.

Why: a trick can end DONE in the log while he hung 23 deg over to one side and the model had him leaning
the other way. Only a comparison of every play with the model shows it.

A recording holds what the mind's watch was given, what it expected of every reading, how far off he was and what it
did about it (PATH, WAY, EXPECTED, RESIDUAL, JUDGED): ``recorded()`` reads that, what ran on Kilo, and ``judged()`` takes
it where it is there. ``judge()`` asks what today's model says of the same keys (kilo.logs.errors), and stands in for
what ran in a recording from before those records (host.walk_format 10), then with the attitudes of that mind's own
model where the recording says them. It makes no path of its own: the library puts the keys to the predictor and gives
the records of the watch's inputs (kernel/host/core/asked.cpp), and the replay runs the watch on them
(kilo.logs.stages). From there both ways are one table, put together
by the library (events.tally).

A play counts as OFF BALANCE when the watch stopped it on Kilo, and that is the run card's to say (its ``stops``:
stopped()): there is one count. Where today's watch, run again, says otherwise of an old recording, the play's line
says so beside it (would_stop).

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

from kilo.core import recording
from kilo.logs import events, flight, stages
from kilo.protocol import kilo_protocol as P


@dataclass
class Asked:
    """What today's predictor says of a play's keys (kernel/host/core/recording.h kr_asked)."""
    says: dict[str, Any]
    frames: list[dict[str, Any]]                # each: first, last (its keys' ticks), pitch, roll (TELEMETRY's), support
    records: list[tuple[int, int, bytes]]       # the watch's inputs, for the replay

    @property
    def numbers(self) -> dict[str, Any]:
        """The least margin (mm) and its frame, the most a leg servo carries (kg cm), which, the s past hold_kgcm; none
        for a get-up, which the predictor does not follow."""
        q = self.says
        if q["get_up"]:
            return {}
        return {"margin": q["margin_mm"], "margin_frame": q["margin_frame"], "load_kgcm": q["load_kgcm"],
                "load_joint": q["load_joint"] if q["load_joint"] >= 0 else None, "over_s": q["over_s"]}

    def run(self, numbers: dict[str, float] | None = None) -> list[events.WatchSample]:
        """The watch on its readings, with the model's numbers or others."""
        return events.watched_again(stages.watched(self.records, numbers))


@dataclass
class Play:
    name: str
    t_us: int
    end_us: int | None = None
    reason: str = "?"
    mirrored: bool = False
    base_tick: int | None = None
    keys: int = 0          # its POSE keys
    get_up: bool = False   # he lies: its gates are its closed loop
    telemetry: list[tuple[int, Any]] = field(default_factory=list)
    watch: dict[str, Any] = field(default_factory=dict)          # what the mind's watch saw at worst (events verdict)
    samples: list[Any] = field(default_factory=list)  # each reading the mind's watch compared (events.WatchSample)
    event: Any = None  # the play as kilo.logs.events reads it (its run, who asked, why it stopped and ended)
    rec: Any = None    # the recording (kilo.core.recording)
    _answers: dict[bool, Asked] = field(default_factory=dict)

    def asked(self, own: bool = False) -> Asked:
        """Its keys put to today's predictor; ``own``: the recording's own model's attitudes where it says them."""
        if own not in self._answers:
            self._answers[own] = Asked(*self.rec.ask(self.t_us, own))
        return self._answers[own]


def _reason(p: Play) -> str:
    """How the play ended for a reader: its end (DONE, STOPPED, FELL ...), and REPLACED for a stop a newer key's
    move asked (PLAY_STOP cause REPLACED, host.walk_format 7): ended the safe way, nothing about his balance."""
    if p.reason == "STOPPED" and p.event is not None and p.event.stop_cause == "REPLACED":
        return "REPLACED"
    return p.reason


def plays(s: flight.Stream) -> list[Play]:
    """The trick plays in a recording (kilo.logs.events: the typed records, or the old recordings' lines),
    each with how many POSE keys it sent, its TELEMETRY (from the play to its end, and 0.5 s after) and, in a typed
    recording, what its watch compared on each reading."""
    out: list[Play] = []
    samples = events.watch(s)
    all_tel = s.telemetry()
    poses = [(f.t_us, f.msg) for f in s.frames if f.direction == "tx" and isinstance(f.msg, P.Pose)
             and (f.msg.flags & 0x0F) == 0x0F]  # (else a walk's feet)
    for e in events.plays(s):
        if e.play_us is None:
            continue  # refused or failed before it played
        p = Play(e.trick, e.play_us, e.end_us, e.reason if e.end_us is not None else "?", e.mirror, e.base_tick,
                 watch=e.verdict or {}, event=e, rec=s.rec)
        end = p.end_us if p.end_us is not None else p.t_us + 30_000_000
        p.samples = [w for w in samples if p.t_us <= w.t_us <= end]
        p.telemetry = [(t, m) for t, m in all_tel if p.t_us - 200_000 <= t <= end + 500_000]
        keys = [m for t, m in poses if p.t_us - 100_000 <= t <= end]
        p.keys, p.get_up = len(keys), any(k.flags & int(P.PoseFlags.FALL_OK) for k in keys)
        out.append(p)
    return out


def start_posture(nose_up: float, roll: float) -> str:
    """The posture (stand, sit, rest) whose attitude by the model is nearest a move's first reading."""
    return P.Posture(recording.nearest_posture(nose_up, roll)).name.lower()


def judge(p: Play, own: bool = False) -> dict[str, Any]:
    """The play against today's model (own: the attitudes of its own mind's, where the recording has them), by the
    mind's watch run again, with the predictor's verdict."""
    tel = [(t, m) for t, m in p.telemetry if p.end_us is None or t <= p.end_us]
    out: dict[str, Any] = {"trick": p.name, "reason": _reason(p), "t_us": p.t_us, "keys": p.keys,
                           "readings": len(tel), "off_balance": False, "by": None}
    if p.watch:
        out["mind_watch"] = p.watch
    if not tel:
        return out
    t0 = tel[0][1]
    out["start"] = {"nose_up": round(-t0.pitch / 16, 1), "roll": round(t0.roll / 16, 1)}
    if not p.keys:  # no prediction possible: the roll from its start
        def rolled(r: Any) -> float:
            return abs(recording.tilt_off(0, r[1].roll / 16, 0, t0.roll / 16)[1])
        worst = max(tel, key=rolled)
        out.update(source="none (no POSE keys): the roll from its start, not judged", worst=round(rolled(worst), 1),
                   worst_roll=round(worst[1].roll / 16, 1), worst_at_s=round((worst[0] - p.t_us) / 1e6, 2))
        return out
    a = p.asked(own)
    if not a.records:
        out["source"] = "a get-up that does not say what it expected of itself" if p.get_up else "no prediction"
        return out
    if p.get_up:  # (no predictor follows it: its own attitudes and band)
        out.update(by="mind", source="the get-up's own", **_table(p, a.run()))
        return out
    mine = bool(a.says["own"])
    out.update(by="mind" if mine else "today", tips=bool(a.says["tips"]), numbers=a.numbers,
               source="the mind's, the room the predictor's asked again" if mine else "the predictor, asked again")
    if a.says["tips"]:
        out["why"] = a.says["why"]
        if a.says["own_checks"]:
            # the mind does not refuse these (tricks/player.h): the verdict is the corners' rock, for the record
            out["tips"], out["corners_note"] = False, a.says["why"]
    out.update(_table(p, a.run()))
    return out


def recorded(p: Play) -> dict[str, Any]:
    """The play as the mind's watch judged it on Kilo: its recorded samples (a stop's way down is not among them)."""
    out: dict[str, Any] = {"trick": p.name, "reason": _reason(p), "t_us": p.t_us, "keys": p.keys,
                           "off_balance": False, "by": "kilo", "source": "the mind's watch, as it ran on Kilo"}
    if p.watch:
        out["mind_watch"] = p.watch
    out.update(_table(p, p.samples))
    return out


def _table(p: Play, samples: list[events.WatchSample]) -> dict:
    """The watch's samples as a table (events.tally): the worst difference from the model, each axis's (measured -
    model, deg: the largest, signed, and when; the rms over the play), each frame's mean (up to where the play went off
    balance), and OFF BALANCE: where the watch stopped it, by which rule, how far off he was."""
    says, frames = events.tally(samples)
    out: dict[str, Any] = {"readings": says["readings"]}
    if not samples:
        return out

    def at(t_us: int) -> float:
        return round((t_us - p.t_us) / 1e6, 2)

    def row(i: int) -> dict[str, Any]:
        w = samples[i]
        return {"at_s": at(w.t_us), "roll": round(w.expected[0] + w.off[0], 1), "model_roll": round(w.expected[0], 1),
                "nose_up": round(-w.expected[1] - w.off[1], 1), "model_nose_up": round(-w.expected[1], 1),
                "off": round(max(map(abs, w.off)), 1), "frame": w.frame}
    out["worst"] = row(says["top"]) if says["top"] >= 0 else None
    out["axes"] = {ax: {"worst": round(says["worst"][a], 1), "at_s": at(says["worst_us"][a]), "rms": round(says["rms"][a], 2)}
                   for a, ax in ((1, "nose_up"), (0, "roll"))}
    out["frames"] = [{"frame": f["frame"], "readings": f["readings"], "nose_up": round(f["mean"][1], 2),
                      "roll": round(f["mean"][0], 2)} for f in frames]
    if says["stop"] >= 0:
        w = samples[says["stop"]]
        x = w.axis
        out["off_balance"] = True
        out["onset"] = dict(row(says["stop"]), rule=w.rule, axis=("roll", "pitch")[x], error=round(w.off[x], 1),
                            rate=round(w.rate[x], 1), ahead=round(w.ahead[x], 1), room=round(w.room[x], 1),
                            board_takes_back=w.takes[x])
    return out


def judged(p: Play) -> dict[str, Any]:
    """What ran on Kilo where the recording says it (recorded()), else the watch run again on the laptop (judge()),
    on his own mind's model where the recording has it."""
    return recorded(p) if any(w.action is not None for w in p.samples) else judge(p, own=True)


def stopped(c: dict[str, Any]) -> set[int]:
    """When each play began that the watch stopped on Kilo, by the run card (kilo.logs.card.of_stream): t_us."""
    return {x["move_us"] + c["t0_us"] for x in c["stops"] if not x["walk"]}


def judge_all(s: flight.Stream) -> list[dict[str, Any]]:
    from kilo.logs import card  # (it reads learn, which reads this)

    res, stops = [], stopped(card.of_stream(s))
    for p in plays(s):
        j = judged(p)
        res.append(dict(j, off_balance=p.t_us in stops, would_stop=j["off_balance"], t_s=round(s.uptime_s(p.t_us), 2)))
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
        if r.get("would_stop", r["off_balance"]) != r["off_balance"]:
            line += "; today's watch would " + ("stop it" if r["would_stop"] else "let it go on" if r["by"] else "have no model to judge it by")
        if r.get("tips"):
            line += f"; THE MODEL SAYS HE TIPS: {r.get('why')}"
        L.append(line)
        if r.get("onset"):
            o = r["onset"]
            L.append(f"  {'':8s}   !!! {'OFF BALANCE' if r['off_balance'] else 'past the rule'} at +{o['at_s']:.2f}s: roll {o['roll']:+.1f} against the model's "
                     f"{o['model_roll']:+.1f}, nose up {o['nose_up']:+.1f} against {o['model_nose_up']:+.1f}: the "
                     f"{o['axis']} {o['error']:+.1f} deg off at {o['rate']:+.0f} deg/s, "
                     + (f"{o['ahead']:+.1f} ahead, past its room {o['room']:.1f}" if o["rule"] == "ROOM"
                        else f"rule {o['rule']}"))
    return "\n".join(L)


def to_json(rs: list[dict[str, Any]]) -> str:
    return json.dumps(rs, indent=1, default=str)
