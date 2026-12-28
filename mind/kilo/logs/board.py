"""What was asked of the board against what it answered, over a boot (`kilo.logs boot`, "the board").

The board's own streams and the mind's requests of it that nothing else reads, each held against its other side:

    asked      each kind of request (HELLO_REQ, STATS_REQ, SET_STREAM, CAL_GET, PARAM_GET):
               how often, how many of them again for want of an answer, refused, never answered, and how long the
               answer took (ACK, or the message that is its reply; one is under way at a time, so the first after it)
    goals      what is set and not answered (SET_EYES): how often it went out, and refused
    link       the delay to the board and back at most: from a frame's going out to the first TELEMETRY that says the
               board had it as its newest (LAST_RX_SEQ)
    owners     how long the stream, a reflex or a held head had his joints (OWNERS), of the readings' time
    eyes       what his eyes were told to show, each for how long (SET_EYES)
    replay     the board's own code (body/src/core) run over what it was sent and what it read (body/test/board_replay.h),
               a tick at a time, and every value it reports of its own work held against what it did report: its
               reference, its correction, the feet it goes by, what a limit cut, who has
               the joints, its mode, the joints themselves and each EVENT. Between two readings the attitude is taken
               on the straight line, so a correction may be a sixteenth of a degree or some off. (Its reading of the
               pack is held against its filter over the raw counts by kilo.logs.battery)
    tick       what each step of the board's tick cost (BOARD_TIMES), against its budget ([board_stages] in streams.toml)
    told       what its mode does not say: how long after each start its attitude was not to be believed (TELEMETRY flag
               SETTLING), when he was down while a low pack or a lost link had the mode (DOWN), how many moves ended as
               planned (POSE_REACHED) and how many streams ran dry (POSE_UNDERRUN)

    python -m kilo.logs board FILE.krec ... [--json]     the replay alone, every disagreement with its time
"""

from __future__ import annotations

import argparse
import ctypes as C
import dataclasses
import json
import statistics
import sys
import weakref
from collections import Counter
from typing import Any

import numpy as np

from kilo import core
from kilo.core import recording
from kilo.logs import flight
from kilo.logs.sources import JOINT, limits
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import BOARD_STAGES

GOALS = (P.SetEyes,)
LINK_MOST_US = 1_000_000  # a sequence number comes round again: one seen later than this is another frame's


# TELEMETRY's flags the board's core has from elsewhere (the distance sensor, the tick's clock, the accelerometer).
NOT_ITS_OWN = int(P.TelemetryFlags.DIST_FRESH | P.TelemetryFlags.OVERRUN | P.TelemetryFlags.SETTLING)
_replays: "weakref.WeakKeyDictionary[recording.Recording, Replayed]" = weakref.WeakKeyDictionary()


@dataclasses.dataclass(frozen=True)
class Replayed:
    """A recording through the board's own code: ``held`` a row a TELEMETRY (vb_held: when, the tick, what the board
    said, what the replay made), ``events`` a row an EVENT (vb_event_held), ``counts`` (vb_replayed)."""
    held: np.ndarray
    events: np.ndarray
    counts: dict[str, int]

    def between(self, lo: int, hi: int) -> "Replayed":
        return Replayed(*(x[(x["t_us"] >= lo) & (x["t_us"] <= hi)] for x in (self.held, self.events)), self.counts)


def replayed(rec: recording.Recording) -> Replayed:
    if rec in _replays:
        return _replays[rec]
    so, structs = core.board(), core.board_header().structs
    items = rec.items
    i = items[np.isin(items["kind"], (P.WalkRecord.RX, P.WalkRecord.TX)) &
              ((items["flags"] & (recording.OLD | recording.MADE)) == 0)]
    i = i[np.argsort(i["order"], kind="stable")]  # in the order they were made
    frames = np.zeros(len(i), np.dtype(structs["vb_frame"]))
    frames["tx"] = i["kind"] == P.WalkRecord.TX
    for to, of in (("t_us", "t_us"), ("at", "at"), ("n", "len"), ("msg", "msg"), ("seq", "seq")):
        frames[to] = i[of]
    n = structs["vb_replayed"]()
    raw = rec.bytes
    so.vb_replay(raw, frames.ctypes.data, len(frames), C.byref(n))
    held, events = (np.zeros(max(0, k), np.dtype(structs[s])) for k, s in ((n.held, "vb_held"), (n.events, "vb_event_held")))
    so.vb_replay_take(held.ctypes.data, events.ctypes.data)
    out = _replays[rec] = Replayed(held, events, core.as_dict(n))
    return out


def _fields(r: Replayed) -> dict[str, tuple[np.ndarray, np.ndarray, np.ndarray, float | None]]:
    """Each value the board reports of its own work: which readings have it, as said, as made (deg), and from how
    far off it is another one (None: from any)."""
    said, made, all_ = r.held["said"], r.held["made"], np.ones(len(r.held), bool)
    deg = limits()["joint_deg"]
    out: dict[str, tuple[np.ndarray, np.ndarray, np.ndarray, float | None]] = {
        k: (all_, said[k], made[k], None) for k in ("mode", "owners", "epoch", "support", "limited", "pose_queued")}
    out["flags"] = (all_, said["flags"] & ~NOT_ITS_OWN, made["flags"] & ~NOT_ITS_OWN, None)
    for k in ("ref", "corr"):
        for a, axis in enumerate(("pitch", "roll")):
            out[f"{k}_{axis}"] = (all_, said[k][:, a] / 16, made[k][:, a] / 16, deg)
    has = said["has_joints"] != 0
    for k, name in enumerate(JOINT):
        out[f"joint {name}"] = (has, said["joints"][:, k] / 16, made["joints"][:, k] / 16, deg)
    return out


def against_itself(r: Replayed) -> dict[str, Any]:
    """The report against the code's: per value how many were held, how many were not the same, the rms and the worst
    (when, said, made); the stretches in which one is another; the EVENTs only one of the two has."""
    values, apart = {}, []
    t = r.held["t_us"] / 1e6
    for name, (has, said, made, limit) in _fields(r).items():
        off = np.where(has, said.astype(float) - made.astype(float), 0.0)
        if not has.any():
            continue
        w = int(np.abs(off).argmax())
        values[name] = {"n": int(has.sum()), "unlike": int((off != 0).sum()), "rms": round(float(np.sqrt((off[has] ** 2).mean())), 3),
                        "worst": round(float(off[w]), 3), "worst_at_s": round(float(t[w]), 2)}
        bad = np.flatnonzero(np.abs(off) > (limit or 0))
        for run in np.split(bad, np.flatnonzero(np.diff(bad) > 1) + 1) if len(bad) else ():
            x = run[np.abs(off[run]).argmax()]
            apart.append({"t_s": round(float(t[run[0]]), 2), "tick": int(r.held["tick"][run[0]]), "what": name, "readings": len(run),
                          "said": round(float(said[x]), 3), "made": round(float(made[x]), 3)})
    e = r.events
    alone = [{"t_s": round(int(x["t_us"]) / 1e6, 2), "event": P.EventCode(int(x["code"])).name, "arg": int(x["arg"]),
              "by": "the board" if x["said"] else "the replay"} for x in e[(e["said"] == 0) | (e["made"] == 0)]]
    return {"counts": r.counts, "values": values, "apart": sorted(apart, key=lambda x: x["t_s"]),
            "events": {"both": int(((e["said"] != 0) & (e["made"] != 0)).sum()), "alone": alone}}


def replay_lines(b: dict[str, Any], most: int = 12) -> list[str]:
    c, v = b["counts"], b["values"]
    out = [f"its own code over what it was sent and read: {c['held']} of {c['readings']} readings held against it, {c['ticks']} ticks, "
           f"taken up {c['begun']} times, lost {c['lost']}"]
    for name, x in v.items():
        if x["unlike"]:
            out.append(f"  {name}: {x['unlike']} of {x['n']} not the same, rms {x['rms']:g}, worst {x['worst']:+g} at {x['worst_at_s']:g} s")
    if same := [n for n, x in v.items() if not x["unlike"]]:
        out.append(f"  the same to the last bit: {', '.join(same)}")
    out.append(f"  events: {b['events']['both']} in both" + "".join(
        f"; {x['event']} {x['arg']} at {x['t_s']} s only by {x['by']}" for x in b["events"]["alone"]))
    out += [f"  DISAGREE {x['t_s']:.2f} s (tick {x['tick']}) {x['what']}: said {x['said']:g}, its code {x['made']:g}, {x['readings']} readings"
            for x in b["apart"][:most]]
    if len(b["apart"]) > most:
        out.append(f"  ... and {len(b['apart']) - most} more (--json has all)")
    return out


def _ms(us: list[int]) -> dict[str, float] | None:
    return None if not us else {"n": len(us), "median": round(statistics.median(us) / 1000, 1), "max": round(max(us) / 1000, 1)}


def _asked(s: flight.Stream) -> dict[str, dict[str, Any]]:
    out: dict[str, dict[str, Any]] = {}
    took: dict[str, list[int]] = {}
    waiting: tuple[str, int, bytes, int] | None = None  # the request under way: its name, type, what it asks, when it first went out
    for f in s.frames:
        m = f.msg
        if f.direction == "tx" and m is not None and not f.old and m.KIND == P.Kind.COMMAND:
            row = out.setdefault(m.NAME, {"sent": 0, "again": 0, "refused": 0, "unanswered": 0, "answer_ms": None})
            row["sent"] += 1
            if waiting is not None and waiting[1:3] == (m.ID, m.pack()):
                row["again"] += 1
                continue
            if waiting is not None:
                out[waiting[0]]["unanswered"] += 1
            waiting = (m.NAME, m.ID, m.pack(), f.t_us)
        elif f.direction == "rx" and waiting is not None and m is not None:
            name, msg_id, _, t = waiting
            refused = isinstance(m, P.Ack) and m.type == msg_id and m.status != P.AckStatus.OK
            query = P.MESSAGES[msg_id].IS_QUERY
            if refused:
                out[name]["refused"] += 1
            elif not (m.REPLY_TO == msg_id if query else isinstance(m, P.Ack) and m.type == msg_id):
                continue
            took.setdefault(name, []).append(f.t_us - t)
            waiting = None
    if waiting is not None:
        out[waiting[0]]["unanswered"] += 1
    for name, us in took.items():
        out[name]["answer_ms"] = _ms(us)
    return out


def _goals(s: flight.Stream) -> dict[str, dict[str, int]]:
    refused = Counter((e.arg & 0xFFFF) >> 8 for f in s.frames if f.direction == "rx" and isinstance(e := f.msg, P.Event)
                      and e.code == P.EventCode.GOAL_REFUSED)
    sent = Counter(type(f.msg) for f in s.frames if f.direction == "tx")
    return {g.NAME: {"sent": sent[g], "refused": refused[g.ID]} for g in GOALS if sent[g]}


def _link(s: flight.Stream) -> dict[str, float] | None:
    """The time from a frame's going out to the first TELEMETRY that names it as the board's newest."""
    out: dict[int, int] = {}  # by sequence number: when it went out
    took = []
    for f in s.frames:
        if f.direction == "tx":
            out[f.seq] = f.t_us
        elif isinstance(f.msg, P.Telemetry) and (t := out.pop(f.msg.last_rx_seq, None)) is not None:
            if f.t_us - t < LINK_MOST_US:
                took.append(f.t_us - t)
    return _ms(took)


def _owners(s: flight.Stream) -> dict[str, dict[str, float]]:
    """Seconds each owner had the legs and the head (the low and the high nibble), IDLE left out."""
    out: dict[str, Counter] = {"legs": Counter(), "head": Counter()}
    tel = s.telemetry()
    for (t, m), (after, _) in zip(tel, tel[1:]):
        for part, who in (("legs", m.owners & 0xF), ("head", m.owners >> 4)):
            if who != P.Owner.IDLE and after - t < LINK_MOST_US:
                out[part][P.Owner(who).name if who in P.Owner.__members__.values() else str(who)] += (after - t) / 1e6
    return {k: {n: round(v, 1) for n, v in c.items()} for k, c in out.items() if c}


def _eyes(s: flight.Stream) -> list[dict[str, Any]]:
    """What they showed, the longest first: a look's lamps and colour, how often it came and for how long in all."""
    looks: dict[tuple[int, ...], list[float]] = {}
    last: tuple[tuple[int, ...], int] | None = None
    for t, look in [(f.t_us, (m.led_mask, m.r, m.g, m.b)) for f in s.frames if f.direction == "tx"
                    and isinstance(m := f.msg, P.SetEyes)] + [(s.t_last_us or 0, ())]:
        if last is not None and look == last[0]:
            continue
        if last is not None:
            looks.setdefault(last[0], []).append((t - last[1]) / 1e6)
        last = (look, t)  # type: ignore[assignment]
    return sorted(({"lamps": k[0], "rgb": list(k[1:]), "times": len(v), "for_s": round(sum(v), 1)} for k, v in looks.items()),
                  key=lambda x: -x["for_s"])


def _tick(s: flight.Stream) -> dict[str, dict[str, float]]:
    """Each step's runs, mean and longest (us) and its budget; over: the seconds in which its longest went past that."""
    out: dict[str, dict[str, float]] = {}
    for f in s.frames:
        if f.direction != "rx" or not isinstance(m := f.msg, P.BoardTimes) or m.stage not in BOARD_STAGES:
            continue
        step = BOARD_STAGES[m.stage]
        x = out.setdefault(step.name, {"runs": 0, "sum_us": 0, "max_us": 0, "budget_us": step.budget_us, "over": 0})
        x["runs"], x["sum_us"], x["max_us"] = x["runs"] + m.runs, x["sum_us"] + m.sum_us, max(x["max_us"], m.max_us)
        x["over"] += m.max_us > step.budget_us
    return {step.name: {**out[step.name], "mean_us": round(out[step.name]["sum_us"] / max(1, out[step.name]["runs"]), 1)}
            for step in BOARD_STAGES.values() if step.name in out}


def _told(s: flight.Stream) -> dict[str, Any] | None:
    """None: a board from before it told them (protocol 3.8)."""
    if not any(isinstance(f.msg, P.Hello) and (f.msg.proto_major, f.msg.proto_minor) >= (3, 8) for f in s.frames):
        return None
    F, tel = P.TelemetryFlags, s.telemetry()

    def spans(on: Any) -> list[dict[str, float]]:
        out: list[dict[str, float]] = []
        begun: int | None = None
        for t, m in [*tel, (s.t_last_us or 0, None)]:
            if m is not None and on(m):
                begun = t if begun is None else begun
            elif begun is not None:
                out.append({"t_s": round(s.uptime_s(begun), 2), "s": round((t - begun) / 1e6, 2)})
                begun = None
        return out

    codes = Counter(f.msg.code for f in s.frames if f.direction == "rx" and isinstance(f.msg, P.Event))
    return {"settling": spans(lambda m: m.flags & F.SETTLING),
            "down_unsaid": spans(lambda m: m.flags & F.DOWN and m.mode in (P.Mode.LOW_BATT, P.Mode.LINK_LOST)),
            "calib": spans(lambda m: m.mode == P.Mode.CALIB),
            "reached": codes[P.EventCode.POSE_REACHED], "underruns": codes[P.EventCode.POSE_UNDERRUN]}


def of_stream(s: flight.Stream) -> dict[str, Any]:
    return {"replay": against_itself(replayed(s.rec).between(s._lo, s._hi)), "asked": _asked(s), "goals": _goals(s), "link_ms": _link(s), "owners": _owners(s), "eyes": _eyes(s),
            "tick": _tick(s), "told": _told(s)}


def lines(b: dict[str, Any]) -> list[str]:
    out = replay_lines(b["replay"]) if b["replay"]["values"] else []
    for name, r in sorted(b["asked"].items()):
        a = r["answer_ms"]
        out.append(f"{name}: {r['sent']} sent" + "".join(f", {r[k]} {k}" for k in ("again", "refused", "unanswered") if r[k])
                   + (f"; answered in {a['median']:g} ms (most {a['max']:g})" if a else ""))
    out += [f"{n}: {g['sent']} sent" + (f", {g['refused']} refused" if g["refused"] else "") for n, g in b["goals"].items()]
    if (d := b["link_ms"]) is not None:
        out.append(f"the board had a frame, and its reading that says so was here, {d['median']:g} ms after it went out "
                   f"(most {d['max']:g}, of {d['n']})")
    out += [f"who held his {part}: " + ", ".join(f"{n} {v:g} s" for n, v in who.items()) for part, who in b["owners"].items()]
    if b["eyes"]:
        out.append("his eyes: " + "; ".join(
            ("dark" if not any(e["rgb"]) else f"lamps {e['lamps']:02x} rgb {'/'.join(map(str, e['rgb']))}")
            + f" {e['for_s']:g} s" for e in b["eyes"][:6]) + (f"; {len(b['eyes']) - 6} looks more" if len(b["eyes"]) > 6 else ""))
    if b["tick"]:
        out.append("the board's tick, a step's mean and longest (us): " + ", ".join(
            f"{n} {x['mean_us']:.0f}/{x['max_us']}" + (f" OVER its {x['budget_us']} in {x['over']} s" if x["over"] else "")
            for n, x in b["tick"].items()))
    if (t := b["told"]) is not None:
        out += [f"its attitude was not to be believed for {x['s']:g} s from {x['t_s']:g} s" for x in t["settling"]]
        out += [f"DOWN for {x['s']:g} s from {x['t_s']:g} s, while a low pack or a lost link had the board" for x in t["down_unsaid"]]
        out += [f"the calibration pose for {x['s']:g} s from {x['t_s']:g} s" for x in t["calib"]]
        out.append(f"{t['reached']} moves reached their last key as planned, {t['underruns']} streams ran dry before it")
    return out


def main(args: argparse.Namespace) -> int:
    out = {}
    try:
        for path in args.files:
            rec = recording.Recording(flight.read_file(path)[1])
            out[path] = against_itself(replayed(rec))
            if not args.json:
                print("\n".join([path, *replay_lines(out[path])]), flush=True)
    except (OSError, ValueError) as e:
        print(f"board: {e}", file=sys.stderr)
        return 1
    if args.json:
        print(json.dumps(out, indent=1))
    return 0
