"""A recording run through the stages again: what he is (state_estimate), his battery (battery_now) and how his
picture moved (self_motion), by the mind's own code (kernel/host/core/replay.h) over the recorded TELEMETRY, EVENT,
PRIOR and REDUCED pictures. The pictures come from the store outside the repository (kilo.pictures).

    python -m kilo.logs stages FILE.krec [--set loops.posture.side_deg=50 ...] [--json]

With the source's numbers it says where the recording's POSTURE, BATTERY, MOTION and BLOCKS records differ from what the stages
make of the same readings today; with --set, what other numbers of the model (protocol/model.toml, by table and
name) would have made of them. The marks of the battery (what a key's move needs) are today's. Then what the
control loop's stages cost on Kilo (TIMES; sight's: kilo.logs pictures). In a recording from before PRIOR the
posture asked is that of its POSTURE records, and where the head was held is not known.
"""

from __future__ import annotations

import argparse
import ctypes as C
import json
import sys
from collections import Counter
from typing import Any, Iterable, Iterator

import numpy as np

from kilo import core, pictures
from kilo.core import recording
from kilo.logs import flight
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STAGES

R = P.WalkRecord
POSTURE = ("state", "resting", "down", "reflex")
BATTERY = ("level", "tired", "board_low", "board_critical", "rested_mv")


def records(rec: recording.Recording) -> Iterator[tuple[int, int, bytes]]:
    """(kind, t_us, payload) of every record in the order they were made (a frame's: its type and sequence number,
    then its payload), without what a mind of before the typed records said otherwise."""
    items, raw = rec.items[rec.items["flags"] == 0], rec.bytes
    for i in items[np.argsort(items["at"])].tolist():
        t, at, n, kind = i[:4]
        yield kind, t, raw[at - 2 * (kind in (R.RX, R.TX)):at + n]


def replay(recs: Iterable[tuple[int, int, bytes]], numbers: dict[str, float] | None = None) -> Iterator[
        tuple[int | None, int, bytes, Any | None, tuple[bytes, bytes] | None]]:
    """The records, each with what the stages say after it (a kc_stages_says, the same one each time; None before the
    first reading), and, for one that makes a reduced picture whole, the MOTION and the BLOCKS records of it. A
    TELEMETRY is run when the next frame or belief comes (what was asked follows it), the last one at the end, after
    the last record: kind None."""
    so, numbers = core.lib(), numbers or {}
    names = (C.c_char_p * len(numbers))(*(n.encode() for n in numbers))
    why = C.create_string_buffer(160)
    run = so.kc_replay_new(names, core.doubles(numbers.values()), len(numbers), why)
    if not run:
        raise ValueError(why.value.decode())
    says, any_, t = core.struct("kc_stages_says")(), False, 0
    motion, blocks = C.create_string_buffer(P.RecMotion.SIZE), C.create_string_buffer(P.RecBlocks.SIZE)
    try:
        for kind, t, p in recs:
            any_ = bool(so.kc_replay_feed(run, int(kind), t, p, len(p), C.byref(says))) or any_
            moved = (motion.raw, blocks.raw) if so.kc_replay_moved(run, motion, blocks) else None
            yield kind, t, p, says if any_ else None, moved
        if so.kc_replay_finish(run, C.byref(says)):
            yield None, t, b"", says, None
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


def report(data: bytes, numbers: dict[str, float] | None = None) -> dict[str, Any]:
    out: dict[str, Any] = {"readings": 0, "priors": 0, "records": Counter(), "unlike": [], "times": {}, "moved": 0, "doubts": Counter()}
    at = 0
    seen: dict[tuple[int, int], tuple[int, bytes]] = {}  # (kind, the picture's frame): the record
    made: dict[tuple[int, int], bytes] = {}
    for kind, t, p, says, moved in replay(records(recording.Recording(data)), numbers):
        if moved is not None:
            m = P.RecMotion.unpack(moved[0])
            made[R.MOTION, m.seq], made[R.BLOCKS, m.seq] = moved
            out["moved"] += 1
            out["doubts"][P.MotionDoubt(m.doubt).name if m.quality == 0 else "used"] += 1
        if kind in (R.MOTION, R.BLOCKS):
            seen[kind, P.RECORDS[kind][0].unpack(p).seq] = t, p
        out["priors"] += kind == R.PRIOR
        if says is not None and says.count != at:
            at = says.count
            out["readings"] += 1
        if kind in (R.POSTURE, R.BATTERY) and says is not None:
            name, fields = ("POSTURE", POSTURE) if kind == R.POSTURE else ("BATTERY", BATTERY)
            rec = P.RECORDS[kind][0].unpack(p)
            out["records"][name] += 1
            d = {f: (int(getattr(rec, f)), int(getattr(says, f))) for f in fields if getattr(rec, f) != getattr(says, f)}
            if d:
                out["unlike"].append({"t_us": t, "record": name, "recorded_replayed": d})
        elif kind == R.TIMES:
            r = P.RecTimes.unpack(p)
            name = P.Stage(r.stage).name.lower()
            x = out["times"].setdefault(name, {"runs": 0, "sum_us": 0, "worst_us": 0, "budget_us": STAGES[name].budget_us})
            x["runs"] += r.runs
            x["sum_us"] += r.sum_us
            x["worst_us"] = max(x["worst_us"], r.max_us)
    for (kind, seq), (t, p) in seen.items():
        cls, again = P.RECORDS[kind][0], made.get((kind, seq))
        a, b = cls.unpack(p), cls.unpack(again) if again is not None else None
        if b is None or a.before != b.before:
            continue  # one of its two pictures is not in the recording
        out["records"][P.WalkRecord(kind).name] += 1
        if p != again:
            out["unlike"].append({"t_us": t, "record": P.WalkRecord(kind).name, "recorded_replayed": {
                f: (getattr(a, f), getattr(b, f)) for f in cls.__dataclass_fields__ if getattr(a, f) != getattr(b, f)}})
    return out


def _words(d: dict[str, tuple[int, int]]) -> str:
    def say(f: str, v: int) -> str:
        e = {"state": P.EstimateState, "resting": P.EstimateState, "level": P.PackLevel}.get(f)
        return e(v).name if e is not None and v in e._value2member_map_ else str(v)
    return ", ".join(f"{f} differs" if isinstance(a, list) else f"{f} {say(f, a)} recorded, {say(f, b)} replayed" for f, (a, b) in d.items())


def report_text(r: dict[str, Any], most: int = 20) -> str:
    n = sum(r["records"].values())
    out = [f"readings    {r['readings']} through the stages, {r['priors']} changes of what was asked",
           f"records     {', '.join(f'{r["records"][k]} {k}' for k in ('POSTURE', 'BATTERY', 'MOTION', 'BLOCKS'))}: "
           f"{n - len(r['unlike'])} alike, {len(r['unlike'])} not"]
    if r["moved"]:
        out.append(f"pictures    {r['moved']} against the one before: {r['doubts']['used']} motions to be used; not: "
                   + (", ".join(f"{k} {v}" for k, v in r["doubts"].most_common() if k != "used") or "none"))
    if r.get("missing"):
        out.append(f"pictures    not run: {r['missing']}")
    if not r["priors"]:
        out.append("no PRIOR    the posture asked is that of the POSTURE records; the head's tilt is not known")
    for u in r["unlike"][:most]:
        out.append(f"  {u['t_us'] / 1e6:9.3f} s {u['record']}: {_words(u['recorded_replayed'])}")
    if len(r["unlike"]) > most:
        out.append(f"  ... and {len(r['unlike']) - most} more (--json has all)")
    for name, x in r["times"].items():
        out.append(f"stage       {name}: {x['runs']} runs, mean {x['sum_us'] / x['runs']:.1f} us, worst {x['worst_us']} us "
                   f"of {x['budget_us']}")
    return "\n".join(out)


def main(args: argparse.Namespace) -> int:
    try:
        numbers = {k: float(v) for k, _, v in (s.partition("=") for s in args.set)}
        data, missing = flight.read_file(args.file)[1], ""
        try:
            data = pictures.rebuild(data, pictures.Store())
        except pictures.Missing as e:
            missing = str(e)
        r = {**report(data, numbers), "missing": missing}
    except (OSError, ValueError) as e:
        print(f"stages: {e}", file=sys.stderr)
        return 1
    print(json.dumps(r, indent=1) if args.json else report_text(r))
    return 0
