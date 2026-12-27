"""A recording run through the stages of the control loop again: what he is (state_estimate) and his battery
(battery_now), by the mind's own code (kernel/host/core/replay.h) over the recorded TELEMETRY, EVENT and PRIOR.

    python -m kilo.logs stages FILE.krec [--set loops.posture.side_deg=50 ...] [--json]

With the source's numbers it says where the recording's POSTURE and BATTERY records differ from what the stages
make of the same readings today; with --set, what other numbers of the model (protocol/model.toml, by table and
name) would have made of them. The marks of the battery (what a key's move needs) are today's. Then what the
stages cost on Kilo (TIMES). In a recording from before PRIOR the
posture asked is that of its POSTURE records, and where the head was held is not known.
"""

from __future__ import annotations

import argparse
import ctypes as C
import json
import sys
from collections import Counter
from typing import Any, Iterator

from kilo import core
from kilo.logs import flight
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STAGES

R = P.WalkRecord
POSTURE = ("state", "resting", "down", "reflex")
BATTERY = ("level", "tired", "board_low", "board_critical", "rested_mv")


def records(data: bytes) -> Iterator[tuple[int, int, bytes]]:
    """(kind, t_us, payload) of every whole record, in the order they were made."""
    for b in flight.parse_blocks(data).blocks:
        if b.problem and b.problem != "cut":
            continue
        body = data[b.offset + flight.HDR:b.offset + b.have]
        for _, kind, t, at, ln, have in flight.raw_records(body):
            if have == ln:
                yield kind, b.t0_us + t, bytes(body[at:at + ln])


def replay(data: bytes, numbers: dict[str, float] | None = None) -> Iterator[tuple[int, int, bytes, Any | None]]:
    """The records, each with what the stages say after it (a kc_stages_says; None before the first reading)."""
    so, numbers = core.lib(), numbers or {}
    names = (C.c_char_p * len(numbers))(*(n.encode() for n in numbers))
    why = C.create_string_buffer(160)
    run = so.kc_replay_new(names, core.doubles(numbers.values()), len(numbers), why)
    if not run:
        raise ValueError(why.value.decode())
    says, any_ = core.struct("kc_stages_says")(), False
    try:
        for kind, t, p in records(data):
            any_ = bool(so.kc_replay_feed(run, int(kind), t, p, len(p), C.byref(says))) or any_
            yield kind, t, p, says if any_ else None
    finally:
        so.kc_replay_free(run)


def report(data: bytes, numbers: dict[str, float] | None = None) -> dict[str, Any]:
    out: dict[str, Any] = {"readings": 0, "priors": 0, "records": Counter(), "unlike": [], "times": {}}
    at = None
    for kind, t, p, says in replay(data, numbers):
        out["priors"] += kind == R.PRIOR
        if says is not None and says.at_us != at:
            at = says.at_us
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
            name = P.Stage(r.stage).name
            x = out["times"].setdefault(name, {"runs": 0, "sum_us": 0, "worst_us": 0, "budget_us": STAGES[name].budget_us})
            x["runs"] += r.runs
            x["sum_us"] += r.sum_us
            x["worst_us"] = max(x["worst_us"], r.max_us)
    return out


def _words(d: dict[str, tuple[int, int]]) -> str:
    def say(f: str, v: int) -> str:
        e = {"state": P.EstimateState, "resting": P.EstimateState, "level": P.PackLevel}.get(f)
        return e(v).name if e is not None and v in e._value2member_map_ else str(v)
    return ", ".join(f"{f} {say(f, a)} recorded, {say(f, b)} replayed" for f, (a, b) in d.items())


def report_text(r: dict[str, Any], most: int = 20) -> str:
    n = sum(r["records"].values())
    out = [f"readings    {r['readings']} through the stages, {r['priors']} changes of what was asked",
           f"records     {r['records']['POSTURE']} POSTURE, {r['records']['BATTERY']} BATTERY: {n - len(r['unlike'])} alike, "
           f"{len(r['unlike'])} not"]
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
        r = report(flight.read_file(args.file)[1], numbers)
    except (OSError, ValueError) as e:
        print(f"stages: {e}", file=sys.stderr)
        return 1
    print(json.dumps(r, indent=1) if args.json else report_text(r))
    return 0
