"""What sight made of a recording, a row a boot: how many pictures, how many points he followed in each and for how long,
what each stage of sight took against its budget, and what was left out and why.

    python -m kilo.logs sight FILE.krec|DIR ... [--json]

The points are the recording's TRACKS, counted by the core library (kernel/host/core/tracks.h). For a made recording
(kernel/host/build/made-recording, a MARK says so) they are also held against the room they are of: how far each point is from
where the truth has it, how many went astray, how many were said of a place nobody could see. The pictures, the stages'
times and what there was no room for are as `kilo.logs pictures` has them.
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from pathlib import Path
from typing import Any

from kilo import core
from kilo.logs import flight, pictures
from kilo.protocol.kilo_streams import STAGES

SIGHT = tuple(n for n, s in STAGES.items() if not s.loop)  # the stages of sight's two cores


def tracks(s: flight.Stream) -> dict[str, Any] | None:
    """kl_tracks_of: None: the recording has no TRACKS."""
    out = core.struct("kl_tracks")()
    if not core.lib().kl_tracks_of(s.rec._h, out):
        return None
    return {k: None if isinstance(v, float) and math.isnan(v) else v for k, v in core.as_dict(out).items()}


def report(path: Path) -> dict[str, Any]:
    s = flight.load(path)
    p = pictures.report(s)
    return {"file": path.name, "frames": p["frames"], "missed": p["missed"], "pictures": p["pictures"], "shed": p["shed"],
            "stages": {n: x for n, x in p["stages"].items() if n in SIGHT}, "tracks": tracks(s),
            "sessions": [{k: r[k] for k in ("event", "for_s", "pictures")} for r in s.records("SIGHT_SESSION")]}


def _n(v: float | None, places: int = 1) -> str:
    return "?" if v is None else f"{v:.{places}f}"


def text(r: dict[str, Any]) -> str:
    out = [r["file"]]
    if not r["frames"]:
        return f"{r['file']}\n  no camera frame in it"
    out.append(f"  pictures   {r['frames']}, {r['missed']} the worker did not get to; recorded: "
               + ", ".join(f"{n} {p['pictures']}" for n, p in r["pictures"].items()))
    for e in r["sessions"]:
        out.append(f"  session    {e['event'].lower()}" + (f" after {e['for_s']} s, {e['pictures']} pictures" if e["event"] != "BEGAN" else f", for {e['for_s']} s"))
    if (t := r["tracks"]) is None:
        out.append("  points     none recorded (TRACKS)")
    else:
        none = ", ".join(f"{t[k]} {k.replace('_', ' ')}" for k in ("blurred", "dark", "no_picture") if t[k])
        out.append(f"  points     {_n(t['tracks'])} a picture, {t['fewest']} at least; {_n(t['begun'])} new and {_n(t['dropped'])} lost in each; "
                   f"{t['pictures']} pictures looked at" + (f", without any: {none}" if none else ""))
        out.append(f"  followed   {t['lives']} points, the middle one over {_n(t['life'], 0)} pictures, one in ten over more than {_n(t['life_long'], 0)}, "
                   f"the longest over {t['longest']}")
        if t["made"]:
            out.append(f"  truth      the made run '{t['made']}': {t['held']} places, the middle one {_n(t['off_px'], 2)} px off, one in twenty over "
                       f"{_n(t['off_most_px'], 2)}; {t['strayed']} points of {t['lives']} strayed over {_n(t['strayed_px'], 0)} px; {t['unseen']} places "
                       "said of what could not be seen")
    for n, x in r["stages"].items():
        skipped = ", ".join(f"{k.removeprefix('SKIPPED_').lower()} {v}" for k, v in x["skipped"].items())
        out.append(f"  stage      {n}: {x['runs']} runs, mean {x['mean_us']} us, worst {x['worst_us']} of {x['budget_us']}"
                   + (f"; {x['over']} over" if x["over"] else "") + (f"; left out: {skipped}" if skipped else ""))
    for k, e in r["shed"].items():
        out.append(f"  NOT KEPT   {k}: {e['count']} ({', '.join(e['why']) or 'before this stretch'})")
    return "\n".join(out)


def files(asked: list[str]) -> list[Path]:
    from kilo.logs import sources

    return [f for a in asked for f in (sources.boots(Path(a)) if Path(a).is_dir() else [Path(a)])]


def main(args: argparse.Namespace) -> int:
    try:
        rows = [report(f) for f in files(args.files)]
    except (OSError, ValueError) as e:
        print(f"sight: {e}", file=sys.stderr)
        return 1
    print(json.dumps(rows, indent=1) if args.json else "\n\n".join(text(r) for r in rows))
    return 0
