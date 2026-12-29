"""What sight made of a recording, a row a boot: how many pictures, how many points he followed in each and for how long,
what each stage of sight took against its budget, and what was left out and why.

    python -m kilo.logs sight FILE.krec|DIR ... [--json]

The points are the recording's TRACKS, counted by the core library (kernel/host/core/tracks.h). For a made recording
(kernel/host/build/made-recording, a MARK says so) they are also held against the room they are of: how far each point is from
where the truth has it, how many went astray, how many were said of a place nobody could see. The pictures, the stages'
times and what there was no room for are as `kilo.logs pictures` has them.

Where he is and the map are the estimator's records (kernel/mind/map/): where he said he was at the end and how sure, in how
many pictures he was lost and how often he found himself again, the keyframes and landmarks of the map, the map's file on
the card, and what each residual left: his landmarks in the picture (SEEN_RESIDUAL), his steps and the gyro against
sight between keyframes (STEP_RESIDUAL, HEADING_RESIDUAL), the distance sensor against the map (RANGE_MAP_RESIDUAL). For a
made recording where he said he was is held against where the run had him (kernel/host/core/tracks.h).
"""

from __future__ import annotations

import argparse
import ctypes as C
import json
import math
import sys
from collections import Counter
from statistics import mean, median
from pathlib import Path
from typing import Any

from kilo import core, private
from kilo.logs import flight, pictures
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STAGES

SIGHT = tuple(n for n, s in STAGES.items() if not s.loop)  # the stages of sight's two cores


def where(s: flight.Stream) -> dict[str, Any] | None:
    """Where he is and the map, from the estimator's records. None: no WHERE in the recording."""
    ws = s.records("WHERE")
    if not ws:
        return None
    F, I = P.WhereFlags, P.MapItemFlags
    last, seen = ws[-1], [r for r in s.records("SEEN_RESIDUAL") if r["seen"] > r["out"]]
    steps = [r for r in s.records("STEP_RESIDUAL") if not r["flags"] & (P.MapResidualFlags.LOST | P.MapResidualFlags.NO_BODY)]
    turns = [r for r in s.records("HEADING_RESIDUAL") if not r["flags"] & (P.MapResidualFlags.LOST | P.MapResidualFlags.NO_BODY)]
    ranges, keys, marks = s.records("RANGE_MAP_RESIDUAL"), s.records("KEYFRAME"), s.records("LANDMARK")
    used = [r for r in ranges if r["flags"] == P.RangeMapFlags.USED]
    truth = core.struct("kl_where_truth")()
    return {
        "pictures": len(ws), "lost": sum(bool(w["flags"] & F.LOST) for w in ws), "no_view": sum(bool(w["flags"] & F.NO_VIEW) for w in ws),
        "no_body": sum(bool(w["flags"] & F.NO_BODY) for w in ws), "size_told": sum(bool(w["flags"] & F.SCALE_HELD) for w in ws),
        "finds": [{"frame": f["frame"], "alike": f["alike"], "held": f["held"], "jumped_mm": round(math.hypot(f["x"] - f["was_x"], f["y"] - f["was_y"]))}
                  for f in s.records("FOUND")],
        # (the reader gives a field in its own unit: mm, degrees, a share)
        "at_end": {"x_mm": last["x"], "y_mm": last["y"], "heading_deg": last["heading"], "sd_x_mm": last["sd_x"],
                   "sd_y_mm": last["sd_y"], "sd_heading_deg": last["sd_heading"], "lost": bool(last["flags"] & F.LOST),
                   "held": last["held"], "share": last["share"], "sd_share": last["sd_share"]},
        "keyframes": {"taken": sum(k["flags"] == I.NEW for k in keys), "forgotten": sum(bool(k["flags"] & I.FORGOTTEN) for k in keys)},
        "landmarks": {"placed": sum(bool(m["flags"] & I.NEW) for m in marks), "moved": sum(bool(m["flags"] & I.MOVED) for m in marks),
                      "forgotten": sum(bool(m["flags"] & I.FORGOTTEN) for m in marks), "on_the_floor": sum(bool(m["flags"] & I.FLOOR) and bool(m["flags"] & I.NEW) for m in marks)},
        "set_aside": len(s.records("MOVING")), "adjusted": len(s.records("MAP_ADJUSTED")),
        "file": [{"event": P.MapFileEvent(f["event"]).name, "keys": f["keys"], "landmarks": f["landmarks"], "bytes": f["bytes"]} for f in s.records("MAP_FILE")],
        "seen": {"pictures": len(seen), "rms_px": round(mean(r["rms"] for r in seen) / 256, 2), "out_pct": round(100 * sum(r["out"] for r in seen) / sum(r["seen"] for r in seen), 1),
                 "wide": round(sum(r["wide"] / 1e4 * r["wide_px2"] for r in seen) / w2, 4) if (w2 := sum(r["wide_px2"] for r in seen)) else None} if seen else None,
        "steps": {"stretches": len(steps), "share": round(median(r["share"] for r in steps), 3), "off_mm": round(mean(abs(r["off"]) for r in steps), 1),
                  "size_told": sum(bool(r["flags"] & P.MapResidualFlags.SCALE_HELD) for r in steps)} if steps else None,
        "turns": {"stretches": len(turns), "off_deg": round(mean(abs(r["off"]) for r in turns), 2), "drift_dps": turns[-1]["drift"],
                  "sd_drift_dps": turns[-1]["sd_drift"]} if turns else None,
        "range": {"readings": len(ranges), **{k.lower(): v for k, v in Counter(P.RangeMapFlags(r["flags"]).name if r["flags"] else "HELD" for r in ranges).items()},
                  "off_mm": round(mean(abs(r["off"]) for r in used)) if used else None} if ranges else None,
        "truth": core.as_dict(truth) if core.lib().kl_where_truth_of(s.rec._h, C.byref(truth)) else None,
    }


def report(path: Path) -> dict[str, Any]:
    s = private.load_room(path)  # (the points and the map are not in the repository: whole where the store has them)
    p = pictures.report(s)
    return {"file": path.name, "apart": private.apart(s.rec), "frames": p["frames"], "missed": p["missed"], "pictures": p["pictures"], "shed": p["shed"],
            "stages": {n: x for n, x in p["stages"].items() if n in SIGHT}, "tracks": pictures.followed(s), "where": where(s),
            "in_use": [{"by": [f.name for f in P.SightUse if r["by"] & f], "why": P.SightSessionEvent(r["why"]).name} for r in s.records("SIGHT_USE")],
            "sessions": [{"event": P.SightSessionEvent(r["event"]).name, "for_s": r["for_s"], "pictures": r["pictures"]}
                         for r in s.records("SIGHT_SESSION")]}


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
        out.append(f"  points     {private.apart_text(r['apart'])}" if "TRACKS" in r["apart"] else "  points     none recorded (TRACKS)")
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
    for e in r["in_use"]:
        out.append("  in use     " + (f"by {' and '.join(b.lower() for b in e['by'])}" if e["by"] else "no longer") + f" ({e['why'].lower()})")
    if (w := r["where"]) is None:
        out.append("  where      nothing recorded (WHERE)")
    else:
        e = w["at_end"]
        out.append(f"  where      at the end {e['x_mm']:.0f}, {e['y_mm']:.0f} mm heading {e['heading_deg']:.1f} deg, sure to {e['sd_x_mm']:.0f}, {e['sd_y_mm']:.0f} mm and "
                   f"{e['sd_heading_deg']:.1f} deg" + (", LOST" if e["lost"] else "") + f"; {e['held']} landmarks held; he goes {e['share']:.2f} +-{e['sd_share']:.2f} of his feet's push")
        out.append(f"  pictures   {w['pictures']} said where he is: lost in {w['lost']}, the camera's place unknown in {w['no_view']}, nothing of the body in {w['no_body']}; "
                   f"the map's size told in {w['size_told']}")
        for f in w["finds"]:
            out.append(f"  found      at picture {f['frame']}: {f['alike']} looks alike, {f['held']} landed; he was {f['jumped_mm']} mm from where he held himself to be")
        k, m = w["keyframes"], w["landmarks"]
        if not (gone := r["apart"].keys() & {"KEYFRAME", "LANDMARK", "MOVING"}):
            out.append(f"  map        {k['taken']} keyframes ({k['forgotten']} forgotten), {m['placed']} landmarks placed ({m['on_the_floor']} on the floor, {m['moved']} moved by "
                       f"the adjustment, {m['forgotten']} forgotten), {w['set_aside']} points set aside as moving, {w['adjusted']} adjustments")
        else:
            out.append(f"  map        its keyframes and landmarks are not here ({', '.join(sorted(gone))}); {w['adjusted']} adjustments")
        for f in w["file"]:
            out.append(f"  map file   {f['event'].lower().replace('_', ' ')}" + (f": {f['keys']} keyframes, {f['landmarks']} landmarks, {f['bytes']} B" if f["bytes"] else ""))
        if (x := w["seen"]) is not None:
            out.append(f"  residual   landmarks in the picture: {x['rms_px']} px rms over {x['pictures']} pictures, {x['out_pct']} % not where a place of his puts them"
                       + (f"; the lens reads {x['wide']:+.4f} wide" if x["wide"] is not None else ""))
        if (x := w["steps"]) is not None:
            out.append(f"  residual   steps against sight: {x['stretches']} stretches, he goes {x['share']} of the push, {x['off_mm']} mm off a stretch; "
                       f"the map's size told in {x['size_told']}")
        if (x := w["turns"]) is not None:
            out.append(f"  residual   gyro against sight: {x['stretches']} stretches, {x['off_deg']} deg off a stretch; drift {x['drift_dps']:+.3f} +-{x['sd_drift_dps']:.3f} deg/s")
        if (x := w["range"]) is not None:
            out.append(f"  residual   distance sensor against the map: {x['readings']} readings: " + ", ".join(f"{v} {k.replace('_', ' ')}" for k, v in x.items() if k not in ("readings", "off_mm"))
                       + (f"; {x['off_mm']} mm off where it told the size" if x["off_mm"] is not None else ""))
        if (x := w["truth"]) is not None:
            out.append(f"  truth      the made run '{x['made']}': where he said he was, {x['held']} pictures: {_n(x['place_mm'])} mm rms, {_n(x['place_most_mm'])} at most; "
                       f"{_n(x['heading_deg'], 2)} deg rms, {_n(x['heading_most_deg'], 2)} at most; no further off than he said in {100 * x['place_covered']:.0f} % and {100 * x['heading_covered']:.0f} %")
    for n, x in r["stages"].items():
        skipped = ", ".join(f"{k.removeprefix('SKIPPED_').lower()} {v}" for k, v in x["skipped"].items())
        took = f"mean {x['mean_us']} us, worst {x['worst_us']} of {x['budget_us']}" if not (t and t["made"]) else "not timed: its clock stands still"
        out.append(f"  stage      {n}: {x['runs']} runs, {took}"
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
