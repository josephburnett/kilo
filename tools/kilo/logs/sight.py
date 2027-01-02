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

The grid of the floor is the estimator's too (kernel/mind/map/grid.h): its cells as the records say them (GRID_AT, GRID_CELLS),
drawn as a small map, and what the distance sensor's readings left against it (RANGE_GRID_RESIDUAL). And what he chose to do to
know more (ACT_CHOICE, kernel/mind/map/choose.h), with what each act of the exploring mode then gave against what was
expected (ACT, kernel/mind/behaviour/explore.h).
"""

from __future__ import annotations

import argparse
import ctypes as C
import json
import math
import sys
from collections import Counter
from collections.abc import Iterator
from dataclasses import dataclass
from statistics import mean, median
from pathlib import Path
from typing import Any

from kilo import core, private
from kilo.logs import flight, pictures
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STAGES

SIGHT = tuple(n for n, s in STAGES.items() if not s.loop)  # the stages of sight's two cores



# What each reading of RANGE_MAP_RESIDUAL was, in words (its flag): the flag FLOOR is of the beam, not of the reading.
RANGE_WORDS = {"floor": "taken with the beam looking down past where a floor is in view (not held against the map, whatever they read: the floor's echo or the room beyond)",
               "unexplained": "with nothing of the map in the beam", "used": "that set the map's size", "gated": "further off the map than the two can be apart",
               "held": "held against the map"}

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


@dataclass
class Grid:
    """The grid of the floor at a moment, in the map's own mm (GRID_AT): the corner of cell 0, 0, a cell's side, how many
    along each side, and what each cell that was ever said is (GRID_CELLS)."""
    t_us: int
    x0: float
    y0: float
    cell: float
    side: int
    cells: dict[tuple[int, int], int]


def grids(s: flight.Stream) -> Iterator[Grid]:
    """The grid after each record of it: each cell what GRID_CELLS last said of it, moved as GRID_AT says."""
    g = Grid(0, 0.0, 0.0, 0.0, 0, {})
    said = [{**r, "cells": c} for r, c in zip(s.records("GRID_CELLS"), s.whole("GRID_CELLS", "cells"))]
    for r in sorted(s.records("GRID_AT") + said, key=lambda r: (r["t_us"], "n" in r)):
        if "event" in r:
            cells: dict[tuple[int, int], int] = {}
            if r["event"] == P.GridEvent.MOVED and g.cell:
                di, dj = round((r["x0"] - g.x0) / g.cell), round((r["y0"] - g.y0) / g.cell)
                cells = {(i - di, j - dj): v for (i, j), v in g.cells.items() if 0 <= i - di < r["side"] and 0 <= j - dj < r["side"]}
            g = Grid(r["t_us"], r["x0"], r["y0"], r["cell"], r["side"], cells)
        else:
            new = {(r["cells"][3 * k], r["cells"][3 * k + 1]): r["cells"][3 * k + 2] for k in range(r["n"])}
            g = Grid(r["t_us"], g.x0, g.y0, g.cell, g.side, {**g.cells, **new})
        yield g


def grid(s: flight.Stream) -> dict[str, Any] | None:
    """The grid of the floor at the end, as its records say it (grids()). None: no grid in the recording."""
    ats = s.records("GRID_AT")
    if not ats:
        return None
    F = P.Floor
    *_, last = grids(s)
    cells, x0, y0, cell = last.cells, last.x0, last.y0, last.cell
    events = Counter(P.GridEvent(r["event"]).name for r in ats)
    is_ = Counter(F(v & 3).name for v in cells.values())
    floor = sum(1 for v in cells.values() if v & 3 == F.FREE and v & 4)
    # (floor taken on assumption, on a floor that gives no echo: bit 3, which before host.walk_format 40 was part of how sure)
    new = any(r["walk_format"] >= 40 for r in s.records("START"))
    assumed = sum(1 for v in cells.values() if v & 3 == F.FREE and v & 4 and v & 8) if new else 0
    rs = s.records("RANGE_GRID_RESIDUAL")
    G = P.RangeGridFlags
    both = [r for r in rs if r["flags"] & G.ECHO and r["flags"] & G.EXPECTED and not r["flags"] & G.FLOOR]
    ws = s.records("WHERE")
    return {"cell_mm": cell, "x0": x0, "y0": y0, "events": dict(events), "said": len(s.records("GRID_CELLS")),
            "free": is_["FREE"], "blocked": is_["BLOCKED"], "floor_ends": is_["DROP"], "walkable": floor, "assumed": assumed,
            "cells": {f"{i},{j}": v for (i, j), v in sorted(cells.items()) if v & 3},
            "he": [ws[-1]["x"], ws[-1]["y"], ws[-1]["heading"]] if ws else None,
            "range": {"readings": len(rs), "echoes": sum(bool(r["flags"] & G.ECHO) for r in rs), "floor": sum(bool(r["flags"] & G.FLOOR) for r in rs),
                      "no_floor": sum(bool(r["flags"] & G.NO_FLOOR) for r in rs), "expected": len(both),
                      "new": sum(1 for r in rs if r["flags"] & G.ECHO and not r["flags"] & (G.EXPECTED | G.FLOOR)),
                      "gone": sum(1 for r in rs if r["flags"] & G.EXPECTED and (not r["flags"] & G.ECHO or r["off"] > 2 * cell)),
                      "off_mm": round(mean(abs(r["off"]) for r in both)) if both else None} if rs else None}


def drawn(g: dict[str, Any]) -> list[str]:
    """The grid as text, x up the page and y to the left as he sees it from where the map began: `#` blocked, `=` floor he may
    walk on, `.` free (nothing stands there; whether there is floor nobody has said), `v` the floor did not answer, blank
    unknown; `K` where he says he is (to within the map's size)."""
    cells = {tuple(int(n) for n in k.split(",")): v for k, v in g["cells"].items()}
    if not cells:
        return []
    he = None
    if g["he"] is not None and g["cell_mm"]:
        he = (int((g["he"][0] - g["x0"]) // g["cell_mm"]), int((g["he"][1] - g["y0"]) // g["cell_mm"]))
    every = list(cells) + ([he] if he else [])
    i0, i1 = min(i for i, _ in every), max(i for i, _ in every)
    j0, j1 = min(j for _, j in every), max(j for _, j in every)
    mark = {P.Floor.BLOCKED: "#", P.Floor.DROP: "v"}
    rows = []
    for i in range(i1, i0 - 1, -1):
        rows.append("".join("K" if (i, j) == he else " " if (v := cells.get((i, j), 0)) & 3 == 0 else mark.get(v & 3, "=" if v & 4 else ".")
                            for j in range(j1, j0 - 1, -1)).rstrip())
    return rows


def footing(s: flight.Stream) -> dict[str, Any] | None:
    """The floor about his feet as he knew it from where he stood (FOOTING, kernel/mind/map/footing.h): how far it let his feet go, and what
    moved him that his steps do not explain (OFF_FEET). None: neither in the recording."""
    fs, off = s.records("FOOTING"), s.records("OFF_FEET")
    if not fs and not off:
        return None
    G = P.FootingFlags
    held = [f for f in fs if f["flags"] & G.ANY]
    return {"said": len(fs), "none": len(fs) - len(held), "cleared": sum(bool(f["flags"] & G.CLEARED) for f in fs),
            "ahead_most_mm": max((f["ahead"] for f in held), default=0), "back_most_mm": max((f["back"] for f in held), default=0),
            "turn_most_deg": max((max(f["left"], f["right"]) for f in held), default=0), "room_most_mm": max((f["room"] for f in held), default=0),
            "could_walk": sum(f["ahead"] > 0 for f in held), "could_turn": sum(max(f["left"], f["right"]) > 0 for f in held),
            "answered": sum(bool(f["flags"] & G.ANSWERS) for f in fs), "assumed": sum(bool(f["flags"] & G.ASSUMED) for f in fs),
            "unseen": sum(bool(f["flags"] & G.UNSEEN) for f in fs),
            "last": ({k: fs[-1][k] for k in ("frame", "stood", "heard", "seen", "assumed", "ahead", "back", "left", "right", "room", "carried")} if fs else None),
            "off_feet": dict(Counter(P.OffFeet(o["by"]).name for o in off if o["by"] not in (P.OffFeet.NONE, P.OffFeet.POSED)))}


def act_text(c: dict[str, Any]) -> str:
    """What a choice (ACT_CHOICE) would have him do."""
    act = P.Act(c["act"]).name
    what = {"LOOK": f" pan {c['pan']} tilt {c['tilt']}", "FIND": f" pan {c['pan']} tilt {c['tilt']}" if not c["turn"] else f" turn {c['turn']:.0f} deg",
            "TURN": f" turn {c['turn']:.0f} deg", "NONE": ""}.get(act, f" to {c['x']}, {c['y']} mm")
    return act.lower() + what


def acts(s: flight.Stream) -> dict[str, Any] | None:
    """What he chose to do to know more, and what each act of the exploring mode gave. None: neither in the recording."""
    chosen, did = s.records("ACT_CHOICE"), s.records("ACT")
    if not chosen and not did:
        return None
    A, E = P.Act, P.ActEvent
    done = [a for a in did if a["event"] == E.DONE and a["act"] != A.NONE]
    kinds = ("LOOK", "TURN", "WALK", "PASS", "FIND")
    chosen = [{**c, "score": [v / 100 for v in w]} for c, w in zip(chosen, s.whole("ACT_CHOICE", "score"))]  # (hundredths a second)
    return {"choices": dict(Counter(A(c["act"]).name for c in chosen)),
            "last": [{"frame": c["frame"], "act": A(c["act"]).name, "pan": c["pan"], "tilt": c["tilt"], "turn": c["turn"], "x": c["x"], "y": c["y"],
                      "gain": c["gain"], "cost_s": c["cost"], "known": c["known"], "walkable": c["walkable"], "placed": c["placed"], "weak": c["weak"],
                      "lost": bool(c["flags"] & P.ActFlags.LOST), "scores": dict(zip(kinds, c["score"]))} for c in chosen[-8:]],
            "modes": [E(a["event"]).name for a in did if a["event"] in (E.MODE_ON, E.MODE_OFF)],
            "began": dict(Counter(A(a["act"]).name for a in did if a["event"] == E.BEGAN)),
            "ended": dict(Counter(E(a["event"]).name for a in did if a["event"] not in (E.MODE_ON, E.MODE_OFF, E.BEGAN))),
            "refused_by": dict(Counter(P.KeyReason(a["reason"]).name for a in did if a["event"] == E.REFUSED)),
            "gave": {k: {"acts": len(of), "expected": round(mean(a["expected"] for a in of), 1), "off": round(mean(a["off"] for a in of), 1),
                         "took_s": round(mean(a["took"] for a in of), 1)}
                     for k in kinds if (of := [a for a in done if A(a["act"]).name == k])}}


def report(path: Path) -> dict[str, Any]:
    s = private.load_room(path)  # (the points and the map are not in the repository: whole where the store has them)
    p = pictures.report(s)
    return {"file": path.name, "apart": private.apart(s.rec), "frames": p["frames"], "missed": p["missed"], "pictures": p["pictures"], "shed": p["shed"],
            "stages": {n: x for n, x in p["stages"].items() if n in SIGHT}, "tracks": pictures.followed(s), "light": p["light"], "unused": p["unused"], "where": where(s),
            "grid": grid(s), "footing": footing(s), "acts": acts(s),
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
        out.append(f"  points     {_n(t['tracks_all'])} a picture over all {t['pictures']} pictures; {_n(t['tracks'])} over the {t['used']} that could be "
                   f"used, {t['fewest']} at least, {_n(t['begun'])} new and {_n(t['dropped'])} lost in each" + (f"; not used: {none}" if none else ""))
        out.append(f"  followed   {t['lives']} points, the middle one over {_n(t['life'], 0)} pictures, one in ten over more than {_n(t['life_long'], 0)}, "
                   f"the longest over {t['longest']}")
        if t["made"]:
            out.append(f"  truth      the made run '{t['made']}': {t['held']} places, the middle one {_n(t['off_px'], 2)} px off, one in twenty over "
                       f"{_n(t['off_most_px'], 2)}; {t['strayed']} points of {t['lives']} strayed over {_n(t['strayed_px'], 0)} px; {t['unseen']} places "
                       "said of what could not be seen")
    out += pictures.light_text(r["light"], r["unused"], "  light      ")
    for e in r["in_use"]:
        out.append("  in use     " + (f"by {' and '.join(b.lower() for b in e['by'])}" if e["by"] else "no longer") + f" ({e['why'].lower()})")
    if (w := r["where"]) is None:
        out.append("  where      kept outside the repository, and its store is not here (WHERE)" if r["apart"].get("WHERE") else "  where      nothing recorded (WHERE)")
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
            out.append(f"  residual   distance sensor against the map: {x['readings']} readings: " + ", ".join(f"{v} {RANGE_WORDS.get(k, k.replace('_', ' '))}" for k, v in x.items() if k not in ("readings", "off_mm"))
                       + (f"; {x['off_mm']} mm off where it told the size" if x["off_mm"] is not None else ""))
        if (x := w["truth"]) is not None:
            out.append(f"  truth      the made run '{x['made']}': where he said he was, {x['held']} pictures: {_n(x['place_mm'])} mm rms, {_n(x['place_most_mm'])} at most; "
                       f"{_n(x['heading_deg'], 2)} deg rms, {_n(x['heading_most_deg'], 2)} at most; no further off than he said in {100 * x['place_covered']:.0f} % and {100 * x['heading_covered']:.0f} %")
    if (g := r["grid"]) is not None:
        out.append(f"  grid       {g['free']} cells free ({g['walkable']} of them floor he may walk on, {g['assumed']} of those on assumption), {g['blocked']} blocked, {g['floor_ends']} where the floor did not "
                   f"answer; a cell is {g['cell_mm']:.0f} mm; said in {g['said']} records; " + ", ".join(f"{k.lower().replace('_', ' ')} {v}" for k, v in g["events"].items()))
        out += ["             " + row for row in drawn(g)]
        if (x := g["range"]) is not None:
            out.append(f"  residual   distance sensor against the grid: {x['readings']} readings, {x['echoes']} echoes, {x['floor']} of the floor, {x['no_floor']} with no floor "
                       f"where the beam looked at it; {x['expected']} where the grid had something" + (f", {x['off_mm']} mm off it" if x["off_mm"] is not None else "")
                       + f"; {x['new']} of something the grid did not have, {x['gone']} of nothing where it had something")
    if (f := r["footing"]) is not None:
        if f["said"]:
            x = f["last"]
            out.append(f"  footing    the floor he knew from where he stood, said {f['said']} times ({f['none']} with none, let go {f['cleared']} times): it let him walk in "
                       f"{f['could_walk']} and turn in {f['could_turn']}; at most {f['ahead_most_mm']} mm ahead, {f['back_most_mm']} back, a turn of {f['turn_most_deg']:.0f} deg; "
                       f"at the end {x['ahead']} mm ahead, {x['back']} back, {x['left']:.0f} deg left, {x['right']:.0f} right, from {x['stood']} places stood on, "
                       f"{x['heard']} heard, {x['seen']} seen and {x['assumed']} assumed; the floor had answered in {f['answered']} of them, and the ground was taken on "
                       f"assumption in {f['assumed']}; in {f['unseen']} sight could not say whether he still stood where he took it, and it held no foot")
        if f["off_feet"]:
            out.append("  off feet   moved by what his steps do not explain: " + ", ".join(f"{v} by a {k.lower()}" for k, v in f["off_feet"].items()))
    if (a := r["acts"]) is not None:
        for m in a["modes"]:
            out.append(f"  exploring  {'began' if m == 'MODE_ON' else 'ended'}")
        out.append("  chosen     " + (", ".join(f"{v} {k.lower()}" for k, v in a["choices"].items()) or "nothing"))
        for c in a["last"]:
            out.append(f"  choice     picture {c['frame']}: {act_text({**c, 'act': P.Act[c['act']]})}: {c['gain']:.1f} cells' worth in {c['cost_s']:.1f} s" + (" (lost)" if c["lost"] else "")
                       + "; a second of each: " + ", ".join(f"{k.lower()} {v:.2f}" for k, v in c["scores"].items() if v)
                       + f"; {c['known']} cells known, {c['walkable']} floor, {c['placed']} landmarks, {c['weak']} without a distance")
        if a["began"]:
            out.append("  acts       begun: " + ", ".join(f"{v} {k.lower()}" for k, v in a["began"].items()) + "; ended: "
                       + (", ".join(f"{v} {k.lower()}" for k, v in a["ended"].items()) or "none")
                       + ("; refused by " + ", ".join(f"{k.lower().replace('_', ' ')} {v}" for k, v in a["refused_by"].items()) if a["refused_by"] else ""))
        for k, x in a["gave"].items():
            out.append(f"  residual   {k.lower()}: {x['acts']} ended as meant in {x['took_s']} s each; expected {x['expected']} cells' worth, {x['off']:+.1f} off that")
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
