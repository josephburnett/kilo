"""The neck as his recordings show it: the axis his head pans about and the share of what they are told its two servos turn
([model.head] pan_tip_deg, pan_lean_deg, pan_scale, tilt_scale; kernel/mind/state/view.h head_in_body is the one place that has
them), learned from the stretches in which he stands still and only his head moves.

    python -m kilo.logs neck [FILE.krec | DIR ...] [--json]     (default: every boot in data/)

Per recording (kernel/mind/learn/neck.h, through the core library): the pairs of pictures that count, and the neck that leaves
least of how the picture turned between them. It is read three ways and the first that has enough is the boot's:

  points, steady   the points two pictures share (TRACKS), about which the head was told to turn steadily: the head's slow
                   sweep (`kilo measure head --host`) is made for this
  picture, steady  each picture's own motion (MOTION), the same pairs
  picture          each picture's own motion over every pair: fast looks and plays. The servos' own way of following where a
                   move begins and ends is in it, and a fast picture's motion reads short: good for the axis, rough for the shares

The points of a fast move are not used: its middle smears, and what is left are its two ends.

The neck's four numbers are fitted with the lens held at the model's ([model.camera] focal): a servo's share is what shows of
its turn by that lens, so the two together say rightly how a picture moves. What the pairs say of the lens itself, fitted
freely, is told beside it (`lens`): it is kept by hand, and a change of it makes the shares anew.

`python -m kilo.logs refresh` learns the four over all boots ([learning] neck_turns, neck_learn).
"""

from __future__ import annotations

import argparse
import ctypes as C
import json
import math
import sys
from pathlib import Path
from statistics import median
from typing import Any

from kilo import core, private
from kilo.core import recording
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

NAMES = ("tip", "lean", "pan", "tilt", "lens", "late_ms")   # a neck's six numbers, as the library has them
NUMBERS = {"tip": "pan_tip_deg", "lean": "pan_lean_deg", "pan": "pan_scale", "tilt": "tilt_scale"}  # [model.head]'s
DIGITS = {"tip": 1, "lean": 1, "pan": 3, "tilt": 3, "lens": 3, "late_ms": 0}
WAYS = (("points", True), ("picture", True), ("picture", False))


def asked(rec: recording.Recording, by: str, steady: bool, neck: dict[str, float] | None = None) -> dict[str, Any]:
    """The library's kl_neck of a recording, read one way. ``neck``: what such a one leaves is told too."""
    o = core.struct("kl_neck")()
    core.lib().kl_neck_of(rec._h, by != "points", steady, None if neck is None else core.doubles([neck[k] for k in NAMES]), C.byref(o))
    d = core.as_dict(o)
    return {k: list(v) if hasattr(v, "__len__") else v for k, v in d.items()}


def says(rec: recording.Recording) -> dict[str, Any] | None:
    """The neck a recording says, by the first way that has enough: a row of NECK_TURNS. None: it says none."""
    for by, steady in WAYS:
        d = asked(rec, by, steady)
        if by == "points" and not d["by_points"]:
            continue
        if not d["any"] or not d["left_held_deg"] <= P.LOOP_NECK_LEFT_MOST_PCT / 100 * d["moved_deg"]:
            continue
        num = lambda v, k: None if math.isnan(v) else round(v, DIGITS[k] + 1)  # noqa: E731
        return {"by": by, "steady": steady, "pairs": d["pairs"], "stretches": d["stretches"], "pan_deg": round(d["pan_deg"], 1), "tilt_deg": round(d["tilt_deg"], 1),
                **{k: num(d["held"][i], k) for i, k in enumerate(NAMES) if k != "lens"},
                **{f"{k}_sd": num(d["held_sd"][i], k) for i, k in enumerate(NAMES) if k != "lens"},
                "focal": float(kilo_spec.load()["model"]["camera"]["focal"]),  # the lens it was worked out with
                "lens": num(d["is"][4], "lens"), "lens_sd": num(d["sd"][4], "lens"),
                "free": {k: num(d["is"][i], k) for i, k in enumerate(NAMES) if k in NUMBERS},
                "moved_deg": round(d["moved_deg"], 3), "left_deg": round(d["left_held_deg"], 3), "left_plain_deg": round(d["left_plain_deg"], 3)}
    return None


def turns(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """NECK_TURNS of a boot, a stage of [learning] (kilo.logs.learning): the neck it says, or nothing."""
    row = says(s.rec)
    return [row] if row else []


def model_neck(learned: str | None = None) -> dict[str, float]:
    """The model's neck as the library's six numbers: its own lens, no later."""
    head = kilo_spec.load(learned)["model"]["head"]
    return {**{k: float(head[v]) for k, v in NUMBERS.items()}, "lens": 1.0, "late_ms": 0.0}


def learn(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] neck_learn: the neck's four numbers, each the middle over the boots that say a neck: those in which the head
    turned steadily where there are any, else all. The lens against the model's is told, not written."""
    from kilo.logs import learning

    def sure(v: dict[str, float], own: list[float | None]) -> float:
        """No surer than each boot's own fit is: two boots that agree to 0.001, each sure to 0.1, are sure to 0.1."""
        there = [x for x in own if x is not None]
        return max(learning.spread(list(v.values())) or 0.0, math.sqrt(sum(x * x for x in there) / max(len(there), 1)))

    # (a servo's share is what shows of its turn by the lens it was worked out with: rows of another lens than the model's wait for
    # the computer that has their pictures to make them anew)
    focal_now = float(kilo_spec.load(learned)["model"]["camera"]["focal"])
    rows = {boot: r[0] for boot, r in sorted(kept.of("NECK_TURNS").items()) if r and r[0]["focal"] == focal_now}
    if any(r["steady"] for r in rows.values()):
        rows = {b: r for b, r in rows.items() if r["steady"]}
    head = kilo_spec.load(learned)["model"]["head"]
    out = []
    tol = {"tip": P.LOOP_NECK_TIP_TOL_DEG, "lean": P.LOOP_NECK_TIP_TOL_DEG, "pan": P.LOOP_NECK_SHARE_TOL, "tilt": P.LOOP_NECK_SHARE_TOL}
    for k, key in NUMBERS.items():
        v = {str(b): r[k] for b, r in rows.items() if r.get(k) is not None}
        if not v:
            continue
        mid, told = median(v.values()), float(head[key])
        sd = sure(v, [rows[int(b)].get(f"{k}_sd") for b in v])
        # ... and from how far the servo was told: a share learned over a part of its way says less of the rest of it
        what = "pairs of pictures with the head told to turn"
        if k in ("pan", "tilt"):
            over = max(rows[int(b)][f"{k}_deg"] for b in v)
            joint = next(j for j in P.JOINT_INFO.values() if j.name == f"head_{k}")
            what += f" (the {k} told through {over:.0f} deg at most in a boot, of the {joint.hi - joint.lo} it goes through: beyond that the share rests on the model)"
        out.append(learning.Shows(f"model.head.{key}", "neck_learn", sorted(map(int, v)), sum(rows[int(b)]["pairs"] for b in v), what,
                                  "deg" if k in ("tip", "lean") else "", told, mid, sd, v, tol[k], DIGITS[k],
                                  leaves=learning.leaves_middle(v.values(), told, median=True)))
    v = {str(b): r["lens"] for b, r in rows.items() if r.get("lens") is not None}
    if v:
        focal = focal_now
        by = {b: x * rows[int(b)]["focal"] for b, x in v.items()}
        # (the lens is another than the model's from the tolerance on, and from what it is unsure by on, as the neck's numbers: two
        # boots that say 0.92 and 1.13 do not say 1.03, nor do two that agree, each sure to 0.1)
        spread = sure(by, [rows[int(b)].get("lens_sd") for b in v])
        out.append(learning.Shows("model.camera.focal", "neck_learn", sorted(map(int, v)), sum(rows[int(b)]["pairs"] for b in v), "pairs of pictures with the head told to turn",
                                  "", focal, median(by.values()), spread, by, max(P.LOOP_NECK_SHARE_TOL, spread or 0.0), 3, sets=False,
                                  leaves=learning.leaves_middle(by.values(), focal, median=True)))
    return learned, out, []


# ---- the report ----------------------------------------------------------------------------------------------

def report(path: Path) -> dict[str, Any]:
    """What a recording says of the neck, each way it can be read, and what the model's neck leaves of the same pairs."""
    s = private.load_room(path)
    model = model_neck()
    ways = []
    for by, steady in WAYS:
        d = asked(s.rec, by, steady, model)
        if by == "points" and not d["by_points"]:
            continue
        ways.append({"by": by, "steady": steady, "pairs": d["pairs"], "stretches": d["stretches"], "pan_deg": d["pan_deg"], "tilt_deg": d["tilt_deg"], "any": bool(d["any"]),
                     "held": dict(zip(NAMES, d["held"])), "held_sd": dict(zip(NAMES, d["held_sd"])), "free": dict(zip(NAMES, d["is"])), "free_sd": dict(zip(NAMES, d["sd"])),
                     "tied": [NAMES[d["tied"][0]], NAMES[d["tied"][1]], d["tied_by"]], "moved_deg": d["moved_deg"], "left_deg": d["left_held_deg"],
                     "left_free_deg": d["left_deg"], "left_plain_deg": d["left_plain_deg"], "left_model_deg": d["left_with_deg"]})
    return {"file": path.name, "apart": private.apart(s.rec), "ways": ways, "says": says(s.rec)}


def _pm(v: float, sd: float, digits: int) -> str:
    return "?" if v is None or math.isnan(v) else f"{v:.{digits}f}" + ("" if sd is None or math.isnan(sd) else f" +-{sd:.{digits}f}")


def text(r: dict[str, Any]) -> str:
    out = [r["file"]]
    if "TRACKS" in r["apart"]:
        out.append(f"  points     {private.apart_text({'TRACKS': r['apart']['TRACKS']})}")
    for w in r["ways"]:
        how = f"{w['by']}{', steady' if w['steady'] else ''}"
        if not w["any"]:
            out.append(f"  {how:<16} {w['pairs']} pairs, the pan told over {w['pan_deg']:.0f} deg: too little to say a neck")
            continue
        h, hs, f, fs = w["held"], w["held_sd"], w["free"], w["free_sd"]
        out.append(f"  {how:<16} {w['pairs']} pairs in {w['stretches']} stretches, the pan told over {w['pan_deg']:.0f} deg and the tilt over {w['tilt_deg']:.0f}")
        out.append(f"      the neck      tipped {_pm(h['tip'], hs['tip'], 1)} deg forward, leaned {_pm(h['lean'], hs['lean'], 1)} to his left; the pan turns "
                   f"{_pm(h['pan'], hs['pan'], 3)} of what it is told, the tilt {_pm(h['tilt'], hs['tilt'], 3)} (by the model's lens); the head {_pm(h['late_ms'], hs['late_ms'], 0)} ms later than the model has it")
        out.append(f"      the lens free {_pm(f['lens'], fs['lens'], 3)} of the model's, then tipped {_pm(f['tip'], fs['tip'], 1)}, pan {_pm(f['pan'], fs['pan'], 3)}, tilt {_pm(f['tilt'], fs['tilt'], 3)}; "
                   f"most tied to each other: {w['tied'][0]} and {w['tied'][1]} ({w['tied'][2]:+.2f})")
        out.append(f"      left          {w['left_deg']:.3f} deg a pair of {w['moved_deg']:.3f} turned; an upright neck that turns all it is told leaves {w['left_plain_deg']:.3f}, the model's {w['left_model_deg']:.3f}")
    s = r["says"]
    out.append("  says       " + ("no neck" if s is None else f"by {s['by']}{', steady' if s['steady'] else ''}: tip {s['tip']}, lean {s['lean']}, pan {s['pan']}, tilt {s['tilt']}"))
    return "\n".join(out)


def main(args: argparse.Namespace) -> int:
    from kilo.logs import sources

    files: list[Path] = []
    for p in map(Path, args.files or [sources.DATA]):
        files += sources.boots(p) if p.is_dir() else [p]
    try:
        rows = [report(f) for f in files]
    except (OSError, ValueError) as e:
        print(f"neck: {e}", file=sys.stderr)
        return 1
    print(json.dumps(rows, indent=1) if args.json else "\n".join(text(r) for r in rows))
    return 0
