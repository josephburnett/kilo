"""What the distance sensor reads of a floor it looks down at, as his recordings show it: the numbers of ``[model.sensor]``
that the one rule of the floor's echo goes by (kernel/mind/state/view.h floor_echo): which part of the beam's cone answers,
how much later the echo reads than the way along that ray, and the window about the two.

    python -m kilo.logs floor [FILE.krec | DIR ...] [--json]     (default: every boot in data/)

Per recording (kernel/mind/learn/floor.h, through the core library): the readings taken while he stood with his head down, the
rule that leaves least of them, and what the model's rule leaves of the same readings. The measuring run for it is the slow nod
(`kilo measure nod --host`), on a floor with nothing within a metre.

The readings give one curve, the reading against how steeply the beam looked. They do not tell apart the part of the cone that
answers, the sensor's own zero and its place in the head: see kernel/mind/learn/floor.h.

Where the echo comes from on a smooth floor. A smooth, hard floor throws a slanted beam away: the one way back to the sensor
is from the point straight below it, through the beam's skirt, as far off the axis as the beam is from straight down (28 to
40 degrees at the angles his neck reaches). That echo is weak, so the sensor times it some waves late: the readings come in
steps of 4.3 mm (half a wave of its sound), they read 30 to 50 mm more than his height, more the flatter the beam, and they
stop where the beam is some 40 degrees from straight down. Boot 58's readings on the wood floor are all of that; they fit
an echo from ahead of him with a smaller lateness as well, and lying (another height) fits both. So the place is not
learned. What would settle it is in the report: each look down by itself (`looks`), so that the slow nod made three times,
on the bare floor, with a folded towel on the floor from 12 cm ahead of his front feet on, and from 8 cm on, says at which
of them the floor's echo goes: under his head the echo stays in all three; from ahead it goes with the towel.

`python -m kilo.logs refresh` learns the numbers over all boots ([learning] floor_heard, floor_learn).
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

from kilo import core
from kilo.core import recording
from kilo.logs import flight
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

NAMES = ("answer", "late")   # a rule's two numbers, as the library has them
NUMBERS = {"answer": "floor_answer_deg", "late": "floor_late_mm", "under": "floor_under_mm", "over": "floor_over_mm"}  # [model.sensor]'s
UNIT = {"answer": "deg", "late": "mm", "under": "mm", "over": "mm"}
DIGITS = {"answer": 1, "late": 1, "under": 1, "over": 1}


def asked(rec: recording.Recording, rule: dict[str, float] | None = None) -> dict[str, Any]:
    """The library's kl_floor of a recording. ``rule``: what such a one leaves is told too."""
    o = core.struct("kl_floor")()
    core.lib().kl_floor_of(rec._h, None if rule is None else core.doubles([rule[k] for k in NAMES]), C.byref(o))
    d = core.as_dict(o)
    return {k: list(v) if hasattr(v, "__len__") else v for k, v in d.items()}


def readings(rec: recording.Recording, rule: dict[str, float] | None = None) -> list[dict[str, Any]]:
    """The readings that count, each with what the rule says it should have read."""
    cap = 1 << 16
    rows = (core.struct("kl_floor_heard") * cap)()
    n = core.lib().kl_floor_heard_of(rec._h, None if rule is None else core.doubles([rule[k] for k in NAMES]), rows, cap)
    return [core.as_dict(rows[i]) for i in range(min(n, cap))]


def says(rec: recording.Recording) -> dict[str, Any] | None:
    """The rule a recording says: a row of FLOOR_ECHOES. None: it says none."""
    d = asked(rec)
    if not d["any"] or not d["left_mm"] <= P.LOOP_FLOOR_LEFT_MOST_MM:
        return None
    num = lambda v: None if math.isnan(v) else round(v, 2)  # noqa: E731
    return {"readings": d["readings"], "looks": d["looks"], "down_lo": round(d["down_lo"], 1), "down_hi": round(d["down_hi"], 1),
            "answer": num(d["is"][0]) if d["told_answer"] else None, "answer_sd": num(d["sd"][0]), "late": num(d["is"][1]), "late_sd": num(d["sd"][1]),
            "late_at": num(d["is"][0]), "under": num(d["under"]), "over": num(d["over"]), "left_mm": num(d["left_mm"]), "left_model_mm": num(d["left_model_mm"]),
            "tied": num(d["tied"])}


def heard(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """FLOOR_ECHOES of a boot, a stage of [learning] (kilo.logs.learning): the rule it says, or nothing."""
    row = says(s.rec)
    return [row] if row else []


def model_rule(learned: str | None = None) -> dict[str, float]:
    sensor = kilo_spec.load(learned)["model"]["sensor"]
    return {k: float(sensor[NUMBERS[k]]) for k in NAMES}


def learn(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] floor_learn: the four numbers, each the middle over the boots that say it. The part of the cone that answers
    is said only by the boots in which the beam looked down over enough; how much later the echo reads goes with it, so that
    is taken from the same boots where there are any."""
    from kilo.logs import learning

    rows = {boot: r[0] for boot, r in sorted(kept.of("FLOOR_ECHOES").items()) if r}
    if any(r["answer"] is not None for r in rows.values()):
        rows = {b: r for b, r in rows.items() if r["answer"] is not None}
    sensor = kilo_spec.load(learned)["model"]["sensor"]
    out = []
    tol = {"answer": P.LOOP_FLOOR_ANSWER_TOL_DEG, "late": P.LOOP_FLOOR_LATE_TOL_MM, "under": P.LOOP_FLOOR_LATE_TOL_MM, "over": P.LOOP_FLOOR_LATE_TOL_MM}
    for k, key in NUMBERS.items():
        v = {str(b): r[k] for b, r in rows.items() if r.get(k) is not None}
        if not v:
            continue
        mid, told = median(v.values()), float(sensor[key])
        own = [rows[int(b)].get(f"{k}_sd") for b in v]
        own_sd = math.sqrt(sum(x * x for x in own if x is not None) / max(sum(x is not None for x in own), 1))
        sd = max(learning.spread(list(v.values())) or 0.0, own_sd) or None
        lo, hi = min(rows[int(b)]["down_lo"] for b in v), max(rows[int(b)]["down_hi"] for b in v)
        what = (f"readings of a floor taken standing with the head down (the beam {lo:.0f} to {hi:.0f} deg below level: beyond that the rule rests on its form; "
                "the part of the cone that answers, the sensor's zero and its place in the head are not told apart; the readings step by half a wave, "
                "as a weak echo from straight below the sensor would: where the echo comes from is not learned, item 652)")
        out.append(learning.Shows(f"model.sensor.{key}", "floor_learn", sorted(map(int, v)), sum(rows[int(b)]["readings"] for b in v), what,
                                  UNIT[k], told, mid, sd, v, tol[k], DIGITS[k], boots_min=P.LOOP_FLOOR_BOOTS_MIN,
                                  leaves=learning.leaves_middle(v.values(), told, median=True)))
    return learned, out, []


# ---- the report ----------------------------------------------------------------------------------------------

def report(path: Path) -> dict[str, Any]:
    """What a recording says of the floor's echo, and what the model's rule leaves of the same readings, by how steeply the beam looked."""
    s = flight.load(path)
    model = model_rule()
    d = asked(s.rec, model)
    rows = readings(s.rec, model)
    by: dict[int, list[float]] = {}
    for r in rows:
        by.setdefault(int(r["down"] // 4) * 4, []).append(r["mm"] - r["said"])
    looks: dict[int, list[dict[str, Any]]] = {}
    for r in rows:
        looks.setdefault(r["look"], []).append(r)
    return {"file": path.name, "looked": d["looked"], "readings": d["readings"], "looks": d["looks"], "down": [d["down_lo"], d["down_hi"]],
            "by_look": [{"look": k, "from_s": v[0]["at_s"], "to_s": v[-1]["at_s"], "n": len(v), "off_mid": median(x["mm"] - x["said"] for x in v)} for k, v in sorted(looks.items())],
            "says": says(s.rec), "model": model, "left_model_mm": d["left_with_mm"],
            "by_down": [{"down": k, "n": len(v), "off_mid": median(v), "off_lo": min(v), "off_hi": max(v)} for k, v in sorted(by.items())]}


def text(r: dict[str, Any]) -> str:
    out = [r["file"]]
    if not r["readings"]:
        out.append(f"  {r['looked']} readings standing with the beam at the floor, none from where a floor can answer")
        return "\n".join(out)
    out.append(f"  {r['readings']} readings from where a floor can answer, of {r['looked']} taken standing with the beam at the floor, in {r['looks']} looks down; "
               f"the beam {r['down'][0]:.0f} to {r['down'][1]:.0f} deg below level")
    s = r["says"]
    if s is None:
        out.append("  says       no rule: too few")
    else:
        part = "the model's part of the cone" if s["answer"] is None else f"the part of the cone {s['answer']:+.1f} deg off the axis" + ("" if s["answer_sd"] is None else f" +-{s['answer_sd']:.1f}")
        out.append(f"  says       {part}, the echo {s['late']:.1f} mm late" + ("" if s["late_sd"] is None else f" +-{s['late_sd']:.1f}") +
                   f"; all but {P.LOOP_FLOOR_BAND_PCT:g} % a side within -{s['under']:.1f} and +{s['over']:.1f} mm of that; it leaves {s['left_mm']:.1f} mm a reading" +
                   ("" if s["tied"] is None else f"; the two numbers go together by {s['tied']:+.2f}"))
    out.append(f"  the model  {r['model']['answer']:+.1f} deg, {r['model']['late']:.1f} mm late: leaves {r['left_model_mm']:.1f} mm a reading")
    for b in r["by_down"]:
        out.append(f"      beam {b['down']:2d} to {b['down'] + 4:2d} deg down: {b['n']:4d} readings, the middle {b['off_mid']:+6.1f} mm off the model's rule ({b['off_lo']:+.0f} to {b['off_hi']:+.0f})")
    for b in r["by_look"]:
        out.append(f"      look {b['look'] + 1:2d}, {b['from_s']:7.1f} to {b['to_s']:7.1f} s: {b['n']:4d} readings of the floor, the middle {b['off_mid']:+6.1f} mm off the model's rule")
    return "\n".join(out)


def main(args: argparse.Namespace) -> int:
    from kilo.logs import sources

    files: list[Path] = []
    for p in map(Path, args.files or [sources.DATA]):
        files += sources.boots(p) if p.is_dir() else [p]
    try:
        rows = [report(f) for f in files]
    except (OSError, ValueError) as e:
        print(f"floor: {e}", file=sys.stderr)
        return 1
    if not args.json:
        rows = [r for r in rows if r["looked"] or len(files) == 1]
    print(json.dumps(rows, indent=1) if args.json else "\n".join(text(r) for r in rows))
    return 0
