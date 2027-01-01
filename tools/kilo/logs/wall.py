"""``kilo log wall FILE.krec``: how far Kilo really went, measured against a
wall with the distance sensor in his eyes.

A forward walk toward a flat wall is recorded like any other walk (``kilo
runs --fetch``). What its readings say is the mind's library's to work out
(kernel/mind/learn/wall.h, which says how; its numbers are ``[loops.wall]``
in protocol/model.toml). This asks it of each walk of a recording and prints:

- the distance travelled: the wall's distance standing still before the
  walk less the one standing still after it (or, where he did not stand
  still long enough to measure, the straight-line fit's at that moment);
- what the plan commanded: how far the feet on the floor pushed the body;
- the share of that he really went (``ground_frac``; the slip is 1 less
  it), from the two still ends and, as a check, fitted over every reading;
- per stretch at one speed: the measured speed against the commanded one,
  and the distance per step cycle;
- the heading (+ = the nose turning left) and the sideways drift it implies;
- an error estimate, the terms named.

``--tape START END``, a tape measure from the wall to the front of the eyes
before and after, takes the place of the speed of sound the sensor assumes.
"""

from __future__ import annotations

import ctypes as C
import json
import math
from dataclasses import asdict, dataclass, field
from typing import Any

from kilo import core
from kilo.logs import flight
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_protocol as P


@dataclass
class Stretch:
    pattern: str
    speed_set: float         # mm/s the walk was set to (backward: -)
    steer: float
    period_ms: float
    t_from: float
    t_to: float
    n: int = 0
    speed_mm_s: float | None = None      # measured against the wall
    speed_se: float | None = None
    feet_mm_s: float | None = None       # what the plan's feet pushed in the same time
    per_cycle_mm: float | None = None    # measured, per step cycle
    feet_per_cycle_mm: float | None = None


@dataclass
class WallWalk:
    run: int
    pattern: str
    speed_set: float
    steered: bool
    seconds: float                        # first step to last
    cycles: float
    readings: int = 0
    used: int = 0
    dropped: dict[str, int] = field(default_factory=dict)
    noise_mm: float | None = None         # one reading's noise (robust, from neighbouring readings)
    fit_rms_mm: float | None = None       # the readings about the one-wall fit
    one_gait: bool = False                # it says how far this gait goes of what its feet push ([model.travel])
    quality: str = ""                     # "" = a wall measurement; else why it is not one
    start_mm: float | None = None         # the wall, from the body origin, before
    start_how: str = ""
    start_n: int = 0
    end_mm: float | None = None
    end_how: str = ""
    end_n: int = 0
    travel_mm: float | None = None
    travel_err_mm: float | None = None
    err_terms: dict[str, float] = field(default_factory=dict)
    commanded_mm: float = 0.0             # the support feet's push, first step to last
    commanded_speed_mm: float = 0.0       # the set speed x the time walked (the stretches' sum)
    ground_frac: float | None = None      # travel / commanded (1 = no slip)
    ground_frac_err: float | None = None
    slip: float | None = None
    fit_ground_frac: float | None = None  # the same, fitted over every reading
    fit_ground_frac_se: float | None = None
    model_ground_frac: float | None = None
    mind_pushed_mm: float | None = None   # the mind's own odometry (the walk's last ``odometry`` mark):
    mind_travel_mm: float | None = None   # its push, and that x its [model.travel] ground fraction
    mind_ground_frac: float | None = None
    heading_deg: float | None = None      # at the last step, + = left
    heading_err_deg: float | None = None
    gyro_bias_dps: float | None = None
    drift_mm: float | None = None         # sideways at the end, + = left
    pitch_corr_mm: float = 0.0            # the largest pitch/place correction made to one reading
    heading_corr_mm: float = 0.0          # ...and heading correction
    stretches: list[Stretch] = field(default_factory=list)
    tape: dict[str, float] | None = None
    notes: list[str] = field(default_factory=list)


# ---- asking the library -----------------------------------------------------------------------

def _known(v: Any) -> Any:
    return None if isinstance(v, float) and math.isnan(v) else v


def _named(call: Any, values: Any) -> dict[str, Any]:
    return {call(i).decode(): v for i, v in enumerate(values)}


def _quality(o: dict[str, Any]) -> str:
    turned = f"turned more than {P.LOOP_WALL_HEADING_MAX_DEG:.0f} degrees from the start"
    return ("", f"the readings do not follow one flat wall ahead (they stray {o['fit_rms'] or 0:.0f} mm from it, one reading's "
                f"noise is {max(o['noise'] or 0, 1):.0f} mm): something else was in the beam, or he turned", turned,
            "walked backward or stood for part of it")[o["no_wall"]]


def _notes(w: WallWalk, o: dict[str, Any]) -> list[str]:
    out = []
    if not o["offset_known"]:
        out.append("the gyro's resting offset is not known (too short a time still before the walk): no heading, no heading correction")
    if w.used < P.LOOP_WALL_MIN_READINGS:
        return out + ["too few readings to measure"]
    if w.travel_mm is None:
        return out + ["no wall distance at one end"]
    if w.steered:
        out.append("steered: the commanded push is the four feet's mean; the heading correction assumes a flat wall square to the start")
    if w.dropped.get("turned too far"):
        out.append(f"turned more than {P.LOOP_WALL_HEADING_MAX_DEG:.0f} degrees: those readings left out")
    return out


def _taped(tape: tuple[float, float], w: WallWalk, model: BodyModel) -> dict[str, Any]:
    t0, t1 = tape
    return {"start_mm": t0, "end_mm": t1, "travel_mm": t0 - t1, "sensor_start_mm": round(w.start_mm - model.outline.nose_x, 1),
            "sensor_end_mm": round(w.end_mm - model.outline.nose_x, 1),
            "sensor_scale": round((t0 - t1) / w.travel_mm, 4) if w.travel_mm else None}


def of_walk(s: flight.Stream, run: int, model: BodyModel | None = None, tape: tuple[float, float] | None = None) -> WallWalk | None:
    """What the walk of that run id says (kernel/host/core/learn.h kl_wall_walk). None: not a forward walk with planned
    steps."""
    m, so = model or BodyModel(), core.lib()
    says, rows = core.struct("kl_wall")(), (core.struct("kl_wall_stretch") * 64)()
    n = so.kl_wall_walk(s.rec._h, m.on_the_pi(), run, tape is not None, C.byref(says), rows, len(rows))
    if n < 0:
        return None
    o = {k: _known(v) for k, v in core.as_dict(says).items()}
    how = {side: "" if o[side] is None else "still" if o[f"{side}_still"] else "fit" for side in ("start", "end")}
    w = WallWalk(run, o["gait"], o["speed_set"], bool(o["steered"]), o["seconds"], o["cycles"], o["readings"], o["used"],
                 {k: v for k, v in _named(so.kl_left_name, o["left"]).items() if v}, o["noise"], o["fit_rms"], bool(o["one_gait"]), _quality(o),
                 o["start"], how["start"], o["start_n"], o["end"], how["end"], o["end_n"], o["travel"], o["travel_err"],
                 {k: v for k, v in _named(so.kl_term_name, o["err"]).items() if not math.isnan(v)}, o["commanded"],
                 o["commanded_speed"], o["ground"], o["ground_err"], None if o["ground"] is None else round(1 - o["ground"], 3),
                 o["fit_ground"], o["fit_ground_se"], m.ground_frac_of(o["gait"]), o["mind_pushed"], o["mind_travel"],
                 o["mind_ground"], o["heading"], o["heading_err"], o["offset"], o["drift"], o["pitch_corr"], o["heading_corr"])
    for r in rows[:n]:
        w.stretches.append(Stretch(*(_known(v) for v in core.as_dict(r).values())))
    w.notes = _notes(w, o)
    if tape is not None and w.travel_mm is not None:
        w.tape = _taped(tape, w, m)
    return w


def analyse(s: flight.Stream, run: int | None = None, model: BodyModel | None = None,
            tape: tuple[float, float] | None = None) -> list[WallWalk]:
    """Every forward walk that is whole in the recording (kilo runs --fetch has each whole)."""
    ws = [of_walk(s, r.id, model, tape) for r in s.runs
          if r.kind == "walk" and run in (None, r.id) and r.begin_us is not None and r.end_us is not None]
    return [w for w in ws if w is not None]


# ---- printing --------------------------------------------------------------------------------

def _f(v: float | None, fmt: str = ".0f", unit: str = "") -> str:
    return "-" if v is None else f"{v:{fmt}}{unit}"


def format_walk(w: WallWalk) -> str:
    lines = [f"walk {w.run}: {w.pattern} at {w.speed_set:g} mm/s{' (steered)' if w.steered else ''}, "
             f"{w.seconds:.1f} s, {w.cycles:.1f} step cycles; readings {w.used} used of {w.readings}"
             + (f" (left out: {', '.join(f'{k} {v}' for k, v in sorted(w.dropped.items()))})" if w.dropped else "")]
    if w.quality:
        lines.append(f"  NOT A WALL MEASUREMENT: {w.quality}")
    if w.noise_mm is not None:
        lines.append(f"  one reading's noise {w.noise_mm:.1f} mm; the readings about the one-wall fit "
                     f"{_f(w.fit_rms_mm, '.1f')} mm")
    lines.append(f"  wall before {_f(w.start_mm)} mm ({w.start_how}, {w.start_n} readings), after {_f(w.end_mm)} mm "
                 f"({w.end_how}, {w.end_n} readings)  [from the body's origin, corrected]")
    if w.travel_mm is not None:
        lines.append(f"  travelled  {w.travel_mm:.0f} +- {_f(w.travel_err_mm)} mm   "
                     f"(" + ", ".join(f"{k} {v:g}" for k, v in w.err_terms.items()) + ")")
    lines.append(f"  commanded  {w.commanded_mm:.0f} mm by the feet on the floor; {w.commanded_speed_mm:.0f} mm by "
                 "the set speed x the time")
    if w.ground_frac is not None:
        lines.append(f"  went {w.ground_frac:.3f} +- {w.ground_frac_err:.3f} of the feet's push (slip {w.slip:+.3f})"
                     f"; fitted over every reading {_f(w.fit_ground_frac, '.3f')} +- {_f(w.fit_ground_frac_se, '.3f')}"
                     + (f"; the model says {w.model_ground_frac:g}" if w.model_ground_frac is not None else ""))
    if w.mind_travel_mm is not None:
        lines.append(f"  the mind's odometry: the feet pushed {_f(w.mind_pushed_mm)} mm, x {_f(w.mind_ground_frac, 'g')} "
                     f"= went {w.mind_travel_mm:.0f} mm"
                     + (f" (measured here: {w.travel_mm:.0f} +- {_f(w.travel_err_mm)})" if w.travel_mm is not None else ""))
    if w.ground_frac is not None and not w.quality and w.model_ground_frac is not None:
        lines.append(f"  for the model: [model.travel] {w.pattern}_ground_frac = {w.ground_frac:.2f} (protocol/learned.toml; "
                     "the mean of a few such walks, and say where it comes from in [model.about])")
    if w.heading_deg is not None:
        lines.append(f"  heading at the last step {w.heading_deg:+.1f} +- {w.heading_err_deg:.1f} deg (+ = left; gyro "
                     f"offset {w.gyro_bias_dps:+.2f} deg/s), sideways drift about {_f(w.drift_mm, '+.0f')} mm")
    lines.append(f"  corrections at most: pitch and sensor place {w.pitch_corr_mm:.1f} mm, heading "
                 f"{w.heading_corr_mm:.1f} mm")
    for s in [s for s in w.stretches if s.speed_mm_s is not None]:
        lines.append(f"  stretch {s.t_from:5.1f}..{s.t_to:5.1f} s {s.pattern} set {s.speed_set:g} mm/s"
                     f"{f' steer {s.steer:+g}' if s.steer else ''}: measured {_f(s.speed_mm_s, '.1f')} +- "
                     f"{_f(s.speed_se, '.1f')} mm/s, feet {_f(s.feet_mm_s, '.1f')} mm/s; per cycle "
                     f"({s.period_ms:g} ms) {_f(s.per_cycle_mm, '.1f')} mm measured, "
                     f"{_f(s.feet_per_cycle_mm, '.1f')} mm feet ({s.n} readings)")
    short = sum(1 for s in w.stretches if s.speed_mm_s is None)
    if short:
        lines.append(f"  ({short} stretch{'es' if short > 1 else ''} at one setting too short to measure on its own)")
    if w.tape:
        t = w.tape
        lines.append(f"  tape: {t['start_mm']:g} -> {t['end_mm']:g} mm, travel {t['travel_mm']:g} mm; the sensor "
                     f"read {t['sensor_start_mm']:g} -> {t['sensor_end_mm']:g} mm (wall to the eyes); "
                     f"its scale {_f(t['sensor_scale'], '.4f')}")
    for n in w.notes:
        lines.append(f"  note: {n}")
    return "\n".join(lines)


def main(args: Any) -> int:
    import sys

    try:
        s = flight.load(args.file)
    except (OSError, ValueError) as e:
        print(f"cannot read {args.file}: {e}", file=sys.stderr)
        return 1
    ws = analyse(s, args.run, tape=tuple(args.tape) if args.tape else None)
    if not ws:
        print(f"{args.file}: no forward walk with planned steps in it", file=sys.stderr)
        return 1
    if args.json:
        print(json.dumps([asdict(w) for w in ws], indent=1))
    else:
        print("\n".join(format_walk(w) for w in ws))
    return 0
