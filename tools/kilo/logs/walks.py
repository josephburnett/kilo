"""What every recorded walk says against the model's travel (``[model.travel]``): one row per stretch of a walk
at one setting, and the fits those rows give.

What a stretch says and what many say together is the mind's library's to work out (kernel/mind/learn/travel.h and
wall.h, which say how; their numbers are ``[loops.travel]`` and ``[loops.wall]``). This asks it of every walk, keeps
each walk once, and prints. Per stretch:

- what was asked: the gait, the direction, the speed, the steer, the swing, its seconds, and the build;
- the pack: the pack at rest before the walk (battery.Pack) and the lowest reading during the stretch;
- the turn: the gyro's yaw rate (+ = the nose turning left) against what the plan's feet ask as two wheels would, and
  the gait's own turn it leaves;
- the rock: the roll and the pitch's swing per step cycle, measured and as the plan's prediction had it;
- the sway: how far off what the model has him sway (kernel/mind/engine/sway.h) he was, reading by reading: the watch's
  residual as recorded, or made by the same stages from what was planned and sent (events.watch);
- the board's mean balance correction;
- per walk: the wall's ground fraction (kilo.logs.wall) when the walk was one gait straight toward a wall the
  sensor followed, and the heading hold's own report (its learned own turn, trim, bound).

The fits (``fit``) are over the engine's walks (the step clock's gaits, the ones the model is for; the tuned
planner's walk, trot and crawl before it had other periods and shapes, and its rows are kept and counted
apart): per gait and motion (straight, turning in place) the line measured yaw = frac x wheels + own, the own turn by
boot, and its trend with speed and the pack; the ground fraction per gait; the swing per cycle per gait and speed;
the residual of the sway per gait, direction and speed, and the readings at which the watch's rules for a play would have
stopped him (nothing stops a walk by them).

``shows``, ``learn_turn`` and ``learn_ground`` are stages of [learning] (kilo.logs.learning): the walks of every boot are
kept in data/learned.json (``data_facts`` reads them), the tests hold the model's numbers to them, and
``python -m kilo.logs refresh`` sets each gait's own turn in the spec to their mean over boots.
"""

from __future__ import annotations

import ctypes as C
import json
import math
from collections import Counter
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from typing import Any

from kilo import core
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

GAITS = ("walk", "trot", "crawl")


def _known(v: Any) -> Any:
    return None if isinstance(v, float) and math.isnan(v) else v


def _nan(v: Any) -> float:
    return math.nan if v is None else v


@dataclass
class Row:
    """One stretch of a walk at one setting."""
    boot: int | None
    build: str
    kernel: str                   # "engine" (the step clock: the gaits the model is for) or "planner" (before it)
    run: int
    t_s: float                    # the stretch's start, seconds since the mind started
    gait: str
    dir: str
    speed: float                  # mm/s, as set
    steer: float
    swing_ticks: int
    period_ms: float
    seconds: float                # measured (after SETTLE_TICKS)
    rested_mv: int | None         # the pack at rest before the walk
    low_mv: int | None            # its lowest reading during the stretch
    bias_dps: float | None        # the gyro's offset taken off
    yaw_dps: float | None         # measured, + left
    wheels_dps: float | None      # what the feet ask of two wheels track_mm apart, + left
    roll_swing: float | None      # deg per cycle, measured
    roll_swing_model: float | None  # ...as the plan predicted it
    pitch_swing: float | None     # nose up, the same
    pitch_swing_model: float | None
    corr_roll: float | None       # the board's mean correction, deg
    corr_pitch: float | None
    readings: int = 0                 # ... compared with the sway
    sway_roll: float | None = None    # its residual, deg: rms about its mean ...
    sway_pitch: float | None = None   # (nose down +, TELEMETRY's)
    sway_roll_off: float | None = None    # ... and the mean
    sway_pitch_off: float | None = None
    would_stop: dict[str, int] = field(default_factory=dict)  # the readings a rule of the watch was passed at, by rule

    @property
    def motion(self) -> str:
        return "turn" if self.dir in ("left", "right") else "straight"

    def own_dps(self, model: Any) -> float | None:
        """The gait's own turn this stretch shows: its yaw less the model's share of its wheels (+ left)."""
        return _known(core.lib().kl_own_yaw(model.on_the_pi(), _stretches([self])))


@dataclass
class WalkFact:
    """One walk: its stretches, the wall's ground fraction, the heading hold's report."""
    boot: int | None
    build: str
    kernel: str
    run: int
    rows: list[Row] = field(default_factory=list)
    wall: dict[str, Any] | None = None
    heading: dict[str, Any] | None = None


def model_yaw(model: Any, gait: str, motion: str, wheels_dps: float) -> float | None:
    """The model's turn (deg/s, + left) for the feet's wheels in this gait and motion; None: not a gait."""
    return _known(core.lib().kl_model_yaw(model.on_the_pi(), gait.encode(), motion == "turn", wheels_dps))


def _stretches(rows: list[Row]) -> Any:
    """The rows as the library has them (kernel/host/core/learn.h kl_stretch), for its fits."""
    T = core.struct("kl_stretch")
    return (T * len(rows))(*(T(
        gait=r.gait.encode(), boot=r.boot or 0, clocked=r.kernel == "engine", direction=P.WalkDirection[r.dir.upper()],
        swing_ticks=r.swing_ticks, rested_mv=_nan(r.rested_mv or None), speed=r.speed, steer=r.steer, period_ms=r.period_ms,
        seconds=r.seconds, low_mv=_nan(r.low_mv), offset=_nan(r.bias_dps), yaw=_nan(r.yaw_dps), wheels=_nan(r.wheels_dps),
        roll_swing=_nan(r.roll_swing), roll_swing_plan=_nan(r.roll_swing_model), nose_swing=_nan(r.pitch_swing),
        nose_swing_plan=_nan(r.pitch_swing_model), corr_roll=_nan(r.corr_roll), corr_nose=_nan(r.corr_pitch)) for r in rows))


def walk_fact(s: Any, run: Any, model: Any = None, boot: int | None = None) -> WalkFact | None:
    """One walk run of a boot's Stream (kilo.logs.flight) as its rows."""
    from kilo.logs import battery, events, flight, learn, wall
    from kilo.planner.model import BodyModel

    m = model or BodyModel()
    w = flight.walk_of(s, run)
    begin, timing = w.one("WALK_BEGIN"), w.of("WALK_TIMING")
    if begin is None or not w.plans:
        return None
    fact = WalkFact(boot, w.build, "engine" if timing and timing[0]["cadence"] else "planner", run.id)
    if hd := w.one("WALK_HEADING"):
        fact.heading = {k: hd[k] for k in ("gait", "turning", "turned", "held", "settled_rate", "plan_rate", "trim", "own_rate",
                                           "at_bound")}
    ww = wall.of_walk(s, run.id, m)
    if ww is not None and ww.one_gait:
        fact.wall = {"gait": ww.pattern, "speed": ww.speed_set, "travel_mm": ww.travel_mm,
                     "commanded_mm": round(ww.commanded_mm, 1), "ground_frac": ww.ground_frac,
                     "ground_frac_err": ww.ground_frac_err, "fit_ground_frac": ww.fit_ground_frac,
                     "readings": ww.used}
    rested = battery.Pack.of(s).at(run.begin_us) if run.begin_us is not None else None
    if rested is None:
        rested = begin["battery_mv"] or None
    at_s = s.uptime_s(run.begin_us) if run.begin_us is not None else 0.0
    seen = events.watch(s, P.WatchMove.WALK)
    began = s.records("WALK_TIMING", run.id)[0]["t_us"] if timing else 0  # from_s counts from there
    rows = (core.struct("kl_stretch") * max(1, len(timing)))()
    for x in rows[:core.lib().kl_stretches(s.rec._h, m.on_the_pi(), run.id, rows, len(rows))]:
        fact.rows.append(Row(
            boot, w.build, "engine" if x.clocked else "planner", run.id, round(at_s + x.from_s, 1), x.gait.decode(),
            P.WalkDirection(x.direction).name.lower(), x.speed, x.steer, x.swing_ticks, x.period_ms, x.seconds, rested,
            None if math.isnan(x.low_mv) else int(x.low_mv), _known(x.offset), _known(x.yaw), _known(x.wheels),
            _known(x.roll_swing), _known(x.roll_swing_plan), _known(x.nose_swing), _known(x.nose_swing_plan),
            _known(x.corr_roll), _known(x.corr_nose), **_sway(
                [w for w in seen if 0 <= (w.t_us - began) / 1e6 - x.from_s <= x.seconds])))
    return fact


def _sway(seen: list[Any]) -> dict[str, Any]:
    """The watch's readings of a stretch (events.WatchSample) as a Row has them."""
    from kilo.logs import events

    if not seen:
        return {}
    says, _ = events.tally(seen)
    return {"readings": says["readings"], "sway_roll": says["rms_less_mean"][0], "sway_pitch": says["rms_less_mean"][1],
            "sway_roll_off": says["mean"][0], "sway_pitch_off": says["mean"][1],
            "would_stop": dict(Counter(w.rule for w in seen if w.rule != "NONE"))}


def facts_of(s: Any, model: Any = None) -> list[WalkFact]:
    from kilo.logs import learn

    boot = learn.boot_of(s)
    out = []
    for run in s.runs:
        if run.kind == "walk":
            f = walk_fact(s, run, model, boot)
            if f is not None and (f.rows or f.wall):
                out.append(f)
    return out


def shows(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """WALK_SHOWS of a boot, a stage of [learning] (kilo.logs.learning): each of its walks (WalkFact)."""
    return [asdict(f) for f in facts_of(s)]


def of_kept(kept: Any) -> list[WalkFact]:
    """WALK_SHOWS of every boot."""
    return [WalkFact(**{**r, "rows": [Row(**x) for x in r["rows"]]}) for _, rows in sorted(kept.of("WALK_SHOWS").items()) for r in rows]


def data_facts() -> list[WalkFact]:
    """Every walk in the repository's data/, as they are kept in it (data/learned.json)."""
    from kilo.log import DEFAULT_DIR
    from kilo.logs import learning

    return of_kept(learning.Kept.read((Path(DEFAULT_DIR) / learning.KEPT).read_text()))


def learn_turn(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] turn_learn: each gait's own turn, straight and in place: the mean over the boots."""
    from kilo.logs import learning

    travel, out = kilo_spec.load(learned)["model"]["travel"], []
    for g in turning(of_kept(kept), live_model(learned)):
        key = f"{g['gait']}_{'yaw_dps' if g['motion'] == 'straight' else 'turn_yaw_dps'}"
        told, by = float(travel[key]), g.get("own_by_boot", {})
        out.append(learning.Shows(
            f"model.travel.{key}", "turn_learn", sorted(map(int, by)), g["stretches"], "turns in place" if g["motion"] == "turn" else "straight stretches",
            "deg/s", told, g.get("own_mean_dps"), g.get("own_sd_dps"), by, g.get("own_tol_dps", 0.0),
            leaves=learning.leaves_middle(by.values(), told) if by else {}))
    return learned, out, []


def learn_shares(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] share_learn: the share of what his feet ask of two wheels that he turns, steered and in place: the line of
    ``turning``, where the wheels spread enough for one. The other gaits' are borrowed from the walk's ([model.about])."""
    from kilo.logs import learning

    model, facts, out = live_model(learned), of_kept(kept), []
    rows = [r for f in facts for r in f.rows]
    for g in turning(facts, model):
        fit, o = g.get("fit"), core.struct("kl_held_out")()
        core.lib().kl_turning_held_out(model.on_the_pi(), _stretches(rows), len(rows), g["gait"].encode(), g["motion"] == "turn", C.byref(o))
        sd = (fit or {}).get("frac_sd")
        out.append(learning.Shows(
            f"model.travel.{g['gait']}_{'turn' if g['motion'] == 'turn' else 'steer'}_frac", "share_learn", sorted(g["boots"]) if fit else [],
            g["stretches"] if fit else 0, "turns in place" if g["motion"] == "turn" else "straight stretches, steered or trimmed", "deg/s",
            g["model_frac"], fit["frac"] if fit else None, sd, tol=g.get("frac_tol", 0.0), digits=2,
            leaves=learning.leaves_of(o) if fit else {}))
    return learned, out, []


def learn_ground(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] ground_learn: how far each gait goes of its feet's push: the mean over the boots of the walks that count."""
    from kilo.logs import learning

    travel, out = kilo_spec.load(learned)["model"]["travel"], []
    for g in ground(of_kept(kept), live_model(learned)):
        by: dict[int, list[float]] = {}
        for w in g["walks"]:
            if w["counted"]:
                by.setdefault(w["boot"], []).append(w["ground_frac"])
        boots, key = {str(b): sum(v) / len(v) for b, v in by.items()}, f"{g['gait']}_ground_frac"
        told = float(travel[key])
        out.append(learning.Shows(
            f"model.travel.{key}", "ground_learn", sorted(by), g["counted"], "walks toward a wall", "of the push", told,
            sum(boots.values()) / len(boots) if boots else None, g["sd"], boots, P.LOOP_TRAVEL_GROUND_ERR_MAX, digits=2,
            leaves={k: v for k, v in learning.leaves_middle(boots.values(), told).items() if k != "nothing"} if boots else {}))
    return learned, out, []


# The [model.travel] keys of each gait's numbers: BodyModel's field, the spec's key less the gait
TRAVEL_KEYS = (("ground_frac", "ground_frac"), ("steer_frac", "steer_frac"), ("turn_frac", "turn_frac"),
               ("yaw_dps", "yaw_dps"), ("turn_yaw_dps", "turn_yaw_dps"))


def live_model(learned: str | None = None) -> Any:
    """The model with [model.travel] as this learned.toml has it (default the repository's as it is now): what Kilo has
    learned of his travel is held to the recordings, so it is read from the spec itself, not the generated
    constants the BodyModel defaults to (which a refresh may not have regenerated yet) or the tests' frozen
    body."""
    from kilo.planner.model import BodyModel

    t = kilo_spec.load(learned)["model"]["travel"]
    m = BodyModel()
    return replace(m, **{fld: tuple((g, float(t[f"{g}_{key}"])) for g, _ in getattr(m, fld))
                         for fld, key in TRAVEL_KEYS})


def collect(paths: list[str | Path], model: Any = None) -> list[WalkFact]:
    """Every walk in the recordings named, each once (kilo.logs.flight.boots)."""
    from kilo.logs import flight

    return [f for _, s in flight.boots(paths) for f in facts_of(s, model)]


# ---- the fits ---------------------------------------------------------------------------------------------

def _trend(t: Any, names: tuple[str, str]) -> dict[str, Any] | None:
    """A line of the library's (kl_trend) by the names of its slope and of where it is at 0; None: no line. Its spreads
    (_sd) are given only when nearly every draw of the boots has one."""
    if math.isnan(t.rms):
        return None
    out = {names[0]: t.slope, names[1]: t.at0, "rms": t.rms}
    if not math.isnan(t.slope_sd):
        out |= {f"{names[0]}_sd": t.slope_sd, f"{names[1]}_sd": t.at0_sd}
    return out


def turning(facts: list[WalkFact], model: Any = None) -> list[dict[str, Any]]:
    """Per gait and motion, over the engine's stretches (the gaits the model is for): measured yaw against the wheels,
    fitted as frac x wheels + own, beside the model's frac and own, and the model's mean misfit and its rms there. The
    planner's stretches are counted apart."""
    from kilo.planner.model import BodyModel

    m = model or BodyModel()
    rows = [r for f in facts for r in f.rows]
    says, boots = (core.struct("kl_turning") * (2 * len(GAITS)))(), (core.struct("kl_boot_own") * (len(rows) + 1))()
    n = core.lib().kl_turnings(m.on_the_pi(), _stretches(rows), len(rows), says, len(says), boots, len(boots))
    out = []
    for t in says[:n]:
        gait = t.gait.decode()
        g: dict[str, Any] = {"gait": gait, "motion": "turn" if t.turn else "straight", "stretches": t.stretches,
                             "planner_stretches": t.unclocked,
                             "model_frac": dict(m.turn_frac if t.turn else m.steer_frac)[gait],
                             "model_own_dps": dict(m.turn_yaw_dps if t.turn else m.yaw_dps)[gait]}
        if t.stretches:
            own = boots[t.boots_at:t.boots_at + t.n_boots]
            g.update(seconds=t.seconds, boots=[b.boot for b in own], wheels=[t.wheels_least, t.wheels_most],
                     fit=_trend(t.by_wheels, ("frac", "own_dps")), own_by_boot={str(b.boot): b.own for b in own},
                     own_mean_dps=t.own, own_sd_dps=_known(t.own_sd), own_tol_dps=t.own_tol, frac_tol=t.share_tol, own_by_speed=_trend(t.by_speed, ("dps_per_mm_s", "at_0")),
                     own_by_pack=_trend(t.by_pack, ("dps_per_volt", "at_0v")), model_off_dps=t.off, model_rms_dps=t.off_rms)
        out.append(g)
    return out


def counts(wall: dict[str, Any]) -> bool:
    """A wall measurement that counts toward its gait's ground fraction."""
    return bool(core.lib().kl_ground_counts(wall["commanded_mm"], _nan(wall["ground_frac_err"])))


def ground(facts: list[WalkFact], model: Any = None) -> list[dict[str, Any]]:
    """The wall's ground fraction per gait: each walk's, and over the engine's walks that count (counts())
    their mean and spread, beside the model's."""
    from kilo.planner.model import BodyModel

    m = model or BodyModel()
    out = []
    for gait in GAITS:
        walks = [{"boot": f.boot, "kernel": f.kernel, "run": f.run, "speed": f.wall["speed"], "ground_frac": f.wall["ground_frac"],
                  "err": f.wall["ground_frac_err"], "commanded_mm": f.wall["commanded_mm"],
                  "counted": f.kernel == "engine" and counts(f.wall)} for f in facts if f.wall and f.wall["gait"] == gait]
        if not walks:
            continue
        use, g = [w["ground_frac"] for w in walks if w["counted"]], core.struct("kl_ground")()
        core.lib().kl_ground_of(core.doubles(use), len(use), C.byref(g))
        out.append({"gait": gait, "model": m.ground_frac_of(gait), "walks": walks, "counted": g.n, "mean": _known(g.mean),
                    "sd": _known(g.sd)})
    return out


def rock(facts: list[WalkFact]) -> list[dict[str, Any]]:
    """The roll's and the nose-up's swing per cycle, measured against the plan's prediction, per mind, gait
    and speed (straight)."""
    rows = [r for f in facts for r in f.rows]
    says, boots = (core.struct("kl_rock") * (len(rows) + 1))(), (C.c_uint32 * (len(rows) + 1))()
    n = core.lib().kl_rocks(_stretches(rows), len(rows), says, len(says), boots, len(boots))
    return [{"kernel": "engine" if r.clocked else "planner", "gait": r.gait.decode(), "speed": r.speed, "stretches": r.stretches,
             "seconds": r.seconds, "boots": boots[r.boots_at:r.boots_at + r.n_boots], "roll_swing": _known(r.roll),
             "roll_swing_model": _known(r.roll_plan), "pitch_swing": _known(r.nose), "pitch_swing_model": _known(r.nose_plan)}
            for r in says[:n]]


def sway(facts: list[WalkFact], model: Any = None) -> list[dict[str, Any]]:
    """How far off the model's sway he was, per gait, direction and speed over the engine's walks: the rms of the stretches'
    residuals about each one's mean, by readings, the mean of their means, and the readings past a rule of the watch. Beside it the turn's: the yaw less what the model says of the strides
    (what the heading hold goes by), rms over the stretches by readings."""
    from kilo.planner.model import BodyModel

    m = model or BodyModel()
    by: dict[tuple[str, str, float], list[tuple[WalkFact, Row]]] = {}
    for f in facts:
        for r in f.rows:
            if r.kernel == "engine" and r.readings:
                by.setdefault((r.gait, r.dir, r.speed), []).append((f, r))
    out = []
    for (gait, way, speed), rs in sorted(by.items()):
        n = sum(r.readings for _, r in rs)
        stop: Counter[str] = Counter()
        for _, r in rs:
            stop.update(r.would_stop)

        def rms(k: str) -> float:
            return math.sqrt(sum(r.readings * getattr(r, k) ** 2 for _, r in rs) / n)

        def mean(k: str) -> float:
            return sum(r.readings * getattr(r, k) for _, r in rs) / n
        turned = [(r.readings, r.yaw_dps - model_yaw(m, gait, r.motion, r.wheels_dps)) for _, r in rs
                  if r.yaw_dps is not None and r.wheels_dps is not None]
        out.append({"gait": gait, "dir": way, "speed": speed, "stretches": len(rs), "readings": n,
                    "boots": sorted({r.boot for _, r in rs if r.boot is not None}), "roll": rms("sway_roll"),
                    "pitch": rms("sway_pitch"), "roll_off": mean("sway_roll_off"), "pitch_off": mean("sway_pitch_off"),
                    "turn": math.sqrt(sum(k * d * d for k, d in turned) / sum(k for k, _ in turned)) if turned else None,
                    "would_stop": dict(stop)})
    return out


def fit(facts: list[WalkFact], model: Any = None) -> dict[str, Any]:
    return {"turning": turning(facts, model), "ground": ground(facts, model), "rock": rock(facts), "sway": sway(facts, model)}


def report(facts: list[WalkFact], model: Any = None) -> dict[str, Any]:
    """Every walk's stretches (with the model's turn and the own turn they show) and the fits."""
    from kilo.planner.model import BodyModel

    m = model or BodyModel()
    rows = []
    for f in facts:
        for r in f.rows:
            d = asdict(r)
            motion = r.motion
            d["model_yaw_dps"] = (None if r.wheels_dps is None or r.gait not in GAITS
                                  else round(model_yaw(m, r.gait, motion, r.wheels_dps), 2))
            o = r.own_dps(m)
            d["own_dps"] = None if o is None else round(o, 2)
            rows.append(d)
    return {"rows": rows, "walls": [{"boot": f.boot, "run": f.run, "kernel": f.kernel, **f.wall}
                                    for f in facts if f.wall],
            **fit(facts, m)}


# ---- printing ---------------------------------------------------------------------------------------------

def _f(v: Any, fmt: str = "{:+.2f}") -> str:
    return "-" if v is None else fmt.format(v)


def _sd(d: dict[str, Any] | None, k: str, fmt: str) -> str:
    if not d:
        return "-"
    return fmt.format(d[k]) + ("" if d.get(k + "_sd") is None else " +- " + fmt.format(d[k + "_sd"]).lstrip("+"))


def format_report(d: dict[str, Any]) -> str:
    L = ["each walk against the model's travel ([model.travel]): per stretch at one setting, the yaw the gyro "
         "measured and the model's for the wheels the feet asked (deg/s, + left), the own turn it shows (its yaw "
         "less the model's share of the wheels), the roll and nose-up swing per step cycle measured / as the plan "
         "predicted, the board's mean correction (roll / nose up)"]
    if d["rows"]:
        L += ["| boot | run | mind | gait | dir | mm/s | steer | s | rested mV | yaw | wheels | model | own | "
              "roll swing | nose-up swing | correction |", "|" + "---|" * 16]
    for r in d["rows"]:
        L.append(f"| b{r['boot']} | {r['run']} | {r['kernel']} | {r['gait']} | {r['dir']} | {r['speed']:.1f} | "
                 f"{r['steer']:+.2f} | {r['seconds']:.1f} | {_f(r['rested_mv'], '{}')} | {_f(r['yaw_dps'])} | "
                 f"{_f(r['wheels_dps'], '{:+.1f}')} | {_f(r['model_yaw_dps'])} | {_f(r['own_dps'])} | "
                 f"{_f(r['roll_swing'], '{:.1f}')} / {_f(r['roll_swing_model'], '{:.1f}')} | "
                 f"{_f(r['pitch_swing'], '{:.1f}')} / {_f(r['pitch_swing_model'], '{:.1f}')} | "
                 f"{_f(r['corr_roll'], '{:+.1f}')} / {_f(r['corr_pitch'], '{:+.1f}')} |")
    if not d["rows"]:
        L.append("no stretch of a walk long enough to read")
    tr = [g for g in d["turning"] if g["stretches"]]
    if tr:
        L += ["", "turning, over the engine's walks (frac: the share of the wheels he turns; own: what he turns that "
                  "the feet do not ask, + left; +- the spread over the boots drawn again):",
              "| gait | motion | stretches | boots | model frac | fitted frac | model own | own by boot | "
              "own mean +- sd | own per 100 mm/s | own per volt | model off (rms) |", "|" + "---|" * 12]
        for g in tr:
            fb = g.get("fit")
            L.append(f"| {g['gait']} | {g['motion']} | {g['stretches']} | {','.join(map(str, g['boots']))} | "
                     f"{g['model_frac']:.3f} | {_sd(fb, 'frac', '{:.3f}')} | {g['model_own_dps']:+.1f} | "
                     + ", ".join(f"b{b} {v:+.1f}" for b, v in g["own_by_boot"].items())
                     + f" | {g['own_mean_dps']:+.2f}" + ("" if g["own_sd_dps"] is None else f" +- {g['own_sd_dps']:.2f}")
                     + " | " + ("-" if not g["own_by_speed"] else
                                _sd({k: v * 100 for k, v in g["own_by_speed"].items() if k.startswith("dps")},
                                    "dps_per_mm_s", "{:+.2f}"))
                     + f" | {_sd(g['own_by_pack'], 'dps_per_volt', '{:+.2f}')} | "
                     f"{g['model_off_dps']:+.2f} ({g['model_rms_dps']:.2f}) |")
    gr = d["ground"]
    if gr:
        L += ["", f"ground travel against a wall (kilo.logs.wall; the engine's walks over {P.LOOP_TRAVEL_GROUND_PUSH_MIN_MM:.0f} mm "
                  f"known to {P.LOOP_TRAVEL_GROUND_ERR_MAX} count):"]
        for g in gr:
            walks_ = "; ".join(f"b{w['boot']} {w['kernel']} {w['speed']:.0f} mm/s {w['ground_frac']:.3f}"
                               + ("" if w["err"] is None else f" +- {w['err']:.3f}") + ("" if w["counted"] else " (not counted)")
                               for w in g["walks"])
            L.append(f"  {g['gait']}: model {g['model']}; " + (
                f"{g['counted']} counted, mean {g['mean']:.3f}" + ("" if g["sd"] is None else f" sd {g['sd']:.3f}")
                if g["counted"] else "none counted") + f": {walks_}")
    rk = [g for g in d["rock"] if g["kernel"] == "engine"]
    if rk:
        L += ["", "the swing per step cycle over the engine's straight walks (deg, measured / as the plan predicted):"]
        L += [f"  {g['gait']} {g['speed']:.1f} mm/s ({g['stretches']} stretches, {g['seconds']:.0f} s): roll "
              f"{_f(g['roll_swing'], '{:.1f}')} / {_f(g['roll_swing_model'], '{:.1f}')}, nose up "
              f"{_f(g['pitch_swing'], '{:.1f}')} / {_f(g['pitch_swing_model'], '{:.1f}')}" for g in rk]
    if d["sway"]:
        L += ["", "off the model's sway over the engine's walks (deg: rms about each stretch's mean, and the mean; the pitch nose "
                  "down +), and the readings past a rule that would stop a play:",
              "| gait | dir | mm/s | boots | readings | roll rms | pitch rms | roll mean | pitch mean | turn rms (deg/s) | past a rule |", "|" + "---|" * 11]
        L += [f"| {g['gait']} | {g['dir']} | {g['speed']:.1f} | {','.join(map(str, g['boots']))} | {g['readings']} | {g['roll']:.2f} | "
              f"{g['pitch']:.2f} | {g['roll_off']:+.2f} | {g['pitch_off']:+.2f} | {_f(g['turn'], '{:.1f}')} | "
              f"{', '.join(f'{k} {v}' for k, v in g['would_stop'].items()) or 'none'} |" for g in d["sway"]]
    return "\n".join(L)


def main(args: Any) -> int:
    """``python -m kilo.logs walks [FILE|DIR ...] [--json]``: every walk against the model's travel (the
    recordings named, default those kept of data/)."""
    facts = collect(args.files) if args.files else data_facts()
    d = report(facts, live_model())
    print(json.dumps(d, indent=1, default=str) if args.json else format_report(d))
    return 0
