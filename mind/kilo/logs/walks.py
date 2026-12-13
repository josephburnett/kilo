"""What every recorded walk says against the model's travel (``[model.travel]``): one row per stretch of a walk
at one setting, and the fits those rows give.

Per stretch (a walk's ``stream`` or ``timing`` mark to the next mark, from SETTLE_TICKS after it):

- what was asked: the gait, the direction, the speed, the steer, the swing, its seconds, and the build;
- the pack: the rested reading before the walk (learn.rested_at) and the lowest reading during the stretch;
- the turn: the gyro's yaw rate (TELEMETRY rate_yaw less the gyro's resting offset; + = the nose turning left)
  against what the plan's feet ask. The feet ask "wheels": the support feet's backward travel under the hips,
  each side's mean tick by tick, the right side's less the left's over the track (``track_mm``), what two
  wheels his feet apart would turn (deg/s, + left). That reads the steer, the heading hold's trim and a turn
  in place alike, in every build, from what was streamed. The model's turn is its share of the wheels
  (``*_steer_frac`` walking forward or back, ``*_turn_frac`` turning in place) plus the gait's own turn
  (``*_yaw_dps``, ``*_turn_yaw_dps``);
- the rock: the roll and the pitch's swing per step cycle (the most less the least over each cycle of the
  plan's period, the mean over the cycles), measured and as the plan's prediction (the POSE's pitch and roll)
  had it;
- the board's mean balance correction (corr_pitch, corr_roll);
- per walk: the wall's ground fraction (kilo.logs.wall) when the walk was one gait straight toward a wall the
  sensor followed, and the heading hold's own report (its learned own turn, trim, bound).

The fits (``fit``) are over the engine's walks (the step clock's gaits, the ones the model is for; the tuned
planner's walk, trot and crawl before it had other periods and shapes, and its rows are kept and counted
apart): per gait and motion (straight, turning in place) the line measured yaw = frac x wheels + own where
the wheels spread enough to read a slope, and the own turn at the model's frac by boot, its mean and spread
over the boots, and its trend with speed and the pack, each with its spread over the boots drawn again
(the stretches of one boot are not independent: the floor, the pack and the heading hold's state are
shared); the ground fraction per gait; the swing per cycle per gait and speed.

``mind/tests/fixtures/walks.json`` is the table over every walk in data/ (``python -m kilo.logs walks --write``
rebuilds it); the tests hold the model's numbers to it.
"""

from __future__ import annotations

import json
import math
import statistics
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

TICK_S = 0.02
SETTLE_TICKS = 50        # a stretch is measured from this long after its mark (the strides come to the new ones)
MIN_TICKS = 40           # ...and only when it lasts this long after that
STILL_DPS = 2.0          # the gyro's offset: still readings (pitch and roll rates under this, as the kernel's)
STILL_YAW_DPS = 3.0      # ...whose yaw is under this too
BIAS_WINDOW_S = 60.0     # ...within this long before the walk
BIAS_MIN = 20            # ...this many of them
LEFT, RIGHT = (0, 3), (1, 2)   # the legs (LF RF RB LB) of each side
GAITS = ("walk", "trot", "crawl")
FIXTURE = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "walks.json"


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

    @property
    def motion(self) -> str:
        return "turn" if self.dir in ("left", "right") else "straight"

    def own_dps(self, model: Any) -> float | None:
        """The gait's own turn this stretch shows: its yaw less the model's share of its wheels (+ left)."""
        if self.yaw_dps is None or self.wheels_dps is None or self.gait not in GAITS:
            return None
        frac = dict(model.turn_frac if self.motion == "turn" else model.steer_frac)[self.gait]
        return self.yaw_dps - frac * self.wheels_dps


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


def _num(v: Any, default: float = 0.0) -> float:
    try:
        return float(v)
    except (TypeError, ValueError):
        return default


def kernel_of(stream_fields: dict[str, Any]) -> str:
    """Which mind made a walk: "engine" (the step clock, whose stream marks give the cadence: the gaits the
    model is for) or "planner" (the tuned planner before it: other gaits, other shapes)."""
    return "engine" if "cadence" in stream_fields else "planner"


def model_yaw(model: Any, gait: str, motion: str, wheels_dps: float) -> float | None:
    """The model's turn (deg/s, + left) for the feet's wheels in this gait and motion; None: not a gait."""
    if gait not in GAITS:
        return None
    if motion == "turn":
        return dict(model.turn_frac)[gait] * wheels_dps + dict(model.turn_yaw_dps)[gait]
    return dict(model.steer_frac)[gait] * wheels_dps + dict(model.yaw_dps)[gait]


def _bias(tel: list[tuple[int, Any]], t0_us: int) -> float | None:
    """The gyro's resting offset (deg/s): the median of the still readings in the BIAS_WINDOW_S before t0_us."""
    lo = t0_us - BIAS_WINDOW_S * 1e6
    still = [m.rate_yaw / 16 for t, m in tel if lo <= t < t0_us and abs(m.rate_pitch) < STILL_DPS * 16
             and abs(m.rate_roll) < STILL_DPS * 16 and abs(m.rate_yaw) < STILL_YAW_DPS * 16]
    return statistics.median(still) if len(still) >= BIAS_MIN else None


def _swing(rows: list[dict], key: str, period_ticks: int) -> float | None:
    """The mean over whole cycles of (most - least) of rows[key]."""
    if period_ticks < 2:
        return None
    sw = []
    for i in range(0, len(rows) - period_ticks + 1, period_ticks):
        xs = [r[key] for r in rows[i:i + period_ticks] if r[key] is not None]
        if len(xs) >= period_ticks * 0.8:
            sw.append(max(xs) - min(xs))
    return round(statistics.mean(sw), 2) if sw else None


def walk_fact(s: Any, run: Any, model: Any = None, boot: int | None = None) -> WalkFact | None:
    """One walk run of a boot's Stream (kilo.logs.flight) as its rows."""
    from kilo.logs import flight, learn, wall, walkrec
    from kilo.planner.model import BodyModel
    from kilo.protocol import kilo_protocol as P

    m = model or BodyModel()
    w = flight.walk_of(s, run)
    wm = w.mark("walk")
    if wm is None or not w.plans:
        return None
    build = wm.fields.get("mind_build") or str(w.meta.get("mind_build", "?"))
    sm = w.mark("stream")
    fact = WalkFact(boot, build, kernel_of(sm.fields if sm else {}), run.id)
    hm = w.marks_of("heading")
    if hm:
        fact.heading = {k: hm[-1].fields.get(k) for k in ("gait", "motion", "turned_deg", "held_s", "settled_dps",
                                                          "plan_dps", "trim", "own_dps", "at_bound")}
    ww = None
    try:
        ww = wall.analyse_walk(w, run.id, m)
    except (ValueError, ZeroDivisionError, statistics.StatisticsError):
        ww = None
    if ww is not None and not ww.quality and ww.ground_frac is not None and ww.used >= 20 \
            and len({st.pattern for st in ww.stretches}) == 1 and not ww.steered:
        fact.wall = {"gait": ww.pattern, "speed": ww.speed_set, "travel_mm": ww.travel_mm,
                     "commanded_mm": round(ww.commanded_mm, 1), "ground_frac": ww.ground_frac,
                     "ground_frac_err": ww.ground_frac_err, "fit_ground_frac": ww.fit_ground_frac,
                     "readings": ww.used}

    rows = walkrec.tick_table(w)
    by = {r["tick"]: r for r in rows}
    feet = learn._feet_by_tick(w)
    tel: dict[int, Any] = {}
    last = w.plans[0][1].tick
    for f in w.frames:
        if f.direction == "rx" and isinstance(f.msg, P.Telemetry):
            last = walkrec._unwrap(f.msg.tick, last)
            tel[last] = f.msg
    whole = s.telemetry()
    t_walk = w.t0_us or (run.begin_us or 0)
    bias = _bias(whole, run.begin_us if run.begin_us is not None else t_walk)
    hb = fact.heading and hm[-1].fields.get("gyro_offset_dps")
    if bias is None and hb is not None and hm[-1].fields.get("offset_known") == "1":
        bias = _num(hb)
    bat = learn._battery(whole)
    rested = learn.rested_at(bat, run.begin_us) if run.begin_us is not None else None
    if rested is None:
        rested = int(_num(wm.fields.get("battery_mv"), 0)) or None

    marks = sorted([(walkrec._unwrap(int(mk.fields["tick"]), w.plans[0][1].tick), mk) for mk in w.marks
                    if mk.word in ("stream", "timing", "stop") and "tick" in mk.fields], key=lambda x: x[0])
    end_all = max(tel, default=0)
    for i, (k0, mk) in enumerate(marks):
        if mk.word == "stop" or mk.fields.get("pending"):
            continue
        k1 = marks[i + 1][0] if i + 1 < len(marks) else end_all
        ks = [k for k in range(k0 + SETTLE_TICKS, k1) if k in tel and k in by and by[k]["mode"] == "STREAM"]
        if len(ks) < MIN_TICKS:
            continue
        gait, d = mk.fields.get("pattern", "?"), mk.fields.get("dir", "?")
        # the wheels: each side's support feet's backward travel under the hips, tick by tick
        dv = []
        for k in ks:
            a, b, ra, rb = feet.get(k - 1), feet.get(k), by.get(k - 1), by.get(k)
            if a is None or b is None or ra is None or ra["support_plan"] is None or rb["support_plan"] is None:
                continue
            sup = ra["support_plan"] & rb["support_plan"]
            side = []
            for legs in (LEFT, RIGHT):
                on = [i for i in legs if sup >> i & 1 and a[0][i] is not None and b[0][i] is not None]
                side.append(sum(a[0][i] - b[0][i] for i in on) / len(on) if on else None)
            if None not in side:
                dv.append(side[1] - side[0])
        wheels = math.degrees(statistics.mean(dv) / TICK_S / m.track_mm) if len(dv) >= MIN_TICKS / 2 else None
        yaw = None if bias is None else statistics.mean(tel[k].rate_yaw / 16 - bias for k in ks)
        seg = [by[k] for k in range(ks[0], ks[-1] + 1) if k in by]
        for r in seg:
            r["nose_up"] = None if r["meas_pitch"] is None else -r["meas_pitch"]
            r["nose_up_model"] = None if r["pred_pitch"] is None else -r["pred_pitch"]
        period = int(round(_num(mk.fields.get("period_ms")) / 1000 / TICK_S))
        low = [tel[k].batt_mv for k in ks if tel[k].batt_mv and not (learn._flags(tel[k]) & learn.NO_BATTERY)]
        corr = [(tel[k].corr_roll / 16, tel[k].corr_pitch / 16) for k in ks]
        t_s = s.uptime_s(run.begin_us) + (ks[0] - marks[0][0]) * TICK_S if run.begin_us is not None else 0.0
        fact.rows.append(Row(
            boot, build, kernel_of(mk.fields), run.id, round(t_s, 1), gait, d, _num(mk.fields.get("speed")),
            _num(mk.fields.get("steer")), int(_num(mk.fields.get("swing_ticks"))), _num(mk.fields.get("period_ms")),
            round(len(ks) * TICK_S, 2), rested, min(low) if low else None,
            None if bias is None else round(bias, 3), None if yaw is None else round(yaw, 2),
            None if wheels is None else round(wheels, 2),
            _swing(seg, "meas_roll", period), _swing(seg, "pred_roll", period),
            _swing(seg, "nose_up", period), _swing(seg, "nose_up_model", period),
            round(statistics.mean(c[0] for c in corr), 2), round(statistics.mean(c[1] for c in corr), 2)))
    return fact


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


def data_files() -> list[Path]:
    """The recordings in the repository's data/ itself (its older/ folder holds copies of the same boots, some
    under another boot numbering)."""
    from kilo.log import DEFAULT_DIR

    return sorted(Path(DEFAULT_DIR).glob("*.krec"))


def collect(paths: list[str | Path], model: Any = None) -> list[WalkFact]:
    """Every walk in the recordings named, each once: the recordings joined per boot (every block of every
    file once, the fullest copy: kilo.measure.score.boots), then each boot's walks."""
    from kilo.measure import score

    out = []
    for boot, s in score.boots([str(p) for p in paths]).items():
        out += facts_of(s, model)
    return out


# ---- the fits ---------------------------------------------------------------------------------------------

WEIGHT_CAP_S = 10.0      # a stretch weighs its seconds, at most this many (one long turn does not outweigh the rest)
RESAMPLE = 200           # the fits' spread: the same fit over the boots drawn again this many times
MIN_SPREAD_DPS = 15.0    # a slope is read only from wheels spread at least this much (rms about their mean)


MIN_SPREAD_MM_S = 10.0   # ...a slope against speed from speeds spread this much (mm/s)
MIN_SPREAD_MV = 100.0    # ...against the pack from packs spread this much (mV)


def _line(pts: list[tuple[float, float, float]], min_spread: float) -> tuple[float, float] | None:
    """Weighted least squares y = a x + b over (x, y, weight): (a, b); None when x spreads less than
    min_spread (rms about its mean)."""
    sw = sum(p[2] for p in pts)
    if len(pts) < 2 or sw <= 0:
        return None
    mx = sum(p[0] * p[2] for p in pts) / sw
    my = sum(p[1] * p[2] for p in pts) / sw
    sxx = sum(p[2] * (p[0] - mx) ** 2 for p in pts)
    if sxx < sw * min_spread ** 2:
        return None
    a = sum(p[2] * (p[0] - mx) * (p[1] - my) for p in pts) / sxx
    return a, my - a * mx


def _fit(rs: list[Row], pts: list[tuple[float, float, float]], min_spread: float,
         names: tuple[str, str] = ("frac", "own_dps"), digits: tuple[int, int] = (3, 2)) -> dict[str, Any] | None:
    """y = a x + b over the rows' points (x, y, weight), and the spread of a and b over the boots drawn
    again (RESAMPLE times; given only when nearly every draw keeps x's spread)."""
    import random

    ab = _line(pts, min_spread)
    if ab is None:
        return None
    sw = sum(p[2] for p in pts)
    rms = math.sqrt(sum(p[2] * (p[1] - ab[0] * p[0] - ab[1]) ** 2 for p in pts) / sw)
    boots = sorted({r.boot or 0 for r in rs})
    out: dict[str, Any] = {names[0]: round(ab[0], digits[0]), names[1]: round(ab[1], digits[1]),
                           "rms": round(rms, 2)}
    if len(boots) >= 3:
        rng = random.Random(1)
        draws = []
        for _ in range(RESAMPLE):
            pick = [rng.choice(boots) for _ in boots]
            d = _line([p for b in pick for r, p in zip(rs, pts) if (r.boot or 0) == b], min_spread)
            if d is not None:
                draws.append(d)
        if len(draws) >= RESAMPLE * 0.9:
            for i in (0, 1):
                mu = sum(d[i] for d in draws) / len(draws)
                out[names[i] + "_sd"] = round(math.sqrt(sum((d[i] - mu) ** 2 for d in draws) / len(draws)), digits[i])
    return out


def turning(facts: list[WalkFact], model: Any = None) -> list[dict[str, Any]]:
    """Per gait and motion, over the engine's stretches (the gaits the model is for): measured yaw against
    the wheels, fitted as frac x wheels + own (weighted by seconds, at most WEIGHT_CAP_S), beside the model's
    frac and own, and the model's mean misfit and its rms there. The planner's stretches are counted apart."""
    from kilo.planner.model import BodyModel

    m = model or BodyModel()
    out = []
    rows = [r for f in facts for r in f.rows if r.yaw_dps is not None and r.wheels_dps is not None
            and r.gait in GAITS]
    for gait in GAITS:
        for motion in ("straight", "turn"):
            rs = [r for r in rows if r.gait == gait and r.motion == motion and r.kernel == "engine"]
            old = [r for r in rows if r.gait == gait and r.motion == motion and r.kernel != "engine"]
            if not rs and not old:
                continue
            g: dict[str, Any] = {
                "gait": gait, "motion": motion, "stretches": len(rs), "planner_stretches": len(old),
                "model_frac": dict(m.steer_frac if motion == "straight" else m.turn_frac)[gait],
                "model_own_dps": dict(m.yaw_dps if motion == "straight" else m.turn_yaw_dps)[gait]}
            if rs:
                w = [min(r.seconds, WEIGHT_CAP_S) for r in rs]
                offs = [r.yaw_dps - model_yaw(m, gait, motion, r.wheels_dps) for r in rs]
                # the own turn at the model's frac, per boot: what the heading hold learns
                own = [r.own_dps(m) for r in rs]
                per_boot: dict[int, list[tuple[float, float]]] = {}
                for r, o, x in zip(rs, own, w):
                    per_boot.setdefault(r.boot or 0, []).append((o, x))
                own_b = {b: sum(o * x for o, x in v) / sum(x for _, x in v) for b, v in per_boot.items()}
                volts = [(r, o, x) for r, o, x in zip(rs, own, w) if r.rested_mv]
                g.update(seconds=round(sum(r.seconds for r in rs), 1), boots=sorted(per_boot),
                         wheels=[min(r.wheels_dps for r in rs), max(r.wheels_dps for r in rs)],
                         fit=_fit(rs, [(r.wheels_dps, r.yaw_dps, x) for r, x in zip(rs, w)], MIN_SPREAD_DPS),
                         own_by_boot={str(b): round(v, 2) for b, v in sorted(own_b.items())},
                         own_mean_dps=round(sum(own_b.values()) / len(own_b), 2),
                         own_sd_dps=round(statistics.stdev(own_b.values()), 2) if len(own_b) > 1 else None,
                         own_by_speed=_fit(rs, [(r.speed, o, x) for r, o, x in zip(rs, own, w)], MIN_SPREAD_MM_S,
                                           ("dps_per_mm_s", "at_0"), (4, 2)),
                         own_by_pack=_fit([r for r, _, _ in volts], [(r.rested_mv / 1000, o, x) for r, o, x in volts],
                                          MIN_SPREAD_MV / 1000, ("dps_per_volt", "at_0v"), (2, 1)),
                         model_off_dps=round(sum(o * x for o, x in zip(offs, w)) / sum(w), 2),
                         model_rms_dps=round(math.sqrt(sum(o * o * x for o, x in zip(offs, w)) / sum(w)), 2))
            out.append(g)
    return out


GROUND_MIN_MM = 200.0    # a wall's ground fraction counts over this much commanded push or more
GROUND_MAX_ERR = 0.05    # ...known this well or better


def counts(wall: dict[str, Any]) -> bool:
    """A wall measurement that counts toward its gait's ground fraction."""
    return (wall["commanded_mm"] >= GROUND_MIN_MM and wall["ground_frac_err"] is not None
            and wall["ground_frac_err"] <= GROUND_MAX_ERR)


def ground(facts: list[WalkFact], model: Any = None) -> list[dict[str, Any]]:
    """The wall's ground fraction per gait: each walk's, and over the engine's walks that count (counts())
    their mean and spread, beside the model's."""
    from kilo.planner.model import BodyModel

    m = model or BodyModel()
    out = []
    for gait in GAITS:
        ws = [f for f in facts if f.wall and f.wall["gait"] == gait]
        if not ws:
            continue
        use = [f.wall["ground_frac"] for f in ws if f.kernel == "engine" and counts(f.wall)]
        out.append({"gait": gait, "model": m.ground_frac_of(gait),
                    "walks": [{"boot": f.boot, "kernel": f.kernel, "run": f.run, "speed": f.wall["speed"],
                               "ground_frac": f.wall["ground_frac"], "err": f.wall["ground_frac_err"],
                               "commanded_mm": f.wall["commanded_mm"],
                               "counted": f.kernel == "engine" and counts(f.wall)} for f in ws],
                    "counted": len(use), "mean": round(statistics.mean(use), 3) if use else None,
                    "sd": round(statistics.stdev(use), 3) if len(use) > 1 else None})
    return out


def rock(facts: list[WalkFact]) -> list[dict[str, Any]]:
    """The roll's and the nose-up's swing per cycle, measured against the plan's prediction, per mind, gait
    and speed (straight)."""
    by: dict[tuple, list[Row]] = {}
    for f in facts:
        for r in f.rows:
            if r.motion == "straight" and r.roll_swing is not None and r.roll_swing_model is not None:
                by.setdefault((r.kernel, r.gait, r.speed), []).append(r)
    out = []
    for (kernel, gait, v), rs in sorted(by.items()):
        secs = sum(r.seconds for r in rs)

        def wm(key: str) -> float | None:
            if any(getattr(r, key) is None for r in rs):
                return None
            return round(sum(getattr(r, key) * r.seconds for r in rs) / secs, 2)
        out.append({"kernel": kernel, "gait": gait, "speed": v, "stretches": len(rs), "seconds": round(secs, 1),
                    "boots": sorted({r.boot or 0 for r in rs}), "roll_swing": wm("roll_swing"),
                    "roll_swing_model": wm("roll_swing_model"), "pitch_swing": wm("pitch_swing"),
                    "pitch_swing_model": wm("pitch_swing_model")})
    return out


def fit(facts: list[WalkFact], model: Any = None) -> dict[str, Any]:
    return {"turning": turning(facts, model), "ground": ground(facts, model), "rock": rock(facts)}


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
        L += ["", f"ground travel against a wall (kilo.logs.wall; the engine's walks over {GROUND_MIN_MM:.0f} mm "
                  f"known to {GROUND_MAX_ERR} count):"]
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
    return "\n".join(L)


def main(args: Any) -> int:
    """``python -m kilo.logs walks [FILE|DIR ...] [--write] [--json]``: every walk against the model's travel;
    --write rebuilds the fixture (mind/tests/fixtures/walks.json) from the recordings (default: data/'s own,
    not its older/ copies)."""
    from kilo.logs import battery

    facts = collect(battery.recordings(args.files) if args.files else data_files())
    if args.write:
        print(f"wrote {write_fixture(facts)}")
    d = report(facts)
    print(json.dumps(d, indent=1, default=str) if args.json else format_report(d))
    return 0


# ---- the table --------------------------------------------------------------------------------------------

def table(facts: list[WalkFact]) -> dict[str, Any]:
    """The fixture: every stretch's row, every walk's wall and heading, compact (a header and lists)."""
    cols = [f.name for f in Row.__dataclass_fields__.values()]
    return {"what": "Every recorded walk's stretches against the model's travel (kilo.logs.walks; rebuilt by "
                    "`python -m kilo.logs walks --write` over data/). Per stretch at one setting: the gait, "
                    "direction, speed (mm/s), steer, the swing ticks and period, the seconds measured (from "
                    f"{SETTLE_TICKS} ticks after the setting), the pack at rest before the walk and its lowest "
                    "reading in the stretch (mV), the gyro's offset taken off, the yaw rate measured and the wheels "
                    "the streamed feet ask (deg/s, + left; wheels: the right side's support feet's backward travel "
                    "less the left's over the track), the roll and nose-up swing per cycle (deg) measured and as "
                    "the plan predicted, and the board's mean corrections (deg). kernel: 'engine' (the step clock, "
                    "the gaits the model is for) or 'planner' (before it). Walks: the wall's ground fraction "
                    "(kilo.logs.wall) where measured, the heading hold's last report. The model's numbers are not "
                    "in it: the fits and tests set it beside the spec's.",
            "columns": cols,
            "rows": [[getattr(r, c) for c in cols] for f in facts for r in f.rows],
            "walls": [{"boot": f.boot, "build": f.build, "kernel": f.kernel, "run": f.run, **f.wall}
                      for f in facts if f.wall],
            "headings": [{"boot": f.boot, "build": f.build, "kernel": f.kernel, "run": f.run, **f.heading}
                         for f in facts if f.heading]}


def from_table(d: dict[str, Any]) -> list[WalkFact]:
    """The fixture back as WalkFacts (the rows, walls and headings)."""
    facts: dict[tuple, WalkFact] = {}
    head = ("boot", "build", "kernel", "run")
    for vals in d["rows"]:
        r = Row(**dict(zip(d["columns"], vals)))
        facts.setdefault((r.boot, r.run), WalkFact(r.boot, r.build, r.kernel, r.run)).rows.append(r)
    for key in ("walls", "headings"):
        for x in d[key]:
            f = facts.setdefault((x["boot"], x["run"]), WalkFact(*(x[k] for k in head)))
            setattr(f, key[:-1] if key == "walls" else "heading", {k: v for k, v in x.items() if k not in head})
    return [facts[k] for k in sorted(facts, key=lambda k: (k[0] or 0, k[1]))]


def load_fixture(path: Path = FIXTURE) -> list[WalkFact]:
    return from_table(json.loads(path.read_text()))


def write_fixture(facts: list[WalkFact], path: Path = FIXTURE) -> Path:
    d = table(facts)
    lines = ["{", f' "what": {json.dumps(d["what"])},', f' "columns": {json.dumps(d["columns"])},', ' "rows": [']
    lines += [f"  {json.dumps(r)}," for r in d["rows"]]
    lines[-1] = lines[-1].rstrip(",")
    lines += [" ],", ' "walls": [']
    lines += [f"  {json.dumps(x)}," for x in d["walls"]]
    lines[-1] = lines[-1].rstrip(",")
    lines += [" ],", ' "headings": [']
    lines += [f"  {json.dumps(x)}," for x in d["headings"]]
    lines[-1] = lines[-1].rstrip(",")
    lines += [" ]", "}", ""]
    path.write_text("\n".join(lines))
    return path
