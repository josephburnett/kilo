"""What a self-measurement (C5 twice, kernel/mind/measure) says about Kilo: the model's numbers fitted
from the recording with errors, and the change to protocol/spec.toml they propose (written as a diff).

    kilo model fit RUN.krec [RUN2.krec ...] [--walks]   the numbers, their +-, the proposed diff
    kilo model fit --simulate [-n N]                   the same chain on made-up runs with known numbers

**The numbers** (``FIT_NAMES``) are found by replaying every pose of the run
(kilo.measure.score: the board's own code and the dynamics) and taking the
values whose predicted tilt is nearest what the tilt sensor read
(score.fit). ``--walks``
adds the floor recordings' gaits (data/) to the replay.

**The +-** comes from the run itself, cut in blocks of BLOCK_TICKS ticks:
each block's own best value (a parabola through its cost at the best value
and one and two steps either side), their spread over the root of their
number, times PM_SCALE (the simulation check: the blocks of one run are not
independent either).

**The head and the tail** (``head_sign``, ``tail_sign``): standing still on
four feet with the legs still, the head turned +45 and -45 degrees in turn
three times, then the tail. A mass moved to his left loads his left legs,
which give: the left side sinks, and the tilt sensor reads roll + (right
side up). So the sign of (roll at +45) - (roll at -45) is the sign of
[model.head] pan_sign (+1: a positive pan turns the nose left) and of
[model.tail] sign (+1: a positive tail angle swings the tip left). It is
called only when the difference is at least SIGN_SIGMAS times its own +-
(from the three pairs) and SIGN_MIN_DEG.

``--simulate`` checks the chain and how well the script separates the
numbers, on runs the same model made with planted ones; it cannot check that
the model is Kilo (the floor recordings do that: kilo model score).
"""

from __future__ import annotations

import difflib
import json
import math
from dataclasses import dataclass, field
from pathlib import Path

import numpy as np

from kilo import core
from kilo.logs import flight
from kilo.measure import score as S
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_protocol as P

FIT_NAMES = ("imu_pitch", "imu_roll", "com_x", "com_y", "sag", "com_z", "length", "track", "twist", "lag", "tau",
             "give_lf", "give_rf", "give_rb", "give_lb")
BLOCK_TICKS = 250           # a block of the run for the +- (5 s)
PM_SCALE = 4.0              # the blocks' +- times this: what the simulation check needs (it found the blocks'
                            # spread 2 to 8 times too small: the blocks of one run are not independent)
SIGNIFICANT = 2.0           # a fitted number this many +- from the model's is proposed
SIGN_SIGMAS = 3.0           # a head or tail sign is called at this many +- ...
SIGN_MIN_DEG = 0.02         # ...and at least this much roll between the two sides
SWING_SKIP = 8              # a head or tail hold is read from this many ticks in (the turn settled)
IMU_NOISE_DEG = 0.03        # a reading's noise, standing still
SPEC = Path(__file__).resolve().parents[3] / "protocol" / "spec.toml"


# ---- the head and the tail -------------------------------------------------------------------------------
def swing_signs(exp_names: list, phases: list, meas: np.ndarray) -> dict:
    """For "head" and "tail": the roll at +deg less the roll at -deg (each hold from SWING_SKIP ticks in),
    its +- from the pairs, and the sign it says (0: not called)."""
    out = {}
    for which in ("head", "tail"):
        holds: list[tuple[str, float]] = []
        i, n = 0, len(phases)
        while i < n:
            j = i + 1
            while j < n and exp_names[j] == exp_names[i] and phases[j] == phases[i]:
                j += 1
            if exp_names[i] == which and phases[i] in ("plus", "minus"):
                r = meas[i + SWING_SKIP:j, 1]
                r = r[np.isfinite(r)]
                if len(r) >= 5:
                    holds.append((phases[i], float(r.mean())))
            i = j
        plus = [v for p, v in holds if p == "plus"]
        minus = [v for p, v in holds if p == "minus"]
        k = min(len(plus), len(minus))
        if k == 0:
            out[which] = {"diff_deg": None, "pm": None, "sign": 0, "pairs": 0, "verdict": "not measured: no holds"}
            continue
        d = np.array(plus[:k]) - np.array(minus[:k])
        diff = float(d.mean())
        pm = float(d.std(ddof=1) / math.sqrt(k)) if k > 1 else math.nan
        pm = max(pm, IMU_NOISE_DEG / math.sqrt(k * 10)) if np.isfinite(pm) else pm
        called = k > 1 and abs(diff) >= SIGN_SIGMAS * pm and abs(diff) >= SIGN_MIN_DEG
        sign = int(np.sign(diff)) if called else 0
        side = "left" if sign > 0 else "right"
        verdict = (f"+{'pan' if which == 'head' else 'tail'} moves the mass to his {side}: sign {sign:+d}" if called
                   else "not called: the difference is within its noise")
        out[which] = {"diff_deg": diff, "pm": pm, "sign": sign, "pairs": k, "verdict": verdict}
    return out


# ---- the replay fit --------------------------------------------------------------------------------------
def block_costs(segs: list, preds: list, block: int = BLOCK_TICKS) -> dict:
    """The squared residuals summed per block of ``block`` scored ticks of each segment."""
    out: dict = {}
    for i, (s, p) in enumerate(zip(segs, preds)):
        r = S.residuals(s, p)
        for b in range(0, len(r) // block):
            q = r[b * block:(b + 1) * block]
            out[(i, b)] = float((q * q).sum())
    return out


def spread_blocks(ev: S.Evaluator, model: BodyModel, name: str, best: float) -> dict:
    """Each block's own best value of ``name`` (a parabola through its costs at best and one and two of
    the fit's steps either side): their median and the +- (spread over the root of their number)."""
    st = S.PARAMS[name][0]
    lo, hi = S.BOUNDS.get(name, (-math.inf, math.inf))
    values = sorted({min(hi, max(lo, best + d * st)) for d in (-2, -1, 0, 1, 2)})
    preds = ev.predict_many([S.with_values(model, {name: v}) for v in values])
    costs = [block_costs(ev.segs, p) for p in preds]
    bests = []
    for key in costs[0]:
        c = [cc.get(key, math.nan) for cc in costs]
        if not all(np.isfinite(c)) or len(values) < 3:
            continue
        a, b, _ = np.polyfit(values, c, 2)
        if a > 0:
            bests.append(float(np.clip(-b / (2 * a), values[0] - 2 * st, values[-1] + 2 * st)))
    if len(bests) < 2:
        return {"median": math.nan, "pm": math.nan, "blocks": len(bests)}
    return {"median": float(np.median(bests)), "pm": float(np.std(bests) / math.sqrt(len(bests))),
            "blocks": len(bests)}


@dataclass
class Result:
    names: list
    start: dict                 # the model's values
    values: dict                # fitted
    pm: dict                    # +-
    cost0: float
    cost: float
    score0: dict                # S.total before / after, over the segments
    score1: dict
    signs: dict = field(default_factory=dict)
    segments: list = field(default_factory=list)

    def significant(self, name: str) -> bool:
        pm = self.pm.get(name, math.nan)
        return bool(np.isfinite(pm) and pm > 0 and abs(self.values[name] - self.start[name]) >= SIGNIFICANT * pm)


def shared(v: dict) -> dict:
    """The legs' give split one way: what they share is the sag, and each leg's own is about 1 (the readings only
    have the product)."""
    legs = [k for k in v if k.startswith("give_")]
    if "sag" not in v or len(legs) < 4:
        return v
    mean = sum(v[k] for k in legs) / 4
    return dict(v, sag=round(v["sag"] * mean, 3), **{k: round(v[k] / mean, 3) for k in legs})


def fit(segs: list, model: BodyModel | None = None, names=FIT_NAMES, rounds: int = 6, procs: int = 0,
        say=None) -> Result:
    """The replay fit of ``names`` on ``segs``, each number's +- by blocks, and the scores before and after."""
    model = model or BodyModel()
    ev = S.Evaluator(segs, procs)
    out = S.fit(ev, model, list(names), rounds=rounds, say=say)
    values = shared(out.values)
    m1 = S.with_values(model, values)
    pm = {}
    for k in names:
        sp = spread_blocks(ev, m1, k, values[k])
        pm[k] = sp["pm"] * PM_SCALE
        if say:
            say(f"  {k}: {values[k]:.3f} +- {sp['pm']:.3f} ({sp['blocks']} blocks)")
    p0, p1 = ev.predict_many([model, m1])
    start = S.values_of(model)
    return Result(list(names), {k: start[k] for k in names}, values, pm, out.cost0, out.cost,
                  S.total([S.score(s, p) for s, p in zip(segs, p0)]),
                  S.total([S.score(s, p) for s, p in zip(segs, p1)]), segments=[s.name for s in segs])


# ---- what it proposes ------------------------------------------------------------------------------------
LEG_JOINTS = {"lf": (8, 12), "rf": (9, 13), "rb": (10, 14), "lb": (11, 15)}  # shoulder, knee (legacy ids)
# a number of the fit -> its place in the spec: ([table], key, digits); "" the params' defaults
PLACES = {"com_x": ("model.correction", "com_dx_mm", 1), "com_y": ("model.correction", "com_dy_mm", 1),
          "com_z": ("model.correction", "com_dz_mm", 1), "sag": ("model.correction", "sag_deg_per_kg_cm", 1),
          "imu_pitch": ("model.correction", "imu_pitch_deg", 1), "imu_roll": ("model.correction", "imu_roll_deg", 1),
          "lag": ("model", "servo_lag_ms", 0), "tau": ("model", "servo_tau_ms", 0),
          "length": ("", "LEG_LB_MM", 0), "track": ("", "LEG_W_MM", 0)}


def _fmt_list(v) -> str:
    return "[" + ", ".join(f"{x:.1f}" if abs(x - round(x, 1)) < 1e-9 else f"{x:.2f}" for x in v) + "]"


def proposal(res: Result, spec_text: str, source: str = "a self-measurement (kilo model fit)") -> tuple[str, list[str]]:
    """protocol/spec.toml with the significant numbers in place (and the head's and tail's signs, if
    called), each said to come from ``source``, and one line per number saying what it does with it."""
    from kilo.cli_model import about_set, param_set, toml_get, toml_set

    def put(text: str, table: str, key: str, value: str) -> str:
        about = ".".join(filter(None, (table.removeprefix("model").lstrip("."), key)))
        return about_set(toml_set(text, table, key, value), about, source)

    def floats(key: str) -> list[float]:
        return [float(x) for x in toml_get(spec_text, "model.correction", key).strip("[]").split(",")]

    text = spec_text
    notes = []
    give, legs = floats("servo_give"), floats("leg_dz_mm")
    for k in res.names:
        v, pm, old = res.values[k], res.pm.get(k, math.nan), res.start[k]
        what = f"{k}: {old:.3g} -> {v:.3g} +- {pm:.2g}"
        if not res.significant(k):
            notes.append(f"{what}: within {SIGNIFICANT:.0f} +- of the model's (or no +-): left as it is")
            continue
        if v in S.BOUNDS.get(k, ()):
            notes.append(f"{what}: at the edge of what is plausible for Kilo: not measured")
            continue
        if k in PLACES:
            table, key, digits = PLACES[k]
            value = f"{v:.{digits}f}"
            text = put(text, table, key, value) if table else param_set(text, key, value)
        elif k == "twist":
            legs = [round(dz + s * (v - old) / 2, 2) + 0.0 for dz, s in zip(legs, (1, -1, 1, -1))]
            text = put(text, "model.correction", "leg_dz_mm", _fmt_list(legs))
        elif k.startswith("give_"):
            for j in LEG_JOINTS[k[5:]]:
                give[j] = round(v, 2)
            text = put(text, "model.correction", "servo_give", _fmt_list(give))
        else:
            notes.append(f"{what}: no place in the model")
            continue
        notes.append(f"{what}: proposed")
        if k in ("length", "track"):
            notes.append("  (a parameter of the board's too: flash it, and a board that saved its own keeps that)")
    for which, key, table in (("head", "pan_sign", "model.head"), ("tail", "sign", "model.tail")):
        sg = res.signs.get(which)
        if sg is None:
            continue
        if sg["sign"]:
            text = put(text, table, key, f"{float(sg['sign']):.1f}")
            notes.append(f"[{table}] {key}: {sg['verdict']} ({sg['diff_deg']:+.3f} +- {sg['pm']:.3f} deg): proposed")
        else:
            notes.append(f"[{table}] {key}: {sg['verdict']}")
    return text, notes


def spec_diff(old: str, new: str) -> str:
    return "".join(difflib.unified_diff(old.splitlines(True), new.splitlines(True), "a/protocol/spec.toml",
                                        "b/protocol/spec.toml"))


def format_result(res: Result, notes: list[str]) -> str:
    L = [f"{'number':12s} {'model':>8s} {'fitted':>8s} {'+-':>7s}  verdict"]
    for k in res.names:
        v, pm = res.values[k], res.pm.get(k, math.nan)
        L.append(f"{k:12s} {res.start[k]:8.3f} {v:8.3f} {pm:7.3f}  "
                 f"{'differs' if res.significant(k) else 'matches' if np.isfinite(pm) else 'not measured'}")
    a, b = res.score0, res.score1
    if a.get("n"):
        L.append(f"the replay, pitch / roll rms over {a['n']} ticks: model {a['rms_pitch']:.2f} / {a['rms_roll']:.2f}, "
                 f"fitted {b['rms_pitch']:.2f} / {b['rms_roll']:.2f} deg (the same ticks the fit saw: not a test)")
    for which, sg in res.signs.items():
        if sg["diff_deg"] is None:
            L.append(f"{which}: {sg['verdict']}")
        else:
            L.append(f"{which}: roll at + less roll at - {sg['diff_deg']:+.3f} +- {sg['pm']:.3f} deg over "
                     f"{sg['pairs']} pairs: {sg['verdict']}")
    L += ["what it proposes:"] + [f"  {n}" for n in notes]
    return "\n".join(L)


def to_json(res: Result, notes: list[str]) -> dict:
    return {"format": "kilo-model-fit", "names": res.names, "start": res.start, "values": res.values, "pm": res.pm,
            "significant": {k: res.significant(k) for k in res.names}, "score_before": res.score0,
            "score_after": res.score1, "signs": res.signs, "notes": notes, "segments": res.segments}


# ---- recordings ------------------------------------------------------------------------------------------
def steps_of(seg: S.Segment, s: flight.Stream) -> tuple[list, list]:
    """The experiment and its phase at every tick of a self-measurement's segment, by the "step" MARKs."""
    names, phases = [""] * seg.n, [""] * seg.n
    run = next(r for r in s.runs if r.id == seg.run)
    lo, hi = flight.span_of(s, run)
    for m in s.marks:
        if m.word == "step" and lo <= m.t_us <= hi and "tick" in m.fields:
            i = max(0, (int(m.fields["tick"]) - seg.k0) & 0xFFFF)
            if i < seg.n:
                names[i:] = [m.fields["exp"]] * (seg.n - i)
                phases[i:] = [m.fields["phase"]] * (seg.n - i)
    return names, phases


def from_recordings(paths: list, walks: bool = False) -> tuple[list, dict]:
    """The self-measurements' segments (and with ``walks`` every gait segment of data/), and the
    head's and tail's signs from the runs that turned them."""
    segs, names, phases, meas = [], [], [], []
    for boot, st in S.boots(paths).items():
        for seg in S.segments_of(boot, st):
            if seg.what != "measure":
                continue
            segs.append(seg)
            n, ph = steps_of(seg, st)
            names, phases = names + n, phases + ph
            meas.append(seg.meas)
    signs = swing_signs(names, phases, np.vstack(meas)) if {"head", "tail"} & set(names) else {}
    if walks:
        segs += [s for s in S.load_segments(None) if s.what not in ("measure", "?")]
    return segs, signs


# ---- the chain in simulation -----------------------------------------------------------------------------
TRUTH = {"imu_pitch": 1.5, "imu_roll": -1.0, "com_x": -5.0, "com_y": -2.0, "com_z": 6.0, "sag": 5.0, "length": 126.0,
         "track": 67.0, "twist": 1.0, "lag": 60.0, "tau": 60.0, "give_lf": 1.3, "give_rf": 0.8, "give_rb": 1.0,
         "give_lb": 1.2}
SWING_TRUTH = {"head": 0.08, "tail": -0.04}  # deg of roll at +45 against 0 (+: the mass to his left)


def script(model: BodyModel) -> tuple[list, list, list]:
    """The routine as the mind plays it on ``model`` when no sweep tips (kernel/mind/measure/script.h): the
    POSE of every tick, its experiment and its phase."""
    so = core.lib()
    n = so.kcd_measure_script(model._p, None, 0)
    ticks = (core.struct("kcd_measure_tick") * n)()
    so.kcd_measure_script(model._p, ticks, n)
    keys = [P.Pose(tick=i, flags=0, support=t.support, leg=[4 * v for xz in zip(t.x, t.z) for v in xz],
                   head=[16 * h for h in t.head] if t.has_head else [-32768] * 3, pitch=round(16 * t.pitch),
                   roll=round(16 * t.roll)) for i, t in enumerate(ticks)]
    name = lambda t, phase: so.kcd_measure_step(t.step, phase).decode()  # noqa: E731
    return keys, [name(t, 0) for t in ticks], [name(t, 1) for t in ticks]


def synth_segment(truth: dict, seed: int = 0, noise: float = IMU_NOISE_DEG, model: BodyModel | None = None,
                  swing: dict | None = None) -> tuple[S.Segment, list, list]:
    """The routine played on a body with ``truth`` (score PARAMS names) in place of the model's, read
    by an IMU with ``noise`` and 1/16 deg steps; the head's and tail's turns add ``swing`` (deg of roll at
    +45 degrees, sin-scaled). The segment, and each tick's experiment name and phase."""
    model = model or BodyModel()
    rng = np.random.default_rng(seed)
    keys, names, phases = script(model)
    n = len(keys)
    seg = S.Segment(f"synthetic {seed}", 0, seed, "measure", 0, dict(enumerate(keys)), np.zeros((n, 2)),
                    np.zeros((n, 2)))
    y = S.replay(seg, S.with_values(model, truth))
    for i, k in enumerate(keys):
        for which, joint in (("head", 0), ("tail", 2)):
            if k.head[0] != -32768:
                turn = math.sin(math.radians(k.head[joint] / 16)) / math.sin(math.radians(45))
                y[i, 1] += (swing or {}).get(which, 0.0) * turn
    seg.meas = np.round((y + rng.normal(0.0, noise, y.shape)) * 16.0) / 16.0
    return seg, names, phases


def simulate(trials: int = 2, seed: int = 1, procs: int = 0, say=None, names=FIT_NAMES) -> list[dict]:
    """``trials`` made-up runs, each number's truth up to all of TRUTH's way from the model's; fitted from the
    model's numbers. Per trial: the truth, the fit, its +-."""
    rng, now = np.random.default_rng(seed), S.values_of(BodyModel())
    out = []
    for k in range(trials):
        truth = {n: now[n] + (v - now[n]) * rng.uniform(0.0, 1.0) for n, v in TRUTH.items() if n in names}
        truth = shared(truth)
        seg, exps, phases = synth_segment(truth, seed=seed + k, swing=SWING_TRUTH)
        res = fit([seg], names=names, procs=procs, say=say)
        res.signs = swing_signs(exps, phases, seg.meas)
        out.append({"truth": truth, "values": res.values, "pm": res.pm, "signs": res.signs})
        if say:
            say(format_check(out[-1:]))
    return out


def format_check(rows: list[dict]) -> str:
    L = [f"{'number':12s} {'truth':>8s} {'fitted':>8s} {'+-':>7s} {'off/+-':>7s}"]
    for r in rows:
        for k in r["truth"]:
            t, v, pm = r["truth"][k], r["values"][k], r["pm"][k]
            L.append(f"{k:12s} {t:8.3f} {v:8.3f} {pm:7.3f} {abs(v - t) / pm if pm > 0 else math.inf:7.1f}")
        for which in ("head", "tail"):
            sg = r["signs"].get(which, {})
            L.append(f"{which:12s} {SWING_TRUTH[which]:+8.3f} "
                     f"{sg.get('diff_deg') or 0.0:+8.3f} {sg.get('pm') or 0.0:7.3f}  sign {sg.get('sign')}")
        L.append("")
    return "\n".join(L)


def write(res: Result, notes: list[str], new_spec: str, old_spec: str, out: Path) -> tuple[Path, Path]:
    j = out.with_suffix(".model-fit.json")
    j.write_text(json.dumps(to_json(res, notes), indent=1))
    d = out.with_suffix(".model.diff")
    d.write_text(spec_diff(old_spec, new_spec))
    return j, d
