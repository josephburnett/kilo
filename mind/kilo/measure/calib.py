"""What a self-measurement (C5 twice, kernel/mind/measure) says about Kilo: the model's numbers fitted
from the recording with errors, and the change to protocol/learned.toml they propose (written as a diff).

    kilo model fit RUN.krec [RUN2.krec ...] [--walks]   the numbers, their +-, the proposed diff
    kilo model fit --simulate [-n N]                   the same chain on made-up runs with known numbers

**The numbers** (``FIT_NAMES``) are found by replaying every pose of the run
(kilo.measure.score, kernel/mind/learn/fit.h: the board's own code and the
dynamics) and taking the values whose predicted tilt is nearest what the tilt
sensor read. ``--walks`` adds the floor recordings' gaits (data/) to the replay.

**The +-** comes from the run itself, cut in blocks: each block's own best
value, their spread over the root of their number, widened by what the
simulation check needs (``[loops.fit]`` block_ticks, block_pm_scale).

**The head and the tail** (``head_sign``, ``tail_sign``): standing still on
four feet with the legs still, the head turned +45 and -45 degrees in turn
three times, then the tail. The sign of (roll at +45) - (roll at -45) is the
sign of [model.head] pan_sign (+1: a positive pan turns the nose left) and of
[model.tail] sign (+1: a positive tail angle swings the tip left); it is told
only when the difference stands clear of its noise (fit.h Swing).

``--simulate`` checks the chain and how well the script separates the
numbers, on runs the same model made with planted ones; it cannot check that
the model is Kilo (the floor recordings do that: kilo model score).
"""

from __future__ import annotations

import ctypes as C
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

# ---- the head and the tail -------------------------------------------------------------------------------
def swing_signs(exp_names: list, phases: list, meas: np.ndarray) -> dict:
    """For "head" and "tail": the roll at +deg less the roll at -deg, its +- from the pairs, and the sign it says (0: not
    called)."""
    out = {}
    roll = np.ascontiguousarray(meas[:, 1], float)
    for which in ("head", "tail"):
        side = (C.c_int32 * len(phases))(*(({"plus": 1, "minus": -1}.get(p, 0) if n == which else 0) for n, p in zip(exp_names, phases)))
        o = core.struct("kcd_swing_says")()
        core.lib().kcd_swing(side, roll.ctypes.data, len(phases), C.byref(o))
        if not o.pairs:
            out[which] = {"diff_deg": None, "pm": None, "sign": 0, "pairs": 0, "verdict": "not measured: no holds"}
            continue
        verdict = (f"+{'pan' if which == 'head' else 'tail'} moves the mass to his {'left' if o.sign > 0 else 'right'}: sign {o.sign:+d}"
                   if o.sign else "not called: the difference is within its noise")
        out[which] = {"diff_deg": o.diff, "pm": o.pm, "sign": o.sign, "pairs": o.pairs, "verdict": verdict}
    return out


# ---- the replay fit --------------------------------------------------------------------------------------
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
        return bool(core.lib().kcd_differs(self.start[name], self.values[name], self.pm.get(name, math.nan)))


def shared(v: dict) -> dict:
    """The legs' give split one way: what they share is the sag, and each leg's own is about 1 (the readings only
    have the product)."""
    legs = [k for k in v if k.startswith("give_")]
    if "sag" not in v or len(legs) < 4:
        return v
    sag, give = C.c_double(v["sag"]), core.doubles(v[k] for k in legs)
    core.lib().kcd_share_give(C.byref(sag), give)
    return dict(v, sag=sag.value, **dict(zip(legs, give)))


def fit(segs: list, model: BodyModel | None = None, names=FIT_NAMES, rounds: int = 10, procs: int = 0,
        say=None) -> Result:
    """The replay fit of ``names`` on ``segs``, each number's +- by blocks, and the scores before and after."""
    model = model or BodyModel()
    ev = S.Evaluator(segs, procs)
    out = S.fit(ev, model, list(names), rounds=rounds, say=say)
    values = shared(out.values)
    m1 = S.with_values(model, values)
    pm = {}
    for k in names:
        _, pm[k], blocks = ev.known("kcd_known_by_blocks", m1, k)
        if say:
            say(f"  {k}: {values[k]:.3f} +- {pm[k]:.3f} ({len(blocks)} blocks)")
    p0, p1 = ev.predict_many([model, m1])
    start = S.values_of(model)
    return Result(list(names), {k: start[k] for k in names}, values, pm, out.cost0, out.cost,
                  S.total([S.score(s, p) for s, p in zip(segs, p0)]),
                  S.total([S.score(s, p) for s, p in zip(segs, p1)]), segments=[s.name for s in segs])


# ---- what it proposes ------------------------------------------------------------------------------------
LEG_JOINTS = {"lf": (8, 12), "rf": (9, 13), "rb": (10, 14), "lb": (11, 15)}  # shoulder, knee (legacy ids)
# a number of the fit -> its place in the spec: ([table], key, digits)
PLACES = {"com_x": ("model.correction", "com_dx_mm", 1), "com_y": ("model.correction", "com_dy_mm", 1),
          "com_z": ("model.correction", "com_dz_mm", 1), "sag": ("model.correction", "sag_deg_per_kg_cm", 1),
          "imu_pitch": ("model.correction", "imu_pitch_deg", 1), "imu_roll": ("model.correction", "imu_roll_deg", 1),
          "lag": ("model", "servo_lag_ms", 0), "tau": ("model", "servo_tau_ms", 0)}
# ...and those of protocol/model.toml, kept by hand: the board's own parameters too
BY_HAND = {"length": "LEG_LB_MM", "track": "LEG_W_MM"}


def _fmt_list(v) -> str:
    return "[" + ", ".join(f"{x:.1f}" if abs(x - round(x, 1)) < 1e-9 else f"{x:.2f}" for x in v) + "]"


def proposal(res: Result, learned: str, source: str = "a self-measurement (kilo model fit)") -> tuple[str, list[str]]:
    """protocol/learned.toml with the significant numbers in place (and the head's and tail's signs, if
    called), each said to come from ``source``, and one line per number saying what it does with it."""
    from kilo.cli_model import about_set, toml_get, toml_set

    def put(text: str, table: str, key: str, value: str) -> str:
        about = ".".join(filter(None, (table.removeprefix("model").lstrip("."), key)))
        return about_set(toml_set(text, table, key, value), about, source)

    def floats(key: str) -> list[float]:
        return [float(x) for x in toml_get(learned, "model.correction", key).strip("[]").split(",")]

    text = learned
    notes = []
    give, legs = floats("servo_give"), floats("leg_dz_mm")
    for k in res.names:
        v, pm, old = res.values[k], res.pm.get(k, math.nan), res.start[k]
        what = f"{k}: {old:.3g} -> {v:.3g} +- {pm:.2g}"
        if not res.significant(k):
            notes.append(f"{what}: within {P.LOOP_FIT_DIFFERS_PMS:.0f} +- of the model's (or no +-): left as it is")
            continue
        if v in S.BOUNDS.get(k, ()):
            notes.append(f"{what}: at the edge of what is plausible for Kilo: not measured")
            continue
        if k in PLACES:
            table, key, digits = PLACES[k]
            text = put(text, table, key, f"{v:.{digits}f}")
        elif k in BY_HAND:
            notes.append(f"{what}: set {BY_HAND[k]}'s default in protocol/model.toml to {v:.0f} by hand, and flash the board")
            continue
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


def learned_diff(old: str, new: str) -> str:
    return "".join(difflib.unified_diff(old.splitlines(True), new.splitlines(True), "a/protocol/learned.toml",
                                        "b/protocol/learned.toml"))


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
def steps_of(seg: S.Segment) -> tuple[list, list]:
    """The experiment and its phase at every tick of a self-measurement's segment."""
    names, phases = [""] * seg.n, [""] * seg.n
    for i, name, phase in seg.steps:
        n = max(0, seg.n - i)
        names[i:], phases[i:] = [name] * n, [phase] * n
    return names, phases


def from_recordings(paths: list, walks: bool = False) -> tuple[list, dict]:
    """The self-measurements' segments (and with ``walks`` every gait segment of data/), and the
    head's and tail's signs from the runs that turned them."""
    segs, names, phases, meas = [], [], [], []
    for boot, st in flight.boots(paths):
        for seg in S.segments_of(boot, st):
            if seg.what != "measure":
                continue
            segs.append(seg)
            n, ph = steps_of(seg)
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
    name = lambda t, phase: so.kcd_measure_step(model._p, t.step, phase).decode()  # noqa: E731
    return keys, [name(t, 0) for t in ticks], [name(t, 1) for t in ticks]


def synth_segment(truth: dict, seed: int = 0, noise: float = P.LOOP_FIT_READING_NOISE_DEG, model: BodyModel | None = None,
                  swing: dict | None = None) -> tuple[S.Segment, list, list]:
    """The routine played on a body with ``truth`` (score PARAMS names) in place of the model's, read
    by an IMU with ``noise`` and 1/16 deg steps; the head's and tail's turns add ``swing`` (deg of roll at
    +45 degrees, sin-scaled). The segment, and each tick's experiment name and phase."""
    model = model or BodyModel()
    rng = np.random.default_rng(seed)
    keys, names, phases = script(model)
    n = len(keys)
    seg = S.Segment(f"synthetic {seed}", 0, seed, "measure", 0, [(math.nan, i, k) for i, k in enumerate(keys)], np.zeros((n, 2)),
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
    if off := [(abs(r["values"][k] - r["truth"][k]) / r["pm"][k]) for r in rows for k in r["truth"] if r["pm"][k] > 0]:
        rms = math.sqrt(sum(x * x for x in off) / len(off))
        L.append(f"{len(off)} numbers of {len(rows)} runs: off by {rms:.2f} of their +- (rms; 1: the +- is right), {sum(x > P.LOOP_FIT_DIFFERS_PMS for x in off)} by "
                 f"more than {P.LOOP_FIT_DIFFERS_PMS:g}: [loops.fit] block_pm_scale {P.LOOP_FIT_BLOCK_PM_SCALE:g} would be {P.LOOP_FIT_BLOCK_PM_SCALE * rms:.1f} by them")
    return "\n".join(L)


def write(res: Result, notes: list[str], new: str, old: str, out: Path) -> tuple[Path, Path]:
    j = out.with_suffix(".model-fit.json")
    j.write_text(json.dumps(to_json(res, notes), indent=1))
    d = out.with_suffix(".model.diff")
    d.write_text(learned_diff(old, new))
    return j, d
