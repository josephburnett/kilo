"""The body model judged by prediction: what Kilo was told, replayed on the
model, against what his tilt sensor read.

Every run of a recording in which the mind streamed poses is a *segment*: the
POSE keys it sent, the corrections the body's own balance loop reported
adding, and the pitch and roll the body reported. ``replay`` gives the
keys and the recorded corrections to the board's own code (kilo.vbody.core),
which says what every servo was sent at every tick, and plays those on the
dynamics (kernel/mind/sim, kilo.tricks.dynamics) with a body model;
the predicted reading is what TELEMETRY would have read. ``score``
compares it with the reading, tick by tick, in degrees.

The score of a model is the rms of (read - predicted) over the streaming (mode STREAM, GAIT in protocol 2) ticks of
a set of segments, pitch and roll apart. Two sets, fixed by boot
(``HOLDOUT``): the fit may look at the first only; the second says whether
what it found predicts what it never saw.

``fit`` finds the model numbers that predict the fit set best (least
squares on the readings, every evaluation a full replay). ``spread`` gives each number's +-: each boot's own
best value, their median and spread, the honest one here (the residuals are
far from independent tick to tick, so a curvature's +- would be much too
small).

    kilo model score [FILES] [--set NAME=VALUE ...]   the score of the model (or of the model so changed)
    kilo model score --fit PARAM,PARAM,...            find the numbers that predict best, and score them
    kilo model score --tricks                         the trick runs too

Recordings are read from the repository's data/ (recursively) unless given; the same
boot is in several files, and each block of it is used once.
"""

from __future__ import annotations

import glob
import json
import math
import os
from collections import defaultdict
from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass, field, replace
from functools import cached_property
from pathlib import Path
from typing import Any

import numpy as np

from kilo.logs import events, flight, proto2
from kilo.logs import walkrec as W
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_protocol as P
from kilo.tricks import dynamics as D

A16 = 16.0
SKIP_TICKS = 25        # each segment's first ticks are not scored (the replay starts standing still)
MAX_TILT_DEG = 20.0    # readings past this are a fall or a hand, not a pose the model is for
SEGMENT_CAP = 1000     # in the fit a segment counts as at most this many ticks (the routine's 4000 would swamp it)

# The held-out recordings: never seen by the fit. Boot 14 (old trot, long trot, crawl, walk), 16 and 17 (the
# new walk and trot), the second self-measurement run of boot 15 (Kilo turned round), and boot
# 21 (the engine's walks and trots, the newest; boots 18 to 20 are in the fit set).
HOLDOUT = ((14, None), (16, None), (17, None), (15, 2), (21, None))
# Boots left out altogether: boot 3 was walked with Kilo held in a hand,
# so what his feet did says nothing about the floor.
EXCLUDE_BOOTS = (3,)


# ---- the recordings, one stream per boot -------------------------------------------------------------
def default_files() -> list[str]:
    """Every recording in the repository's data/ (kilo.log.DEFAULT_DIR), its sub-folders too."""
    from kilo.log import DEFAULT_DIR

    return sorted(glob.glob(str(DEFAULT_DIR) + "/**/*.krec", recursive=True))


def boots(paths) -> dict[int, flight.Stream]:
    """Every block of every file once ((boot, seq): the fullest copy), one Stream per boot."""
    best: dict[tuple[int, int], tuple[int, bytes]] = {}
    for p in paths:
        try:
            _, data = flight.read_file(p)
        except (ValueError, OSError):
            continue
        for b in flight.parse_blocks(data).blocks:
            if b.problem and b.problem != "cut":
                continue
            raw = data[b.offset:b.offset + b.have]
            if (b.boot, b.seq) not in best or len(raw) > best[(b.boot, b.seq)][0]:
                best[(b.boot, b.seq)] = (len(raw), raw)
    by: dict[int, list[tuple[int, bytes]]] = defaultdict(list)
    for (boot, seq), (_, raw) in best.items():
        by[boot].append((seq, raw))
    return {boot: flight.parse_blocks(b"".join(r for _, r in sorted(parts)), {"boot": boot})
            for boot, parts in sorted(by.items())}


# ---- a segment ------------------------------------------------------------------------------------------
@dataclass
class Segment:
    name: str                 # "b16 walk 2"
    boot: int
    run: int
    what: str                 # the patterns streamed ("walk", "trot+crawl", ...), "measure" or "trick:NAME"
    k0: int                   # the first tick
    keys: dict = field(default_factory=dict)   # tick -> the POSE sent for it (the last one)
    meas: np.ndarray = None   # (n, 2) pitch, roll read; NaN where none or not STREAM
    corr: np.ndarray = None   # (n, 2) the body's corrections, held between readings

    @property
    def n(self) -> int:
        return len(self.meas)

    @property
    def held_out(self) -> bool:
        return any(self.boot == b and (r is None or self.run == r) for b, r in HOLDOUT)

    @cached_property
    def plan(self) -> np.ndarray:
        """(n, 2) the attitude the mind predicted, tick by tick: the last POSE's."""
        plan, last = np.full((self.n, 2), np.nan), (np.nan, np.nan)
        for i in range(self.n):
            if (m := self.keys.get(self.k0 + i)) is not None:
                last = (m.pitch / A16, m.roll / A16)
            plan[i] = last
        return plan

    @cached_property
    def joints(self) -> tuple[np.ndarray, np.ndarray]:
        """What the board sends its servos, by the board's own code given the keys and the recorded corrections:
        the 11 driven joints (degrees) standing before the first tick, and (n, 11) at each tick."""
        from kilo.vbody.core import CoreBody

        b = CoreBody(boot_s=0)
        trick = self.what.startswith("trick")
        b.send(P.SetPosture(epoch=0, posture=P.Posture.STAND if trick else P.Posture.STANCE, transition_ticks=1,
                            flags=0))
        out = np.empty((self.n, len(D.JOINTS)))
        corr = np.round(self.corr * A16).astype(int).tolist()
        todo = sorted(self.keys)
        for i in range(-STAND_TICKS, self.n):
            if i % 5 == 0:
                b.send(P.Heartbeat())
            if i == 0:
                s = b.state()
                start, epoch, t0 = np.array(s["out"]) / A16, s["epoch"], s["tick"] + 1 - self.k0
            if i >= 0:
                while todo and todo[0] <= self.k0 + i + KEYS_AHEAD and b.state()["pose_queued"] < BOARD_KEYS:
                    k = todo.pop(0)
                    b.send(replace(self.keys[k], epoch=epoch, tick=(t0 + k) & 0xFFFF))
                b.board.vb_correct(corr[i][1], corr[i][0])
            b.step()
            if i >= 0:
                out[i] = b.state()["out"]
        return start, out / A16

    def part(self, i0: int, i1: int) -> "Segment":
        """Ticks i0..i1-1 of the segment."""
        k0, k1 = self.k0 + i0, self.k0 + i1
        return Segment(f"{self.name} [{i0}:{i1}]", self.boot, self.run, self.what, k0,
                       {k: m for k, m in self.keys.items() if k0 <= k < k1}, self.meas[i0:i1].copy(),
                       self.corr[i0:i1].copy())

    def to_json(self) -> dict:
        return {"name": self.name, "boot": self.boot, "run": self.run, "what": self.what, "k0": self.k0,
                # the POSE's fields: tick, flags, support, leg[8], head[3], pitch, roll
                "keys": [[k - self.k0, m.flags, m.support, *m.leg, *m.head, m.pitch, m.roll]
                         for k, m in self.keys.items()],
                # TELEMETRY's own units (1/16 deg), so the file is small and exact; null: no reading
                "meas16": [[None if not np.isfinite(v) else int(round(v * A16)) for v in r] for r in self.meas],
                "corr16": np.round(self.corr * A16).astype(int).tolist()}

    @classmethod
    def from_json(cls, d: dict) -> "Segment":
        k0 = int(d["k0"])
        keys = {k0 + r[0]: P.Pose(tick=(k0 + r[0]) & 0xFFFF, flags=r[1], support=r[2], leg=r[3:11], head=r[11:14],
                                  pitch=r[14], roll=r[15]) for r in d["keys"]}
        meas = np.array([[np.nan if v is None else v / A16 for v in r] for r in d["meas16"]], float).reshape(-1, 2)
        return cls(d["name"], int(d["boot"]), int(d["run"]), d["what"], k0, keys, meas,
                   np.array(d["corr16"], float).reshape(-1, 2) / A16)


def pose_of(msg: Any) -> P.Pose:
    """The stream frame as a POSE the board takes today: protocol 2's FEET with its feet in a POSE's units, the head as
    the posture's; protocol 3.0's without its BALANCE flag, which the board refuses a key for (what it asked of the
    board, the correction, is replayed as recorded)."""
    if isinstance(msg, P.Pose):
        return replace(msg, flags=msg.flags & POSE_FLAGS)
    legs = [int(v * 4) for xz in zip(*proto2.feet_of(msg)) for v in xz]
    return P.Pose(tick=msg.tick, flags=0, support=msg.support, leg=legs, head=[-32768] * 3, pitch=msg.pitch,
                  roll=msg.roll)


def _patterns(marks) -> str:
    out = []
    for m in marks:
        p = m.fields.get("pattern")
        if m.word in ("stream", "timing", "change") and p:
            p = "trot" if p == "longtrot" else p
            if p not in out:
                out.append(p)
    return "+".join(out) or "?"


def segments_of(boot: int, s: flight.Stream, min_ticks: int = 50, tricks: bool = False) -> list[Segment]:
    """The streamed runs of a boot as segments: the walks and the self-measurement (four feet a tick); with
    tricks, the trick runs too (a POSE per keyframe, every leg as joint angles)."""
    out = []
    names = {p.run: p.trick for p in events.plays(s)} if tricks else {}
    for run in s.runs:
        lo, hi = flight.span_of(s, run)
        begin = run.begin_us if run.begin_us is not None else lo
        end = run.end_us if run.end_us is not None else hi
        marks = [m for m in s.marks if begin <= m.t_us <= end]
        # the self-measurement is recorded as a run of kind TRICK (kernel/mind/record/recorder.cpp
        # measure_begin) but streams four feet a tick, as a walk does: its "measure" MARK says which it is
        measuring = any(m.word == "measure" for m in marks)
        is_trick = run.kind == "trick" and not measuring
        if is_trick and not tricks:
            continue
        keys: dict[int, P.Pose] = {}
        tel: dict[int, Any] = {}
        last = None
        for f in s.frames:
            if f.msg is None or not lo <= f.t_us <= hi:
                continue
            if f.direction == "tx" and proto2.is_stream(f.msg):
                joints = f.msg.flags & 0xF if isinstance(f.msg, P.Pose) else 0
                if joints != (0xF if is_trick else 0):
                    continue
                last = f.msg.tick if last is None else last
                keys[W._unwrap(f.msg.tick, last)] = pose_of(f.msg)  # the last one sent for a tick plays
            elif f.direction == "rx" and isinstance(f.msg, P.Telemetry):
                last = W._unwrap(f.msg.tick, f.msg.tick if last is None else last)
                tel[last] = f.msg
        streaming = [k for k, t in tel.items() if t.mode == P.Mode.STREAM]
        if not keys or not streaming:
            continue
        if len([k for k in streaming if (k >= min(keys) if is_trick else k in keys)]) < min_ticks:
            continue
        # a trick from the play's first tick: the move to its first key too
        k0, k1 = min(min(keys), min(streaming)) if is_trick else min(keys), max(streaming)
        n = k1 - k0 + 1
        meas = np.full((n, 2), np.nan)
        corr = np.zeros((n, 2))
        c = (0.0, 0.0)
        for i in range(n):
            t = tel.get(k0 + i)
            if t is not None:
                c = (t.corr_pitch / A16, t.corr_roll / A16)
                if t.mode == P.Mode.STREAM:
                    meas[i] = (t.pitch / A16, t.roll / A16)
            corr[i] = c
        if is_trick:
            what = f"trick:{names.get(run.id, '?')}"
        else:
            what = "measure" if measuring else _patterns(marks)
        out.append(Segment(f"b{boot} {run.kind} {run.id}", boot, run.id, what, k0, keys, meas, corr))
    return out


def load_segments(paths=None, tricks: bool = False) -> list[Segment]:
    """Every segment of the recordings (default: data/, default_files), or of JSON files written by ``save_segments``;
    with tricks, the trick runs of the recordings too (segments_of)."""
    paths = list(paths) if paths else default_files()
    js = [p for p in paths if str(p).endswith(".json")]
    out = []
    for p in js:
        d = json.loads(Path(p).read_text())
        out += [Segment.from_json(x) for x in (d["segments"] if isinstance(d, dict) else d)]
    rec = [p for p in paths if not str(p).endswith(".json")]
    if rec:
        for boot, s in boots(rec).items():
            out += segments_of(boot, s, tricks=tricks)
    return [s for s in out if s.boot not in EXCLUDE_BOOTS]


def save_segments(segs: list[Segment], path) -> Path:
    path = Path(path)
    path.write_text(json.dumps({"format": "kilo-model-segments", "segments": [s.to_json() for s in segs]}))
    return path


# ---- the replay -----------------------------------------------------------------------------------------
STAND_TICKS = 40       # the board stands this long before a segment's first tick
BOARD_KEYS = 4         # keys waiting on the board (its queue holds POSE_DEPTH, body/src/core/stream.h)
POSE_FLAGS = sum(P.PoseFlags)
KEYS_AHEAD = P.POSE_MAX_AHEAD_TICKS - 1  # how far ahead of its tick a key may be sent


def replay(seg: Segment, model: BodyModel) -> np.ndarray:
    """(n, 2) the predicted reading (pitch, roll) for every tick of the segment; NaN once he has fallen. A trick is
    taken to start from STAND, which no recording says: one entered from another pose is off until its first key."""
    start, joints = seg.joints
    p = D.played(joints, D.Params(model), dict(zip(D.JOINTS, start)))
    out = np.column_stack([-p.nose_up, p.roll])
    if p.fell is not None:
        out[int(p.fell / D.TICK_S):] = np.nan
    return out


def scored(seg: Segment) -> np.ndarray:
    """The ticks that count: STREAM readings after the first SKIP_TICKS, within MAX_TILT_DEG."""
    ok = np.isfinite(seg.meas).all(1)
    ok[:SKIP_TICKS] = False
    ok &= (np.abs(seg.meas) < MAX_TILT_DEG).all(1)
    return ok


def residuals(seg: Segment, pred: np.ndarray) -> np.ndarray:
    """(m, 2) read - predicted at the ticks that count (a prediction lost to a virtual fall: 30 deg off)."""
    ok = scored(seg)
    r = seg.meas[ok] - pred[ok]
    return np.where(np.isfinite(r), r, 30.0)


def score(seg: Segment, pred: np.ndarray) -> dict:
    r = residuals(seg, pred)
    if not len(r):
        return {"n": 0}
    return {"n": int(len(r)), "rms_pitch": float(np.sqrt((r[:, 0] ** 2).mean())),
            "rms_roll": float(np.sqrt((r[:, 1] ** 2).mean())),
            "bias_pitch": float(r[:, 0].mean()), "bias_roll": float(r[:, 1].mean()),
            "shape_pitch": float(r[:, 0].std()), "shape_roll": float(r[:, 1].std())}


def total(scores: list[dict]) -> dict:
    """The rms over every tick of several segments' scores."""
    n = sum(s["n"] for s in scores)
    if not n:
        return {"n": 0}
    out = {"n": n}
    for k in ("pitch", "roll"):
        out[f"rms_{k}"] = math.sqrt(sum(s["n"] * s[f"rms_{k}"] ** 2 for s in scores) / n)
    out["rms"] = math.sqrt((out["rms_pitch"] ** 2 + out["rms_roll"] ** 2) / 2)
    return out


# ---- the model's numbers by name ------------------------------------------------------------------------
# What a fit may change: name -> (the step for its derivative, a short description)
PARAMS = {
    "com_x": (0.5, "centre of mass forward (mm, the correction com_dx_mm)"),
    "com_y": (0.5, "centre of mass to the left (mm, com_dy_mm)"),
    "com_z": (2.0, "centre of mass up (mm, com_dz_mm)"),
    "length": (1.0, "feet front to back (mm, LEG_LB_MM)"),
    "track": (1.0, "feet left to right (mm, LEG_W_MM)"),
    "imu_pitch": (0.1, "tilt sensor reads this nose down on a level body (deg)"),
    "imu_roll": (0.1, "...and this right side up (deg)"),
    "lag": (5.0, "every servo's dead time (ms)"),
    "tau": (5.0, "every servo's time constant (ms)"),
    "sag": (0.5, "every leg servo's give (deg per kg cm)"),
    "twist": (0.2, "LF and RB legs longer than RF and LB (mm in all: +t/2 and -t/2, leg_dz_mm)"),
}
for _i, _leg in enumerate(("lf", "rf", "rb", "lb")):
    PARAMS[f"dz_{_leg}"] = (0.3, f"the {_leg.upper()} leg longer than commanded (mm, leg_dz_mm)")
    PARAMS[f"give_{_leg}"] = (0.25, f"the {_leg.upper()} leg's servos give this many times the others (servo_give)")
    PARAMS[f"lag_{_leg}"] = (10.0, f"the {_leg.upper()} leg's servos start this much later (ms, servo_lag_d_ms)")
LEG_IDX = {"lf": 0, "rf": 1, "rb": 2, "lb": 3}
SHOULDER = (8, 9, 10, 11)
KNEE = (12, 13, 14, 15)


def values_of(model: BodyModel) -> dict[str, float]:
    v = {"com_x": model.com_dx_mm, "com_y": model.com_dy_mm, "com_z": model.com_dz_mm, "length": model.length_mm,
         "track": model.track_mm, "imu_pitch": model.imu_pitch_deg, "imu_roll": model.imu_roll_deg,
         "lag": model.servo_lag_ms, "tau": model.servo_tau_ms, "sag": model.sag_deg_per_kgcm}
    dz = model.leg_dz_mm
    v["twist"] = (dz[0] + dz[2] - dz[1] - dz[3]) / 2
    for leg, i in LEG_IDX.items():
        v[f"dz_{leg}"] = dz[i]
        v[f"give_{leg}"] = (model.servo_give[SHOULDER[i]] + model.servo_give[KNEE[i]]) / 2
        v[f"lag_{leg}"] = (model.servo_lag_d_ms[SHOULDER[i]] + model.servo_lag_d_ms[KNEE[i]]) / 2
    return v


def with_values(model: BodyModel, v: dict[str, float]) -> BodyModel:
    """The model with these numbers (names of PARAMS) in place of theirs."""
    kw: dict[str, Any] = {}
    simple = {"com_x": "com_dx_mm", "com_y": "com_dy_mm", "com_z": "com_dz_mm", "length": "length_mm",
              "track": "track_mm", "imu_pitch": "imu_pitch_deg", "imu_roll": "imu_roll_deg", "lag": "servo_lag_ms",
              "tau": "servo_tau_ms", "sag": "sag_deg_per_kgcm"}
    for k, f in simple.items():
        if k in v:
            kw[f] = float(v[k])
    dz, give, lag = list(model.leg_dz_mm), list(model.servo_give), list(model.servo_lag_d_ms)
    if "twist" in v:  # the twist part of the legs' lengths set, the rest kept
        t0 = (dz[0] + dz[2] - dz[1] - dz[3]) / 2
        d = (float(v["twist"]) - t0) / 2
        dz = [dz[0] + d, dz[1] - d, dz[2] + d, dz[3] - d]
    for leg, i in LEG_IDX.items():
        if f"dz_{leg}" in v:
            dz[i] = float(v[f"dz_{leg}"])
        for name, arr in ((f"give_{leg}", give), (f"lag_{leg}", lag)):
            if name in v:
                arr[SHOULDER[i]] = arr[KNEE[i]] = float(v[name])
    kw.update(leg_dz_mm=tuple(dz), servo_give=tuple(give), servo_lag_d_ms=tuple(lag))
    return replace(model, **kw)


# ---- evaluation, in parallel ----------------------------------------------------------------------------
class Evaluator:
    """Replays a list of segments for many models, on ``procs`` threads (the library works outside Python's lock)."""

    def __init__(self, segs: list[Segment], procs: int = 0):
        self.segs = segs
        self.procs = procs or max(1, min(8, (os.cpu_count() or 2) // 2))
        for s in segs:
            s.joints  # by the board's code, one at a time

    def predict(self, model: BodyModel) -> list[np.ndarray]:
        return self.predict_many([model])[0]

    def predict_many(self, models: list[BodyModel]) -> list[list[np.ndarray]]:
        """Per model, per segment."""
        jobs = [(s, m) for m in models for s in self.segs]
        with ThreadPoolExecutor(self.procs) as pool:
            res = list(pool.map(lambda j: replay(*j), jobs))
        n = len(self.segs)
        return [res[i * n:(i + 1) * n] for i in range(len(models))]


def weighted_residuals(segs: list[Segment], preds: list[np.ndarray]) -> np.ndarray:
    """All segments' residuals as one vector, each segment weighted to count as at most SEGMENT_CAP ticks."""
    parts = []
    for s, p in zip(segs, preds):
        r = residuals(s, p)
        if len(r):
            parts.append(r.ravel() * math.sqrt(min(1.0, SEGMENT_CAP / len(r))))
    return np.concatenate(parts) if parts else np.zeros(0)


# ---- the fit --------------------------------------------------------------------------------------------
# Where a number may go (outside: not plausible for Kilo, or the dynamics would not run)
BOUNDS = {"com_x": (-20.0, 20.0), "com_y": (-20.0, 20.0), "com_z": (-20.0, 20.0), "length": (100.0, 150.0),
          "track": (55.0, 80.0), "imu_pitch": (-10.0, 10.0), "imu_roll": (-10.0, 10.0), "sag": (0.0, 10.0),
          "lag": (10.0, 200.0), "tau": (10.0, 300.0), "twist": (-4.0, 4.0),
          **{f"give_{leg}": (0.2, 5.0) for leg in LEG_IDX}, **{f"lag_{leg}": (-40.0, 150.0) for leg in LEG_IDX},
          **{f"dz_{leg}": (-4.0, 4.0) for leg in LEG_IDX}}


RIDGE = 1e-4
NARROWEST = 3  # times the slopes' steps are halved before the fit has ended


@dataclass
class FitOut:
    names: list
    start: dict
    values: dict
    cost0: float
    cost: float
    log: list                # (round, the values, the cost)


def fit(ev: Evaluator, model: BodyModel, names: list[str], rounds: int = 10, say=None) -> FitOut:
    """The PARAMS ``names`` that predict ``ev``'s segments best, all together: Gauss-Newton on the readings, each
    number's slope taken over its step (PARAMS) either side, wide enough to see past a tip that comes a tick
    earlier or later; of the way it points, the part (all, a half, ...) that predicts best. Where no part does, the
    slopes are taken again over half the step: close to the best values the wide ones point past it."""
    v0 = values_of(model)
    cur = {k: v0[k] for k in names}
    step = np.array([PARAMS[k][0] for k in names])
    lo, hi = np.array([BOUNDS.get(k, (-math.inf, math.inf)) for k in names]).T

    def tried(xs: list[np.ndarray]) -> list[np.ndarray]:
        preds = ev.predict_many([with_values(model, dict(zip(names, x.tolist()))) for x in xs])
        return [weighted_residuals(ev.segs, p) for p in preds]

    x = np.array([cur[k] for k in names], float)
    r = tried([x])[0]
    cost0 = best = float(r @ r)
    log = [(0, dict(cur), best)]
    narrower = 0
    for rnd in range(rounds):
        up, down = np.minimum(hi, x + step), np.maximum(lo, x - step)
        ends = tried([np.where(np.arange(len(x)) == i, e, x) for i in range(len(x)) for e in (up[i], down[i])])
        J = np.stack([(ends[2 * i] - ends[2 * i + 1]) / (up[i] - down[i]) for i in range(len(x))], 1) * step
        # a number the readings hardly show is held near where it is (one step costs RIDGE of the misfit)
        way = -np.linalg.solve(J.T @ J + RIDGE * best * np.eye(len(x)), J.T @ r) * step
        xs = [np.clip(x + way * f, lo, hi) for f in (4.0, 2.0, 1.0, 0.5, 0.25, 0.1)]
        rs = tried(xs)
        i = min(range(len(xs)), key=lambda i: float(rs[i] @ rs[i]))
        cost = float(rs[i] @ rs[i])
        if cost >= best * (1 - 1e-4):
            narrower += 1
            if narrower > NARROWEST:
                break
            step = step / 2
            continue
        x, r, best = xs[i], rs[i], cost
        log.append((rnd + 1, dict(zip(names, x.round(3).tolist())), best))
        if say:
            say(f"  round {rnd + 1}: cost {best:.0f} (start {cost0:.0f})  "
                + " ".join(f"{k}={v:.2f}" for k, v in zip(names, x)))
    return FitOut(list(names), {k: v0[k] for k in names}, dict(zip(names, x.round(3).tolist())), cost0, best, log)


def by_boot(segs: list[Segment], preds: list[np.ndarray]) -> dict[str, float]:
    """The cost (weighted_residuals squared) of each boot's segments: for each boot's own best value
    of a number (``kilo model score --fit``'s spread)."""
    out: dict[str, list] = defaultdict(list)
    for s, p in zip(segs, preds):
        out[f"b{s.boot}"].append((s, p))
    res = {}
    for b, sp in out.items():
        r = weighted_residuals([x[0] for x in sp], [x[1] for x in sp])
        res[b] = float(r @ r)
    return res


def spread(ev: Evaluator, model: BodyModel, name: str, values: list[float]) -> dict:
    """Each boot's own best value of ``name`` around the model's (a parabola through the costs at
    ``values``): {boot: best}, and the median and the +- (the boots' spread over the root of their number)."""
    preds = ev.predict_many([with_values(model, {name: v}) for v in values])
    costs = [by_boot(ev.segs, p) for p in preds]
    best = {}
    for b in costs[0]:
        a, bb, _ = np.polyfit(values, [c[b] for c in costs], 2)
        if a > 0 and min(values) - 2 * (max(values) - min(values)) < -bb / (2 * a) < max(values) + 2 * (
                max(values) - min(values)):
            best[b] = float(-bb / (2 * a))
    vs = sorted(best.values())
    med = float(np.median(vs)) if vs else math.nan
    se = float(np.std(vs) / math.sqrt(len(vs))) if len(vs) > 1 else math.nan
    return {"boots": best, "median": med, "pm": se}


# ---- reports --------------------------------------------------------------------------------------------
def table(segs: list[Segment], preds: dict[str, list[np.ndarray]]) -> str:
    """Per segment and per set: rms pitch / roll (deg) for each named prediction; "plan" is the POSE's own."""
    names = list(preds)
    head = "| segment | what | ticks | " + " | ".join(f"{n}: pitch / roll" for n in names) + " |"
    L = [head, "|---|---|---|" + "---|" * len(names)]
    sets: dict[str, dict[str, list]] = {"fit set": defaultdict(list), "held out": defaultdict(list)}
    for i, s in enumerate(segs):
        cells = []
        n = 0
        for nm in names:
            sc = score(s, preds[nm][i])
            n = sc["n"]
            if not n:
                cells.append("-")
                continue
            sets["held out" if s.held_out else "fit set"][nm].append(sc)
            cells.append(f"{sc['rms_pitch']:.2f} / {sc['rms_roll']:.2f}")
        if n:
            L.append(f"| {s.name}{' (held out)' if s.held_out else ''} | {s.what} | {n} | " + " | ".join(cells) + " |")
    for k, by in sets.items():
        cells = []
        n = 0
        for nm in names:
            t = total(by[nm])
            n = t["n"]
            cells.append(f"**{t['rms_pitch']:.2f} / {t['rms_roll']:.2f}**" if n else "-")
        L.append(f"| **all of the {k}** | | {n} | " + " | ".join(cells) + " |")
    return "\n".join(L)


def plan_preds(segs: list[Segment], model: BodyModel) -> list[np.ndarray]:
    """The POSEs' own prediction (the planner's rigid model, no lag), plus the model's IMU offset."""
    return [s.plan + np.array([model.imu_pitch_deg, model.imu_roll_deg]) for s in segs]
