"""The body model judged by prediction: what Kilo was told, replayed on the
model, against what his tilt sensor read.

Every run of a recording in which the mind streamed poses is a *segment*: the POSE keys it sent, the corrections the
body's own balance loop reported adding, and the pitch and roll the body reported. ``Segment.joints`` gives the keys and
the recorded corrections to the board's own code (kilo.vbody.core), which says what every servo was sent at every tick;
the rest is the mind's library's (kernel/mind/learn/fit.h, which says how, and segment.h; the numbers are ``[loops.fit]``
in protocol/model.toml): it plays those on the dynamics with a body model, which predicts what TELEMETRY would have read.

The score of a model is the rms of (read - predicted) over the streaming ticks of a set of segments, pitch and roll
apart. Two sets, fixed by boot (``HOLDOUT``): the fit may look at the first only; the second says whether what it found
predicts what it never saw. ``fit`` finds the model numbers that predict the fit set best, and ``spread`` gives each
number's +- by each boot's own best value.

    kilo model score [FILES] [--set NAME=VALUE ...]   the score of the model (or of the model so changed)
    kilo model score --fit PARAM,PARAM,...            find the numbers that predict best, and score them
    kilo model score --tricks                         the trick runs too

Recordings are read from the repository's data/ (recursively) unless given; the same
boot is in several files, and each block of it is used once.
"""

from __future__ import annotations

import ctypes as C
import glob
import json
import math
import os
from collections import defaultdict
from dataclasses import dataclass, field, replace
from functools import cached_property
from pathlib import Path

import numpy as np

from kilo import core
from kilo.core import recording
from kilo.logs import flight
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_protocol as P
from kilo.tricks import dynamics as D

A16 = 16.0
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
    steps: list = field(default_factory=list)  # a self-measurement's: (from which tick, the experiment, its phase)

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


def segments_of(boot: int, s: flight.Stream, min_ticks: int = 50, tricks: bool = False) -> list[Segment]:
    """The streamed runs of a boot as segments (kernel/mind/learn/segment.h): the walks and the self-measurement (four
    feet a tick); with tricks, the trick runs too (a POSE per keyframe, every leg as joint angles)."""
    so, out = core.lib(), []
    for run in s.runs:
        o = core.struct("kl_segment")()
        h = so.kl_segment_of(s.rec._h, run.id, tricks, min_ticks, C.byref(o))
        if not h:
            continue
        keys, ticks, steps = (np.zeros(n, recording._dtype(t)) for t, n in (
            ("kl_key", o.n_keys), ("kl_segment_tick", o.n_ticks), ("kl_segment_step", o.n_steps)))
        so.kl_segment_read(h, keys.ctypes.data, ticks.ctypes.data, steps.ctypes.data)
        so.kl_segment_free(h)
        poses = {k["tick"]: P.Pose(**dict(k, tick=k["tick"] & 0xFFFF)) for k in recording._dicts(keys)}
        out.append(Segment(f"b{boot} {run.kind} {run.id}", boot, run.id, o.what.decode(), o.k0, poses,
                           np.column_stack([ticks["pitch"], ticks["roll"]]), np.column_stack([ticks["corr_pitch"], ticks["corr_roll"]]),
                           [(x["at"], x["experiment"], x["phase"]) for x in recording._dicts(steps)]))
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
KEYS_AHEAD = P.POSE_MAX_AHEAD_TICKS - 1  # how far ahead of its tick a key may be sent


def replay(seg: Segment, model: BodyModel) -> np.ndarray:
    """(n, 2) the predicted reading (pitch, roll) for every tick of the segment; NaN once he has fallen. A trick is
    taken to start from STAND, which no recording says: one entered from another pose is off until its first key."""
    return Evaluator([seg], 1).predict(model)[0]


def _at(a: np.ndarray) -> int:
    return a.ctypes.data


def score(seg: Segment, pred: np.ndarray) -> dict:
    """The rms of read less predicted over the ticks that count, its mean (bias) and the rms about that (shape)."""
    o, read, pred = core.struct("kcd_score_says")(), np.ascontiguousarray(seg.meas, float), np.ascontiguousarray(pred, float)
    core.lib().kcd_score(_at(read), _at(pred), seg.n, C.byref(o))
    return core.as_dict(o) if o.n else {"n": 0}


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

def _params() -> dict[str, dict]:
    out, o = {}, core.struct("kcd_param_says")()
    while core.lib().kcd_param(len(out), C.byref(o)):
        out[o.name.decode()] = core.as_dict(o)
    return out


_PARAMS = _params()
# What a fit may change: name -> (the step for its derivative, a short description); and where it may go
PARAMS = {k: (v["step"], v["what"]) for k, v in _PARAMS.items()}
BOUNDS = {k: (v["least"], v["most"]) for k, v in _PARAMS.items()}
_PLACE = {k: i for i, k in enumerate(PARAMS)}


def values_of(model: BodyModel) -> dict[str, float]:
    return {k: core.lib().kcd_value_of(model._p, i) for k, i in _PLACE.items()}


def with_values(model: BodyModel, v: dict[str, float]) -> BodyModel:
    """The model with these numbers (names of PARAMS) in place of theirs."""
    def change(b) -> None:
        for k in sorted(v, key=_PLACE.__getitem__):  # (in the library's order: the twist before a leg's own length)
            core.lib().kcd_set_value(b, _PLACE[k], float(v[k]))
    return model.changed(change)


# ---- evaluation and the fit ------------------------------------------------------------------------------
class Evaluator:
    """Replays a list of segments for many models, ``procs`` at once (kernel/mind/learn/fit.h Evaluator)."""

    def __init__(self, segs: list[Segment], procs: int = 0):
        self.segs, self._so = segs, core.lib()
        self._h = self._so.kcd_runs_new(procs or max(1, min(8, (os.cpu_count() or 2) // 2)))
        for s in segs:
            start, joints = s.joints  # by the board's code, one at a time
            sent, read = np.ascontiguousarray(joints, float), np.ascontiguousarray(s.meas, float)
            self._so.kcd_runs_add(self._h, s.boot, core.doubles(start), _at(sent), _at(read), s.n)

    def __del__(self) -> None:
        self._so.kcd_runs_free(self._h)

    def predict(self, model: BodyModel) -> list[np.ndarray]:
        """Per segment."""
        out = np.empty((sum(s.n for s in self.segs), 2))
        self._so.kcd_predict(self._h, model._p, _at(out))
        return np.split(out, np.cumsum([s.n for s in self.segs])[:-1])

    def predict_many(self, models: list[BodyModel]) -> list[list[np.ndarray]]:
        return [self.predict(m) for m in models]

    def known(self, call: str, model: BodyModel, name: str, *how) -> tuple[float, float, dict[int, float]]:
        """The middle of each part's own best value of ``name``, its +-, and each part's."""
        o, parts = core.struct("kcd_known")(), (core.struct("kcd_best") * (sum(s.n for s in self.segs) + 1))()
        getattr(self._so, call)(self._h, model._p, _PLACE[name], *how, C.byref(o), parts, len(parts))
        return o.middle, o.pm, {b.part: b.value for b in parts[:o.parts]}


@dataclass
class FitOut:
    names: list
    start: dict
    values: dict
    cost0: float
    cost: float


_ROUND = C.CFUNCTYPE(None, C.c_int, C.c_double, C.c_double, C.POINTER(C.c_double))


def fit(ev: Evaluator, model: BodyModel, names: list[str], rounds: int = 10, say=None) -> FitOut:
    """The PARAMS ``names`` that predict ``ev``'s segments best, all together (kernel/mind/learn/fit.h fit)."""
    n = len(names)

    def told(rnd: int, cost: float, cost0: float, v) -> None:
        if say:
            say(f"  round {rnd}: cost {cost:.0f} (start {cost0:.0f})  " + " ".join(f"{k}={x:.2f}" for k, x in zip(names, v[:n])))
    start, values, cost0, cost = (C.c_double * n)(), (C.c_double * n)(), C.c_double(), C.c_double()
    core.lib().kcd_fit(ev._h, model._p, (C.c_int32 * n)(*(_PLACE[k] for k in names)), n, rounds, _ROUND(told), start, values,
                       C.byref(cost0), C.byref(cost))
    return FitOut(list(names), dict(zip(names, start)), dict(zip(names, values)), cost0.value, cost.value)


def spread(ev: Evaluator, model: BodyModel, name: str, values: list[float]) -> dict:
    """Each boot's own best value of ``name`` around the model's, by the costs at ``values``: {boot: best}, and the
    median and the +- (the boots' spread over the root of their number)."""
    middle, pm, boots = ev.known("kcd_known_by_boots", model, name, core.doubles(values), len(values))
    return {"boots": {f"b{b}": v for b, v in boots.items()}, "median": middle, "pm": pm}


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
