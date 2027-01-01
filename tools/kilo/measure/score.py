"""The body model judged by prediction: what Kilo was told, replayed on the
model, against what his tilt sensor read.

Every run of a recording in which the mind streamed poses, a walk, a play or a small move, is a *segment*: the posture he
started in, the POSE keys it sent, the corrections the
body's own balance loop reported adding, and the pitch and roll the body reported. ``Segment.joints`` gives the keys and
the recorded corrections to the board's own code (kilo.vbody.core), which says what every servo was sent at every tick;
the rest is the mind's library's (kernel/mind/learn/fit.h, which says how, and segment.h; the numbers are ``[loops.fit]``
in protocol/model.toml): it plays those on the dynamics with a body model, which predicts what TELEMETRY would have read.

The score of a model is the rms of (read - predicted) over the streaming ticks of a set of segments, pitch and roll
apart. Two sets, fixed by boot (``held_out_*``): the fit may look at the first only; the second says whether what it found
predicts what it never saw. ``fit`` finds the model numbers that predict the fit set best, and ``spread`` gives each
number's +- by each boot's own best value.

    kilo model score [FILES] [--set NAME=VALUE ...]   the score of the model (or of the model so changed), a line a move
    kilo model score --runs                           a line a run
    kilo model score --fit PARAM,PARAM,...            find the numbers that predict best (of the walks and the
                                                      self-measurements), and score them

    kilo model score --keep | --check                 keep how far off it is, a move; hold it to what was kept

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
from concurrent.futures import ProcessPoolExecutor
from dataclasses import dataclass, field
from functools import cached_property
from multiprocessing import get_context
from pathlib import Path

import numpy as np

from kilo import core
from kilo.core import recording
from kilo.logs import flight
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_protocol as P
from kilo.tricks import dynamics as D
from kilo.tricks.board import Board

A16 = 16.0

# ---- the recordings -------------------------------------------------------------
def default_files() -> list[str]:
    """Every recording in the repository's data/ (kilo.log.DEFAULT_DIR), its sub-folders too."""
    from kilo.log import DEFAULT_DIR

    return sorted(glob.glob(str(DEFAULT_DIR) + "/**/*.krec", recursive=True))


def part_of(boot: int, run: int = 0) -> str:
    """What a run is to a fit: "fit" (it may look at it), "held out" or "neither" (kernel/mind/learn/fit.h Part)."""
    return ("fit", "held out", "neither")[core.lib().kcd_part_of(boot, run)]


# ---- a segment ------------------------------------------------------------------------------------------
@dataclass
class Segment:
    name: str                 # "b16 walk 2"
    boot: int
    run: int
    what: str                 # the patterns streamed ("walk", "trot+crawl", ...), "measure" or "trick:NAME"
    k0: int                   # the first tick
    # the POSEs: (when each was sent, s from the first tick, NaN: in time; the tick it is for; the key)
    keys: list = field(default_factory=list)
    meas: np.ndarray = None   # (n, 2) pitch, roll read; NaN where none or not STREAM
    corr: np.ndarray = None   # (n, 2) the body's corrections, held between readings
    steps: list = field(default_factory=list)  # a self-measurement's: (from which tick, the experiment, its phase)
    ref: np.ndarray = None    # (n, 2) the board's reference as read, as meas
    start: str = "STANCE"     # the posture he was in before it
    lying: bool = False       # a get-up: he lies in the first attitude read

    @property
    def n(self) -> int:
        return len(self.meas)

    @property
    def held_out(self) -> bool:
        return part_of(self.boot, self.run) == "held out"

    @property
    def plan(self) -> np.ndarray:
        """(n, 2) where the planner has him, rigid and at once, as TELEMETRY would read it: a play's by the board's
        reference (its keys carry the predictor's reading, engine/predict.h); a walk's by the last key (the attitude of the
        feet alone, so what the sensor reads level is added)."""
        if self.play:
            return self.ref
        ticks, keys = [k for _, k, _ in self.keys], [m for _, _, m in self.keys]
        last = np.searchsorted(ticks, np.arange(self.k0, self.k0 + self.n), side="right") - 1
        m = BodyModel()
        return np.array([(np.nan, np.nan) if i < 0 else (keys[i].pitch / A16 + m.imu_pitch_deg, keys[i].roll / A16 + m.imu_roll_deg)
                         for i in last]).reshape(-1, 2)

    @property
    def play(self) -> bool:
        return self.what.startswith("trick")

    @cached_property
    def joints(self) -> tuple[np.ndarray, np.ndarray]:
        """What the board sends its servos, by the board's own code given the keys and the recorded corrections
        (kernel/host/core/board_loop.h): the 11 driven joints (degrees) he has before the first tick, and (n, 11) at
        each tick."""
        b = Board(self.start, None)
        b.send((at, k - self.k0, m) for at, k, m in self.keys)
        return b.joints(np.round(self.corr[:, ::-1] * A16))

    def balanced(self) -> tuple[np.ndarray, np.ndarray]:
        """The walk walked again with the balance in the loop: his keys as they were sent, the board's own code correcting
        what the dynamics' sensor reads, not what Kilo's read. (n, 2) the reading (NaN once he fell) and (n, 2) the
        board's corrections, pitch and roll."""
        b = Board(self.start)
        b.send((at, k - self.k0, m) for at, k, m in self.keys)
        start = dict(zip(D.JOINTS, self.joints[0]))
        p = D.simulate([(start, self.n, 0)], start=start, t_end=self.n * P.TICK_MS / 1000, board=b)
        read = np.full((self.n, 2), np.nan)
        said = np.column_stack([-p.nose_up, p.roll])[:self.n]
        read[:len(said)] = said
        if p.fell is not None:
            read[int(p.fell * 1000 / P.TICK_MS):] = np.nan
        corr = np.array([r["corr"] for r in b.log[:self.n]], float)[:, ::-1] / A16
        return read, np.pad(corr, ((0, self.n - len(corr)), (0, 0)))

    @property
    def lay(self) -> tuple[float, float] | None:
        """A get-up's: the attitude he lay in, as first read."""
        read = self.meas[np.isfinite(self.meas[:, 0])]
        return tuple(read[0]) if self.lying and len(read) else None

    def to_json(self) -> dict:
        return {"name": self.name, "boot": self.boot, "run": self.run, "what": self.what, "k0": self.k0, "start": self.start, "lying": self.lying,
                # the POSE's fields: tick, flags, support, leg[8], head[3], pitch, roll
                "keys": [[k - self.k0, m.flags, m.support, *m.leg, *m.head, m.pitch, m.roll]
                         for _, k, m in self.keys],
                "sent_s": [None if math.isnan(at) else at for at, _, _ in self.keys],
                # TELEMETRY's own units (1/16 deg), so the file is small and exact; null: no reading
                "meas16": [[None if not np.isfinite(v) else int(round(v * A16)) for v in r] for r in self.meas],
                "corr16": np.round(self.corr * A16).astype(int).tolist(),
                **({"ref16": [[None if not np.isfinite(v) else int(round(v * A16)) for v in r] for r in self.ref]} if self.play else {})}

    @classmethod
    def from_json(cls, d: dict) -> "Segment":
        k0 = int(d["k0"])
        sent = d.get("sent_s") or [None] * len(d["keys"])
        keys = [(math.nan if at is None else at, k0 + r[0], P.Pose(tick=(k0 + r[0]) & 0xFFFF, flags=r[1], support=r[2], leg=r[3:11], head=r[11:14],
                                                     pitch=r[14], roll=r[15])) for r, at in zip(d["keys"], sent)]
        meas = np.array([[np.nan if v is None else v / A16 for v in r] for r in d["meas16"]], float).reshape(-1, 2)
        ref = np.array([[np.nan if v is None else v / A16 for v in r] for r in d["ref16"]], float).reshape(-1, 2) if "ref16" in d else None
        return cls(d["name"], int(d["boot"]), int(d["run"]), d["what"], k0, keys, meas,
                   np.array(d["corr16"], float).reshape(-1, 2) / A16, ref=ref, start=d.get("start", "STANCE"), lying=d.get("lying", False))


def segments_of(boot: int, s: flight.Stream, min_ticks: int = 50, tricks: bool = False) -> list[Segment]:
    """The streamed runs of a boot as segments (kernel/mind/learn/segment.h): the walks and the self-measurement (four
    feet a tick); with tricks, every play too (a POSE per keyframe, every leg as joint angles)."""
    so, out = core.lib(), []
    asks = [(f"b{boot} {r.kind} {r.id}", r.id, so.kl_segment_of, (r.id, tricks)) for r in s.runs]
    if tricks:  # the small moves, which have no run
        asks += [(f"b{boot} move at {s.uptime_s(p['play_us']):.0f} s", 0, so.kl_segment_of_play, (p["play_us"],)) for p in s.rec.plays() if not p["run"]]
    for name, run, call, which in asks:
        o = core.struct("kl_segment")()
        h = call(s.rec._h, *which, min_ticks, C.byref(o))
        if not h:
            continue
        keys, ticks, steps = (np.zeros(n, recording._dtype(t)) for t, n in (
            ("kcd_key", o.n_keys), ("kl_segment_tick", o.n_ticks), ("kl_segment_step", o.n_steps)))
        so.kl_segment_read(h, keys.ctypes.data, ticks.ctypes.data, steps.ctypes.data)
        so.kl_segment_free(h)
        poses = [(k["at_s"], k["tick"], P.Pose(**{f: v for f, v in k.items() if f != "at_s"} | {"tick": k["tick"] & 0xFFFF})) for k in recording._dicts(keys)]
        out.append(Segment(name, boot, run, o.what.decode(), o.k0, poses,
                           np.column_stack([ticks["pitch"], ticks["roll"]]), np.column_stack([ticks["corr_pitch"], ticks["corr_roll"]]),
                           [(x["at"], x["experiment"], x["phase"]) for x in recording._dicts(steps)],
                           np.column_stack([ticks["ref_pitch"], ticks["ref_roll"]]), P.Posture(o.start).name, bool(o.lying)))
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
        for boot, s in flight.boots(rec):
            out += segments_of(boot, s, tricks=tricks)
    return [s for s in out if part_of(s.boot, s.run) != "neither"]


def save_segments(segs: list[Segment], path) -> Path:
    path = Path(path)
    path.write_text(json.dumps({"format": "kilo-model-segments", "segments": [s.to_json() for s in segs]}))
    return path


# ---- the replay -----------------------------------------------------------------------------------------
def replay(seg: Segment, model: BodyModel) -> np.ndarray:
    """(n, 2) the predicted reading (pitch, roll) for every tick of the segment; NaN once he has fallen. It
    starts at rest in the posture the board last held before it (kernel/mind/learn/segment.h)."""
    return Evaluator([seg], 1).predict(model)[0]


def _at(a: np.ndarray) -> int:
    return a.ctypes.data


PLAY_MOST_DEG = 360.0  # a play's readings all count: he sits, stands on his hind feet and lies in them


def score(seg: Segment, pred: np.ndarray) -> dict:
    """The rms of read less predicted over the ticks that count, its mean (bias), the rms about that (shape), how far he
    rocked about his own mean (swing) and the share of that the prediction tells (told)."""
    return score_of(seg.meas, pred, PLAY_MOST_DEG if seg.play else P.LOOP_FIT_TILT_MAX_DEG)


def score_of(read: np.ndarray, pred: np.ndarray, most_deg: float = PLAY_MOST_DEG) -> dict:
    o, read, pred = core.struct("kcd_score_says")(), np.ascontiguousarray(read, float), np.ascontiguousarray(pred, float)
    core.lib().kcd_score(_at(read), _at(pred), len(read), most_deg, C.byref(o))
    return core.as_dict(o) if o.n else {"n": 0}


def total(scores: list[dict]) -> dict:
    """Over every tick of several segments' scores: the rms (both axes: ``rms``), the mean and the rms about that."""
    Says, o = core.struct("kcd_score_says"), core.struct("kcd_score_says")()
    core.lib().kcd_total((Says * (len(scores) + 1))(*(Says(**s) for s in scores)), len(scores), C.byref(o))
    if not o.n:
        return {"n": 0}
    return {**core.as_dict(o), "rms": math.sqrt((o.rms_pitch ** 2 + o.rms_roll ** 2) / 2)}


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


def tried(model: BodyModel, name: str) -> list[float]:
    """The values the recordings score a number with, the model's own the middle one (learn.h kcd_tried)."""
    return [core.lib().kcd_tried(model._p, _PLACE[name], i) for i in range(len(core.struct("kl_tried")().at))]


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
            lay = core.doubles(s.lay) if s.lay else None
            self._so.kcd_runs_add(self._h, s.boot, core.doubles(start), lay, _at(sent), _at(read), s.n)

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
def by_move(segs: list[Segment], preds: dict[str, list[np.ndarray]]) -> list[dict]:
    """A row a move and the posture it began in: its runs, and per named prediction ``total`` of them (n 0: nothing read)."""
    rows: dict[tuple[str, str], list[int]] = defaultdict(list)
    for i, s in enumerate(segs):
        rows[s.what.removeprefix("trick:"), s.start].append(i)
    return [{"move": what, "from": start.lower(), "play": segs[at[0]].play, "runs": len(at),
             "scores": {n: total([score(segs[i], p[i]) for i in at]) for n, p in preds.items()}}
            for (what, start), at in sorted(rows.items(), key=lambda kv: (segs[kv[1][0]].play, kv[0]))]


def steadiness(segs: list[Segment], procs: int = 0) -> list[dict]:
    """How well his walking is foreseen and kept, a row a gait (the scores of plans/steady-kilo.md). ``predicted``: read
    less the dynamics given the corrections he made; ``balanced``: less the dynamics with the balance in the loop;
    ``off_plan``: less what the plan has of him, which is how steadily he walks. Each a ``total``, whose told_* is the share
    of his rocking it tells. ``corrected``: the board's correction (pitch, roll), its rms about its mean over a run, his
    and the loop's: of two that are alike the loop answers as he does."""
    segs = [s for s in segs if not s.play and s.what != "measure"]
    predicted = Evaluator(segs, procs).predict(BodyModel())
    with ProcessPoolExecutor(procs or max(1, min(8, (os.cpu_count() or 2) // 2)), get_context("spawn")) as pool:
        loops = list(pool.map(Segment.balanced, segs))
    at = defaultdict(list)
    for i, s in enumerate(segs):
        at[s.what].append(i)

    def effort(runs: list[np.ndarray]) -> tuple[float, float]:
        t = total([score_of(c, np.zeros_like(c)) for c in runs])
        return t["swing_pitch"], t["swing_roll"]
    return [{"gait": gait, "runs": len(ii), "boots": sorted({segs[i].boot for i in ii}),
             "predicted": total([score(segs[i], predicted[i]) for i in ii]),
             "balanced": total([score(segs[i], loops[i][0]) for i in ii]),
             "off_plan": total([score(segs[i], segs[i].plan) for i in ii]),
             "corrected": {"his": effort([segs[i].corr for i in ii]), "loop": effort([loops[i][1] for i in ii])}}
            for gait, ii in sorted(at.items())]


def steady_table(rows: list[dict]) -> str:
    def cells(t: dict) -> str:
        return f"{t['rms_pitch']:.2f} / {t['rms_roll']:.2f}"

    def share(t: dict) -> str:
        return " / ".join("-" if math.isnan(v) else f"{100 * v:.0f}" for v in (t["told_pitch"], t["told_roll"]))
    L = ["degrees rms, pitch / roll; told: the % of his rocking about his own mean that the prediction tells (0: no more than that mean would)",
         "| gait | runs | he rocks | model off (told) | with the balance in the loop (told) | he is off the plan | board corrects: his | the loop's |",
         "|---" * 8 + "|"]
    for r in rows:
        p, b = r["predicted"], r["balanced"]
        if p["n"]:
            his, loop = (" / ".join(f"{v:.2f}" for v in r["corrected"][k]) for k in ("his", "loop"))
            L.append(f"| {r['gait']} | {r['runs']} | {p['swing_pitch']:.2f} / {p['swing_roll']:.2f} | {cells(p)} ({share(p)}) | {cells(b)} ({share(b)}) "
                     f"| {cells(r['off_plan'])} | {his} | {loop} |")
    return "\n".join(L)


def accuracy_file() -> Path:
    """How far the dynamics were from him, a move: ``kilo model score --keep`` writes it, over the boots it names."""
    from kilo.log import DEFAULT_DIR

    return Path(DEFAULT_DIR) / "model-accuracy.json"


def accuracy(rows: list[dict], name: str) -> list[dict]:
    """The prediction ``name`` of by_move()'s rows as it is kept: a row a move, degrees rms."""
    return [{"move": r["move"], "from": r["from"], "runs": r["runs"], "ticks": t["n"], "pitch": round(t["rms_pitch"], 2), "roll": round(t["rms_roll"], 2)}
            for r in rows if (t := r["scores"][name])["n"]]


def recorded(index: str) -> list[int]:
    """The boots of a folder's index (kilo.logs.index) that have a recording."""
    return [b["boot"] for b in json.loads(index).get("boots", []) if any(f.endswith(".krec") for f in b["files"])]


def keep_accuracy(boots: list[int], now: list[dict], path: Path) -> None:
    """``boots``: every one gone over, those without a move too: kilo.logs.refresh says which it lacks."""
    rows = ",\n  ".join(json.dumps(r) for r in now)
    path.write_text(f'{{"boots": {json.dumps(sorted(boots))},\n "moves": [\n  {rows}\n]}}\n')


def worse(now: list[dict], kept: list[dict]) -> list[dict]:
    """What the dynamics do worse than was kept, by more than [loops.readers] worse_*, over the same recordings: a row a move
    and axis. axis None: the move, its runs or its ticks are not those kept, so nothing says how good it is (off or kept
    None: it was not made, or not kept)."""
    def by(rows: list[dict]) -> dict[tuple[str, str, int, int], dict]:
        return {(r["move"], r["from"], r["runs"], r["ticks"]): r for r in rows}

    def row(k: tuple[str, str, int, int], axis: str | None, off: float | None, had: float | None, most: float | None) -> dict:
        return {"move": k[0], "from": k[1], "runs": k[2], "ticks": k[3], "axis": axis, "off": off, "kept": had, "most": most}

    was, are = by(kept), by(now)
    out = [row(k, None, are[k]["pitch"] if k in are else None, was[k]["pitch"] if k in was else None, None) for k in was.keys() ^ are.keys()]
    for k in was.keys() & are.keys():
        for axis in ("pitch", "roll"):
            most = was[k][axis] * (1 + P.LOOP_READERS_WORSE_SHARE) + P.LOOP_READERS_WORSE_DEG
            if are[k][axis] > most:
                out.append(row(k, axis, are[k][axis], was[k][axis], round(most, 3)))
    return sorted(out, key=lambda r: (r["move"], r["from"], r["runs"], r["ticks"], r["axis"] or ""))


def worse_line(r: dict) -> str:
    if r["axis"] is None:
        return f"{r['move']} from {r['from']}, {r['runs']} runs, {r['ticks']} ticks: {'kept and not made' if r['off'] is None else 'made and not kept'}"
    return f"{r['move']} from {r['from']}: {r['axis']} {r['off']:.2f} deg off, kept {r['kept']:.2f}, at most {r['most']:.2f}"


def moves_table(rows: list[dict]) -> str:
    names = list(rows[0]["scores"])
    L = ["| move | from | runs | ticks | " + " | ".join(f"{n}: pitch / roll (mean off)" for n in names) + " |", "|---" * (4 + len(names)) + "|"]
    for r in rows:
        cells = [f"{t['rms_pitch']:.2f} / {t['rms_roll']:.2f} ({t['bias_pitch']:+.2f} / {t['bias_roll']:+.2f})" if t["n"] else "-" for t in r["scores"].values()]
        L.append(f"| {r['move']} | {r['from']} | {r['runs']} | {max(t['n'] for t in r['scores'].values())} | " + " | ".join(cells) + " |")
    return "\n".join(L)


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
