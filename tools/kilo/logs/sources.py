"""What his sources say of each other, boot by boot: how late, how noisy and how far off each is ([sources] in
protocol/model.toml), what the checks of one against another leave over, and where two disagree.

    python -m kilo.logs sources [FILE.krec | DIR ...] [--json]     (default: every boot in data/)

Per recording:
  lag        two sources that say the same thing, put together (kernel/mind/learn/lag.h): how much later one says it, the
             scale between them, what one adds by itself, what is left (its noise)
  quiet      a source by itself while nothing moves him: its middle and its noise
  gravity    the accelerometer against the board's attitude while he is still, by which way up he is: what the board's test
             of its attitude after a start has to go by (body/src/core/attitude.h gravity_agrees), and how long gravity is
             with the model's zeros of the accelerometer ([sources.gyro] accel_offset_counts) taken off: alike in every
             posture when they are right. Over several recordings the zeros are worked out again
  residuals  what the checks (kernel/mind/cross/checks.h) leave: made again from the readings by the same code, so a
             recording from before he recorded them has them too; and of the board's clock how late its readings are read
  disagree   the residuals further off than [loops.cross] disagree_* allows, each with its time

`python -m kilo.logs refresh` holds the lags over all boots to the model's (learn).
"""

from __future__ import annotations

import argparse
import ctypes as C
import json
import math
import re
import sys
from pathlib import Path
from statistics import median
from typing import Any

import numpy as np

from kilo import core, private
from kilo.core import recording
from kilo.logs import flight, stages
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

R = P.WalkRecord
DATA = Path(__file__).resolve().parents[3] / "data"
JOINT = ("pan", "tilt", "tail", *(f"{leg} {j}" for j in ("shoulder", "knee") for leg in ("LF", "RF", "RB", "LB")))


def _asked(call: Any, name: str, rec: recording.Recording) -> list[dict[str, Any]]:
    rows = (core.struct(name) * 16)()
    n = call(rec._h, rows, len(rows))
    return [{k: None if isinstance(v, float) and math.isnan(v) else v for k, v in core.as_dict(x).items()} for x in rows[:n]]


def lags(rec: recording.Recording) -> list[dict[str, Any]]:
    """Each pair of sources the recording has something of (kernel/host/core/cross.h kl_lag; None: not known)."""
    return [x for x in _asked(core.lib().kl_lags, "kl_lag", rec) if x["n"]]


def quiets(rec: recording.Recording) -> list[dict[str, Any]]:
    return [x for x in _asked(core.lib().kl_quiets, "kl_quiet", rec) if x["n"]]


def gravities(rec: recording.Recording) -> list[dict[str, Any]]:
    """Per posture (kernel/host/core/cross.h kl_gravity)."""
    return [{**x, "accel": list(x["accel"])} for x in _asked(core.lib().kl_gravities, "kl_gravity", rec)]


def zeros(rows: list[dict[str, Any]]) -> tuple[list[float], float, float] | None:
    """The accelerometer's zeros (counts), a g by it and what is left (g): the sphere its middles in every posture of every
    boot lie on. None: too few ways up to tell."""
    p = np.array([x["accel"] for x in rows])
    if len(p) < 8:
        return None
    w = np.sqrt(np.minimum([x["n"] for x in rows], 20))
    m = np.c_[2 * p, np.ones(len(p))]
    at, _, rank, _ = np.linalg.lstsq(m * w[:, None], (p**2).sum(1) * w, rcond=None)
    if rank < 4:
        return None
    r = math.sqrt(at[3] + at[:3] @ at[:3])
    return (at[:3] * kilo_spec.load()["sources"]["gyro"]["counts_per_g"]).tolist(), r, float(np.sqrt(np.average((np.linalg.norm(p - at[:3], axis=1) - r)**2, weights=w**2)))


def limits() -> dict[str, float]:
    """From how much on a residual is a disagreement (here, and the board's against its own code: kilo.logs.board)."""
    return {"tilt_deg": P.LOOP_CROSS_DISAGREE_TILT_DEG, "gravity_deg": P.LOOP_CROSS_DISAGREE_GRAVITY_DEG,
            "joint_deg": P.LOOP_CROSS_DISAGREE_JOINT_DEG, "roll_deg": P.LOOP_CROSS_DISAGREE_ROLL_DEG, "tracks_px": P.LOOP_CROSS_DISAGREE_TRACKS_PX,
            "late_ms": P.LOOP_CROSS_DISAGREE_LATE_MS}


def residuals(rec: recording.Recording) -> dict[str, Any]:
    """What the checks leave over the recording: per residual its count, middle, spread (robust) and worst; the
    disagreements; the board's clock."""
    lim = limits()
    seen: dict[str, list[tuple[float, float]]] = {}
    apart: list[dict[str, Any]] = []
    clock = {"readings": 0, "together": 0, "late_sum_us": 0, "late_max_us": 0, "unlike": 0}
    said: P.Telemetry | None = None
    first = None

    def add(name: str, t: float, v: float, limit: float, unit: str = "deg", **more: Any) -> None:
        seen.setdefault(name, []).append((t, v))
        if abs(v) > limit:
            apart.append({"t_s": round(t, 2), "what": name, "off": round(v, 2), "unit": unit, **more})

    def tracks_off(r: Any, t: float) -> None:
        """The tracks against the picture's own motion (px of the reduced picture) and against the camera's turn (px of the
        working one)."""
        if r.flags & P.TracksFlags.MOTION:
            add("tracks x", t, r.x / 256, lim["tracks_px"], "px")
            add("tracks y", t, r.y / 256, lim["tracks_px"], "px")
            add("tracks roll", t, r.roll / 256, lim["roll_deg"])
        if r.flags & P.TracksFlags.TURN:
            add("tracks off the turn x", t, r.turn_x / 256, math.inf, "px")
            add("tracks off the turn y", t, r.turn_y / 256, math.inf, "px")

    for kind, t_us, p, _, made in stages.replay(stages.records(rec)):
        if kind == R.RX and p[0] == P.Telemetry.ID and len(p) == 2 + P.Telemetry.MAX_LEN:
            said = P.Telemetry.unpack(p[2:])
        if kind == R.TRACKS_RESIDUAL and not (made and R.TRACKS_RESIDUAL in made):
            tracks_off(P.RecTracksResidual.unpack(p), t_us / 1e6)
        if not made:
            continue
        t = t_us / 1e6
        if R.BOARD_CLOCK in made:
            b = P.RecBoardClock.unpack(made[R.BOARD_CLOCK])
            if first is None:  # (its first second: the readings of the start, that waited for the loop to begin)
                first = t
            else:
                clock["readings"] += b.readings
                clock["together"] += b.together
                clock["late_sum_us"] += b.late_mean_us * b.readings
                clock["late_max_us"] = max(clock["late_max_us"], b.late_max_us)
                add("board late", t, b.late_max_us / 1000, lim["late_ms"], "ms")
        if R.TILT_RESIDUAL in made:
            r = P.RecTiltResidual.unpack(made[R.TILT_RESIDUAL])
            clock["unlike"] += bool(r.flags & P.TiltFlags.UNLIKE)
            if r.flags & P.TiltFlags.GYRO:
                add("tilt pitch", t, r.pitch / 256, lim["tilt_deg"])
                add("tilt roll", t, r.roll / 256, lim["tilt_deg"])
            if r.flags & P.TiltFlags.GRAVITY:
                add("gravity pitch", t, r.gravity_pitch / 256, lim["gravity_deg"])
                add("gravity roll", t, r.gravity_roll / 256, lim["gravity_deg"])
        if R.JOINTS_RESIDUAL in made and said is not None:
            j = P.RecJointsResidual.unpack(made[R.JOINTS_RESIDUAL])
            own = said.tick == j.tick and not (said.corr_pitch or said.corr_roll or said.limited)
            for k, off in enumerate(j.off):
                if off != -32768:  # (its balance and its limits: what the board itself says it added)
                    add("joints" if own else "joints with the board's correction", t, off / 16, lim["joint_deg"] if own else math.inf,
                        joint=JOINT[k])
        if R.TRACKS_RESIDUAL in made:  # (made again where the recording has the pictures; else as he recorded it, below)
            tracks_off(P.RecTracksResidual.unpack(made[R.TRACKS_RESIDUAL]), t)
        if R.SIGHT_RESIDUAL in made:
            s = P.RecSightResidual.unpack(made[R.SIGHT_RESIDUAL])
            add("picture roll", t, s.roll / 256, lim["roll_deg"])
            if s.flags & P.SightFlags.SCALE:
                add("picture x", t, s.x / 256, math.inf, "px")
                add("picture y", t, s.y / 256, math.inf, "px")
    out = {}
    for name, tv in seen.items():
        v = np.array([x for _, x in tv])
        w = int(np.abs(v).argmax())
        mid = float(np.median(v))
        out[name] = {"n": len(v), "middle": mid, "spread": 1.4826 * float(np.median(np.abs(v - mid))),
                     "worst": float(v[w]), "worst_at_s": tv[w][0]}
    n = clock["readings"]
    return {"residuals": out, "disagree": apart,
            "clock": {"readings": n, "together": clock["together"], "late_mean_ms": clock["late_sum_us"] / n / 1000 if n else None,
                      "late_max_ms": clock["late_max_us"] / 1000, "rates_unlike": clock["unlike"]}}


def measure(path: Path) -> dict[str, Any]:
    rec = private.load(path)[0].rec  # (with its pictures, where they are kept: how they moved can then be worked out for a recording that does not say)
    return {"file": path.name, "lags": lags(rec), "quiet": quiets(rec), "gravity": gravities(rec), **residuals(rec)}


def boots(folder: Path) -> list[Path]:
    """Each boot's whole recording, in the boots' order."""
    found = [(int(m[1]), p) for p in folder.glob("rec-card-b*.krec") if (m := re.fullmatch(r"rec-card-b(\d+)", p.stem))]
    return [p for _, p in sorted(found)]


def told(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """SOURCE_LAGS of a boot, a stage of [learning] (kilo.logs.learning): each source whose lag the boot shows, the middle of
    its pairs. (Without the pictures: what the repository says of itself is the same on every machine.)"""
    of: dict[str, list[float]] = {}
    for x in lags(s.rec):
        if x["lag_ms"] is not None and x["told_ms"] is not None:
            of.setdefault(x["source"], []).append(x["lag_ms"])
    return [{"source": k, "lag_ms": median(v), "pairs": len(v)} for k, v in of.items()]


def usable(source: str, lag_ms: float) -> str:
    """Why the stages cannot go by this lag of a source ("": they can). A picture ahead of the gyro would be held against
    readings that have not come when it is worked on: the estimator's worker waits for the body up to the picture's own stamp
    and no further (kernel/mind/map/worker.cpp), so it covers no lead at all."""
    if source == "camera" and lag_ms < 0:
        return ("not usable: a picture ahead of the gyro is held against readings that come after it, and the estimator's worker "
                "waits for the body only up to the picture's stamp; a lead is a fault of the model or of the stamp, to be found, not a number to set")
    return ""


def learn(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] lag_learn: each source's lag, the middle over the boots, against the model's ([sources], kept by hand); a lag
    the stages cannot use is told as that and not asked for. The head's is no source's: how much later than the model's servos
    it follows its keys ([model.head] late_ms, which the refresh writes), from the pictures only the head turned, less the
    camera's own lag."""
    from kilo.logs import learning

    by: dict[str, dict[str, float]] = {}
    for boot, rows in sorted(kept.of("SOURCE_LAGS").items()):
        for r in rows:
            by.setdefault(r["source"], {})[str(boot)] = r["lag_ms"]
    spec = kilo_spec.load(learned)
    out, held = [], []
    for source, v in sorted(by.items()):
        mid = median(v.values())
        spread = 1.4826 * median(abs(x - mid) for x in v.values())
        tol = max(P.LOOP_CROSS_LAG_TOL_MS, spread)
        if source == "head":
            # (its pairs are held against the head as the model's servos alone have it follow, with the camera's lag in them)
            late, camera = float(spec["model"]["head"]["late_ms"]), float(spec["sources"]["camera"]["lag_ms"])
            now = {b: x - camera for b, x in v.items()}
            out.append(learning.Shows("model.head.late_ms", "lag_learn", sorted(map(int, v)), len(v), "boots in which pictures only the head turned show a lag", "ms",
                                      late, mid - camera, spread, now, tol, 0, boots_min=P.LOOP_CROSS_LAG_BOOTS_MIN,
                                      leaves=learning.leaves_middle(now.values(), late, median=True)))
            continue
        model_ms = float(spec["sources"][source]["lag_ms"])
        why = usable(source, mid)
        if why and abs(mid - model_ms) > tol and len(v) >= P.LOOP_CROSS_LAG_BOOTS_MIN:
            held.append(f"sources.{source}.lag_ms {model_ms:+.1f} ms in the spec, the recordings {mid:+.1f} ({len(v)} boots, sd {spread:.1f}): {why}")
            continue
        out.append(learning.Shows(f"sources.{source}.lag_ms", "lag_learn", sorted(map(int, v)), len(v), "boots that show a lag", "ms", model_ms, mid, spread, v,
                                  tol, sets=False, boots_min=P.LOOP_CROSS_LAG_BOOTS_MIN,
                                  leaves=learning.leaves_middle(v.values(), model_ms, median=True)))
    return learned, out, held


def _n(v: float | None, digits: int = 2, sign: bool = False) -> str:
    return "?" if v is None else f"{v:+.{digits}f}" if sign else f"{v:.{digits}f}"


def report_text(r: dict[str, Any], most: int = 12) -> str:
    out = [r["file"]]
    for x in r["lags"]:
        lag = f"{_n(x['lag_ms'], 1, True)} +- {_n(x['pm_ms'], 1)} ms ({x['parts']} parts)" if x["lag_ms"] is not None else "lag not told"
        out.append(f"  lag        {x['name']} behind {x['against']}: {lag}; {x['n']} comparisons, alike {_n(x['corr'], 3)}, scale "
                   f"{_n(x['scale'], 3)}, left {_n(x['noise'])} {x['unit']} of {_n(x['moved'], 1)}, worst {_n(x['worst'], 1, True)} at "
                   f"{_n(x['worst_at_s'], 1)} s")
    for x in r["quiet"]:
        out.append(f"  quiet      {x['name']}: {_n(x['middle'], 3)} {x['unit']}, noise {_n(x['noise'], 3)} ({x['n']} readings)")
    for x in r["gravity"]:
        out.append(f"  gravity    {x['lies'].lower().replace('_', ' ')}: {x['n']} samples, the attitude {x['off_deg']:.2f} deg off (99 in 100 "
                   f"under {x['off_p99_deg']:.2f}), {x['over']} past {limits()['gravity_deg']:g}; {x['g']:.3f} g long, {x['zeroed_g']:.3f} by the model's zeros")
    for name, x in r["residuals"].items():
        out.append(f"  residual   {name}: {x['n']}, middle {x['middle']:+.2f}, spread {x['spread']:.2f}, worst {x['worst']:+.2f} at {x['worst_at_s']:.1f} s")
    c = r["clock"]
    out.append(f"  clock      {c['readings']} readings, read {_n(c['late_mean_ms'])} ms late in the mean, {c['late_max_ms']:.1f} at most; "
               f"{c['together']} read in one go with the one before; {c['rates_unlike']} times the rates were not the raw sample's")
    for x in r["disagree"][:most]:
        out.append(f"  DISAGREE   {x['t_s']:.2f} s {x['what']}{' ' + x['joint'] if 'joint' in x else ''}: {x['off']:+.2f} {x['unit']}")
    if len(r["disagree"]) > most:
        out.append(f"  ... and {len(r['disagree']) - most} more (--json has all)")
    return "\n".join(out)


def main(args: argparse.Namespace) -> int:
    files: list[Path] = []
    for p in map(Path, args.files or [DATA]):
        files += boots(p) if p.is_dir() else [p]
    out = []
    try:
        for p in files:
            r = measure(p)
            out.append(r)
            if not args.json:
                print(report_text(r), flush=True)
    except (OSError, ValueError) as e:
        print(f"sources: {e}", file=sys.stderr)
        return 1
    if args.json:
        print(json.dumps(out, indent=1))
    elif (z := zeros([x for r in out for x in r["gravity"]])) is not None:
        print("the accelerometer's zeros, all together: " + ", ".join(f"{a} {v:+.0f}" for a, v in zip("xyz", z[0]))
              + f" counts; a g is {z[1]:.3f}, left {z[2]:.4f}")
    return 0
