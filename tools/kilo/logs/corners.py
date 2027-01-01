"""The corners of his own whole frames: what the stage `points` (kernel/mind/vision/points.h) finds in the RAW pictures of
a recording, by the mind's own code (kernel/host/core/core.h kc_frame_points: the frame through `half` and `points`).

    python -m kilo.logs corners FILE.krec ... [--set NAME=VALUE ...] [--json]

A recording holds one whole frame in [loops.sight] raw_every_s, so no two working pictures in a row: what can be said of
his own pictures is how many corners one holds, how they are spread over the grid's squares, and, of two frames with
nothing moving between them, how many corners of the first are found again in the second and how near, and how much a
pixel of the working picture differs between the two: its noise. Every square is asked (`cells_most` is set past
their number), as when he has no tracks yet.

The pictures come from the store outside the repository (kilo.private); nothing of them is written anywhere.
"""

from __future__ import annotations

import argparse
import ctypes as C
import json
import sys
from pathlib import Path
from statistics import median
from typing import Any

import numpy as np

from kilo import camera, core, private
from kilo.logs import events, flight
from kilo.logs.pictures import next_of
from kilo.protocol import kilo_protocol as P

ROOM = 1024           # more corners than the stage has memory for
WORKING = (320, 240)  # vision/working.h
AGAIN_PX = (1.5, 0.5)


def points(px: np.ndarray, seq: int, numbers: dict[str, float], gain: float = 0.0) -> dict[str, Any]:
    """The frame's corners: x, y (px of the working picture), score; what the stage said, the picture's brightness, and the
    bound a corner's score had in it. gain: the sensor's when it took the frame (0: not known)."""
    so = core.lib()
    px = np.ascontiguousarray(px, np.uint16)
    x, y, score = ((C.c_uint16 * ROOM)() for _ in range(3))
    say, level, least = C.c_int(), C.c_int(), C.c_double()
    working = np.zeros((WORKING[1], WORKING[0]), np.uint8)
    n = core.with_numbers({"model.points.cells_most": 1000, **numbers}, lambda names, values, k, why: so.kc_frame_points(
        names, values, k, why, px.ctypes.data_as(C.POINTER(C.c_uint16)), px.shape[1], px.shape[0], seq, C.c_double(gain), x, y, score, C.byref(say),
        C.byref(level), C.byref(least), working.ctypes.data_as(C.POINTER(C.c_uint8))))
    n = max(n, 0)
    return {"seq": seq, "say": P.TracksSay(say.value).name, "level": level.value, "least": least.value, "working": working,
            "at": np.array([[x[i] / 16, y[i] / 16] for i in range(n)], float).reshape(n, 2), "score": [score[i] / 16 for i in range(n)]}


class Stillness:
    """When nothing moved him or his head: the gyro's rates under `level` (deg/s) and no frame sent that moves a joint."""

    def __init__(self, s: flight.Stream, level: float) -> None:
        moved = (P.Pose.ID, P.SetHead.ID, P.SetPosture.ID)
        fr = s._frames()
        self.sent = np.array(sorted(f.t_us for f in fr if f.direction == "tx" and f.type in moved), np.int64)
        told = [(f.t_us, max(abs(f.msg.rate_pitch), abs(f.msg.rate_roll), abs(f.msg.rate_yaw))) for f in fr
                if f.direction == "rx" and f.type == P.Telemetry.ID and f.msg is not None]
        self.t = np.array([t for t, _ in told], np.int64)
        self.fast = np.array([r / 16 >= level for _, r in told], bool)  # (TELEMETRY: 1/16 deg/s)

    def between(self, a_us: int, b_us: int) -> bool:
        """From a little before the first picture to the second."""
        lo, hi = a_us - 500_000, b_us
        i, j = np.searchsorted(self.t, [lo, hi])
        k, m = np.searchsorted(self.sent, [lo, hi])
        return bool(j > i and not self.fast[i:j].any() and k == m)


def again(a: np.ndarray, b: np.ndarray) -> dict[str, Any]:
    """Of the corners of one picture, how many have one of the other within AGAIN_PX, and how far off the nearest is."""
    if not len(a) or not len(b):
        return {"of": int(len(a)), "within": [0, 0], "middle_px": None}
    d = np.sqrt(((a[:, None, :] - b[None, :, :]) ** 2).sum(-1)).min(1)
    near = d[d < AGAIN_PX[0]]
    return {"of": int(len(a)), "within": [int((d < r).sum()) for r in AGAIN_PX], "middle_px": round(float(np.median(near)), 3) if len(near) else None}


def measure(path: Path, numbers: dict[str, float], store: private.Store) -> dict[str, Any]:
    s = flight.load(path)
    boots = [b.boot for b in s.blocks]
    cell = int(numbers.get("model.points.cell_px", P.MODEL_POINTS_CELL_PX))
    squares = (WORKING[0] // cell) * (WORKING[1] // cell)
    still = Stillness(s, float(P.LOOP_STILL_LEVEL_DPS))
    frames, missing = [], 0
    when = {seq: t for t, seq in events.frames(s)}
    gains = sorted((e.seq, e.gain) for e in events.exposures(s) if e.gain)
    for p in events.pictures(s, P.WalkRecord.RAW):
        try:
            data = p.data(lambda sha: next_of(store, boots, sha))
        except (private.Missing, ValueError):
            missing += 1
            continue
        got = points(camera.unpack(data, p.width, p.height), p.seq, numbers, max(((q, g) for q, g in gains if q <= p.seq), default=(0, 0.0))[1])
        got["t_us"] = when.get(p.seq)
        frames.append(got)
    pairs = []
    for a, b in zip(frames, frames[1:]):
        if a["t_us"] is None or b["t_us"] is None or not still.between(a["t_us"], b["t_us"]):
            continue
        # each pixel of two pictures of one view differs by its noise twice over: the middle size of the difference says how much
        apart = np.abs(a["working"].astype(np.int16) - b["working"])
        pairs.append({"seq": [a["seq"], b["seq"]], "apart_s": round((b["t_us"] - a["t_us"]) / 1e6, 2), **again(a["at"], b["at"]),
                      "level": a["level"], "noise": round(float(np.sqrt((apart.astype(float) ** 2).mean() / 2)), 2)})
    return {"file": path.name, "squares": squares, "missing": missing,
            "frames": [{"seq": f["seq"], "say": f["say"], "level": f["level"], "least": round(f["least"], 2), "points": len(f["score"]),
                        "score_middle": round(median(f["score"]), 1) if f["score"] else None} for f in frames],
            "pairs": pairs}


def report_text(r: dict[str, Any]) -> str:
    fr = r["frames"]
    out = [f"{r['file']}: {len(fr)} whole frames" + (f"; {r['missing']} not whole, or not in the store" if r["missing"] else "")]
    if not fr:
        return out[0]
    n = sorted(f["points"] for f in fr)
    says = {k: sum(f["say"] == k for f in fr) for k in sorted({f["say"] for f in fr})}
    out.append(f"  corners   {n[0]} to {n[-1]} a frame, the middle one {n[len(n) // 2]}, of {r['squares']} squares (those under his face have "
               f"none); said: " + ", ".join(f"{k} {v}" for k, v in says.items()))
    out.append(f"  brightness {min(f['level'] for f in fr)} to {max(f['level'] for f in fr)} of 255; a corner's score, the middle one of a frame: "
               f"{min(f['score_middle'] or 0 for f in fr)} to {max(f['score_middle'] or 0 for f in fr)} (the bound, each picture's own: "
               f"{min(f['least'] for f in fr):.1f} to {max(f['least'] for f in fr):.1f}; {P.MODEL_POINTS_CORNER_MIN:g} in a picture of full spread)")
    ps = [p for p in r["pairs"] if p["of"]]
    if not ps:
        out.append("  found again: no two frames with nothing moving between them")
        return "\n".join(out)
    for k, px in enumerate(AGAIN_PX):
        share = sorted(100 * p["within"][k] / p["of"] for p in ps)
        out.append(f"  found again within {px} px, {len(ps)} pairs of frames {median(p['apart_s'] for p in ps):.0f} s apart with him still: "
                   f"{share[0]:.0f} to {share[-1]:.0f} % of a frame's corners, the middle pair {share[len(share) // 2]:.0f} %")
    noise = sorted(p["noise"] for p in r["pairs"])
    out.append(f"  noise     a pixel of the working picture differs between two such frames by {noise[0]:.1f} to {noise[-1]:.1f} grey levels rms a frame, "
               f"the middle pair {noise[len(noise) // 2]:.1f} (the light may have changed too)")
    mids = sorted(p["middle_px"] for p in ps if p["middle_px"] is not None)
    if mids:
        out.append(f"  ... those found again lie {mids[len(mids) // 2]:.2f} px apart (the middle pair's middle corner)")
    return "\n".join(out)


def main(args: argparse.Namespace) -> int:
    try:
        numbers = core.set_of(args.set or [])
        store = private.Store()
        rs = [measure(Path(f), numbers, store) for f in args.file]
    except (OSError, ValueError) as e:
        print(f"corners: {e}", file=sys.stderr)
        return 1
    print(json.dumps(rs, indent=1) if args.json else "\n".join(report_text(r) for r in rs))
    return 0
