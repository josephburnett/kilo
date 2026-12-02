"""The laptop's rigid check of a move the engine makes (mind/tests/test_engine_tricks.py).

Along every move, sampled every DEG_PER_SAMPLE degrees of the largest joint change, the rigid
quasi-static 3-D model (kilo.tricks.stance) rests on the feet, the tail, the bottom or the knees only,
with the centre of mass over its support, and never topples by more than DROP_MAX_MM at once (a rock
onto another foot); the head (the righting model's estimate, kilo.tricks.righting.Lying) stays
HEAD_CLEAR_MM from the front legs, with a positive pan turning the nose either way (not known). What
this cannot see: inertia, the legs' give, a foot sliding, and how little margin is left at a lift (it
passed the original pee, which tipped him over at every play): the mind's own predictor
(kernel/mind/engine/predict.h) is what refuses a move; this is a second look at the engine's moves on
the laptop's model, not a design tool.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Mapping

import numpy as np

from kilo.protocol import kilo_protocol as P

from . import legacy
from . import stance as T
from .model import CANONICAL, JOINT_NAMES, Trick
from .righting import Lying

BASES = ("sit", "stand")
POSTURE_DUR_TICKS = legacy.POSTURE_DUR_TICKS  # the body's own posture change (0.5 s)

# The bounds (rigid, quasi-static: see the module doc).
DROP_MAX_MM = 6.0   # the largest single topple: a rock onto another foot, not a fall
DEG_PER_SAMPLE = 2.0
REFINE = 8
HEAD_CLEAR_MM = 10.0  # the least gap between the head and a front leg (knee servo, lower leg, foot)


def base_angles(base: str) -> tuple:
    """The posture as the body holds it (spec [[postures]]), 16 slots, None on the never-driven 3-7."""
    out: list = [None] * 16
    for j, a in zip(CANONICAL, P.POSTURE_ANGLES[base]):
        out[j] = float(a)
    return tuple(out)


@dataclass(frozen=True)
class Check:
    margin: float      # mm, the least of the centre of mass inside the support (>= 0: at rest)
    roll: float        # deg, the largest |roll|
    pitch: tuple       # deg (lo, hi), nose up +
    drop: float        # mm, the largest single topple
    contacts: frozenset  # everything that touched the floor
    head: float = math.inf  # mm, the least gap between the head and a front leg, either way the pan turns
    head_where: str = ""

    def problems(self) -> list[str]:
        out = []
        if self.head < HEAD_CLEAR_MM:
            out.append(f"the head within {self.head:.1f} mm of a front leg ({self.head_where}; < {HEAD_CLEAR_MM:g})")
        bad = sorted(self.contacts - T.ALLOWED)
        if bad:
            out.append(f"rests on {bad}")
        if self.margin < 0:
            out.append(f"the centre of mass {-self.margin:.1f} mm outside the support")
        if self.drop > DROP_MAX_MM:
            out.append(f"topples {self.drop:.1f} mm at once (> {DROP_MAX_MM:g})")
        return out


def _joints(angles) -> dict:
    return {JOINT_NAMES[j]: float(angles[j]) for j in CANONICAL if angles[j] is not None}


# ---- the head against the front legs ------------------------------------------------------------
# The head as the righting model has it (kilo.tricks.righting.Lying: the neck 10 mm ahead of the
# front axles, 12 mm up; the head 45 mm long, 44 wide, the ears 45 mm up; ESTIMATES, never
# measured), as round parts in the head's frame (from the neck, at pan 0 and tilt 0): the skull a
# ball as wide as the head, the muzzle a rod as wide as the muzzle points reaching to the muzzle's
# end and down to the chin, each ear a thin rod. The front legs: the knee servo a ball
# (Lying.knee_r), the lower leg a rod as thick as the foot (foot_r_mm), in each leg's plane.
# A positive tilt lifts the nose (REST's -80 has the head down; the sniff's -50 looked right on
# Kilo). Which way a positive pan turns is NOT KNOWN: the gap is taken both ways.
_LY = Lying()


def _head_parts(ly: Lying = _LY) -> list[tuple[np.ndarray, np.ndarray, float]]:
    w, L, rm = ly.head_half_w, ly.head_len, 0.6 * ly.head_half_w
    parts = [((ly.ear_x, 0.0, 10.0), (ly.ear_x, 0.0, 10.0), w),
             ((18.0, 0.0, -4.0), (L - rm, 0.0, -4.0), rm)]
    parts += [((ly.ear_x, y, 30.0), (ly.ear_x, y, ly.ear_z), 3.0) for y in (0.8 * w, -0.8 * w)]
    return [(np.array(a), np.array(b), r) for a, b, r in parts]


_HEAD = _head_parts()
_HEAD_NAMES = ("skull", "muzzle", "left ear", "right ear")


def _seg_dist(p1, q1, p2, q2) -> float:
    """The least distance between the segments p1-q1 and p2-q2 (either may be a point)."""
    d1, d2, r = q1 - p1, q2 - p2, p1 - p2
    a, e, f = d1 @ d1, d2 @ d2, d2 @ r
    if a < 1e-9 and e < 1e-9:
        return float(np.linalg.norm(r))
    if a < 1e-9:
        s, t = 0.0, min(1.0, max(0.0, f / e))
    else:
        c = d1 @ r
        if e < 1e-9:
            s, t = min(1.0, max(0.0, -c / a)), 0.0
        else:
            b = d1 @ d2
            den = a * e - b * b
            s = min(1.0, max(0.0, (b * f - c * e) / den)) if den > 1e-9 else 0.0
            t = (b * s + f) / e
            if t < 0:
                s, t = min(1.0, max(0.0, -c / a)), 0.0
            elif t > 1:
                s, t = min(1.0, max(0.0, (b - c) / a)), 1.0
    return float(np.linalg.norm((p1 + d1 * s) - (p2 + d2 * t)))


def head_clearance(js: Mapping, g3: T.Geometry3, pan_sign: float, ly: Lying = _LY) -> tuple[float, str]:
    """(mm, where): the least gap between the head and the front legs at joints ``js``, with a
    positive pan turning the nose left (``pan_sign`` +1) or right (-1)."""
    a = math.radians(pan_sign * g3.joint(js, "head_pan"))
    b = math.radians(ly.tilt_sign * g3.joint(js, "head_tilt"))
    Rz = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])
    Ry = np.array([[math.cos(b), 0.0, -math.sin(b)], [0.0, 1.0, 0.0], [math.sin(b), 0.0, math.cos(b)]])
    Rh, neck = Rz @ Ry, np.array([ly.neck_x, 0.0, ly.neck_z])
    head = [(neck + Rh @ p, neck + Rh @ q, r) for p, q, r in _HEAD]
    best, where = math.inf, ""
    for leg in ("lf", "rf"):
        _, k, f = (np.array(p, float) for p in T._leg(g3, js, leg))
        for part, (p, q, rr) in (("knee", (k, k, ly.knee_r)), ("lower leg", (k, f, g3.g.body.foot_r_mm))):
            for name, (hp, hq, hr) in zip(_HEAD_NAMES, head):
                d = _seg_dist(p, q, hp, hq) - rr - hr
                if d < best:
                    best, where = d, f"{leg} {part} and the {name}"
    return best, where


def _head_gap(js: Mapping, g3: T.Geometry3) -> tuple[float, str]:
    out = []
    for s in (1.0, -1.0):
        d, where = head_clearance(js, g3, s)
        out.append((d, f"{where}, a positive pan turning {'left' if s > 0 else 'right'}"))
    return min(out)


def check(t: Trick, base: str, g3: T.Geometry3) -> Check:
    """The rigid quasi-static model along the trick, from its base at rest."""
    start = _joints(base_angles(base))
    cur = dict(start)
    r = T.rest(g3, start)
    R = r.R
    margin, roll, drop = r.margin, abs(r.roll), 0.0
    pitch = [r.pitch, r.pitch]
    contacts = set(r.contacts)
    head, head_where = _head_gap(start, g3)
    for f in t.frames:
        nxt = {**cur, **_joints(f.angles)}
        span = max(abs(T.applied(T.JOINT_IDS[k], nxt[k], g3.czp) - T.applied(T.JOINT_IDS[k], cur[k], g3.czp))
                   for k in nxt)
        n = max(2, math.ceil(span / DEG_PER_SAMPLE))
        for i in range(1, n + 1):
            R_before = R
            r = T.rest(g3, T.lerp(cur, nxt, i / n), R)
            d = max([0.0] + [x for _, _, x in r.topples])
            if d > DROP_MAX_MM:
                # A tilt that is only quick (the body turning steadily as a leg straightens) shows as
                # a long topple between two samples; a real topple stays as long however finely the
                # move is sampled. Look again between the two samples, REFINE times as finely.
                Rf, d = R_before, 0.0
                for k in range(1, REFINE + 1):
                    rf = T.rest(g3, T.lerp(cur, nxt, (i - 1 + k / REFINE) / n), Rf)
                    Rf = rf.R
                    d = max([d] + [x for _, _, x in rf.topples])
            R = r.R
            margin = min(margin, r.margin)
            roll = max(roll, abs(r.roll))
            pitch = [min(pitch[0], r.pitch), max(pitch[1], r.pitch)]
            drop = max(drop, d)
            contacts |= set(r.contacts)
            h = _head_gap(T.lerp(cur, nxt, i / n), g3)
            if h[0] < head:
                head, head_where = h
        cur = nxt
    return Check(margin, roll, tuple(pitch), drop, frozenset(contacts), head, head_where)
