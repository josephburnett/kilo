"""checks: a trick on the rigid, quasi-static model, sampled all the way (kernel/mind/sim/rigid.h, through the
core library): the centre of mass inside what carries him, nothing on the floor but the feet, the knees, the
tail and the bottom, no topple past DROP_MAX_MM (a rock onto another foot, not a fall), and the head clear of
the front legs. What a move does with the servos' lag, the legs' give and momentum is the dynamics'
(kilo.tricks.dynamics).
"""

from __future__ import annotations

import ctypes as C
from dataclasses import dataclass

from kilo import core
from kilo.engine import SERVOS
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_protocol as P

from .model import CANONICAL, Trick

BASES = ("sit", "stand")
DROP_MAX_MM = P.LOOP_CHANGE_DROP_MAX_MM  # the largest single topple: a rock onto another foot, not a fall
HEAD_CLEAR_MM = P.LOOP_REAR_UP_HEAD_CLEAR_MM  # the least gap between the head and a front leg (knee servo, lower leg, foot)
FEET = frozenset(("lf_foot", "rf_foot", "rb_foot", "lb_foot"))
ALLOWED = FEET | {"lf_knee", "rf_knee", "rb_knee", "lb_knee", "tail", "haunch_l", "haunch_r"}  # what he may rest on


def base_angles(base: str) -> tuple:
    """The posture as the body holds it (spec [[postures]]), 16 slots, None on the never-driven 3-7."""
    out: list = [None] * 16
    for j, a in zip(CANONICAL, P.POSTURE_ANGLES[base]):
        out[j] = float(a)
    return tuple(out)


@dataclass(frozen=True)
class Check:
    margin: float        # mm, the least of the centre of mass inside the support (>= 0: at rest)
    roll: float          # deg, the largest |roll|
    pitch: tuple         # deg (lo, hi), nose up +
    drop: float          # mm, the largest single topple
    contacts: frozenset  # everything that touched the floor
    head: float          # mm, the least gap between the head and a front leg, either way the pan turns

    def problems(self) -> list[str]:
        out = []
        if self.head < HEAD_CLEAR_MM:
            out.append(f"the head within {self.head:.1f} mm of a front leg (< {HEAD_CLEAR_MM:g})")
        bad = sorted(self.contacts - ALLOWED)
        if bad:
            out.append(f"rests on {bad}")
        if self.margin < 0:
            out.append(f"the centre of mass {-self.margin:.1f} mm outside the support")
        if self.drop > DROP_MAX_MM:
            out.append(f"topples {self.drop:.1f} mm at once (> {DROP_MAX_MM:g})")
        return out


def along(poses, servos: str = "calibrated", body: BodyModel | None = None) -> Check:
    """The rigid model from rest in the first pose straight through the others (eleven angles each, canonical
    order)."""
    o = core.struct("kcd_rigid_says")()
    core.lib().kcd_rigid((body or BodyModel())._p, SERVOS[servos], core.doubles(a for p in poses for a in p),
                         len(poses), C.byref(o))
    return Check(o.margin, o.roll_max, (o.pitch_lo, o.pitch_hi), o.drop, frozenset(core.points_in(o.contacts)),
                 o.head_mm)


def check(t: Trick, base: str, servos: str = "calibrated", body: BodyModel | None = None) -> Check:
    """The rigid model along the trick, from its base at rest."""
    poses = [[float(a) for a in P.POSTURE_ANGLES[base]]]
    for f in t.frames:
        poses.append([was if f.angles[j] is None else float(f.angles[j]) for j, was in zip(CANONICAL, poses[-1])])
    return along(poses, servos, body)
