"""The body model: Kilo's geometry and masses, in one place: the mind's own (kernel/mind/planner/model.h
BodyModel), read through the core library (kilo.core). Its fields, their defaults and every calculation on
them are that code's; there is no second model here.

``BodyModel()`` is the one model as built (protocol/model.toml [model] and the LEG_* params; in the tests the
frozen one). ``dataclasses.replace(m, com_dx_mm=1.0)`` is the model changed for a study. The laptop computes
in double with the same source; ``on_the_pi()`` is the struct in the Pi's float, which the engine's calls take
(kilo.engine).

Frames and conventions:

- Body frame: origin midway between the four shoulder axles, x forward,
  y LEFT, z UP, millimetres. Legs in the protocol order LF RF RB LB.
- A foot is given as a POSE key in foot mode gives it (protocol/wire.toml): ``x`` fore-aft
  from under its shoulder (+ forward) and ``z`` its depth below the
  shoulder (the leg's length, the body height at that leg), to the centre
  of the foot disc; the ground is ``foot_r_mm`` lower.
- Attitude as TELEMETRY reports it: pitch nose DOWN positive, roll RIGHT
  side up positive. The rotation from body to
  world is R = Ry(pitch) Rx(-roll): a nose-down pitch lowers the front, a
  positive roll lowers the left side and raises the right.
- The leg is planar (two servos, shoulder and knee): theta1 is the upper
  link's angle from straight down (+ = foot forward), theta2 the knee bend
  relative to it; the front knees point back (sigma +1), the back knees
  forward (sigma -1), as in body/src/core/ik.h.
"""

from __future__ import annotations

import ctypes as C
import functools
from dataclasses import field, make_dataclass, replace

from kilo import core
from kilo.protocol import kilo_protocol as P

LF, RF, RB, LB = 0, 1, 2, 3
LEGS = (LF, RF, RB, LB)
LEG_NAMES = ("LF", "RF", "RB", "LB")
FRONT = (True, True, False, False)
LEFT = (True, False, False, True)
GAITS = ("walk", "trot", "crawl")  # the order of the model's numbers by gait (kernel/mind/engine/gait.h)
BY_GAIT = ("ground_frac", "steer_frac", "turn_frac", "yaw_dps", "turn_yaw_dps")

_Exact = core.struct("BodyModel", exact=True)
_Pi = core.struct("BodyModel")


def _defaults() -> _Exact:
    b = _Exact()
    core.lib().kcd_body_init(C.byref(b))
    return b


def _value(name: str, v):
    """A member's value as the dataclasses have it: a struct in it as a dataclass of its own, an array a tuple."""
    if isinstance(v, C.Structure):
        t = type(v)
        if t not in _KINDS:
            _KINDS[t] = _data(t.__name__.rpartition(":")[2], v)
        return _KINDS[t](*(_value(k, getattr(v, k)) for k, _ in t._fields_))
    if isinstance(v, C.Array):
        return tuple(zip(GAITS, v)) if name in BY_GAIT else tuple(_value("", x) for x in v)
    return v


def _data(name: str, b: C.Structure) -> type:
    """The struct ``b`` as a frozen dataclass, its values the defaults."""
    values = [(k, _value(k, getattr(b, k))) for k, _ in b._fields_]
    return make_dataclass(name, [(k, type(v), field(default=v)) for k, v in values], frozen=True)


def _fill(b: C.Structure, v) -> C.Structure:
    """The dataclass's values into the struct."""
    for k, t in b._fields_:
        x = getattr(v, k)
        if issubclass(t, C.Structure):
            _fill(getattr(b, k), x)
        else:
            setattr(b, k, tuple(n for _, n in x) if k in BY_GAIT else x)
    return b


_KINDS: dict[type, type] = {}
_Fields = _data("_Fields", _defaults())
Mass = _KINDS[core.struct("Mass", exact=True)]  # grams at x, y, z (body frame, mm)


def _d4(v) -> C.Array:
    return (C.c_double * 4)(*v)


class BodyModel(_Fields):
    """Kilo's body. Everything it computes is kernel/mind/planner/model.h's."""

    @functools.cached_property
    def _c(self) -> C.Structure:
        return _fill(_defaults(), self)

    @functools.cached_property
    def _p(self):
        return C.byref(self._c)  # (holds the struct while a call has it)

    @functools.cached_property
    def _pi(self) -> C.Structure:
        b = _Pi()
        core.lib().kc_body_init(C.byref(b))
        return _fill(b, self)

    def on_the_pi(self):
        """The model as the Pi has it (float), for the engine's calls."""
        return C.byref(self._pi)

    def changed(self, change) -> BodyModel:
        """The model as ``change`` leaves it, a call of the library's on where its struct is."""
        b = _Exact.from_buffer_copy(self._c)
        change(C.byref(b))
        now = {k: _value(k, getattr(b, k)) for k, _ in b._fields_}
        return replace(self, **{k: v for k, v in now.items() if v != getattr(self, k)})

    def by_gait(self, name: str, gait: str) -> float | None:
        """One of the model's numbers by gait ([model.travel]; None: not a gait)."""
        return dict(getattr(self, name)).get(gait)

    def ground_frac_of(self, gait: str) -> float | None:
        """[model.travel]: the share of the feet's push the body goes in this gait (None: not a gait)."""
        return self.by_gait("ground_frac", gait)

    @functools.cached_property
    def total_g(self) -> float:
        return core.lib().kcd_total_g(self._p)

    @functools.cached_property
    def min_reach_mm(self) -> float:
        return core.lib().kcd_min_reach(self._p)

    def stance_height(self, h_256: int = P.GAIT_STANCE_H_256) -> float:
        """A body height given as /256 of L1 + L2 (spec [gait] stance_h_256), mm."""
        return core.lib().kcd_stance_height(self._p, h_256)

    def stance_com(self, h_256: int = P.GAIT_STANCE_H_256) -> tuple[float, float, float]:
        """The centre of mass standing in STANCE (feet under the shoulders): (mm ahead of the
        shoulders' middle, mm to the left, mm above the FLOOR)."""
        o = (C.c_double * 3)()
        core.lib().kcd_stance_com(self._p, h_256, o)
        return o[0], o[1], o[2]

    def tau_s(self, com_height_mm: float) -> float:
        """The inverted pendulum's time constant: a tilt grows as e^(t / tau)
        once the mass is past the edge of its support."""
        return core.lib().kcd_tau(self._p, com_height_mm)

    # ---- the leg ---------------------------------------------------------------------
    def reachable(self, x: float, z: float) -> bool:
        return bool(core.lib().kcd_reachable(self._p, x, z))

    def ik(self, leg: int, x: float, z: float) -> tuple[float, float]:
        """Foot (x, z) -> (theta1, theta2) in radians, the distance clamped to the workspace like the
        body's IK."""
        o = (C.c_double * 2)()
        core.lib().kcd_ik(self._p, leg, x, z, o)
        return o[0], o[1]

    def fk(self, t1: float, t2: float) -> tuple[float, float]:
        """(theta1, theta2) -> foot (x, z)."""
        o = (C.c_double * 2)()
        core.lib().kcd_fk(self._p, t1, t2, o)
        return o[0], o[1]

    def joint_reach(self, joint: int, czp: float | None = None) -> tuple[float, float]:
        """The angles joint ``joint`` (legacy id) really reaches: its limits and its servo's pulse window,
        with the servo zero ``czp`` instead of the model's."""
        o = (C.c_double * 2)()
        core.lib().kcd_reach(self._p, joint, self.czp[joint] if czp is None else czp, o)
        return o[0], o[1]

    def com(self, xs, zs) -> tuple[float, float, float]:
        """Centre of mass (x, y, z) in the body frame for feet (xs, zs)."""
        o = (C.c_double * 3)()
        core.lib().kcd_com(self._p, _d4(xs), _d4(zs), o)
        return o[0], o[1], o[2]


def zeros_in(boot: int, czp=P.MODEL_SERVO_CZP) -> tuple:
    """The servo zeros card boot ``boot`` was recorded with: ``czp``, but for a joint re-seated since (spec
    [[old_zeros]])."""
    z = list(czp)
    for joint, was, last_boot in P.OLD_ZEROS:
        if boot <= last_boot:
            z[joint] = was
    return tuple(z)


# ---- attitude and leg lengths (kernel/mind/planner/model.h) -------------------------------
def attitude_of(a: float, b: float) -> tuple[float, float]:
    """(pitch, roll) in degrees from the support plane's (a, b)."""
    o = (C.c_double * 2)()
    core.lib().kcd_attitude_of(a, b, o)
    return o[0], o[1]


def plane_coeffs(pitch_deg: float, roll_deg: float) -> tuple[float, float]:
    """(a, b) of the support plane for an attitude."""
    o = (C.c_double * 2)()
    core.lib().kcd_plane_coeffs(pitch_deg, roll_deg, o)
    return o[0], o[1]


def leg_lengths(model: BodyModel, xs, height: float, pitch_deg: float, roll_deg: float) -> list[float]:
    """z for every leg so that all four feet stand on flat ground with the
    body at ``pitch``/``roll`` and the legs' mean length ``height``."""
    o = (C.c_double * 4)()
    core.lib().kcd_leg_lengths(model._p, _d4(xs), height, pitch_deg, roll_deg, o)
    return list(o)


def fit_attitude(model: BodyModel, xs, zs, support: int, prev: tuple[float, float] = (0.0, 0.0),
                 reg: float = 1e-3) -> tuple[float, float]:
    """The attitude (pitch, roll) in degrees the body takes standing on the
    feet in ``support`` (bit i = leg i): least squares of the plane through
    them, pulled toward ``prev`` (pitch, roll) with weight ``reg`` (mm^2),
    which only matters on fewer than three feet."""
    o = (C.c_double * 2)()
    core.lib().kcd_fit_attitude(model._p, _d4(xs), _d4(zs), support, prev[0], prev[1], reg, o)
    return o[0], o[1]


def solve3(m, v) -> tuple[float, float, float] | None:
    """x of the 3 x 3 system m x = v (None: singular)."""
    o = (C.c_double * 3)()
    ok = core.lib().kcd_solve3((C.c_double * 9)(*m[0], *m[1], *m[2]), (C.c_double * 3)(*v), o)
    return (o[0], o[1], o[2]) if ok & 1 else None


def rotation(pitch_deg: float, roll_deg: float):
    """Rows of R = Ry(pitch) Rx(-roll) (module docstring)."""
    o = (C.c_double * 9)()
    core.lib().kcd_rotation(pitch_deg, roll_deg, o)
    return tuple(o[0:3]), tuple(o[3:6]), tuple(o[6:9])


def world_points(model: BodyModel, xs, zs, pitch_deg: float, roll_deg: float):
    """World (x, y, height) of the COM and of the four feet's ground points,
    rotated by the attitude (origin: the body frame's)."""
    o = (C.c_double * 15)()
    core.lib().kcd_world_points(model._p, _d4(xs), _d4(zs), pitch_deg, roll_deg, o)
    return tuple(o[0:3]), [tuple(o[i:i + 3]) for i in range(3, 15, 3)]


# ---- support polygon ------------------------------------------------------------------------
def hull(points) -> list[tuple[float, float]]:
    """Convex hull (counter-clockwise) of at most four 2D points."""
    n = len(points)
    o = (C.c_double * 8)()
    k = core.lib().kcd_hull((C.c_double * 8)(*(v for p in points for v in p)), n, o)
    assert k >= 0, "more than four points"
    return [(o[2 * i], o[2 * i + 1]) for i in range(k)]


def margin(p, poly) -> float:
    """Signed distance (mm) of point p from the convex polygon's boundary:
    positive inside. A segment (two feet) or a point (one foot) has no
    inside: minus the distance to it."""
    n = len(poly)
    return core.lib().kcd_margin(p[0], p[1], (C.c_double * (2 * n))(*(v for q in poly for v in q)), n)


def stability(model: BodyModel, xs, zs, support: int, pitch_deg: float, roll_deg: float) -> float:
    """Margin (mm) of the COM's projection inside the polygon of the support
    feet, with the body at that attitude."""
    return core.lib().kcd_stability(model._p, _d4(xs), _d4(zs), support, pitch_deg, roll_deg)
