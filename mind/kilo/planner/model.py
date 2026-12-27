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
import math
from dataclasses import field, make_dataclass

from kilo import core
from kilo.protocol import kilo_protocol as P

LF, RF, RB, LB = 0, 1, 2, 3
LEGS = (LF, RF, RB, LB)
LEG_NAMES = ("LF", "RF", "RB", "LB")
FRONT = (True, True, False, False)
LEFT = (True, False, False, True)
G_MM_S2 = 9810.0
GAITS = ("walk", "trot", "crawl")  # the order of the model's numbers by gait (kernel/mind/engine/gait.h)
BY_GAIT = ("ground_frac", "steer_frac", "turn_frac", "yaw_dps", "turn_yaw_dps")

_Exact = core.struct("body_exact")
_Pi = core.struct("body")


def _defaults() -> _Exact:
    b = _Exact()
    core.lib().kcd_body_init(C.byref(b))
    return b


def _groups() -> dict:
    """The model's fields as the library names them: {name: value}, and {group: {name: value}} for "group.name"."""
    out: dict = {}
    b = _defaults()
    for name, _, count in core.fields("body_exact"):
        v = getattr(b, name)
        v = tuple(v) if count > 1 else v
        g, _, k = name.rpartition(".")
        if g:
            out.setdefault(g, {})[k] = v
        else:
            out[name] = tuple(zip(GAITS, v)) if name in BY_GAIT else v
    return out


def _data(name: str, values: dict) -> type:
    return make_dataclass(name, [(k, type(v), field(default=v)) for k, v in values.items()], frozen=True)


_G = _groups()
Tail, Outline, Head, Contact = (_data(n, _G[n.lower()]) for n in ("Tail", "Outline", "Head", "Contact"))
Mass = make_dataclass("Mass", [(k, float) for k in _G["body"]], frozen=True)  # grams at x, y, z (body frame, mm)
_KINDS = {"tail": Tail, "outline": Outline, "head": Head, "contact": Contact, "body": Mass, "battery": Mass, "pi": Mass}
_Fields = _data("_Fields", {k: _KINDS[k](**v) if k in _KINDS else v for k, v in _G.items()})


def _d4(v) -> C.Array:
    return (C.c_double * 4)(*v)


class BodyModel(_Fields):
    """Kilo's body. Everything it computes is kernel/mind/planner/model.h's."""

    def _fill(self, b: C.Structure) -> C.Structure:
        for name, _, count in core.fields("body_exact"):
            g, _, k = name.rpartition(".")
            v = getattr(getattr(self, g), k) if g else getattr(self, name)
            if name in BY_GAIT:
                v = [x for _, x in v]
            setattr(b, name, tuple(v) if count > 1 else int(v) if name == "link_ms" else v)
        return b

    @functools.cached_property
    def _c(self) -> C.Structure:
        return self._fill(_defaults())

    @functools.cached_property
    def _p(self):
        return C.byref(self._c)  # (holds the struct while a call has it)

    @functools.cached_property
    def _pi(self) -> C.Structure:
        b = _Pi()
        core.lib().kc_body_init(C.byref(b))
        return self._fill(b)

    def on_the_pi(self):
        """The model as the Pi has it (float), for the engine's calls."""
        return C.byref(self._pi)

    def by_gait(self, name: str, gait: str) -> float | None:
        """One of the model's numbers by gait ([model.travel]; None: not a gait)."""
        return dict(getattr(self, name)).get(gait)

    def ground_frac_of(self, gait: str) -> float | None:
        """[model.travel]: the share of the feet's push the body goes in this gait (None: not a gait)."""
        return self.by_gait("ground_frac", gait)

    @functools.cached_property
    def total_g(self) -> float:
        return core.lib().kcd_total_g(self._p)

    def hip(self, leg: int) -> tuple[float, float]:
        """Shoulder axle (x, y) in the body frame."""
        return (self.length_mm / 2 if FRONT[leg] else -self.length_mm / 2,
                self.track_mm / 2 if LEFT[leg] else -self.track_mm / 2)

    @functools.cached_property
    def reach_mm(self) -> float:
        return self.reach_frac * (self.l1_mm + self.l2_mm)

    @functools.cached_property
    def min_reach_mm(self) -> float:
        return core.lib().kcd_min_reach(self._p)

    def stance_height(self, h_256: int) -> float:
        """A body height given as /256 of L1 + L2 (spec [gait] stance_h_256)."""
        return h_256 / 256.0 * (self.l1_mm + self.l2_mm)

    def stance_z_mm(self, h_256: int = P.GAIT_STANCE_H_256) -> int:
        """STANCE's leg length in the whole mm a walk's POSE carries (76: kilo.measure's HOME_Z)."""
        return int(round(self.stance_height(h_256)))

    def stance_com(self, h_256: int = P.GAIT_STANCE_H_256) -> tuple[float, float, float]:
        """The centre of mass standing in STANCE (feet under the shoulders): (mm ahead of the
        shoulders' middle, mm to the left, mm above the FLOOR)."""
        z = self.stance_height(h_256)
        cx, cy, cz = self.com([0.0] * 4, [z] * 4)
        return cx, cy, z + self.foot_r_mm + cz

    @property
    def czp_reseated(self) -> tuple:
        """The servo zeros with the right hind shoulder's as re-seated (legacy joint id 10)."""
        return tuple(self.reseated_rb_shoulder_czp if j == 10 else v for j, v in enumerate(self.czp))

    # ---- each servo (spec [model.correction] servo_*; legacy joint id 0..15) ----
    def joint_lag_ms(self, joint: int) -> float:
        """This servo's dead time: the robot's plus its own difference."""
        return self.servo_lag_ms + self.servo_lag_d_ms[joint]

    def joint_tau_ms(self, joint: int) -> float:
        """This servo's time constant."""
        return self.servo_tau_ms + self.servo_tau_d_ms[joint]

    def joint_sag(self, joint: int) -> float:
        """How much this servo gives under load, deg per kg cm."""
        return self.sag_deg_per_kg_cm * self.servo_give[joint]

    @property
    def servos_alike(self) -> bool:
        """No servo measured as different from the others (the defaults)."""
        return not any(self.servo_lag_d_ms) and not any(self.servo_tau_d_ms) and all(g == 1.0 for g in self.servo_give)

    def trot_rock_deg(self, swing_ticks: int, speed_mm_s: float, land_mm: float, extra_ms: float | None = None,
                      tick_ms: float = 20.0) -> float:
        """The trot's pendulum (kernel/mind/engine/gait.h Pendulum): the tip a diagonal ends with, in degrees
        of roll (+ toward the front foot in the air), for a pair that landed land_mm ahead of its shoulders
        walking at speed_mm_s (+ forward). The centre of mass at STANCE starts the diagonal (com x - land)
        from the line between the two feet down, scaled to the line's normal, crosses it with the walk and
        falls about it for the two-foot ticks and extra_ms (the model's trot_rock_extra_ms) more."""
        cx, _, ch = self.stance_com()
        tau = self.tau_s(ch)
        extra = self.trot_rock_extra_ms if extra_ms is None else extra_ms
        x = ((swing_ticks - 1) * tick_ms + extra) / 1000.0 / tau
        diag = math.hypot(self.track_mm, self.length_mm)
        fall = self.track_mm / diag * ((cx - land_mm) * (math.cosh(x) - 1.0) + speed_mm_s * tau * (math.sinh(x) - x))
        return math.degrees(self.length_mm / diag * fall / ch)

    def tau_s(self, com_height_mm: float) -> float:
        """The inverted pendulum's time constant: a tilt grows as e^(t / tau)
        once the mass is past the edge of its support."""
        return math.sqrt(max(com_height_mm, 1.0) / G_MM_S2)

    # ---- the leg ---------------------------------------------------------------------
    def reachable(self, x: float, z: float) -> bool:
        d = math.hypot(x, z)
        return self.min_reach_mm - 1e-6 <= d <= self.reach_mm + 1e-6 and z > 0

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
