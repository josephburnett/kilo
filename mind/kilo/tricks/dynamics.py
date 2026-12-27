"""dynamics: a play on the trick dynamics, Kilo as one compliant body on the floor (kernel/mind/sim/dynamics.h,
through the core library): what the tricks are judged on.

``simulate(frames, p)`` plays a Trick (or a list of frames) on the body ``p`` (``Params``: the one model,
``NOMINAL``, or a study of it) and returns the trace (``Prediction``). ``bands()`` are the corners a design
must survive: the model and one thing off it at a time, to the edges of what the recordings allow. With
``board`` the board's own code is in the loop (kilo.tricks.board); with ``lying`` he moves on his back and
sides (kilo.tricks.righting).
"""

from __future__ import annotations

import ctypes as C
from dataclasses import dataclass, replace
from functools import cached_property, lru_cache
from typing import Mapping, Sequence

import numpy as np

from kilo import core
from kilo.calibration import POSTURES
from kilo.engine import changed
from kilo.planner.model import BodyModel

from . import model as M

TICK_S = M.TICK_S
JOINTS = tuple(M.JOINT_NAMES[j] for j in M.CANONICAL)  # the 11 driven joints, wire order
LEGS = ("lf", "rf", "rb", "lb")
BODY = BodyModel()
STAND = dict(zip(JOINTS, POSTURES["stand"]))
SIT = dict(zip(JOINTS, POSTURES["sit"]))


def per_joint(other: float = 0.0, **by_name: float) -> tuple:
    """One of the model's lists by legacy joint id (servo_give, servo_lag_d_ms, servo_tau_d_ms): these joints'
    values, ``other`` for the rest."""
    ids = {M.JOINT_IDS[k]: float(v) for k, v in by_name.items()}
    return tuple(ids.get(j, other) for j in range(M.JOINT_SLOTS))


@dataclass(frozen=True)
class Params:
    """What a play is done on: the body, and what a study adds to it. ``mu_at``: (point, friction) for a point
    whose grip differs from ``mu``; ``offsets``: (joint, deg) a joint really sits off what it is sent."""
    body: BodyModel = BODY
    mu: float = BODY.contact.foot_mu
    mu_at: tuple = ()
    offsets: tuple = ()

    def with_(self, **kw) -> "Params":
        """Changed for a study: a field of this, or of the model by its name in the spec ([model.correction]'s
        and the top level's as they are, a part's as ``tail__len``; kilo.engine.changed). ``czp``: every servo
        zero, the right hind shoulder's among them (which is otherwise the re-seated one)."""
        own = {k: kw.pop(k) for k in ("body", "mu", "mu_at", "offsets") if k in kw}
        p = replace(self, **own)
        if "czp" in kw:
            kw["reseated_rb_shoulder_czp"] = kw["czp"][M.JOINT_IDS["rb_shoulder"]]
        return replace(p, body=changed(p.body, **kw)) if kw else p


NOMINAL = Params()                       # the one model
AS_RECORDED = NOMINAL.with_(czp=BODY.czp)  # ...before the right hind shoulder was re-seated


def bands(p: Params | None = None) -> list[tuple[str, Params]]:
    """The model and one thing off it at a time, to the edges of what the recordings allow and a little past:
    the corners a design must survive."""
    p = p or NOMINAL
    b = p.body
    out = [("fitted", p)]
    for key, now, vals in (("com_dx_mm", b.com_dx_mm, (-4.0, +4.0)), ("com_dy_mm", b.com_dy_mm, (-3.0, +3.0)),
                           ("com_dz_mm", b.com_dz_mm, (-10.0, +10.0)),
                           ("sag_deg_per_kgcm", b.sag_deg_per_kgcm, (-1.0, +1.5)),
                           ("tail__droop_deg", b.tail.droop_deg, (-4.0, +4.0)),
                           ("tail__len", b.tail.len, (-3.0, +3.0))):
        for d in vals:
            out.append((f"{key}{d:+g}", p.with_(**{key: now + d})))
    sag, dx = b.sag_deg_per_kgcm, b.com_dx_mm
    out.append(("mu=0.3", p.with_(mu=0.3)))
    out.append(("mu=1.0", p.with_(mu=1.0)))
    out.append(("slow servos 70+100ms", p.with_(servo_lag_ms=70.0, servo_tau_ms=100.0)))
    out.append(("rear corner 10 mm higher", p.with_(outline__haunch_z=b.outline.haunch_z + 10.0)))
    # the recorded rear-ups fix only a mix of the legs' give and the centre of mass: the ends of that line
    out.append(("stiffer, further back", p.with_(sag_deg_per_kgcm=sag - 1.0, com_dx_mm=dx - 3.0)))
    out.append(("softer, further forward", p.with_(sag_deg_per_kgcm=sag + 1.0, com_dx_mm=dx + 3.0)))
    out.append(("softer, further right", p.with_(sag_deg_per_kgcm=sag + 1.0, com_dy_mm=b.com_dy_mm - 3.0)))
    return out


# ---- what is played ---------------------------------------------------------------------------------
def as_frames(frames) -> list[tuple[dict, int, int, int]]:
    """(joints, dur, hold, easing) from a Trick, a list of Keyframes, or a list of (joints, dur, hold[,
    easing]). A joint a frame leaves out keeps the previous frame's angle."""
    out = []
    for f in frames.frames if isinstance(frames, M.Trick) else frames:
        if isinstance(f, M.Keyframe):
            out.append((f.joints, f.dur, f.hold, int(f.easing)))
        else:
            js, dur, hold = f[:3]
            out.append((js, dur, hold, int(f[3]) if len(f) > 3 else int(M.Easing.COSINE)))
    return out


def starts(frames) -> np.ndarray:
    """When each frame's move starts, and the end, s after the play's first tick."""
    return np.cumsum([0] + [d + h for _, d, h, _ in as_frames(frames)]) * TICK_S


# ---- a play -----------------------------------------------------------------------------------------
@lru_cache(maxsize=None)
def points() -> tuple[str, ...]:
    """The points that may touch the floor, by their bit (kernel/mind/sim/dynamics.h)."""
    out: list[str] = []
    while (n := core.lib().kcd_point_name(len(out))) is not None:
        out.append(n.decode())
    return tuple(out)


@lru_cache(maxsize=None)
def points_in(bits: int) -> frozenset:
    return frozenset(n for i, n in enumerate(points()) if bits >> i & 1)


GATE_HOW = {1: "met", 2: "stalled", 3: "timed out"}  # kernel/mind/tricks/model.h GateHow


class Prediction:
    """What a play came to: a sample every 20 ms from its first tick (kernel/mind/sim/dynamics.h Played)."""

    def __init__(self, h: int):
        so = core.lib()
        n = C.c_int()

        def column(name: str, t, width: int = 1) -> np.ndarray:
            at = so.kcd_column(h, name.encode(), C.byref(n))
            a = np.ctypeslib.as_array(C.cast(at, C.POINTER(t)), (n.value,)).copy() if n.value else np.empty(0)
            return a.reshape(-1, width) if width > 1 else a

        self.t = column("t", C.c_double)              # s since the play's first tick
        self.nose_up = column("nose_up", C.c_double)  # what TELEMETRY would read, deg (nose up +)
        self.roll = column("roll", C.c_double)        # deg, left side down +
        self.frame = column("frame", C.c_int32).tolist()  # the frame playing (-2: after the end or a stop)
        self.on = column("contacts", C.c_uint64)      # the points carrying him, as bits (points())
        self.up = column("up", C.c_double, 3)         # the world's up in the body frame
        # TELEMETRY's rates, deg/s: pitch (nose down +), roll (right side up +), yaw (nose to his left +)
        self.gyro = column("gyro", C.c_double, 3)
        k = len(points())
        self._load, self._clear, self._grip = (column(c, C.c_double, k) for c in ("load", "clear", "grip"))
        self._servo = column("servo", C.c_double, core.JOINTS)
        s = core.struct("kcd_played_says")()
        so.kcd_played(h, C.byref(s))
        self.fell = s.fell_t if s.fell_t >= 0 else None  # when the board's fall reflex would have tripped
        # when he went over, the verdict the predictor gives on the rigid model (kernel/mind/engine/predict.h):
        # (when, the point that carried him that he may not rest on, or "fell"); None when he stays up
        self.over = (s.over_t, points()[s.over_what] if s.over_what >= 0 else "fell") if s.over_t >= 0 else None
        # joint -> (the largest load on its servo, 0.1 s mean, kg cm; when)
        self.torque = {j: (s.torque[i], s.torque_t[i]) for i, j in enumerate(JOINTS) if s.torque[i] > 0}
        self.slide = {p: s.slid[i] for i, p in enumerate(points()) if s.slid[i] > 0.05}  # mm along the floor
        self.events: list[tuple[float, str]] = []
        e = core.struct("kcd_event")()
        for i in range(s.n_events):
            so.kcd_event_at(h, i, C.byref(e))
            self.events.append((round(e.t, 2), self._said(e)))

    @staticmethod
    def _said(e) -> str:
        if e.kind == 1:
            return f"gate {e.gate} {GATE_HOW[e.how]} after {e.waited_ticks * M.TICK_MS} ms"
        if e.kind == 2:
            return "FELL"
        return (("+" + ",".join(sorted(points_in(e.added))) if e.added else "")
                + (" -" + ",".join(sorted(points_in(e.gone))) if e.gone else ""))

    @cached_property
    def contacts(self) -> list[frozenset]:
        """The points carrying more than 5 g, per sample."""
        return [points_in(int(b)) for b in self.on]

    def _by_point(self, a: np.ndarray) -> dict:
        return {p: a[:, i] for i, p in enumerate(points())}

    @cached_property
    def load(self) -> dict:
        """point -> the floor's push up on it (g) per sample."""
        return self._by_point(self._load)

    @cached_property
    def clear(self) -> dict:
        """point -> its height above the floor (mm) per sample."""
        return self._by_point(self._clear)

    @cached_property
    def grip(self) -> dict:
        """point -> per sample the friction it asks for, its push along the floor over the push up (0 off it)."""
        return self._by_point(self._grip)

    @cached_property
    def servo(self) -> dict:
        """leg joint -> its servo's load per sample (0.1 s mean, kg cm)."""
        return {j: self._servo[:, i] for i, j in enumerate(JOINTS) if j.endswith(("shoulder", "knee"))}

    def window(self, a: float, b: float) -> np.ndarray:
        return (self.t >= a) & (self.t <= b)


def _grips(p: Params) -> list[float]:
    """Each point's friction."""
    at = dict(p.mu_at)
    return [at.get(name, p.mu) for name in points()]


_BOARD = C.CFUNCTYPE(None, C.c_void_p, C.c_int, C.POINTER(C.c_double), C.POINTER(C.c_double), C.POINTER(C.c_int))


def simulate(frames, p: Params = NOMINAL, start: Mapping = STAND, settle_s: float = 0.6,
             stop_tick: int | None = None, stop_ticks: int = 75, end: Mapping = SIT, t_end: float | None = None,
             R0: np.ndarray | None = None, lying: bool = False, gates: Sequence[tuple] = (),
             gate_mirror: bool = False, board=None, tripod: Sequence[int] = ()) -> Prediction:
    """Play ``frames`` (a Trick, Keyframes, or (joints, dur, hold[, easing]) tuples) from ``start`` (held
    ``settle_s`` first), then hold the last pose 2 s (``t_end``: the trace's end instead, s). ``stop_tick``: the
    play is cut there and the joints go in a straight line to ``end`` over ``stop_ticks``. ``R0``: the attitude
    he starts in (body -> world; None: level). ``lying``: the head moves on its servos and the moving parts turn
    him. ``gates``: the mind's closed-loop waits (as kilo.engine.pop() gives them: (frame, kind, past_deg,
    lead_ms, max_ticks)), read on the model's own TELEMETRY as the trick player reads them (``gate_mirror``: the
    trick plays mirrored). ``board``: the board in the loop (kilo.tricks.board.Board): each tick it is given the
    IMU's reading and its joint outputs are the tick's commands, instead of the frames'; not with ``gates``.
    ``tripod``: the frames whose keys stand him on the hind feet and the tail's tip (the fall reflex then judges
    the pitch by [fall] tripod_pitch_deg); with ``board``, its own stream says."""
    fr = as_frames(frames)
    assert not gates or t_end is not None, "a play with gates needs t_end"
    assert board is None or not gates, "the board in the loop plays without gates"
    ask = core.struct("kcd_play_ask")()
    ask.settle_s, ask.t_end = settle_s, -1.0 if t_end is None else t_end
    ask.start[:] = [float(start[j]) for j in JOINTS]
    ask.end[:] = [float(end[j]) for j in JOINTS]
    if R0 is not None:
        ask.from_R = 1
        ask.R[:] = np.asarray(R0, float).ravel().tolist()
    ask.lying = int(lying)
    ask.mu[:] = _grips(p)
    for name, d in p.offsets:
        ask.offset_deg[JOINTS.index(name)] += d
    ask.stop_tick, ask.stop_ticks = -1 if stop_tick is None else stop_tick, stop_ticks
    ask.gate_mirror, ask.n_gates = int(gate_mirror), len(gates)
    for i, (frame, kind, past, lead_ms, max_ticks) in enumerate(gates):
        ask.gate_frame[i], ask.gate_kind[i], ask.gate_past_deg[i] = frame, kind, past
        ask.gate_lead_ms[i], ask.gate_max_ticks[i] = lead_ms, max_ticks
    ask.tripod = sum(1 << f for f in set(tripod))
    rows = np.empty((len(fr), core.JOINTS + 3))
    for i, (js, dur, hold, ease) in enumerate(fr):
        rows[i] = [np.nan if (a := js.get(j)) is None else a for j in JOINTS] + [dur, hold, ease]
    failed: list[BaseException] = []

    def tick(_ctx, k, imu, joints, on_tripod) -> None:
        try:
            if not failed:
                for j, a in enumerate(board.tick(k, *imu[:4])):
                    joints[j] = float(a)
                on_tripod[0] = int(board.log[-1]["on_tripod"])
        except BaseException as e:  # nothing passes through the library: raised once it returns
            failed.append(e)

    so = core.lib()
    h = so.kcd_play(p.body._p, C.byref(ask), rows.ctypes.data, len(fr), _BOARD(tick) if board else _BOARD())
    try:
        if failed:
            raise failed[0]
        return Prediction(h)
    finally:
        so.kcd_free(h)


def played(joints: np.ndarray, p: Params = NOMINAL, start: Mapping = STAND) -> Prediction:
    """A play as it was sent: the board's joints (degrees, wire order) at each 20 ms tick, from ``start``."""
    ask = core.struct("kcd_play_ask")()
    ask.settle_s, ask.t_end, ask.stop_tick = 0.6, len(joints) * TICK_S, -1
    ask.start[:] = [float(start[j]) for j in JOINTS]
    ask.mu[:] = _grips(p)
    rows = np.hstack([np.asarray(joints, float), np.tile([1.0, 0.0, float(M.Easing.LINEAR)], (len(joints), 1))])
    so = core.lib()
    h = so.kcd_play(p.body._p, C.byref(ask), rows.ctypes.data, len(rows), _BOARD())
    try:
        return Prediction(h)
    finally:
        so.kcd_free(h)


class World:
    """Kilo standing on the floor (kernel/mind/sim/dynamics.h World), a tick of the board at a time: the joints it
    sends in, what its IMU reads next and where on the floor he is out (core.h kcd_world_says)."""

    def __init__(self, joints: Sequence[float], p: Params = NOMINAL):
        self._p = p  # (the library reads the model where it is)
        self._so = core.lib()
        self._h = self._so.kcd_world(p.body._p, core.doubles(joints), core.doubles(_grips(p)))
        self.says = core.struct("kcd_world_says")()

    def tick(self, joints: Sequence[float]):
        """20 ms on."""
        self._so.kcd_world_tick(self._h, core.doubles(joints), C.byref(self.says))
        return self.says

    def __del__(self):
        self._so.kcd_world_free(self._h)


def shape(p: Params, joints: Mapping, lying: bool = False) -> tuple[dict, dict, np.ndarray, np.ndarray]:
    """The body as the dynamics have it with the joints standing at these angles (no limit applied): ({point:
    (x, y, z)} of those that can touch the floor, {point: radius}, the centre of mass, the inertia about it),
    body frame."""
    P, c, inertia = np.zeros((len(points()), 4)), np.zeros(3), np.zeros((3, 3))
    on = core.lib().kcd_shape(p.body._p, int(lying), core.doubles(float(joints[j]) for j in JOINTS), P.ctypes.data,
                              c.ctypes.data, inertia.ctypes.data)
    carry = [i for i in range(len(points())) if on >> i & 1]
    return ({points()[i]: P[i, :3] for i in carry}, {points()[i]: float(P[i, 3]) for i in carry}, c, inertia)


def attitude(R: np.ndarray) -> tuple[float, float]:
    """(nose up, left side down), deg, of a body -> world R (as the IMU reads them, less its offsets)."""
    return (float(np.degrees(np.arcsin(np.clip(R[2, 0], -1.0, 1.0)))),
            float(np.degrees(np.arctan2(-R[2, 1], R[2, 2]))))


def lying_at(pitch: float, roll: float) -> np.ndarray:
    """Body -> world (its last row the world's up in the body frame) at TELEMETRY's pitch and roll, any way up."""
    R = np.zeros((3, 3))
    core.lib().kcd_orientation(pitch, roll, R.ctypes.data)
    return R


def stance_joints(p: Params = NOMINAL) -> dict:
    """STANCE's joint angles (the feet under the shoulders at the stance height), the head and the tail level."""
    a = np.zeros(core.JOINTS)
    core.lib().kcd_stance_joints(p.body._p, a.ctypes.data)
    return dict(zip(JOINTS, a.tolist()))


def turn_rate(nose_up: np.ndarray, roll: np.ndarray, gyro: np.ndarray) -> np.ndarray:
    """How fast he turns about the vertical (deg/s, to his left +) from TELEMETRY's nose up, roll and rates (the
    rates as Prediction.gyro has them): the rates' part along the world's up. Nose up near 70 deg the yaw rate
    is mostly a sideways tip and the roll rate mostly this turn."""
    nu, ro = np.radians(nose_up), np.radians(roll)
    up = np.stack([np.sin(nu), -np.cos(nu) * np.sin(ro), np.cos(nu) * np.cos(ro)], 1)
    w = np.stack([-gyro[:, 1], gyro[:, 0], gyro[:, 2]], 1)
    return (up * w).sum(1)
