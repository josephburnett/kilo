"""righting: Kilo lying on the floor in the dynamics, on the one body model, against every recorded try of
getting him up.

    python -m kilo.tricks.righting --check      the model against every recorded floor try: rc's six, the slow
                                                kick of boots 16 and 19, the pop's (boot 20 on)
    python -m kilo.tricks.righting --pop        the engine's get-up (kernel/mind/engine/pop.h) from each recorded
                                                start, over each side, on the model
    python -m kilo.tricks.righting --falls      every recorded fall and each try of rc after it
    python -m kilo.tricks.righting --pops F.krec   the get-up's tries in a recording, as POPS's entries
    python -m kilo.tricks.righting --extract F.krec  the falls in a recording, as the falls fixture's entries

WHAT THIS IS. The movement engine makes the get-up (the pop) from the one body model (protocol/spec.toml
[model]) and checks it there quasi-statically: the lying rest he starts from and winds up in, the standing
pose he lands in, the servo load, each pose's predicted attitude (engine/pop.h). The throw itself is a
throw: he rolls over on his momentum, which no rest finder follows. This module follows it: the rigid-body
dynamics (kilo.tricks.dynamics) with Kilo lying on his back and sides, every number from the same [model]:
the outline he lies and rolls on and the friction under him ([model.outline]), the head that moves on its
servos ([model.head]), the centre of mass and each servo's give ([model.correction]), the servos' reach
([model.servo]). There is no separate fit file: what the recordings fitted (2026-12-01) is in [model],
each number with where it came from, and ``check`` holds the model to the recordings again.

WHAT IT ADDS TO kilo.tricks.dynamics (``KinLying``): a start in any attitude (dynamics.simulate ``R0``);
the head, its points and its mass moving on the pan and tilt servos; the shoulder servos' housings; the
moving parts' momentum (a leg, the head or the tail swung one way turns the frame the other way).

Conventions: kilo.tricks.dynamics's (body x forward, y LEFT, z up, mm; the world's z up). ``up`` is the
world's up in the body frame, a unit vector: (0, 0, 1) standing, (0, 0, -1) on his back, (0, -1, 0) on his
left side. TELEMETRY's pitch (nose DOWN +, reflected when upside down) and roll (left side down +) are
turned into it by ``up_of`` (body/src/core/attitude.cpp).
"""

from __future__ import annotations

import argparse
import json
import math
import sys
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Mapping, Sequence

import numpy as np

from kilo.calibration import POSTURES
from kilo.planner.model import LF, LB, RB, RF, BodyModel

from . import dynamics as D
from . import model as M
from . import stance as T

FIXTURE = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "falls_2026_11.json"
JOINTS = D.JOINTS
TICK_S = D.TICK_S

# The body's old rc, deleted from the firmware with protocol 3 and kept here for the
# recordings of the falls it played: three rows (canonical order: pan, tilt, tail, shoulders
# LF RF RB LB, knees LF RF RB LB, whole degrees), each a cosine move over ``dur`` ticks and a hold.
RC_ROWS = (
    (30, -74, 34, 30, 30, -30, -30, 30, 30, -59, -31),
    (62, 0, -20, -3, -99, 115, 0, 81, 9, -9, -71),
    (0, 17, 0, 30, 30, -30, -30, 30, 30, -30, -30),
)
RC_TICKS = ((11, 30), (5, 25), (18, 0))


# The slow kick from his back that B1 played on boots 16 and 19 (the quasi-static righting move
# that the engine's get-up replaced), kept for its recordings: rows as RC_ROWS, (dur, hold) as
# RC_TICKS, cosine moves, from REST ("REST first"). On Kilo, 9 tries from his back (roll +177): the kick turned
# him 31 to 33 degrees toward his right side (roll -148 to -150), he stopped dead there, and the last row let
# him roll back onto his back.
KICK_ROWS = (
    (0, 0, 0, -90, 30, -30, 90, 70, 30, -30, -70),
    (0, 0, 0, -90, 30, -30, 90, 0, 30, -30, 0),
    (0, -80, 0, 60, 60, -60, -60, -45, -45, 45, 45),
)
KICK_TICKS = ((30, 25), (3, 25), (25, 25))
KICK_START_ROLL = 177.0
KICK_TURN_DEG = (31.0, 33.0)     # how far the kick turned him toward his right side, past his back


def mirror(row: tuple) -> tuple:
    """A canonical-order row with left and right swapped, pan and tail negated (rc's mirror)."""
    pan, tilt, tail, lf, rf, rb, lb, klf, krf, krb, klb = row
    return (-pan, tilt, -tail, rf, lf, lb, rb, krf, klf, klb, krb)
RC_MOVES_S = sum(d + h for d, h in RC_TICKS) * TICK_S   # 1.78 s
CHECK_S = 1.0             # then the body waits this long for upright (FALL_CHECK_TICKS)
LEVEL_DEG = 20.0          # "upright": |pitch| and |roll| under this (FALL_LEVEL_DEG)...
LEVEL_S = 0.5             # ...for this long (FALL_LEVEL_TICKS)


# ---- TELEMETRY's attitude as a vector ---------------------------------------------------------------
def up_of(pitch: float, roll: float) -> np.ndarray:
    """The world's up in the body frame from TELEMETRY's pitch (nose down +, with the legacy
    reflection when upside down) and roll (left side down +), deg."""
    r = math.radians(roll)
    p = pitch
    if math.cos(r) < 0:                # gz < 0: attitude.cpp reflected the pitch
        p = (180.0 - pitch) if pitch > 0 else (-180.0 - pitch)
    p = math.radians(p)
    # attitude.cpp's g = (sin p, cos p sin r, cos p cos r); the model's up = (-gx, -gy, gz)
    return np.array([-math.sin(p), -math.cos(p) * math.sin(r), math.cos(p) * math.cos(r)])


def telemetry_of(up: np.ndarray) -> tuple[float, float]:
    """(pitch, roll) as the body would report ``up`` (up_of's inverse)."""
    gx, gy, gz = -up[0], -up[1], up[2]
    pitch = math.degrees(math.atan2(gx, math.hypot(gy, gz)))
    roll = math.degrees(math.atan2(gy, gz))
    if gz < 0:
        pitch = 180.0 - pitch if pitch > 0 else -180.0 - pitch
    return pitch, roll


def angle(a: np.ndarray, b: np.ndarray) -> float:
    """Degrees between two up vectors."""
    return math.degrees(math.acos(max(-1.0, min(1.0, float(np.dot(a, b) / (np.linalg.norm(a) * np.linalg.norm(b)))))))


def lying(up: np.ndarray) -> str:
    """How he lies, in words."""
    if abs(up[0]) > math.sin(math.radians(60)):
        return "nose down" if up[0] < 0 else "tail down"
    if up[2] > math.cos(math.radians(30)):
        return "upright"
    if up[2] < -math.cos(math.radians(30)):
        return "on his back"
    side = "left" if up[1] < 0 else "right"
    if up[2] > 0.2:
        return f"leaning on his {side} side, feet down"
    if up[2] < -0.2:
        return f"on his {side} side, rolled toward his back"
    return f"on his {side} side"


def upright(up: np.ndarray) -> bool:
    """The body's own test (fall_level): |pitch| and |roll| under 20 deg."""
    p, r = telemetry_of(up)
    return abs(p) < LEVEL_DEG and abs(r) < LEVEL_DEG


def r0_for(up: np.ndarray) -> np.ndarray:
    """A body -> world rotation whose third row is ``up`` (the heading is free: the body's x axis
    as near the world's as it goes)."""
    z = np.asarray(up, float) / np.linalg.norm(up)
    e = np.array([1.0, 0.0, 0.0]) if abs(z[0]) < 0.9 else np.array([0.0, 1.0, 0.0])
    x = e - np.dot(e, z) * z
    x /= np.linalg.norm(x)
    y = np.cross(z, x)
    return np.vstack([x, y, z])


# ---- the head, as the model has it -----------------------------------------------------------------
_BODY = BodyModel()
_HEAD = _BODY.head


@dataclass(frozen=True)
class Lying:
    """The head as [model.head] has it (mm, body frame; from the neck at pan 0 and tilt 0), the knee servo's
    size ([model.outline]), and which way the head's servos turn it."""
    neck_x: float = _HEAD.neck_x_mm  # the neck, ahead of the middle of the shoulders
    neck_z: float = _HEAD.neck_z_mm  # ...and above the axles
    head_len: float = _HEAD.len_mm   # neck to the muzzle's end
    head_half_w: float = _HEAD.half_width_mm
    ear_z: float = _HEAD.ear_z_mm    # the top of the ears above the neck
    ear_x: float = _HEAD.ear_x_mm    # ...and ahead of it
    chin_z: float = _HEAD.chin_z_mm  # the underside of the muzzle below the neck
    head_g: float = _HEAD.g          # the head's moving part, out of the frame's lump
    head_com_x: float = _HEAD.com_x_mm  # ...its centre ahead of the neck
    head_com_z: float = _HEAD.com_z_mm  # ...and above it
    knee_r: float = _BODY.outline.knee_r_mm  # the knee servo, as a ball about the knee
    pan_sign: float = _HEAD.pan_sign or 1.0  # +1: a positive pan turns the nose LEFT ([model.head]: inferred)
    tilt_sign: float = 1.0     # +1: a positive tilt lifts the nose (REST has -80 and the head down)

    def with_(self, **kw) -> "Lying":
        return replace(self, **kw)

    def head_points(self) -> list[tuple[str, tuple, float]]:
        """(label, point from the neck at pan 0 and tilt 0, radius)."""
        w, L = self.head_half_w, self.head_len
        return [("ear_l", (self.ear_x, w * 0.8, self.ear_z), 0.0), ("ear_r", (self.ear_x, -w * 0.8, self.ear_z), 0.0),
                ("cheek_l", (L * 0.4, w, 8.0), 0.0), ("cheek_r", (L * 0.4, -w, 8.0), 0.0),
                ("muzzle_l", (L, w * 0.6, 0.0), 0.0), ("muzzle_r", (L, -w * 0.6, 0.0), 0.0),
                ("chin_l", (L * 0.8, w * 0.6, self.chin_z), 0.0), ("chin_r", (L * 0.8, -w * 0.6, self.chin_z), 0.0)]


HEAD_LABELS = tuple(lb for lb, _, _ in Lying().head_points())

# The dynamics' parameters lying down: the one model's, with the friction of what he lies on.
LYING = D.NOMINAL.with_(mu=_BODY.outline.floor_mu)


class KinLying(D.Kin):
    """dynamics.Kin with the head moving on its two servos and the shoulder servos' housings: the fixed nose
    points of the standing outline are replaced by the head's."""

    def __init__(self, p: D.Params, ly: Lying | None = None):
        super().__init__(p)
        self.ly = ly or Lying()
        ly = self.ly
        fixed = [(lb, q.copy(), rr) for lb, q, rr in self.fixed_pts if not lb.startswith("nose_")]
        # the shoulder servos' housings (dynamics.Kin leaves stance's hip points out: on his feet they never touch)
        for leg in D.LEGS:
            hx = self.hx if T.FRONT[leg] else -self.hx
            fixed.append((f"{leg}_hip", np.array([hx, self.ty if T.LEFT[leg] else -self.ty, 0.0]),
                          _BODY.outline.hip_r_mm))
        self.fixed_pts = fixed
        self.fixed_P = np.array([q for _, q, _ in fixed])
        self.head = [(lb, np.array(q, float), rr) for lb, q, rr in ly.head_points()]
        self.labels = ([f"{leg}_foot" for leg in D.LEGS] + [f"{leg}_knee" for leg in D.LEGS] + [T.TAIL]
                       + [lb for lb, _, _ in fixed] + [lb for lb, _, _ in self.head])
        self.radius = np.array([self.r] * 4 + [ly.knee_r] * 4 + [0.0] + [rr for _, _, rr in fixed]
                               + [rr for _, _, rr in self.head])
        self.n = len(self.labels)
        self.neck = np.array([ly.neck_x, 0.0, ly.neck_z])
        self.head_P = np.array([q for _, q, _ in self.head])
        # the head's mass moves with the head: taken out of the frame's lump where it sits at pan 0, tilt 0
        self.head_c = np.array([ly.head_com_x, 0.0, ly.head_com_z])
        w0, x0 = self.fixed_m[0]
        hp = self.neck + self.head_c
        self.fixed_m[0] = (w0 - ly.head_g, (w0 * x0 - ly.head_g * hp) / (w0 - ly.head_g))
        self.internal = True       # the moving parts' momentum turns the frame (dynamics.simulate)

    def state(self, q: Mapping):
        P, c, I = super().state(q)       # feet, knees, tail, then the side view's fixed points (nose among them)
        n_lead = 9
        a = math.radians(self.ly.pan_sign * q["head_pan"])
        b = math.radians(self.ly.tilt_sign * q["head_tilt"])
        Rz = np.array([[math.cos(a), -math.sin(a), 0.0], [math.sin(a), math.cos(a), 0.0], [0.0, 0.0, 1.0]])
        Ry = np.array([[math.cos(b), 0.0, -math.sin(b)], [0.0, 1.0, 0.0], [math.sin(b), 0.0, math.cos(b)]])
        Rh = Rz @ Ry
        head = self.neck + self.head_P @ Rh.T
        # the head's lump back in: the centre of mass and the inertia about it
        m_h = self.ly.head_g
        h = self.neck + Rh @ self.head_c
        m0 = self.total - m_h
        cn = (m0 * c + m_h * h) / self.total
        d0, dh = c - cn, h - cn
        E3 = np.eye(3)
        I = I + m0 * (np.dot(d0, d0) * E3 - np.outer(d0, d0)) + m_h * (np.dot(dh, dh) * E3 - np.outer(dh, dh))
        self.pm = list(self.pm) + [(m_h, h)]
        return np.vstack([P[:n_lead], self.fixed_P, head]), cn, I


# ---- rc, as the body plays it ----------------------------------------------------------------------
def rc_frames(mirrored: bool) -> list[tuple[dict, int, int]]:
    """The body's rc as (joints, dur, hold) (cosine moves, as the body's reflex mover eases them)."""
    out = []
    for i, (dur, hold) in enumerate(RC_TICKS):
        row = RC_ROWS[i]
        if mirrored:
            row = mirror(row)
        out.append((dict(zip(JOINTS, (float(v) for v in row))), dur, hold))
    return out


def stance_joints(model: BodyModel | None = None) -> dict:
    """STANCE (the feet under the shoulders at the stance height) as joint angles (core/ik.h:
    shoulder = -theta1, knee = -(theta2 - sigma 90))."""
    m = model or BodyModel()
    js = dict(zip(JOINTS, (float(v) for v in POSTURES["stand"])))
    for leg, name in ((LF, "lf"), (RF, "rf"), (RB, "rb"), (LB, "lb")):
        t1, t2 = m.ik(leg, 0.0, m.stance_z_mm())
        sigma = 1 if name in ("lf", "rf") else -1
        js[f"{name}_shoulder"] = -math.degrees(t1)
        js[f"{name}_knee"] = -(math.degrees(t2) - sigma * 90.0)
    return js


# the first rear-up design's "ready" frame: what the legs were doing when he went over
REAR_UP_READY = {"head_pan": 0.0, "head_tilt": -20.0, "tail": 0.0, "lf_shoulder": 50.0, "rf_shoulder": 50.0,
                 "rb_shoulder": -65.0, "lb_shoulder": -65.0, "lf_knee": 49.0, "rf_knee": 49.0, "rb_knee": -43.0,
                 "lb_knee": -43.0}


def start_joints(fall: dict, n: int) -> dict:
    """The joints the reflex held when try ``n`` (1..) of ``fall`` began: the pose he fell in for
    the first (the reflex freezes it; the recordings have no joint angles, so it is taken from
    what he was doing), rc's last frame (as that try was mirrored) for the later ones."""
    if n > 1:
        prev = fall["tries"][n - 2]
        return rc_frames(prev["mirrored"])[-1][0]
    mode = fall["mode_before"]
    if mode == "TRICK":
        return dict(REAR_UP_READY)
    before = fall.get("attitude_before") or [0.0, 0.0]
    if mode == "IDLE" and before[0] < -15.0:        # sitting reads about -27 (nose up)
        return dict(zip(JOINTS, (float(v) for v in POSTURES["sit"])))
    if mode in ("GAIT", "STREAM") or "crawl" in fall["doing"]:
        return stance_joints()
    return dict(zip(JOINTS, (float(v) for v in POSTURES["stand"])))


# ---- a try of rc in the model ------------------------------------------------------------------------
PHASE_ENDS_S = (0.88, 1.42, 1.95)   # just after rc's first, second and third frame (RC_TICKS, the lag)


@dataclass
class Replay:
    label: str
    mirrored: bool
    recorded_righted: bool
    righted: bool                 # the model: upright (the body's test) for LEVEL_S before the check ran out
    rest_err: float               # deg: the model's attitude after settling against the recorded start
    kilo: list                    # the roll angle after each of rc's three frames (PHASE_ENDS_S), Kilo's
    model: list                   # ...and the model's
    torque: float                 # the largest load on a leg servo, kg cm (0.1 s mean)


# Boot 2 was before the right hind shoulder was re-seated (the
# plays since 2026-11-19 read as re-seated [inferred]): its servo zeros are the EEPROM's, where rc's throw takes
# that shoulder to 100 (the joint limit), not 97.
PRE_RESEAT = ("rec-card-b2.krec",)


def label_of(fall: dict, n: int) -> str:
    return f"{fall['file'].replace('rec-card-', '').replace('.krec', '')}@{fall['uptime_s']:.0f}s try {n}"


def replay(fall: dict, n: int, p: D.Params = LYING, ly: Lying | None = None, settle_s: float = 1.0) -> Replay:
    """Try ``n`` (1..) of a recorded fall in the model: from the recorded attitude with the joints
    of start_joints, settled, then rc as the body mirrored it; against the recording."""
    if fall["file"] in PRE_RESEAT:
        p = p.with_(czp=tuple(BodyModel().czp))
    tr = fall["tries"][n - 1]
    rec = np.array(tr["trace"], float)
    up0 = up_of(*tr["start"])
    pr = D.simulate(rc_frames(tr["mirrored"]), p, start=start_joints(fall, n), settle_s=settle_s,
                    t_end=RC_MOVES_S + CHECK_S, R0=r0_for(up0), kin=KinLying(p, ly))
    up = np.array(pr.up)
    ok = np.array([upright(u) for u in up])
    righted = False
    run = 0.0
    for i in range(1, len(ok)):   # as the body judged it: level for LEVEL_S once the moves are over
        run = run + (pr.t[i] - pr.t[i - 1]) if ok[i] and pr.t[i] >= RC_MOVES_S else 0.0
        if run >= LEVEL_S - 1e-9:
            righted = True
            break
    kilo = [roll_angle(up_of(*rec[int(np.argmin(abs(rec[:, 0] - t))), 1:3])) for t in PHASE_ENDS_S]
    model = [roll_angle(up[min(int(np.searchsorted(pr.t, t)), len(pr.t) - 1)]) for t in PHASE_ENDS_S]
    torque = max((v for v, _ in pr.torque.values()), default=0.0)
    return Replay(label=label_of(fall, n), mirrored=tr["mirrored"], recorded_righted=tr["righted"],
                  righted=righted, rest_err=angle(up[0], up0), kilo=kilo, model=model, torque=torque)


def tries(fx: dict | None = None, floor_only: bool = True) -> list[tuple[dict, int]]:
    """The recorded tries of rc as (fall, n): on the floor only (a hand had him in the others: they test
    nothing about the floor; the fixture's "floor": false)."""
    fx = fx or fixture()
    return [(f, t["n"]) for f in fx["falls"] for t in f["tries"] if f.get("floor", True) or not floor_only]


def fixture(path: Path = FIXTURE) -> dict:
    return json.loads(path.read_text())


# ---- falls out of a flight recording -------------------------------------------------------------
def falls_in(path, date: str = "", doing: str = "", owner: str = "nothing reported") -> list[dict]:
    """Every EVENT FELL in a flight recording (.krec) with each try of rc after it, as the
    fixture's "falls" entries: the still attitude each try began in, whether rc was mirrored (the
    body's rule: for roll > 0, flipped on every other try), TELEMETRY through it, how it ended,
    and the picked-up lines of the mind's log around it ("floor": none)."""
    from kilo.logs import flight, proto2
    from kilo.protocol import kilo_protocol as P

    s = flight.load(path)  # (a protocol 2 recording: the body's rc tries, mode RECOVERING)
    ev = [(f.t_us, f.msg) for f in s.frames if f.direction == "rx" and isinstance(f.msg, P.Event)]
    tel = s.telemetry()
    fells = [(t, m.arg) for t, m in ev if m.code == P.EventCode.FELL]
    ends = [(t, "RECOVERED" if m.code == proto2.EVENT_RECOVERED else "RECOVERY_FAILED") for t, m in ev
            if m.code in (proto2.EVENT_RECOVERED, P.EventCode.LYING)]  # (4: protocol 2's RECOVERY_FAILED)
    out = []
    for k, (tf, arg) in enumerate(fells):
        te, how = next(((t, h) for t, h in ends if t > tf), (None, None))
        nxt = fells[k + 1][0] if k + 1 < len(fells) else 1 << 62
        if te is None or te > nxt:
            te, how = min(nxt, tel[-1][0]), "none in the recording"
        before = [(t, m) for t, m in tel if tf - 3_000_000 <= t < tf - 1_500_000]
        hand = [f"{(g.t_us - tf) / 1e6:+.2f} s {g.text[:60]}" for g in s.logs
                if tf - 2_000_000 <= g.t_us <= te + 200_000
                and ("picked_up" in g.text or "picked-up" in g.text or "put_down" in g.text)]
        fall = {"file": Path(path).name, "picked_up_lines": hand, "floor": not any("picked" in h for h in hand),
                "date": date, "mind_build": s.meta.get("mind_build"), "uptime_s": round(s.uptime_s(tf), 2),
                "fell_arg": arg, "doing": doing, "owner": owner,
                "mode_before": proto2.mode_name(before[-1][1].mode) if before else "?",
                "attitude_before": [round(before[-1][1].pitch / 16, 1), round(before[-1][1].roll / 16, 1)]
                if before else None,
                "ended": how, "ended_after_s": round((te - tf) / 1e6, 2), "tries": []}
        seg = [(t, m) for t, m in tel if tf <= t <= te + 200_000]
        i = n = 0
        while i < len(seg):
            if seg[i][1].mode != proto2.MODE_RECOVERING:
                i += 1
                continue
            j = i
            while j < len(seg) and seg[j][1].mode == proto2.MODE_RECOVERING:
                j += 1
            t0, m0 = seg[i]
            p0, r0 = m0.pitch / 16, m0.roll / 16
            mirrored = bool((r0 > 0) ^ (n & 1))
            n += 1
            tr = [(t, m) for t, m in tel if t0 - 400_000 <= t <= min(t0 + 3_000_000, te + 200_000)]
            at_moves = min(tr, key=lambda x: abs(x[0] - (t0 + int(RC_MOVES_S * 1e6))))[1]
            last = seg[j - 1][1]
            moved = None
            kk = j
            while kk < len(seg) and seg[kk][1].mode == P.Mode.FALLEN:
                kk += 1
            if j < kk < len(seg):
                moved = round(angle(up_of(seg[j][1].pitch / 16, seg[j][1].roll / 16),
                                    up_of(seg[kk][1].pitch / 16, seg[kk][1].roll / 16)))
            up_m, up_l = up_of(at_moves.pitch / 16, at_moves.roll / 16), up_of(last.pitch / 16, last.roll / 16)
            g0 = up_of(p0, r0)
            fall["tries"].append({
                "n": n, "starts_after_fell_s": round((t0 - tf) / 1e6, 2), "start": [round(p0, 1), round(r0, 1)],
                "start_gravity": [round(-g0[0], 3), round(-g0[1], 3), round(g0[2], 3)], "start_lying": lying(g0),
                "mirrored": mirrored, "lasted_s": round((seg[j - 1][0] - t0) / 1e6, 2),
                "at_moves_end": [round(at_moves.pitch / 16, 1), round(at_moves.roll / 16, 1)],
                "at_moves_end_lying": lying(up_m), "end": [round(last.pitch / 16, 1), round(last.roll / 16, 1)],
                "end_lying": lying(up_l), "righted": lying(up_l) == "upright", "moved_before_next_try_deg": moved,
                "trace": [[round((t - t0) / 1e6, 2), round(m.pitch / 16, 1), round(m.roll / 16, 1),
                           round(m.rate_pitch / 16), round(m.rate_roll / 16), round(m.rate_yaw / 16)] for t, m in tr]})
            i = j
        out.append(fall)
    return out


def falls_table(fx: dict | None = None) -> str:
    fx = fx or fixture()
    out = []
    for f in fx["falls"]:
        out.append(f"{f['date']}  {f['file']} at {f['uptime_s']:.0f} s: FELL {f['fell_arg']:+d} while {f['doing']} "
                   f"(mode {f['mode_before']}); {f['ended']} after {f['ended_after_s']:.1f} s"
                   + ("" if f.get("floor", True) else "; IN A HAND (" + "; ".join(f["picked_up_lines"])[:70] + ")"))
        for t in f["tries"]:
            moved = t["moved_before_next_try_deg"]
            out.append(f"    try {t['n']}: began {t['start_lying']} (pitch {t['start'][0]:+.0f} roll {t['start'][1]:+.0f}), rc "
                       f"{'mirrored' if t['mirrored'] else 'as written'}: after the moves {t['at_moves_end_lying']}, "
                       f"ended {t['end_lying']}" + (f"; then moved {moved:.0f} deg before the next try"
                                                     if moved else ""))
        if not f["tries"]:
            out.append("    no try: the body does not try from nose or tail down")
    return "\n".join(out)


def kick_replay(p: D.Params = LYING, ly: Lying | None = None) -> tuple[float, float]:
    """Boots 16 and 19's kick in the model from his back (KICK_ROWS): (how far it turned him toward his right
    side past his back at most, deg; the roll angle at the end)."""
    fr = [(dict(zip(JOINTS, (float(v) for v in row))), d, h) for row, (d, h) in zip(KICK_ROWS, KICK_TICKS)]
    total = sum(d + h for _, d, h in fr) * TICK_S
    rest = dict(zip(JOINTS, (float(v) for v in POSTURES["rest"])))
    a = math.radians(KICK_START_ROLL)
    pr = D.simulate(fr, p, start=rest, settle_s=1.0, t_end=total + 1.0, R0=r0_for(np.array([0.0, -math.sin(a),
                    math.cos(a)])), kin=KinLying(p, ly))
    rx = [roll_angle(u) for u in pr.up]
    turn = max(-(((180.0 - x + 180.0) % 360.0) - 180.0) for x in rx)
    return float(turn), float(rx[-1])


# ---- the engine's get-up (kernel/mind/engine/pop.h) in the lying model ------------------------------
@dataclass
class PopRun:
    righted: bool                 # upright (the body's test) for LEVEL_S at the end
    end_roll: float               # the roll angle at the end (0 upright, -90 right side, +-180 back)
    best_to_go: float             # the closest he came to upright through the throwing side, deg
    events: list                  # the gates, as the trick player would log them
    torque: float                 # the largest load on a leg servo, kg cm (0.1 s mean)
    t: np.ndarray = field(default_factory=lambda: np.zeros(0))
    up: np.ndarray = field(default_factory=lambda: np.zeros((0, 3)))


def pop_frames(left: bool = False, windup: float = 0.0, gated: bool = True, pan_sign: float | None = None,
               czp: dict | None = None, as_boot20: bool = False):
    """The engine's get-up as the trick player plays it: (frames as (joints, dur, hold, easing), the gates
    or () for none, mirrored). Without the gates every frame plays at its own time (rc's way); ``pan_sign``
    and ``czp`` as kilo.engine.pop's. ``as_boot20``: as boot 20 played it, built over his right side and
    mirrored as it stood (before 2026-12-02 the engine built both sides with the right legs' reach: over
    his left it asked the left hind shoulder for 97, which its servo stops at 91.3, and the left front for
    -90, which could go to -99)."""
    from kilo import engine as E

    info = E.pop(False if as_boot20 else left, windup, pan_sign, czp)
    if as_boot20:
        info["mirror"] = left
    frames = []
    for js, d, h, ease in info["frames"]:
        if info["mirror"]:
            js = dict(zip(JOINTS, (float(v) for v in mirror(tuple(js[k] for k in JOINTS)))))
        frames.append((js, d, h, ease))
    return frames, (tuple(info["gates"]) if gated else ()), info["mirror"]


def play_pop(start_up: np.ndarray, start_js: Mapping, p: D.Params = LYING, ly: Lying | None = None,
             left: bool = False, windup: float = 0.0, gated: bool = True, after_s: float = 1.5,
             frames=None) -> PopRun:
    """The get-up from attitude ``start_up`` with the joints ``start_js`` (settled first), in the lying model;
    ``frames`` (with ``gated``) instead of the engine's: (frames, gates, mirror)."""
    fr, gates, mir = frames if frames is not None else pop_frames(left, windup, gated)
    total = sum(d + h for _, d, h, _ in fr) * TICK_S + sum(g[4] for g in gates) * TICK_S
    pr = D.simulate(fr, p, start=start_js, settle_s=1.0, t_end=total + after_s, R0=r0_for(start_up),
                    kin=KinLying(p, ly), gates=gates, gate_mirror=mir)
    up = np.array(pr.up)
    rx = np.array([roll_angle(u) for u in up])
    r = -rx if mir else rx
    to_go = np.where(r <= 0, -r, 360.0 - r)
    ok = np.array([upright(u) for u in up])
    n = max(1, int(round(LEVEL_S / 0.02)))
    torque = max((v for v, _ in pr.torque.values()), default=0.0)
    return PopRun(righted=bool(ok[-n:].all()), end_roll=float(rx[-1]), best_to_go=float(to_go.min()),
                  events=[e for e in pr.events if "gate" in e[1]], torque=torque, t=pr.t, up=up)


def roll_angle(u: np.ndarray) -> float:
    """The roll about the long axis, deg: 0 upright, -90 on his right side, +-180 on his back."""
    return math.degrees(math.atan2(-u[1], u[2]))


# ---- the engine's get-up as Kilo played it (boot 20 on) ------------------------------------------------
# Each try of the pop in a flight recording: where he lay, which side it threw him over, the pack, TELEMETRY from the
# throw's start (the "still" gate opening, the mind's log), how close he came and whether he got up.
POPS = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "pops_2026_12.json"
POP_TRACE_S = tuple(round(0.04 * i, 2) for i in range(23))   # 0..0.88 s after the throw began: the push and the catch
POP_PUSH_S = 0.64        # the throw's own push: before the catch's legs move in any recorded try


def to_go_of(roll: float, left: bool) -> float:
    """Degrees still to turn to upright going round through the throwing side (180 on his back, 90 on it)."""
    r = -roll if left else roll
    return -r if r <= 0 else 360.0 - r


def pops_in(path, date: str = "") -> list[dict]:
    """Every try of the engine's get-up in a flight recording (the trick player's and the intent's log lines)."""
    from kilo.logs import flight
    s = flight.load(path)
    tel = s.telemetry()
    logs = [(g.t_us, g.text) for g in s.logs]
    out = []
    for i, (t, text) in enumerate(logs):
        if not text.startswith("trick pop: playing"):
            continue
        left = "mirrored" in text
        g0 = next((tt for tt, x in logs[i + 1:] if x.startswith("trick pop: gate 0")), None)
        said = next((x for tt, x in logs[i + 1:] if x.startswith("intent: get-up try")), "")
        if g0 is None:
            continue
        before = [m for tt, m in tel if tt <= t][-1]
        after = min(tel, key=lambda x: abs(x[0] - (g0 + 2_000_000)))[1]
        trace = [[round((tt - g0) / 1e6, 3), round(m.pitch / 16, 1), round(m.roll / 16, 1), round(m.rate_roll / 16)]
                 for tt, m in tel if g0 - 200_000 <= tt <= g0 + 1_200_000]
        best = min(to_go_of(r, left) for tt, _, r, _ in trace if tt >= 0)
        # the pack: the most it read in the 3 s before the try (lying, the servos holding), the least in the 2 s after
        rest_mv = max((m.batt_mv for tt, m in tel if t - 3_000_000 <= tt <= t), default=0)
        low_mv = min((m.batt_mv for tt, m in tel if t <= tt <= g0 + 2_000_000), default=0)
        out.append({"file": Path(path).name, "date": date, "uptime_s": round(s.uptime_s(t), 2), "left": left,
                    "batt_mv": [int(rest_mv), int(low_mv)],
                    "start": [round(before.pitch / 16, 1), round(before.roll / 16, 1)], "said": said,
                    "best_to_go": round(best, 1),
                    "righted": abs(after.pitch / 16) < LEVEL_DEG and abs(after.roll / 16) < LEVEL_DEG, "trace": trace})
    return out


def pops(path: Path = POPS) -> list[dict]:
    return json.loads(path.read_text())["pops"]


def kilo_pop_to_go(pop: dict) -> list[float]:
    """Kilo's roll still to go at POP_TRACE_S (between TELEMETRY's samples, which come every 40 ms or so, in a
    straight line)."""
    a = np.array(pop["trace"], float)
    tg = np.degrees(np.unwrap(np.radians([to_go_of(r, pop["left"]) for r in a[:, 2]])))
    return [float(x) for x in np.interp(POP_TRACE_S, a[:, 0], tg)]


def push_rate(ts: Sequence[float], to_go: Sequence[float]) -> float:
    """The fastest turn toward upright in the throw's own push (before POP_PUSH_S), deg/s over 40 ms."""
    d = [(to_go[i] - to_go[i + 1]) / (ts[i + 1] - ts[i]) for i in range(len(ts) - 1) if ts[i + 1] <= POP_PUSH_S]
    return max(d) if d else 0.0


def pop_replay(pop: dict, p: D.Params = LYING, ly: Lying | None = None) -> dict:
    """A recorded try of the get-up in the model: from where he lay, the joints in REST ("REST first"), the
    same side, the full wind-up, the poses as boot 20 played them (pop_frames as_boot20); his roll to go at
    POP_TRACE_S from the throw's start."""
    rest = dict(zip(JOINTS, (float(v) for v in POSTURES["rest"])))
    r = play_pop(up_of(*pop["start"]), rest, p, ly, frames=pop_frames(pop["left"], 1.0, as_boot20=True))
    t0 = next((e[0] for e in r.events if e[1].startswith("gate 0")), 0.82)
    rx = [roll_angle(u) for u in r.up]
    tg = [to_go_of(rx[min(int(np.searchsorted(r.t, t0 + t)), len(rx) - 1)], pop["left"]) for t in POP_TRACE_S]
    return {"to_go": [round(x) for x in tg], "righted": r.righted, "best": round(r.best_to_go),
            "push": round(push_rate(POP_TRACE_S, tg))}


# ---- the model against every recorded floor try --------------------------------------------------------
def check(workers: int = 4) -> dict:
    """The one model against what was recorded on the floor: rc's six floor tries (upright or not, the roll
    after each of its poses), the slow kick of boots 16 and 19 (how far it turned him, where he ended), and
    each recorded try of the pop (POPS: upright or not, the closest he came, the fastest turn in the push, the
    roll still to go through the throw against Kilo's, 40 ms at a time)."""
    import multiprocessing as mp
    with mp.get_context("fork").Pool(workers) as pool:
        rc = pool.starmap(replay, tries(), chunksize=1)
        kick = pool.apply_async(kick_replay)
        pr = pool.map(pop_replay, pops(), chunksize=1)
        turn, end = kick.get()
    out = {"rc": rc, "kick": (turn, end), "pops": []}
    for x, pp in zip(pr, pops()):
        k = kilo_pop_to_go(pp)
        rms = float(np.sqrt(np.mean([(a - b) ** 2 for a, b in zip(x["to_go"], k)])))
        out["pops"].append({**x, "said": pp["said"], "left": pp["left"], "kilo_righted": pp["righted"],
                            "kilo_best": pp["best_to_go"], "kilo_push": round(push_rate(POP_TRACE_S, k)),
                            "rms": round(rms, 1)})
    return out


def check_table(c: dict) -> str:
    out = ["rc's floor tries (the roll after each of its poses: 0 upright, -90 right side, +-180 back):",
           "  try                 rc        Kilo                  model                 Kilo     model    lay  torque"]
    for r in c["rc"]:
        f3 = lambda v: " ".join(f"{x:+5.0f}" for x in v)  # noqa: E731
        out.append(f"  {r.label:19s} {'mirrored' if r.mirrored else 'as is   '}  {f3(r.kilo)}   {f3(r.model)}   "
                   f"{'up  ' if r.recorded_righted else 'down'}     {'up  ' if r.righted else 'down'}   "
                   f"{r.rest_err:4.0f} {r.torque:5.2f}")
    turn, end = c["kick"]
    out.append(f"the slow kick (boots 16, 19; Kilo turned {KICK_TURN_DEG[0]:g}-{KICK_TURN_DEG[1]:g} deg and rolled back): "
               f"the model turns him {turn:.0f} deg, ends at roll {end:+.0f}")
    out.append("the pop's tries (to go: degrees short of upright through the throwing side):")
    for x in c["pops"]:
        out.append(f"  over his {'left ' if x['left'] else 'right'}: Kilo {'up' if x['kilo_righted'] else 'down'}, "
                   f"best {x['kilo_best']:.0f} to go, push {x['kilo_push']} deg/s; the model "
                   f"{'up' if x['righted'] else 'down'}, best {x['best']}, push {x['push']} deg/s; through the throw "
                   f"{x['rms']} deg rms off Kilo's")
    return "\n".join(out)


# ---- the get-up on the model, from each recorded start --------------------------------------------------
# Starts as the recordings show him lying (TELEMETRY pitch and roll; the joints REST, as "REST first" leaves them):
# on his back as on boot 2 (rc got him up) and boots 19 and 20 (the slow kick did not; the pop did on its second
# try), on each side as on boot 8.
POP_STARTS = (("on his back (boot 2)", -172.7, -177.4), ("on his back (boots 19, 20)", -179.0, 177.0),
              ("on his right side (boot 8)", 179.0, -116.0), ("on his left side (boot 8)", 177.0, 118.0))
# What is compared, per start and per side thrown over:
#   "pop"           the engine's get-up as the player plays it (the gates);
#   "no gates"      the same poses at their own times (rc's way: the catch at a fixed moment);
#   "head unknown"  the gates, the head's turn as the engine makes it when which way it looks is not known
#                   ([model.head] pan_sign 0: no more than clears the front legs either way);
#   "left hind 97"  the gates, the left hind shoulder reaching 97 as the right does (its servo zero 6 degrees
#                   further round: re-seated or recalibrated; today its pulse window stops it at 91.3)
POP_CASES = ("pop", "no gates", "head unknown", "left hind 97")
LB_97_CZP = 76           # [model.servo] czp of joint 11 that ends its window at 97 (Kilo's: 82, which ends it at 91.3)


def _pop_job(a) -> dict:
    sname, pitch, roll, case, windup, left = a
    p, ly = LYING, None
    up0 = up_of(pitch, roll)
    rest = dict(zip(JOINTS, (float(v) for v in POSTURES["rest"])))
    czp = None
    if case == "left hind 97":  # the servo and the engine's model both: the engine builds the throw to its reach
        p = p.with_(czp=tuple(LB_97_CZP if j == 11 else c for j, c in enumerate(p.czp)))
        czp = {11: LB_97_CZP}
    frames = pop_frames(left, windup, gated=case != "no gates", pan_sign=0.0 if case == "head unknown" else None,
                        czp=czp)
    r = play_pop(up0, rest, p, ly, frames=frames)
    return {"start": sname, "case": case, "windup": windup, "left": left, "righted": r.righted,
            "end": round(r.end_roll), "best": round(r.best_to_go), "torque": round(r.torque, 2),
            "gates": [e[1] for e in r.events]}


def pop_check(workers: int = 4, windups=(0.0,), cases=POP_CASES, sides=(False, True)) -> list[dict]:
    """The get-up from every POP_STARTS over each side on the model, for each case (POP_CASES) and wind-up."""
    import multiprocessing as mp
    jobs = [(sn, pt, roll, c, w, left) for sn, pt, roll in POP_STARTS for c in cases for w in windups
            for left in sides]
    with mp.get_context("fork").Pool(workers) as pool:
        return pool.map(_pop_job, jobs, chunksize=1)


def pop_table(rows: list[dict]) -> str:
    out = []
    for case in dict.fromkeys(r["case"] for r in rows):
        for w in sorted({r["windup"] for r in rows}):
            sel = [r for r in rows if r["case"] == case and r["windup"] == w]
            if not sel:
                continue
            out.append(f"{case} (wind-up {w:g}): upright in {sum(r['righted'] for r in sel)} of {len(sel)} runs; "
                       f"leg servos at most {max(r['torque'] for r in sel):.2f} kg cm")
            for sn, _, _ in POP_STARTS:
                for left in (False, True):
                    for r in (r for r in sel if r["start"] == sn and r["left"] == left):
                        out.append(f"    {sn:27s} over his {'left ' if left else 'right'} "
                                   f"{'up  ' if r['righted'] else 'down'} best {r['best']:>4} to go; "
                                   f"{', '.join(r['gates'])}")
    out.append("(best: the closest he came to upright through the throwing side, deg)")
    return "\n".join(out)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(prog="python -m kilo.tricks.righting", description=__doc__.split("\n\n")[0])
    ap.add_argument("--check", action="store_true", help="the model against every recorded floor try")
    ap.add_argument("--pop", action="store_true", help="the engine's get-up from each recorded start on the model")
    ap.add_argument("--falls", action="store_true", help="every recorded fall and each try of rc after it")
    ap.add_argument("--pops", nargs="+", metavar="FILE.krec", help="instead: the get-up's tries in these flight "
                    "recordings as JSON (POPS's entries)")
    ap.add_argument("--extract", nargs="+", metavar="FILE.krec",
                    help="instead: the falls in these flight recordings as JSON (the fixture's entries), to add to "
                         "mind/tests/fixtures/falls_*.json with the date, what he was doing and what you saw")
    ap.add_argument("--date", default="")
    ap.add_argument("--doing", default="")
    ap.add_argument("--saw", default="nothing reported", help="with --extract: what the owner saw")
    ap.add_argument("--workers", type=int, default=4)
    a = ap.parse_args(argv)
    if a.pops:
        out = [p for path in a.pops for p in pops_in(path, a.date)]
        json.dump({"pops": out}, sys.stdout, separators=(",", ":"))
        print()
        return 0
    if a.extract:
        falls = [f for path in a.extract for f in falls_in(path, a.date, a.doing, a.saw)]
        json.dump({"falls": falls}, sys.stdout, separators=(",", ":"))
        print()
        print(falls_table({"falls": falls}), file=sys.stderr)
        return 0
    if a.check:
        print(check_table(check(a.workers)))
    if a.pop:
        print(pop_table(pop_check(a.workers, windups=(1.0, 0.0))))
    if a.falls or not (a.check or a.pop):
        print(falls_table())
    return 0


if __name__ == "__main__":
    sys.exit(main())
