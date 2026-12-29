"""The movement engine, seen from the laptop: its walks, its moves, the one predictor and the rest finder.

The engine is written once, in C++ (kernel/mind/engine); this calls it through the core library (kilo.core)
and gives its answers as Python values: a walk's ticks (``plan``, ``Walk``), the moves it makes as
kilo.tricks.model.Trick with what it says of them (``paw_wash``, ``stretch``, ``pee``, ``pop``, ``rear``,
``posture``, ``skill``), what the predictor says a move does (``predict``), and where he comes to rest
(``rest``, ``follow``, ``tripod``). ``body``: the model to do it on, a BodyModel (None: the one model); a study
changes it with ``dataclasses.replace``.

``pack_pose_feet`` packs a POSE of four feet, as the walker sends them (the body's tests use it).
"""

from __future__ import annotations

import ctypes as C
import math
from dataclasses import dataclass, replace

from kilo import core
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_protocol as P
from kilo.tricks.model import CANONICAL, JOINT_SLOTS, Easing, Keyframe, Posture, Trick

HEAD_IDLE = -32768  # a POSE head value: left to IDLE
POSTURE_CODE = {"stand": P.Posture.STAND, "sit": P.Posture.SIT, "rest": P.Posture.REST}
SERVOS = {"asked": 0, "calibrated": 1}  # kernel/mind/engine/rest.h Servos
BODY = BodyModel()
MAX_FRAMES = len(core.struct("kc_trick")().dur)  # of one move (tricks/model.h kMaxFrames)


def _on(body: BodyModel | None):
    return (body or BODY).on_the_pi()


def _new(name: str):
    return core.struct(name)()


# ---- the walks ---------------------------------------------------------------------------------------
@dataclass
class Row:
    """One tick of the engine's plan: feet in mm (LF RF RB LB), the attitude it predicts (degrees)."""
    tick: int
    support: int
    lifting: int
    x: list
    z: list
    pitch: float
    roll: float
    plan_pitch: float
    plan_roll: float
    margin: float
    lean_dx: float
    lean_roll: float


def _row(t) -> Row:
    return Row(t.tick, t.support, t.lifting, [q / 4 for q in t.xq], [q / 4 for q in t.zq], t.pitch, t.roll,
               t.plan_pitch, t.plan_roll, t.margin, t.lean_dx, t.lean_roll)


def _number(what: str, name: str) -> int:
    i = getattr(core.lib(), f"kc_find_{what}")(name.encode())
    if i < 0:
        raise ValueError(f"no {what} {name!r}")
    return i


class Walk:
    """A walk planned tick by tick (kernel/mind/engine/solve.h), with no body. ``at``: what changes when, as
    (tick, what[, value]): speed, steer, dir, gait, stop, halt. ``hold``: with the heading hold
    (kernel/mind/engine/heading.h) in the loop, starting from the own turn ``learned`` (deg/s, + left).
    ``study``: the gait's or the solver's numbers changed ({name: value}: the spec's [loops.gaits], that gait's, and
    [loops.walk])."""

    def __init__(self, gait: str, speed: float | None = None, direction: str = "forward", steer: float = 0.0,
                 at=(), hold: bool = False, learned: float = 0.0, study: dict | None = None,
                 body: BodyModel | None = None):
        self.so = core.lib()
        g = _number("gait", gait)
        ask = _new("kc_walk_ask")
        ask.gait, ask.dir, ask.speed, ask.steer = g, _number("direction", direction), -1 if speed is None else speed, steer
        ask.hold, ask.learned_dps = hold, learned
        for k, v in (study or {}).items():
            m = body or BODY
            if hasattr(m.gaits, k):
                own = list(getattr(m.gaits, k))
                own[g] = type(own[g])(v)
                body = replace(m, gaits=replace(m.gaits, **{k: tuple(own)}))
            elif hasattr(m.walk, k):
                body = replace(m, walk=replace(m.walk, **{k: type(getattr(m.walk, k))(v)}))
            else:
                raise ValueError(f"neither the gait nor the solver has a {k!r}")
        self.w = self.so.kc_walk_new(_on(body), C.byref(ask))
        self.at = sorted(at, key=lambda a: a[0])
        self.t = 0
        self.last = None

    def _change(self, what: str, value=None) -> None:
        if what in ("dir", "gait"):
            getattr(self.so, f"kc_walk_{what}")(self.w, _number("direction" if what == "dir" else what, value))
        elif what in ("speed", "steer"):
            getattr(self.so, f"kc_walk_{what}")(self.w, float(value))
        elif what in ("stop", "halt"):
            getattr(self.so, f"kc_walk_{what}")(self.w)
        else:
            raise ValueError(f"a walk has no {what!r} to change")

    def next(self, yaws=()) -> Row | None:
        """The next tick (None: the walk is over); ``last`` has all of it (the hold's trim, heading, learned
        and plan_dps too). ``yaws``: the gyro's yaw rates since the last tick (deg/s, + left, less the offset;
        one per 20 ms), for the hold."""
        while self.at and self.at[0][0] <= self.t:
            self._change(*self.at.pop(0)[1:])
        t = _new("kc_tick")
        if not self.so.kc_walk_next(self.w, core.floats(yaws), len(yaws), C.byref(t)):
            return None
        self.t += 1
        self.last = t
        return _row(t)

    def stats(self) -> dict:
        """holds, catches, waits, min_margin, and done_tick (None: still walking)."""
        s = _new("kc_walk_stats")
        self.so.kc_walk_stats_of(self.w, C.byref(s))
        d = core.as_dict(s)
        return dict(d, done_tick=None if d["done_tick"] < 0 else d["done_tick"])

    def __del__(self):
        if getattr(self, "w", None):
            self.so.kc_walk_free(self.w)
            self.w = None


def plan(gait: str, speed: float | None = None, ticks: int = 600, at=(), direction: str = "forward",
         steer: float = 0.0, study: dict | None = None) -> tuple[list[Row], dict, int | None]:
    """The engine's walk: its ticks, its stats (holds, catches, waits, min_margin) and the tick it was
    done (None: still walking after ``ticks``). ``at`` and ``study`` as Walk's."""
    w = Walk(gait, speed, direction, steer, at, study=study)
    rows = []
    while len(rows) < ticks and (r := w.next()) is not None:
        rows.append(r)
    s = w.stats()
    return rows, s, s.pop("done_tick")


def pack_pose_feet(epoch: int, tick: int, x_mm, z_mm, pitch_a16: int, roll_a16: int, support: int) -> bytes:
    """A POSE key in foot mode: every leg a foot (x, z in mm, per leg LF RF RB LB, sent in quarter
    mm), the head left to IDLE, flags 0."""
    q = [int(round(v * 4)) for pair in zip(x_mm, z_mm) for v in pair]
    return P.Pose._FMT.pack(epoch, tick & 0xFFFF, 0, *q, HEAD_IDLE, HEAD_IDLE, HEAD_IDLE, pitch_a16, roll_a16, support)


# ---- the moves ---------------------------------------------------------------------------------------
def _frames(t) -> tuple[Keyframe, ...]:
    out = []
    for i in range(t.n):
        a: list = [None] * JOINT_SLOTS
        for j, v in zip(CANONICAL, t.ang[i * core.JOINTS:(i + 1) * core.JOINTS]):
            a[j] = None if v == -128 else v
        out.append(Keyframe(tuple(a), dur=t.dur[i], hold=t.hold[i], easing=Easing(t.flags[i] & 3)))
    return tuple(out)


def _trick(name: str, t, **kw) -> Trick:
    d = dict(loop_start=t.loop_start, loop_end=t.loop_end, repeats=t.repeats, end_posture=Posture(t.end_posture),
             expected_roll=t.exp_roll, expected_pitch=t.exp_pitch, stop_ticks=t.stop_ticks, fall_ok=bool(t.fall_ok))
    return Trick(name, _frames(t), **{**d, **kw})


def _made(call: str, says_type: str, body, *args) -> tuple:
    """(the trick's struct, what the engine says of it, made)"""
    t, says = _new("kc_trick"), _new(says_type)
    ok = getattr(core.lib(), call)(_on(body), *args, C.byref(t), C.byref(says))
    return t, core.as_dict(says), bool(ok)


def _must(made: tuple, what: str) -> tuple:
    t, says, ok = made
    if not ok:
        raise ValueError(f"the engine makes no {what}: {says['why']}")
    del says["why"]
    return t, says


def paw_wash(tempo: float = 1.0, strokes: int = 3, base: str = "stand", body: BodyModel | None = None):
    """The paw wash (kernel/mind/engine/paw.h: the left paw lifted on three feet, the face washed with it)
    from ``base`` (stand; sit: up to STAND first and back down after), and the lean it chose:
    (trick, {lean_dx, lean_roll, margin})."""
    t, says = _must(_made("kc_paw_wash", "kc_lean", body, tempo, strokes, POSTURE_CODE[base]), "paw wash")
    return _trick("paw_wash" if base == "stand" else "paw_wash_sit", t), says


def stretch(base: str = "stand", tempo: float = 1.0, depth: float = 1.0, body: BodyModel | None = None):
    """The stretch (kernel/mind/engine/stretch.h: front down, rear up, held, the shake, back) from and back
    to ``base`` (stand or sit): (trick, {shake_from})."""
    t, says = _must(_made("kc_stretch", "kc_stretch_says", body, tempo, depth, POSTURE_CODE[base]), "stretch")
    return _trick(f"stretch_{base}", t), says


def pee(base: str = "stand", tempo: float = 1.0, twitches: int = 2, body: BodyModel | None = None):
    """The pee (kernel/mind/engine/pee.h: the weight onto three feet, the right hind leg lifted, held, the
    tail twitching, back) from and back to ``base`` (stand or sit): (trick, {lean_dx, lean_roll, margin,
    prediction: predict()'s of it from there})."""
    t, says = _must(_made("kc_pee", "kc_lean", body, tempo, twitches, POSTURE_CODE[base]), "pee")
    return _trick(f"pee_{base}", t), dict(says, prediction=_predict(t, base, False, body))


def skill(name: str, at: str | None = None, body: BodyModel | None = None):
    """One of the original's tricks as the engine makes it for the laptop (kernel/mind/engine/skill.h, from
    and back to posture ``at``, None: its own) and the one predictor's view of it from there: (the trick, its finite loop written out;
    predict()'s dict)."""
    t, why = _new("kc_trick"), C.create_string_buffer(160)
    if not core.lib().kc_skill(_on(body), name.encode(), -1 if at is None else POSTURE_CODE[at], C.byref(t), why):
        raise ValueError(f"the engine makes no {name}: {why.value.decode()}")
    own = next(k for k, v in POSTURE_CODE.items() if v == t.end_posture)
    pred = _predict(t, own, False, body)
    frames = _frames(t)
    if t.repeats > 1:
        a, b = t.loop_start, t.loop_end + 1
        frames = frames[:b] + frames[a:b] * (t.repeats - 1) + frames[b:]
    return Trick(name, frames, end_posture=Posture(t.end_posture)), pred


def pop(left: bool = False, windup: float = 0.0, start: tuple[float, float] | None = None,
        body: BodyModel | None = None) -> dict:
    """The get-up (kernel/mind/engine/pop.h): its three poses as built (over his right side;
    the player mirrors them for the left; every angle what the servo that plays it reaches) and its gates:
    {frames: [(joints dict, dur, hold, easing)], gates: [(frame, kind, past_deg, lead_ms, max_ticks)],
    mirror, throw_ticks, head_clear, lead_ms, lie (where the model has him lying at the start: TELEMETRY pitch,
    roll), attitudes (TELEMETRY pitch and roll the model predicts at each pose, as built), load (kgcm, joint,
    frame: the most a leg servo carries; past_s: ``predict``'s)}. ``start``: where he lies (TELEMETRY pitch, roll; default on
    his back)."""
    b = body or BODY
    lie = (b.on_back_pitch_deg, b.on_back_roll_deg) if start is None else start
    t, s = _must(_made("kc_pop", "kc_pop_says", body, int(left), windup, *lie), "get-up")
    return {"mirror": bool(s["mirror"]), "throw_ticks": s["throw_ticks"], "head_clear": s["head_clear"],
            "lead_ms": s["lead_ms"], "lie": (s["lie_pitch"], s["lie_roll"]),
            "frames": [({k: float(v) for k, v in f.joints.items()}, f.dur, f.hold, int(f.easing)) for f in _frames(t)],
            "gates": [(t.gate_frame[i], t.gate_kind[i], t.gate_past_a16[i] / 16, t.gate_lead_ms[i], t.gate_max_ticks[i])
                      for i in range(t.n_gates)],
            "load": {"kgcm": s["load_kgcm"], "joint": s["load_joint"], "frame": s["load_frame"], "past_s": _past(s["past_s"])},
            "attitudes": list(zip(s["pitch"], s["roll"]))[:t.n]}


def rear(tempo: float = 1.0, pitch_max: float | None = None, paw: bool = True, body: BodyModel | None = None):
    """The rear-up (kernel/mind/engine/rear.h) and what the engine says of it: (trick, info), info the struct
    kc_rear_says (kernel/host/core/core.h) by name, with ``top`` (the stand: pitch (TELEMETRY nose up),
    top_margin, sh, kn (the hind servos' kg cm there) ...: the same numbers), ``land`` each frame's landing
    frame (None: the straight line to STAND), ``loads`` each frame's most, ``names``, ``predicted``
    (TELEMETRY nose up at each frame's end) and watch: {from, until, stop_ticks}. None and {why} when the
    engine makes none."""
    t, s, ok = _made("kc_rear", "kc_rear_says", body, tempo, -1.0 if pitch_max is None else pitch_max, int(paw))
    if not ok:
        return None, {"why": s["why"]}
    names, land = s.pop("names"), s.pop("land")
    info = dict(s, top=s, pawed=bool(s["pawed"]),
                watch={"from": t.watch_from, "until": t.watch_until, "stop_ticks": t.stop_ticks},
                names=[names[16 * i:16 * i + 16].split("\0")[0] for i in range(t.n)],
                predicted=s["predicted"][:t.n], land=[None if f == 255 else f for f in land[:t.n]],
                loads=s["frame_load"][:t.n])
    return _trick("rear_up", t), info


def posture(frm: str | tuple, to: str, tempo: float = 1.0, body: BodyModel | None = None):
    """The move (kernel/mind/engine/posture.h) from ``frm`` (stand, sit, rest, or eleven joint angles in the
    tricks' canonical order) to ``to`` (stand, sit, rest): (trick, {margin, direct, via, stages, plan, refused:
    the ways the predictor says tip him, least_bad: none that keeps his weight inside holds, and this goes least
    wrong, exp_pitch, exp_roll}); (None, {why}) when no trick can be made of it."""
    t, s, ok = _made("kc_posture", "kc_posture_says", body, _joints(frm), POSTURE_CODE[to], tempo)
    if not ok:
        return None, {"why": s["why"]}
    via = next((k for k, v in POSTURE_CODE.items() if v == s["via"]), "-")
    return _trick(f"be_{to}", t), dict(s, via=via, exp_pitch=t.exp_pitch, exp_roll=t.exp_roll)


# ---- the predictor and the rest finder -----------------------------------------------------------------
def _joints(pose):
    """Eleven angles for a call: a posture's name, eleven angles in canonical order, or None (none)."""
    if pose is None:
        return None
    return core.floats(P.POSTURE_ANGLES[pose] if isinstance(pose, str) else pose)


def _past(flat) -> list[list[float]]:
    """How long each group of servos (P.ServoGroup) carries more than each of [model.servo] load_levels_kgcm (s)."""
    n = len(P.MODEL_SERVO_LOAD_LEVELS_KGCM)
    return [list(flat[i:i + n]) for i in range(0, len(flat), n)]


def _predict(t, start, mirror: bool, body: BodyModel | None) -> dict:
    o = _new("kc_prediction")
    if not core.lib().kc_predict(_on(body), C.byref(t), _joints(start), int(mirror), C.byref(o)):
        return {"failed": True, "frames": []}
    d = core.as_dict(o)
    per = [d.pop(k) for k in ("pitch", "roll", "wide", "four_feet", "tripod", "support", "knot_u", "knot_pitch",
                              "knot_roll")]
    room = d.pop("room")
    d["past_s"] = _past(d["past_s"])
    d.update(tips=bool(d["tips"]), rocks=bool(d["rocks"]), rock_why=d["rock_why"] or None, why=d["why"] or "-")
    d["frames"] = [{"pitch": p, "roll": r, "wide": w, "four_feet": bool(ff), "tripod": bool(tri), "support": s,
                    "knot": (u, kp, kr) if u > 0 else None, "room": tuple(room[4 * f:4 * f + 4])}
                   for f, (p, r, w, ff, tri, s, u, kp, kr) in enumerate(zip(*per)) if f < o.n]
    return d


def predict(frames, start=None, mirror: bool = False, body: BodyModel | None = None) -> dict:
    """What the one predictor (kernel/mind/engine/predict.h, the one the trick player watches every move
    with) says a move does to his attitude: ``frames`` a list of (dur, hold, flags, eleven whole-degree angles
    in canonical order, -128 unchanged), from ``start`` (stand, sit, rest, eleven angles, or None: frame 0's own
    rest), mirrored as it would play. {tips, why, rocks, rock_why, drop, margin, edge, spread, load_kgcm, over_s,
    past_s (a list of seconds per group of servos, P.ServoGroup, by load level), steps, ..., frames: [{pitch, roll, wide, four_feet, knot, tripod, support, room}]} (TELEMETRY degrees: pitch
    nose down +, roll right side up +; knot: the move's bend (how far along, pitch, roll) or None; room: how far
    he can be tipped each way before his centre of mass is over the edge, roll growing, falling, pitch growing,
    falling)."""
    t = _new("kc_trick")
    if not 0 < len(frames) <= len(t.dur):
        raise ValueError(f"a move has 1 to {len(t.dur)} frames, not {len(frames)}")
    t.n = len(frames)
    for i, (dur, hold, flags, angles) in enumerate(frames):
        t.dur[i], t.hold[i], t.flags[i] = max(1, min(255, int(dur))), max(0, min(255, int(hold))), int(flags)
        t.ang[i * core.JOINTS:(i + 1) * core.JOINTS] = [int(a) for a in angles]
    return _predict(t, start, mirror, body)


def keys(trick: Trick, attitudes, supports) -> list[tuple[int, P.Pose]]:
    """The keys of a move as the player sends them (kernel/mind/tricks/model.h KeySeq, state/moment.h pose_key): (tick from
    the play's first, the POSE, its epoch and tick 0) each. ``attitudes``: TELEMETRY's (pitch, roll) at each frame's end,
    ``supports``: what he stands on there."""
    t = _new("kc_trick")
    t.n = len(trick.frames)
    for i, f in enumerate(trick.frames):
        w = f.to_wire()
        t.dur[i], t.hold[i], t.flags[i] = w.dur, w.hold, int(w.flags)
        t.ang[i * core.JOINTS:(i + 1) * core.JOINTS] = list(w.ang)
    size, cap = len(P.Pose().pack()), 3 * t.n
    raw, at = C.create_string_buffer(size * cap), (C.c_int32 * cap)()
    n = core.lib().kc_keys(C.byref(t), core.floats(p for p, _ in attitudes), core.floats(r for _, r in attitudes), bytes(int(s) for s in supports), raw, at, cap)
    return [(at[i], P.Pose.unpack(raw.raw[i * size:(i + 1) * size])) for i in range(n)]


def limit(past_s, rows=None, body: BodyModel | None = None) -> dict:
    """What the recorded plays say of a servo load (``predict``'s past_s; kernel/mind/limits/limits.h): {says:
    P.LimitSays, group: P.ServoGroup, held, gave, thin (shown by few plays), kgcm, asks_s}. rows: (group, gave, plays, past_s) in place of the
    spec's evidence."""
    given = (core.struct("kc_load_row") * max(1, len(rows or ())))()
    for to, (group, gave, plays, past) in zip(given, rows or ()):
        to.group, to.gave, to.plays, to.past_s[:] = int(group), int(gave), plays, past
    flat = [x for g in past_s for x in g]
    o = _new("kc_limit_says")
    core.lib().kc_limit(_on(body), (C.c_float * len(flat))(*flat), given, -1 if rows is None else len(rows), C.byref(o))
    d = core.as_dict(o)
    return dict(d, says=P.LimitSays(d["says"]), group=P.ServoGroup(d["group"]), thin=bool(d["thin"]))


def move_of(played: str) -> tuple[str, int, bool]:
    """Which move a play of this name is (kernel/mind/tricks/model.h move_of): the name it is asked for by, its design number
    (0: a move with none), and whether it is a move's name at all."""
    design, known = C.c_int(), C.c_int()
    move = core.lib().kc_move_of(played.encode(), C.byref(design), C.byref(known))
    return move.decode(), design.value, bool(known.value)


def balance(move: str, start: int, tips: bool = False, in_a_corner: bool = False) -> dict:
    """What the recorded plays of the body he has say of his balance in ``move`` in its design now, begun in posture ``start``:
    {says, held, gave (the plays that failed: he fell, or was stopped off balance), thin}. tips, in_a_corner: the predictor's
    word (``predict``'s tips, tip_model > 0)."""
    o = _new("kc_limit_says")
    core.lib().kc_balance(move.encode(), int(start), int(tips), int(in_a_corner), C.byref(o))
    d = core.as_dict(o)
    return {"says": P.LimitSays(d["says"]), "held": d["held"], "gave": d["gave"], "thin": bool(d["thin"])}


def expected(balance_says: int, load_says: int, goes_over: bool) -> Any:
    """How a move is to end (P.MoveExpects) by what his plays say of his balance in it and of his servos (``balance``, ``limit``) and
    whether the model has him go over (kernel/mind/engine/check.h expected())."""
    return P.MoveExpects(core.lib().kc_expected(int(balance_says), int(load_says), int(goes_over)))


def tripod(angles, body: BodyModel | None = None) -> dict:
    """The hind feet and tail tripod's statics of eleven joint angles (canonical order; kernel/mind/engine/
    rear.h tripod()): {pitch, hip_h, ..., sh, kn, given, room}."""
    o = _new("kc_tripod_says")
    core.lib().kc_tripod(_on(body), core.floats(angles), C.byref(o))
    return core.as_dict(o)


def rest(angles, servos: str = "calibrated", start_pitch: float | None = None, start_R=None,
         body: BodyModel | None = None) -> dict:
    """Where the rest finder (kernel/mind/engine/rest.h) puts the body for joint ``angles`` (eleven, canonical
    order, degrees), with the servos ``asked`` (no pulse clamp) or ``calibrated`` (Kilo's
    calibration): pitch (nose up +), roll (left side down +), margin,
    com_h, topples, drop, R (body to world, nine by rows), telemetry (pitch, roll), contacts, and what the legs
    carry there (leg_load): hind and front (grams on the pair's feet, each shoulder's and knee's servo in kg
    cm) and clear (the front paws above the floor). Started level, or pitched ``start_pitch`` nose up, or from
    the orientation ``start_R``."""
    if start_pitch is not None:
        c, s = math.cos(math.radians(start_pitch)), math.sin(math.radians(start_pitch))
        start_R = (c, 0, -s, 0, 1, 0, s, 0, c)
    o = _new("kc_rest_says")
    core.lib().kc_rest(_on(body), SERVOS[servos], core.floats(angles),
                       None if start_R is None else core.floats(start_R), C.byref(o))
    d = core.as_dict(o)
    return dict(d, telemetry=(d["tel_pitch"], d["tel_roll"]), contacts=core.points_in(d["contacts"]),
                hind=tuple(d["hind"]), front=tuple(d["front"]))


def follow(a, b, R, servos: str = "calibrated", deg_per_sample: float = 2.0, body: BodyModel | None = None) -> dict:
    """The straight move in joint space from angles ``a`` to ``b``, each rest from the one before, from the
    orientation ``R`` (kernel/mind/engine/rest.h follow, Along): {margin, share_margin, drop, contacts, roll_max,
    pitch_lo, pitch_hi, load_hi, load_joint, samples, R: where it ends}."""
    r, o = core.floats(R), _new("kc_along")
    core.lib().kc_follow(_on(body), SERVOS[servos], core.floats(a), core.floats(b), r, deg_per_sample, C.byref(o))
    d = core.as_dict(o)
    return dict(d, contacts=core.points_in(d["contacts"]), R=list(r))


# ---- what the mind judges as it runs, over a recording (kernel/host/core/replay.cpp) ------------------
def servo_s(body: BodyModel | None = None) -> float:
    """How long after a key the servos are there (s): their dead time and lag (kernel/mind/watch/stages.h)."""
    return core.lib().kc_servo_s(_on(body))


def walk_error(readings, body: BodyModel | None = None) -> dict | None:
    """The model's error over a walk's readings (kernel/mind/learn/walk_error.h: its offset, lag and spike);
    None with too few. ``readings``: (tick unwrapped, measured pitch, roll, predicted pitch, roll, the board's
    correction pitch, roll), degrees."""
    rs = list(readings)
    a = (core.struct("kl_walk_reading") * len(rs))(*rs)
    o = _new("kl_walk_error")
    if not core.lib().kl_walk_error_of(_on(body), a, len(rs), C.byref(o)):
        return None
    return {k: None if v != v else round(v, 2) for k, v in core.as_dict(o).items()}


def lag_ticks(readings, max_ticks: int = 25, body: BodyModel | None = None) -> tuple[float | None, float | None]:
    """How many ticks (0 to max_ticks) a measured angle comes after the predicted one, and the correlation there
    (kernel/mind/learn/lag.h likest); (None, None) while the prediction hardly moves, or when they are most alike at either
    end. ``readings``: (tick unwrapped, measured, predicted), degrees."""
    a = (core.struct("kl_walk_reading") * len(readings))(*((t, 0, m, 0, p, 0, 0) for t, m, p in readings))
    k, q = C.c_double(), C.c_double()
    if not core.lib().kl_walk_lag(_on(body), a, len(a), max_ticks, C.byref(k), C.byref(q)):
        return None, None
    return round(k.value, 2), round(q.value, 2)


def lies(pitch: float, roll: float, body: BodyModel | None = None) -> str:
    """The state Kilo's attitude (TELEMETRY degrees) names when he is still (kernel/mind/intent/estimate.h):
    "STANDING", "ON_BACK", "UNKNOWN" ..."""
    return core.lib().kc_lies(_on(body), pitch, roll).decode()


def fallen(pitch: float, roll: float) -> bool:
    """On a side, his back or an end at this attitude (kernel/mind/intent/table.h fallen())."""
    return lies(pitch, roll).startswith("ON_")


def roll_to_go(roll: float, left: bool) -> float:
    """Degrees still to turn to upright going round through the side the get-up throws over (180 on his back)."""
    return core.lib().kc_roll_to_go(roll, int(left))


def floor_mm(tilt_down_deg: float) -> float:
    """The distance from which a reading is the floor, the beam tilted down this much (kernel/mind/perception/range.h
    Range::floor_from); 0: the floor is not in view."""
    return core.lib().kc_floor_mm(tilt_down_deg)


def changed(body: BodyModel | None = None, **kw) -> BodyModel:
    """The model with fields changed for a study, a part's as ``tail__len=...``."""
    m = body or BODY
    for k, v in kw.items():
        part, _, name = k.rpartition("__")
        m = replace(m, **{part: replace(getattr(m, part), **{name: v})}) if part else replace(m, **{name: v})
    return m
