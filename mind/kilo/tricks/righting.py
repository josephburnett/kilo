"""righting: Kilo lying on the floor in the dynamics, on the one body model, against every recorded try of
getting him up.

    python -m kilo.tricks.righting --check      the model against every recorded floor try: rc's six, the slow
                                                kick of boots 16 and 19, the pop's (boot 20 on)
    python -m kilo.tricks.righting --pop        the engine's get-up (kernel/mind/engine/pop.h) from each recorded
                                                start, over each side, on the model
    python -m kilo.tricks.righting --falls      every recorded fall and each try of rc after it
    python -m kilo.tricks.righting --pops F.krec   the get-up's tries in a recording, as POPS's entries

WHAT THIS IS. The movement engine makes the get-up (the pop) from the one body model (protocol/model.toml
[model]) and checks it there quasi-statically: the lying rest he starts from and winds up in, the standing
pose he lands in, the servo load, each pose's predicted attitude (engine/pop.h). The throw itself is a
throw: he rolls over on his momentum, which no rest finder follows. This module follows it: the rigid-body
dynamics (kilo.tricks.dynamics) with Kilo lying on his back and sides, every number from the same [model]:
the outline he lies and rolls on and the friction under him ([model.outline]), the head that moves on its
servos ([model.head]), the centre of mass and each servo's give ([model.correction]), the servos' reach
([model.servo]). There is no separate fit file: what the recordings fitted is in [model],
each number with where it came from, and ``check`` holds the model to the recordings again.

Lying, the dynamics (``simulate(lying=True)``) start in any attitude (``R0``) and have the head, its points
and its mass moving on the pan and tilt servos, the shoulder servos' housings on the floor, and the moving
parts' momentum (a leg, the head or the tail swung one way turns the frame the other way).

Conventions: kilo.tricks.dynamics's (body x forward, y LEFT, z up, mm; the world's z up); attitudes are
TELEMETRY's pitch (nose DOWN +, reflected when upside down) and roll (left side down +), deg.
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass, replace
from pathlib import Path
from typing import Mapping, Sequence

import numpy as np

from kilo.calibration import POSTURES
from kilo import engine as E
from kilo.planner.model import BodyModel

from . import dynamics as D
from . import model as M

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


# The slow kick from his back that B1 played on boots 16 and 19 (a quasi-static righting move), kept
# for its recordings: rows as RC_ROWS, (dur, hold) as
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
CHECK_S = 1.0             # then the body waited this long for upright
LEVEL_S = 0.5             # upright is for this long


def righted_after(pr: D.Prediction, since_s: float = 0.0) -> bool:
    """Not on a side, his back or an end (kilo.engine.fallen) for LEVEL_S together, since_s or later."""
    run = 0
    for t, nose_up, roll in zip(pr.t, pr.nose_up, pr.roll):
        run = run + 1 if t >= since_s and not E.fallen(-nose_up, roll) else 0
        if run * TICK_S >= LEVEL_S - 1e-9:
            return True
    return False


# The dynamics' parameters lying down: the one model's, with the friction of what he lies on.
_BODY = BodyModel()
LYING = D.NOMINAL.with_(mu=_BODY.outline.floor_mu)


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


# a rear-up "ready" frame: the legs of a recorded fall from a trick (the recordings carry no joint angles)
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
        return D.stance_joints()
    return dict(zip(JOINTS, (float(v) for v in POSTURES["stand"])))


# ---- a try of rc in the model ------------------------------------------------------------------------
PHASE_ENDS_S = (0.88, 1.42, 1.95)   # just after rc's first, second and third frame (RC_TICKS, the lag)


@dataclass
class Replay:
    label: str
    mirrored: bool
    recorded_righted: bool
    righted: bool                 # the model: upright for LEVEL_S before the check ran out
    rest_err: float               # deg: the model's attitude after settling against the recorded start
    kilo: list                    # the roll angle after each of rc's three frames (PHASE_ENDS_S), Kilo's
    model: list                   # ...and the model's
    torque: float                 # the largest load on a leg servo, kg cm (0.1 s mean)


# Recordings whose right hind shoulder had the EEPROM's zero, not the re-seated one of [model.servo]
# (later plays read as re-seated [inferred]): there rc's throw takes that shoulder to 100 (the joint limit),
# not 97.
PRE_RESEAT = ("rec-card-b2.krec",)


def label_of(fall: dict, n: int) -> str:
    return f"{fall['file'].replace('rec-card-', '').replace('.krec', '')}@{fall['uptime_s']:.0f}s try {n}"


def replay(fall: dict, n: int, p: D.Params = LYING, settle_s: float = 1.0) -> Replay:
    """Try ``n`` (1..) of a recorded fall in the model: from the recorded attitude with the joints
    of start_joints, settled, then rc as the body mirrored it; against the recording."""
    if fall["file"] in PRE_RESEAT:
        p = p.with_(czp=_BODY.czp)
    tr = fall["tries"][n - 1]
    rec = np.array(tr["trace"], float)
    R0 = D.lying_at(*tr["start"])
    pr = D.simulate(rc_frames(tr["mirrored"]), p, start=start_joints(fall, n), settle_s=settle_s,
                    t_end=RC_MOVES_S + CHECK_S, R0=R0, lying=True)
    kilo = [float(rec[int(np.argmin(abs(rec[:, 0] - t))), 2]) for t in PHASE_ENDS_S]
    model = [float(pr.roll[min(int(np.searchsorted(pr.t, t)), len(pr.t) - 1)]) for t in PHASE_ENDS_S]
    torque = max((v for v, _ in pr.torque.values()), default=0.0)
    return Replay(label=label_of(fall, n), mirrored=tr["mirrored"], recorded_righted=tr["righted"],
                  righted=righted_after(pr, RC_MOVES_S), rest_err=apart(pr.up[0], R0[2]), kilo=kilo, model=model,
                  torque=torque)


def apart(a: np.ndarray, b: np.ndarray) -> float:
    """Degrees between two of the world's ups in the body frame."""
    return float(np.degrees(np.arccos(np.clip(np.dot(a, b), -1.0, 1.0))))


def tries(fx: dict | None = None, floor_only: bool = True) -> list[tuple[dict, int]]:
    """The recorded tries of rc as (fall, n): on the floor only (a hand had him in the others: they test
    nothing about the floor; the fixture's "floor": false)."""
    fx = fx or fixture()
    return [(f, t["n"]) for f in fx["falls"] for t in f["tries"] if f.get("floor", True) or not floor_only]


def fixture(path: Path = FIXTURE) -> dict:
    return json.loads(path.read_text())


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


def kick_replay(p: D.Params = LYING) -> tuple[float, float]:
    """Boots 16 and 19's kick in the model from his back (KICK_ROWS): (how far it turned him toward his right
    side past his back at most, deg; the roll angle at the end)."""
    fr = [(dict(zip(JOINTS, (float(v) for v in row))), d, h) for row, (d, h) in zip(KICK_ROWS, KICK_TICKS)]
    total = sum(d + h for _, d, h in fr) * TICK_S
    rest = dict(zip(JOINTS, (float(v) for v in POSTURES["rest"])))
    pr = D.simulate(fr, p, start=rest, settle_s=1.0, t_end=total + 1.0, R0=D.lying_at(0.0, KICK_START_ROLL), lying=True)
    turn = max(180.0 - E.roll_to_go(x, False) for x in pr.roll)
    return float(turn), float(pr.roll[-1])


# ---- the engine's get-up (kernel/mind/engine/pop.h) in the lying model ------------------------------
@dataclass
class PopRun:
    righted: bool                 # upright for LEVEL_S at the end
    end_roll: float               # the roll angle at the end (0 upright, -90 right side, +-180 back)
    best_to_go: float             # the closest he came to upright through the throwing side, deg
    events: list                  # the gates, as the trick player would log them
    torque: float                 # the largest load on a leg servo, kg cm (0.1 s mean)
    t: np.ndarray
    to_go: list                   # degrees still to turn to upright through the throwing side, per sample


def pop_frames(left: bool = False, windup: float = 0.0, gated: bool = True, body: BodyModel | None = None,
               as_boot20: bool = False):
    """The engine's get-up as the trick player plays it: (frames as (joints, dur, hold, easing), the gates
    or () for none, mirrored). Without the gates every frame plays at its own time (rc's way); ``body``: the
    model the engine builds it on (default the one model). ``as_boot20``: as the recordings of boot 20 hold it,
    built over his right side and mirrored as it stood (both sides with the right legs' reach: over his left it
    asks the left hind shoulder for 97, which its servo stops at 91.3, and the left front for -90, which could
    go to -99)."""
    info = E.pop(False if as_boot20 else left, windup, body=body)
    if as_boot20:
        info["mirror"] = left
    frames = []
    for js, d, h, ease in info["frames"]:
        if info["mirror"]:
            js = dict(zip(JOINTS, (float(v) for v in mirror(tuple(js[k] for k in JOINTS)))))
        frames.append((js, d, h, ease))
    return frames, (tuple(info["gates"]) if gated else ()), info["mirror"]


def play_pop(start: tuple[float, float], start_js: Mapping, p: D.Params = LYING,
             left: bool = False, windup: float = 0.0, gated: bool = True, after_s: float = 1.5,
             frames=None) -> PopRun:
    """The get-up from attitude ``start`` (TELEMETRY pitch, roll) with the joints ``start_js`` (settled first), in the lying model;
    ``frames`` (with ``gated``) instead of the engine's: (frames, gates, mirror)."""
    fr, gates, mir = frames if frames is not None else pop_frames(left, windup, gated)
    total = sum(d + h for _, d, h, _ in fr) * TICK_S + sum(g[4] for g in gates) * TICK_S
    pr = D.simulate(fr, p, start=start_js, settle_s=1.0, t_end=total + after_s, R0=D.lying_at(*start),
                    lying=True, gates=gates, gate_mirror=mir)
    to_go = [E.roll_to_go(x, mir) for x in pr.roll]
    torque = max((v for v, _ in pr.torque.values()), default=0.0)
    return PopRun(righted=righted_after(pr, float(pr.t[-1]) - LEVEL_S), end_roll=float(pr.roll[-1]),
                  best_to_go=min(to_go), events=[e for e in pr.events if "gate" in e[1]], torque=torque, t=pr.t,
                  to_go=to_go)


# ---- the engine's get-up as the recordings hold it ------------------------------------------------------
# Each try of the pop in a flight recording: where he lay, which side it threw him over, the pack, TELEMETRY from the
# throw's start (the "still" gate opening, the mind's log), how close he came and whether he got up.
POPS = Path(__file__).resolve().parents[2] / "tests" / "fixtures" / "pops_2026_12.json"
POP_TRACE_S = tuple(round(0.04 * i, 2) for i in range(23))   # 0..0.88 s after the throw began: the push and the catch
POP_PUSH_S = 0.64        # the throw's own push: before the catch's legs move in any recorded try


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
        best = min(E.roll_to_go(r, left) for tt, _, r, _ in trace if tt >= 0)
        # the pack: the most it read in the 3 s before the try (lying, the servos holding), the least in the 2 s after
        rest_mv = max((m.batt_mv for tt, m in tel if t - 3_000_000 <= tt <= t), default=0)
        low_mv = min((m.batt_mv for tt, m in tel if t <= tt <= g0 + 2_000_000), default=0)
        out.append({"file": Path(path).name, "date": date, "uptime_s": round(s.uptime_s(t), 2), "left": left,
                    "batt_mv": [int(rest_mv), int(low_mv)],
                    "start": [round(before.pitch / 16, 1), round(before.roll / 16, 1)], "said": said,
                    "best_to_go": round(best, 1),
                    "righted": not E.fallen(after.pitch / 16, after.roll / 16), "trace": trace})
    return out


def pops(path: Path = POPS) -> list[dict]:
    return json.loads(path.read_text())["pops"]


def kilo_pop_to_go(pop: dict) -> list[float]:
    """Kilo's roll still to go at POP_TRACE_S (between TELEMETRY's samples, which come every 40 ms or so, in a
    straight line)."""
    a = np.array(pop["trace"], float)
    tg = np.degrees(np.unwrap(np.radians([E.roll_to_go(r, pop["left"]) for r in a[:, 2]])))
    return [float(x) for x in np.interp(POP_TRACE_S, a[:, 0], tg)]


def push_rate(ts: Sequence[float], to_go: Sequence[float]) -> float:
    """The fastest turn toward upright in the throw's own push (before POP_PUSH_S), deg/s over 40 ms."""
    d = [(to_go[i] - to_go[i + 1]) / (ts[i + 1] - ts[i]) for i in range(len(ts) - 1) if ts[i + 1] <= POP_PUSH_S]
    return max(d) if d else 0.0


def pop_replay(pop: dict, p: D.Params = LYING) -> dict:
    """A recorded try of the get-up in the model: from where he lay, the joints in REST ("REST first"), the
    same side, the full wind-up, the poses as boot 20 played them (pop_frames as_boot20); his roll to go at
    POP_TRACE_S from the throw's start."""
    rest = dict(zip(JOINTS, (float(v) for v in POSTURES["rest"])))
    r = play_pop(pop["start"], rest, p, frames=pop_frames(pop["left"], 1.0, as_boot20=True))
    t0 = next((e[0] for e in r.events if e[1].startswith("gate 0")), 0.82)
    tg = [r.to_go[min(int(np.searchsorted(r.t, t0 + t)), len(r.t) - 1)] for t in POP_TRACE_S]
    return {"to_go": [round(x) for x in tg], "righted": r.righted, "best": round(r.best_to_go),
            "push": round(push_rate(POP_TRACE_S, tg))}


# ---- the model against every recorded floor try --------------------------------------------------------
def check() -> dict:
    """The one model against what was recorded on the floor: rc's six floor tries (upright or not, the roll
    after each of its poses), the slow kick of boots 16 and 19 (how far it turned him, where he ended), and
    each recorded try of the pop (POPS: upright or not, the closest he came, the fastest turn in the push, the
    roll still to go through the throw against Kilo's, 40 ms at a time)."""
    rc = [replay(f, n) for f, n in tries()]
    turn, end = kick_replay()
    pr = [pop_replay(p) for p in pops()]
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


def left_hind_97() -> BodyModel:
    """The one model with the left hind shoulder's servo zero at LB_97_CZP."""
    return replace(_BODY, czp=tuple(LB_97_CZP if j == 11 else c for j, c in enumerate(_BODY.czp)))


def pan_unknown() -> BodyModel:
    """The one model with which way a positive pan turns him not known."""
    return replace(_BODY, head=replace(_BODY.head, pan_sign=0.0))


def _pop_job(a) -> dict:
    sname, pitch, roll, case, windup, left = a
    p = LYING
    rest = dict(zip(JOINTS, (float(v) for v in POSTURES["rest"])))
    body = None
    if case == "left hind 97":  # the servo and the engine's model both: the engine builds the throw to its reach
        body = left_hind_97()
        p = p.with_(body=body)
    elif case == "head unknown":
        body = pan_unknown()
    frames = pop_frames(left, windup, gated=case != "no gates", body=body)
    r = play_pop((pitch, roll), rest, p, frames=frames)
    return {"start": sname, "case": case, "windup": windup, "left": left, "righted": r.righted,
            "end": round(r.end_roll), "best": round(r.best_to_go), "torque": round(r.torque, 2),
            "gates": [e[1] for e in r.events]}


def pop_check(windups=(0.0,), cases=POP_CASES, sides=(False, True)) -> list[dict]:
    """The get-up from every POP_STARTS over each side on the model, for each case (POP_CASES) and wind-up."""
    return [_pop_job((sn, pt, roll, c, w, left)) for sn, pt, roll in POP_STARTS for c in cases for w in windups
            for left in sides]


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
    ap.add_argument("--date", default="")
    a = ap.parse_args(argv)
    if a.pops:
        out = [p for path in a.pops for p in pops_in(path, a.date)]
        json.dump({"pops": out}, sys.stdout, separators=(",", ":"))
        print()
        return 0
    if a.check:
        print(check_table(check()))
    if a.pop:
        print(pop_table(pop_check(windups=(1.0, 0.0))))
    if a.falls or not (a.check or a.pop):
        print(falls_table())
    return 0


if __name__ == "__main__":
    sys.exit(main())
