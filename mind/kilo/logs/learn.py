"""``kilo log learn FILE|DIR ...``: what every recording can still teach the body model, six readings made
from the same extraction of each boot. The whole-boot check (kilo.logs.boot) prints them for its boot; this
command reads them over every recording it is handed (the files of a boot joined, so everything counts once) and says when they are too few to fit.

1. **strength**: a servo is weaker on a low pack, and ``[model.servo] hold_kgcm`` has no voltage in it. Per
   play with a predicted servo load: its peak load (the most any leg servo carries at any point along the
   move by the model, the number the player logs; not the load where a play gave way, which may
   be lower and later: kilo.measure.hold's give load), which servo, the seconds
   past hold_kgcm, the pack at rest before it and its lowest during it, and whether it held (ran to its end)
   or gave way (the watch's rule NOT_UP: he did not rise). A play that held bounds
   the strength from below at its voltage; one that gave way bounds it from above only if the load caused
   it, which nothing in the recording says. With enough of both at high load over a wide enough range of
   voltage, a logistic fit of "gave way" against load and voltage gives the load a servo gives way at
   against the pack's voltage (its slope and the uncertainty of both); otherwise it prints how many there
   are and what would make a fit.
2. **margin**: the margin a move keeps from the tipping edge is chosen per kind of move (7.5 mm a posture
   move, 3 mm the rear-up). Per play: the least margin the model gave it, how it ended (held, off balance,
   fell; a play stopped by a key says nothing and is left out of the separation) and its largest departure
   from the model's attitude, and the predictor's verdict when it was asked again (it tips: the move is
   refused today). The separation: the largest margin at which a play fell or went off balance, the smallest
   at which one held, and how many of each, over the moves on the one path; a margin that separates them is a
   candidate for one rule for every move, an overlap says there is none. The moves with their own path and
   checks (the rear-up: kilo.core.recording own_checks) are listed apart: they go over by the servos giving way and
   the stand's lean, which their own checks judge, not by the margin. The verdict's count beside it: how many
   that went over it refuses and how many that held.
3. **charge**: ``[battery] curve_mv/curve_pct`` is an estimate. Per boot (a recording that holds the boot's
   start; kernel/mind/learn/pack.h charge, its numbers ``[loops.pack]``): the pack at rest every 10 s, against the time since boot in each power state (asleep, limp, lying, sitting, standing, walking, a
   move). There is no current sensor; time in a state is the work there is. The moves' dips are not
   counted: the filtered reading climbs back after each, so a dip is the load's sag, not charge used.
   The pack falls faster for the same work the emptier it is, and the states are not spread evenly over
   its charge (light sleep comes late in a boot, on a low pack), so a fall per state that ignores the
   level credits the pack's steepening to whichever state sits low. The fit therefore takes each 10 s
   step's fall as the state's fall on a full pack (the first of level_mv or more) times the
   steepening at the step's level, one factor per band of level_mv, fitted together over every step of
   every boot; a step across a change of the servos' power is left out (the reading steps there). The
   spread of each number is that of the same fit over the boots drawn again, since the
   readings of one boot are not independent. The factors are the pack's own curve, relative: they are
   set beside the spec's curve's steepness in the same bands. Each spell of one state of spell_min_s or
   more (its rested readings its own) is listed with its fall: the direct evidence the fit pools. Each
   boot's curve (the rested voltage every 10 s) is in ``--json``; it can replace the estimate only when
   one boot covers cover_share of the curve's range, and the table says whether one does (nothing writes the
   spec: the curve's shape is read off by hand).
4. **corrections**: the board corrects his balance in each pose it holds and reports by how much (TELEMETRY
   corr_pitch, corr_roll), and how far he is from its reference (pitch, roll less ref_pitch, ref_roll). A
   correction that always goes the same way in a pose is a model error in that direction. Per held pose
   (STAND, SIT, REST, STANCE held still; a walk by gait and speed; a held frame of a trick) the mean and
   spread of both over every hold, and the poses whose mean is off zero beyond its spread, with the model
   number each points at. Nose up +, roll right side up + throughout.
5. **poses**: every held pose of every trick, posture move and small move against today's model: per play, each
   run of frames on one support (four feet, a foot up, the hind feet and the tail) held run_min_s or more, the
   measured nose up and roll over it less the predictor's (asked again with the play's keys from the posture he
   started in: kilo.engine.predict, today's model), by move and support: the residual
   that the centre of mass to the side, the tilt sensor's offset and the servos' give must account for
   (docs/known-gaps-worklist.md, "Centre of mass to the side", "Tilt sensor offset", "The predictor's legs
   do not give").
6. **rock**: the trot lands each pair where the model's pendulum says the diagonal ends upright
   (``[model.travel] trot_rock_extra_ms``). Per straight trot (by the kernel's build, direction, speed, stride,
   swing and lift): the tip its diagonals end with (kernel/mind/learn/rock.h tip_of), its spread, where its pairs landed, the
   pendulum's tip there and the difference; the rms over the trots the number is fitted to and
   the number that fits them best, and the longer swings' mean difference apart.
   ``mind/tests/fixtures/trot_rock.json`` holds the same over every recorded trot.
6. **walks**: how he turns, goes and rocks against ``[model.travel]`` (kilo.logs.walks). Per stretch of each walk
   at one setting: the gyro's yaw against what the streamed feet ask (the model's share of their "wheels" plus
   the gait's own turn), the own turn the stretch shows (the left pull), the roll and nose-up swing per step
   cycle against the plan's, the board's correction, the pack; per walk toward a wall the ground fraction
   (kilo.logs.wall). Then per gait and motion the share and own turn fitted over the engine's walks, the own
   turn by boot and against speed and the pack, and the ground fraction per gait.
"""

from __future__ import annotations

import ctypes as C
import functools
import json
import math
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

import numpy as np

from kilo import core, engine
from kilo.core import recording
from kilo.logs import battery
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
from kilo.tricks.model import TICK_S

JOINT = ("pan", "tilt", "tail", "lf shoulder", "rf shoulder", "rb shoulder", "lb shoulder", "lf knee", "rf knee",
         "rb knee", "lb knee")  # canonical ids 0..10, as the mind's VERDICT and the predictor give them
SUPPORT = {0b01111: "four feet", 0b01110: "left front up", 0b01101: "right front up", 0b01011: "right hind up",
           0b00111: "left hind up", 0b11100: "hind feet and tail", 0b01100: "hind feet"}  # POSE support bits


def _known(v: float) -> float | None:
    return None if v != v else v


def _nan(v: float | None) -> float:
    return math.nan if v is None else v


def _rows(call: Any, name: str, *args: Any) -> list[dict[str, Any]]:
    """The structs a call of the library's gives, as dicts: how many there are, then as many."""
    out = np.zeros(call(*args, None, 0), recording._dtype(name))
    n = call(*args, out.ctypes.data, len(out))
    return recording._dicts(out[:n])


def boot_of(s: Any) -> int | None:
    """The boot a recording is of (its blocks' boot number), None when it holds several."""
    boots = {b.boot for b in s.blocks if not b.problem or b.problem == "cut"}
    return boots.pop() if len(boots) == 1 else None


# ---- the plays -----------------------------------------------------------------------------------

@dataclass
class PlayFact:
    move: str                   # as it played ("pee_sit") ...
    asked: str                  # ... the move that is (kernel/mind/tricks/model.h move_of: "pee")
    known: bool                 # ... False: no move's name
    start: P.Posture            # he began it in; LIMP: a get-up, from where he lay
    boot: int
    t_us: int
    uptime_s: float
    reason: str                 # how the mind ended it: DONE, STOPPED, FELL, PREEMPTED, FAILED, ?
    outcome: str                # held, lurched (to its end, past what the watch allows), off balance (the watch), fell, replaced (a newer key's move ended it the
    #                             safe way), stopped (asked: a key, the guard, the behaviour, the battery), failed
    why: str = ""
    run: int | None = None      # the run id (its PLAY_BEGIN's), when known
    rested_mv: int | None = None
    low_mv: int | None = None
    load_kgcm: float | None = None
    load_joint: str | None = None
    over_s: float | None = None
    margin_mm: float | None = None
    numbers_from: str = ""      # where load and margin come from
    worst_deg: float | None = None    # the largest |measured - model| on either axis
    worst_nose_up: float | None = None  # signed, measured - model
    worst_roll: float | None = None
    own_path: bool = False             # a move with its own path and checks (kilo.core.recording own_checks)
    rule: str = ""                     # the watch's rule that stopped it, or would have (enum watch_rule), and when: s into it
    rule_s: float | None = None
    tips: bool | None = None           # the predictor asked again: he tips (refused today); None: not asked
    design: int = 1                    # 0: a move with none
    past_s: dict[P.ServoGroup, list[float]] | None = None  # what it asked of his servos, where they held or gave way (asked for)
    gave_group: P.ServoGroup | None = None                 # those that gave way

    @property
    def key(self) -> tuple[int, int]:
        return (self.boot, self.t_us)




def plays_of(s: Any, loads: bool = False) -> list[PlayFact]:
    """Every trick play in a recording (the alive layer's small moves too) with what the strength and margin readings need
    (kernel/host/core/learn_play.cpp puts each on the model)."""
    boot = boot_of(s)
    if boot is None:
        return []
    so, n = core.lib(), len(P.MODEL_SERVO_LOAD_LEVELS_KGCM)
    out = []
    for p in _rows(so.kl_plays, "kl_play", s.rec._h, battery.Pack.of(s).h, loads):
        by = [w for w, on in (("the mind's watch", p["by_watch"]), ("the predictor asked again", p["by_asking"])) if on]
        out.append(PlayFact(
            p["move"], p["asked"], bool(p["known"]), P.Posture(p["from"]), boot, p["t_us"], round(s.uptime_s(p["t_us"]), 2), p["reason"], so.kl_outcome_name(p["outcome"]).decode(), p["why"],
            p["run"] or None, p["rested_mv"] or None, p["low_mv"] or None, _known(p["load_kgcm"]),
            JOINT[p["load_joint"]] if 0 <= p["load_joint"] < 11 else None, _known(p["over_s"]), _known(p["margin_mm"]), " and ".join(by),
            _known(p["worst_deg"]), _known(p["worst_nose_up"]), _known(p["worst_roll"]), bool(p["own_path"]),
            P.WatchRule(p["rule"]).name if p["rule"] else "", _known(p["rule_s"]), None if p["tips"] < 0 else bool(p["tips"]), p["design"],
            {g: [round(x, 2) for x in p["past_s"][g * n:(g + 1) * n]] for g in P.ServoGroup} if p["loads"] else None,
            P.ServoGroup(p["gave_group"]) if p["gave_group"] >= 0 else None))
    return out


BALANCE = ("held", "lurched", "off balance", "fell")   # the outcomes that say something of his balance


# ---- 1. strength ----------------------------------------------------------------------------------



LEGS = ("-", "held", "gave way")   # enum Legs (kernel/mind/learn/play.h)


@functools.cache
def outcomes() -> dict[str, int]:
    """enum Outcome (kernel/mind/learn/play.h) by name."""
    names: list[str] = []
    while (n := core.lib().kl_outcome_name(len(names))) is not None:
        names.append(n.decode())
    return {n: i for i, n in enumerate(names)}


def _legs(p: PlayFact) -> int:
    return core.lib().kl_legs(P.WatchRule[p.rule or "NONE"], outcomes()[p.outcome])


def legs(p: PlayFact) -> str:
    """What a play says of the servos' strength (kernel/mind/learn/play.h legs_of): "gave way" (the watch's NOT_UP: its
    frame lifted his front feet and he did not rise), "held" (it ran to its end with him where the model said), or "-"
    (nothing: any other stop, or a fall)."""
    return LEGS[_legs(p)]


def strength(plays: list[PlayFact], hold_kgcm: float) -> dict[str, Any]:
    """The plays with a predicted load: the table, and the fit of where a servo gives way against the pack's
    voltage when there are enough (else why not): kernel/mind/learn/play.h strength."""
    rows = [p for p in plays if p.load_kgcm is not None and p.outcome in BALANCE]
    rows.sort(key=lambda p: (-(p.load_kgcm or 0), p.boot, p.t_us))
    o = core.struct("kl_strength")()
    core.lib().kl_strength_of((core.struct("kl_pull") * (len(rows) + 1))(*((p.load_kgcm, p.rested_mv or 0, _legs(p)) for p in rows)),
                              len(rows), hold_kgcm, C.byref(o))
    out: dict[str, Any] = {"hold_kgcm": hold_kgcm, "high_kgcm": o.high_kgcm, "plays": [dict(asdict(p), strength=legs(p)) for p in rows],
                           "held_high": o.held, "gave_high": o.gave, "mv_span": o.span_mv,
                           "bounds": {k: v for k, v in (("held_most_kgcm", o.held_most), ("gave_least_kgcm", o.gave_least)) if v == v}}
    if not o.enough:
        out["fit"] = None
        out["why"] = (f"{o.held} plays held and {o.gave} gave way with a peak load of {o.high_kgcm:.2f} kg cm or more "
                      f"with the pack known, over {o.span_mv} mV: too few to fit (a fit needs {P.LOOP_PLAYS_STRENGTH_MIN_EACH} of each over "
                      f"{P.LOOP_PLAYS_SPAN_MV} mV)")
    elif o.separates:
        out["fit"] = {"separates": True}  # the load alone parts them: no finite fit, the bracket is the answer
    else:
        out["fit"] = {"separates": False, "kgcm_at_7400": round(o.kgcm, 2), "kgcm_at_7400_sd": round(o.kgcm_sd, 2),
                      "kgcm_per_volt": round(o.per_volt, 2), "kgcm_per_volt_sd": round(o.per_volt_sd, 2)}
    return out


# ---- 2. margin ------------------------------------------------------------------------------------

def margin(plays: list[PlayFact]) -> dict[str, Any]:
    """The margin each play kept and how it ended; the separation over the moves on the one path (those with
    their own path apart, counted), and the predictor's verdict against the outcome where it was asked
    (kernel/mind/learn/play.h margin)."""
    of = [p for p in plays if p.outcome in BALANCE]
    every = sorted((p for p in of if p.margin_mm is not None), key=lambda p: (p.margin_mm, p.boot, p.t_us))
    m = core.struct("kl_margin")()
    core.lib().kl_margin_of((core.struct("kl_kept") * (len(every) + 1))(
        *((p.margin_mm, p.outcome == "held", p.own_path, -1 if p.tips is None else p.tips) for p in every)), len(every), C.byref(m))
    out: dict[str, Any] = {"plays": [asdict(p) for p in every], "held": m.held, "over": m.over, "no_margin": len(of) - len(every),
                           "own_path": {"held": m.own_held, "over": m.own_over},
                           "verdict": {k: getattr(m, k) for k in ("asked", "over_refused", "over_passed", "held_refused", "held_passed")},
                           "over_most_mm": _known(m.over_most), "held_least_mm": _known(m.held_least),
                           "overlap": bool(m.overlap) if m.known else None, "rule": None if m.rule != m.rule else round(m.rule, 1)}
    if m.known:
        out["in_overlap"] = m.between
    if not m.enough:
        out["why"] = (f"{m.held} plays held and {m.over} went over with a margin known: too few to choose a "
                      f"rule (it needs {P.LOOP_PLAYS_MARGIN_MIN_EACH} of each)")
    elif m.overlap:
        out["why"] = (f"no margin separates them: plays went over at up to {m.over_most:.1f} mm and held from "
                      f"{m.held_least:.1f} mm ({m.between} plays in between)")
    else:
        out["why"] = (f"every play that went over had {m.over_most:.1f} mm or less, every one that held "
                      f"{m.held_least:.1f} or more: a rule of {out['rule']:.1f} mm separates them")
    return out


# ---- 3. charge ------------------------------------------------------------------------------------

STATES = battery.LOADS


@dataclass
class Spell:
    state: str
    start_s: float      # since boot
    span_s: float
    first_mv: int       # the rested reading RESTED_S into it (the first all its own), and at its end
    last_mv: int
    mv_per_min: float   # the least-squares fall of its rested readings


class BootCharge:
    """A boot's rested voltage against the time in each state (kernel/mind/learn/pack.h BootCharge), as PACK_CHARGES keeps it."""

    def __init__(self, boot: int, row: dict[str, Any]) -> None:
        self.boot, self._so, self.span_s = boot, core.lib(), row["span_s"]
        self.points = [(t, mv, {k: row["spent_s"].get(k, [0.0] * (i + 1))[i] for k in STATES})
                       for i, (t, mv) in enumerate(zip(row["t_s"], row["mv"]))]   # (s since boot, rested mV, s per state)
        self.servo_steps: list[float] = row["servo_steps_s"]  # since boot, when the servos' power changed
        self.spells = [Spell(**x) for x in row["spells"]]
        a = (core.struct("kl_charge_point") * (len(self.points) + 1))(*((t, tuple(spent.values()), mv) for t, mv, spent in self.points))
        self.h = self._so.kl_charge_again(a, len(self.points), core.doubles(self.servo_steps), len(self.servo_steps))

    def __del__(self) -> None:
        self._so.kl_charge_free(self.h)

    @property
    def first_mv(self) -> int:
        return self.points[0][1]

    @property
    def last_mv(self) -> int:
        return self.points[-1][1]


def charges(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """PACK_CHARGES of a boot, a stage of [learning] (kilo.logs.learning): the pack at rest every step and the time in each state
    until then; none when the recording does not hold the boot's start, or no pack."""
    tel = s.telemetry()
    if boot_of(s) is None or not tel or not any(b.seq == 0 and (not b.problem or b.problem == "cut") for b in s.blocks):
        return []
    so, o = core.lib(), core.struct("kl_boot_charge")()
    h = so.kl_charge_of(battery.Pack.of(s).h, tel[0][0] - int(s.uptime_s(tel[0][0]) * 1e6), C.byref(o))
    if not h:
        return []
    points, spells = (np.zeros(n, recording._dtype(t)) for t, n in (("kl_charge_point", o.points), ("kl_spell", o.spells)))
    steps = np.zeros(o.servo_steps)
    so.kl_charge_read(h, points.ctypes.data, steps.ctypes.data, spells.ctypes.data)
    so.kl_charge_free(h)
    return [{"span_s": o.span_s, "t_s": points["t_s"].tolist(), "mv": points["mv"].tolist(),
             "spent_s": {k: v for k, v in zip(STATES, points["spent"].T.tolist()) if any(v)}, "servo_steps_s": steps.tolist(),
             "spells": [{"state": STATES[x["load"]], **{k: x[k] for k in ("start_s", "span_s", "first_mv", "last_mv", "mv_per_min")}}
                        for x in recording._dicts(spells)]}]


def charge_of(s: Any) -> BootCharge | None:
    """The boot's charge; None when it says none (charges)."""
    return next((BootCharge(boot_of(s) or 0, r) for r in charges(s)), None)


def learn_charge(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] charge_told: how fast each state empties the pack, held to the boots left out; and whether a boot covers the
    curve ([battery] curve_mv, by hand). Of the pack he has now."""
    from kilo.logs import learning

    since = kilo_spec.load(learned)["battery"]["pack"]["since_boot"]
    of = [BootCharge(b, r[0]) for b, r in sorted(kept.of("PACK_CHARGES").items()) if b >= since]
    fit, o = charge(of), core.struct("kl_held_out")()
    if not fit["slopes"]:
        return learned, [], []
    core.lib().kl_charge_held_out((C.c_void_p * (len(of) + 1))(*(b.h for b in of)), len(of), C.byref(o))
    return learned, [learning.Shows("battery.curve_mv", "charge_told", [b.boot for b in of], sum(len(b.points) for b in of),
                                    f"rested readings, over {fit['widest_mv']} of the curve's {fit['curve_span_mv']} mV at most", "mV", tally=True, sets=False,
                                    leaves=learning.leaves_of(o))], []


LEVEL_MV = P.LOOP_PACK_LEVEL_MV


def level_names() -> list[str]:
    return [f"{LEVEL_MV[0]}+"] + [f"{LEVEL_MV[i]}..{LEVEL_MV[i - 1]}" for i in range(1, len(LEVEL_MV))] + \
        [f"<{LEVEL_MV[-1]}"]


def charge(boots: list[BootCharge]) -> dict[str, Any]:
    """Per boot: its span, the rested voltage first and last and the time in each state; its spells of one
    state; over all: each state's fall on a full pack and the pack's steepening at each level below (with
    their spread over the boots drawn again), where each state's seconds lie, the range covered."""
    so, o = core.lib(), core.struct("kl_charge")()
    so.kl_charge_fit((C.c_void_p * (len(boots) + 1))(*(b.h for b in boots)), len(boots), C.byref(o))

    def told(v: float, digits: int) -> float | None:
        return None if v != v else round(v, digits)
    names = level_names()
    out: dict[str, Any] = {
        "boots": [{"boot": b.boot, "span_s": b.span_s, "first_mv": b.first_mv, "last_mv": b.last_mv,
                   "first_pct": round(so.kl_charge_pct(b.first_mv)), "last_pct": round(so.kl_charge_pct(b.last_mv)),
                   "seconds": {k: v for k, v in b.points[-1][2].items() if v}, "curve": [(t, mv) for t, mv, _ in b.points]} for b in boots],
        "seconds": {k: round(v) for k, v in zip(STATES, o.seconds) if v}, "slopes": {},
        "states_fitted": [k for k, f in zip(STATES, o.fitted) if f], "levels": names, "left_out_s": round(o.left_out_s),
        "spells": [dict(asdict(sp), boot=b.boot) for b in boots for sp in b.spells],
        "widest_mv": o.widest_mv, "curve_span_mv": o.curve_span_mv, "curve_enough": bool(o.curve_enough)}
    if not o.enough:
        out["why"] = (f"{len(boots)} boots, no state with {P.LOOP_PACK_STATE_MIN_S} s or more: too few to fit" if not o.used else
                      "too few rested readings to fit")
        return out
    for i, k in enumerate(STATES):
        if o.fitted[i]:
            out["slopes"][k] = {"mv_per_min": round(o.mv_per_min[i], 1), "mv_per_min_sd": told(o.mv_per_min_sd[i], 2),
                                "mv_quartiles": o.quartiles[3 * i:3 * i + 3], "full_s": round(o.full_s[i]), "untold_s": round(o.untold_s[i])}
    out["level_factors"] = [{"level": n, "factor": round(o.factor[j], 2), "sd": told(o.factor_sd[j], 2), "fitted": bool(o.told[j]),
                             "spec": round(o.spec[j], 2)} for j, n in enumerate(names)]
    return out


# ---- 4. corrections -------------------------------------------------------------------------------

@dataclass
class Hold:
    pose: str
    kind: str          # posture, walk, frame
    boot: int
    t_us: int
    s: float
    n: int
    corr_nose_up: float
    corr_roll: float
    nose_up: float              # as he stood, corrected
    roll: float
    as_asked: bool              # he was in that posture, not still in another
    off_nose_up: float | None   # measured - reference (None: no reference: the balance off)
    off_roll: float | None


def holds_of(s: Any) -> list[Hold]:
    """The stretches in which the board held one pose still (kernel/mind/learn/held.h): a posture (its last SET_POSTURE,
    or the nearest by the attitude), a walk's stance by gait and asked speed, a trick's held frame."""
    boot = boot_of(s)
    if boot is None:
        return []
    return [Hold(h["pose"], h["kind"], boot, h["t_us"], h["s"], h["n"], h["corr_nose_up"], h["corr_roll"], h["nose_up"], h["roll"], bool(h["as_asked"]),
                 _known(h["off_nose_up"]), _known(h["off_roll"])) for h in _rows(core.lib().kl_holds, "kl_hold", s.rec._h)]


def holds(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """POSE_HOLDS of a boot, a stage of [learning] (kilo.logs.learning)."""
    return [asdict(h) for h in holds_of(s)]


def learn_postures(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] postures_told: what the tilt sensor reads in each posture ([[postures]], by hand), the board's correction taken
    off it: where he would stand with his legs as the pose has them. (That the board's correction moves him by as much as it
    reports is the board's own account, not measured.)"""
    from kilo.logs import learning

    numbers, out = kilo_spec.flat(kilo_spec.load(learned)), []
    by: dict[str, dict[int, list[Hold]]] = {}
    for boot, rows in sorted(kept.of("POSE_HOLDS").items()):
        for r in rows:
            if r["kind"] == "posture" and " (" not in r["pose"] and r["as_asked"]:
                by.setdefault(r["pose"].lower(), {}).setdefault(boot, []).append(Hold(**r))
    for pose, of in sorted(by.items()):
        for key, sign, at, corr in (("pitch_deg", -1, "nose_up", "corr_nose_up"), ("roll_deg", 1, "roll", "corr_roll")):
            number = f"postures.{pose}.{key}"
            if number not in numbers:
                continue
            means = [sign * sum(getattr(h, at) - getattr(h, corr) for h in hs) / len(hs) for hs in of.values()]
            left = learning.leaves_middle(means, float(numbers[number]))
            boots = {"boots": sorted(of), "bodies": []}
            says = "FEW" if "left_out_sd" not in left else \
                "ANOTHER" if learning.ruled({**boots, "left_out": left["told"]}, {**boots, **left}).worse else "ITS OWN"
            out.append(learning.Shows(number, "postures_told", sorted(of), sum(map(len, of.values())), "holds", "deg", tally=True, sets=False, leaves={
                **{k: v for k, v in left.items() if k in ("left_out", "left_out_sd")}, "best": round(sum(means) / len(means), 1), "leaves": left["told"],
                "leaves_best": float(f"{math.sqrt(sum((m - sum(means) / len(means)) ** 2 for m in means) / len(means)):.3g}"), "says": says}))
    return learned, out, []


def lasting(xs: list[float]) -> tuple[dict[str, Any], bool]:
    """What the holds of a pose say together: their mean and spread, and whether it is off zero beyond it."""
    o = core.struct("kl_lasting")()
    core.lib().kl_lasting_of(core.doubles(xs), len(xs), C.byref(o))
    return {"mean": round(o.mean, 2), "sd": None if o.sd != o.sd else round(o.sd, 2)}, bool(o.off_zero)


# the model number each pose's lasting offset points at, by the kind of pose and the axis
POINTS = {
    ("posture", "nose_up"): "[model.correction] imu_pitch_deg, or the legs' lengths front against hind (item 6)",
    ("posture", "roll"): "[model.correction] imu_roll_deg or leg_dz_mm (items 6, 13)",
    ("walk", "nose_up"): "[model.correction] imu_pitch_deg, com_dx_mm (item 6)",
    ("walk", "roll"): "com_dy_mm, leg_dz_mm, a leg's zero: the left pull (item 13)",
    ("frame", "nose_up"): "com_dx_mm, com_dz_mm, the give of the legs carrying him (items 12, 15)",
    ("frame", "roll"): "com_dy_mm, the give of the legs carrying him on three legs, or on two and the tail "
                       "([model.correction] tripod_lean_deg; items 5, 15)",
}


def corrections(holds: list[Hold]) -> dict[str, Any]:
    """Per pose: holds, readings, the mean and spread (between holds) of the correction and of measured -
    reference; the poses whose mean is off zero beyond its spread, with what each points at."""
    by: dict[str, list[Hold]] = {}
    for h in holds:
        by.setdefault(h.pose, []).append(h)
    rows = []
    for pose, hs in sorted(by.items(), key=lambda x: (-len(x[1]), x[0])):
        row: dict[str, Any] = {"pose": pose, "kind": hs[0].kind, "holds": len(hs), "s": round(sum(h.s for h in hs), 1),
                               "readings": sum(h.n for h in hs), "off_zero": []}
        for what in ("corr_nose_up", "corr_roll", "off_nose_up", "off_roll"):
            xs = [getattr(h, what) for h in hs if getattr(h, what) is not None]
            if not xs:
                continue
            says, off = lasting(xs)
            row[what] = dict(says, holds=len(xs))
            if off:
                ax = "nose_up" if what.endswith("nose_up") else "roll"
                row["off_zero"].append({"what": what, "mean": says["mean"], "points_at": POINTS[(row["kind"], ax)]})
        rows.append(row)
    return {"poses": rows, "holds": len(holds)}


# ---- 5. the held poses against today's model -----------------------------------------------------

@dataclass
class HeldRun:
    """A run of a play's frames on one support, held: what he read over it less what today's model predicts."""
    move: str
    boot: int
    t_us: int
    frames: tuple[int, int]
    support: int
    s: float
    n: int
    model_nose_up: float
    model_roll: float
    d_nose_up: float
    d_roll: float


def held_runs(s: Any) -> list[HeldRun]:
    """Every play with keys in a recording, asked again of today's predictor from the posture he started in, cut into runs
    of frames on one support, each held [loops.plays] run_min_s or more (kernel/host/core/learn_play.cpp held_runs): the mean
    of his readings over it (from its first key, the servos' lag on, to its last) less the mean of the predictor's frames in
    it. A play that went over is cut where it left the model's band."""
    boot = boot_of(s)
    if boot is None:
        return []
    return [HeldRun(r["move"], boot, r["t_us"], (r["first"], r["last"]), r["support"], r["s"], r["n"], r["model_nose_up"], r["model_roll"],
                    r["off_nose_up"], r["off_roll"])
            for r in _rows(core.lib().kl_held_runs, "kl_held_run", s.rec._h, engine._on(None))]


def poses(runs: list[HeldRun]) -> dict[str, Any]:
    """The held runs by move and support: plays, the model's mean attitude, measured - model (mean, spread)."""
    by: dict[tuple[str, int], list[HeldRun]] = {}
    for r in runs:
        by.setdefault((r.move, r.support), []).append(r)
    rows = []
    for (move, sup), rs in sorted(by.items(), key=lambda x: (x[0][0], x[0][1])):
        row: dict[str, Any] = {"move": move, "support": SUPPORT.get(sup, f"support {sup}"), "runs": len(rs),
                               "boots": sorted({r.boot for r in rs}), "s": round(sum(r.s for r in rs), 1),
                               "model_nose_up": round(sum(r.model_nose_up for r in rs) / len(rs), 1),
                               "model_roll": round(sum(r.model_roll for r in rs) / len(rs), 1)}
        for what in ("d_nose_up", "d_roll"):
            row[what] = lasting([getattr(r, what) for r in rs])[0]
        rows.append(row)
    return {"poses": rows, "runs": len(runs)}


def leans(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """POSE_LEANS of a boot, a stage of [learning] (kilo.logs.learning)."""
    return [asdict(r) for r in held_runs(s)]


THREE_FEET = tuple(k for k in SUPPORT if k < 0b10000 and k.bit_count() == 3)


def on_three_feet(kept: Any) -> list[str]:
    """What the model does not have (worklist items 12 and 160): how far off its roll he stands with a foot up, move by move,
    with the plays; and what one lean for each move, or one for them all, would leave of a boot it was not taken from."""
    from kilo.logs import learning

    rows = [HeldRun(**r) for _, rs in sorted(kept.of("POSE_LEANS").items()) for r in rs if r["support"] in THREE_FEET]
    if not rows:
        return []
    by: dict[str, dict[int, list[HeldRun]]] = {}
    for r in rows:
        by.setdefault(r.move, {}).setdefault(r.boot, []).append(r)
    mean = lambda rs: sum(r.d_roll for r in rs) / len(rs)  # noqa: E731
    out = []
    for name, of in (("every move", None), *sorted(by.items())):
        boots = {b: mean([r for r in rows if r.boot == b]) for b in sorted({r.boot for r in rows})} if of is None else {b: mean(v) for b, v in of.items()}
        left = learning.leaves_middle(boots.values(), 0.0)
        runs = rows if of is None else [r for v in of.values() for r in v]
        out.append(f"on three feet, {name}: {len(runs)} runs in boots {learning.spans(sorted(boots))}, {left['nothing']:g} deg of roll off the model"
                   + (f", {left['left_out']:g} on a boot left out with one lean added" if "left_out" in left else "")
                   + ("" if of is None else ": " + ", ".join(f"b{r.boot} {r.t_us / 1e6:.0f} s {r.d_roll:+.1f}" for r in runs)))
    return out


# ---- the trot's rock ------------------------------------------------------------------------------
@dataclass
class Diagonal:
    """One diagonal of a straight trot (kernel/mind/learn/rock.h): the measured roll from the tick before it to two after its
    pair's next four-foot tick, where its standing pair had landed and how high the pair in the air lifted."""
    boot: int | None
    build: str
    tick: int
    direction: str
    speed_mm_s: float
    stride_mm: float
    swing_ticks: int
    lift_mm: float
    land_mm: float
    sign: int            # +1: LF and RB in the air (the front foot in the air is the left)
    roll: list[float]


def _build(hexed: str) -> int:
    """A build's number (0: a recording that does not say it as one)."""
    try:
        return int(hexed, 16)
    except ValueError:
        return 0


def _diagonals(diags: list[Diagonal]) -> Any:
    T = core.struct("kl_diagonal")
    out = (T * (len(diags) + 1))()
    for x, d in zip(out, diags):
        x.boot, x.build, x.tick, x.direction = d.boot or 0, _build(d.build), d.tick, P.WalkDirection[d.direction.upper()]
        x.swing_ticks, x.sign, x.speed, x.stride, x.lift, x.land = d.swing_ticks, d.sign, d.speed_mm_s, d.stride_mm, d.lift_mm, d.land_mm
        x.n_roll = len(d.roll)
        x.roll[:len(d.roll)] = d.roll
    return out


def diagonals_of(w: Any, boot: int | None = None) -> list[Diagonal]:
    """Every diagonal of a straight, unsteered trot in a walk (walkrec.Walk), whole and streamed."""
    if w.stream is None:
        return []
    return [Diagonal(boot, w.build, d["tick"], P.WalkDirection(d["direction"]).name.lower(), d["speed"], d["stride"],
                     d["swing_ticks"], d["lift"], d["land"], d["sign"], d["roll"][:d["n_roll"]])
            for d in _rows(core.lib().kl_diagonals, "kl_diagonal", w.stream.rec._h, w.run or 0, w.stream._lo, w.stream._hi)]


def rock_tip(diags: list[Diagonal]) -> float:
    """The tip the diagonals end with (deg of roll, + toward the front foot in the air)."""
    return core.lib().kl_tip(_diagonals(diags), len(diags))


def rock_catch(groups: list[dict[str, Any]], model: Any, extra_ms: float | None = None) -> tuple[float, float]:
    """(rms, catch): the pendulum's tips against the groups' at the extra_ms given (default the model's), held softly
    at the catch that fits them best (kernel/mind/learn/rock.h caught)."""
    G, catch = core.struct("kl_rock_group"), C.c_double()
    gs = (G * (len(groups) + 1))(*(G(direction=P.WalkDirection[g["dir"].upper()], swing_ticks=g["swing_ticks"], speed=g["speed_mm_s"],
                                     land=g["land_mm"], tip=g["tip_deg"]) for g in groups))
    rms = core.lib().kl_caught(model.on_the_pi(), gs, len(groups), model.trot_rock_extra_ms if extra_ms is None else extra_ms, C.byref(catch))
    return rms, catch.value


def rock(diags: list[Diagonal], model: Any = None) -> dict[str, Any]:
    """The trot's rock against the model ([model.travel] trot_rock_extra_ms; kernel/mind/learn/rock.h rocking): the
    diagonals grouped by the kernel that made them (its build), direction, speed, stride, swing and lift; per group its tip,
    the tip's spread, where its pairs landed, and the pendulum's tip at the model's number with the catch that fits the
    fitted groups best. Those are the trots the number is fitted to: their rms, and the number that fits them best, are
    given apart from the longer swings' (worklist "The trot's rock")."""
    from kilo.planner.model import BodyModel

    says, groups = core.struct("kl_rock_says")(), np.zeros(len(diags) + 1, recording._dtype("kl_rock_group"))
    boots = (C.c_uint32 * (len(diags) + 1))()
    n = core.lib().kl_rocking((model or BodyModel()).on_the_pi(), _diagonals(diags), len(diags), C.byref(says), groups.ctypes.data, len(groups),
                              boots, len(boots))
    names = {_build(d.build): d.build for d in diags}
    out: dict[str, Any] = {"extra_ms": says.extra_ms, "few": says.few, "groups": [
        {"build": names[g["build"]], "boots": [b for b in boots[g["boots_at"]:g["boots_at"] + g["n_boots"]] if b],
         "dir": P.WalkDirection(g["direction"]).name.lower(), "speed_mm_s": g["speed"], "stride_mm": g["stride"],
         "swing_ticks": g["swing_ticks"], "lift_mm": g["lift"], "diagonals": g["diagonals"], "land_mm": g["land"], "tip_deg": g["tip"],
         "tip_sd_deg": round(g["tip_sd"], 2), "model_deg": g["model"], "off_deg": round(g["tip"] - g["model"], 2)}
        for g in recording._dicts(groups[:n])]}
    if not n:
        out["why"] = f"no straight trot with {P.LOOP_ROCK_LEAST} diagonals or more at one speed"
        return out
    out.update(catch_deg=round(says.catch_deg, 2), rms_deg=round(says.rms, 2))
    if says.fitted:
        out["short_rms_deg"] = round(says.fitted_rms, 2)
    if says.best_rms == says.best_rms:
        out["short_best_extra_ms"], out["short_best_rms_deg"] = round(says.best_extra_ms), round(says.best_rms, 2)
    else:
        out["why"] = (f"{says.fitted} group(s) of {P.LOOP_ROCK_FITTED_SWING_TICKS}-tick trots: a fit of trot_rock_extra_ms needs "
                      f"{P.LOOP_ROCK_FIT_GROUPS} or more")
    if says.longer_off == says.longer_off:
        out["long_mean_off_deg"] = round(says.longer_off, 2)
    return out


def learn_rock(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] rock_learn: [model.travel] trot_rock_extra_ms: the number that fits the short trots' tips best, with its
    spread (kernel/mind/learn/rock.h)."""
    from kilo.logs import learning, walks

    model = walks.live_model(learned)
    diags = [Diagonal(**r) for _, rows in sorted(kept.of("TROT_ROCKS").items()) for r in rows]
    says = rock(diags, model)
    fitted = {b for g in says["groups"] if (g["swing_ticks"], g["lift_mm"]) == (P.LOOP_ROCK_FITTED_SWING_TICKS, P.LOOP_ROCK_FITTED_LIFT_MM) for b in g["boots"]}
    if "short_best_extra_ms" not in says:
        return learned, [], []
    o, spread = core.struct("kl_held_out")(), C.c_double()
    core.lib().kl_rock_held_out(model.on_the_pi(), _diagonals(diags), len(diags), C.byref(spread), C.byref(o))
    sd = spread.value
    return learned, [learning.Shows("model.travel.trot_rock_extra_ms", "rock_learn", sorted(fitted), sum(g["diagonals"] for g in says["groups"]
                                    if set(g["boots"]) <= fitted), "diagonals of like short trots", "deg", model.trot_rock_extra_ms,
                                    says["short_best_extra_ms"], sd, tol=2 * sd, leaves=learning.leaves_of(o))], []


# ---- reading recordings -------------------------------------------------------------------------

@dataclass
class Readings:
    plays: list[PlayFact] = field(default_factory=list)
    charges: list[BootCharge] = field(default_factory=list)
    holds: list[Hold] = field(default_factory=list)
    diagonals: list[Diagonal] = field(default_factory=list)
    walks: list[Any] = field(default_factory=list)   # kilo.logs.walks.WalkFact
    runs: list[HeldRun] = field(default_factory=list)
    bad: list[str] = field(default_factory=list)
    maintenance: list[int] = field(default_factory=list)  # the boots with some, left out of what the battery teaches
    boots: int = 0


def read_stream(s: Any) -> Readings:
    r = Readings(boots=1)
    r.plays = plays_of(s)
    if battery.maintenance(s):
        r.maintenance.append(boot_of(s) or 0)
    bc = charge_of(s)
    if bc is not None:
        r.charges.append(bc)
    r.holds = holds_of(s)
    r.runs = held_runs(s)
    from kilo.logs import walks

    r.diagonals = [Diagonal(**d) for d in rocks(s)]
    r.walks = walks.facts_of(s)
    return r


def rocks(s: Any, model: Any = None) -> list[dict[str, Any]]:
    """TROT_ROCKS of a boot, a stage of [learning] (kilo.logs.learning): each diagonal of its straight trots."""
    from kilo.logs import flight

    return [asdict(d) for run in s.runs if run.kind == "walk" for d in diagonals_of(flight.walk_of(s, run), boot_of(s))]


def collect(paths: list[str | Path]) -> Readings:
    """Every recording named (folders searched), each boot joined from its files (kilo.logs.flight.boots)."""
    from kilo.logs import flight

    out = Readings()
    for _, s in flight.boots(paths, out.bad):
        r = read_stream(s)
        for f in ("plays", "charges", "holds", "diagonals", "walks", "runs", "maintenance"):
            getattr(out, f).extend(getattr(r, f))
        out.boots += 1
    return out


def spec_numbers() -> dict[str, Any]:
    d = kilo_spec.load()
    return {"hold_kgcm": d["model"]["servo"]["hold_kgcm"]}


def report(r: Readings) -> dict[str, Any]:
    nums = spec_numbers()
    from kilo.logs import walks

    return {"boots": r.boots, "unreadable": r.bad,
            "strength": strength(r.plays, nums["hold_kgcm"]), "margin": margin(r.plays),
            "charge": charge(r.charges), "corrections": corrections(r.holds),
            "poses": poses(r.runs), "rock": rock(r.diagonals), "walks": walks.report(r.walks)}


# ---- the tables -----------------------------------------------------------------------------------

def _f(v: Any, fmt: str = "{:.2f}") -> str:
    return "-" if v is None else fmt.format(v)


def _who(p: dict[str, Any]) -> str:
    return f"b{p['boot']}" + (f" {p['uptime_s']:.0f}s" if p["t_us"] >= 0 else f" run {p['run']}")


SECTIONS = ("strength", "margin", "charge", "corrections", "poses", "rock", "walks")


def format_report(d: dict[str, Any], sections: tuple[str, ...] = SECTIONS) -> str:
    L: list[str] = []
    if "strength" in sections:
        st = d["strength"]
        L += ["", f"strength against voltage ([model.servo] hold_kgcm {st['hold_kgcm']}): "
                  + ("the plays with a predicted peak load (the most any leg servo carries along the move by the "
                     "model; a play that gave way may have done so at less, later)" if st["plays"]
                     else "no play with a predicted load")]
        if st["plays"]:
            L += ["| play | move | peak load kg cm | servo | s past hold | at rest mV | lowest mV | outcome | strength | "
                  "numbers from |", "|---|---|---|---|---|---|---|---|---|---|"]
        for p in st["plays"]:
            L.append(f"| {_who(p)} | {p['move']} | {_f(p['load_kgcm'])} | {p['load_joint'] or '-'} | {_f(p['over_s'])} | "
                     f"{_f(p['rested_mv'], '{}')} | {_f(p['low_mv'], '{}')} | {p['outcome']}"
                     f"{' (' + p['why'][:48] + ')' if p['why'] else ''} | {p['strength']} | {p['numbers_from']} |")
        b = st["bounds"]
        L.append(f"with the pack known, a peak load of {st['high_kgcm']:.2f} kg cm or more: held with a "
                 f"peak up to {_f(b.get('held_most_kgcm'))} kg cm, gave way with a peak from {_f(b.get('gave_least_kgcm'))}")
        f = st.get("fit")
        if f is None:
            L.append(st["why"])
        elif f.get("separates"):
            L.append("the plays separate cleanly by peak load: no finite fit; the bracket above is the answer")
        else:
            L.append(f"fit: sags with a peak load of {f['kgcm_at_7400']} +- {f['kgcm_at_7400_sd']} kg cm at 7400 mV, "
                     f"{f['kgcm_per_volt']:+} +- {f['kgcm_per_volt_sd']} kg cm per volt")
    if "margin" in sections:
        mg = d["margin"]
        L += ["", "tipping margin: " + ("the least margin the model gave each play, and how it ended" if mg["plays"]
                                        else "no play with a margin known")]
        if mg["plays"]:
            L += ["| play | move | margin mm | outcome | worst off the model deg (nose up / roll) | verdict today | "
                  "numbers from |", "|---|---|---|---|---|---|---|"]
        for p in mg["plays"]:
            w = "-" if p["worst_deg"] is None else (
                f"{p['worst_deg']:.1f}" + (f" ({p['worst_nose_up']:+.1f} / {p['worst_roll']:+.1f})"
                                           if p["worst_nose_up"] is not None else ""))
            v = "own path" if p.get("own_path") else "-" if p.get("tips") is None else "tips" if p["tips"] else "plays"
            L.append(f"| {_who(p)} | {p['move']} | {p['margin_mm']:.1f} | {p['outcome']}"
                     f"{' (' + p['why'][:40] + ')' if p['why'] else ''} | {w} | {v} | {p['numbers_from']} |")
        L.append(f"on the one path: held {mg['held']} (least margin {_f(mg['held_least_mm'], '{:.1f}')} mm), went over "
                 f"{mg['over']} (most margin {_f(mg['over_most_mm'], '{:.1f}')} mm); {mg['no_margin']} plays with no "
                 f"margin known (recordings without the watch's margin or the keys to ask the predictor)")
        L.append(mg["why"])
        o = mg.get("own_path") or {}
        if o.get("held") or o.get("over"):
            L.append(f"moves with their own path and checks (the rear-up), apart: {o['held']} held, {o['over']} went over "
                     "(by the servos giving way and the stand's lean: worklist items 10, 22 to 26)")
        v = mg.get("verdict") or {}
        if v.get("asked"):
            L.append(f"the predictor's verdict today, asked again for {v['asked']} of them: of those that went over it "
                     f"refuses {v['over_refused']} and plays {v['over_passed']}; of those that held it refuses "
                     f"{v['held_refused']} and plays {v['held_passed']}")
    if "charge" in sections:
        ch = d["charge"]
        L += ["", "the pack's charge: the rested voltage against the time in each state since boot",
              "| boot | recorded s | rested mV first -> last | % by the spec's curve | s per state |", "|---|---|---|---|---|"]
        for b in ch["boots"]:
            L.append(f"| b{b['boot']} | {b['span_s']:.0f} | {b['first_mv']} -> {b['last_mv']} | {b['first_pct']} -> "
                     f"{b['last_pct']} | {', '.join(f'{k} {v:.0f}' for k, v in b['seconds'].items())} |")
        if ch.get("spells"):
            L += [f"spells of one state of {P.LOOP_PACK_SPELL_MIN_S} s or more (the rested readings from {battery.RESTED_S} s in), "
                  "by state and the pack's level:",
                  "| boot | state | from s | s | rested mV first -> last | fall mV/min |", "|---|---|---|---|---|---|"]
            for sp in sorted(ch["spells"], key=lambda x: (STATES.index(x["state"]), -x["first_mv"])):
                L.append(f"| b{sp['boot']} | {sp['state']} | {sp['start_s']:.0f} | {sp['span_s']:.0f} | {sp['first_mv']} -> "
                         f"{sp['last_mv']} | {sp['mv_per_min']:.0f} |")
        if ch["slopes"]:
            names = ch["levels"]
            sds = [v["mv_per_min_sd"] for v in ch["slopes"].values()]
            L.append(f"the rested voltage's fall per state on a full pack ({names[0]} mV), each 10 s step's fall that "
                     f"times its level's factor (one fit over every step of every boot; {ch['left_out_s']} s across a "
                     "change of the servos' power left out"
                     + ("; +- the spread over the boots drawn again)" if any(x is not None for x in sds) else
                        "; too few boots for a spread)") + ":")
            for k, v in ch["slopes"].items():
                q1, q2, q3 = v["mv_quartiles"]
                where = f"its seconds at {q1}..{q3} mV, median {q2}"
                if v["full_s"] < P.LOOP_PACK_STATE_MIN_S:
                    where += f"; {v['full_s']} s on a full pack: " + (
                        "its number there rests on the factors" if not v["untold_s"] else
                        f"{v['untold_s']} s at a level whose factor is not told, so in part its fall where it was")
                L.append(f"  {k} {v['mv_per_min']:.1f}" + ("" if v["mv_per_min_sd"] is None else f" +- {v['mv_per_min_sd']:.1f}")
                         + f" mV/min ({where})")
            L.append("the pack's fall for the same work at each level, against a full pack (fitted; the spec's curve, "
                     "its mV per % against its full pack's): " + "; ".join(
                         f"{x['level']} " + (f"{x['factor']:.2f}" + ("" if x["sd"] is None else f" +- {x['sd']:.2f}")
                                             if x["fitted"] else "not told")
                         + f" (spec {x['spec']:.2f})" for x in ch["level_factors"]))
            L.append(f"  (walking longer than {battery.RESTED_S} s the reading is under load, so the walking fall holds "
                     "its sag)")
            lying, stand = ch["slopes"].get("lying"), ch["slopes"].get("standing")
            if lying and stand:
                L.append(f"lying with the servos on against standing (worklist item 29): {lying['mv_per_min']:.1f} against "
                         f"{stand['mv_per_min']:.1f} mV/min by the fit; the spells above are the direct comparison")
            else:
                L.append(f"lying with the servos on against standing (worklist item 29): {ch['seconds'].get('lying', 0)} s lying, "
                         f"{ch['seconds'].get('standing', 0)} s standing; a fall needs {P.LOOP_PACK_STATE_MIN_S} s of each")
        elif ch.get("why"):
            L.append(ch["why"])
        L.append(f"the widest boot spans {ch['widest_mv']} mV of the curve's {ch['curve_span_mv']}"
                 + (": enough to measure the curve (each boot's curve: --json)" if ch["curve_enough"] else
                    f": not enough to measure the curve (it needs {P.LOOP_PACK_COVER_SHARE:.0%} of its range in one boot)"))
    if "corrections" in sections:
        co = d["corrections"]
        L += ["", "the board's corrections per held pose (deg, nose up + / roll right side up +; mean +- spread between holds)",
              "| pose | holds | s | correction nose up | correction roll | measured - reference nose up | roll | off zero |",
              "|---|---|---|---|---|---|---|---|"]

        def ms(x: dict | None) -> str:
            return "-" if not x else f"{x['mean']:+.2f}" + ("" if x["sd"] is None else f" +- {x['sd']:.2f}")

        for p in co["poses"]:
            off = "; ".join(f"{o['what']} {o['mean']:+.2f}: {o['points_at']}" for o in p["off_zero"]) or "-"
            L.append(f"| {p['pose']} | {p['holds']} | {p['s']:.0f} | {ms(p.get('corr_nose_up'))} | {ms(p.get('corr_roll'))} | "
                     f"{ms(p.get('off_nose_up'))} | {ms(p.get('off_roll'))} | {off} |")
        if not co["poses"]:
            L.append("no held pose in these recordings")
    if "poses" in sections and "poses" in d:
        po = d["poses"]
        L += ["", "every held pose against today's model: each run of a play's frames on one support held "
                  f"{P.LOOP_PLAYS_RUN_MIN_S} s or more, measured - model (deg, nose up + / roll right side up +; mean +- spread "
                  "between runs)"]
        if po["poses"]:
            L += ["| move | support | runs | boots | model nose up | model roll | measured - model nose up | roll |",
                  "|---|---|---|---|---|---|---|---|"]

        def mr(x: dict) -> str:
            return f"{x['mean']:+.2f}" + ("" if x["sd"] is None else f" +- {x['sd']:.2f}")

        for p in po["poses"]:
            L.append(f"| {p['move']} | {p['support']} | {p['runs']} | {','.join(map(str, p['boots']))} | "
                     f"{p['model_nose_up']:+.1f} | {p['model_roll']:+.1f} | {mr(p['d_nose_up'])} | {mr(p['d_roll'])} |")
        if not po["poses"]:
            L.append("no held run in these recordings (or no core library to ask)")
    if "rock" in sections and "rock" in d:
        rk = d["rock"]
        L += ["", f"the trot's rock against the model's pendulum ([model.travel] trot_rock_extra_ms {rk['extra_ms']}): "
                  "the tip each diagonal ends with (deg of roll, + toward the front foot in the air)"]
        if rk["groups"]:
            L += ["| build | boots | dir | mm/s | stride mm | swing | lift mm | diagonals | landed mm | tip | spread | "
                  "model | measured - model |", "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for g in rk["groups"]:
            L.append(f"| {g['build']} | {','.join(map(str, g['boots'])) or '-'} | {g['dir']} | {g['speed_mm_s']:.1f} | "
                     f"{g['stride_mm']:.1f} | {g['swing_ticks']} | {g['lift_mm']} | {g['diagonals']} | "
                     f"{g['land_mm']:+.1f} | {g['tip_deg']:+.2f} | {g['tip_sd_deg']:.2f} | {g['model_deg']:+.2f} | "
                     f"{g['off_deg']:+.2f} |")
        if rk["groups"]:
            L.append(f"all groups: {rk['rms_deg']:.2f} deg rms (the feet's catch {rk['catch_deg']:.2f} deg); the 8-tick "
                     f"swing lifting 8 mm: {_f(rk.get('short_rms_deg'))}"
                     + (f", best at trot_rock_extra_ms {rk['short_best_extra_ms']} ({rk['short_best_rms_deg']:.2f} rms)"
                        if "short_best_extra_ms" in rk else ""))
            if "long_mean_off_deg" in rk:
                L.append(f"the longer swings: measured - model {rk['long_mean_off_deg']:+.2f} deg on average "
                         "(worklist \"The trot's rock\")")
        if rk.get("why"):
            L.append(rk["why"])
        if rk.get("few"):
            L.append(f"{rk['few']} diagonals in groups of fewer than {P.LOOP_ROCK_LEAST} are not counted")
    if "walks" in sections and "walks" in d:
        from kilo.logs import walks

        L += ["", walks.format_report(d["walks"])]
    for b in d.get("unreadable", []):
        L.append(f"unreadable: {b}")
    return "\n".join(L).lstrip("\n")


def main(args: Any) -> int:
    r = collect(args.files)
    d = report(r)
    if args.json:
        print(json.dumps(d, indent=1, default=str))
    else:
        only = tuple(args.only.split(",")) if args.only else SECTIONS
        print(f"{r.boots} boots, {len(r.plays)} plays, {len(r.charges)} whole boots, {len(r.holds)} held poses, "
              f"{len(r.diagonals)} trot diagonals, {len(r.walks)} walks")
        if r.maintenance:
            print(f"maintenance in boots {', '.join(map(str, r.maintenance))}: the battery's readings then left out")
        print(format_report(d, only))
    return 0
