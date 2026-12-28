"""``python -m kilo.logs errors [DIR|FILE ...] [--boot N] [--json]``: how wrong the model was on each run, in one
account.

Every quantity the model predicts and a recording measures, as a residual: measured less the model, with its
unit. Each is read by the code that already reads it (nothing here computes a reading of its own):

- **tricks** (kilo.logs.watch.judge): per trick play and frame, the mean nose up and roll over the readings
  while the model moves into that frame and holds it;
- **room** (the same): at a stop or fall, which way and how far past the model's room to tip the reading went;
- **poses** (kilo.logs.learn.held_runs, holds_of): per run of a play's frames on one support held 0.5 s or
  more, its nose up and roll; per posture held still (STAND, SIT, REST, STANCE), the same against the
  posture's attitude;
- **walk turn** (kilo.logs.walks): per stretch of a walk at one setting, the gyro's yaw rate against the
  model's share of what the feet ask plus the gait's own turn;
- **walk swing** (kilo.logs.walks, learn.rock): the roll's and the nose up's swing per step cycle against the
  plan's, and each straight trot's rock against the model's pendulum;
- **ground** (kilo.logs.wall through walks): the ground fraction of a walk toward a wall, where it counts;
- **battery** (kilo.logs.battery): each counted play's dip against the dip the battery table allows the move
  (its limit less the floor);
- **verdicts** (kilo.logs.learn.plays_of): the predictor's verdict (plays or tips) against how the play ended;
  1 when they disagree, 0 when they agree;
- **board** (here: the board's law, body/src/core/balance.cpp, replayed): per stretch of the board's balance,
  the rms of its reported correction less what its law gives from the tilt, the reference and the rate it
  reported;
- **strength** (kilo.logs.learn.legs): at a give-way, the peak servo load less ``hold_kgcm``.

Every boot is predicted again with today's model (the spec as it is now, the predictor built from
this checkout), as ``kilo log learn`` does. Where the recording carries its own build's prediction (the trick
plays' own path, or what the mind's watch compared on each reading, its EXPECTED records: what ran on
Kilo; the board's reference in a held posture, the walk plan's swing), that is shown beside (``own``); the
walks' swing has only the plan's own.

What each residual is expected to be: the spread of the same quantity (the same move and design and frame,
gait and motion, pose, ...) over the earlier boots of the same family. A family is the board's protocol
major version (the index's ``protocol``: 2, the boots before the keys were recorded; 3, from boot 19). The
expectation needs MIN_EARLIER values from MIN_BOOTS boots, else it says there is too little to say. A
residual further from the earlier mean than SURPRISE_K times their spread (and at least the unit's FLOOR) is
a surprise; the report leads with the surprises, each with the model numbers it bears on (QUANTITIES).

A score per area and boot: the rms of its residuals (the verdicts: the share wrong), so "is the model
getting better" is one table.

What a command already writes back into the spec, and what is only reported: WRITTEN_BACK.

The whole data/ takes about half a minute; each boot's residuals are cached (CACHE_DIR) under the
recordings' sizes and times and a hash of the spec, this code and the engine's sources.
"""

from __future__ import annotations

import ctypes
import dataclasses
import hashlib
import json
import math
import os
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from kilo import core
from kilo.logs import battery, learn
from kilo.protocol import kilo_spec

A16 = 16.0  # an angle of TELEMETRY's, a degree

CACHE_VERSION = 3
SURPRISE_K = 3.0       # a residual this many spreads from the earlier mean is a surprise
MIN_EARLIER = 3        # the expectation needs this many earlier values
MIN_BOOTS = 2          # ...from this many earlier boots
WAY_GAP_US = 400_000   # readings of one move further apart are two
MIN_READINGS = 3       # a frame's mean counts with this many readings
BOARD_MIN_S = 1.0      # a stretch of the board's balance counts when this long
FLOOR = {"deg": 1.0, "deg/s": 1.0, "mV": 100.0, "frac": 0.05, "kg cm": 0.1, "wrong": 0.8}
# the least a residual must be off its expectation to surprise, per unit (the readings' own resolution and
# the run-to-run noise no spread from three values shows); a verdict surprises when it is wrong where the
# earlier ones were right (share wrong under 0.2), or right where they were wrong
GAITS = ("walk", "trot", "crawl")
REPO = Path(__file__).resolve().parents[3]
CACHE_DIR = Path(os.environ.get("XDG_CACHE_HOME") or Path.home() / ".cache") / "kilo" / "errors"


@dataclass(frozen=True)
class Q:
    area: str
    unit: str
    what: str
    spec: tuple[str, ...]                 # the spec's keys ({gait}: walk, trot, crawl)
    items: tuple[tuple[int, str], ...]    # docs/known-gaps-worklist.md items: number and title


# Each quantity: its area, unit, what it is, the model numbers it bears on and the worklist items. The tests
# hold every key to the spec and every item to the worklist's titles.
QUANTITIES: dict[str, Q] = {
    "trick_nose_up": Q("tricks", "deg", "a trick frame's nose up", (
        "model.correction.imu_pitch_deg", "model.correction.com_dx_mm", "model.correction.com_dz_mm",
        "model.correction.sag_deg_per_kg_cm", "model.correction.servo_give"), (
        (11, "Each servo's own behaviour, and the sway"), (3, "Tilt sensor offset, and what held poses keep"),
        (2, "Height of the centre of mass"), (12, "The predictor's legs do not give"))),
    "trick_roll": Q("tricks", "deg", "a trick frame's roll", (
        "model.correction.com_dy_mm", "model.correction.imu_roll_deg", "model.correction.leg_dz_mm",
        "model.correction.tripod_lean_deg"), (
        (1, "Centre of mass to the side, and the lean on the stand"), (16, "He pulls to the left"),
        (12, "The predictor's legs do not give"))),
    "way_nose_up": Q("way down", "deg", "a landing's or a way back's nose up", (
        "model.servo_lag_ms", "model.servo_tau_ms", "model.correction.com_dz_mm"), (
        (12, "The predictor's legs do not give"),)),
    "way_roll": Q("way down", "deg", "a landing's or a way back's roll", (
        "model.servo_lag_ms", "model.servo_tau_ms", "model.correction.com_dy_mm"), (
        (12, "The predictor's legs do not give"),)),
    "walk_nose_up": Q("walk pose", "deg", "a walk's nose up against the model's sway", (
        "model.correction.imu_pitch_deg", "model.correction.servo_give"), (
        (18, "The board is not told of the sway"), (3, "Tilt sensor offset, and what held poses keep"))),
    "walk_roll": Q("walk pose", "deg", "a walk's roll against the model's sway", (
        "model.correction.imu_roll_deg", "model.correction.com_dy_mm", "model.sway.leg_stiffness_g_s2", "model.sway.leg_damping_g_s"), (
        (18, "The board is not told of the sway"), (16, "He pulls to the left"))),
    "past_room": Q("room", "deg", "how far past the room to tip the stop's reading went", (
        "model.correction.com_dz_mm", "model.correction.com_dy_mm", "model.foot_r_mm"), (
        (2, "Height of the centre of mass"), (24, "What the balance cannot take back"), (20, "Tipping margin"))),
    "pose_nose_up": Q("poses", "deg", "a held pose's nose up", (
        "model.correction.imu_pitch_deg", "model.correction.com_dx_mm", "model.correction.servo_give"), (
        (3, "Tilt sensor offset, and what held poses keep"), (12, "The predictor's legs do not give"))),
    "pose_roll": Q("poses", "deg", "a held pose's roll", (
        "model.correction.com_dy_mm", "model.correction.imu_roll_deg", "model.correction.leg_dz_mm",
        "model.correction.tripod_lean_deg"), (
        (1, "Centre of mass to the side, and the lean on the stand"), (16, "He pulls to the left"),
        (12, "The predictor's legs do not give"))),
    "posture_nose_up": Q("poses", "deg", "a posture's nose up, held still", (
        "model.correction.imu_pitch_deg",), ((3, "Tilt sensor offset, and what held poses keep"),)),
    "posture_roll": Q("poses", "deg", "a posture's roll, held still", (
        "model.correction.imu_roll_deg", "model.correction.leg_dz_mm"), (
        (3, "Tilt sensor offset, and what held poses keep"), (16, "He pulls to the left"))),
    "walk_yaw": Q("walk turn", "deg/s", "a walk's turn rate", (
        "model.travel.{gait}_steer_frac", "model.travel.{gait}_turn_frac", "model.travel.{gait}_yaw_dps",
        "model.travel.{gait}_turn_yaw_dps"), (
        (15, "Turning"), (16, "He pulls to the left"),
        (19, "The heading hold assumes the feet deliver the whole stride"))),
    "walk_roll_swing": Q("walk swing", "deg", "a walk's roll swing per step cycle (against the plan's own)", (
        "model.correction.servo_give", "model.servo_lag_ms", "model.servo_tau_ms"), (
        (18, "The board is not told of the sway"), (11, "Each servo's own behaviour, and the sway"))),
    "walk_nose_up_swing": Q("walk swing", "deg", "a walk's nose-up swing per step cycle (against the plan's own)", (
        "model.correction.servo_give", "model.servo_lag_ms", "model.servo_tau_ms"), (
        (18, "The board is not told of the sway"), (11, "Each servo's own behaviour, and the sway"))),
    "trot_rock": Q("walk swing", "deg", "the tip a straight trot's diagonals end with", (
        "model.travel.trot_rock_extra_ms",), ((17, "The trot's rock"),)),
    "ground_frac": Q("ground", "frac", "a walk's ground travel toward a wall, a share of the feet's", (
        "model.travel.{gait}_ground_frac",), ((14, "Ground travel of the trot and the crawl"),)),
    "dip": Q("battery", "mV", "a play's dip in the pack, against the table's", (
        "battery.pack.moves",), ((30, "Where the hardware gives out on a low pack"),)),
    "verdict": Q("verdicts", "wrong", "the predictor's verdict against how the play ended", (
        "model.stand_com_x_mm", "model.correction.com_dz_mm", "model.servo.hold_kgcm"), (
        (10, "What a leg servo holds, and at what voltage"), (20, "Tipping margin"))),
    "board_roll": Q("board", "deg", "the board's roll correction against its law", (
        "balance.kp_q8", "balance.kd_ms", "balance.deadband_deg", "balance.max_corr_deg",
        "balance.tripod_share_256"), (
        (22, "The balance on the hind feet"),)),
    "board_pitch": Q("board", "deg", "the board's nose-up correction against its law", (
        "balance.kp_q8", "balance.kd_ms", "balance.deadband_deg", "balance.max_corr_deg"), ()),
    "board_battery": Q("board", "mV", "the board's battery reading against its filter replayed from the raw counts", (
        "board_battery.mv_per_64", "board_battery.filter_shift", "board_battery.supply_filter_shift",
        "board_battery.supply_slack_q4"), (
        (67, "The filter still stands between a dip and the limits of the oldest boots"),
        (31, "The battery reading rises when the servos go on"))),
    "give_way": Q("strength", "kg cm", "the peak servo load of a play that gave way, against hold_kgcm", (
        "model.servo.hold_kgcm", "limits.load_held", "limits.load_gave"), ((10, "What a leg servo holds, and at what voltage"),)),
}
AREAS = ("tricks", "way down", "room", "poses", "walk pose", "walk turn", "walk swing", "ground", "battery", "verdicts", "board", "strength")

# What a command writes back into the spec (or a fixture) from the recordings today; every other number above
# is only reported.
WRITTEN_BACK = (
    ("battery.pack.moves", "kilo log battery --write, and kilo log refresh after every fetch (each move's battery "
                           "limit, from its plays' dips)"),
    ("battery.draw", "kilo log battery --write, and kilo log refresh (how far each thing he does draws the reading down)"),
    ("battery.bounds", "kilo log battery --write, and kilo log refresh (the voltages the hardware survived and "
                       "failed at)"),
    ("model.correction.*, model.servo_lag_ms, model.servo_tau_ms, LEG_LB_MM, LEG_W_MM",
     "kilo model fit --apply (the self-measurement's runs, C5)"),
    ("model.travel.*_yaw_dps, *_turn_yaw_dps", "kilo log refresh --write (each gait's own turn: the mean over "
                                               "boots of its walks)"),
    ("model.travel.*_ground_frac", "kilo log refresh --write (how far each gait goes of what its feet push: the mean over "
                                   "boots of its walks toward a wall)"),
)


@dataclass
class Residual:
    boot: int
    quantity: str           # a key of QUANTITIES
    group: str              # what makes two values the same quantity: the move and design, frame, gait ...
    where: str              # this one
    value: float            # measured - today's model
    own: float | None = None  # measured - the boot's own build's prediction, where the recording has it
    t_s: float | None = None
    gait: str | None = None

    @property
    def area(self) -> str:
        return QUANTITIES[self.quantity].area

    @property
    def unit(self) -> str:
        return QUANTITIES[self.quantity].unit


# ---- the residuals of one boot ---------------------------------------------------------------------

def _design(bp: list[Any], move: str, t_us: int) -> int:
    """The design of the play of ``move`` around t_us (kilo.logs.battery's reading of its PLAY_BEGIN), 1 when
    no counted play holds it."""
    from kilo.tricks.skills import ENGINE_MOVE_VARIANTS

    name = ENGINE_MOVE_VARIANTS.get(move, move)
    for p in bp:
        if p.move == name and p.t_us - 2_000_000 <= t_us <= p.end_us:
            return p.design
    return 1


def _way(axis: str, ahead: float) -> str:
    if axis == "roll":
        return "right side up" if ahead > 0 else "left side up"
    return "nose down" if ahead > 0 else "nose up"   # TELEMETRY pitch: nose down +


def trick_residuals(s: Any, judged: list[tuple[Any, dict[str, Any]]], bp: list[Any], boot: int) -> list[Residual]:
    """Per play and frame, measured - today's model (the watch's judgement with the predictor asked again);
    beside it the boot's own build's prediction when the recording carries it; at a stop past the room, how
    far past."""
    from kilo.logs import watch

    out: list[Residual] = []
    for p, j in judged:
        if p.reason in ("FAILED", "REFUSED") or "frames" not in j:
            continue
        mine = j.get("by") in ("mind", "kilo")
        today = watch.judge(p) if mine else j
        own = {f["frame"]: f for f in j["frames"]} if mine else {}
        d = _design(bp, p.name, p.t_us)
        t = round(s.uptime_s(p.t_us), 2)
        for f in today.get("frames", []):
            if f["readings"] < MIN_READINGS:
                continue
            o = own.get(f["frame"])
            for q, ax in (("trick_nose_up", "nose_up"), ("trick_roll", "roll")):
                out.append(Residual(boot, q, f"{p.name} design {d} frame {f['frame']}",
                                    f"{p.name} at {t:.0f} s, frame {f['frame']} ({f['readings']} readings)", f[ax],
                                    None if o is None else o[ax], t))
        on = today.get("onset")
        if on and on["rule"] == "ROOM":
            ow = j.get("onset") if mine else None
            out.append(Residual(boot, "past_room", f"{p.name} design {d} {_way(on['axis'], on['ahead'])}",
                                f"{p.name} at {t:.0f} s ({p.reason}): the {on['axis']} {on['ahead']:+.1f} past the "
                                f"move, its room {on['room']:.1f}", round(abs(on["ahead"]) - on["room"], 2),
                                None if not ow or ow["rule"] != "ROOM" else round(abs(ow["ahead"]) - ow["room"], 2), t))
    return out


def way_residuals(s: Any, boot: int) -> list[Residual]:
    """What the watch compares outside a play, from the watch's readings: each landing, way back and walk, measured -
    the model his mind went by, its mean over the readings of an axis that model predicts."""
    from kilo.logs import events

    out: list[Residual] = []
    spans: list[list[events.WatchSample]] = []
    for o in events.watch(s, None):
        if spans and spans[-1][-1].move == o.move and o.t_us - spans[-1][-1].t_us < WAY_GAP_US:
            spans[-1].append(o)
        else:
            spans.append([o])
    for x in spans:
        if x[0].move == "PLAY" or len(x) < MIN_READINGS:
            continue
        kind, t = "walk" if x[0].move == "WALK" else "way", round(s.uptime_s(x[0].t_us), 2)
        name = x[0].move.lower().replace("_", " ")
        for q, i, sign in ((f"{kind}_nose_up", 1, -1), (f"{kind}_roll", 0, 1)):
            v = [sign * o.off[i] for o in x if o.predicted[i]]
            if v and q in QUANTITIES:
                mean = round(sum(v) / len(v), 2)
                out.append(Residual(boot, q, name, f"{name} at {t:.0f} s ({len(v)} readings)", mean, mean, t))
    return out


def pose_residuals(s: Any, r: learn.Readings, bp: list[Any], boot: int) -> list[Residual]:
    """Each held run of a play on one support (today's model), and each posture held still against the
    posture's attitude today (own: against the reference the board held)."""
    from kilo.protocol import kilo_protocol as P

    out: list[Residual] = []
    for h in r.runs:
        t = round(s.uptime_s(h.t_us), 2)
        sup = learn.SUPPORT.get(h.support, f"support {h.support}")
        g = f"{h.move} design {_design(bp, h.move, h.t_us)} {sup}"
        w = f"{h.move} at {t:.0f} s, frames {h.frames[0]}-{h.frames[1]} on {sup}"
        out.append(Residual(boot, "pose_nose_up", g, w, h.d_nose_up, None, t))
        out.append(Residual(boot, "pose_roll", g, w, h.d_roll, None, t))
    tel = s.telemetry()
    for h in r.holds:
        if h.kind != "posture":
            continue
        name = h.pose.replace(" (by attitude)", "")
        att = P.POSTURE_ATTITUDE.get(name.lower())   # TELEMETRY pitch (nose down +), roll
        ms = [m for t, m in tel if h.t_us <= t <= h.t_us + h.s * 1e6]
        if att is None or not ms:
            continue
        t = round(s.uptime_s(h.t_us), 2)
        nose = sum(-m.pitch for m in ms) / A16 / len(ms)
        roll = sum(m.roll for m in ms) / A16 / len(ms)
        w = f"{h.pose} at {t:.0f} s, {h.s:.1f} s held"
        out.append(Residual(boot, "posture_nose_up", name, w, round(nose + att[0], 2), h.off_nose_up, t))
        out.append(Residual(boot, "posture_roll", name, w, round(roll - att[1], 2), h.off_roll, t))
    return out


def walk_residuals(r: learn.Readings, boot: int, model: Any = None) -> list[Residual]:
    """Each walk's stretches against [model.travel] today (the turn) and against the plan's own swing; its
    ground fraction toward a wall where it counts; each straight trot's rock against the pendulum."""
    from kilo.logs import walks
    from kilo.planner.model import BodyModel

    m = model or BodyModel()
    out: list[Residual] = []
    for f in r.walks:
        for row in f.rows:
            g = f"{row.gait} {row.motion} ({row.kernel})"
            w = f"walk {f.run} at {row.t_s:.0f} s: {row.gait} {row.dir} {row.speed:.0f} mm/s, {row.seconds:.1f} s"
            if row.yaw_dps is not None and row.wheels_dps is not None and row.gait in GAITS:
                y = walks.model_yaw(m, row.gait, row.motion, row.wheels_dps)
                out.append(Residual(boot, "walk_yaw", g, w, round(row.yaw_dps - y, 2), None, row.t_s, row.gait))
            if row.roll_swing is not None and row.roll_swing_model is not None:
                out.append(Residual(boot, "walk_roll_swing", g, w, round(row.roll_swing - row.roll_swing_model, 2),
                                    None, row.t_s, row.gait))
            if row.pitch_swing is not None and row.pitch_swing_model is not None:
                out.append(Residual(boot, "walk_nose_up_swing", g, w, round(row.pitch_swing - row.pitch_swing_model, 2),
                                    None, row.t_s, row.gait))
        if f.wall and walks.counts(f.wall) and m.ground_frac_of(f.wall["gait"]) is not None:
            out.append(Residual(boot, "ground_frac", f"{f.wall['gait']} ({f.kernel})",
                                f"walk {f.run}: {f.wall['gait']} {f.wall['speed']:.0f} mm/s toward a wall",
                                round(f.wall["ground_frac"] - m.ground_frac_of(f.wall["gait"]), 3), None, None,
                                f.wall["gait"]))
    if r.diagonals:
        rk = learn.rock(r.diagonals, m)
        for g in rk["groups"]:
            out.append(Residual(boot, "trot_rock", f"trot {g['dir']} swing {g['swing_ticks']} lift {g['lift_mm']}",
                                f"trot {g['dir']} {g['speed_mm_s']:.0f} mm/s, {g['diagonals']} diagonals",
                                g["off_deg"], None, None, "trot"))
    return out


def battery_residuals(bp: list[Any], boot: int) -> list[Residual]:
    """Each play the battery table counts (DONE, or past its peak load) of a move the table holds at the
    play's design: its dip less the table's (the limit less the floor it was written against)."""
    t = battery.read_table()
    floor = t.pack_floor_mv or t.floor_mv
    out = []
    for p in bp:
        e = t.moves.get(p.move)
        if e is None or e.design != p.design or not (p.reason == "DONE" or p.past_peak):
            continue
        out.append(Residual(boot, "dip", f"{p.move} design {p.design}",
                            f"{p.move} ({p.reason}): {p.rested_mv} mV at rest, {p.dip_mv} mV dip; the table "
                            f"{e.limit_mv - floor} ({e.plays} plays)", float(p.dip_mv - (e.limit_mv - floor))))
    return out


def play_residuals(s: Any, r: learn.Readings, bp: list[Any], boot: int, hold_kgcm: float) -> list[Residual]:
    """The verdict against the outcome (moves on the one path, the predictor asked); the load at a give-way."""
    out = []
    for p in r.plays:
        t = round(p.uptime_s, 2)
        d = _design(bp, p.move, p.t_us)
        if p.tips is not None and not p.own_path and p.outcome in ("held", "off balance", "fell"):
            wrong = bool(p.tips) != (p.outcome != "held")
            out.append(Residual(boot, "verdict", f"{p.move} design {d}",
                                f"{p.move} at {t:.0f} s: {'tips' if p.tips else 'plays'} today, {p.outcome}",
                                1.0 if wrong else 0.0, None, t))
        if p.load_kgcm is not None and learn.legs(p) == "gave way":
            out.append(Residual(boot, "give_way", f"{p.move} design {d}",
                                f"{p.move} at {t:.0f} s: gave way at a peak of {p.load_kgcm:.2f} kg cm "
                                f"({p.load_joint or '?'}), {p.rested_mv or '?'} mV at rest",
                                round(p.load_kgcm - hold_kgcm, 2), None, t))
    return out


# ---- the board's law -------------------------------------------------------------------------------

def board_law(s: Any) -> list[dict[str, Any]]:
    """Each stretch of BOARD_MIN_S or more in which the board's balance ran (TELEMETRY BALANCE_ACTIVE, not
    held, not a stream's geometric balance) with the correction it reported against its law replayed from
    the stretch's first reading: every tick from the readings (each reading's tilt and rate held to the next,
    the readings come every other tick), the gains the last SET_BALANCE sent, else the spec's. Per axis the
    rms of reported less replayed (deg) and the largest correction."""
    from kilo.logs import proto2
    from kilo.protocol import kilo_protocol as P

    board, structs = core.board(), core.board_header().structs
    law = structs["vb_law"]
    F = P.TelemetryFlags
    d = P.BALANCE_DEFAULTS
    gains = [(0, (d["kp_q8"], d["kd_ms"], d["deadband_deg"], d["max_corr_deg"]))]
    gains += [(f.t_us, (f.msg.kp_q8, f.msg.kd_ms, f.msg.deadband_deg, f.msg.max_corr_deg)) for f in s.frames
              if f.direction == "tx" and isinstance(f.msg, P.SetBalance)]
    tri_bits = int(P.SupportFlags.RB | P.SupportFlags.LB | P.SupportFlags.TAIL)
    spans: list[list[tuple[int, Any]]] = []
    prev = None
    for t, m in s.telemetry():
        fl = int(getattr(m, "flags", 0) or 0)
        ok = (fl & F.BALANCE_ACTIVE and not fl & F.BALANCE_HELD and not fl & F.STREAM and fl & F.SERVOS_POWERED
              and proto2.mode_name(int(m.mode)) not in ("STREAM", "GAIT"))
        if ok and prev is not None and spans and ((m.tick - prev.tick) & 0xFFFF) <= 4 \
                and (int(getattr(m, "support", 0)) == tri_bits) == (int(getattr(prev, "support", 0)) == tri_bits):
            spans[-1].append((t, m))
        elif ok:
            spans.append([(t, m)])
        prev = m if ok else None
    out = []
    for sp in spans:
        if (sp[-1][0] - sp[0][0]) / 1e6 < BOARD_MIN_S:
            continue
        t0, m0 = sp[0]
        kp, kd, db, mx = [g for tt, g in gains if tt <= t0][-1]
        tri = int(getattr(m0, "support", 0)) == tri_bits
        kp_roll = (kp * P.BALANCE_TRIPOD_SHARE_256 + 128) >> 8 if tri else kp
        axes = {"roll": ("roll", "ref_roll", "rate_roll", "corr_roll", kp_roll, True),
                "pitch": ("pitch", "ref_pitch", "rate_pitch", "corr_pitch", kp, not tri)}
        readings = structs["vb_law_reading"] * len(sp)
        row: dict[str, Any] = {"t_us": t0, "s": round((sp[-1][0] - t0) / 1e6, 2), "readings": len(sp),
                               "mode": proto2.mode_name(int(m0.mode)), "tripod": tri}
        for ax, (meas, ref, rate, corr, k, active) in axes.items():
            said = [int(getattr(m, corr)) for _, m in sp]
            r = readings(*((0 if i == 0 else (m.tick - sp[i - 1][1].tick) & 0xFFFF, int(getattr(m, meas)),
                            int(getattr(m, ref)), int(getattr(m, rate)), said[i]) for i, (_, m) in enumerate(sp)))
            board.vb_law_replay(ctypes.byref(law(active, k, kd, db, mx)), r, len(sp))
            sq = sum((c - x.corr) ** 2 for c, x in zip(said[1:], r[1:]))
            big = max(map(abs, said))
            row[ax] = {"rms": round(math.sqrt(sq / max(1, len(sp) - 1)) / 16, 2), "largest": round(big / 16, 2)}
        out.append(row)
    return out


def board_residuals(s: Any, boot: int) -> list[Residual]:
    out = []
    for row in board_law(s):
        t = round(s.uptime_s(row["t_us"]), 2)
        g = f"{row['mode']}{' on the hind feet and the tail' if row['tripod'] else ''}"
        for ax, q in (("roll", "board_roll"), ("pitch", "board_pitch")):
            if ax == "pitch" and row["tripod"]:
                continue
            out.append(Residual(boot, q, g, f"{g} at {t:.0f} s, {row['s']:.1f} s (correction up to "
                                            f"{row[ax]['largest']:.1f})", row[ax]["rms"], None, t))
    off = battery.against_reported(s)
    if off:
        out.append(Residual(boot, "board_battery", "the boot", f"{len(off)} readings (largest {max(off, key=abs):+d})",
                            round(math.sqrt(sum(x * x for x in off) / len(off)), 1)))
    return out


# ---- one boot --------------------------------------------------------------------------------------

def residuals_of(s: Any, source: str = "", judged: list | None = None, readings: learn.Readings | None = None,
                 boot: int | None = None) -> list[Residual]:
    """Every residual of one boot's recording (a kilo.logs.flight Stream). ``judged`` and ``readings``: the
    watch's judgements and learn's readings when the caller has them (the whole-boot check does)."""
    from kilo.logs import watch

    if boot is None:
        boot = learn.boot_of(s)
        if boot is None:
            boot = int(s.meta.get("boot", -1) or -1)
    if judged is None:
        judged = [(p, watch.judged(p)) for p in watch.plays(s)]
    r = readings if readings is not None else learn.read_stream(s, source)
    bp, _ = battery.plays_of(s, source)
    hold = kilo_spec.load()["model"]["servo"]["hold_kgcm"]
    return (trick_residuals(s, judged, bp, boot) + way_residuals(s, boot) + pose_residuals(s, r, bp, boot) + walk_residuals(r, boot)
            + battery_residuals(bp, boot) + play_residuals(s, r, bp, boot, hold) + board_residuals(s, boot))


# ---- every boot: the index, the cache --------------------------------------------------------------

@dataclass
class BootInfo:
    boot: int
    build: str | None
    protocol: str | None
    files: list[Path] = field(default_factory=list)

    @property
    def family(self) -> str:
        return family_of(self.protocol)


def family_of(protocol: str | None) -> str:
    """The family a boot's residuals are compared within: the board's protocol major version."""
    if not protocol:
        return "?"
    return f"protocol {protocol.split('.')[0]}"


def boots_of(data_dir: Path) -> list[BootInfo]:
    """Each boot the folder's index.json lists, with its flight recordings (the whole boot's and its run
    files: kilo.measure.score.boots joins their blocks, the fullest copy of each)."""
    idx = json.loads((data_dir / "index.json").read_text())
    out = []
    for b in idx.get("boots", []):
        files = [data_dir / f for f in b.get("files", {}) if f.endswith(".krec") and (data_dir / f).exists()]
        out.append(BootInfo(int(b["boot"]), b.get("mind_build"), b.get("protocol"), sorted(files)))
    return sorted(out, key=lambda b: b.boot)


_model_hash: str | None = None


def model_hash() -> str:
    """The spec, this folder's code and the engine's sources: a change in any of them re-reads every boot."""
    global _model_hash
    if _model_hash is None:
        h = hashlib.sha1(str(CACHE_VERSION).encode())
        paths = [*kilo_spec.paths(), *sorted((REPO / "mind" / "kilo" / "logs").glob("*.py")),
                 *sorted((REPO / "kernel" / "mind" / "engine").glob("**/*.[hc]*")),
                 *sorted((REPO / "kernel" / "mind" / "tricks").glob("**/*.[hc]*"))]
        for p in paths:
            if p.is_file():
                h.update(p.name.encode())
                h.update(p.read_bytes())
        _model_hash = h.hexdigest()
    return _model_hash


def _cache_path(files: list[Path]) -> Path:
    h = hashlib.sha1(model_hash().encode())
    for f in files:
        st = f.stat()
        h.update(f"{f.resolve()}:{st.st_size}:{st.st_mtime_ns}".encode())
    return CACHE_DIR / f"{h.hexdigest()[:20]}.json"


def boot_residuals(b: BootInfo, cache: bool = True) -> list[Residual]:
    """A boot's residuals, from the cache when the recordings, the spec and the code are as they were."""
    from kilo.measure import score

    if not b.files:
        return []
    cp = _cache_path(b.files)
    if cache and cp.exists():
        try:
            return [Residual(**x) for x in json.loads(cp.read_text())]
        except (ValueError, TypeError):
            pass
    streams = score.boots([str(f) for f in b.files])
    s = streams.get(b.boot)
    if s is None:
        return []
    out = residuals_of(s, str(b.files[0]), boot=b.boot)
    if cache:
        CACHE_DIR.mkdir(parents=True, exist_ok=True)
        cp.write_text(json.dumps([asdict(x) for x in out]))
    return out


# ---- expectations, surprises, scores ---------------------------------------------------------------

def _mean_sd(xs: list[float]) -> tuple[float, float]:
    m = sum(xs) / len(xs)
    return m, math.sqrt(sum((x - m) ** 2 for x in xs) / (len(xs) - 1)) if len(xs) > 1 else 0.0


def expect(x: Residual, earlier: list[Residual]) -> dict[str, Any]:
    """What x was expected to be from the same quantity and group in earlier boots (already of x's family):
    their mean and spread, the band a surprise is outside, and whether x is one; or why there is too little."""
    same = [e.value for e in earlier if e.quantity == x.quantity and e.group == x.group]
    boots = {e.boot for e in earlier if e.quantity == x.quantity and e.group == x.group}
    out: dict[str, Any] = {"n": len(same), "boots": len(boots)}
    if len(same) < MIN_EARLIER or len(boots) < MIN_BOOTS:
        out["why"] = f"{len(same)} earlier from {len(boots)} boots: too few to say"
        out["surprise"] = None
        return out
    mean, sd = _mean_sd(same)
    unit = QUANTITIES[x.quantity].unit
    band = FLOOR[unit] if unit == "wrong" else max(SURPRISE_K * sd, FLOOR[unit])
    out.update(mean=round(mean, 3), sd=round(sd, 3), band=round(band, 3),
               surprise=abs(x.value - mean) > band, off=round((x.value - mean) / band, 2) if band else 0.0)
    return out


def score(rs: list[Residual]) -> dict[str, dict[str, Any]]:
    """Per area: the rms of its residuals (the verdicts: the share wrong), and how many."""
    out: dict[str, dict[str, Any]] = {}
    for a in AREAS:
        xs = [r.value for r in rs if r.area == a]
        if not xs:
            continue
        unit = QUANTITIES[next(r.quantity for r in rs if r.area == a)].unit
        v = sum(xs) / len(xs) if unit == "wrong" else math.sqrt(sum(x * x for x in xs) / len(xs))
        out[a] = {"score": round(v, 3), "n": len(xs), "unit": "share wrong" if unit == "wrong" else unit}
    return out


@dataclass
class BootErrors:
    boot: int
    build: str | None
    family: str
    residuals: list[Residual]
    expected: list[dict[str, Any]]
    scores: dict[str, dict[str, Any]]
    moved: dict[str, dict[str, Any]] = field(default_factory=dict)

    @property
    def surprises(self) -> list[tuple[Residual, dict[str, Any]]]:
        xs = [(r, e) for r, e in zip(self.residuals, self.expected) if e.get("surprise")]
        return sorted(xs, key=lambda x: -abs(x[1]["off"]))

    def to_dict(self) -> dict[str, Any]:
        return {"boot": self.boot, "build": self.build, "family": self.family, "scores": self.scores,
                "moved": self.moved,
                "residuals": [dict(asdict(r), area=r.area, unit=r.unit, expected=e)
                              for r, e in zip(self.residuals, self.expected)]}


def account(this: list[Residual], boot: int, build: str | None, family: str,
            history: dict[int, tuple[str, list[Residual]]]) -> BootErrors:
    """One boot's residuals against the earlier boots of its family (history: boot -> (family, residuals))."""
    earlier = [r for b, (fam, rs) in history.items() if b < boot and fam == family for r in rs]
    sc = score(this)
    moved: dict[str, dict[str, Any]] = {}
    for a, v in sc.items():
        before = [score(rs)[a]["score"] for b, (fam, rs) in sorted(history.items())
                  if b < boot and fam == family and any(r.area == a for r in rs)]
        if len(before) >= MIN_BOOTS:
            lo, hi = min(before), max(before)
            if not lo <= v["score"] <= hi:
                moved[a] = {"score": v["score"], "earlier": [lo, hi], "boots": len(before),
                            "way": "worse" if v["score"] > hi else "better"}
    return BootErrors(boot, build, family, this, [expect(r, earlier) for r in this], sc, moved)


def collect(data_dir: Path, cache: bool = True) -> tuple[list[BootInfo], dict[int, tuple[str, list[Residual]]]]:
    infos = boots_of(data_dir)
    return infos, {b.boot: (b.family, boot_residuals(b, cache)) for b in infos}


# ---- printing --------------------------------------------------------------------------------------

HEADER = ("measured less the model, every boot predicted again with today's model (the spec now, the "
          "predictor built from this checkout); 'own': against the boot's own build's prediction where the "
          "recording carries it")


def _f(v: Any, fmt: str = "{:+.2f}") -> str:
    return "-" if v is None else fmt.format(v)


def points_at(r: Residual) -> str:
    q = QUANTITIES[r.quantity]
    keys = [k.replace("{gait}", r.gait or "{gait}") for k in q.spec]
    return ", ".join(keys) + "; worklist " + ", ".join(f"{n} ({t})" for n, t in q.items)


def format_surprise(r: Residual, e: dict[str, Any]) -> str:
    unit = r.unit
    if unit == "wrong":
        return (f"- {r.where}: the verdict was {'wrong' if r.value else 'right'}; earlier {e['mean']:.0%} wrong over "
                f"{e['n']} plays in {e['boots']} boots. Bears on {points_at(r)}")
    return (f"- {QUANTITIES[r.quantity].what}, {r.where}: {r.value:+.2f} {unit}"
            + ("" if r.own is None or r.own == r.value else f" (own {r.own:+.2f})")
            + f", expected {e['mean']:+.2f} +- {e['band']:.2f} ({e['n']} earlier in {e['boots']} boots)."
            + f" Bears on {points_at(r)}")


def _cell(sc: dict[str, dict[str, Any]], a: str) -> str:
    v = sc.get(a)
    if not v:
        return "-"
    return (f"{v['score']:.0%}" if v["unit"] == "share wrong" else f"{v['score']:.2f}") + f" ({v['n']})"


def format_scores(accounts: list[BootErrors]) -> str:
    units = {a: next((QUANTITIES[q].unit for q in QUANTITIES if QUANTITIES[q].area == a), "") for a in AREAS}
    L = ["the score per area and boot: the rms of measured - model (the verdicts: the share wrong), and how many",
         "| boot | build | family | " + " | ".join(f"{a} {units[a] if units[a] != 'wrong' else ''}".strip()
                                                   for a in AREAS) + " | surprises |",
         "|" + "---|" * (len(AREAS) + 4)]
    for x in accounts:
        if not x.residuals:
            L.append(f"| b{x.boot} | {x.build or '?'} | {x.family} | " + " | ".join("-" for _ in AREAS)
                     + " | nothing the model predicts was recorded |")
            continue
        L.append(f"| b{x.boot} | {x.build or '?'} | {x.family} | " + " | ".join(_cell(x.scores, a) for a in AREAS)
                 + f" | {len(x.surprises)} |")
    return "\n".join(L)


def format_moved(x: BootErrors) -> list[str]:
    return [f"- {a}: {v['score']:.2f}, the {v['boots']} earlier boots of its family {v['earlier'][0]:.2f} to "
            f"{v['earlier'][1]:.2f}: {v['way']}" for a, v in x.moved.items()]


def format_boot(x: BootErrors, everything: bool = True, max_surprises: int | None = None) -> str:
    sp = x.surprises
    L = [f"boot {x.boot} (build {x.build or '?'}, {x.family}): {len(x.residuals)} residuals, {len(sp)} surprises",
         f"({HEADER}; expected: the spread over the earlier boots of the family, a surprise more than "
         f"{SURPRISE_K:.0f} spreads or the unit's floor from their mean)"]
    if sp:
        L.append("surprises, the largest first:")
        shown = sp if max_surprises is None else sp[:max_surprises]
        L += [format_surprise(r, e) for r, e in shown]
        if len(shown) < len(sp):
            L.append(f"... and {len(sp) - len(shown)} more: python -m kilo.logs errors --boot {x.boot}")
    else:
        told = sum(1 for e in x.expected if e.get("surprise") is not None)
        L.append(f"no surprise ({told} of {len(x.residuals)} residuals had enough earlier boots to say)")
    L.append("scores: " + "; ".join(f"{a} {_cell(x.scores, a)}" for a in AREAS if a in x.scores))
    mv = format_moved(x)
    L += (["areas whose score moved out of the earlier boots' range:"] + mv) if mv else \
        ["no area's score moved out of the earlier boots' range (or too few earlier boots to say)"]
    if everything:
        L += ["", "every residual:", "| area | quantity | where | measured - model | own | expected | |",
              "|---|---|---|---|---|---|---|"]
        for r, e in sorted(zip(x.residuals, x.expected), key=lambda z: (AREAS.index(z[0].area), z[0].quantity,
                                                                        z[0].t_s or 0)):
            ex = (f"{e['mean']:+.2f} +- {e['band']:.2f}" if e.get("surprise") is not None else e.get("why", "-"))
            L.append(f"| {r.area} | {r.quantity} | {r.where} | {r.value:+.2f} {r.unit} | {_f(r.own)} | {ex} | "
                     f"{'SURPRISE' if e.get('surprise') else ''} |")
    return "\n".join(L)


def format_written_back() -> str:
    L = ["written back into the spec (or a fixture) by a command today:"]
    L += [f"- {k}: {how}" for k, how in WRITTEN_BACK]
    L.append("only reported: every other number above (the tricks' and poses' attitudes, the turn, the swing, the "
             "ground fraction, the margin and verdicts, the board's gains, hold_kgcm)")
    return "\n".join(L)


def boot_section(s: Any, judged: list, readings: learn.Readings, history_dir: Path | None) -> dict[str, Any]:
    """The whole-boot check's last section: this boot's residuals against the earlier boots in history_dir
    (its index and their cached residuals); none when not given."""
    this = residuals_of(s, judged=judged, readings=readings)
    boot = this[0].boot if this else (learn.boot_of(s) or -1)
    history: dict[int, tuple[str, list[Residual]]] = {}
    build = family = None
    if history_dir is not None and (history_dir / "index.json").exists():
        infos, history = collect(history_dir)
        me = next((b for b in infos if b.boot == boot), None)
        if me is not None:
            build, family = me.build, me.family
    if family is None:
        from kilo.logs import events

        proto = next((h.proto for h in events.hellos(s)), None)
        family = family_of(proto)
    return account(this, boot, build, family, history).to_dict() | {"history": history_dir is not None}


def from_dict(d: dict[str, Any]) -> BootErrors:
    rs = [Residual(**{k: v for k, v in x.items() if k in Residual.__dataclass_fields__}) for x in d["residuals"]]
    return BootErrors(d["boot"], d["build"], d["family"], rs, [x["expected"] for x in d["residuals"]], d["scores"],
                      d.get("moved", {}))


def format_section(d: dict[str, Any], max_surprises: int = 12) -> str:
    """At most a screen: the surprises and the areas whose score moved."""
    x = from_dict(d)
    head = "what this run says about the model (kilo.logs.errors)"
    if not d.get("history"):
        head += ": no earlier boots given, so no expectation"
    return head + "\n" + format_boot(x, everything=False, max_surprises=max_surprises)


def main(args: Any) -> int:
    from kilo.log import DEFAULT_DIR

    data_dir = Path(args.dir) if args.dir else DEFAULT_DIR
    infos, history = collect(data_dir, cache=not args.no_cache)
    accounts = [account(rs, b.boot, b.build, b.family, history) for b in infos for _, rs in [history[b.boot]]]
    if args.boot is not None:
        accounts = [x for x in accounts if x.boot == args.boot]
        if not accounts:
            print(f"no boot {args.boot} in {data_dir}/index.json")
            return 1
    if args.json:
        print(json.dumps({"header": HEADER, "boots": [x.to_dict() for x in accounts],
                          "written_back": [{"what": k, "how": h} for k, h in WRITTEN_BACK]}, indent=1, default=str))
        return 0
    if args.boot is not None:
        print(format_boot(accounts[0]))
        return 0
    print(f"{data_dir}: {len(infos)} boots; {HEADER}")
    print(format_scores(accounts))
    print()
    print(format_written_back())
    return 0
