"""The heading hold (kernel/mind/engine/heading.h, docs/walking-and-balance.md §17) in a closed loop:
the kernel's own engine (engine-judge --hold) walks the virtual body (the judge's RockingPhysics, its
legs giving as the model says, the body's balance loop on), and the body turns: one side's feet push
less than the other's (``grip``), and a stride difference turns him the model's steer_turn_frac of
what it would turn wheels (turning in place, the model's walk_turn_frac). The gyro's yaw rate goes
back to the hold tick by tick, three ticks behind the plan as on Kilo.

What it shows (simulation only; the virtual body's turn is kinematic, not the floor's tip onto the
left front corner): with the hold the yaw rate goes to near zero, without it the body keeps turning;
the roll and pitch, the plan's margins and the error against the prediction stay as without it;
turning in place he turns at the plan's rate both ways although his left feet slip.

    PYTHONPATH=mind python mind/tests/test_heading.py          # the study's table (docs, §17)
"""

from __future__ import annotations

import math
import statistics
import sys
from dataclasses import replace

import pytest

from kilo import engine as E
from kilo.measure.score import Judge
from kilo.planner.model import BodyModel
from kilo.vbody.pose import Key, PosePlayer
from kilo.vbody.sim import BALANCE_DEFAULTS

LOOKAHEAD = 3
M = BodyModel()
# a robot whose left legs give more (the fit's probable left hind, docs/model-fit-results.md) and slip:
# their push carries the body 0.4 of what the right legs' does
SOFT_LEFT = replace(M, servo_give=tuple(1.6 if j in (11, 15, 8, 12) else 1.0 for j in range(16)))
GRIP_LEFT = (0.4, 1.0, 1.0, 0.4)   # LF RF RB LB
GRIP_RIGHT = (1.0, 0.4, 0.4, 1.0)


def run(gait: str, speed: float, hold: bool = True, grip=GRIP_LEFT, turn_frac: float | None = None,
        model: BodyModel = SOFT_LEFT, ticks: int = 1500, at=(), learned: float = 0.0, bias: float = 0.0,
        direction: str = "forward") -> dict:
    """One walk of ``ticks`` on the turning virtual body: per tick the yaw rate, attitude, the plan's
    margin, the hold's trim and own turn learned (deg/s), the turn the plan asks. ``hold`` False: the
    readings never reach the hold (its trim from ``learned`` only). ``bias``: the gyro's offset left in
    the readings. ``turn_frac`` None: the model's (steer_turn_frac walking straight, the gait's turn_frac
    turning in place)."""
    turning = direction in ("left", "right")
    tf = (dict(M.turn_frac)[gait] if turning else M.steer_turn_frac) if turn_frac is None else turn_frac
    judge = Judge()
    old = PosePlayer.PHYSICS
    PosePlayer.PHYSICS = lambda m, **a: judge.make(m, turn_frac=tf, grip=grip, **a)
    try:
        g = PosePlayer(0, model)
    finally:
        PosePlayer.PHYSICS = old
    bal = dict(BALANCE_DEFAULTS, enable=1, kp_q8=253)
    ph = g.physics
    w = E.HeldWalk(gait, speed, ticks=ticks + LOOKAHEAD + 20, at=at, learned=learned, direction=direction)
    k0 = 10
    out = {k: [] for k in ("tick", "yaw", "heading", "roll", "pitch", "err_p", "err_r", "trim", "learned", "margin",
                           "lifting", "plan")}
    out["fell"] = False
    pred, info, plans = {}, {}, {}
    planned = 0
    done = False
    yaws: list = []
    try:
        for k in range(1, k0 + ticks):
            while not done and planned + k0 <= k + LOOKAHEAD:
                r = w.next(yaws if hold else ())
                yaws = []
                if r is None:
                    done = True
                    break
                row, trim, _, learned_now, plan_now = r
                plans[row.tick] = row
                info[row.tick] = (trim, learned_now, plan_now)
                pred[row.tick] = (row.pitch, row.roll)
                g.queue.append(Key(row.tick + k0, 0, row.support, list(row.x), list(row.z), pitch=row.pitch,
                                   roll=row.roll))
                planned += 1
            g.queue.sort(key=lambda q: q.tick)
            g.tick(k, (ph.pitch, ph.roll), ph.rates, bal, True)
            ph.step()
            yaws.append(ph.yaw_rate + bias)
            t = k - k0
            if t >= 0 and t in plans:
                out["tick"].append(t)
                out["yaw"].append(ph.yaw_rate)
                out["heading"].append(ph.heading)
                out["roll"].append(ph.roll)
                out["pitch"].append(ph.pitch)
                out["err_p"].append(ph.pitch - pred[t][0])
                out["err_r"].append(ph.roll - pred[t][1])
                out["trim"].append(info[t][0])
                out["learned"].append(info[t][1])
                out["plan"].append(info[t][2])
                out["margin"].append(plans[t].margin if bin(plans[t].lifting).count("1") == 1 else math.nan)
                out["lifting"].append(plans[t].lifting)
            if ph.fallen:
                out["fell"] = True
                break
    finally:
        w.close()
    return out


def window(o: dict, t0: int, t1: int | None = None) -> dict:
    """The numbers over plan ticks t0..t1: the mean yaw rate (deg/s), the heading turned, the roll and
    pitch swing per cycle (from LB's lifts), the rate of the error, the least margin, the trim."""
    t1 = o["tick"][-1] if t1 is None else t1
    idx = [i for i, t in enumerate(o["tick"]) if t0 <= t < t1]
    lifts = [i for i in idx[1:] if o["lifting"][i] & 8 and not o["lifting"][i - 1] & 8]
    cyc = list(zip(lifts, lifts[1:]))
    sw = lambda key: statistics.mean(max(o[key][a:b]) - min(o[key][a:b]) for a, b in cyc) if cyc else math.nan  # noqa
    rms = lambda v: math.sqrt(sum(x * x for x in v) / max(1, len(v)))  # noqa: E731
    secs = len(idx) * 0.02
    mg = [o["margin"][i] for i in idx if not math.isnan(o["margin"][i])]
    return {"yaw": (o["heading"][idx[-1]] - o["heading"][idx[0]]) / secs, "turned": o["heading"][idx[-1]],
            "plan": statistics.mean(o["plan"][i] for i in idx),
            "roll_swing": sw("roll"), "pitch_swing": sw("pitch"),
            "err": (rms([o["err_p"][i] for i in idx]), rms([o["err_r"][i] for i in idx])),
            "tilt": max(max(abs(o["roll"][i]), abs(o["pitch"][i])) for i in idx),
            # the largest tilt the engine's plan predicted (the reading less its error), and the mean error
            "tilt_plan": max(max(abs(o["roll"][i] - o["err_r"][i]), abs(o["pitch"][i] - o["err_p"][i])) for i in idx),
            "bias": (statistics.mean(o["err_p"][i] for i in idx), statistics.mean(o["err_r"][i] for i in idx)),
            "margin": min(mg, default=math.nan), "trim": o["trim"][idx[-1]], "learned": o["learned"][idx[-1]],
            "trim_range": (min(o["trim"][i] for i in idx), max(o["trim"][i] for i in idx))}


# ---- the tests ------------------------------------------------------------------------------------

@pytest.fixture(scope="module")
def walk58():
    return run("walk", 58.0, hold=False, ticks=900), run("walk", 58.0, hold=True, ticks=900)


def test_without_the_hold_the_soft_left_body_turns_left(walk58):
    free, _ = walk58
    assert not free["fell"]
    assert window(free, 300)["yaw"] > 2.0  # deg/s: the left side's feet push less, he turns left


def test_the_hold_brings_the_yaw_rate_near_zero(walk58):
    free, held = walk58
    assert not held["fell"]
    f, h = window(free, 450), window(held, 450)
    assert abs(h["yaw"]) < 0.15 * f["yaw"] and abs(h["yaw"]) < 0.4, (f["yaw"], h["yaw"])
    assert abs(held["heading"][-1]) < 10.0  # the heading it started with, within a few degrees
    assert h["learned"] > 0.5  # deg/s: the own turn learned to the left (the left side's slip), steered off
    assert abs(h["trim"]) < 0.6


def test_the_hold_does_not_upset_the_balance(walk58):
    free, held = walk58
    f, h = window(free, 450), window(held, 450)
    assert h["roll_swing"] < f["roll_swing"] + 0.5 and h["pitch_swing"] < f["pitch_swing"] + 0.5
    # The largest tilt: no more than the free walk's or the held walk's own plan, plus 0.5. The trimmed
    # walk leans, and the engine plans it to: its strides bent (trim -0.42, the left side's longer), the
    # plan's roll is +0.71 on average where the free walk's is 0, up to +2.0 (2026-12-02, main at b0b062c).
    # So the reading's largest is 1.91 against the free walk's 0.76; with legs alike (no soft left) it
    # still leans +0.82. Until the leg twist (leg_dz_mm, merge 42e5fb9) it read 1.61 against 0.65, under
    # the old bound free + 1.0 by 0.04; the twist, only in the virtual body, rocks both walks more (roll
    # swing 0.72 -> 0.98 free, 0.98 -> 1.34 held) and took it past. What the hold must not do is lean
    # him past its plan: the mean error is the same with and without it (the next assert).
    assert h["tilt"] < max(f["tilt"], h["tilt_plan"]) + 0.5, (f["tilt"], h["tilt"], h["tilt_plan"])
    assert abs(h["bias"][0] - f["bias"][0]) < 0.2 and abs(h["bias"][1] - f["bias"][1]) < 0.2, (f["bias"], h["bias"])
    assert h["margin"] > f["margin"] - 1.0  # the plan's weight target still met (the solver plans the trimmed feet)
    assert h["err"][0] < f["err"][0] + 0.2 and h["err"][1] < f["err"][1] + 0.2


@pytest.mark.parametrize("gait,speed,turn_frac", [("trot", 144.0, None), ("crawl", 22.2, None),
                                                  ("walk", 58.0, 0.065), ("walk", 58.0, 0.26)])
def test_every_gait_and_a_wrong_turn_gain_settle(gait, speed, turn_frac):
    """The trot and the crawl; the walk on a floor where a steer turns him half or twice as much as the
    model says (the hold's gain then wrong by that much)."""
    held = run(gait, speed, turn_frac=turn_frac, ticks=1300)
    assert not held["fell"]
    h = window(held, 800)
    assert abs(h["yaw"]) < 0.5, h


def test_mirrored_body_turns_the_trim_the_other_way():
    held = run("walk", 58.0, grip=GRIP_RIGHT, ticks=700)
    assert window(held, 400)["learned"] < -0.5


def test_a_steer_changes_the_heading_held():
    """Steering left for 4 s: he turns, and from the steer's end he holds the new heading."""
    held = run("walk", 58.0, ticks=1300, at=("300:steer=0.5", "500:steer=0"))
    t = held["tick"]
    at = lambda tick: held["heading"][t.index(tick)]  # noqa: E731
    assert at(500) - at(300) > 5.0  # the steer turned him left
    assert abs(at(1290) - at(560)) < 4.0  # then the hold kept the heading he had


def test_a_learned_trim_starts_straight():
    """A walk that starts from the last walk's learned own turn does not turn while the hold learns."""
    first = run("walk", 58.0, ticks=900)
    learned = window(first, 450)["learned"]
    again = run("walk", 58.0, ticks=400, learned=learned)
    assert abs(window(again, 60)["yaw"]) < 0.5


def test_a_gyro_offset_left_in_is_walked_off():
    """An offset the hold is not told about (0.5 deg/s) curves him by that much, no more: why the
    walker learns it while he stands still."""
    held = run("walk", 58.0, ticks=1300, bias=0.5)
    assert abs(window(held, 800)["yaw"] + 0.5) < 0.3


@pytest.fixture(scope="module")
def turn_body():
    """The virtual body's turn in place made the model's: its kinematic turn (each side's mean foot travel,
    the swinging foot's too) is about 0.6 of the wheels' with every foot gripping, so its turn_frac is
    scaled until, with no trim and full grip, it turns the plan's rate."""
    frac = dict(M.turn_frac)["walk"]
    w = window(run("walk", 58.0, hold=False, ticks=700, direction="left", grip=(1.0, 1.0, 1.0, 1.0),
                   turn_frac=frac), 300)
    return frac * w["plan"] / w["yaw"]


@pytest.mark.parametrize("direction", ["left", "right"])
def test_a_turn_in_place_comes_out_as_planned(turn_body, direction):
    """Turning in place (A6, C6) on the body whose left feet slip: without the hold he turns short of the
    plan's rate (the slipping side's feet carry 0.4 of their travel), with it at the plan's rate, both
    ways, and the plan's rate is the model's (walk_turn_frac of what wheels turn: 15 deg/s at 58 mm/s)."""
    sign = 1 if direction == "left" else -1
    free = window(run("walk", 58.0, hold=False, ticks=700, direction=direction, turn_frac=turn_body), 300)
    held = run("walk", 58.0, ticks=1300, direction=direction, turn_frac=turn_body)
    assert not held["fell"]
    h = window(held, 800)
    assert 14.0 < sign * h["plan"] < 16.5, h["plan"]
    assert abs(h["yaw"] - h["plan"]) < 0.7, (h["yaw"], h["plan"], h["trim"])
    assert sign * free["yaw"] < sign * h["plan"] - 2.0, (free["yaw"], h["plan"])  # the slip without the hold
    assert abs(h["trim"]) < 0.6


# ---- the study ------------------------------------------------------------------------------------

def main() -> int:
    print("| gait | speed | body | hold | yaw deg/s (last 9 s) | turned | roll / pitch swing | largest tilt "
          "| error rms p / r | least margin | trim (learned) |")
    print("|---|---|---|---|---|---|---|---|---|---|---|")
    for gait, speed in (("walk", 58.0), ("walk", 72.5), ("trot", 144.0), ("crawl", 22.2)):
        for body, grip in (("left feet slip 60 %", GRIP_LEFT),):
            for hold in (False, True):
                o = run(gait, speed, hold=hold, grip=grip, ticks=1000)
                w = window(o, 550)
                print(f"| {gait} | {speed} | {body} | {'on' if hold else 'off'} | {w['yaw']:+.2f} | {w['turned']:+.0f} "
                      f"| {w['roll_swing']:.2f} / {w['pitch_swing']:.2f} | {w['tilt']:.1f} | {w['err'][0]:.2f} / "
                      f"{w['err'][1]:.2f} | {w['margin']:+.1f} | {w['trim']:+.2f} ({w['learned']:+.2f})"
                      + (" FELL" if o["fell"] else "") + " |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
