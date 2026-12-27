"""The engine's judge: the walks the kernel's own C++ plans (kilo.engine.Walk), sent as POSE keys to the board's
own code with its balance on, standing on the dynamics (kilo.vbody.core ``floor``), and what comes of them.

    PYTHONPATH=mind python mind/tests/enginejudge.py table          # every gait at the remote's speeds
    PYTHONPATH=mind python mind/tests/enginejudge.py changes        # speed changes, stops, quick stops, steer
    PYTHONPATH=mind python mind/tests/enginejudge.py heading        # what the heading hold does on a slipping side
    ... --study 'NAME;margin_mm=8'                                   # the gait's or the solver's numbers changed

What each number is, over the judged ticks:

- margin: the plan's least margin (mm) of the centre of mass inside the
  feet on the ground, on the ticks with one foot in the air (the model's).
- swing: the roll's and pitch's peak to peak per cycle, mean over the cycles (degrees): how much he rocks.
- error (pitch / roll) and largest: the attitude against the one the plan predicted.
- speed: how far he went over the ground a second (mm/s); yaw: how fast he turned (deg/s, to his left +).
- fastest joint: the fastest joint between two ticks (deg/s; the board's slew allows 500).
- worst of the model errors: the largest error over the same walk on a body
  that is not the model's (``ERRORS``), and the falls among them.

All of it is simulation.
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass

import numpy as np

from kilo.engine import Row, Walk
from kilo.protocol import kilo_protocol as P
from kilo.tricks import dynamics as D
from kilo.vbody.core import CoreBody

STAND_TICKS = 60  # he stands this long before the walk
N = D.NOMINAL
B = N.body
ERRORS = {"CoM 3 mm back": N.with_(com_dx_mm=B.com_dx_mm - 3), "CoM 5 mm ahead": N.with_(com_dx_mm=B.com_dx_mm + 5),
          "CoM 3 mm right": N.with_(com_dy_mm=B.com_dy_mm - 3),
          "feet 133 x 69": N.with_(length_mm=133.0, track_mm=69.0),
          "servos slower (100 + 100 ms)": N.with_(servo_lag_ms=100.0, servo_tau_ms=100.0),
          "servos faster (20 + 50 ms)": N.with_(servo_lag_ms=20.0, servo_tau_ms=50.0)}


def pose_of(row: Row, epoch: int, tick: int) -> P.Pose:
    return P.Pose(epoch=epoch, tick=tick & 0xFFFF, flags=0, leg=[round(4 * v) for xz in zip(row.x, row.z) for v in xz],
                  head=[-32768] * 3, pitch=round(16 * row.pitch), roll=round(16 * row.roll), support=row.support)


@dataclass
class Walked:
    """A walk as he did it, a row a tick: the plan's, and what the body did in answer."""
    rows: list          # the plan (kilo.engine.Row)
    held: list          # the heading hold's (trim, learned, the plan's own turn in deg/s)
    did: np.ndarray     # pitch, roll, rate_pitch, rate_roll, rate_yaw, x, y, heading (kernel/host/core/core.h)
    joints: np.ndarray  # the board's outputs (degrees)
    fell: bool

    def part(self, a: int, b: int | None = None) -> "Walked":
        s = slice(a, b)
        return Walked(self.rows[s], self.held[s], self.did[s], self.joints[s], self.fell)

    @property
    def error(self) -> np.ndarray:
        """(n, 2) pitch and roll less the plan's."""
        return self.did[:, :2] - [(r.pitch, r.roll) for r in self.rows]

    @property
    def seconds(self) -> float:
        return len(self.rows) * D.TICK_S

    @property
    def yaw(self) -> float:
        """The mean turn (deg/s, to his left +)."""
        return float(self.did[-1, 7] - self.did[0, 7]) / self.seconds

    @property
    def speed(self) -> float:
        return float(np.hypot(*(self.did[-1, 5:7] - self.did[0, 5:7]))) / self.seconds

    @property
    def margin(self) -> float:
        return min((r.margin for r in self.rows if r.lifting.bit_count() == 1), default=np.nan)

    @property
    def swing(self) -> np.ndarray:
        """Pitch's and roll's peak to peak, mean over the cycles (from one lift of the left hind to the next)."""
        lifts = [i for i in range(1, len(self.rows)) if self.rows[i].lifting & 8 and not self.rows[i - 1].lifting & 8]
        cycles = [np.ptp(self.did[a:b, :2], axis=0) for a, b in zip(lifts, lifts[1:])]
        return np.mean(cycles, axis=0) if cycles else np.full(2, np.nan)

    @property
    def fastest_joint(self) -> float:
        return float(np.abs(np.diff(self.joints, axis=0)).max() / D.TICK_S)


def walked(gait: str, speed: float | None, p: D.Params = N, ticks: int = 600, hold: bool = True, bias: float = 0.0,
           walk: Walk | None = None, **ask) -> Walked:
    """``ticks`` of the walk on the body ``p``. ``hold``: the gyro's yaw rate (``bias`` off) goes to the heading
    hold, as on Kilo. ``ask``: kilo.engine.Walk's own."""
    w = walk or Walk(gait, speed, hold=True, **ask)
    b = CoreBody(boot_s=0, floor=p)
    b.send(P.SetPosture(epoch=0, posture=P.Posture.STANCE))
    b.send(P.SetBalance(enable=1, **P.BALANCE_DEFAULTS))
    epoch = t0 = 0
    rows, held, did, joints, yaws, fell = [], [], [], [], [], False
    for t in range(-STAND_TICKS, ticks):
        if t % 5 == 0:
            b.send(P.Heartbeat())
        if t == -P.POSE_LOOKAHEAD_TICKS:
            s = b.state()
            epoch, t0 = s["epoch"], s["tick"] + 1 + P.POSE_LOOKAHEAD_TICKS
        if t >= -P.POSE_LOOKAHEAD_TICKS and (row := w.next(yaws if hold else ())) is not None:
            yaws = []
            rows.append(row)
            held.append((w.last.trim, w.last.learned, w.last.plan_dps))
            b.send(pose_of(row, epoch, t0 + row.tick))
        b.step()
        at, s = b.world.says, b.state()
        yaws.append(at.rate_yaw + bias)
        if t >= 0:
            did.append([getattr(at, k) for k, _ in at._fields_])
            joints.append(s["out"])
        if s["fall_state"] != 0 or t >= len(rows):
            fell = s["fall_state"] != 0
            break
    n = min(len(rows), len(did))
    return Walked(rows[:n], held[:n], np.array(did[:n]), np.array(joints[:n]) / 16, fell)


CASES = [("walk", v) for v in (23.2, 40.6, 58.0, 66.7, 72.5)] + [("trot", v) for v in (57.6, 100.8, 144.0, 180.0, 207.0)] \
    + [("crawl", v) for v in (8.9, 15.5, 22.2, 25.0)]
# what is asked at which tick of a walk
CHANGES = [("walk", 40.6, [(200, "speed", 72.5)]), ("walk", 58.0, [(300, "stop")]), ("walk", 58.0, [(300, "halt")]),
           ("walk", 58.0, [(200, "steer", 1.0), (350, "dir", "back")]), ("trot", 100.8, [(200, "speed", 201.6)]),
           ("trot", 144.0, [(300, "stop")]), ("trot", 201.6, [(300, "halt")]), ("crawl", 22.2, [(300, "stop")]),
           ("walk", 58.0, [(200, "gait", "trot")])]
SLIPS = N.with_(mu_at=(("rf_foot", 0.15), ("rb_foot", 0.15)))  # his right feet hardly grip: he pulls left, as Kilo does


def rms(v: np.ndarray) -> np.ndarray:
    return np.sqrt((v ** 2).mean(axis=0))


def line(w: Walked) -> str:
    e = rms(w.error)
    return (f"{w.margin:+.1f} | {w.swing[1]:.2f} / {w.swing[0]:.2f} | {e[0]:.2f} / {e[1]:.2f} | {abs(w.error).max():.1f} "
            f"| {w.speed:.0f} | {w.yaw:+.1f} | {w.fastest_joint:.0f}" + (" FELL" if w.fell else ""))


HEAD = "margin | roll / pitch swing | error rms p / r | largest | speed | yaw | fastest joint"


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("what", choices=("table", "changes", "heading"))
    ap.add_argument("--study", action="append", default=[],
                    help="NAME[;KEY=VALUE...]: the gait's or the solver's numbers changed (more than one: compared)")
    ap.add_argument("--gaits", default="walk,trot,crawl", help="only these gaits (comma separated)")
    a = ap.parse_args(argv)
    studies = {"engine": {}}
    if a.study:
        studies = {name: {k: float(v) for k, v in (x.split("=", 1) for x in sets)}
                   for name, *sets in (s.split(";") for s in a.study)}
    gaits = a.gaits.split(",")
    if a.what == "table":
        print(f"| gait | speed | engine | {HEAD} | worst / falls of the model errors |")
        for gait, v in (c for c in CASES if c[0] in gaits):
            for name, study in studies.items():
                w = walked(gait, v, study=study).part(150)
                off = [walked(gait, v, p, study=study).part(150) for p in ERRORS.values()]
                print(f"| {gait} | {v} | {name} | {line(w)} | {max(abs(o.error).max() for o in off):.1f} / "
                      f"{sum(o.fell for o in off)} |")
    elif a.what == "changes":
        print(f"| gait | speed | asked | engine | ticks | {HEAD} |")
        for gait, v, at in (c for c in CHANGES if c[0] in gaits):
            for name, study in studies.items():
                w = walked(gait, v, ticks=900, at=at, study=study).part(50)
                print(f"| {gait} | {v} | {at} | {name} | {len(w.rows) + 50} | {line(w)} |")
    else:
        print(f"| gait | speed | body | hold | {HEAD} | trim (learned) |")
        for gait, v in (c for c in CASES if c[0] in gaits):
            for hold in (False, True):
                w = walked(gait, v, SLIPS, ticks=1000, hold=hold).part(550)
                print(f"| {gait} | {v} | right feet slip | {'on' if hold else 'off'} | {line(w)} | "
                      f"{w.held[-1][0]:+.2f} ({w.held[-1][1]:+.2f}) |")
    return 0


if __name__ == "__main__":
    sys.exit(main())
