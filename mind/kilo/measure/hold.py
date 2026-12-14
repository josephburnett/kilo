"""The servo load in the body model, judged on the rear-up's recordings.

The one model ([model.servo] hold_kgcm, hold_over_s; kernel/mind/engine/rest.h leg_load, worst_load) says
what each leg servo carries in a pose (his weight shared among what touches the floor, times each foot's
horizontal distance from the joint) and that a servo past hold_kgcm gives way after hold_over_s: its joint
folds back against the command until something else takes the weight. Every load here is that one
function's, asked through engine-judge; this module computes none of its own.

Two numbers are read off a play, and they are not the same:

* the **peak load**: the most any leg servo carries at any point along the move (``path_loads``). It is
  what the kernel's predictor gives a move and the player logs with each play (kilo.logs.learn reads it).
  Boots 20 and 21 peak at 1.57 kg cm in "back" (1.43 level: the model rests him on the hind feet and the tail
  there, and counts the lean he stands with on them, [model.correction] tripod_lean_deg), where the model has the front knees 18 mm up and boot 21's
  video has them on the floor: the model's load there is more than the hind servos carried, and they held.
* the **give load**: what the hind servos carry at the end of the first move that loads them past
  hold_kgcm with nothing in front of the hips on the floor (``give_loads``): the load the legs gave way
  under, hold_over_s after that move began. Boot 20: 1.47 in "up"; boot 21: 1.48 in "rise1" (1.25 and 1.29
  level).

This replays the rear-ups recorded on the floor (boot 20: the staged design's stage 1, three plays; boot
21: the continuous design, four plays; mind/tests/fixtures) through the model, twice:

* **without load**: each frame's nose up at its end, from the rest finder (on the hind feet and the tail
  tip: the tripod with the legs' give), eased as the frame is and 0.12 s late, as the trick player's path
  watch predicts it;
* **with load**: the same until the hind servos have carried more than hold_kgcm for hold_over_s with
  nothing in front of the hips on the floor (the front paws and knees more than NEAR_MM up: on boot 21's
  video the front knees touch the floor in "back" and "paws", where the model has them 16 to 19 mm up, an
  error of the model at the front in those poses that nothing here explains); from then on the nose up
  the legs fold back to: the last pose before that load began.

and scores each against TELEMETRY (rms, degrees) from the paws folding to the guard's stop. ``fit``
finds the hold_over_s that predicts best. ``path_loads`` gives a trick's peak load and the seconds past
hold_kgcm; ``give_loads`` the give load of boots 20 and 21.

Boot 22 (the engine's rear-up, two plays, both stopped by the roll guard as he rocked back
onto his rear; mind/tests/fixtures/rear_up_2026_12_02_b22.json): a roll is a matter of momentum and of
which side touches first, which the rest finder cannot follow, so ``boot22`` replays the frames as they
were played on the trick dynamics (kilo.tricks.dynamics) and scores the nose up and the roll from the
crouch's end to the landing (B22_WINDOW). ``B22_TAIL_LEFT`` is the change that reproduces the roll: the
tail's tip on his LEFT at servo -60 ([model.tail] sign -1, which was seen on Kilo: sitting,
the tip lies on his left; the model still has +1); with the rear corners at the battery's underside
(``OLD_HAUNCH``, 24 mm lower) he does not rock back far enough to reach it.

Boot 25 (the rear-up, three plays; mind/tests/fixtures/rear_up_2026_12_04_b25.json):
every play rocked back in "tall" to +43..45 and sat at +42..43 (the model with the corners at the underside: +30.3), and the third sat
still at the top at +59.6 (the model: +52.1). ``boot25`` replays them on the trick dynamics, ``b25_static``
puts "tall"'s and the top's poses down with the rest finder. Both put the rear corners 24 mm higher than
the battery's underside ([model.outline] haunch_z_mm 0), the same 24 mm boot 22 needed.

    python -m kilo.measure.hold            the scores, the fit, the give loads, the old and new rear-up's
                                           peak loads, boots 22 and 25
"""

from __future__ import annotations

import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from kilo import engine as E
from kilo.planner.model import BodyModel
from kilo.tricks.model import CANONICAL, JOINT_NAMES

FIXTURES = Path(__file__).resolve().parents[2] / "tests" / "fixtures"
B20 = FIXTURES / "rear_up_2026_12_01_b20.json"
B21 = FIXTURES / "rear_up_2026_12_02_b21.json"
TICK_S = 0.02
LAG_S = 0.12      # the servos' dead time and lag, 50 + 70 ms (tricks/model.h servo_dead_us, servo_us)
NEAR_MM = 20.0    # front paws or knees this near the floor count as carrying (see above)
B20_STOP_S = 4.92  # boot 20's guard stopped each play here
B22 = FIXTURES / "rear_up_2026_12_02_b22.json"
B22_WINDOW = (1.6, 3.1)  # s: from the end of the crouch to the landing's sit
B22_TAIL_LEFT = {"tail_sign": -1.0}
OLD_HAUNCH = {"haunch_z": -24.0}  # the rear corners at the battery's underside: the alternative the fit rejects
B25 = FIXTURES / "rear_up_2026_12_04_b25.json"
B25_WINDOW = (1.6, 2.95)  # s: from the end of the crouch to the end of "up"'s move (before any stop's way down)
B25_TALL_S, B25_UP_S = 2.48, 2.92  # "tall"'s hold's end; "up" settled


@dataclass
class Frame:
    name: str
    angles: list
    dur: int
    hold: int
    cosine: bool


@dataclass
class Play:
    boot: int
    frames: list
    t: np.ndarray
    nose_up: np.ndarray
    stop_s: float


def plays() -> list[Play]:
    out = []
    b20 = json.loads(B20.read_text())
    names = b20["trick"]["source"]["keyframes"]
    fr = [Frame(n, [f["joints"][JOINT_NAMES[j]] for j in CANONICAL], f["dur"], f["hold"], f["easing"] == "cosine")
          for n, f in zip(names, b20["trick"]["frames"])]
    for p in b20["plays"]:
        a = np.array(p["t_nose_up_roll"])
        out.append(Play(20, fr, a[:, 0], a[:, 1], B20_STOP_S))
    b21 = json.loads(B21.read_text())
    fr = [Frame(f["name"], f["angles"], f["dur"], f["hold"], f["easing"] == 1) for f in b21["frames"]]
    for p in b21["plays"]:
        a = np.array(p["t_nose_up_roll_mv"])
        out.append(Play(21, fr, a[:, 0], a[:, 1], p["stopped_s"]))
    return out


STAND = [0, 0, 0, 30, 30, -30, -30, -30, -30, 30, 30]


def follow(frames: list[Frame], n: int = 12) -> list[dict]:
    """Each frame's move followed as the engine does (n samples, each rest from the one before, from
    STAND): per frame its end rest and each sample's most loaded leg servo (kg cm)."""
    prev_a, pitch = STAND, None
    out = []
    for f in frames:
        loads = []
        for k in range(1, n + 1):
            j = [x + (y - x) * k / n for x, y in zip(prev_a, f.angles)]
            r = E.rest(j, "reseated", start_pitch=pitch)
            pitch = r["pitch"]
            loads.append(max(r["hind"][1], r["hind"][2], r["front"][1], r["front"][2]))
        out.append({"rest": r, "loads": loads})
        prev_a = f.angles
    return out


def frame_states(frames: list[Frame], m: BodyModel | None = None) -> list[dict]:
    """Each frame's end as the model has it: the rest (followed from STAND), the nose up the path watch
    would predict (on the tripod: its given pitch), the hind servos' most and how far the front paws and
    knees are off the floor."""
    m = m or BodyModel()
    out = []
    for f, fl in zip(frames, follow(frames)):
        r = fl["rest"]
        pred = -r["telemetry"][0]
        if r["contacts"] == {"rb_foot", "lb_foot", "tail"}:
            pred = E.tripod(f.angles)["given"] - m.imu_pitch_deg
        out.append({"name": f.name, "pred": pred, "load": max(r["hind"][1], r["hind"][2]), "clear": r["clear"],
                    "rest": r, "loads": fl["loads"]})
    return out


def starts(frames: list[Frame]) -> list[float]:
    s, t = [], 0.0
    for f in frames:
        s.append(t)
        t += (f.dur + f.hold) * TICK_S
    s.append(t)
    return s


def predict(frames: list[Frame], states: list[dict], ts: np.ndarray, start: float, hold_over_s: float | None,
            hold_kgcm: float) -> tuple[np.ndarray, float | None]:
    """The nose up predicted at each time (seconds since the play), and when the hind legs give (None: never
    or ``hold_over_s`` None, the model without load)."""
    st = starts(frames)
    give = None
    if hold_over_s is not None:
        for i, s in enumerate(states):
            if s["load"] > hold_kgcm and s["clear"] > NEAR_MM:
                give = st[i] + LAG_S + hold_over_s
                fall_to = states[i - 1]["pred"] if i > 0 else start
                break
    out = np.empty_like(ts)
    for k, x in enumerate(ts - LAG_S):
        if give is not None and x + LAG_S >= give:
            out[k] = fall_to
            continue
        v = start
        for i, f in enumerate(frames):
            a = start if i == 0 else states[i - 1]["pred"]
            b = states[i]["pred"]
            if x < st[i]:
                break
            mv = f.dur * TICK_S
            u = 1.0 if x >= st[i] + mv else (x - st[i]) / mv
            if f.cosine:
                u = (1 - math.cos(math.pi * u)) / 2
            v = a + (b - a) * u
        out[k] = v
    return out, give


def score(hold_over_s: float | None, m: BodyModel | None = None) -> dict:
    """The rms of (TELEMETRY - predicted) from the paws folding to the stop, per boot and together."""
    m = m or BodyModel()
    errs: dict = {20: [], 21: []}
    cache: dict = {}
    for p in plays():
        key = id(p.frames)
        if key not in cache:
            cache[key] = frame_states(p.frames, m)
        states = cache[key]
        st = starts(p.frames)
        paws = st[[f.name for f in p.frames].index("paws")]
        w = (p.t >= paws) & (p.t <= p.stop_s)
        pred, _ = predict(p.frames, states, p.t, float(p.nose_up[p.t <= 0][-1]), hold_over_s, m.hold_kgcm)
        errs[p.boot].append(p.nose_up[w] - pred[w])
    out = {b: float(np.sqrt(np.mean(np.concatenate(e) ** 2))) for b, e in errs.items()}
    out["all"] = float(np.sqrt(np.mean(np.concatenate(errs[20] + errs[21]) ** 2)))
    return out


def fit(grid=np.arange(0.1, 1.51, 0.05)) -> tuple[float, dict]:
    best = min(((float(h), score(float(h))) for h in grid), key=lambda x: x[1]["all"])
    return best


def give_loads(hold_kgcm: float, m: BodyModel | None = None) -> dict:
    """Per boot (20, 21): the frame the model's hind legs give way in and their give load there (see the
    module's doc), as ``predict`` counts the give from it."""
    out: dict = {}
    for p in plays():
        if p.boot in out:
            continue
        for f, s in zip(p.frames, frame_states(p.frames, m)):
            if s["load"] > hold_kgcm and s["clear"] > NEAR_MM:
                out[p.boot] = {"at": f.name, "load": s["load"]}
                break
    return out


def path_loads(frames: list[Frame], hold_kgcm: float, until: str | None = None) -> dict:
    """A trick's peak load (the most any leg servo carries along its moves, followed as the engine does) and
    the seconds any servo spends past hold_kgcm (the moves' share, and the holds of frames that end past it),
    up to the end of frame ``until`` (None: all)."""
    peak, at, over = 0.0, "", 0.0
    for f, fl in zip(frames, follow(frames)):
        if max(fl["loads"]) > peak:
            peak, at = max(fl["loads"]), f.name
        over += sum(x > hold_kgcm for x in fl["loads"]) / len(fl["loads"]) * f.dur * TICK_S
        if fl["loads"][-1] > hold_kgcm:
            over += f.hold * TICK_S
        if f.name == until:
            break
    return {"peak": peak, "at": at, "over_s": over}


def boot22(**params) -> dict:
    """Boot 22's two plays replayed on the trick dynamics with ``params`` changed from the body model
    (kilo.tricks.dynamics.Params): the rms of the nose up and of the roll against TELEMETRY over B22_WINDOW
    (both plays together), the least roll there (the model's; the plays'), and the nose up at the end of
    "tall"'s hold, 2.26 s (the model's; the plays' mean)."""
    import dataclasses

    from kilo.tricks import dynamics as D
    from kilo.tricks.model import Keyframe, Trick

    fx = json.loads(B22.read_text())
    by = {f["name"]: f for f in fx["frames"]}
    frames = []
    for name in fx["played"]:
        f = by[name]
        a: list = [None] * 16
        for k, j in enumerate(CANONICAL):
            a[j] = f["angles"][k]
        # the landing went on from "up"'s move: its hold never played
        frames.append(Keyframe(tuple(a), dur=f["dur"], hold=0 if name == "up" else f["hold"]))
    pr = D.simulate(Trick("rear_up_b22", tuple(frames)), dataclasses.replace(D.NOMINAL, **params),
                    t_end=B22_WINDOW[1] + 0.2)
    dn, dr, rec_lo, rec_tall = [], [], [], []
    for p in fx["plays"]:
        a = np.array([r[:3] for r in p["t_nose_up_roll_yaw_limited"]])
        w = (a[:, 0] >= B22_WINDOW[0]) & (a[:, 0] <= B22_WINDOW[1])
        dn.append(np.interp(a[w, 0], pr.t, pr.nose_up) - a[w, 1])
        dr.append(np.interp(a[w, 0], pr.t, pr.roll) - a[w, 2])
        rec_lo.append(float(a[w, 2].min()))
        rec_tall.append(float(np.interp(2.26, a[:, 0], a[:, 1])))
    w = (pr.t >= B22_WINDOW[0]) & (pr.t <= B22_WINDOW[1])
    return {"nose_rms": float(np.sqrt(np.mean(np.concatenate(dn) ** 2))),
            "roll_rms": float(np.sqrt(np.mean(np.concatenate(dr) ** 2))),
            "roll_min": float(pr.roll[w].min()), "rec_roll_min": rec_lo,
            "tall": float(np.interp(2.26, pr.t, pr.nose_up)), "rec_tall": float(np.mean(rec_tall))}


def b25_frames() -> tuple[list, dict]:
    fx = json.loads(B25.read_text())
    return fx["frames"], fx


def boot25(**params) -> dict:
    """Boot 25's three plays replayed on the trick dynamics with ``params`` changed from the body model: the
    nose up rms against TELEMETRY over B25_WINDOW (the three together), and the nose up at the end of "tall"
    and once "up" settled (the model's; the plays' each)."""
    import dataclasses

    from kilo.tricks import dynamics as D
    from kilo.tricks.model import Keyframe, Trick

    frames, fx = b25_frames()
    kfs = []
    for f in frames[:4]:  # look .. up (every play was stopped in or after "up")
        a: list = [None] * 16
        for k, j in enumerate(CANONICAL):
            a[j] = f["angles"][k]
        kfs.append(Keyframe(tuple(a), dur=f["dur"], hold=f["hold"]))
    pr = D.simulate(Trick("rear_up_b25", tuple(kfs)), dataclasses.replace(D.NOMINAL, **params),
                    t_end=B25_WINDOW[1] + 0.2)
    dn, rec_tall, rec_up = [], [], []
    for p in fx["plays"]:
        a = np.array(p["t_nose_up_roll_rate"])
        w = (a[:, 0] >= B25_WINDOW[0]) & (a[:, 0] <= B25_WINDOW[1])
        dn.append(np.interp(a[w, 0], pr.t, pr.nose_up) - a[w, 1])
        rec_tall.append(float(np.interp(B25_TALL_S, a[:, 0], a[:, 1])))
        rec_up.append(float(np.interp(B25_UP_S, a[:, 0], a[:, 1])))
    return {"nose_rms": float(np.sqrt(np.mean(np.concatenate(dn) ** 2))),
            "tall": float(np.interp(B25_TALL_S, pr.t, pr.nose_up)), "rec_tall": rec_tall,
            "up": float(np.interp(B25_UP_S, pr.t, pr.nose_up)), "rec_up": rec_up}


def b25_static(sets: dict | None = None) -> dict:
    """Boot 25's "tall" and top poses put down by the engine's rest finder (TELEMETRY nose up): "tall" from
    the crouch's pitch, the top from 40."""
    frames, _ = b25_frames()
    by = {f["name"]: f["angles"] for f in frames}
    return {"tall": -E.rest(by["tall"], "reseated", start_pitch=18.0, sets=sets)["telemetry"][0],
            "up": -E.rest(by["up"], "reseated", start_pitch=40.0, sets=sets)["telemetry"][0]}


def main() -> None:
    m = BodyModel()
    before = score(None, m)
    now = score(m.hold_over_s, m)
    h, best = fit()
    print(f"the model without load: rms {before['all']:.2f} deg (boot 20 {before[20]:.2f}, boot 21 {before[21]:.2f})")
    print(f"with load, hold {m.hold_kgcm} kg cm for {m.hold_over_s} s: rms {now['all']:.2f} deg "
          f"(boot 20 {now[20]:.2f}, boot 21 {now[21]:.2f})")
    print(f"best hold_over_s {h:.2f}: rms {best['all']:.2f} (boot 20 {best[20]:.2f}, boot 21 {best[21]:.2f})")
    b21 = json.loads(B21.read_text())
    old = [Frame(f["name"], f["angles"], f["dur"], f["hold"], f["easing"] == 1) for f in b21["frames"]]
    gl = give_loads(m.hold_kgcm, m)
    print("the give load (the hind servos where the legs gave way): "
          + ", ".join(f"boot {b} {g['load']:.2f} kg cm in {g['at']}" for b, g in sorted(gl.items())))
    lo = path_loads(old, m.hold_kgcm, until="top")
    print(f"boot 21's rear-up, to its top: peak load {lo['peak']:.2f} kg cm (in {lo['at']}), "
          f"{lo['over_s']:.2f} s past {m.hold_kgcm}")
    t, info = E.rear()
    if t is not None:
        print(f"the rear-up now: peak load {info['load_peak']:.2f} kg cm (in {info['top']['load_at']}), "
              f"{info['over_up']:.2f} s past {m.hold_kgcm} up and {info['over_down']:.2f} down")
    else:
        print(f"the rear-up now: {info['why']}")
    b = {}
    for name, params in (("the model with the rear corners 24 mm lower", OLD_HAUNCH), ("the body model", {}),
                         ("the body model, the tail on his left", B22_TAIL_LEFT)):
        b = boot22(**params)
        print(f"boot 22 on the trick dynamics, {name}: nose up rms {b['nose_rms']:.2f} deg, roll rms "
              f"{b['roll_rms']:.2f}; the least roll {b['roll_min']:+.1f}, nose up at the end of tall {b['tall']:+.1f}")
    print(f"  recorded: the least roll {b['rec_roll_min'][0]:+.1f} and {b['rec_roll_min'][1]:+.1f}, "
          f"nose up at the end of tall {b['rec_tall']:+.1f}")
    for name, params, sets in (("the model with the rear corners 24 mm lower", OLD_HAUNCH, {"haunch_z": -24}), ("the body model", {}, None)):
        b = boot25(**params)
        s = b25_static(sets)
        print(f"boot 25, {name}: the dynamics' nose up rms {b['nose_rms']:.2f} deg, tall {b['tall']:+.1f}, up "
              f"{b['up']:+.1f}; the rest finder: tall {s['tall']:+.1f}, up {s['up']:+.1f}")
    print(f"  recorded: tall {', '.join(f'{x:+.1f}' for x in b['rec_tall'])}; up "
          f"{', '.join(f'{x:+.1f}' for x in b['rec_up'])} (the third sat still at +59.6 from 2.9 s to 3.9 s)")


if __name__ == "__main__":
    main()
