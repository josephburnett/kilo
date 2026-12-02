"""The rear-up as the mind's engine makes it (kernel/mind/engine/rear.h, through kernel/host's engine-judge,
kilo.engine.rear), judged on the trick dynamics (kilo.tricks.dynamics: the servos' lag, the legs' give,
friction, every contact including the tail tip), and the model held against boot 20's recorded plays of the
staged rear-up it replaced (mind/tests/fixtures/rear_up_2026_12_01_b20.json).

Simulation only, except the fixture: nothing here was tried on Kilo. What the recordings say is in
docs/rear-up-trick-results.md (2026-12-01).
"""

from __future__ import annotations

import json
import math
from pathlib import Path

import numpy as np
import pytest

from kilo import engine as E
from kilo.tricks import dynamics as D
from kilo.tricks.model import CANONICAL, Trick

FIXTURE = Path(__file__).parent / "fixtures" / "rear_up_2026_12_01_b20.json"
LAG_S = 0.12  # tricks/model.h kTrackLagUs
SOFT_LEFT = (("lb_shoulder", 1.5), ("lb_knee", 1.5), ("rb_shoulder", 0.5), ("rb_knee", 0.5))


@pytest.fixture(scope="module")
def rear():
    t, info = E.rear()
    assert t is not None, info
    return t, info


def predicted(t: Trick, info: dict, ts: np.ndarray, start: float) -> np.ndarray:
    """The path watch's prediction (GuardWatch::predicted): each frame's predicted nose up at its move's
    end, eased as the frame is, held over its hold, LAG_S late; before frame 0 the first reading."""
    st = D.starts(t)
    out = np.empty_like(ts)
    for i, x in enumerate(ts - LAG_S):
        for f, kf in enumerate(t.frames):
            if x >= st[f + 1] and f + 1 < len(t.frames):
                continue
            a = start if f == 0 else info["predicted"][f - 1]
            b = info["predicted"][f]
            mv = kf.dur * D.TICK_S
            u = 1.0 if x >= st[f] + mv or mv <= 0 else max(0.0, (x - st[f]) / mv)
            if int(kf.easing) == 1:
                u = (1 - math.cos(math.pi * u)) / 2
            out[i] = a + (b - a) * u
            break
    return out


def play(t: Trick, p) -> D.Prediction:
    return D.simulate(t, p, t_end=float(D.starts(t)[-1]) + 1.0)


def test_the_move_as_made(rear):
    t, info = rear
    t.validate()
    names = info["names"]
    assert names[:5] == ["look", "crouch", "back", "paw_l", "paws"] and names[-3:] == ["settle", "drop", "sit"]
    top = info["top"]
    # how high (the model, 2026-12-01): the body 48 deg nose up, TELEMETRY about 44 with the legs' give
    assert 40 < top["pitch"] <= 60 and 40 < info["predicted"][info["top_frame"]] < 50
    assert top["paw"] > 100 and top["nose"] > 150          # the front paws and the muzzle well off the floor
    assert top["fwd"] >= 11 and top["back"] > 100          # behind the hind feet; far ahead of the tail tip
    assert top["tail_g"] > 25 and top["sh"] < 1.0 and top["kn"] < 0.5
    assert info["pawed"] and info["tripod_margin"] > 8
    assert info["watch"]["band"] == 10 and info["watch"]["roll_max"] == 9


def _path_and_contacts(t, info, pr):
    up = pr.window(0.0, float(D.starts(t)[-1]))
    st = D.starts(t)
    watch = (pr.t >= st[info["watch"]["from"]]) & (pr.t < st[info["watch"]["until"]])
    pred = predicted(t, info, pr.t, float(pr.nose_up[0]))
    off = np.abs(pr.nose_up - pred)[watch & up]
    return off, up


@pytest.mark.parametrize("band", ["fitted", "com_dy+3", "rear corner 10 mm higher", "slow servos 70+100ms",
                                  "softer, further right"])
def test_played_on_the_dynamics(rear, band):
    """No fall, the roll inside the roll watch, the path inside the path watch's band (it would not stop
    him), the hind feet and the tail tip carrying him at the top with the paws off the floor."""
    t, info = rear
    p = dict(D.bands())[band]
    pr = play(t, p)
    off, up = _path_and_contacts(t, info, pr)
    assert pr.fell is None
    assert np.max(np.abs(pr.roll[up])) < info["watch"]["roll_max"]
    assert off.max() < info["watch"]["band"], (band, off.max())
    assert pr.nose_up.max() < info["watch"]["pitch_max"]
    st = D.starts(t)
    k = info["top_frame"]
    at_top = int(np.argmin(np.abs(pr.t - (st[k + 1] - 0.05))))
    c = pr.contacts[at_top]
    assert {"rb_foot", "lb_foot", "tail"} <= c and not (c & {"lf_foot", "rf_foot", "lf_knee", "rf_knee"}), c
    # the hind servos: the most for a tenth of a second under the 2.4 kg cm the tricks allow
    assert max(v[0] for kk, v in pr.torque.items() if "b_" in kk) < 2.0


@pytest.mark.slow
def test_played_on_the_dynamics_at_every_corner(rear):
    t, info = rear
    for name, p in D.bands():
        pr = play(t, p)
        off, up = _path_and_contacts(t, info, pr)
        assert pr.fell is None and np.max(np.abs(pr.roll[up])) < info["watch"]["roll_max"], name
        assert off.max() < info["watch"]["band"], (name, off.max())


@pytest.mark.parametrize("frm", ["rise2", "top", "paw", "down2"])
def test_a_stop_lands_the_planned_way(rear, frm):
    """A stop at the end of a tripod frame (a key, the roll or the path watch): the player goes on from its
    landing (the pose below, then the way down). Played on the dynamics: no fall, he ends sitting."""
    t, info = rear
    f = info["names"].index(frm)
    land = info["land"][f]
    assert land is not None and info["predicted"][land] <= info["predicted"][f]
    frames = list(t.frames[:f + 1]) + list(t.frames[land:])
    pr = D.simulate(Trick("rear_up_landed", tuple(frames)), D.NOMINAL, t_end=float(D.starts(frames)[-1]) + 1.0)
    assert pr.fell is None and np.max(np.abs(pr.roll)) < 9
    assert {"lf_foot", "rf_foot", "rb_foot", "lb_foot"} <= pr.contacts[-1]  # sitting: on all four feet


@pytest.mark.parametrize("frm", ["crouch", "back", "paws"])
def test_a_stop_before_the_tripod_sits(rear, frm):
    """Before the tripod a stop is the straight line to SIT over the trick's stop_ticks: no fall."""
    t, info = rear
    f = info["names"].index(frm)
    stop_tick = int(sum(k.dur + k.hold for k in t.frames[:f + 1]))
    pr = D.simulate(t, D.NOMINAL, stop_tick=stop_tick, stop_ticks=info["watch"]["stop_ticks"],
                    t_end=stop_tick * D.TICK_S + info["watch"]["stop_ticks"] * D.TICK_S + 1.0)
    assert pr.fell is None and np.max(np.abs(pr.roll)) < 9
    assert {"rb_foot", "lb_foot"} <= pr.contacts[-1]


def test_a_soft_left_hind_leg_rolls_him_and_the_watch_catches_it(rear):
    """docs/model-fit-results.md suspected the left hind leg gives 1.5 times as much as the right (0.5).
    With that the dynamics roll him left past the roll watch on the tripod; the watch (9 deg) stops him
    there. (Boot 20's own roll says the difference is much smaller: test_boot20_roll_rejects_...)"""
    t, info = rear
    pr = play(t, D.NOMINAL.with_(give=SOFT_LEFT))
    st = D.starts(t)
    over = pr.t[np.abs(pr.roll) > info["watch"]["roll_max"]]
    assert len(over) and over[0] > st[5] - 0.2  # on the way onto the tripod, not before


# ---- boot 20: the model against the recording ------------------------------------------------------------
@pytest.fixture(scope="module")
def boot20():
    fx = json.loads(FIXTURE.read_text())
    return Trick.from_dict(fx["trick"]), fx


def _rec_at(play, x, col):
    a = np.array(play["t_nose_up_roll"])
    return float(np.interp(x, a[:, 0], a[:, col]))


def test_boot20_the_model_predicts_the_rise_not_the_slump(boot20):
    """Boot 20 (recorded): on the folded hind legs with the paws up +10.8..10.9 nose up, onto the tripod
    +20.4..20.9, held 0.4 s, then the nose sank 18 deg/s to +12.1..12.2 while nothing was commanded (the
    hind legs gave way), and the guard stopped it. The engine's rigid tripod with the legs' give predicts
    the sitting pitch within a degree and the tripod within 3; the trick dynamics within 5 and 2.5;
    neither predicts the slump."""
    t, fx = boot20
    plays = fx["plays"]
    names = fx["trick"]["source"]["keyframes"]
    paws = t.frames[names.index("paws")].angles
    up = t.frames[names.index("up")].angles
    ja = lambda a: [a[j] if a[j] is not None else 0 for j in CANONICAL]  # noqa: E731
    sit_rest = E.rest(ja(paws), "reseated")
    pred_paws = -sit_rest["telemetry"][0]
    for p in plays:
        assert abs(_rec_at(p, 2.44, 1) - pred_paws) < 1.0
    tri = _tripod(ja(up))
    pred_up = tri["given"] - D.BODY.imu_pitch_deg
    for p in plays:
        assert 20.0 < _rec_at(p, 3.2, 1) < 21.5 and abs(_rec_at(p, 3.2, 1) - pred_up) < 3.0
        assert _rec_at(p, 4.5, 1) < 13.0  # the slump: off the model's path by 10 deg
    pr = D.simulate(t, D.NOMINAL, t_end=5.0)
    dyn = lambda x: float(np.interp(x, pr.t, pr.nose_up))  # noqa: E731
    for p in plays:
        assert abs(_rec_at(p, 2.44, 1) - dyn(2.44)) < 5.5 and abs(_rec_at(p, 3.2, 1) - dyn(3.2)) < 2.5
        assert dyn(4.5) - _rec_at(p, 4.5, 1) > 9  # the model holds; Kilo sank
    # the new path watch would have stopped boot 20's slump (more than 10 deg off the given prediction)
    assert pred_up - 12.2 > 10


def _tripod(angles) -> dict:
    import subprocess
    out = subprocess.run([E.binary(), "--tripod", *[str(float(a)) for a in angles]], check=True,
                         capture_output=True, text=True).stdout.split()
    return {out[i]: float(out[i + 1]) for i in range(1, len(out) - 1, 2)}


def test_boot20_roll_rejects_a_much_softer_left_hind_leg(boot20):
    """Recorded on the tripod: the roll +1.5..+3.6 (from +0.1 and -0.6 standing). With the left hind leg
    1.5 times as soft and the right 0.5 (docs/model-fit-results.md's guess) the dynamics roll him +13 to
    +14 there: boot 20 rules that out. Both legs alike (the model) reads +0.5 throughout: Kilo leans a
    little more to the left than that, 1 to 3 degrees."""
    t, fx = boot20
    soft = D.simulate(t, D.NOMINAL.with_(give=SOFT_LEFT), t_end=3.5)
    alike = D.simulate(t, D.NOMINAL, t_end=3.5)
    for p in fx["plays"]:
        rec = _rec_at(p, 3.3, 2)
        assert 1.0 < rec < 4.0
        assert float(np.interp(3.3, soft.t, soft.roll)) - rec > 8
        assert abs(float(np.interp(3.3, alike.t, alike.roll)) - rec) < 3.5
