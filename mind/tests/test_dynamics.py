"""The trick dynamics (kernel/mind/sim/dynamics.h) against the Python program they were ported from:
fixtures/dynamics.json has 64 plays it gave on the tests' frozen body (every engine move; the rear-up at every corner of
dynamics.bands(), stopped, and with each parameter moved; lying on each side, on his back and on his nose).
Both work in double precision, so they agree to the rounding of the fixture. It says the port is
faithful, not that the physics are Kilo's: that is for the recordings (test_engine_rear, test_righting)."""

from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import pytest

from kilo.tricks import dynamics as D

PLAYS = json.loads((Path(__file__).parent / "fixtures" / "dynamics.json").read_text())["plays"]
ANGLE_DEG, LOAD_G, TORQUE_KGCM = 1e-6, 1e-4, 1e-6


@pytest.mark.parametrize("play", PLAYS, ids=[p["name"] for p in PLAYS])
def test_the_dynamics_are_the_ones_ported(play):
    frames = [({j: a for j, a in zip(D.JOINTS, row) if a is not None}, dur, hold) for row, dur, hold in play["frames"]]
    args = dict(play["args"])
    if "R0" in args:
        args["R0"] = np.array(args["R0"])
    params = {k: tuple(v) if isinstance(v, list) else v for k, v in play["params"].items()}
    base = D.NOMINAL.with_(mu=params.pop("mu", D.NOMINAL.mu))
    pr = D.simulate(frames, base.with_(**params), start=play["start"], **args)
    at = play["at"]
    assert len(pr.t) == play["n"] and pr.fell == play["fell"]
    assert np.abs(pr.nose_up[at] - play["nose_up"]).max() < ANGLE_DEG
    assert np.abs((pr.roll[at] - play["roll"] + 180) % 360 - 180).max() < ANGLE_DEG
    assert [sorted(pr.contacts[i]) for i in at] == play["contacts"]
    for point, grams in play["load"][0].items():
        assert abs(pr.load[point][at[-1]] - grams) < LOAD_G, point
    for joint, torque in play["torque"].items():
        assert abs(pr.torque[joint][0] - torque) < TORQUE_KGCM, joint
