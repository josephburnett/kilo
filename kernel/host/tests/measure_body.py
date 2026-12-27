#!/usr/bin/env python3
"""The Python virtual body (kilo.vbody.sim) in lockstep with the mind (kilo.vbody.lockstep) for the
self-measurement in kernel/host/test.sh: its walking physics with the centre of mass moved and the IMU
offset, so the fit (kilo measure fetch) has something to find. The run's script presses the keys.

  measure_body.py --lockstep SOCKET --script FILE --dcom -4 -3 0 --imu 1.5 -2

The physics' feet edge is not inset (kilo.vbody.physics inset_mm: the support polygon as the
feet are): the fit's model has the feet's centres for the edge.
"""
from __future__ import annotations

import argparse
import functools
import sys

from kilo.measure import simulate
from kilo.planner.model import BodyModel
from kilo.vbody import pose as vpose
from kilo.vbody.lockstep import LockClock, Lockstep, Script, SteppedVirtualBody
from kilo.vbody.physics import Physics
from kilo.vbody.sim import VirtualBody


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--lockstep", metavar="SOCKET", required=True)
    ap.add_argument("--dcom", type=float, nargs=3, default=(0.0, 0.0, 0.0), metavar=("DX", "DY", "DZ"))
    ap.add_argument("--imu", type=float, nargs=2, default=(0.0, 0.0), metavar=("PITCH", "ROLL"))
    ap.add_argument("--lag-ms", type=float, default=50.0)
    ap.add_argument("--tau-ms", type=float, default=70.0)
    Script.add_arguments(ap)
    a = ap.parse_args()
    vpose.PosePlayer.PHYSICS = functools.partial(Physics, inset_mm=0.0)
    model = simulate.moved_model(BodyModel(), *a.dcom)
    clock = LockClock()
    body = SteppedVirtualBody(clock, lambda t: VirtualBody(t, model=model, imu_offset=tuple(a.imu), lag_ms=a.lag_ms,
                                                           tau_ms=a.tau_ms, clock=clock))
    server = Lockstep(a.lockstep, clock, body, Script.from_arguments(body.vb, a))
    print(f"virtual body in lockstep on {a.lockstep} (centre of mass moved {tuple(a.dcom)} mm, IMU off "
          f"{tuple(a.imu)} deg)", flush=True)
    server.serve_forever()
    return 0


if __name__ == "__main__":
    sys.exit(main())
