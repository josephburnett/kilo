"""`kilo cal [show] --host H`: the joint calibration the board drives by, read back from it through the mind:
the 16 offsets, and per joint what it reaches with its offset against what the postures, gaits and tricks ask.

Offsets are degrees; a + offset turns the joint toward its + angles (a shoulder: the upper leg back, toward the
tail). The calibration is compiled into the board: to change a joint, change its servo zero in
protocol/model.toml ([model.servo]), build and flash.
"""

from __future__ import annotations

import argparse
from typing import Any

from kilo import EXIT_OK
from kilo import calibration as C


def add_parser(sub: Any) -> None:
    s = sub.add_parser("cal", help="the board's joint calibration (show)")
    cs = s.add_subparsers(dest="cal_cmd", metavar="ACTION")
    p = cs.add_parser("show", help="the 16 offsets and each joint's reach against what is asked (default)")
    # `kilo cal show --host H`: the option after the action
    p.add_argument("--host", default=argparse.SUPPRESS, metavar="IP[:PORT]", help="a C++ mind (kilo.local, IP)")
    p.add_argument("--key", default=argparse.SUPPRESS, metavar="PATH", help=argparse.SUPPRESS)


def cmd_cal_host(args: argparse.Namespace, hl: Any) -> int:
    print("offsets (degrees; + turns a joint toward its + angles: a shoulder's upper leg back, toward the tail)")
    print("\n".join(C.range_lines(list(hl.cal().offset))))
    print("reaches: the angles the joint goes to with its offset (its limits and the 500..2500 us pulse range)")
    return EXIT_OK
