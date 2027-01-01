"""``kilo measure``: Kilo's self-measurement (the
routine is the remote's C5 pressed twice, kernel/mind/measure/).

    kilo measure fetch --host IP [--out DIR]  download the last self-measurement run and fit it
    kilo measure head --host IP               the head's slow sweep, which his neck is learned from (kernel/mind/measure/head_sweep.h)
    kilo measure nod --host IP                the slow nod, standing, which the floor's echo is learned from (the same file)

``kilo model fit`` fits any recorded run. Neither changes the model the walks use, unless told to.
"""

from __future__ import annotations

import argparse
import sys
from pathlib import Path
from typing import Any

from kilo import EXIT_ERR, EXIT_OK


def add_parser(sub: Any) -> None:
    s = sub.add_parser("measure", help="Kilo's self-measurement (C5 twice): fetch the last one and fit it",
                       description=__doc__.split("\n\n")[0])
    ms = s.add_subparsers(dest="measure_cmd", required=True, metavar="ACTION")
    g = ms.add_parser("fetch", help="download the last self-measurement run over --host and fit it")
    g.add_argument("--out", default=None, metavar="DIR", help="where it is written (default the repository's data/)")
    g.add_argument("--no-fit", action="store_true", help="only download")
    ms.add_parser("head", help="the head's slow sweep over --host: he stands or sits still and only his head moves, for a minute; "
                               "the next fetch learns his neck from it (python -m kilo.logs neck)")
    ms.add_parser("nod", help="the slow nod over --host: he stands (B6 first) on a floor with nothing within a metre, and his head goes from "
                              "level to fully down and back three times, straight ahead and to each side, for three minutes; the next fetch "
                              "learns what his distance sensor reads of the floor from it (python -m kilo.logs floor)")


def local(args: argparse.Namespace) -> int:
    print(f"kilo measure {args.measure_cmd}: needs --host IP[:PORT] (or Kilo found by name)", file=sys.stderr)
    return EXIT_ERR


def cmd_host(args: argparse.Namespace, hl: Any) -> int:
    """``kilo measure fetch --host``: the last self-measurement run, downloaded and fitted."""
    import time

    from kilo import cli_model, cli_record
    from kilo.protocol import kilo_protocol as P

    if args.measure_cmd in ("head", "nod"):
        from kilo.hostlink import HostError

        try:
            hl.trick("head_sweep" if args.measure_cmd == "head" else "head_nod")  # (asked as a trick is, so that no message is added for it; the mind knows it is none)
        except HostError as e:
            print(f"kilo measure {args.measure_cmd}: not begun: {e}", file=sys.stderr)
            return EXIT_ERR
        if args.measure_cmd == "nod":
            print(f"the slow nod has begun: his head goes from level to fully down and back three times, straight ahead and {P.LOOP_MEASURE_NOD_PAN_DEG:g} degrees to each "
                  f"side, at {P.LOOP_MEASURE_NOD_DPS:g} degrees a second, for about three minutes. Keep everything a metre away from him until his head is straight again; a key that moves "
                  "him ends it. The next fetch learns what his distance sensor reads of the floor from it.")
            return EXIT_OK
        print(f"the head's sweep has begun: pans of {2 * P.LOOP_MEASURE_SWEEP_PAN_DEG:g} degrees at three heights and nods at three sides, at {P.LOOP_MEASURE_SWEEP_DPS:g} degrees a "
              "second. Leave him be until his head is straight again; a key that moves him ends it. The next fetch learns his neck from it.")
        return EXIT_OK

    st = hl.status()
    runs = hl.walks()
    ours = [w for w in runs if bytes(w.text).decode("ascii", "replace").startswith("measure")
            and not w.flags & P.WalkFlags.RECORDING]
    if not ours:
        print("kilo measure fetch: no self-measurement run that has ended on the mind (press C5 twice; a run is "
              "fetchable 2 s after it ends)", file=sys.stderr)
        return EXIT_ERR
    w = ours[-1]
    out = Path(args.out or cli_record.DEFAULT_OUT).expanduser()
    out.mkdir(parents=True, exist_ok=True)
    rs = cli_record._rec_status(hl)
    path = cli_record.fetch_one(hl, w, st, rs, time.time(), out, quiet=True)
    if path is None:
        return EXIT_ERR
    return EXIT_OK if args.no_fit else cli_model.fit_files([str(path)])
