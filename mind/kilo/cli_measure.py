"""``kilo measure``: Kilo's self-measurement (the
routine is the remote's C5 pressed twice, kernel/mind/measure/).

    kilo measure fetch --host IP [--out DIR]  download the last self-measurement run and fit it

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


def local(args: argparse.Namespace) -> int:
    print("kilo measure fetch: needs --host IP[:PORT] (or Kilo found by name)", file=sys.stderr)
    return EXIT_ERR


def cmd_host(args: argparse.Namespace, hl: Any) -> int:
    """``kilo measure fetch --host``: the last self-measurement run, downloaded and fitted."""
    import time

    from kilo import cli_model, cli_record
    from kilo.protocol import kilo_protocol as P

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
