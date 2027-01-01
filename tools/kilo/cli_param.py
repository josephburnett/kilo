"""``kilo param``: the parameters the board was built with, read back from it over --host (the C++ mind relays
PARAM_GET to the body).

    kilo param [list] --host IP [--json]       every param: the body's value, its default and range
    kilo param get NAME --host IP [--json]     one param (NAME, or its id)

The params are the spec's [[params]] (protocol/model.toml): the body's watchdog, crossfade, slew limit, battery
trips, telemetry and ultrasonic cadence, and the leg geometry. They are compiled in: to change one, change its
default there, build and flash. A value that differs from this laptop's default is a board built from another
spec; one marked "model" is also what the mind's model and planner use.
"""

from __future__ import annotations

import argparse
import json
import sys
from typing import Any

from kilo import EXIT_ERR, EXIT_OK
from kilo.protocol import kilo_protocol as P

ACTIONS = ("list", "get")


def add_parser(sub: Any) -> None:
    s = sub.add_parser(
        "param", help="the parameters the board was built with, over --host: list, get NAME",
        description="The board's parameters (protocol/model.toml [[params]]), read back through the mind. They are "
                    "compiled in: to change one, change its default there, build and flash. Params: "
                    + ", ".join(p.name for p in P.PARAMS.values()) + ".")
    s.add_argument("action", nargs="?", choices=ACTIONS, default="list")
    s.add_argument("name", nargs="?", default=None, help="get: the param's name or id")
    s.add_argument("--json", action="store_true")


def param_id(text: str) -> int:
    """A param's id from its name (any case) or its number; ValueError if neither."""
    s = text.strip()
    if s.isdigit():
        return int(s)
    p = P.PARAMS_BY_NAME.get(s.upper())
    if p is None:
        raise ValueError(f"no param {text!r} (kilo param list; the params: {', '.join(P.PARAMS_BY_NAME)})")
    return p.id


def default_of(v: Any) -> int:
    """This laptop's spec's value (the board's own default when the spec does not know the id)."""
    p = P.PARAMS.get(v.id)
    return p.default if p else v.default


def value_dict(v: Any) -> dict[str, Any]:
    p = P.PARAMS.get(v.id)
    return {"id": v.id, "name": p.name if p else None, "value": v.value, "default": default_of(v), "min": v.min,
            "max": v.max, "unit": p.unit if p else None, "model": bool(p and p.model)}


def value_line(v: Any) -> str:
    p = P.PARAMS.get(v.id)
    name, unit = (p.name, p.unit) if p else (f"id {v.id}", "")
    mark = "*" if v.value != default_of(v) else " "
    note = ""
    if p is not None and p.model:
        note = "  model" + (": THE BODY AND THE MODEL DISAGREE" if v.value != default_of(v) else "")
    return f"{mark} {name:<20} {v.value:>6} {unit:<9} default {default_of(v):<6} range {v.min}..{v.max}{note}"


def cmd_param(args: argparse.Namespace, hl: Any) -> int:
    action = args.action or "list"
    if action == "list":
        vals = [hl.param_get(i) for i in sorted(P.PARAMS)]
        if args.json:
            print(json.dumps([value_dict(v) for v in vals], indent=2))
        else:
            print("the parameters the board was built with (* not this laptop's; model: the mind's model uses it too)")
            for v in vals:
                print(value_line(v))
        return EXIT_OK
    if args.name is None:
        print("kilo param get: which param? (kilo param list)", file=sys.stderr)
        return EXIT_ERR
    try:
        pid = param_id(args.name)
    except ValueError as e:
        print(f"kilo param get: {e}", file=sys.stderr)
        return EXIT_ERR
    v = hl.param_get(pid)
    print(json.dumps(value_dict(v), indent=2) if args.json else value_line(v))
    return EXIT_OK
