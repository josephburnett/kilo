"""``kilo param``: the body's live parameters, over --host (the C++ mind relays
PARAM_GET and PARAM_SET to the body).

    kilo param [list] --host IP [--json]       every param: the body's value, its default and range
    kilo param get NAME --host IP [--json]     one param (NAME, or its id)
    kilo param set NAME VALUE --host IP [--save]   set one on the body

The params are the spec's [[params]] (protocol/model.toml): the body's
watchdog, crossfade, slew limit, battery trips, telemetry and ultrasonic
cadence, and the leg geometry. The body checks every value against the
spec's range and refuses one outside it; nothing here checks another.

``set`` takes control of the body for the set, so Kilo lies down (REST) when
it lets go, as after any laptop control; it is refused while another laptop
has control or a walk or trick runs. Without --save the value lives in the
body's RAM until its next boot; --save also writes the body's config slot to
its EEPROM (the calibration in RAM is saved with it). The mind's log records
every change with the value before and after.

A param marked "model" is one the mind's model and planner use the default
of, never the body's value: setting it on the body makes the body and the
model disagree (the mind logs a warning). Such a change belongs in the
spec's default instead.
"""

from __future__ import annotations

import argparse
import json
import sys
from typing import Any

from kilo import EXIT_ERR, EXIT_OK
from kilo.hostlink import HostError
from kilo.protocol import kilo_protocol as P

ACTIONS = ("list", "get", "set")


def add_parser(sub: Any) -> None:
    s = sub.add_parser(
        "param", help="the body's live parameters over --host: list, get NAME, set NAME VALUE [--save]",
        description="The body's live parameters (protocol/model.toml [[params]]), read and set through the mind. "
                    "The body checks the range. `set` takes control (Kilo lies down when it lets go) and changes "
                    "the body's RAM only, unless --save also writes its EEPROM. A param marked model is one whose "
                    "default the mind's model uses: setting it on the body makes the two disagree. Params: "
                    + ", ".join(p.name for p in P.PARAMS.values()) + ".")
    s.add_argument("action", nargs="?", choices=ACTIONS, default="list")
    s.add_argument("name", nargs="?", default=None, help="get, set: the param's name or id")
    s.add_argument("value", nargs="?", default=None, help="set: the new value, in the param's unit")
    s.add_argument("--save", action="store_true", help="set: also write it to the body's EEPROM (kept at boot)")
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


def value_dict(v: Any) -> dict[str, Any]:
    p = P.PARAMS.get(v.id)
    return {"id": v.id, "name": p.name if p else None, "value": v.value, "default": v.default, "min": v.min,
            "max": v.max, "unit": p.unit if p else None, "model": bool(p and p.model)}


def value_line(v: Any) -> str:
    p = P.PARAMS.get(v.id)
    name, unit = (p.name, p.unit) if p else (f"id {v.id}", "")
    mark = "*" if v.value != v.default else " "
    note = ""
    if p is not None and p.model:
        note = "  model" + (": THE BODY AND THE MODEL DISAGREE" if v.value != v.default else "")
    return f"{mark} {name:<20} {v.value:>6} {unit:<9} default {v.default:<6} range {v.min}..{v.max}{note}"


def _model_warning(v: Any) -> str | None:
    p = P.PARAMS.get(v.id)
    if p is None or not p.model or v.value == v.default:
        return None
    return (f"warning: the mind's model and planner use {p.name}'s default {v.default} {p.unit}, not the body's "
            f"{v.value}: the body and the model now disagree. Set it back (kilo param set {p.name} {v.default}), "
            "or change the default in protocol/model.toml and rebuild both.")


def cmd_param(args: argparse.Namespace, hl: Any) -> int:
    action = args.action or "list"
    if action == "list":
        vals = [hl.param_get(i) for i in sorted(P.PARAMS)]
        if args.json:
            print(json.dumps([value_dict(v) for v in vals], indent=2))
        else:
            print("the body's live parameters (* not the default; model: the mind's model uses the default)")
            for v in vals:
                print(value_line(v))
        return EXIT_OK
    if args.name is None:
        print(f"kilo param {action}: which param? (kilo param list)", file=sys.stderr)
        return EXIT_ERR
    try:
        pid = param_id(args.name)
    except ValueError as e:
        print(f"kilo param {action}: {e}", file=sys.stderr)
        return EXIT_ERR
    if action == "get":
        v = hl.param_get(pid)
        print(json.dumps(value_dict(v), indent=2) if args.json else value_line(v))
        return EXIT_OK
    try:
        value = int(args.value, 0) if args.value is not None else None
    except ValueError:
        value = None
    if value is None:
        print("kilo param set: a whole number to set it to (kilo param set NAME VALUE)", file=sys.stderr)
        return EXIT_ERR
    hl.take_control(keepalive=True)
    try:
        text = hl.param_set(pid, value, persist=args.save)
        v = hl.param_get(pid)
    finally:
        try:
            hl.release_control()  # the mind latches REST
        except HostError:  # the connection may be gone: the mind latches REST then too
            pass
    where = "the body's RAM: back to its saved value at the next boot" if not args.save else (
        "saved to the body's EEPROM" if text.endswith(", saved") else "the save to the EEPROM was not confirmed")
    print(f"{text.split(',')[0]} ({where})")
    print(value_line(v))
    warn = _model_warning(v)
    if warn:
        print(warn, file=sys.stderr)
    print("released control: the mind latched REST")
    return EXIT_OK if not args.save or text.endswith(", saved") else EXIT_ERR
