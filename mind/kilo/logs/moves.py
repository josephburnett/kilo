"""Every recorded play made again and checked again: the planner of today makes the move from the posture he was in, its
poses are held against the keys that were sent, and the one check of a move on the model (kernel/mind/engine/check.h) says
what it finds of it, beside what happened.

    python -m kilo.logs moves [FILE|DIR ...] [--plays] [--json]     (default: data/)

Per move: its plays; how many are made again with the poses that were sent, how many otherwise (an older design, or the
same design and other numbers of the model) or not at all (the idle layer's draws, which no name makes); what the check
finds and whether it refuses; the ways a stop would take that tip him (kernel/mind/engine/stops.h); and how the plays
ended, by the learning's own words (kilo.logs.learn: held, off balance, fell, replaced, stopped). Whether a play of the
new records' (FORESEEN, CHECK, STOP_WAYS) is made again to the byte is in it too.
"""

from __future__ import annotations

import json
from collections import Counter
from pathlib import Path
from typing import Any

from kilo.protocol import kilo_protocol as P

MADE = ("nothing makes it", "same", "other poses", "not made today")  # enum kr_made


def of(s: Any, source: str = "") -> list[dict[str, Any]]:
    """The recording's plays, each as kr_moves has it, with how it ended (learn.PlayFact) and whose body it was."""
    from kilo.logs import learn

    facts = {f.t_us: f for f in learn.plays_of(s, source)}
    out = []
    for m in s.rec.moves():
        f = facts.get(m["t_us"])
        out.append(m | {"made": MADE[m["made"]], "source": source, "outcome": f.outcome if f else "?",
                        "reason": f.reason if f else "?", "boot": f.boot if f else 0,
                        "refused": P.MoveCheck(m["refused"]).name, "found": P.MoveFound(m["found"]),
                        "old_design": MADE[m["made"]] != "nothing makes it" and m["design"] not in (-1, m["today"]) and m["today"] != 0})
    return out


def table(plays: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """A row a move and the posture it was made from."""
    rows: dict[tuple[str, int], list[dict[str, Any]]] = {}
    for p in plays:
        rows.setdefault((p["trick"], p["start"]), []).append(p)
    out = []
    for (name, start), ps in sorted(rows.items()):
        now = [p for p in ps if not p["old_design"]]
        last = ps[-1]
        out.append({"move": name, "from": P.Posture(start).name.lower(), "plays": len(ps), "same": sum(p["made"] == "same" for p in ps),
                    "same_times": sum(p["made"] == "same" and p["same_times"] == 1 for p in ps), "held_up": sum(p["made"] == "same" and p["same_times"] != 1 and p["holds"] > 0 for p in ps),
                    "older_design": sum(p["made"] != "same" and p["old_design"] for p in ps),
                    "other": sum(p["made"] == "other poses" for p in now), "off": max((p["most_diff"] for p in now if p["made"] == "other poses"), default=0.0),
                    "not_made": sum(p["made"] == "not made today" for p in now), "nameless": sum(p["made"] == "nothing makes it" for p in ps),
                    "refused": dict(Counter(p["refused"] for p in ps)), "found": sorted({f.name for p in ps for f in P.MoveFound if f in p["found"]}),
                    "over": sum(p["over"] for p in ps), "tip": last["tip"], "ways": last["ways"], "stop_tips": max(p["stop_tips"] for p in ps),
                    "stop_nominal": max(p["stop_nominal"] for p in ps), "stop_limit": P.LimitSays(max(p["stop_limit"] for p in ps)).name,
                    "outcomes": dict(Counter(p["outcome"] for p in ps)), "again": sum(p["again"] == 1 for p in ps), "not_again": sum(p["again"] == 0 for p in ps)})
    return out


def _count(c: dict[str, int]) -> str:
    return ", ".join(f"{n} {k.lower().replace('_', ' ')}" for k, n in sorted(c.items(), key=lambda kv: -kv[1]))


def text(rows: list[dict[str, Any]]) -> str:
    out = []
    for r in rows:
        late = r["same"] - r["same_times"] - r["held_up"]
        made = {"as sent": r["same_times"], "as sent, held up by the watch": r["held_up"], "as sent, at other times": late, "of an older design": r["older_design"], "other": r["other"], "not made today": r["not_made"], "made by no name": r["nameless"]}
        out.append(f"{r['move']} from {r['from']}: {r['plays']} plays ({_count({k: n for k, n in made.items() if n})}"
                   + (f"; the most a joint is off {r['off']:.0f} deg" if r["other"] else "") + ")")
        found = ", ".join(r["found"]).lower() or "nothing"
        out.append(f"    the check: found {found}{' (his ' + r['tip'] + ' on the floor)' if r['tip'] else ''}; refused by {_count(r['refused'])}"
                   + (f"; {r['over']} where a finding is its maker's to answer" if r["over"] else ""))
        out.append(f"    a stop: {r['stop_tips']} of {r['ways']} ways tip him, {r['stop_nominal']} with his weight where the model has it; what they ask: {r['stop_limit'].lower()}")
        out.append(f"    what happened: {_count(r['outcomes'])}")
        if r["again"] or r["not_again"]:
            out.append(f"    its records made again: {r['again']} alike, {r['not_again']} not")
    return "\n".join(out)


def main(args: Any) -> int:
    from kilo.logs import battery, flight

    plays: list[dict[str, Any]] = []
    for path in battery.recordings(args.files or ["data"]):
        try:
            s = flight.load(path)
        except (ValueError, OSError) as e:
            print(f"{path}: {e}")
            continue
        plays += of(s, Path(path).name)
    seen: set[tuple[str, int]] = set()  # (a run saved by itself is in its boot's recording too)
    once = [p for p in sorted(plays, key=lambda p: not p["source"].startswith("rec-card")) if (k := (p["trick"], p["boot"], p["t_us"])) not in seen and not seen.add(k)]
    if args.json:
        print(json.dumps(once if args.plays else table(once), default=lambda v: getattr(v, "name", str(v))))
        return 0
    if args.plays:
        for p in once:
            print(f"{p['source']} {p['t_us'] / 1e6:.1f} s {p['trick']} from {P.Posture(p['start']).name.lower()}: {p['made']}"
                  + (f" (from frame {p['first_diff']}, {p['most_diff']:.0f} deg)" if p["first_diff"] >= 0 else "")
                  + (f" design {p['design']}, now {p['today']}" if p["old_design"] else "")
                  + f"; check {p['refused'].lower()}, found {', '.join(f.name for f in P.MoveFound if f in p['found']).lower() or 'nothing'}; {p['outcome']}")
        return 0
    print(text(table(once)))
    return 0
