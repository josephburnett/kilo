"""Every recorded play made again and checked again: the planner of today makes the move from the posture he was in, its
poses are held against the keys that were sent, and the one check of a move on the model (kernel/mind/engine/check.h) says
what it finds of it, beside what happened.

    python -m kilo.logs moves [FILE|DIR ...] [--set loops.change.margin_mm=9 ...] [--plays] [--json]     (default: data/)

A play is made again of what was asked of its maker (MAKE), by the same stage. A recording from before MAKE does not say the
tempo or the strokes: they are found by trying, and an idle move's draw cannot be. Every recorded ask is made again too,
played or not, and held against what was made of it on Kilo (MADE).

With --set the makers, the predictor and the check work on other numbers of the model, so a limit of a move can be judged on
what he has done.

Per move: its plays; how many are made again with the poses that were sent, how many otherwise (an older design, or the
same design and other numbers of the model) or not at all (an idle move whose draw is not recorded; a move he has no more,
whose check is of the keys that were sent); what the check
finds and what it expects (holds, a probe, fails), and how often what happened agreed; the ways a stop would take that tip him (kernel/mind/engine/stops.h); and how the plays
ended, by the learning's own words (kilo.logs.learn: held, off balance, fell, replaced, stopped).

Whether a play's records (FORESEEN, CHECK, STOP_WAYS) and an ask's (MADE) come out again to the byte is in it too. That is
of the code alone, so it is worked out from what Kilo had: the numbers of the model and the recorded plays ([limits]) of the
commit his mind was built from (its PLAY_BEGIN's), read out of the repository. What today's say is all the rest. A move of
another design ([designs]) than its maker makes now is counted apart: only the code of then could make it again.
"""

from __future__ import annotations

import functools
import json
import subprocess
import sys
from collections import Counter
from pathlib import Path
from typing import Any

from kilo import core
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

MADE = ("he has it no more", "same", "other poses", "not made today", "its draw is not recorded")  # enum kr_made


@functools.cache
def _settable(name: str) -> bool:
    try:
        core.with_numbers({name: 0.0}, core.lib().kc_numbers_ok)
    except ValueError:
        return False
    return True


@functools.cache
def went_by(build: int) -> tuple[dict[str, float], dict[str, Any]] | None:
    """What a build of the mind (its commit's first eight digits) had: the numbers of the model a replay can set, and its [limits].
    None: this repository has no such commit."""
    texts = {}
    for name in kilo_spec.FILES:
        r = subprocess.run(["git", "-C", str(kilo_spec.DIR), "show", f"{build:08x}:protocol/{name}"], capture_output=True, text=True)
        if r.returncode and name in ("model.toml", "learned.toml"):
            return None
        texts[name] = r.stdout  # (a file that did not exist yet: nothing)
    spec = kilo_spec.join(texts)
    numbers = {}
    for name, v in kilo_spec.flat(spec).items():
        for at, x in [(f"{name}.{k}", x) for k, x in enumerate(v)] if isinstance(v, list) else [(name, v)]:
            if isinstance(x, (int, float)) and not isinstance(x, bool) and _settable(at):
                numbers[at] = float(x)
    return numbers, spec["limits"]


def _had(s: Any) -> tuple[dict[str, float], dict[str, Any]] | None:
    build = next((b["mind_build"] for b in s.records("PLAY_BEGIN") if b["mind_build"]), 0)
    return went_by(build) if build else None


def makes_of(s: Any) -> list[dict[str, Any]]:
    """The recorded asks, each made again of what Kilo had (today's, where that is not known)."""
    had = _had(s)
    return s.rec.makes(had[0] if had else None)


def of(s: Any, source: str = "", numbers: dict[str, float] | None = None) -> list[dict[str, Any]]:
    """The recording's plays, each as kr_moves has it, with how it ended (learn.PlayFact) and whose body it was."""
    from kilo.logs import learn

    facts = {f.t_us: f for f in learn.plays_of(s)}
    had = _had(s) if s.records("FORESEE") else None
    again = {m["t_us"]: m for m in s.rec.moves(*had)} if had else {}
    out = []
    for m in s.rec.moves(numbers):
        if m["t_us"] in again:
            m |= {k: again[m["t_us"]][k] for k in ("again", "differs", "other_design")}
        f = facts.get(m["t_us"])
        out.append(m | {"made": MADE[m["made"]], "source": source, "outcome": f.outcome if f else "?",
                        "reason": f.reason if f else "?", "boot": f.boot if f else 0,
                        "refused": P.MoveCheck(m["refused"]).name, "expects": P.MoveExpects(m["expects"]).name, "found": P.MoveFound(m["found"]),
                        "old_design": MADE[m["made"]] in ("same", "other poses", "not made today") and m["design"] not in (-1, m["today"]) and m["today"] != 0})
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
                    "not_made": sum(p["made"] == "not made today" for p in now), "gone": sum(p["made"] == "he has it no more" for p in ps),
                    "drawn": sum(p["made"] == "its draw is not recorded" for p in ps), "asked": sum(p["asked"] for p in ps),
                    "found": sorted({f.name for p in ps for f in P.MoveFound if f in p["found"]}),
                    "expects": {e.name: dict(Counter(p["outcome"] for p in ps if p["expects"] == e.name)) for e in P.MoveExpects if any(p["expects"] == e.name for p in ps)}, "tip": last["tip"], "ways": last["ways"], "stop_tips": max(p["stop_tips"] for p in ps),
                    "stop_nominal": max(p["stop_nominal"] for p in ps), "stop_limit": P.LimitSays(max(p["stop_limit"] for p in ps)).name,
                    "outcomes": dict(Counter(p["outcome"] for p in ps)), "again": sum(p["again"] == 1 for p in ps), "not_again": sum(p["again"] == 0 for p in ps), "design_gone": sum(p["other_design"] for p in ps),
                    "differs": dict(Counter(p["differs"] for p in ps if p["again"] == 0))})
    return out


def unraised(plays: list[dict[str, Any]]) -> list[dict[str, Any]]:
    """The plays of a move's design number today that its maker does not make as they were sent: the move changed and its
    number was not raised, or the body model did, which is the same design (protocol/model.toml [designs])."""
    return [p for p in plays if p["design"] == p["today"] != 0 and p["made"] in ("other poses", "not made today")]


def _count(c: dict[str, int]) -> str:
    return ", ".join(f"{n} {k.lower().replace('_', ' ')}" for k, n in sorted(c.items(), key=lambda kv: -kv[1]))


def text(rows: list[dict[str, Any]]) -> str:
    out = []
    for r in rows:
        late = r["same"] - r["same_times"] - r["held_up"]
        made = {"as sent": r["same_times"], "as sent, held up by the watch": r["held_up"], "as sent, at other times": late, "of an older design": r["older_design"], "other": r["other"], "not made today": r["not_made"], "its draw not recorded": r["drawn"], "a move he has no more": r["gone"]}
        out.append(f"{r['move']} from {r['from']}: {r['plays']} plays ({_count({k: n for k, n in made.items() if n})}"
                   + (f"; the most a joint is off {r['off']:.0f} deg" if r["other"] else "") + ")")
        found = ", ".join(r["found"]).lower() or "nothing"
        out.append(f"    the check: found {found}{' (his ' + r['tip'] + ' on the floor)' if r['tip'] else ''}; it expects: {'; '.join(f'{e.lower()}, and what happened: {_count(c)}' for e, c in r['expects'].items())}")
        out.append(f"    a stop: {r['stop_tips']} of {r['ways']} ways tip him, {r['stop_nominal']} with his weight where the model has it; what they ask: {r['stop_limit'].lower()}")
        out.append(f"    what happened: {_count(r['outcomes'])}")
        if r["design_gone"]:
            out.append(f"    its records not made again: {r['design_gone']} of a design its maker does not make now")
        if r["again"] or r["not_again"]:
            out.append(f"    its records made again: {r['again']} alike, {r['not_again']} not" + (f" ({_count(r['differs'])})" if r["differs"] else ""))
    return "\n".join(out)


def asks_text(makes: list[dict[str, Any]]) -> str:
    """The asks recorded, by maker: made again alike or not, what each took on Kilo, and which of the moves made has not all it is
    meant to have (MADE misses)."""
    out = []
    for maker in P.MoveMaker:
        ms = [m for m in makes if m["maker"] == maker]
        done, gone = [m for m in ms if m["made"]], [m for m in ms if m["other_design"]]
        if ms:
            out.append(f"asked of the maker {maker.name.lower()}: {len(ms)}, {len(done)} made, {sum(m['alike'] for m in done)} made again alike{f', {len(gone)} of a design it does not make now' if gone else ''}; "
                       f"at most {max((m['steps'] for m in done), default=0)} steps in {max((m['passes'] for m in done), default=0)} slices")
            short: dict[tuple[str, int, int], int] = Counter((m["move"], m["misses"], m["misses_now"]) for m in ms if m["misses"] or m["misses_now"])
            out += [f"    made without all it is meant to have: {move}, {n} times: {was} missed on Kilo, {now} made again today" for (move, was, now), n in sorted(short.items())]
            out += [f"    not alike: {m['move']} at {m['t_us'] / 1e6:.1f} s ({m['differs']})" for m in done if not m["alike"] and not m["other_design"]]
    return "\n".join(out)


def main(args: Any) -> int:
    from kilo.logs import flight

    try:
        numbers = core.set_of(args.set)
        core.with_numbers(numbers, core.lib().kc_numbers_ok)
    except ValueError as e:
        print(f"moves: {e}", file=sys.stderr)
        return 1
    plays: list[dict[str, Any]] = []
    makes: list[dict[str, Any]] = []
    for path in flight.recordings(args.files or ["data"]):
        try:
            s = flight.load(path)
        except (ValueError, OSError) as e:
            print(f"{path}: {e}")
            continue
        plays += of(s, Path(path).name, numbers)
        makes += makes_of(s)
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
                  + f"; expected: {p['expects'].lower()}, found {', '.join(f.name for f in P.MoveFound if f in p['found']).lower() or 'nothing'}; {p['outcome']}")
        return 0
    print(text(table(once)))
    if makes:
        print(asks_text(makes))
    return 0
