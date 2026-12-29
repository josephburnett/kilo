"""What Kilo has been shown to do: the evidence the mind's limits rest on (kernel/mind/limits/limits.h), from the
recordings.

A limit is not typed: it is what the recorded plays show, and it refuses nothing: it says what is expected of a move, and each play tests that.

- **Load** ([limits] load_held, load_gave): each play's keys, as they went to the board, are put to the one predictor
  (kernel/host/core/asked.cpp asked_load), which says how long each group of leg servos (enum servo_group) carried more than each of [model.servo]
  load_levels_kgcm. A play that ran to its end with him where the model said shows that every group HOLDS its curve.
  A play in which he did not rise by the watch's own rule (NOT_UP, kernel/mind/watch/stages.h; learn.legs) shows that
  the group that carried the most GAVE under its curve, counted up to that reading. A play stopped for anything else
  says nothing of the servos. Plays with the same curve are one row, with how many they are.
- **Balance** ([limits] plays): per move (kernel/mind/tricks/model.h move_of), body, design and the posture he began it in, how often he held it (kernel/mind/learn/play.h Outcome: it ran
  to its end, he did not go over and the watch of today would have let it) and how far off the model he then was at most, how
  often he was off balance (the watch stopped it, or would have), how often he went over or came down hard (kernel/host/core/falls.h), and how often his legs gave way.

Both are of the same plays, those of the body he has now ([[bodies]]; whose a recording is: record/reader.h body()).
What other bodies did, and other designs, stays in the plays table as history and gives no credit. Their servos' loads
are not in it: the one model is of his body now, and would put its weight on another's plays.

    python -m kilo.logs limits [--json]     each move, what it asks, what the evidence says of it now, and the history

A play counts as today's model sees it: when the model changes, so do the curves. ``shows`` and ``learn`` are stages of
[learning] (protocol/streams.toml; kilo.logs.learning): ``python -m kilo.logs refresh`` writes both tables from the whole
folder every time, so a limit can move either way; nothing else does. How many plays are enough is [loops.evidence]'s; a
limit that rests on fewer than its thin_plays is told as thin, and ``judged`` says how often the evidence of the other boots
was wrong of a play.
"""

from __future__ import annotations

import ctypes as C
import json
import re
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from kilo import core, engine
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

GROUPS = tuple(P.ServoGroup)
_TABLES = re.compile(r"^\[limits\]\n.*?^plays = \[\n.*?^\]\n", re.M | re.S)


@dataclass
class Evidence:
    """The plays as the evidence the mind judges by (kernel/mind/learn/held_out.h Tally), each row with the boot of each of
    its plays."""
    held: list[dict[str, Any]] = field(default_factory=list)  # kl_load_tally: move, group, past_s, boots
    gave: list[dict[str, Any]] = field(default_factory=list)
    plays: list[dict[str, Any]] = field(default_factory=list)  # kl_balance_tally: move, body, design, from, held, off, fell, gave, off_deg, boots


def shows(s: Any, model: Any = None, of: int = P.BODY) -> list[dict[str, Any]]:
    """PLAY_SHOWS: each play of a boot, how it ended (kernel/mind/learn/play.h) and, where his legs held or gave way, what it
    asked of them (kernel/host/core/learn.h kl_play loads): seconds past each load level, by group. Those only of the body ``of``
    (the one he has): the model is his."""
    from kilo.logs import learn

    out, whose = [], s.rec.says["body"]
    for f in learn.plays_of(s, loads=whose == of):
        row = {"t_us": f.t_us, "move": f.asked, "design": f.design, "from": f.start.name, "outcome": f.outcome, "legs": learn.legs(f)}
        if not f.known:
            row["no_design"] = True
        if f.past_s:
            row["past_s"] = {g.name: past for g, past in f.past_s.items() if past[0] > 0}
        if f.gave_group is not None:
            row["gave"] = f.gave_group.name
        if f.worst_deg is not None and f.move != "pop":  # (a get-up starts lying: the most he was off is the throw)
            row["off_deg"] = f.worst_deg
        out.append(row)
    return out


def _shown(rows: dict[int, list[dict[str, Any]]], bodies: dict[int, int]) -> tuple[Any, list[tuple[int, dict[str, Any]]]]:
    """PLAY_SHOWS of every boot as the library's kl_shown, and each one's boot and row."""
    from kilo.logs import learn

    flat = [(boot, r) for boot, plays in sorted(rows.items()) for r in plays]
    out = (core.struct("kl_shown") * (len(flat) + 1))()
    for x, (boot, r) in zip(out, flat):
        x.move, x.boot, x.body, x.design = r["move"].encode()[:47], boot, bodies[boot], r["design"]
        setattr(x, "from", P.Posture[r["from"]])
        x.outcome = learn.outcomes()[r["outcome"]]
        x.legs, x.gave_group, x.off_deg = learn.LEGS.index(r["legs"]), P.ServoGroup[r["gave"]] if "gave" in r else -1, r.get("off_deg", 0.0)
        for name, past in r.get("past_s", {}).items():
            at = P.ServoGroup[name] * len(past)
            x.past_s[at:at + len(past)] = past
    return out, flat


def tally(rows: dict[int, list[dict[str, Any]]], bodies: dict[int, int]) -> Evidence:
    """PLAY_SHOWS of every boot as the evidence the mind judges by."""
    a, flat = _shown(rows, bodies)
    cap = (len(P.ServoGroup) + 1) * len(flat) + 1
    loads, balance = (core.struct("kl_load_tally") * cap)(), (core.struct("kl_balance_tally") * cap)()
    boots, n, m = (C.c_uint32 * cap)(), C.c_int(), C.c_int()
    core.lib().kl_tally(a, len(flat), loads, C.byref(n), balance, C.byref(m), boots, cap)
    row = lambda x: {**core.as_dict(x), "boots": boots[x.boots_at:x.boots_at + x.n_boots]}  # noqa: E731
    ev = Evidence(plays=[{**(r := row(x)), "from": P.Posture(r["from"]).name} for x in balance[:m.value]])
    for x in loads[:n.value]:
        (ev.gave if x.gave else ev.held).append({**row(x), "group": P.ServoGroup(x.group)})
    return ev


# ---- the evidence judged by itself --------------------------------------------------------------------

@dataclass
class Judged:
    """A play put to the evidence of the other boots of its body (kernel/mind/learn/held_out.h)."""
    boot: int
    play: dict[str, Any]      # its row of PLAY_SHOWS
    says: P.LimitSays         # what they say of it ...
    held: int                 # ... on so many plays that held, and that did not
    gave: int
    wrong: str                # "allowed": it was expected to hold, and failed; "refused": to fail, and held; ""


def judged(rows: dict[int, list[dict[str, Any]]], bodies: dict[int, int], what: str) -> list[Judged]:
    """what: "loads" (his servos: the body he has) or "balance" (every body by its own plays)."""
    a, flat = _shown(rows, bodies)
    says = (core.struct("kl_judged_says") * (len(flat) + 1))()
    core.lib().kl_judged(a, len(flat), engine._on(None) if what == "loads" else None, says)
    return [Judged(boot, r, P.LimitSays(x.says), x.held, x.gave, "allowed" if x.failed_allowed else "refused" if x.held_refused else "")
            for (boot, r), x in zip(flat, says) if x.says >= 0]


def learn(kept: Any, learned: str) -> tuple[str, list[Any], list[str]]:
    """[learning] limits_learn: [limits] from PLAY_SHOWS, and how often the other boots' evidence was wrong of a play."""
    from kilo.logs.learning import Shows

    rows, out = kept.of("PLAY_SHOWS"), []
    ev = tally(rows, kept.bodies)
    for number, what, of, boots in (
            ("limits.load_held", "loads", "plays whose servos held or gave way", [b for r in ev.held + ev.gave for b in r["boots"]]),
            ("limits.plays", "balance", "plays that held or failed", [b for p in ev.plays for b in p["boots"]])):
        j = judged(rows, kept.bodies, what)
        out.append(Shows(number, "limits_learn", sorted(set(boots)), len(j), of, "of them judged wrongly", tally=True, leaves={
            "left_out": round(sum(bool(x.wrong) for x in j) / len(j), 3), **{f"wrong_{w}": sum(x.wrong == w for x in j) for w in ("allowed", "refused")}} if j else {}))
    return with_evidence(learned, ev), out, []


def misjudged(kept: Any) -> list[str]:
    """How far what he may do can be trusted, told after every fetch: how many recorded plays the other boots' evidence was wrong
    of, and which."""
    out = []
    for what, of in (("loads", "his servos"), ("balance", "his balance")):
        j = judged(kept.of("PLAY_SHOWS"), kept.bodies, what)
        wrong = [x for x in j if x.wrong]
        fell, held = ([x for x in wrong if x.wrong == w] for w in ("allowed", "refused"))
        out.append(f"the limits of {of}, each recorded play judged by the other boots of its body: {len(wrong)} of {len(j)} wrong"
                   + (f" ({len(fell)} that failed were expected to hold, {len(held)} that held to fail)" if wrong else ""))
        out += [f"  boot {x.boot}, {x.play['t_us'] / 1e6:.1f} s, {x.play['move']} (body {kept.bodies[x.boot]}): {x.play['outcome']}; "
                f"they expected it to {'hold' if x.wrong == 'allowed' else 'fail'}, on {x.held} held and {x.gave} not" for x in wrong]
    return out


def no_design(kept: Any) -> list[str]:
    """The names of recorded plays that are no move's: none of what they show counts, until move_of knows them."""
    return sorted({r["move"] for plays in kept.of("PLAY_SHOWS").values() for r in plays if r.get("no_design")})


def by_plays(kept: Any) -> list[dict[str, Any]]:
    """Of the recorded plays the other boots expected to hold, by how many held plays that rested on: how many he failed
    in."""
    j = [x for x in judged(kept.of("PLAY_SHOWS"), kept.bodies, "balance") if x.says == P.LimitSays.HELD]
    out = []
    for least, most in ((1, 1), (2, 2), (3, 9), (10, 10**6)):
        of = [x for x in j if least <= x.held <= most]
        out.append({"least": least, "most": most, "plays": len(of), "fell": sum(x.wrong == "allowed" for x in of)})
    return out


# ---- learned.toml ------------------------------------------------------------------------------

def text(ev: Evidence) -> str:
    out = ["[limits]", f"body = {P.BODY}"]
    for name, rows in (("load_held", ev.held), ("load_gave", ev.gave)):
        out.append(f"{name} = [")
        out += [f'  {{ move = "{r["move"]}", group = "{r["group"].name}", plays = {len(r["boots"])}, first_boot = {min(r["boots"])}, '
                f"last_boot = {max(r['boots'])}, past_s = [{', '.join(f'{x:.2f}' for x in r['past_s'])}] }}," for r in rows]
        out.append("]")
    out.append("plays = [")
    out += [f'  {{ move = "{b["move"]}", body = {b["body"]}, design = {b["design"]}, from = "{b["from"]}", held = {b["held"]}, off = {b["off"]}, fell = {b["fell"]}, '
            f"gave = {b['gave']}, off_deg = {b['off_deg']:.1f}, first_boot = {min(b['boots'])}, last_boot = {max(b['boots'])} }}," for b in ev.plays]
    out.append("]")
    return "\n".join(out) + "\n"


def with_evidence(learned: str, ev: Evidence) -> str:
    """learned.toml with its [limits] replaced by this evidence."""
    m = _TABLES.search(learned)
    if m is None:
        raise ValueError("no [limits] with its plays in learned.toml")
    return learned[:m.start()] + text(ev) + learned[m.end():]


# ---- what is expected of each move now -------------------------------------------------------------------

def _asked() -> dict[tuple[str, str], dict[str, Any]]:
    """What each named move asks of him by the predictor, as the engine makes it now, from each posture it is made from."""
    from kilo.tricks.model import CANONICAL
    from kilo.tricks.skills import ENGINE_SKILLS

    def put(t: Any, start: str) -> dict[str, Any]:
        rows = [(f.dur, f.hold, int(f.easing), [-128 if f.angles[j] is None else round(f.angles[j]) for j in CANONICAL]) for f in t.frames]
        return engine.predict(rows, start)

    out = {(name, a): engine.skill(name, a)[1] for name in ENGINE_SKILLS for a in ("stand", "sit", "rest")}
    out["rear_up", "stand"] = put(engine.rear()[0], "stand")
    for name, make in (("wash_face", engine.paw_wash), ("pee", engine.pee), ("stretch", engine.stretch)):
        out.update({(name, a): put(make(base=a)[0], a) for a in ("stand", "sit")})
    for name, to, starts in (("be_standing", "stand", ("sit", "rest")), ("be_sitting", "sit", ("stand", "rest")),
                             ("be_resting", "rest", ("stand", "sit"))):
        out.update({(name, a): put(engine.posture(a, to)[0], a) for a in starts})
    return out


def table() -> list[dict[str, Any]]:
    """Per move and posture it is begun in: what it asks, what the mind expects of it (engine/check.h), its plays."""
    history: dict[str, list[dict[str, Any]]] = {}
    for r in kilo_spec.load()["limits"]["plays"]:
        history.setdefault(r["move"], []).append(r)
    out = []
    for (name, start), q in _asked().items():
        load = engine.limit(q["past_s"])
        bal = engine.balance(name, engine.POSTURE_CODE[start], bool(q["tips"]), q["tip_model"] > 0)
        expects = engine.expected(bal["says"], load["says"], bool(q["tips"]))
        out.append({"move": name, "from": start.upper(), "load_kgcm": round(q["load_kgcm"], 2), "past_s": q["past_s"], "tips": bool(q["tips"]), "tip_model": q["tip_model"], "expects": expects, "balance": bal, "load": load,
                    "plays": history.get(name, [])})
    return out


def rests(kept: Any) -> list[dict[str, Any]]:
    """Per move of ``table``: how it is expected to end, and on what that rests: of his balance and of his servos the plays, their boots, the
    body and the design; ``thin``: on fewer than [loops.evidence] thin_plays."""
    ev = tally(kept.of("PLAY_SHOWS"), kept.bodies)
    out = []
    for r in table():
        bal, load, says = r["balance"], r["load"], P.LimitSays
        design = P.MOVE_DESIGNS.get(r["move"])
        mine = next((p for p in ev.plays if (p["move"], p["body"], p["design"], p["from"]) == (r["move"], P.BODY, design, r["from"])), None)
        # the servos': the rows of that group that held as much, each asked of the mind by itself
        asks = [past if g == load["group"] else [0.0] * len(past) for g, past in enumerate(r["past_s"])]
        as_much = [x for x in ev.held if load["says"] == says.HELD and x["group"] == load["group"]
                   and engine.limit(asks, [(x["group"], 0, len(x["boots"]), x["past_s"])])["held"]]
        expects = r["expects"].name
        out.append({"move": r["move"], "from": r["from"], "expects": expects, "why": _words(r), "body": P.BODY, "design": design,
                    "plays": bal["held"] + bal["gave"] if design else None, "failed": bal["gave"], "boots": sorted(set(mine["boots"])) if mine else [],
                    "servos": load["says"].name, "servos_plays": sum(len(x["boots"]) for x in as_much),
                    "servos_boots": sorted({b for x in as_much for b in x["boots"]}), "servos_moves": sorted({x["move"] for x in as_much}),
                    "thin": bal["thin"] or load["thin"] or expects == "PROBE", "cautions": _cautions(r)})
    return out


def rests_text(rows: list[dict[str, Any]]) -> list[str]:
    from kilo.logs.learning import spans

    out = [f"what is expected of each move, and on what that rests (body {P.BODY}: {P.BODIES[P.BODY]}):",
           f"  {'move, from':<20}{'expected':<9}{'his balance: plays held, failed, in boots':<44}his servos: plays that held as much, in boots, of"]
    for r in rows:
        balance = "not counted (a posture)" if r["plays"] is None else f"none (design {r['design']})" if not r["plays"] else \
            f"{r['plays'] - r['failed']} held, {r['failed']} failed, b {spans(r['boots'])} (design {r['design']})"
        servos = {"NONE": "asks nothing of them", "PROBE": "none: a step past what they held", "UNTRIED": "none: more than a step past what they held"}.get(
            r["servos"], f"{r['servos_plays']}, b {spans(r['servos_boots'])}: {', '.join(r['servos_moves'])}")
        out.append(f"  {_who(r):<20}{r['expects'].lower():<9}{balance:<44}{servos}{'  THIN' if r['thin'] else ''}")
    thin = [_who(r) for r in rows if r["thin"] and r["expects"] != "PROBE"]
    of = {e: [_who(r) for r in rows if r["expects"] == e] for e in ("PROBE", "FAILS")}
    return out + [f"expected on fewer than {P.LOOP_EVIDENCE_THIN_PLAYS} plays (balance or servos): {', '.join(thin) or 'none'}",
                  f"nothing recorded says (never played on this body, or never asked as much of his servos): {', '.join(of['PROBE']) or 'none'}",
                  f"expected to fail, and played all the same: {', '.join(of['FAILS']) or 'none'}"]


def _who(r: dict[str, Any]) -> str:
    return f"{r['move']}, {r['from'].lower()}"


def _words(r: dict[str, Any]) -> str:
    says = P.LimitSays
    bal, load = r["balance"], r["load"]
    if bal["says"] == says.FAILS:
        return f"to fail: he fell or had to be stopped in {bal['gave']} of {bal['gave'] + bal['held']}"
    if r["expects"] == P.MoveExpects.FAILS and load["says"] != says.FAILS:
        return "to fail: the model has him go over, and no play says otherwise"
    asks = f"{load['group'].name.lower().replace('_', ' ')} past {load['kgcm']:.1f} for {load['asks_s']:.2f} s"
    if load["says"] == says.FAILS:
        return f"to fail: his legs gave way before ({asks})"
    if load["says"] in (says.PROBE, says.UNTRIED):
        return f"probe: {'a step' if load['says'] == says.PROBE else 'more than a step'} past what he has shown ({asks})"
    return "probe: not played yet from there on this body" if bal["says"] == says.PROBE else "to hold"


def _cautions(r: dict[str, Any]) -> list[str]:
    """What makes little of what is said of a move: few plays, and what another body or design showed of it."""
    bal, load = r["balance"], r["load"]
    out = []
    if bal["thin"]:
        out.append(f"his balance in it rests on {bal['held'] + bal['gave']} play{'' if bal['held'] + bal['gave'] == 1 else 's'} of this body")
    if load["thin"]:
        out.append(f"that his servos carry it, on {load['held'] + load['gave']}")
    fell = [f"{h['fell']} of {h['held'] + h['off'] + h['fell']} from {h['from'].lower()} as body {h['body']} design {h['design']}" for h in r["plays"]
            if h["fell"] and h["fell"] >= h["held"] and (h["body"], h["design"], h["from"]) != (P.BODY, P.MOVE_DESIGNS.get(r["move"]), r["from"])]
    if fell and bal["says"] in (P.LimitSays.HELD, P.LimitSays.PROBE, P.LimitSays.NONE):
        out.append(f"he fell in it before, {', '.join(fell)}: no part of what is said of it")
    return out


def main(args: Any) -> int:
    from kilo.log import DEFAULT_DIR
    from kilo.logs import learning

    kept = learning.Kept.read((Path(DEFAULT_DIR) / learning.KEPT).read_text())
    rows, on = table(), rests(kept)
    if args.json:
        print(json.dumps({"moves": rows, "rests": on, "by_plays": by_plays(kept), "wrongly": [
            {**vars(j), "says": j.says.name, "of": what} for what in ("loads", "balance") for j in judged(kept.of("PLAY_SHOWS"), kept.bodies, what) if j.wrong]}, indent=1))
        return 0
    print("\n".join(rests_text(on)) + "\n")
    print(f"body {P.BODY}: {P.BODIES[P.BODY]}\n(plays: held/off balance/fell; no credit from another body, design or posture)")
    for r in rows:
        now, before = [], []
        for h in r["plays"]:
            here = (h["body"], h["design"], h["from"]) == (P.BODY, P.MOVE_DESIGNS[r["move"]], r["from"])
            text = f"{h['held']}/{h['off']}/{h['fell']}" + (f", up to {h['off_deg']:g} deg off the model" if h["off_deg"] else "") + ("" if not h["gave"] else f", legs gave way {h['gave']}")
            now.append(text) if here else before.append(f"{h['from'].lower()}, body {h['body']} design {h['design']}: {text}")
        print(f"{_who(r):20s} {r['load_kgcm']:5.2f} kg cm  {_words(r)}; now {now[0] if now else 'none' if r['move'] in P.MOVE_DESIGNS else 'not counted'}"
              + (f"; before: {'; '.join(before)}" if before else ""))
        for c in _cautions(r):
            print(f"{'':20s} THIN: {c}")
    print("\n" + "\n".join(misjudged(kept)))
    if lost := no_design(kept):
        print("no move's name, so nothing is held against it (kernel/mind/tricks/model.h move_of): " + ", ".join(lost))
    print("what an expectation to hold was worth, by the held plays it rested on: " + "; ".join(
        f"{x['least']}{'' if x['least'] == x['most'] else ' or more' if x['most'] > 1000 else ' to ' + str(x['most'])}: he failed in {x['fell']} of {x['plays']}" for x in by_plays(kept)))
    return 0
