"""A whole boot's check in one command: every move against the model, every key, the link and the loop.

After every floor run, every move in the recording is checked against the model, not only the ones in
question: a tipped trick that nobody was looking at would otherwise go unnoticed.

    python -m kilo.logs boot rec-card-bNN.krec [--card-log kilo-card-bNN.log] [--json]

What it prints, from the boot's flight recording (--card-log: the log saved with it):

1. the run card (kilo.logs.card): the falls, what the watch stopped, the near misses, what was refused, the
   data's health, the surprises, on one screen; then the warnings in the mind's log, what the mind did of itself
   (its wishes for a posture, the get-up's tries, the distance guard, the signals and sounds), what he perceived,
   what was asked of the board against what it answered (kilo.logs.board), and the pack
   (kilo.logs.lowpack): the lowest true voltage (the board's filter undone) and what played then, every failure
   sign on a low pack (the board's trips and restarts, the Pi's under-voltage flag and restarts, a servo giving
   way) with its voltages, the move and its frame, and how the boot ended (at rest or mid-move, the last
   voltages and move);
2. keys: every key press (repeats counted, not listed) and what the mind did with it; a press that was
   ignored, refused or at its end is marked;
3. moves: every trick and posture move (kilo.logs.watch: the mind's own prediction per key) and every walk
   (the gait's predicted attitude), each with measured - model nose up and roll as the watch's readings have them
   (the largest and the rms), how it ended and why, the board's JOINT_TRAVEL, POSE_UNDERRUN and
   `limited` ticks during it, its largest balance correction; and SET_POSTUREs outside them (the body's own
   posture moves, which the model does not predict);
4. the table: move | times played | worst |measured - model| nose up / roll | verdict | note;
5. what the boot teaches the model (kilo.logs.learn, one table each): each play's predicted peak servo load
   against the pack's voltage and whether it held or sagged; the least margin the model gave each play and
   how it ended; the rested voltage against the time in each power state; the board's balance correction
   and measured - reference per held pose; each straight trot's rock against the model's pendulum.
   ``kilo log learn`` reads the same over every recording and fits
   them when there are enough;
6. what this run says about the model (kilo.logs.errors), at most a screen: the residuals (measured - model)
   that are surprises against the earlier boots of the same family in the recordings folder (the file's own
   when it has an index.json, else data/), each with the model numbers it bears on, and the areas whose score
   moved out of the earlier boots' range. ``python -m kilo.logs errors --boot N`` lists every residual.

Verdicts: "matches" (every reading within `[loops.card]` match_deg of the model), "off but inside band" (more, but never
OFF BALANCE: the watch's rule, kilo.logs.watch), "OFF BALANCE". How each play ended
(DONE / STOPPED and why) is its own column. The walks' prediction is the gait's level body: their "nose up"
error includes the tilt sensor's own offset (about 2 degrees, `[model.correction]`), given as the offset.
"""

from __future__ import annotations

import json
from collections import Counter, OrderedDict
from pathlib import Path
from typing import Any

from kilo.logs import board, card, errors, events, flight, learn, lowpack, walkrec, watch
from kilo.core.recording import joint_travel
from kilo.protocol import kilo_protocol as P

def _deg(a16: int) -> float:
    return a16 / 16


def _span_events(s: flight.Stream, lo: int, hi: int) -> dict[str, Any]:
    """The board's events, `limited` ticks and largest correction between lo and hi (mind time, us)."""
    travel, underruns, refused = [], 0, 0
    for f in s.frames:
        if f.direction != "rx" or not (lo <= f.t_us <= hi) or not isinstance(f.msg, P.Event):
            continue
        c = f.msg.code
        if c == P.EventCode.JOINT_TRAVEL:
            j, cut = joint_travel(f.msg.arg)
            travel.append((j, cut))
        elif c == P.EventCode.POSE_UNDERRUN:
            underruns += 1
        elif c == P.EventCode.GOAL_REFUSED:
            refused += 1
    limited = 0
    corr = 0.0
    for t, m in s.telemetry():
        if lo <= t <= hi:
            limited += 1 if m.limited else 0
            corr = max(corr, abs(_deg(m.corr_pitch)), abs(_deg(m.corr_roll)))
    big: dict[int, float] = {}
    for j, cut in travel:
        if j not in big or abs(cut) > abs(big[j]):
            big[j] = cut
    return {"joint_travel": len(travel), "travel_worst": big, "underruns": underruns, "refused": refused,
            "limited_ticks": limited, "corr_max_deg": round(corr, 2)}


def _why_stopped(s: flight.Stream, end_us: int, why: str) -> str:
    """What cut a play short: the mind's own reason, else the key, the behaviour's switch or the move that
    came in the second before its end."""
    if why:
        return why
    cause = []
    for f in s.frames:
        if end_us - 1_000_000 <= f.t_us <= end_us + 30_000 and f.direction == "rx" and isinstance(f.msg, P.Event) \
                and f.msg.code == P.EventCode.IR_KEY:
            cause.append((f.t_us, f"a key (0x{f.msg.arg & 0xFF:02X})"))
    for c in events.choices(s):
        if end_us - 1_000_000 <= c.t_us <= end_us + 30_000 and c.reason in ("switch", "urgent"):
            cause.append((c.t_us, f"the behaviour switched: {c.chosen} ({c.reason})"))
    return max(cause)[1] if cause else "?"


def trick_moves(s: flight.Stream, judged: list[tuple[watch.Play, dict[str, Any]]], stops: set[int]) -> list[dict[str, Any]]:
    """stops: the plays the watch stopped (watch.stopped, the run card's)."""
    out = []
    for p, j in judged:
        hi = p.end_us if p.end_us is not None else p.t_us + 10_000_000
        row: dict[str, Any] = {"kind": "trick", "move": p.name, "t_s": round(s.uptime_s(p.t_us), 2),
                               "ended": p.reason, "off_balance": p.t_us in stops, "would_stop": bool(j.get("off_balance")),
                               "source": j.get("source", "")}
        ax = j.get("axes")
        if ax:
            row["nose_up"] = ax["nose_up"]
            row["roll"] = ax["roll"]
        elif j.get("worst") is not None and not isinstance(j.get("worst"), dict):
            row["roll"] = {"worst": j["worst"], "at_s": j.get("worst_at_s"), "rms": None}
        e = p.event
        if p.reason != "DONE":
            replaced = e is not None and e.stop_cause == "REPLACED"
            row["why"] = "replaced by a key" if replaced and not e.why else _why_stopped(s, hi, e.why if e is not None else "")
        if e is not None and e.elapsed_ms is not None and e.expected_ticks is not None:
            row["elapsed_ms"], row["expected_ms"] = e.elapsed_ms, e.expected_ticks * P.TICK_MS
        row.update(_span_events(s, p.t_us, hi + 100_000))
        out.append(row)
    return out


def walk_moves(s: flight.Stream) -> list[dict[str, Any]]:
    out = []
    seen = events.watch(s, P.WatchMove.WALK)
    for r in s.runs:
        if r.kind != "walk" or r.begin_us is None:
            continue
        end_us = r.end_us or s.t_last_us or r.begin_us
        goals = [g for g in s.records("WALK_GOAL", r.id) if g["step"] != P.WalkGoalStep.QUEUED]
        if not goals:
            continue
        mine = [w for w in seen if r.begin_us <= w.t_us <= end_us]
        said, _ = events.tally(mine)
        end = next(iter(s.records("WALK_END", r.id)), {})
        hd = next(iter(s.records("WALK_HEADING", r.id)), None)
        turned, known = s.rec.turned(r.id)
        row = {"kind": "walk", "move": f"{goals[0]['gait']} {' then '.join(dict.fromkeys(map(walkrec.way, goals)))}", "walk": r.id,
               "t_s": round(s.uptime_s(r.begin_us), 2), "ended": end.get("reason") or "?", "off_balance": False,
               "seconds": round((end_us - r.begin_us) / 1e6, 1), "holds": end.get("holds"), "catches": end.get("catches"),
               "walk_underruns": end.get("underruns"),
               "turned_deg": round(turned, 1), "turned_raw": not known}
        if said["readings"]:
            for a, ax in ((1, "nose_up"), (0, "roll")):
                row[ax] = {"worst": round(said["worst"][a], 2), "rms": round(said["rms"][a], 2), "offset": round(said["mean"][a], 2),
                           "rms_less_offset": round(said["rms_less_mean"][a], 2),
                           "predicted": any(w.predicted[a] for w in mine)}
        if hd is not None:
            row["heading"] = {k: hd[k] for k in ("turning", "settled", "settled_rate", "plan_rate", "own_rate", "trim", "at_bound")}
        row.update(_span_events(s, r.begin_us, end_us))
        out.append(row)
    return out


def posture_moves(s: flight.Stream) -> list[dict[str, Any]]:
    """The board's own moves (the core library's body_moves), which the model does not predict."""
    return [{"kind": "posture", "move": f"posture {P.Posture(m['posture']).name} (the body's own)",
             "t_s": round(s.uptime_s(m["t_us"]), 2), "ended": "-", "off_balance": False,
             "from": {"nose_up": round(m["from_nose_up"], 1), "roll": round(m["from_roll"], 1)},
             "to": {"nose_up": round(m["to_nose_up"], 1), "roll": round(m["to_roll"], 1)},
             "transition_ticks": m["transition_ticks"], **_span_events(s, m["t_us"], m["until_us"])}
            for m in s.rec.body_moves()]


def keys(s: flight.Stream) -> dict[str, Any]:
    presses, repeats = [], Counter()
    for k in events.keys(s):
        if k.repeat:
            repeats[k.grid] += 1
            continue
        if k.outcome == "ACCEPTED":
            continue  # (its outcome follows)
        did = k.detail or k.outcome.lower().replace("_", " ")
        flag = {"IGNORED": "IGNORED", "REFUSED": "REFUSED", "REPLACED": "replaced"}.get(k.outcome, "")
        if not flag and "already" in did.lower():
            flag = "at its end"
        presses.append({"t_s": round(s.uptime_s(k.t_us), 2), "key": k.grid, "what": k.label, "did": did, "flag": flag,
                        "reason": k.reason})
    return {"presses": presses, "repeats": dict(repeats)}


def warnings(s: flight.Stream) -> dict[str, int]:
    """The warnings and errors in the mind's log, how often each came (their numbers left out)."""
    def shape(t: str) -> str:
        return "".join("N" if c.isdigit() else c for c in t).replace("NN", "N")

    return dict(Counter(shape(g.text) for g in s.logs if g.level >= 2))


# What the mind did of itself: the records account() gathers, each as it was recorded, its enums by name.
ACCOUNT = {"INTENT": {"event": P.IntentEvent, "goal": P.EstimateState, "state": P.EstimateState},
           "INTENT_STEP": {"state": P.EstimateState, "to": P.EstimateState},
           "WAY_TIPS": {"state": P.EstimateState, "to": P.EstimateState, "shift": P.ComShift},
           "GET_UP": {}, "TRAVEL": {}, "TOO_FAST": {},
           "GUARD": {"event": P.GuardEvent, "zone": P.GuardZone, "action": P.GuardAction},
           "TRICK_CHOICE": {"event": P.TrickChoice}, "PERCEPT": {"percept": P.Percept, "direction": P.TiltDirection},
           "OWN_MOVE": {}, "SIGNAL": {}, "SOUND": {}, "RESTART": {"by": P.RestartBy}}


def account(s: flight.Stream) -> dict[str, list[dict[str, Any]]]:
    """What the mind did of itself and what he perceived, by the kind of record that says so."""
    def named(r: dict[str, Any], enums: dict[str, Any]) -> dict[str, Any]:
        return {"t_s": round(s.uptime_s(r["t_us"]), 2), **{k: v for k, v in r.items() if k != "t_us"},
                **{k: e(r[k]).name for k, e in enums.items()}}

    return {kind: rows for kind, enums in ACCOUNT.items() if (rows := [named(r, enums) for r in s.records(kind)])}


def account_lines(a: dict[str, list[dict[str, Any]]]) -> list[str]:
    """account() in words, a line for each kind of thing: how often, and each time it did not come off."""
    def low(name: str) -> str:
        return name.lower().replace("_", " ")

    def at(r: dict[str, Any]) -> str:
        return f"{r['t_s']:.1f} s"

    def tally(names: Any) -> str:
        return ", ".join(f"{n} x{k}" for n, k in Counter(names).most_common())

    def of(kind: str) -> list[dict[str, Any]]:
        return a.get(kind, [])

    L = []
    ends = [r for r in of("INTENT") if r["event"] != "ASKED"]
    if ends:
        L.append("postures he went to: " + tally(f"{low(r['goal'])} {low(r['event'])}" for r in ends))
        L += [f"  {at(r)} to {low(r['goal'])}: gave up as {low(r['state'])} after {r['steps']} steps: {r['why']}"
              for r in ends if r["event"] == "GAVE_UP"]
    L += [f"  {at(r)} step {r['step']} ({r['move'] or 'the board'}) ended {low(r['state'])}, meant {low(r['to'])}"
          for r in of("INTENT_STEP") if r["ended"] and r["state"] != r["to"]]
    L += [f"  {at(r)} {low(r['state'])} to {low(r['to'])}: {r['tried']} ways set aside, the best tips him onto his {r['point']} in "
          f"frame {r['frame']}" + ("" if r["shift"] == "NONE" else f" with his weight {r['off']:g} mm {low(r['shift'])}")
          + ("; none is left" if r["none"] else "") for r in of("WAY_TIPS")]
    for r in of("GET_UP"):
        side = "left" if r["left"] else "right"
        L.append(f"get-up {at(r)} try {r['try_n']} over his {side} side: " + (("up" if r["up"] else "not up") if r["judged"] else
                 f"{r['start']} deg to go, {r['best']} at best; still {r['still']}, catch {r['catch']} +{r['catch_wait']} ms"))
    L += [f"joint past its travel {at(r)} {r['move']} frame {r['frame']}: joint {r['joint']} asked {r['asked']} deg, reaches "
          f"{r['reached']:g}" for r in of("TRAVEL")]
    if fast := of("TOO_FAST"):
        L.append(f"faster than the balance follows ({fast[0]['follows']} deg/s): " + tally(
            f"{r['trick']} frame {r['frame']} {'roll' if r['roll_axis'] else 'nose down'} {r['rate']:+d}" for r in fast))
    guard = of("GUARD")
    if guard:
        zones = tally(low(r["zone"]) for r in guard if r["event"] == "ZONE")
        L.append("distance guard: " + (f"into {zones}" if zones else "no zone entered"))
        L += [f"  {at(r)} {low(r['action'])} at {r['range']} mm"
              + "".join(f", {k} {r[k]}" for k in ("why", "gait") if r[k]) for r in guard
              if r["event"] == "ACTED" or (r["event"] == "DECIDED" and r["action"] != "WATCH")]
        L += [f"  {at(r)} switched {'on' if r['on'] else 'off'}" for r in guard if r["event"] == "SWITCHED"]
    if of("PERCEPT"):
        L.append("he perceived: " + tally(" ".join(x for x in (low(r["percept"]), low(r["direction"]).replace("none", "")) if x)
                                          for r in of("PERCEPT")))
        L += [f"  {at(r)} {low(r['percept'])}" for r in of("PERCEPT") if r["percept"] in ("PICKED_UP", "PUT_DOWN", "STARTLE")]
    if of("OWN_MOVE"):
        L.append(f"touch not judged for his own moves: {len(of('OWN_MOVE'))} times, "
                 f"{sum(r['for_ms'] for r in of('OWN_MOVE')) / 1000:.0f} s asked for in all")
    if of("TRICK_CHOICE"):
        L.append("random tricks: " + tally(f"{r['trick']} {low(r['event'])}" + (f" ({r['why']})" if r["why"] else "")
                                           for r in of("TRICK_CHOICE")))
    if of("SIGNAL"):
        L.append("eye signals: " + tally(r["name"] for r in of("SIGNAL")))
    if of("SOUND"):
        L.append("sounds: " + tally(r["name"] or r["asked"] for r in of("SOUND")))
    return L + [f"restart {at(r)} asked by {low(r['by'])}{', at rest first' if r['rest'] else ''}" for r in of("RESTART")]


def verdict(rows: list[dict[str, Any]]) -> str:
    if any(r.get("off_balance") for r in rows):
        return "OFF BALANCE"
    w = worst(rows)
    if w is None:
        return "not modelled"
    return "matches" if max(w) <= P.LOOP_CARD_MATCH_DEG else "off but inside band"


def worst(rows: list[dict[str, Any]]) -> tuple[float, float] | None:
    """The largest |measured - model| over the plays: (nose up, roll), deg."""
    n = [abs(r["nose_up"]["worst"]) for r in rows if (r.get("nose_up") or {}).get("worst") is not None]
    ro = [abs(r["roll"]["worst"]) for r in rows if (r.get("roll") or {}).get("worst") is not None]
    if not n and not ro:
        return None
    return (max(n) if n else 0.0, max(ro) if ro else 0.0)


def check(s: flight.Stream, history: Path | None = None) -> dict[str, Any]:
    """The whole boot's check. ``history``: a recordings folder with its index.json, whose earlier boots say
    what this boot's errors against the model were expected to be (kilo.logs.errors); None: no expectation."""
    judged = [(p, watch.judged(p)) for p in watch.plays(s)]
    crd = card.of_stream(s)
    tr = trick_moves(s, judged, watch.stopped(crd))
    wk = walk_moves(s)
    moves = sorted(tr + wk + posture_moves(s), key=lambda r: r["t_s"])
    readings = learn.read_stream(s, judged=judged)
    lessons = learn.report(readings)
    pk = lowpack.of_stream(s)
    return {"card": crd, "warnings": warnings(s), "account": account(s), "board": board.of_stream(s), "pack": None if pk is None else pk.to_dict(), "keys": keys(s), "moves": moves,
            "table": table(moves), "learn": lessons, "errors": errors.boot_section(s, judged, readings, history)}


def table(moves: list[dict[str, Any]]) -> list[dict[str, Any]]:
    groups: "OrderedDict[str, list[dict[str, Any]]]" = OrderedDict()
    for r in moves:
        groups.setdefault(r["move"], []).append(r)
    out = []
    for name, rows in groups.items():
        ended = Counter(r["ended"] for r in rows)
        whys = sorted({r["why"] for r in rows if r.get("why")})
        note = []
        travel: dict[int, float] = {}
        for r in rows:
            for j, c in (r.get("travel_worst") or {}).items():
                if j not in travel or abs(c) > abs(travel[j]):
                    travel[j] = c
        if travel:
            note.append("travel cut " + ", ".join(f"j{j} {c:+.1f}" for j, c in sorted(travel.items())))
        lim = sum(r.get("limited_ticks", 0) for r in rows)
        if lim:
            note.append(f"limited {lim} ticks")
        corr = max(r.get("corr_max_deg", 0) for r in rows)
        if corr >= 3:
            note.append(f"balance correction up to {corr:.1f}")
        if rows[0]["kind"] == "walk":
            off = [r["nose_up"]["offset"] for r in rows if "nose_up" in r]
            if off:
                note.append(f"nose-up offset {sum(off) / len(off):+.1f}")
            note.append("turned " + ", ".join(f"{r['turned_deg']:+.0f}" for r in rows) + " deg")
        if rows[0]["kind"] == "posture":
            note.append("; ".join(f"{r['from']['nose_up']:+.0f}->{r['to']['nose_up']:+.0f} nose up" for r in rows))
        late = [r for r in rows if r.get("elapsed_ms") and r.get("expected_ms") and r["ended"] == "DONE"
                and abs(r["elapsed_ms"] - r["expected_ms"]) > 60]
        if late:
            note.append("off schedule: " + ", ".join(f"{r['elapsed_ms']}/{r['expected_ms']} ms" for r in late))
        w = worst(rows)
        out.append({"move": name, "plays": len(rows), "worst_nose_up": None if w is None else round(w[0], 1),
                    "worst_roll": None if w is None else round(w[1], 1), "verdict": verdict(rows),
                    "ended": ", ".join(f"{n} {k}" for k, n in ended.items()) + (f" ({'; '.join(whys)})" if whys else ""),
                    "note": "; ".join(note)})
    return out


def format_check(c: dict[str, Any], path: str = "") -> str:
    L = [f"{path}: the boot checked, every move against the model (kilo.logs.boot)", "", card.text(c["card"]), "",
         f"warnings in the mind's log: {sum(c['warnings'].values()) or 'none'}"]
    for w, n in sorted(c["warnings"].items(), key=lambda x: -x[1]):
        L.append(f"  x{n}: {w[:110]}")
    if c["account"]:
        L += ["", "what the mind did of itself, and what he perceived"] + [f"  {x}" for x in account_lines(c["account"])]
    L += ["", "the board: what was asked of it, and what it answered (kilo.logs.board)"]
    L += [f"  {x}" for x in board.lines(c["board"])]
    if c.get("pack"):
        L += ["", "the pack (true = the board's filter undone; every failure sign; how the boot ended: kilo.logs.lowpack)"]
        L += lowpack.format_boot(lowpack.from_dict(c["pack"]))[1:]
    k = c["keys"]
    L += ["", f"keys ({len(k['presses'])} presses, repeats ignored: "
              f"{', '.join(f'{a} {n}' for a, n in sorted(k['repeats'].items())) or 'none'})"]
    for p in k["presses"]:
        L.append(f"  {p['t_s']:8.2f}s {p['key']} {p['what']:12s} {p['did'][:90]}" + (f"   <-- {p['flag']}" if p["flag"] else ""))
    if any(p["key"] == "C5" for p in k["presses"]):
        L.append("  C5 pressed: if the self-measurement ran, fit it (kilo model fit)")
    L += ["", "moves (measured - model, deg: largest signed at +s, rms)"]
    for r in c["moves"]:
        line = f"  {r['t_s']:8.2f}s {r['move'][:30]:30s} {r['ended']:8s}"
        for ax in ("nose_up", "roll"):
            a = r.get(ax)
            if a and a.get("worst") is not None:
                at = f" at {a['at_s']:+.2f}" if a.get("at_s") is not None else ""
                rms = f" rms {a['rms']:.2f}" if a.get("rms") is not None else ""
                line += f" {ax} {a['worst']:+.1f}{at}{rms}{'' if a.get('predicted', True) else ' (not predicted)'};"
        if r["kind"] == "posture":
            line += (f" from nose up {r['from']['nose_up']:+.1f} roll {r['from']['roll']:+.1f} to "
                     f"{r['to']['nose_up']:+.1f} / {r['to']['roll']:+.1f} in {r['transition_ticks']} ticks (no model)")
        if r["kind"] == "walk":
            line += (f" turned {r['turned_deg']:+.0f} deg{' (raw gyro)' if r.get('turned_raw') else ''}; "
                     f"holds {r['holds']} catches {r['catches']};")
            hd = r.get("heading") or {}
            if hd.get("settled"):
                line += (f" held at {hd['settled_rate']:g} deg/s (plan {hd['plan_rate']:g}), own {hd['own_rate']:g}"
                         + (", AT ITS BOUND" if hd["at_bound"] else "") + ";")
        if r.get("why"):
            line += f" stopped: {r['why']};"
        ev = []
        if r.get("joint_travel"):
            ev.append("JOINT_TRAVEL " + ", ".join(f"j{j} {cut:+.2f}" for j, cut in sorted(r["travel_worst"].items())))
        if r.get("underruns"):
            ev.append(f"POSE_UNDERRUN {r['underruns']}")
        if r.get("limited_ticks"):
            ev.append(f"limited {r['limited_ticks']} ticks")
        if r.get("refused"):
            ev.append(f"GOAL_REFUSED {r['refused']}")
        if r.get("corr_max_deg"):
            ev.append(f"corr max {r['corr_max_deg']:.1f}")
        if ev:
            line += " " + ", ".join(ev)
        if r.get("off_balance"):
            line += "   <<<<<<<<<< OFF BALANCE"
        elif r.get("would_stop"):
            line += "   (today's watch would stop it)"
        L.append(line)
    L += ["", "| move | times played | worst nose up / roll off the model (deg) | verdict | ended | note |",
          "|---|---|---|---|---|---|"]
    for t in c["table"]:
        w = "-" if t["worst_nose_up"] is None else f"{t['worst_nose_up']:.1f} / {t['worst_roll']:.1f}"
        L.append(f"| {t['move']} | {t['plays']} | {w} | {t['verdict']} | {t['ended']} | {t['note']} |")
    if c.get("learn"):
        L += ["", "what this boot teaches the model (kilo.logs.learn; `kilo log learn` over every recording fits it)",
              learn.format_report(c["learn"])]
    if c.get("errors"):
        L += ["", errors.format_section(c["errors"])]
    return "\n".join(L)


def history_of(path: str) -> Path | None:
    """The recordings folder whose earlier boots a boot is held against: the recording's own when it has an
    index, else the repository's data/."""
    from kilo.log import DEFAULT_DIR

    for d in (Path(path).resolve().parent, Path(DEFAULT_DIR)):
        if (d / "index.json").exists():
            return d
    return None


def main(args) -> int:
    import sys

    try:
        s = flight.load_boot(args.file, args.card_log)
    except (OSError, ValueError) as e:
        print(f"cannot read {args.file}: {e}", file=sys.stderr)
        return 1
    c = check(s, history_of(args.file))
    if args.json:
        print(json.dumps(c, indent=1, default=str))
    else:
        print(format_check(c, args.file))
    return 0
