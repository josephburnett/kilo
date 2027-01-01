"""The run card: what mattered in one boot, on one screen, worst first.

    python -m kilo.logs card FILE.krec ... [--json]

Every fetch prints it for each new boot (`kilo card PATH --fetch`, `kilo fetch --host`). The numbers are the
kernel library's (kernel/host/core/run_card.cpp says how each is judged); this lays them out: at most LINES lines of
WIDTH columns, always the same sections in the same order, each a count over the whole boot with the time of each
instance (seconds of the mind's uptime, as its log counts), and a count of zero said with what it was looked for in.
When a boot has more to say than fits, a section lists its worst and gives the others' times; then the zero counts are
named without what they were looked for in; the surprises' rows go;
the falls are cut last of all.

A boot fetched while Kilo was in it is partial: the card says up to when, and every "none" is of it so far.
A boot with blocks missing says so at its top and beside every "none": nothing is known of what was in them.

The observations: which files of data/observations/ say in their head that they are about the boot, beside how many
falls the recording has. What the words mean is for whoever reads them: the card decides nothing from prose.
"""

from __future__ import annotations

import json
import math
import re
import sys
import textwrap
from pathlib import Path
from typing import Any, Iterable

from kilo.core import recording
from kilo.logs import flight
from kilo.logs.learn import JOINT
from kilo.protocol import kilo_protocol as P

LINES, WIDTH = 40, 110
LAY = {"ON_LEFT_SIDE": "on his left side", "ON_RIGHT_SIDE": "on his right side", "ON_BACK": "on his back", "ON_END": "on end"}
# EVENT FELL's arg (protocol/wire.toml enum event): + roll is his right side up
WAY = {1: "to his left", -1: "to his right", 2: "forward", -2: "backward"}
NO_JOLTS = "; hard landings not known"  # (its accelerometer is not in it every tick)


def _joint(j: int) -> str:
    """'rb shoulder' as 'right hind shoulder'; the servos when the play does not say which."""
    if not 0 <= j < len(JOINT):
        return "servos"
    side, _, part = JOINT[j].partition(" ")
    leg = {"lf": "left front", "rf": "right front", "lb": "left hind", "rb": "right hind"}.get(side, side)
    return f"{leg} {part}".strip()


def _s(us: int) -> str:
    return f"{us / 1e6:.2f} s"


def _there(us: int) -> bool:
    return us != recording.NO_TIME


def of_stream(s: flight.Stream) -> dict[str, Any]:
    c = recording.card(s.rec, s.mind_t0_ms * 1000)
    c["boot"] = c["boot"] or s.meta.get("boot") or 0
    c["log_clock"] = s.log_clock
    c["partial_to_s"] = s.partial_to_s
    files = observation_files()
    c["observations"], c["observation_files"] = observations(c, files), len(files)
    return c


# ---- the observations --------------------------------------------------------------------------------

def observation_files() -> list[Path]:
    from kilo.log import DEFAULT_DIR

    return sorted((Path(DEFAULT_DIR) / "observations").glob("*.md"))


def observations(c: dict[str, Any], files: list[Path]) -> list[dict[str, Any]]:
    """Each file whose head says it is about the boot, with its "play:" line as it is written."""
    from kilo.logs import index

    heads = [index.observation(p.parent, p.name, 0) for p in files]
    return [{"file": h["file"], "play": h["play"]} for h in heads if h["boot"] == c["boot"]]


# ---- the screen -----------------------------------------------------------------------------------------

def _hard(f: dict[str, Any]) -> str:
    nose, roll = f["turn_nose_down"], f["turn_roll"]
    way = ("on his face" if nose > 0 else "on his tail") if abs(nose) >= abs(roll) else "to his left" if roll > 0 else "to his right"
    return f"hard {way}, {math.hypot(nose, roll):.0f} deg/s, {f['jolt_g']:.1f} g"


def _fall(f: dict[str, Any], fells: list[dict[str, Any]]) -> str:
    way = WAY.get(f["axis"], "") if f["fells"] else ""
    doing = f["move"] or "no move under way"
    if f["move"]:
        doing += f" {(f['t_us'] - f['move_us']) / 1e6:+.1f} s" + (f", frame {f['frame']}" if f["frame"] >= 0 else "")
    if _there(f["stop_us"]):
        doing += ", stopped by the watch"
    lay = LAY.get(f["lay"], "")
    if f["hard"]:
        if not (f["fells"] or f["mind"]):
            return f"{doing.replace('stopped by the watch', 'stopped')}; {_hard(f)}; did not go over"
        hard = _hard(f)
        way = hard if way and way in hard else f"{hard}, then over {way}".strip()
    if not _there(f["up_us"]):
        end = "not up again in the recording" + (f" ({f['tries']} tries)" if f["tries"] else "")
    else:
        how = {"NO MOVE": "without a move of his own", "HIMSELF": "by himself", "": "by"}.get(
            f["up_by"], f"asked by {f['up_by'].lower()}")
        turn = f" over his {'left' if f['over_left'] else 'right'} side, try {f['tries']}" if f["tries"] else ""
        end = f"up {(f['up_us'] - f['t_us']) / 1e6:.1f} s later {how}{turn}" + (f" ({f['up_as'].lower()})" if f["up_as"] else "")
    again = fells[1:]  # (the first is this fall)
    if again:  # the reflex tripping again before he was up
        end += f"; one tumble, FELL {f['fells']} times: also " + ", ".join(
            f"{_s(x['t_us'])} {WAY.get(x['axis'], '')}".strip() for x in again)
    who = "" if f["fells"] or f["hard"] else "lying, the board felt no fall; "
    return f"{who}{doing}; {', '.join(x for x in (way, lay) if x) or '-'}; {end}"


def _off(o: dict[str, Any]) -> str:
    axis = "roll" if o["roll_axis"] else "nose up"
    t = f"{o['move']} {(o['t_us'] - o['move_us']) / 1e6:+.2f} s" + (f" frame {o['frame']}" if o["frame"] >= 0 else "")
    if o["off_deg"]:
        t += f": {axis} {o['off_deg']:+.1f} deg off ({o['measured_deg']:.1f}, model {o['model_deg']:.1f})"
    if o["ahead_deg"]:
        t += f", {o['ahead_deg']:+.1f} " + ("past the move's way" if o["rule"] == "LOSING" else "coming")
    if o["room_deg"]:
        t += f", {'band' if o['rule'] in ('LOSING', 'GET_UP_BAND', 'NOT_UP') else 'room'} {o['room_deg']:.1f}"
    if o["grown_room_deg"]:
        t += f", {o['grown_deg']:+.1f} more while the board acted (allowed {o['grown_room_deg']:.1f})"
    if o["room_deg"]:
        t += f": {o['share']:.0%}" + (f" of {o['rule']}" if o["rule"] else "") + (" by today's watch" if o["todays"] else "")
    if o["count"]:
        what = ("catch", "catches") if o["walk"] else ("reading", "readings")
        t += f"; {o['count']} {what[o['count'] != 1]}"
    return t + (" (the board takes it)" if o["board_takes"] else "")


def _stop(o: dict[str, Any]) -> str:
    t = _off(o) if o["room_deg"] else _off(o) + (f"; {o['why']}" if o["why"] else "")
    return t + (f"; {o['down_deg']:.1f} off at most on the way down" if o["down_deg"] else "")


def _times(us: list[int]) -> str:
    return ", ".join(dict.fromkeys(f"{t / 1e6:.1f}" for t in us))


class _Section:
    def __init__(self, title: str, count: str, rows: list[tuple[int, str]], least: int = 1) -> None:
        self.title, self.count, self.rows, self.least = title, count, rows, least
        self.shown = len(rows)
        self.times = [[t] for t, _ in rows]  # every moment a row stands for: told also when the row is not

    def lines(self) -> list[str]:
        out = [_cut(f"{self.title:<13}{self.count}")]
        for t, text in self.rows[:self.shown]:
            at = f"  {_s(t):>10}  " if _there(t) else "  "
            out += textwrap.wrap(at + text, WIDTH, subsequent_indent=" " * (len(at) + 2), break_on_hyphens=False)
        rest = self.rows[self.shown:]
        if rest and not any(_there(t) for t, _ in rest):
            out.append(_cut("  also " + "; ".join(text.split(" of ")[0] for _, text in rest)))
        elif rest:
            at = _times(sorted(t for ts in self.times[self.shown:] for t in ts if _there(t)))
            out += textwrap.wrap(f"  {'and ' if self.shown else ''}{len(rest)}{' more' if self.shown else ''}" + (f" at {at} s" if at else ""), WIDTH, subsequent_indent="    ")
        return out


def _cut(line: str) -> str:
    return line if len(line) <= WIDTH else line[:WIDTH - 3].rstrip() + "..."


GROUP = {P.ServoGroup.FRONT_SHOULDER: "front shoulders", P.ServoGroup.HIND_SHOULDER: "hind shoulders",
         P.ServoGroup.FRONT_KNEE: "front knees", P.ServoGroup.HIND_KNEE: "hind knees"}


def _evidence(o: dict[str, Any], falls: bool = False) -> str:
    """What a probe or a refusal rested on: what it asks, and the recorded plays that asked as much."""
    if falls:
        return f"fell or was stopped in {o['limit_gave']} of {o['limit_gave'] + o['limit_held']} from there on this body with this design"
    if not o["limit_s"]:
        return "its first play from there on this body with this design"
    return (f"{GROUP[P.ServoGroup(o['limit_group'])]} past {o['limit_kgcm']:.2f} kg cm for {o['limit_s']:.2f} s; as much "
            f"held in {o['limit_held']} recorded plays, gave way in {o['limit_gave']}")


def _refused(rs: list[dict[str, Any]]) -> list[tuple[int, str]]:
    """The same refusal many times as one row; the most often first."""
    by: dict[tuple[str, ...], list[dict[str, Any]]] = {}
    for r in rs:
        by.setdefault((r["key"], r["what"], r["how"], r["reason"]), []).append(r)
    out = []
    for (key, what, how, reason), xs in sorted(by.items(), key=lambda kv: (-len(kv[1]), kv[1][0]["t_us"])):
        why = xs[0]["detail"]
        why = why[len(how):].lstrip(": ") if why.lower().startswith(how.lower()) else why
        if xs[0]["need_mv"]:
            why = f"{xs[0]['pack_mv']} mV, needs {xs[0]['need_mv']}"
        if xs[0]["not_made"]:
            why = "not made: " + xs[0]["not_made"].replace("_", " ").lower() + (
                f" (in {xs[0]['where']}: {xs[0]['made_value']})" if xs[0]["where"] else "")
        if xs[0]["limit"] != P.LimitSays.NONE:  # (else a check that rests on no recorded play)
            why = P.MoveCheck(xs[0]["check"]).name.replace("_", " ").lower() + ": " + _evidence(
                xs[0], xs[0]["check"] == P.MoveCheck.FALLS)
        text = f"{key} {what}".strip() + f": {how.lower()}" + ("" if reason in ("NONE", "OTHER") else f" ({reason.lower()})")
        if len(xs) > 1:
            text += f" x{len(xs)} (to {_s(xs[-1]['t_us'])})"
        out.append((xs[0]["t_us"], text + (f": {why}" if why else "")))
    return out


def _health(hs: list[dict[str, Any]], so_far: str) -> tuple[list[tuple[int, str]], list[str], list[str]]:
    """The counts that are not zero, a row each; the zero ones with what each was looked for in, and by name alone."""
    rows, clean = [], {}
    for h in hs:
        if h["count"] == 0:
            clean.setdefault((h["of"], h["of_what"]), []).append(h["what"])
            continue
        at = _times(h["at_us"][:h["n_at"]])
        text = f"{h['what']}: {h['count']} of {h['of']} {h['of_what']}" + (f", first at {at} s" if at else "")
        if h["worst"]:
            unit = " deg" if "travel" in h["what"] or "attitudes" in h["what"] else " mV" if "battery" in h["what"] else " ms"
            text += f"; worst {h['worst']:+.1f}{unit} at {_s(h['worst_us'])}" if "deg" in unit else \
                    f"; worst {h['worst']:.1f}{unit} at {_s(h['worst_us'])}"
        rows.append((recording.NO_TIME, text + (f" ({h['detail'].replace('SKIPPED_', '').lower()})" if h["detail"] else "")))
    none = so_far + "; ".join((f"0 of {of} {what}" if of else f"no {what} recorded") + ": " + ", ".join(names)
                     for (of, what), names in clean.items())
    names = f"{so_far}none of: " + ", ".join(what for of in clean.values() for what in of)
    return rows, *(textwrap.wrap(x, WIDTH - 2, initial_indent="  ", subsequent_indent="  ", break_on_hyphens=False) for x in (none, names))


def text(c: dict[str, Any]) -> str:
    n = f"boot {c['boot']}"

    # "none" is of the blocks that were read, and of the boot so far when it was not over: it says so
    partial = c["partial_to_s"] is not None
    gone = c["blocks_missing"]
    where = f"{n}'s {c['blocks_read']} blocks read; {gone} MISSING" if gone else n
    where += " so far" if partial else ""
    serviced = [(m["begin_us"], m["end_us"]) for m in c["maintenance"]]
    skipped = "; maintenance left out" if serviced else ""

    def sect(title: str, rows: list, of: int, what: str, more: str = "", least: int = 1) -> _Section:
        return _Section(title, (str(len(rows)) if rows else f"none in {where} (0 of {of} {what})") + more, rows, least)

    span = (c["last_us"] - min(0, c["first_us"])) / 1e6
    build = f"mind {c['mind_build']:08x}, board {c['body_build']:08x}" if c["mind_build"] else f"board {c['body_build']:08x}"
    head = [_cut(f"RUN CARD {n}: {build} (protocol {c['body_proto'] // 100}.{c['body_proto'] % 100}); "
                 f"{int(span // 60)} min {span % 60:.0f} s, {c['records']} records; "
                 f"board {'flashed' if c['flashed'] else 'not flashed'}"
                 + (f" ({c['flash'].lower()}" + (f": {c['flash_error'].lower()}" if c['flash_error'] not in ('', 'NONE') else "") + ")" if c["flash"] in ("FAILED", "REFUSED") else "")
                 + ("" if c["log_clock"] else "; no saved log: times up to 1 s late")),
            _cut("battery      " + (f"{c['battery_first_mv'] / 1000:.2f} V first, {c['battery_low_mv'] / 1000:.2f} V lowest at "
                                    f"{_s(c['battery_low_us'])}, {c['battery_last_mv'] / 1000:.2f} V last{skipped}"
                                    if c["battery_first_mv"] else f"no reading in {where} (0 of {c['telemetry']} TELEMETRY){skipped}"))]
    if c["power_on"]:
        head.append(_cut(f"sight's draw the pack reads {c['power_on_mv'] - c['power_off_mv']:+d} mV against the model while the points and the map are worked on "
                         f"({c['power_on']} readings, {c['power_off']} without, his load {P.PackLoad(c['power_load']).name.lower()})"))
    if serviced:
        head.append(_cut("maintenance  " + ", ".join(f"{_s(a)} to {_s(b) if _there(b) else 'the end'}" for a, b in serviced)
                         + ": nothing might move him; no pictures, no battery learning"))
        # (his way down is no news: only a stretch A7's stop or a refusal left him up in, or one that never ended limp)
        up = [x for x in c["not_limp"] if x["stopped"] or x["reason"] != "NONE" or not _there(x["end_us"])]
        head.append(_cut("  not limp   " + ", ".join(
            f"{_s(x['begin_us'])} to {_s(x['end_us']) if _there(x['end_us']) else 'the end'} ("
            + ("A7 stopped him" if x["stopped"] else f"lying down refused: {x['reason'].lower()}" if x["reason"] != "NONE"
               else "still on his way down") + ")" for x in up) + ": his servos were on") if up
                    else "  limp from  " + ", ".join(_s(x["end_us"]) for x in c["not_limp"]) if c["not_limp"]
                    else "  limp all the time")
    if partial:
        head.insert(1, _cut(f"PARTIAL      up to {c['partial_to_s']:.1f} s: Kilo was still in this boot when it was fetched"))
    if gone:
        at = next(h for h in c["health"] if h["what"] == "blocks missing")
        head.insert(1, _cut(f"MISSING      {gone} of {gone + c['blocks_read']} blocks are not in the recording, by "
                            f"{_times(at['at_us'][:at['n_at']])} s: what happened in them is not here"))
    moves = f"{c['plays']} plays, {c['walks']} walks"
    blind = c["plays_verdict"] + c["plays_bare"]
    unwatched = "" if not blind else f"; {blind} plays unwatched, {c['plays_bare']} with no verdict"
    rows, clean, clean_names = _health(c["health"], "so far " if partial else "")
    big = [o for o in c["surprises"] if o["share"] >= c["surprise_share"] or (not o["room_deg"] and abs(o["off_deg"]) >= c["near_deg"])]
    obs = [(recording.NO_TIME, f"{o['file']} (\"{o['play']}\"): the recording has {len(c['fells']) or 'no'} FELL; read it: "
            "the card cannot tell what it says") for o in c["observations"]]
    held = f"; the watch held {c['held_plays']} plays back {c['holds']} times" if c["holds"] else ""
    replaced = f"; {c['replaced']} key{'s' if c['replaced'] != 1 else ''} replaced by a newer one" if c["replaced"] else ""
    ss = [
        sect("falls", [(f["t_us"], _fall(f, [x for x in c["fells"] if x["fall"] == i])) for i, f in enumerate(c["falls"])], c["events"], f"board events, {c['states']} states{'' if c['lands'] else NO_JOLTS}", least=6),
        sect("stopped", [(o["t_us"], _stop(o)) for o in c["stops"]], c["plays"] + c["walks"], f"moves: {moves}", least=3),
        sect("near misses", [(o["t_us"], _off(o)) for o in c["near"]], c["plays"] + c["walks"], f"moves: {moves}", unwatched + held,
             least=3),
        sect("refused", _refused(c["refused"]), c["presses"], f"key presses, {c['requests']} requests", replaced),
        sect("overloads", [(o["move_us"], f"{o['move']}: {o['load_kgcm']:.2f} kg cm on the "
                            f"{_joint(o['joint'])} (a servo holds {c['hold_kgcm']:.2f}) "
                            f"for {o['over_s']:.2f} s: {'a probe, ' if o['limit'] == P.LimitSays.PROBE else ''}{o['end']}") for o in c["loads"]],
             c["plays"], "plays"),
        sect("probes", [(o["move_us"], f"{o['move']}: {_evidence(o)}: {o['end']}") for o in c["probes"]], c["plays"], "plays"),
        _Section("data health", f"{len(rows)} of {len(c['health'])} counts are not zero", rows, 3),
        sect("surprises", [(o["t_us"], _off(o)) for o in big], c["plays"] + c["walks"], f"moves: {moves}", least=3),
        sect("observations", obs, c["observation_files"], "files", least=3),
    ]
    if c["refused"]:
        ss[3].count = f"{len(c['refused'])} of {c['presses']} key presses and {c['requests']} requests{replaced}"
    felt, hard = len(c["fells"]), sum(bool(f["hard"]) for f in c["falls"])
    stood = sum(bool(f["hard"] and not f["fells"] and not f["mind"]) for f in c["falls"])  # ... and did not go over
    lying = sum(not f["fells"] for f in c["falls"]) - stood
    if c["falls"]:
        tumbles = len(c["falls"]) - lying - stood
        ss[0].count = (f"{felt} FELL in {tumbles} tumble{'s' if tumbles != 1 else ''}" if felt else "none felt by the board") + (
            f", and {lying} x lying with no FELL (set down by hand?)" if lying else "") + (
            f"; {hard} hard landing{'s' if hard != 1 else ''}, {stood} without going over" if hard else "" if c["lands"] else NO_JOLTS)
        ss[0].times = [sorted(x["t_us"] for x in c["fells"] if x["fall"] == i) or [f["t_us"]] for i, f in enumerate(c["falls"])]
    if big:
        ss[7].count = f"{len(big)} of {len(c['surprises'])} moves over {c['surprise_share']:.0%} of the room; the least room left first"

    def lay_out() -> list[str]:
        out = list(head)
        for s in ss:
            out += s.lines()
            if s is ss[6]:
                out += clean
        return out

    lines = lay_out()
    while len(lines) > LINES:
        more = [s for s in ss if s.shown > 1 and s is not ss[0]]
        if not more and clean is not clean_names:  # (before a fall goes)
            clean = clean_names
            lines = lay_out()
            continue
        if not more and len(clean) > 1 and not any(s.shown > (s is ss[0]) for s in (ss[7], ss[0])):  # (nothing else is left to shorten)
            clean = clean_names = [f"  none of the other {len(c['health']) - len(rows)} counts"]
            lines = lay_out()
            continue
        # (a surprise's own row says little that the stop's or the near miss's does not)
        if not (more := more or [s for s in (ss[7], ss[0]) if s.shown > (s is ss[0])][:1]):
            break
        s = max(more, key=lambda s: (s.shown - s.least, s.shown))
        s.shown -= 1 if s.shown < len(s.rows) else 2  # (the first cut costs a line: "and N more")
        s.shown = max(s.shown, int(s is not ss[7]))
        lines = lay_out()
    return "\n".join(lines)


def print_new(written: Iterable[Path]) -> None:
    """The card of every whole boot among the files a fetch has just written, the oldest first."""
    boots = {int(m.group(1)): p for p in written if (m := re.fullmatch(r"rec-card-b(\d+)\.krec", p.name)) and p.is_file()}
    for b in sorted(boots):
        print(f"\n{of_file(boots[b])}", flush=True)


def of_file(path: str | Path) -> str:
    try:
        return text(of_stream(flight.load_boot(path)))
    except (OSError, ValueError) as e:
        return f"no run card of {path}: {e}"


def main(args: Any) -> int:
    status, cards = 0, []
    for path in args.files:
        try:
            cards.append(of_stream(flight.load_boot(path)))
        except (OSError, ValueError) as e:
            print(f"card: {e}", file=sys.stderr)
            status = 1
    print(json.dumps(cards, indent=1) if args.json else "\n\n".join(text(c) for c in cards))
    return status
