"""The run card: what mattered in one boot, on one screen, worst first.

    python -m kilo.logs card FILE.krec ... [--json]

Every fetch prints it for each new boot (`kilo card PATH --fetch`, `kilo fetch --host`). The numbers are the
kernel library's (kernel/host/core/run_card.cpp says how each is judged); this lays them out: at most LINES lines of
WIDTH columns, always the same sections in the same order, each a count over the whole boot with the time of each
instance (seconds of the mind's uptime, as its log counts), and a count of zero said with what it was looked for in.
When a boot has more to say than fits, a section lists its worst and gives the others' times.

The observations: what data/observations/ says of the boot in words, held against the recording as far as words can
be: that he fell or did not, which side, that he got up by himself, and that the play it is about is there.
"""

from __future__ import annotations

import json
import re
import sys
import textwrap
from pathlib import Path
from typing import Any, Iterable

from kilo.core import recording
from kilo.logs import flight
from kilo.logs.learn import JOINT

LINES, WIDTH = 40, 110
SURPRISE_MIN = 0.25  # of the room: smaller ones are not listed
LAY = {"ON_LEFT_SIDE": "on his left side", "ON_RIGHT_SIDE": "on his right side", "ON_BACK": "on his back", "ON_END": "on end"}
# EVENT FELL's arg (protocol/wire.toml enum event): + roll is his right side up
WAY = {1: "to his left", -1: "to his right", 2: "forward", -2: "backward"}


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
    c["log_clock"] = "mind_t0_ms" in s.meta
    files = observation_files()
    c["observations"], c["observation_files"] = observations(c, files), len(files)
    return c


# ---- the observations --------------------------------------------------------------------------------

_FALL = re.compile(r"\b(fell|falls?|falling|fallen|toppled|tipped over)\b", re.I)
_NO_FALL = re.compile(r"\b(not|never|no|without|didn't)\s+(\w+\s+)?(fall|falling|fallen|falls)\b", re.I)
_UP = re.compile(r"\b(righted himself|got (himself )?up by himself|get-up by himself)\b", re.I)
_SIDE = re.compile(r"\bfell\b[^.]*\bhis (own )?(right|left)\b", re.I)
_BOOTS = re.compile(r"\bboots?\s+((?:\d+(?:\s*(?:,|and|to|-|, and)\s*)?)+)", re.I)


def _names(path: Path, text: str) -> set[int]:
    """The boots a file is about: its name's, else those its text names."""
    if m := re.match(r"b(\d+)-", path.name):
        return {int(m.group(1))}
    out: set[int] = set()
    for m in _BOOTS.finditer(text):
        ns = [int(x) for x in re.findall(r"\d+", m.group(1))]
        out.update(range(ns[0], ns[1] + 1) if re.fullmatch(r"\d+\s*(to|-)\s*\d+\s*", m.group(1)) else ns)
    return out


def observation_files() -> list[Path]:
    from kilo.log import DEFAULT_DIR

    return sorted((Path(DEFAULT_DIR) / "observations").glob("*.md"))


def observations(c: dict[str, Any], files: list[Path]) -> list[dict[str, Any]]:
    """What each file says of the boot, and whether the recording has it: [{file, says: [(what, confirmed)]}]."""
    out = []
    for path in files:
        text = path.read_text(encoding="utf-8", errors="replace")
        if c["boot"] not in _names(path, text):
            continue
        says = []
        words = " ".join(text.split())
        falls = c["falls"]
        if (m := re.search(r"^play: (.*)$", text, re.M)) and (times := re.findall(r"([\d.]+) s\b", m.group(1))):
            at = [float(t) * 1e6 for t in times]
            plays = [p for p in c["surprises"] + c["stops"] if any(abs(p["move_us"] - t) < 2e6 for t in at)]
            says.append(("its play is there" if plays else "NOT CONFIRMED: no such play then", bool(plays)))
            falls = [f for f in falls if any(-2e6 < f["t_us"] - t < 30e6 for t in at)]
        denied = len(_NO_FALL.findall(words))
        told = len(_FALL.findall(words)) > denied
        if told or denied:
            word = "a fall" if told else "no fall"
            when = ", ".join(_s(f["t_us"]) for f in falls) or "none recorded"
            says.append((f"{word} ({when})", bool(falls) == told))
        if m := _SIDE.search(words):
            way = WAY.get(falls[0]["axis"]) if falls else None
            says.append((f"to his {m.group(2).lower()}", way == f"to his {m.group(2).lower()}"))
        if _UP.search(words):
            says.append(("he got up by himself", any(f["up_by"] == "HIMSELF" for f in c["falls"])))
        out.append({"file": path.name, "says": says})
    return out


# ---- the screen -----------------------------------------------------------------------------------------

def _fall(f: dict[str, Any]) -> str:
    way = WAY.get(f["axis"], "")
    doing = f["move"] or "no move under way"
    if f["move"]:
        doing += f" {(f['t_us'] - f['move_us']) / 1e6:+.1f} s" + (f", frame {f['frame']}" if f["frame"] >= 0 else "")
    if _there(f["stop_us"]):
        doing += ", stopped by the watch"
    lay = LAY.get(f["lay"], "")
    if not _there(f["up_us"]):
        end = "not up again in the recording" + (f" ({f['tries']} tries)" if f["tries"] else "")
    else:
        how = {"NO MOVE": "without a move of his own", "HIMSELF": "by himself", "": "by"}.get(
            f["up_by"], f"asked by {f['up_by'].lower()}")
        turn = f" over his {'left' if f['over_left'] else 'right'} side, try {f['tries']}" if f["tries"] else ""
        end = f"up {(f['up_us'] - f['t_us']) / 1e6:.1f} s later {how}{turn}" + (f" ({f['up_as'].lower()})" if f["up_as"] else "")
    who = "" if f["board"] else "lying, the board felt no fall; "
    return f"{who}{doing}; {', '.join(x for x in (way, lay) if x) or '-'}; {end}"


def _off(o: dict[str, Any], coming: bool = True) -> str:
    axis = "roll" if o["roll_axis"] else "nose up"
    t = f"{o['move']} {(o['t_us'] - o['move_us']) / 1e6:+.2f} s" + (f" frame {o['frame']}" if o["frame"] >= 0 else "")
    if o["off_deg"]:
        t += f": {axis} {o['off_deg']:+.1f} deg off ({o['measured_deg']:.1f}, model {o['model_deg']:.1f})"
    if o["ahead_deg"] and coming:
        t += f", {o['ahead_deg']:+.1f} coming"
    if o["room_deg"]:
        t += f", room {o['room_deg']:.1f}: {o['share']:.0%}"
    if o["count"]:
        what = ("catch", "catches") if o["walk"] else ("reading", "readings")
        t += f"; {o['count']} {what[o['count'] != 1]}"
    return t + (" (the board takes it)" if o["board_takes"] else "")


def _stop(o: dict[str, Any]) -> str:
    return _off(o) if o["room_deg"] else _off(o) + (f"; {o['why']}" if o["why"] else "")


def _times(us: list[int]) -> str:
    return ", ".join(dict.fromkeys(f"{t / 1e6:.1f}" for t in us))


class _Section:
    def __init__(self, title: str, count: str, rows: list[tuple[int, str]], least: int = 1) -> None:
        self.title, self.count, self.rows, self.least = title, count, rows, least
        self.shown = len(rows)

    def lines(self) -> list[str]:
        out = [_cut(f"{self.title:<13}{self.count}")]
        for t, text in self.rows[:self.shown]:
            at = f"  {_s(t):>10}  " if _there(t) else "  "
            out += textwrap.wrap(at + text, WIDTH, subsequent_indent=" " * (len(at) + 2), break_on_hyphens=False)
        rest = self.rows[self.shown:]
        if rest and not any(_there(t) for t, _ in rest):
            out.append(_cut("  also " + "; ".join(text.split(" of ")[0] for _, text in rest)))
        elif rest:
            at = _times(sorted(t for t, _ in rest if _there(t)))
            out.append(_cut(f"  and {len(rest)} more" + (f" at {at} s" if at else "")))
        return out


def _cut(line: str) -> str:
    return line if len(line) <= WIDTH else line[:WIDTH - 3].rstrip() + "..."


def _refused(rs: list[dict[str, Any]]) -> list[tuple[int, str]]:
    """The same refusal many times as one row; the most often first."""
    by: dict[tuple[str, ...], list[dict[str, Any]]] = {}
    for r in rs:
        by.setdefault((r["key"], r["what"], r["how"], r["reason"]), []).append(r)
    out = []
    for (key, what, how, reason), xs in sorted(by.items(), key=lambda kv: (-len(kv[1]), kv[1][0]["t_us"])):
        why = xs[0]["detail"]
        why = why[len(how):].lstrip(": ") if why.lower().startswith(how.lower()) else why
        text = f"{key} {what}".strip() + f": {how.lower()}" + ("" if reason in ("NONE", "OTHER") else f" ({reason.lower()})")
        if len(xs) > 1:
            text += f" x{len(xs)} (to {_s(xs[-1]['t_us'])})"
        out.append((xs[0]["t_us"], text + (f": {why}" if why else "")))
    return out


def _health(hs: list[dict[str, Any]]) -> tuple[list[tuple[int, str]], list[str]]:
    rows, clean = [], {}
    for h in hs:
        if h["count"] == 0:
            clean.setdefault((h["of"], h["of_what"]), []).append(h["what"])
            continue
        at = _times(h["at_us"][:h["n_at"]])
        text = f"{h['what']}: {h['count']} of {h['of']} {h['of_what']}" + (f", first at {at} s" if at else "")
        if h["worst"]:
            unit = " deg" if "travel" in h["what"] else " ms"
            text += f"; worst {h['worst']:+.1f}{unit} at {_s(h['worst_us'])}" if "deg" in unit else \
                    f"; worst {h['worst']:.1f}{unit} at {_s(h['worst_us'])}"
        rows.append((recording.NO_TIME, text + (f" ({h['detail'].replace('SKIPPED_', '').lower()})" if h["detail"] else "")))
    none = "; ".join((f"0 of {of} {what}" if of else f"no {what} recorded") + ": " + ", ".join(names)
                     for (of, what), names in clean.items())
    return rows, textwrap.wrap(none, WIDTH - 2, initial_indent="  ", subsequent_indent="  ", break_on_hyphens=False)


def text(c: dict[str, Any]) -> str:
    n = f"boot {c['boot']}"

    def sect(title: str, rows: list, of: int, what: str, more: str = "", least: int = 1) -> _Section:
        return _Section(title, (str(len(rows)) if rows else f"none in {n} (0 of {of} {what})") + more, rows, least)

    span = (c["last_us"] - min(0, c["first_us"])) / 1e6
    build = f"mind {c['mind_build']:08x}, board {c['body_build']:08x}" if c["mind_build"] else f"board {c['body_build']:08x}"
    head = [_cut(f"RUN CARD {n}: {build} (protocol {c['body_proto'] // 100}.{c['body_proto'] % 100}); "
                 f"{int(span // 60)} min {span % 60:.0f} s, {c['records']} records; "
                 f"board {'flashed' if c['flashed'] else 'not flashed'}"
                 + ("" if c["log_clock"] else "; no saved log: times up to 1 s late")),
            _cut("battery      " + (f"{c['battery_first_mv'] / 1000:.2f} V first, {c['battery_low_mv'] / 1000:.2f} V lowest at "
                                    f"{_s(c['battery_low_us'])}, {c['battery_last_mv'] / 1000:.2f} V last"
                                    if c["battery_first_mv"] else f"no reading in {n} (0 of {c['telemetry']} TELEMETRY)"))]
    moves = f"{c['plays']} plays, {c['walks']} walks"
    blind = c["plays_verdict"] + c["plays_bare"]
    unwatched = "" if not blind else f"; {blind} plays unwatched, {c['plays_bare']} with no verdict"
    rows, clean = _health(c["health"])
    big = [o for o in c["surprises"] if o["share"] >= SURPRISE_MIN or (not o["room_deg"] and abs(o["off_deg"]) >= c["near_deg"])]
    obs = [(recording.NO_TIME, f"{o['file']}: " + ("; ".join(
        ("confirmed: " if ok else "CONTRADICTED: ") + what for what, ok in o["says"]) or "nothing the recording can decide"))
        for o in c["observations"]]
    ss = [
        sect("falls", [(f["t_us"], _fall(f)) for f in c["falls"]], c["events"], f"board events, {c['states']} states", least=6),
        sect("stopped", [(o["t_us"], _stop(o)) for o in c["stops"]], c["plays"] + c["walks"], f"moves: {moves}", least=3),
        sect("near misses", [(o["t_us"], _off(o)) for o in c["near"]], c["plays"] + c["walks"], f"moves: {moves}", unwatched,
             least=3),
        sect("refused", _refused(c["refused"]), c["presses"], f"key presses, {c['requests']} requests"),
        sect("overloads", [(o["move_us"], f"{o['move']}: {o['load_kgcm']:.2f} kg cm on the "
                            f"{_joint(o['joint'])} (a servo holds {c['hold_kgcm']:.2f}) "
                            f"for {o['over_s']:.2f} s: played") for o in c["loads"]], c["plays"], "plays"),
        _Section("data health", f"{len(rows)} of {len(c['health'])} counts are not zero", rows, 3),
        sect("surprises", [(o["t_us"], _off(o, coming=False)) for o in big], c["plays"] + c["walks"], f"moves: {moves}", least=3),
        sect("observations", obs, c["observation_files"], "files", least=3),
    ]
    if c["refused"]:
        ss[3].count = f"{len(c['refused'])} of {c['presses']} key presses and {c['requests']} requests"
    felt = sum(f["board"] for f in c["falls"])
    if felt < len(c["falls"]):
        ss[0].count = f"{felt or 'none'}, and {len(c['falls']) - felt} x lying with no FELL from the board (set down by hand?)"
    if big:
        ss[6].count = f"{len(big)} of {len(c['surprises'])} moves over {SURPRISE_MIN:.0%} of the room; the least room left first"

    def lay_out() -> list[str]:
        out = list(head)
        for s in ss:
            out += s.lines()
            if s is ss[5]:
                out += clean
        return out

    lines = lay_out()
    while len(lines) > LINES:
        s = max(ss, key=lambda s: (s.shown - s.least, s.shown))
        if s.shown <= 1:
            break
        s.shown -= 1 if s.shown < len(s.rows) else 2  # (the first cut costs a line: "and N more")
        s.shown = max(s.shown, 1)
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
