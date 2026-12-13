"""A whole boot's check in one command: every move against the model, every key, the link and the loop.

After every floor run, every move in the recording is checked against the model, not only the ones in
question: a tipped trick that nobody was looking at would otherwise go unnoticed.

    python -m kilo.logs boot rec-card-bNN.krec [--card-log kilo-card-bNN.log] [--json]

What it prints, from the boot's flight recording (and the card log's session lines when given):

1. health: the builds, the boot flash, the body's WATCHDOG events, the link's bad frames and overruns, the
   Pi's loop after start-up, the board's tick, the battery; then the pack (kilo.logs.lowpack): the lowest true
   voltage (the board's filter undone) and what played then, every failure sign on a low pack (the board's
   trips and restarts, the Pi's under-voltage flag and restarts, a servo giving way) with its voltages, the
   move and its frame, and how the boot ended (at rest or mid-move, the last voltages and move);
2. keys: every key press (repeats counted, not listed) and what the mind did with it; a press that was
   ignored, refused or at its end is marked;
3. moves: every trick and posture move (kilo.logs.watch: the mind's own prediction per key) and every walk
   (kilo.logs.walkrec: the gait's predicted attitude per tick), each with measured - model nose up and roll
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

Verdicts: "matches" (every reading within MATCH_DEG of the model), "off but inside band" (more, but never
OFF BALANCE: the watch's rule, kilo.logs.watch), "OFF BALANCE". How each play ended
(DONE / STOPPED and why) is its own column. The walks' prediction is the gait's level body: their "nose up"
error includes the tilt sensor's own offset (about 2 degrees, `[model.correction]`), given as the offset.
"""

from __future__ import annotations

import json
import re
from collections import Counter, OrderedDict
from pathlib import Path
from typing import Any

from kilo.logs import errors, flight, learn, lowpack, walkrec, watch
from kilo.logs.decode import joint_travel
from kilo.protocol import kilo_protocol as P

MATCH_DEG = 4.0   # every reading within this of the model: "matches"
STARTUP_S = 15.0  # the loop's numbers before this are the boot's (the card's mount, the USB scan)

# a key's label may hold parentheses ("hi (wave)")
_KEY = re.compile(r"^remote (\w\d) \((0x[0-9A-Fa-f]+), (.*?)\)( repeat)?: (.*)$")
def _spans(secs: list[float]) -> list[tuple[float, float]]:
    """Seconds (one loop line a second) as stretches: a gap over 1.5 s starts a new one."""
    out: list[tuple[float, float]] = []
    for x in secs:
        if out and x - out[-1][1] <= 1.5:
            out[-1] = (out[-1][0], x)
        else:
            out.append((x, x))
    return out


_LOOP = re.compile(r"^loop (\d+)/s: period max (\d+) mean (\d+) us, work max (\d+)")
_STATS = re.compile(r"^body STATS: .*overruns (\d+) max tick (\d+) us .*pose_dropped (\d+) pose_underruns (\d+)")
_LINK = re.compile(r"decode errors (\d+) \(crc (\d+) cobs (\d+) overflow (\d+)\)")
_LINE = re.compile(r"^PL011 line errors: break (\d+) overrun (\d+)")
_MIND = re.compile(r"^Kilo mind, build (\w+)")
_HELLO = re.compile(r"^HELLO proto ([\d.]+) build (\w+) reset (\w+)")
_ORDER = re.compile(r"random mode: (\w+) (now|after .*)$")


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
    cause = ""
    for g in s.logs:
        if end_us - 1_000_000 <= g.t_us <= end_us + 30_000:
            m = re.match(r"event IR_KEY 0x00([0-9a-f]{2})", g.text)
            if m:
                cause = f"a key (0x{m.group(1).upper()})"
            elif g.text.startswith("behaviour: ") and ("(switch)" in g.text or "(urgent)" in g.text):
                cause = "the behaviour switched: " + g.text.split(": ", 1)[1].split(" energy")[0]
    return cause or "?"


def _end_why(s: flight.Stream, p: watch.Play) -> str:
    for mk in s.marks:
        if mk.word == "end" and p.end_us is not None and abs(mk.t_us - p.end_us) < 50_000:
            return mk.fields.get("why", "")
    return ""


def _expected_ms(s: flight.Stream, p: watch.Play) -> tuple[int | None, int | None]:
    for g in s.logs:
        if p.end_us is not None and abs(g.t_us - p.end_us) < 50_000:
            m = re.search(rf"trick {re.escape(p.name)}: \w+ after (\d+) ms \(expected (\d+) ticks", g.text)
            if m:
                return int(m.group(1)), int(m.group(2)) * 20
    return None, None


def trick_moves(s: flight.Stream, judged: list[tuple[watch.Play, dict[str, Any]]] | None = None) -> list[dict[str, Any]]:
    out = []
    for p, j in judged if judged is not None else [(p, watch.judge(p)) for p in watch.plays(s)]:
        hi = p.end_us if p.end_us is not None else p.t_us + 10_000_000
        row: dict[str, Any] = {"kind": "trick", "move": p.name, "t_s": round(s.uptime_s(p.t_us), 2),
                               "ended": p.reason, "off_balance": bool(j.get("off_balance")),
                               "source": j.get("source", "")}
        ax = j.get("axes")
        if ax:
            row["nose_up"] = ax["nose_up"]
            row["roll"] = ax["roll"]
        elif j.get("worst") is not None and not isinstance(j.get("worst"), dict):
            row["roll"] = {"worst": j["worst"], "at_s": j.get("worst_at_s"), "rms": None}
        if p.reason != "DONE":
            row["why"] = _why_stopped(s, hi, _end_why(s, p))
        el, ex = _expected_ms(s, p)
        if el is not None:
            row["elapsed_ms"], row["expected_ms"] = el, ex
        row.update(_span_events(s, p.t_us, hi + 100_000))
        out.append(row)
    return out


def walk_moves(s: flight.Stream) -> list[dict[str, Any]]:
    out = []
    for r in s.runs:
        if r.kind != "walk" or r.begin_us is None:
            continue
        try:
            w = flight.walk_of(s, r)
            sm = walkrec.summarize(w, walkrec.tick_table(w))
        except (ValueError, KeyError, IndexError):
            continue
        setup = sm.get("setup") or {}
        dirs = [setup.get("dir", "?")] + [c.get("dir") for c in sm.get("changes", []) if c.get("dir")]
        dirs = list(OrderedDict.fromkeys(d for d in dirs if d))
        speeds = [setup.get("speed_asked")] + [c.get("speed_asked") for c in sm.get("changes", [])]
        speeds = list(OrderedDict.fromkeys(str(v) for v in speeds if v))
        e = sm.get("error") or {}
        res = sm.get("result") or {}
        name = f"{setup.get('pattern', 'walk')} {' then '.join(dirs)}"
        row = {"kind": "walk", "move": name, "walk": r.id, "t_s": round(s.uptime_s(r.begin_us), 2),
               "ended": (sm.get("end") or {}).get("reason", "?"), "off_balance": False,
               "speeds": speeds, "seconds": sm.get("duration_s"),
               "nose_up": {"worst": e.get("max_pitch"), "rms": e.get("rms_pitch"), "offset": e.get("offset_pitch"),
                           "rms_less_offset": e.get("rms_pitch_less_offset")},
               "roll": {"worst": e.get("max_roll"), "rms": e.get("rms_roll"), "offset": e.get("offset_roll"),
                        "rms_less_offset": e.get("rms_roll_less_offset")},
               "holds": res.get("holds"), "catches": res.get("catches"), "walk_underruns": res.get("underruns"),
               "turned_deg": None}
        hm = w.mark("heading")  # the heading hold's own account (engine/heading.h): the turn against the plan
        # the gyro's resting offset the mind learned (-0.24 deg/s is 8.6 deg over a walk of 36 s):
        # taken off when the walk's heading mark has it
        offset = None
        if hm is not None and hm.fields.get("offset_known") == "1" and hm.fields.get("gyro_offset_dps"):
            offset = float(hm.fields["gyro_offset_dps"])
        row["turned_deg"] = _yaw(s, r.begin_us, r.end_us or r.begin_us, offset or 0.0)
        row["turned_raw"] = offset is None
        if hm is not None:
            row["heading"] = {k: hm.fields.get(k) for k in ("motion", "settled_dps", "plan_dps", "own_dps", "trim",
                                                            "at_bound")}
        row.update(_span_events(s, r.begin_us, r.end_us or r.begin_us))
        out.append(row)
    return out


def _yaw(s: flight.Stream, lo: int, hi: int, offset_dps: float = 0.0) -> float:
    """The gyro's turn over a span, degrees (+ = the nose to the left), less its resting offset (deg/s: the
    mind's GyroBias, from the walk's heading mark; 0 when not known)."""
    y, prev = 0.0, None
    for t, m in s.telemetry():
        if lo <= t <= hi:
            if prev is not None:
                y += (_deg(m.rate_yaw) - offset_dps) * (t - prev) / 1e6
            prev = t
    return round(y, 1)


def posture_moves(s: flight.Stream, busy: list[tuple[int, int]]) -> list[dict[str, Any]]:
    """SET_POSTUREs sent outside every trick and walk (or ending one: a key that stops a move with a posture):
    the body's own moves, not predicted by the model. Each is watched 1.5 s, or up to the next trick or walk;
    repeats of the same posture within 2 s are one move; a posture the body already holds is left out."""
    out: list[dict[str, Any]] = []
    tel = s.telemetry()
    last: tuple[int, int] | None = None
    names = {v: k for k, v in P.Posture.__members__.items()} if hasattr(P, "Posture") else {}
    for f in s.frames:
        if f.direction != "tx" or not isinstance(f.msg, P.SetPosture):
            continue
        if any(lo <= f.t_us <= hi for lo, hi in busy):
            continue
        ps = int(f.msg.posture)
        if last and last[0] == ps and f.t_us - last[1] < 2_000_000:
            last = (ps, f.t_us)
            continue
        last = (ps, f.t_us)
        hi = min([lo for lo, _ in busy if lo > f.t_us] + [f.t_us + 1_500_000])
        win = [m for t, m in tel if f.t_us - 100_000 <= t <= hi]
        if len(win) < 5:
            continue
        n0, r0 = -_deg(win[0].pitch), _deg(win[0].roll)
        n1, r1 = -_deg(win[-1].pitch), _deg(win[-1].roll)
        if abs(n1 - n0) < 3 and abs(r1 - r0) < 3:
            continue  # nothing moved: he already held it (the end of a walk into STAND from STANCE)
        out.append({"kind": "posture", "move": f"posture {names.get(ps, ps)} (the body's own)",
                    "t_s": round(s.uptime_s(f.t_us), 2), "ended": "-", "off_balance": False,
                    "from": {"nose_up": round(n0, 1), "roll": round(r0, 1)},
                    "to": {"nose_up": round(n1, 1), "roll": round(r1, 1)},
                    "transition_ticks": int(f.msg.transition_ticks),
                    **_span_events(s, f.t_us, hi)})
    return out


def keys(s: flight.Stream) -> dict[str, Any]:
    presses, repeats = [], Counter()
    for g in s.logs:
        m = _KEY.match(g.text)
        if not m:
            continue
        key, code, what, rep, did = m.groups()
        if rep:
            repeats[key] += 1
            continue
        flag = ""
        low = did.lower()
        if "ignored" in low:
            flag = "IGNORED"
        elif "refused" in low or "not " in low[:20]:
            flag = "REFUSED"
        elif "already" in low:
            flag = "at its end"
        presses.append({"t_s": round(s.uptime_s(g.t_us), 2), "key": key, "what": what, "did": did, "flag": flag})
    orders = []
    for pr in presses:
        m = _ORDER.search(pr["did"])
        if m:
            orders.append(m.group(1))
    return {"presses": presses, "repeats": dict(repeats), "random_mode_asked": orders}


def health(s: flight.Stream) -> dict[str, Any]:
    h: dict[str, Any] = {"mind": next((m.fields.get("mind_build") for m in s.marks
                                       if m.word in ("trick", "walk") and m.fields.get("mind_build")), None), "hellos": [], "flash": [], "watchdog_s": [], "warnings": Counter()}
    loop_max = (0, 0.0)
    work_max = (0, 0.0)
    slow_s: list[float] = []
    first_key = None
    sleep_s: list[float] = []
    for g in s.logs:
        u = s.uptime_s(g.t_us)
        t = g.text
        if h["mind"] is None and (m := _MIND.match(t)):
            h["mind"] = m.group(1)
        if m := _HELLO.match(t):
            h["hellos"].append(f"{m.group(1)} {m.group(2)} {m.group(3)}")
        if t.startswith(("flash: done", "boot flash check", "body flashed")) or "flash: " in t and "attempt 2" in t:
            h["flash"].append(f"{u:.1f}s {t}")
        if first_key is None and _KEY.match(t):
            first_key = u
        if m := _LOOP.match(t):
            if u > STARTUP_S and t.endswith("(light sleep)"):
                # the loop idles 10 ms a pass by design (power/sleep.h): about 100 passes a second, not slow
                sleep_s.append(round(u, 1))
            elif u > STARTUP_S:
                per, work = int(m.group(2)), int(m.group(4))
                if per > loop_max[0]:
                    loop_max = (per, u)
                if work > work_max[0]:
                    work_max = (work, u)
                if int(m.group(1)) < 800:
                    slow_s.append(round(u, 1))
        if m := _STATS.match(t):
            h["board"] = {"overruns": int(m.group(1)), "max_tick_us": int(m.group(2)),
                          "pose_dropped": int(m.group(3)), "pose_underruns": int(m.group(4))}
        if m := _LINK.search(t):
            h["link"] = {"decode_errors": int(m.group(1)), "crc": int(m.group(2)), "cobs": int(m.group(3)),
                         "overflow": int(m.group(4))}
        if m := _LINE.match(t):
            h["line"] = {"breaks": int(m.group(1)), "overruns": int(m.group(2))}
        if g.level >= 2 and "JOINT_TRAVEL" not in t:
            h["warnings"][re.sub(r"[-+]?\d+(\.\d+)?", "N", t)] += 1
        if "no answer" in t:
            h["warnings"][re.sub(r"\d+", "N", t)] += 1
    for f in s.frames:
        if f.direction == "rx" and isinstance(f.msg, P.Event) and f.msg.code == P.EventCode.WATCHDOG:
            h["watchdog_s"].append(round(s.uptime_s(f.t_us), 1))
    h["loop_after_startup"] = {"period_max_us": loop_max[0], "at_s": round(loop_max[1], 1),
                               "work_max_us": work_max[0], "work_at_s": round(work_max[1], 1),
                               "seconds_below_800_passes": slow_s, "light_sleep_s": _spans(sleep_s)}
    bat = [m.batt_mv for _, m in s.telemetry() if m.batt_mv]
    if bat:
        h["battery_mv"] = {"first": bat[0], "min": min(bat), "last": bat[-1]}
    h["warnings"] = dict(h["warnings"])
    return h


def session_lines(path: str) -> dict[str, str]:
    """The card log's `M` lines (the session's counts at its end), by their first word."""
    out: dict[str, str] = {}
    with open(path, encoding="utf-8", errors="replace") as fh:
        for line in fh:
            parts = line.rstrip("\n").split(" ", 3)
            if len(parts) == 4 and parts[1] == "M":
                out[parts[2].rstrip(":")] = parts[3]
    return out


def verdict(rows: list[dict[str, Any]]) -> str:
    if any(r.get("off_balance") for r in rows):
        return "OFF BALANCE"
    w = worst(rows)
    if w is None:
        return "not modelled"
    return "matches" if max(w) <= MATCH_DEG else "off but inside band"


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
    judged = [(p, watch.judge(p)) for p in watch.plays(s)]
    tr = trick_moves(s, judged)
    wk = walk_moves(s)
    busy: list[tuple[int, int]] = []
    for p in watch.plays(s):
        # up to the end's log line less 60 ms: a SET_POSTURE that stops a trick comes ~40 ms before it
        busy.append((p.t_us - 100_000, (p.end_us or p.t_us) - 60_000))
    for r in s.runs:
        if r.kind == "walk" and r.begin_us is not None:
            busy.append((r.begin_us - 100_000, (r.end_us or r.begin_us) + 300_000))
    po = posture_moves(s, busy)
    moves = sorted(tr + wk + po, key=lambda r: r["t_s"])
    readings = learn.read_stream(s, judged=judged)
    lessons = learn.report(readings, fixtures=False)
    pk = lowpack.of_stream(s)
    return {"health": health(s), "pack": None if pk is None else pk.to_dict(), "keys": keys(s), "moves": moves,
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
            off = [r["nose_up"].get("offset") for r in rows if r["nose_up"].get("offset") is not None]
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


def format_check(c: dict[str, Any], path: str = "", session: dict[str, str] | None = None) -> str:
    h = c["health"]
    L = [f"{path}: the boot checked, every move against the model (kilo.logs.boot)", "", "health"]
    L.append(f"  mind {h.get('mind')}; body HELLOs: {' | '.join(h['hellos']) or '-'}")
    for x in h["flash"]:
        L.append(f"  {x}")
    L.append(f"  WATCHDOG events at {h['watchdog_s'] or 'none'} s")
    if "link" in h:
        L.append(f"  link: decode errors {h['link']['decode_errors']} (crc {h['link']['crc']}), "
                 f"line breaks {h.get('line', {}).get('breaks')} overruns {h.get('line', {}).get('overruns')}")
    lp = h["loop_after_startup"]
    L.append(f"  Pi loop after {STARTUP_S:.0f} s: longest pass period {lp['period_max_us']} us at {lp['at_s']} s, "
             f"work {lp['work_max_us']} us at {lp['work_at_s']} s; seconds under 800 passes: "
             f"{lp['seconds_below_800_passes'] or 'none'}"
             + (f"; light sleep (10 ms a pass by design, not counted): "
                + ", ".join(f"{a:.1f}-{b:.1f} s" for a, b in lp["light_sleep_s"]) if lp.get("light_sleep_s") else ""))
    if "board" in h:
        b = h["board"]
        L.append(f"  board: tick at most {b['max_tick_us']} us of 20000, overruns {b['overruns']}, "
                 f"poses dropped {b['pose_dropped']}, underruns {b['pose_underruns']}")
    if "battery_mv" in h:
        b = h["battery_mv"]
        L.append(f"  battery {b['first']} mV first, {b['min']} lowest, {b['last']} last")
    for w, n in sorted(h["warnings"].items(), key=lambda x: -x[1]):
        L.append(f"  warning x{n}: {w[:110]}")
    if session:
        for k in ("keys", "tricks", "refusals", "body", "link", "record", "intents"):
            if k in session:
                L.append(f"  session {k}: {session[k][:150]}")
    if c.get("pack"):
        L += ["", "the pack (true = the board's filter undone; every failure sign; how the boot ended: kilo.logs.lowpack)"]
        L += lowpack.format_boot(lowpack.from_dict(c["pack"]))[1:]
    k = c["keys"]
    L += ["", f"keys ({len(k['presses'])} presses, repeats ignored: "
              f"{', '.join(f'{a} {n}' for a, n in sorted(k['repeats'].items())) or 'none'})"]
    for p in k["presses"]:
        L.append(f"  {p['t_s']:8.2f}s {p['key']} {p['what']:12s} {p['did'][:90]}" + (f"   <-- {p['flag']}" if p["flag"] else ""))
    if k["random_mode_asked"]:
        L.append(f"  the random mode asked for: {', '.join(k['random_mode_asked'])}")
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
                line += f" {ax} {a['worst']:+.1f}{at}{rms};"
        if r["kind"] == "posture":
            line += (f" from nose up {r['from']['nose_up']:+.1f} roll {r['from']['roll']:+.1f} to "
                     f"{r['to']['nose_up']:+.1f} / {r['to']['roll']:+.1f} in {r['transition_ticks']} ticks (no model)")
        if r["kind"] == "walk":
            line += (f" turned {r['turned_deg']:+.0f} deg{' (raw gyro)' if r.get('turned_raw') else ''}; "
                     f"holds {r['holds']} catches {r['catches']};")
            hd = r.get("heading") or {}
            if hd.get("settled_dps") is not None and hd.get("plan_dps") is not None:
                line += (f" held at {hd['settled_dps']} deg/s (plan {hd['plan_dps']}), own {hd.get('own_dps')}"
                         + (", AT ITS BOUND" if hd.get("at_bound") == "1" else "") + ";")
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
        s = flight.load(args.file)
    except (OSError, ValueError) as e:
        print(f"cannot read {args.file}: {e}", file=sys.stderr)
        return 1
    c = check(s, history_of(args.file))
    sess = session_lines(args.card_log) if getattr(args, "card_log", None) else None
    if args.json:
        print(json.dumps(dict(c, session=sess), indent=1, default=str))
    else:
        print(format_check(c, args.file, sess))
    return 0
