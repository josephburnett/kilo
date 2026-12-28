"""What was asked of the board against what it answered, over a boot (`kilo.logs boot`, "the board").

The board's own streams and the mind's requests of it that nothing else reads, each held against its other side:

    asked      each kind of request (HELLO_REQ, STATS_REQ, SET_STREAM, CAL_GET, PARAM_GET, PING, PCA_READ, REBOOT):
               how often, how many of them again for want of an answer, refused, never answered, and how long the
               answer took (ACK, or the message that is its reply; one is under way at a time, so the first after it)
    goals      what is set and not answered (SET_BODY_POSE, SET_EYES, BEEP): how often it went out, and refused
    link       the delay to the board and back at most: from a frame's going out to the first TELEMETRY that says the
               board had it as its newest (LAST_RX_SEQ)
    owners     how long the stream, a reflex or a held head had his joints (OWNERS), of the readings' time
    eyes       what his eyes were told to show, each for how long (SET_EYES)
    said       the lines of a debug build of the board (BOARD_LOG), and the servo counts asked for (PCA_COUNTS)
"""

from __future__ import annotations

import statistics
from collections import Counter
from typing import Any

from kilo.logs import flight
from kilo.protocol import kilo_protocol as P

GOALS = (P.SetBodyPose, P.SetEyes, P.Beep)
LINK_MOST_US = 1_000_000  # a sequence number comes round again: one seen later than this is another frame's


def _ms(us: list[int]) -> dict[str, float] | None:
    return None if not us else {"n": len(us), "median": round(statistics.median(us) / 1000, 1), "max": round(max(us) / 1000, 1)}


def _asked(s: flight.Stream) -> dict[str, dict[str, Any]]:
    out: dict[str, dict[str, Any]] = {}
    took: dict[str, list[int]] = {}
    waiting: tuple[str, int, bytes, int] | None = None  # the request under way: its name, type, what it asks, when it first went out
    for f in s.frames:
        m = f.msg
        if f.direction == "tx" and m is not None and not f.old and m.KIND == P.Kind.COMMAND:
            row = out.setdefault(m.NAME, {"sent": 0, "again": 0, "refused": 0, "unanswered": 0, "answer_ms": None})
            row["sent"] += 1
            if waiting is not None and waiting[1:3] == (m.ID, m.pack()):
                row["again"] += 1
                continue
            if waiting is not None:
                out[waiting[0]]["unanswered"] += 1
            waiting = (m.NAME, m.ID, m.pack(), f.t_us)
        elif f.direction == "rx" and waiting is not None and m is not None:
            name, msg_id, _, t = waiting
            refused = isinstance(m, P.Ack) and m.type == msg_id and m.status != P.AckStatus.OK
            query = P.MESSAGES[msg_id].IS_QUERY
            if refused:
                out[name]["refused"] += 1
            elif not (m.REPLY_TO == msg_id if query else isinstance(m, P.Ack) and m.type == msg_id):
                continue
            took.setdefault(name, []).append(f.t_us - t)
            waiting = None
    if waiting is not None:
        out[waiting[0]]["unanswered"] += 1
    for name, us in took.items():
        out[name]["answer_ms"] = _ms(us)
    return out


def _goals(s: flight.Stream) -> dict[str, dict[str, int]]:
    refused = Counter((e.arg & 0xFFFF) >> 8 for f in s.frames if f.direction == "rx" and isinstance(e := f.msg, P.Event)
                      and e.code == P.EventCode.GOAL_REFUSED)
    sent = Counter(type(f.msg) for f in s.frames if f.direction == "tx")
    return {g.NAME: {"sent": sent[g], "refused": refused[g.ID]} for g in GOALS if sent[g]}


def _link(s: flight.Stream) -> dict[str, float] | None:
    """The time from a frame's going out to the first TELEMETRY that names it as the board's newest."""
    out: dict[int, int] = {}  # by sequence number: when it went out
    took = []
    for f in s.frames:
        if f.direction == "tx":
            out[f.seq] = f.t_us
        elif isinstance(f.msg, P.Telemetry) and (t := out.pop(f.msg.last_rx_seq, None)) is not None:
            if f.t_us - t < LINK_MOST_US:
                took.append(f.t_us - t)
    return _ms(took)


def _owners(s: flight.Stream) -> dict[str, dict[str, float]]:
    """Seconds each owner had the legs and the head (the low and the high nibble), IDLE left out."""
    out: dict[str, Counter] = {"legs": Counter(), "head": Counter()}
    tel = s.telemetry()
    for (t, m), (after, _) in zip(tel, tel[1:]):
        for part, who in (("legs", m.owners & 0xF), ("head", m.owners >> 4)):
            if who != P.Owner.IDLE and after - t < LINK_MOST_US:
                out[part][P.Owner(who).name if who in P.Owner.__members__.values() else str(who)] += (after - t) / 1e6
    return {k: {n: round(v, 1) for n, v in c.items()} for k, c in out.items() if c}


def _eyes(s: flight.Stream) -> list[dict[str, Any]]:
    """What they showed, the longest first: a look's lamps and colour, how often it came and for how long in all."""
    looks: dict[tuple[int, ...], list[float]] = {}
    last: tuple[tuple[int, ...], int] | None = None
    for t, look in [(f.t_us, (m.led_mask, m.r, m.g, m.b)) for f in s.frames if f.direction == "tx"
                    and isinstance(m := f.msg, P.SetEyes)] + [(s.t_last_us or 0, ())]:
        if last is not None and look == last[0]:
            continue
        if last is not None:
            looks.setdefault(last[0], []).append((t - last[1]) / 1e6)
        last = (look, t)  # type: ignore[assignment]
    return sorted(({"lamps": k[0], "rgb": list(k[1:]), "times": len(v), "for_s": round(sum(v), 1)} for k, v in looks.items()),
                  key=lambda x: -x["for_s"])


def of_stream(s: flight.Stream) -> dict[str, Any]:
    return {"asked": _asked(s), "goals": _goals(s), "link_ms": _link(s), "owners": _owners(s), "eyes": _eyes(s),
            "said": [{"t_s": round(s.uptime_s(f.t_us), 2), "text": f.msg.text.decode("ascii", "replace")}
                     for f in s.frames if f.direction == "rx" and isinstance(f.msg, P.Log)],
            "pca_counts": [{"t_s": round(s.uptime_s(f.t_us), 2), "counts": list(f.msg.counts)}
                           for f in s.frames if f.direction == "rx" and isinstance(f.msg, P.PcaCounts)]}


def lines(b: dict[str, Any]) -> list[str]:
    out = []
    for name, r in sorted(b["asked"].items()):
        a = r["answer_ms"]
        out.append(f"{name}: {r['sent']} sent" + "".join(f", {r[k]} {k}" for k in ("again", "refused", "unanswered") if r[k])
                   + (f"; answered in {a['median']:g} ms (most {a['max']:g})" if a else ""))
    out += [f"{n}: {g['sent']} sent" + (f", {g['refused']} refused" if g["refused"] else "") for n, g in b["goals"].items()]
    if (d := b["link_ms"]) is not None:
        out.append(f"the board had a frame, and its reading that says so was here, {d['median']:g} ms after it went out "
                   f"(most {d['max']:g}, of {d['n']})")
    out += [f"who held his {part}: " + ", ".join(f"{n} {v:g} s" for n, v in who.items()) for part, who in b["owners"].items()]
    if b["eyes"]:
        out.append("his eyes: " + "; ".join(
            ("dark" if not any(e["rgb"]) else f"lamps {e['lamps']:02x} rgb {'/'.join(map(str, e['rgb']))}")
            + f" {e['for_s']:g} s" for e in b["eyes"][:6]) + (f"; {len(b['eyes']) - 6} looks more" if len(b["eyes"]) > 6 else ""))
    out += [f"the board said at {x['t_s']} s: {x['text']}" for x in b["said"]]
    out += [f"servo counts at {x['t_s']} s: {x['counts']}" for x in b["pca_counts"]]
    return out
