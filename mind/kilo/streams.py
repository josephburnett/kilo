"""The account of the streams, from their table (protocol/streams.toml): what each is, where it is recorded and what
reads it; and what the table says of the recording's size: bytes a second to a sink, and how long the card's room
lasts at that.

    python -m kilo.streams      the account, a row a stream
"""

from __future__ import annotations

from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STREAMS

PICTURES = tuple(n for n, s in STREAMS.items() if s.gives_way)  # what gives way when there is no room


def rates(sink: str = "card") -> dict[str, float]:
    """Bytes a second of each stream with a rate of its own, as the sink's filter lets it through, largest first.
    (Those on a change, a play or a walk have none: POSE's keys while he moves add up to 5 KB/s.)"""
    out = {n: s.hz * s.bytes for n, s in STREAMS.items() if s.hz and getattr(s, sink) in ("ALL", "EVERY")}
    return dict(sorted(out.items(), key=lambda kv: -kv[1]))


def of_camera(name: str, seen: frozenset[str] = frozenset()) -> bool:
    """Whether there is no such stream without the camera."""
    s = STREAMS.get(name)
    return s is not None and (s.source == "camera" or any(of_camera(n, seen | {name}) for n in s.of if n not in seen and n != name))


def card_room(partition: int) -> int:
    """The bytes of recordings a partition of this size keeps (kernel/mind/record/saver.cpp, its scan)."""
    least = P.HOST_RECORD_CARD_CAP_MB << 20
    room = partition - (P.HOST_RECORD_CARD_RESERVE_MB << 20)
    return min(max(room, least), P.HOST_RECORD_CARD_MAX_MB << 20)


def card_minutes(partition: int) -> tuple[float, float]:
    """How long a run the room holds: until reduced pictures stop (those not fetched have taken
    loops.sight.shed_reduced_pct of it), and without a camera."""
    r = rates()
    whole = sum(r.values())
    seen = sum(v for n, v in r.items() if of_camera(n))
    room = card_room(partition)
    return room * P.LOOP_SIGHT_SHED_REDUCED_PCT / 100 / whole / 60, room / (whole - seen) / 60


def unread() -> list[str]:
    """The streams no code reads: each a defect (docs/known-gaps-worklist.md)."""
    return [n for n, s in STREAMS.items() if not s.mind and not s.laptop]


def account() -> str:
    """Every stream in a line: what makes it, its record, its rate, where it goes and what reads it."""
    out = []
    for s in STREAMS.values():
        made = f"{s.source} of {', '.join(s.of)}" if s.of else s.source
        record = s.record + (f" {s.msg}" if s.msg else "") + (f".{s.field}" if s.field else "")
        sinks = {k: getattr(s, k).lower() for k in ("card", "network", "repository") if getattr(s, k) != "ALL"}
        readers = ", ".join([*s.mind, *(f"laptop {p}" for p in s.laptop)])
        out.append(f"{s.name}: {s.kind}, from {made}; recorded as {record}, "
                   + (f"{s.hz:g} a second" if s.hz else f"{s.walk_hz:g} a second in a walk" if s.walk_hz else "on a change")
                   + "".join(f"; {k}: {v}" for k, v in sinks.items()) + f"; read by {readers or 'NOTHING'}")
    r = rates()
    pictures = sum(r.get(n, 0) for n in PICTURES)
    out += ["", f"The streams with a rate of their own come to {sum(r.values()) / 1000:.0f} KB a second on the card, "
                f"{pictures / 1000:.0f} of them pictures."]
    return "\n".join(out)


if __name__ == "__main__":
    print(account())
