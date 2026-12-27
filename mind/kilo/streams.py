"""What the table of streams (protocol/spec.toml [streams]) says of the recording's size: bytes a second to a
sink, and how long the card's room lasts at that."""

from __future__ import annotations

from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STREAMS

PICTURES = tuple(n for n, s in STREAMS.items() if s.gives_way)  # what gives way when there is no room


def rates(sink: str = "card") -> dict[str, float]:
    """Bytes a second of each stream with a rate of its own, as the sink's filter lets it through, largest first.
    (Those on a change, a play or a walk have none: POSE's keys while he moves add up to 5 KB/s.)"""
    out = {n: s.hz * s.bytes for n, s in STREAMS.items() if s.hz and getattr(s, sink) in ("ALL", "EVERY")}
    return dict(sorted(out.items(), key=lambda kv: -kv[1]))


def card_room(partition: int) -> int:
    """The bytes of recordings a partition of this size keeps (kernel/mind/record/saver.cpp, its scan)."""
    least = P.HOST_RECORD_CARD_CAP_MB << 20
    room = partition - (P.HOST_RECORD_CARD_RESERVE_MB << 20)
    return min(max(room, least), P.HOST_RECORD_CARD_MAX_MB << 20)


def card_minutes(partition: int) -> tuple[float, float]:
    """How long a run the room holds: until reduced pictures stop (those not fetched have taken
    host.record_shed_reduced_pct of it), and without a camera."""
    r = rates()
    whole = sum(r.values())
    pictures = sum(r.get(n, 0) for n in PICTURES)
    room = card_room(partition)
    return room * P.HOST_RECORD_SHED_REDUCED_PCT / 100 / whole / 60, room / (whole - pictures) / 60
