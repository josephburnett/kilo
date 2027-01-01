"""The protocol's names and numbers as the log readers and the virtual body use them, derived from the generated
module (kilo.protocol.kilo_protocol, from protocol/wire.toml and model.toml).
"""

from __future__ import annotations

from kilo.protocol import kilo_protocol as P

# Event codes (EVENT.code). The generator names this enum EventCode because the EVENT message dataclass is
# called Event.
EventCode = P.EventCode
EVENTS: dict[int, str] = {int(e): e.name for e in EventCode}
EV: dict[str, int] = {v: k for k, v in EVENTS.items()}

TYPES: dict[str, int] = {m.name: int(m) for m in P.MsgId}  # message name -> type code
REFUSE_REASON: dict[int, str] = {int(r): r.name for r in P.GoalRefusedReason}
FLAG_BITS: dict[int, str] = {f.value.bit_length() - 1: f.name.lower() for f in P.TelemetryFlags}
RESET_CAUSES: dict[int, str] = {int(c): c.name for c in P.ResetCause}
PARAMS = P.PARAMS
