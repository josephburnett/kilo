"""Protocol 2 recordings: the names of what recordings made before protocol 3.0 hold.

The older recordings in data/ were made with protocol 2: the mind streamed FEET (type 0x11, 16 B) where it now
streams POSE (0x11, 31 B), and the body kept a trick store (TRICK_BEGIN .. TRICK_STOP, 0x20..0x24). The reader
(kernel/mind/record/reader.h) tells those frames apart; their layouts are protocol/wire.toml's (`old_msg`), and
nothing that talks to a body uses them.

- ``mode_name`` / ``event_name``: names for TELEMETRY modes and EVENT codes in either protocol. Numbers protocol 3
  kept mean the same (mode 3 GAIT is STREAM, event 12 GAIT_STOPPED is STREAM_STOPPED, 19 FEET_UNDERRUN is
  POSE_UNDERRUN, 4 RECOVERY_FAILED is LYING: the fall ended lying, REST, then LIMP); the ones it dropped are mode 4
  TRICK and 6 RECOVERING, event 3 RECOVERED and 11 TRICK_DONE.
- ``feet_of(msg)``: the feet (x, z in mm, per leg LF RF RB LB) of a FEET or of a POSE in foot mode.
"""

from __future__ import annotations

from typing import Any

from kilo.protocol import kilo_protocol as P

Feet, TrickBegin, TrickPlay = P.OldFeet, P.OldTrickBegin, P.OldTrickPlay
FEET_TYPE = 0x11
OLD_MODES = {4: "TRICK", 6: "RECOVERING"}
OLD_EVENTS = {3: "RECOVERED", 11: "TRICK_DONE"}
MODE_TRICK, MODE_RECOVERING = 4, 6
EVENT_RECOVERED, EVENT_TRICK_DONE = 3, 11
OLD_NAMES = {FEET_TYPE: "FEET", 0x20: "TRICK_BEGIN", 0x21: "TRICK_FRAMES", 0x22: "TRICK_COMMIT", 0x23: "TRICK_PLAY",
             0x24: "TRICK_STOP"}


def type_name(msg_type: int, old: bool = False) -> str:
    """A recorded frame's type name (old: a protocol 2 frame, as the reader marks it)."""
    if old:
        return OLD_NAMES[msg_type]
    try:
        return P.MsgId(msg_type).name
    except ValueError:
        return f"0x{msg_type:02X}"


def mode_name(v: int) -> str:
    """A TELEMETRY mode's name, in either protocol."""
    if v in P.Mode._value2member_map_:
        return P.Mode(v).name
    return OLD_MODES.get(v, str(v))


def event_name(code: int) -> str:
    """An EVENT code's name, in either protocol."""
    if code in P.EventCode._value2member_map_:
        return P.EventCode(code).name
    return OLD_EVENTS.get(code, str(code))


def is_proto2(frames: list) -> bool:
    """Whether recorded frames (walkrec.Frame) come from a protocol 2 mind and
    body: a HELLO of major 2, a FEET or a trick command among them."""
    for f in frames:
        if f.old:
            return True
        if f.direction == "rx" and isinstance(f.msg, P.Hello):
            return f.msg.proto_major < 3
    return False


def body_keyframe(m: Any, old: bool) -> int | None:
    """The keyframe the body said it played (protocol 2 TELEMETRY.trick_frame,
    now TELEMETRY.limited's byte; 0xFF none); None in protocol 3."""
    return None if not old or m.limited == 0xFF else m.limited


def is_stream(msg: Any) -> bool:
    """The mind's stream frame of either protocol (FEET or POSE)."""
    return isinstance(msg, (Feet, P.Pose))


def feet_of(msg: Any) -> tuple[list[float], list[float]] | None:
    """(x, z) in mm per leg (LF RF RB LB) of a FEET, or of a POSE's foot-mode
    legs (None for a joint-mode leg); None for anything else."""
    if isinstance(msg, Feet):
        return [float(v) for v in msg.x_mm], [float(v) for v in msg.z_mm]
    if isinstance(msg, P.Pose):
        xs, zs = [], []
        for i in range(4):
            joint = msg.flags >> i & 1
            xs.append(None if joint else msg.leg[2 * i] / 4.0)
            zs.append(None if joint else msg.leg[2 * i + 1] / 4.0)
        return xs, zs
    return None
