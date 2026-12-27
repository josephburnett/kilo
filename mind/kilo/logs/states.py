"""The state estimate (kernel/mind/intent/estimate.h) over flight recordings, against what Kilo had been told
to hold.

    python -m kilo.logs states FILE.krec ...            the table over the files
    python -m kilo.logs states --changes FILE.krec      and every change of state

The mind's own code says the states (the core library's kc_states, on today's model): how the estimate as it
is now reads recordings made before it. What it said at the time is in the recording (kilo.logs.events
postures()).

What was asked is what the mind held as asked: its POSTURE records. A recording from before them has it
rebuilt here as the mind built it: the SET_POSTURE last sent, or the end posture of the trick last played
(protocol 2 recordings), or nothing while a POSE (FEET) stream plays.

The table counts TELEMETRY, by what was asked (rows) and what the estimate says (columns), over the
stretches where the answer can be judged: the body IDLE (or LIMP), the same posture asked for at least
ASKED_S. "Wrong" lists each stretch where a posture was asked and the estimate named another resting state.
"""

from __future__ import annotations

import ctypes as C
import functools
import sys
from collections import Counter
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Iterator

from kilo import core
from kilo.logs import events, flight, proto2
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_protocol as P

ASKED_S = 3.0   # a posture counts as held once it has been the one asked for this long


def _names(call: str) -> tuple[str, ...]:
    out: list[str] = []
    while (n := getattr(core.lib(), call)(len(out))) is not None:
        out.append(n.decode())
    return tuple(out)


@functools.cache
def state_names() -> tuple[str, ...]:
    """The states by their number: "STANDING", "ON_LEFT_SIDE" ..."""
    return _names("kc_state_name")


@functools.cache
def asked_names() -> tuple[str, ...]:
    """What can have been asked, by its number: "none", "stand" ..."""
    return _names("kc_asked_name")


@functools.cache
def meant(asked: str) -> str | None:
    """The resting state a posture asked for ends in; None: nothing asked."""
    s = core.lib().kc_state_meant(asked_names().index(asked))
    return state_names()[s] if s >= 0 else None


def _asked_by(posture: int) -> str:
    return asked_names()[core.lib().kc_asked_by_posture(posture)]


@dataclass(frozen=True)
class Said:
    """One TELEMETRY and what the estimate says after it."""

    t_us: int
    msg: Any
    mode: int
    asked: str
    asked_us: int       # since when it is what was asked
    state: str
    confidence: int
    changed: bool
    err_pitch: float    # deg, measured minus the model's for the state
    err_roll: float

    @property
    def judged(self) -> bool:
        return (self.mode in (int(P.Mode.IDLE), int(P.Mode.LIMP))
                and self.t_us - self.asked_us >= ASKED_S * 1e6)

    @property
    def wrong(self) -> bool:
        """He was told to hold a posture and the estimate names another resting state."""
        want = meant(self.asked)
        return self.judged and want is not None and self.state not in (want, "MOVING")


def _asked(s: flight.Stream) -> Iterator[tuple[int, Any, int, str, int]]:
    """(t_us, TELEMETRY, mode, what was asked, since when) for every TELEMETRY of the stream."""
    held = events.postures(s)
    asked, since = "none", 0
    if held:
        i = 0
        for t, m in s.telemetry():
            while i < len(held) and held[i].t_us <= t:
                if held[i].asked.lower() != asked:
                    asked, since = held[i].asked.lower(), held[i].t_us
                i += 1
            yield t, m, m.mode, asked, since
        return
    trick_end = None
    for f in s.frames:
        m, a = f.msg, None
        if f.direction == "tx":
            if isinstance(m, P.SetPosture):
                a = _asked_by(m.posture)
            elif isinstance(m, proto2.TrickBegin):
                trick_end = m.end_posture
            elif isinstance(m, proto2.TrickPlay) or proto2.is_stream(m):
                a = "none"
        elif isinstance(m, P.Event):
            if m.code == proto2.EVENT_TRICK_DONE and trick_end is not None:
                # DONE or STOPPED: he is in the trick's end posture; FELL or PREEMPTED: nobody knows
                a = _asked_by(trick_end) if ((m.arg & 0xFFFF) >> 8) in (0, 1) else "none"
            elif m.code == proto2.EVENT_RECOVERED:
                a = "stand"  # protocol 2: the body's get-up ended in STAND
            elif m.code == P.EventCode.LYING:
                a = "rest"   # the fall ended lying: REST, then LIMP (protocol 2: RECOVERY_FAILED)
            elif m.code == P.EventCode.FELL:
                a = "none"
        elif isinstance(m, P.Telemetry):
            # (protocol 2: a trick played by the body)
            yield f.t_us, m, int(P.Mode.STREAM) if m.mode == proto2.MODE_TRICK else m.mode, asked, since
        if a is not None and a != asked:
            asked, since = a, f.t_us


def said(s: flight.Stream, body: BodyModel | None = None) -> list[Said]:
    """What the estimate says of every TELEMETRY of the stream, on this model (default: today's)."""
    rows = list(_asked(s))
    n = len(rows)
    seen, out = (core.struct("kc_seen") * n)(), (core.struct("kc_state") * n)()
    for r, (t, m, mode, asked, _) in zip(seen, rows):
        r.t_us, r.pitch, r.roll, r.mode, r.asked = t, m.pitch, m.roll, mode, asked_names().index(asked)
        r.rate_pitch, r.rate_roll, r.rate_yaw = m.rate_pitch, m.rate_roll, m.rate_yaw
    core.lib().kc_states((body or BodyModel()).on_the_pi(), seen, n, out)
    names = state_names()
    return [Said(t, m, mode, asked, since, names[o.state], o.confidence, bool(o.changed), o.err_pitch / 16,
                 o.err_roll / 16) for (t, m, mode, asked, since), o in zip(rows, out)]


def classify(pitch_deg: float, roll_deg: float, asked: str, before: str, body: BodyModel | None = None) -> str:
    """The state a still body's attitude (TELEMETRY's: nose down +) says, with what was asked and the state before."""
    o = core.struct("kc_state")()
    core.lib().kc_classify((body or BodyModel()).on_the_pi(), round(pitch_deg * 16), round(roll_deg * 16),
                           asked_names().index(asked), state_names().index(before), C.byref(o))
    return state_names()[o.state]


@dataclass
class Table:
    """What was asked against what the estimate says, over any number of streams."""

    counts: Counter = field(default_factory=Counter)  # (asked, state) -> TELEMETRY
    wrong: list[tuple[str, flight.Stream, Said, Said]] = field(default_factory=list)  # each stretch: its first, its last

    def add(self, name: str, s: flight.Stream, rows: list[Said]) -> None:
        run = False
        for r in rows:
            if r.judged:
                self.counts[(r.asked, r.state)] += 1
            if not r.wrong:
                run = False
            elif run and (self.wrong[-1][2].asked, self.wrong[-1][2].state) == (r.asked, r.state):
                self.wrong[-1] = (*self.wrong[-1][:3], r)
            else:
                self.wrong.append((name, s, r, r))
                run = True

    def format(self) -> str:
        cols = state_names()
        out = ["asked \\ estimate  " + " ".join(f"{c[:12]:>12}" for c in cols) + "    agree"]
        for a in asked_names():
            row = [self.counts[(a, c)] for c in cols]
            if sum(row):
                ok = sum(n for c, n in zip(cols, row) if meant(a) is None or c in (meant(a), "MOVING"))
                out.append(f"{a:17s} " + " ".join(f"{v:12d}" for v in row) + f"   {ok / sum(row):6.1%}")
        out.append(f"\nwrong: {len(self.wrong)} stretches (a posture asked, another resting state estimated)")
        out += [f"  {name} {s.uptime_s(a.t_us):8.1f} s for {(b.t_us - a.t_us) / 1e6:5.1f} s: asked {a.asked}, estimate "
                f"{a.state}, pitch {a.msg.pitch / 16:+.1f} roll {a.msg.roll / 16:+.1f} at its start"
                for name, s, a, b in self.wrong]
        return "\n".join(out)


def main(args) -> int:
    table = Table()
    bad = 0
    for f in args.files:
        try:
            s = flight.load(f)
        except (OSError, ValueError) as e:  # a damaged or foreign file: say so and go on
            print(f"{f}: {e}", file=sys.stderr)
            bad += 1
            continue
        rows = said(s)
        table.add(Path(f).name, s, rows)
        if args.changes:
            for r in rows:
                if r.changed:
                    print(f"{s.uptime_s(r.t_us):9.2f} s  {r.state} (pitch {r.msg.pitch / 16:+.1f} roll "
                          f"{r.msg.roll / 16:+.1f}, asked {r.asked}, confidence {r.confidence})")
    print(table.format())
    return 1 if bad == len(args.files) else 0
