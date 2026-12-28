"""The state estimate (kernel/mind/intent/estimate.h) over flight recordings, against what Kilo had been told
to hold.

    python -m kilo.logs states FILE.krec ...            the table over the files
    python -m kilo.logs states --changes FILE.krec      and every change of state

The states are those of the stage itself (state_estimate, run over the recording by kilo.logs.stages, on
today's model): how the estimate as it is now reads recordings made before it. What it said at the time is in
the recording (kilo.logs.events postures()).

What was asked, and how the head was held (which puts the floor in the distance sensor's view), is what the
mind told the stage: the recording's PRIOR records, or before those the asked of its POSTURE records. A
recording from before them too has it rebuilt here as the mind built it: the SET_POSTURE last sent, or the end
posture of the trick last played (protocol 2 recordings), or nothing while a POSE (FEET) stream plays.

The table counts TELEMETRY, by what was asked (rows) and what the estimate says (columns), over the
stretches where the answer can be judged: the body IDLE (or LIMP), the same posture asked for at least
ASKED_S. "Wrong" lists each stretch where a posture was asked and the estimate named another resting state.

Then how far his attitude was from the model's own for the posture he was held to be in (POSTURE_ERROR, worked out
again here on today's model): each still stretch counts once, by its mean; a posture whose error is past what the
estimate allows for ([loops.posture] model_error_deg) is said, for it is the model that is off, or his body has changed.
"""

from __future__ import annotations

import functools
import itertools
import sys
from collections import Counter
from dataclasses import dataclass, field, replace
from pathlib import Path
from typing import Any, Iterator

import numpy as np

from kilo import core
from kilo.logs import flight, proto2, stages
from kilo.planner.model import BodyModel
from kilo.protocol import kilo_protocol as P

UPRIGHT = ("STANDING", "SITTING", "RESTING")
STRETCH_MIN = 25  # readings of a still stretch that counts (a second)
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
    against: str        # the state whose attitude by the model the reading is held against; UNKNOWN: none
    off: tuple[float, float]  # deg, nose up and roll: how far it is from that

    @property
    def judged(self) -> bool:
        return (self.mode in (int(P.Mode.IDLE), int(P.Mode.LIMP))
                and self.t_us - self.asked_us >= ASKED_S * 1e6)

    @property
    def wrong(self) -> bool:
        """He was told to hold a posture and the estimate names another resting state."""
        want = meant(self.asked)
        return self.judged and want is not None and self.state not in (want, "MOVING")


def _rebuilt(s: flight.Stream) -> Iterator[tuple[int, int, bytes]]:
    """The records the estimate needs of a recording that does not say what was asked: each TELEMETRY, then the PRIOR
    the mind of today would have made with it."""
    asked = "none"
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
            mode = int(P.Mode.STREAM) if m.mode == proto2.MODE_TRICK else m.mode
            yield P.WalkRecord.RX, f.t_us, bytes((m.ID, 0)) + replace(m, mode=mode).pack()
            yield P.WalkRecord.PRIOR, f.t_us, P.RecPrior(asked=asked_names().index(asked)).pack()
        asked = a or asked


def said(s: flight.Stream) -> list[Said]:
    """What the estimate says of every TELEMETRY of the recording."""
    told = s.of(P.WalkRecord.PRIOR) or s.of(P.WalkRecord.POSTURE)
    tel, states, asked, out = s.telemetry(), state_names(), asked_names(), []
    for *_, o, _ in stages.replay(stages.records(s.rec) if told else _rebuilt(s)):
        if o is None or o.count == len(out):
            continue
        a, (t, m), e = asked[o.asked], tel[len(out)], P.RecPostureError.unpack(bytes(o.error))
        out.append(Said(t, m, o.mode, a, out[-1].asked_us if out and out[-1].asked == a else t, states[o.state],
                        o.confidence, bool(o.changed), o.err_pitch / 16, o.err_roll / 16, states[e.against],
                        (-e.err_pitch / 16, e.err_roll / 16)))
    return out


def classify(pitch_deg: float, roll_deg: float, asked: str, before: str) -> str:
    """The state a still body's attitude (TELEMETRY's: nose down +) says, with what was asked and the state before."""
    return state_names()[core.lib().kc_classify(BodyModel().on_the_pi(), round(pitch_deg * 16), round(roll_deg * 16),
                                                asked_names().index(asked), state_names().index(before))]


@dataclass
class Table:
    """What was asked against what the estimate says, over any number of streams."""

    counts: Counter = field(default_factory=Counter)  # (asked, state) -> TELEMETRY
    wrong: list[tuple[str, flight.Stream, Said, Said]] = field(default_factory=list)  # each stretch: its first, its last
    errors: dict[str, list[tuple[float, float]]] = field(default_factory=dict)  # state -> each still stretch's mean error

    def add(self, name: str, s: flight.Stream, rows: list[Said]) -> None:
        for against, still in itertools.groupby(rows, lambda r: r.against if r.judged else None):
            off = np.array([r.off for r in still])
            if against in UPRIGHT and len(off) >= STRETCH_MIN:
                self.errors.setdefault(against, []).append(tuple(off.mean(0).tolist()))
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
        if self.errors:
            out.append("\nhis attitude less the model's for the posture (deg): stretches, mean, spread (sd), the farthest")
        for state, e in self.errors.items():
            off = np.array(e)
            far = np.abs(off).max(0)
            out.append(f"  {state:9s} {len(off):4d}  " + "  ".join(
                f"{n} {m:+5.1f} sd {sd:4.1f} at most {x:4.1f}" for n, m, sd, x in zip(("nose up", "roll"), off.mean(0), off.std(0), far))
                       + ("   <-- past the model's own error" if np.abs(off.mean(0)).max() > P.LOOP_POSTURE_MODEL_ERROR_DEG else ""))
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
