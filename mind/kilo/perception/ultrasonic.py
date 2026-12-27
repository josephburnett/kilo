"""Ultrasonic percepts: near / approaching / clear, from the one range (``range.Range``, which filters the
sensor and holds the zones). The reference of kernel/mind/perception/ultrasonic.h; the numbers are the
model's (spec ``[loops.range]``).

1. **Range rate** (mm/s, negative = getting closer) from a least-squares line over the ranges of a short
   window. A jump between consecutive ranges (somebody walking across the beam, the beam moving to another
   object) restarts the window, so a step is never read as an approach.
2. **Approaching**: closing fast for a few ranges in a row from something not too far; released after as
   many slow ones, or when there is no range.

Events (``PerceptEvent``): ``near`` and ``clear`` when the range's begin (the very first zone after start-up
is silent unless it is ``near``), ``approaching`` on the rising edge, at most once per cooldown.
"""

from __future__ import annotations

from collections import deque
from typing import Any

from kilo.perception.events import PerceptEvent
from kilo.perception.range import Range
from kilo.protocol import kilo_protocol as P


def _slope(pts: Any) -> float:
    n = len(pts)
    tm = sum(p[0] for p in pts) / n
    vm = sum(p[1] for p in pts) / n
    sxx = sum((p[0] - tm) ** 2 for p in pts)
    if sxx <= 0:
        return 0.0
    return sum((p[0] - tm) * (p[1] - vm) for p in pts) / sxx


class UltrasonicDetector:
    def __init__(self) -> None:
        self.reset()

    def reset(self) -> None:
        self.range = Range()
        self._hist: deque[tuple[float, float]] = deque()
        self.range_rate_mm_s: float | None = None  # negative = closer
        self.near = False
        self.clear = False
        self.approaching = False
        self._known = False  # something has been seen, or nothing for long enough to say so
        self._neg_n = 0
        self._rel_n = 0
        self._last_approach_ev: float | None = None

    @property
    def distance_mm(self) -> float | None:
        return self.range.mm

    @property
    def approach_mm_s(self) -> float | None:
        """Closing speed, positive when something gets closer (as BodyState)."""
        return None if self.range_rate_mm_s is None else -self.range_rate_mm_s

    def feed(self, t: float, distance_mm: float | None, fresh: bool = True) -> list[PerceptEvent]:
        """One telemetry sample; ``fresh``: its distance is a new reading."""
        r = self.range
        r.feed(t, distance_mm, fresh)
        ev: list[PerceptEvent] = []
        at = {"reason": "no_echo"} if r.mm is None else {"distance_mm": round(r.mm, 1)}
        if r.near and not self.near:
            ev.append(PerceptEvent(t, "near", at))
        if r.clear and not self.clear and self._known:
            ev.append(PerceptEvent(t, "clear", at))
        self.near, self.clear = r.near, r.clear
        self._known = self._known or r.mm is not None or r.clear
        if r.mm is None:
            self._hist.clear()
            self.range_rate_mm_s = None
            self.approaching = False
            self._neg_n = self._rel_n = 0
        elif r.renewed:
            if self._hist and abs(r.mm - self._hist[-1][1]) > P.LOOP_RANGE_JUMP_MM:
                self._hist.clear()
            self._hist.append((t, r.mm))
            while t - self._hist[0][0] > P.LOOP_RANGE_SPEED_WINDOW_S:
                self._hist.popleft()
            enough = len(self._hist) >= P.LOOP_RANGE_SPEED_MIN_POINTS
            self.range_rate_mm_s = _slope(self._hist) if enough else None
            ev.extend(self._approach_step(t, r.mm))
        return ev

    def _approach_step(self, t: float, f: float) -> list[PerceptEvent]:
        r = self.range_rate_mm_s
        if r is not None and r < P.LOOP_RANGE_APPROACH_MM_S and f <= P.LOOP_RANGE_APPROACH_MAX_MM:
            self._neg_n += 1
        else:
            self._neg_n = 0
        if not self.approaching:
            if self._neg_n >= P.LOOP_RANGE_APPROACH_READINGS:
                self.approaching = True
                self._rel_n = 0
                last = self._last_approach_ev
                if last is None or t - last >= P.LOOP_RANGE_APPROACH_COOLDOWN_S:
                    self._last_approach_ev = t
                    return [PerceptEvent(t, "approaching", {"distance_mm": round(f, 1),
                                                            "speed_mm_s": round(-r, 1)})]
            return []
        if r is None or r > P.LOOP_RANGE_APPROACH_RELEASE_MM_S:
            self._rel_n += 1
            if self._rel_n >= P.LOOP_RANGE_APPROACH_READINGS:
                self.approaching = False
        else:
            self._rel_n = 0
        return []
