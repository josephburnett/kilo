"""How far off what is ahead of him is: the Python reference of kernel/mind/perception/range.h.

The one filter of the distance sensor and the zones the percepts use (near, clear); the guard's zones are
the kernel's alone. The numbers are the model's (spec ``[loops.range]``, which says what each is).

``feed(t, mm, fresh)`` takes every telemetry sample: only fresh readings count; ``None``, 0 (the body's "no
echo") and anything beyond the sensor's range are no reading. The range is the median of the readings of a
short window (of two, the farther), and needs two of them, so one short echo never acts. It is lost after a
while without a reading, except right after something near: then no echo means closer than the sensor
measures, and the range holds. The laptop does not know where the floor is in view (the kernel's guard does).
"""

from __future__ import annotations

from kilo.protocol import kilo_protocol as P


class Range:
    def __init__(self) -> None:
        self._pts: list[tuple[float, float]] = []
        self.mm: float | None = None
        self.near = False
        self.clear = False
        self.renewed = False  # the last feed brought a new reading into the range
        self._hold_until: float | None = None
        self._seen_t: float | None = None  # the last reading (before any: the first feed)

    def feed(self, t: float, mm: float | None, fresh: bool = True) -> None:
        if self._seen_t is None:
            self._seen_t = t
        self._filter(t, mm, fresh)
        if self.mm is None:
            self.near = False
            if t - self._seen_t >= P.LOOP_RANGE_CLEAR_NO_ECHO_S:
                self.clear = True
            return
        self.near = self.mm < P.LOOP_RANGE_NEAR_MM or (self.near and self.mm <= P.LOOP_RANGE_NEAR_EXIT_MM)
        self.clear = self.mm >= P.LOOP_RANGE_CLEAR_EXIT_MM if self.clear else self.mm > P.LOOP_RANGE_CLEAR_MM

    def _filter(self, t: float, mm: float | None, fresh: bool) -> None:
        self.renewed = False
        self._pts = [p for p in self._pts if t - p[0] <= P.LOOP_RANGE_WINDOW_S]
        reading = fresh and mm is not None and 0 < mm <= P.LOOP_RANGE_MAX_MM
        if reading:
            self._hold_until = None
            self._seen_t = t
            self._pts = [*self._pts[-2:], (t, float(mm))]
        elif fresh and self._hold_until is None and self.mm is not None and self.mm < P.LOOP_RANGE_NEAR_MM:
            self._hold_until = t + P.LOOP_RANGE_CLOSE_HOLD_S
        if self._hold_until is not None and t >= self._hold_until:
            self._hold_until = None
        if len(self._pts) >= P.LOOP_RANGE_MIN_READINGS:
            v = sorted(p[1] for p in self._pts)
            self.mm = v[len(v) // 2]  # of two, the farther: both must be close
            self.renewed = reading
        elif self._hold_until is None and (
                not self._pts or (self.mm is not None and t - self._pts[-1][0] > P.LOOP_RANGE_STALE_S)):
            self.mm = None
