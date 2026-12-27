"""The board's battery reading replayed from its raw counts (BATTERY_RAW), and held against what it reported.

The board turns each ADC sample of the pack into TELEMETRY ``batt_mv`` in two steps (body/src/core/battery.cpp,
its numbers spec [board_battery]): scaled for how far its own supply has sagged, then filtered. ``replay`` does
the same steps, in the same whole numbers, over a recording's BATTERY_RAW frames, so a recording shows the pack
before the filter and whether the filter did what it should. The scale is the spec's ``mv_per_64``: a board
whose stored one differs reads off by that share.
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Any

from kilo.protocol import kilo_protocol as P

# A recording that starts after the board did does not have the filter's start: compared from this long in
# (five of its time constants), and again after a gap in the samples.
SETTLE_S = -5 * P.BOARD_BATTERY_SAMPLE_TICKS * P.TICK_MS / 1000 / math.log(1 - 2.0 ** -P.BOARD_BATTERY_FILTER_SHIFT)


@dataclass
class Sample:
    t_us: int
    tick: int
    mv: int           # the pack, scaled for the supply, not filtered
    batt_mv: int      # ...filtered: what TELEMETRY batt_mv then is
    settled: bool     # SETTLE_S of samples without a gap behind it


def replay(raws: list[tuple[int, Any]]) -> list[Sample]:
    """battery_supply and battery_sample over (t_us, BATTERY_RAW)."""
    out: list[Sample] = []
    filt = None          # filtered mV x 2
    bg = bg_min = seen = cut = run = 0
    no_battery = False
    last = None
    for t, m in raws:
        run = run + 1 if last is not None and (m.tick - last) & 0xFFFF == P.BOARD_BATTERY_SAMPLE_TICKS else 0
        last = m.tick
        if m.supply_counts:
            x = m.supply_counts << 4
            if seen < P.BOARD_BATTERY_SUPPLY_SETTLE:
                seen += 1
                bg = x
            else:
                bg += (x - bg) >> P.BOARD_BATTERY_SUPPLY_FILTER_SHIFT
                bg_min = min(bg_min or bg, bg)
                ref = bg_min + P.BOARD_BATTERY_SUPPLY_SLACK_Q4
                cut = 1024 - (ref << 10) // bg if bg > ref else 0
        mv = (m.pack_counts * P.BOARD_BATTERY_MV_PER_64 + 32) >> 6
        mv -= (mv * cut) >> 10
        filt = mv << 1 if filt is None else filt + (((mv << 1) - filt) >> P.BOARD_BATTERY_FILTER_SHIFT)
        if mv > P.BOARD_BATTERY_NO_BATTERY_ABOVE_MV if no_battery else mv < P.BOARD_BATTERY_NO_BATTERY_BELOW_MV:
            no_battery = not no_battery
            filt = mv << 1
        out.append(Sample(t, m.tick, mv, (filt + 1) >> 1,
                          run * P.BOARD_BATTERY_SAMPLE_TICKS * P.TICK_MS / 1000 >= SETTLE_S))
    return out


def against_reported(s: Any) -> tuple[int, float, float] | None:
    """(readings compared, the rms and the largest of reported less replayed, mV) over a recording; None when it
    has no BATTERY_RAW (a board older than it) or none long enough to compare."""
    samples = replay([(f.t_us, f.msg) for f in s.frames if f.direction == "rx" and isinstance(f.msg, P.BatteryRaw)])
    off, k = [], 0
    for _, m in s.telemetry():
        # the sample this reading was made from: the last at or before its tick
        while k + 1 < len(samples) and 0 <= ((m.tick - samples[k + 1].tick) & 0xFFFF) < 0x8000:
            k += 1
        if k < len(samples) and samples[k].settled and ((m.tick - samples[k].tick) & 0xFFFF) < P.BOARD_BATTERY_SAMPLE_TICKS:
            off.append(int(m.batt_mv) - samples[k].batt_mv)
    if not off:
        return None
    return len(off), math.sqrt(sum(x * x for x in off) / len(off)), float(max(off, key=abs))
