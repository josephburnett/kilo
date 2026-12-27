"""The walk's floor recordings: what the walk does on the floor, folded by its cycle.

    PYTHONPATH=mind python mind/tests/walkstudy.py [FILE ...]

The heading and the travel of every walk are kilo.logs.walks's; the engine's walks in the virtual body are
mind/tests/enginejudge.py's (the judge).
"""

from __future__ import annotations

import argparse
import math
import os
import statistics
import sys
from collections import defaultdict


# ---- the floor --------------------------------------------------------------------------------------

def floor(paths) -> None:
    """The recorded walks (pattern walk, straight forward, after 0.8 s at a speed), folded by the walk's
    cycle (LB lifts after a four-foot tick); duplicates (runs copied into several files) once."""
    from kilo.logs import flight
    from kilo.logs import walkrec as W
    seen, cyc, runs = set(), defaultdict(list), defaultdict(dict)
    for path in paths:
        try:
            s = flight.load(path)
        except Exception:  # noqa: BLE001 - a file that is not a recording
            continue
        for run in s.runs:
            if run.kind != "walk":
                continue
            w = flight.walk_of(s, run)
            segs = [(k, r and (r["gait"], W.way(r), r["speed"], r["steer"], r["pending"])) for k, r in w.settings()]
            if not any(r and r[0] == "walk" for _, r in segs):
                continue
            rows = W.tick_table(w)
            key = (rows[0]["tick"] if rows else 0, len(rows))
            if key in seen:
                continue
            seen.add(key)
            leads = [r["lead_ms"] for r in rows if r["lead_ms"] is not None]
            q = [r["pose_queued"] for r in rows if r["mode"] == "STREAM" and r["pose_queued"] is not None]
            runs[os.path.basename(path)] = {
                **{k: (w.one("WALK_END") or {}).get(k, "?") for k in ("holds", "catches", "underruns")},
                "lead": (min(leads), max(leads)) if leads else None, "queued": (min(q), max(q)) if q else None}
            by = {r["tick"]: r for r in rows}

            def label(k: int):
                lab = None
                for i, sg in enumerate(segs):
                    end = segs[i + 1][0] if i + 1 < len(segs) else 1 << 30
                    if sg[0] + 40 <= k < end and sg[1] and not sg[1][4]:
                        lab = sg[1]
                return lab
            starts = [b["tick"] for a, b in zip(rows, rows[1:]) if b["lifting"] == "LB" and a["lifting"] == "none"]
            for c0, c1 in zip(starts, starts[1:]):
                lab = label(c0)
                if (lab is None or lab[0] != "walk" or lab[1] != "forward" or lab[3]
                        or label(c1) != lab or c1 - c0 not in (24, 48)):
                    continue
                seg = [by.get(c0 + i) for i in range(c1 - c0)]
                if all(r is not None and r["meas_roll"] is not None for r in seg):
                    cyc[(lab[2], c1 - c0)].append(seg)
    print("runs with the walk:")
    for k, v in runs.items():
        print(f"  {k}: holds {v['holds']} catches {v['catches']} underruns {v['underruns']} "
              f"FEET lead {v['lead']} ms, queued {v['queued']} ticks")
    for (v, period), cs in sorted(cyc.items()):
        n = len(cs[0])
        print(f"\nwalk forward {v:.0f} mm/s, {len(cs)} cycles of {period} ticks (tick 0: LB lifts)")
        print("  legs up   " + " ".join(f"{(r['lifting'] or '-'):>5s}" for r in cs[0]))
        for key in ("meas_roll", "meas_pitch", "rate_roll", "rate_pitch"):
            mean = [statistics.mean(c[i][key] for c in cs) for i in range(n)]
            print(f"  {key:9s} " + " ".join(f"{m:+5.1f}" for m in mean))
        p2r = [max(r["meas_roll"] for r in c) - min(r["meas_roll"] for r in c) for c in cs]
        p2p = [max(r["meas_pitch"] for r in c) - min(r["meas_pitch"] for r in c) for c in cs]
        rr = [max(abs(r["rate_roll"]) for r in c) for c in cs]
        rms = [math.sqrt(sum(r["rate_roll"] ** 2 + r["rate_pitch"] ** 2 for r in c) / n) for c in cs]
        print(f"  per cycle: roll swing {statistics.mean(p2r):.2f}° (sd {statistics.pstdev(p2r):.2f}), pitch swing "
              f"{statistics.mean(p2p):.2f}°, fastest roll {statistics.mean(rr):.0f}°/s, rate rms "
              f"{statistics.mean(rms):.1f}°/s; the plan predicted a flat body (0° of roll)")


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("files", nargs="*", help="recordings (default: every one in data/)")
    a = ap.parse_args(argv)
    from kilo.measure.score import default_files

    floor(a.files or default_files())
    return 0


if __name__ == "__main__":
    sys.exit(main())
