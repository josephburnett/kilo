"""Sight, read back from a recording: the camera's frames, the stages' timing, what was not kept, and the pictures.

    python -m kilo.logs pictures FILE.krec [--against OTHER.krec] [--json]
    python -m kilo.logs pictures FILE.krec --export [--out DIR] [--kind raw|half|reduced]

The report: how many frames came and how many the worker missed; how many of the pictures' motions (MOTION) can be
used and what was wrong with the others; how the sensor exposed (EXPOSURE: how long a line gathers light, so how far a
moving picture smears, and the gain) and how long it took to ask it; each stage's runs, its time against its budget
(protocol/streams.toml [stages]) and the runs it skipped, by reason; the pictures there was no room for; and whether the
mind's loop is slower for it (the LOOP record: the seconds with stages running against the seconds without, or
against another recording's).

--export writes the pictures as PNG files outside the repository (default ~/kilo-logs/camera/<recording>/): the
repository's recordings hold only the pictures' digests, so the bytes come from the picture store (kilo.private).
"""

from __future__ import annotations

import argparse
import ctypes as C
import json
import math
import sys
from collections import Counter
from pathlib import Path
from statistics import mean
from typing import Any

import numpy as np

from kilo import camera, core, private
from kilo.logs import events, flight
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STAGES

KINDS = {"reduced": P.WalkRecord.REDUCED, "half": P.WalkRecord.HALF, "raw": P.WalkRecord.RAW}


def stages(s: flight.Stream) -> dict[str, dict[str, Any]]:
    out: dict[str, dict[str, Any]] = {}
    by: dict[str, list[events.TimingEvent]] = {}
    for t in events.timings(s):
        by.setdefault(t.stage, []).append(t)
    for name, ts in by.items():
        took = [t.took_us for t in ts if t.ran]
        out[name] = {"runs": len(took), "mean_us": round(mean(took)) if took else None, "worst_us": max(took, default=None),
                     "budget_us": STAGES[name].budget_us, "over": sum(t.result == "OVERRAN" for t in ts),
                     "skipped": dict(Counter(t.result for t in ts if not t.ran))}
    return out


def loop(s: flight.Stream, busy: bool | None = None) -> dict[str, Any] | None:
    """The loop's seconds: all, or only those in which stages ran (busy True) or did not. Light sleep left out."""
    seen = {t.t_us // 1_000_000 for t in events.timings(s) if t.ran}
    ls = [x for x in events.loops(s) if not x.light_sleep and x.work_mean_us is not None
          and (busy is None or (x.t_us // 1_000_000 in seen or x.t_us // 1_000_000 - 1 in seen) == busy)]
    if not ls:
        return None
    return {"seconds": len(ls), "period_mean_us": round(mean(x.period_mean_us for x in ls)),
            "period_worst_us": max(x.period_max_us for x in ls), "work_mean_us": round(mean(x.work_mean_us for x in ls)),
            "work_worst_us": max(x.work_max_us for x in ls)}


def motion(s: flight.Stream) -> dict[str, Any]:
    """The pictures' own motion: how many were worked out, and how many can be used; the others by their doubt."""
    ms = [r.rec for r in s.of(P.WalkRecord.MOTION)]
    return {"pairs": len(ms), "used": sum(m.quality > 0 for m in ms),
            "doubts": dict(Counter(P.MotionDoubt(m.doubt).name for m in ms if m.quality == 0).most_common())}


def followed(s: flight.Stream) -> dict[str, Any] | None:
    """The points he followed, counted by the core library (kernel/host/core/tracks.h kl_tracks). None: no TRACKS."""
    out = core.struct("kl_tracks")()
    if not core.lib().kl_tracks_of(s.rec._h, C.byref(out)):
        return None
    return {k: None if isinstance(v, float) and math.isnan(v) else v for k, v in core.as_dict(out).items()}


def tracks(s: flight.Stream) -> dict[str, Any] | None:
    """The points he followed (followed()), and what TRACKS and POINTS say besides: why there were none, how many are marked,
    how far a picture was smeared. None: none recorded."""
    if (f := followed(s)) is None:
        return None
    ts = [r.rec for r in s.of(P.WalkRecord.TRACKS)]
    ps = [r.rec for r in s.of(P.WalkRecord.POINTS)]
    return {"pictures": f["pictures"], "tracks_mean": None if f["tracks"] is None else round(f["tracks"], 1), "begun": sum(t.begun for t in ts),
            "dropped": sum(t.dropped for t in ts), "says": dict(Counter(P.TracksSay(t.say).name for t in ts).most_common()),
            "seen_pictures_middle": f["life"], "marked": sum(bin(b).count("1") for t in ts for b in t.moved),
            "points_mean": round(mean(p.n for p in ps), 1) if ps else None,
            "smeared_px_most": round(max((p.blur for p in ps if p.blur != 0xFFFF), default=0) / 16, 1) if ps else None}


def exposure(s: flight.Stream) -> dict[str, Any] | None:
    """The sensor's own exposure: its least and most over the recording. None: no EXPOSURE in it (report() says why not):
    how it exposed is not known, and nothing is made up for it."""
    es = events.exposures(s)
    if not es:
        return None
    said = [e for e in es if e.shutter_ms is not None]
    return {"changes": len(es) - 1, "unanswered": len(es) - len(said),
            "shutter_ms": [round(f(e.shutter_ms for e in said), 2) for f in (min, max)] if said else None,
            "gain": [round(f(e.gain for e in said), 2) for f in (min, max)] if said else None,
            "took_worst_us": max(e.took_us for e in es)}


def receiver(s: flight.Stream) -> dict[str, Any] | None:
    """What the camera's receiver had counted by the last of CAMERA_COUNTERS (since the boot began). None: not recorded."""
    cs = s.records("CAMERA_COUNTERS")
    return {k: v for k, v in cs[-1].items() if k != "t_us"} if cs else None


def report(s: flight.Stream, against: flight.Stream | None = None) -> dict[str, Any]:
    fr = events.frames(s)
    missed = fr[-1][1] - fr[0][1] + 1 - len(fr) if fr else 0
    gaps = [b[0] - a[0] for a, b in zip(fr, fr[1:]) if b[1] == a[1] + 1]
    shed: dict[str, int] = {}
    why: dict[str, list[str]] = {}
    for e in events.sheds(s):
        shed[e.kind] = e.count
        if e.why != "RECORDED_AGAIN" and e.why not in why.setdefault(e.kind, []):
            why[e.kind].append(e.why)
    pics = {}
    for name, kind in KINDS.items():
        ps = events.pictures(s, kind)
        pics[name] = {"pictures": len(ps), "whole": sum(p.whole for p in ps), "bytes": sum(p.bytes for p in ps)}
    exposed, none = exposure(s), None
    if fr and exposed is None:  # its format is from before EXPOSURE; he should have recorded it; or no change in this stretch
        none = "BEFORE" if not s.rec.says["senses"] else "MISSING" if s.rec.must_sense else "NO_CHANGE"
    return {"frames": len(fr), "missed": missed, "between_ms": round(mean(gaps) / 1000, 2) if gaps else None,
            "stages": stages(s), "motion": motion(s), "tracks": tracks(s), "exposure": exposed, "exposure_none": none, "receiver": receiver(s),
            "pictures": pics,
            "shed": {k: {"count": n, "why": why.get(k, [])} for k, n in shed.items()},
            "loop_with": loop(s, True), "loop_without": loop(against) if against is not None else loop(s, False)}


def report_text(r: dict[str, Any], against: str = "") -> str:
    if not r["frames"] and not r["stages"]:
        return "no camera frame in this recording"
    out = [f"frames      {r['frames']}" + (f", one every {r['between_ms']} ms" if r["between_ms"] else "")
           + f"; {r['missed']} the worker did not get to"]
    for n, st in r["stages"].items():
        skipped = ", ".join(f"{k.removeprefix('SKIPPED_').lower()} {v}" for k, v in st["skipped"].items()) or "none"
        out.append(f"stage       {n}: {st['runs']} runs, mean {st['mean_us']} us, worst {st['worst_us']} us of "
                   f"{st['budget_us']}; {st['over']} over; skipped: {skipped}")
    if (m := r["motion"])["pairs"]:
        out.append(f"motion      {m['pairs']} pictures against the one before: {m['used']} to be used; not: "
                   + (", ".join(f"{k} {v}" for k, v in m["doubts"].items()) or "none"))
    if (t := r["tracks"]) is not None:
        out.append(f"tracks      {t['pictures']} pictures, {t['tracks_mean']} tracks each ({t['points_mean']} new corners found); {t['begun']} begun, "
                   f"{t['dropped']} dropped, a track seen in {t['seen_pictures_middle']} pictures (the middle one); {t['marked']} marked as moving "
                   f"otherwise than the turn; said: " + ", ".join(f"{k} {v}" for k, v in t["says"].items())
                   + f"; smeared {t['smeared_px_most']} px at most")
    if (c := r["receiver"]) is not None:
        out.append(f"receiver    {c['frames']} whole frames since the boot, {c['dropped']} dropped, {c['short_frames']} short, "
                   f"{c['rx_errors']} errors; the longest interrupt {c['isr_max_us']} us")
    if (e := r["exposure"]) is None:
        out.append("exposure    " + {"BEFORE": "not recorded: the recording is from before it was", "MISSING": "MISSING: he records it, and "
                                     "there is none", "NO_CHANGE": "no change in this stretch"}.get(r["exposure_none"], "none"))
    else:
        out.append("exposure    " + ("{} to {} ms, gain {} to {}".format(*e["shutter_ms"], *e["gain"]) if e["shutter_ms"] else
                                      "the sensor never answered")
                   + f"; {e['changes']} changes, {e['unanswered']} not answered; asked in at most {e['took_worst_us']} us of "
                   f"{P.LOOP_SIGHT_EXPOSURE_US}")
    for n, p in r["pictures"].items():
        out.append(f"pictures    {n}: {p['pictures']} ({p['whole']} whole), {p['bytes'] / 1e6:.1f} MB")
    for k, e in r["shed"].items():
        out.append(f"NOT KEPT    {k}: {e['count']} since boot ({', '.join(e['why']) or 'before this stretch'})")
    a, b = r["loop_with"], r["loop_without"]
    for name, x in (("with sight", a), (against or "without", b)):
        if x is not None:
            out.append(f"loop        {name}: {x['seconds']} s, period mean {x['period_mean_us']} us, worst "
                       f"{x['period_worst_us']} us; work mean {x['work_mean_us']} us, worst {x['work_worst_us']} us")
    if a is None or b is None:
        out.append("loop        nothing to compare with: every second is of one kind (--against another recording)")
    else:
        out.append(f"loop        the work of a pass is {a['work_mean_us'] - b['work_mean_us']:+d} us with sight "
                   f"(worst {a['work_worst_us'] - b['work_worst_us']:+d} us)")
    return "\n".join(out)


def image(p: events.PictureEvent, data: bytes) -> np.ndarray:
    if p.format == "GREY8":
        return np.frombuffer(data, np.uint8).reshape(p.height, p.width)
    return camera.to_rgb(camera.unpack(data, p.width, p.height))


def export(s: flight.Stream, out: Path, kinds: list[str], store: private.Store) -> tuple[int, int]:
    """Every whole picture of the kinds as out/<kind>-<seq>.png; how many, and how many could not be (a part
    missing here, or in the store)."""
    camera.check_outside_repo(out)
    done = bad = 0
    boots = [b.boot for b in s.blocks]
    for name in kinds:
        for p in events.pictures(s, KINDS[name]):
            if not p.whole:
                bad += 1
                continue
            try:
                data = p.data(lambda sha: next_of(store, boots, sha))
            except private.Missing:
                bad += 1
                continue
            camera.write_png(out / f"{name}-{p.seq:07d}.png", image(p, data))
            done += 1
    return done, bad


def next_of(store: private.Store, boots: list[int], sha: bytes) -> bytes:
    """The bytes from the first of the recording's boots that has them (it is of one boot, but for the blocks
    from before the card gave him its number: 0)."""
    for b in dict.fromkeys(boots):
        try:
            return store.get(b, sha)
        except private.Missing:
            continue
    raise private.Missing(f"sha256 {sha.hex()[:12]}.. is not in {store.root}")


def main(args: argparse.Namespace) -> int:
    try:
        s = flight.load(args.file) if args.export else private.load_room(args.file)
        against = flight.load(args.against) if args.against else None
        if args.export:
            out = camera.check_outside_repo(args.out or camera.DEFAULT_DIR / Path(args.file).stem)
            done, bad = export(s, out, [args.kind] if args.kind else list(KINDS), private.Store())
            print(f"{done} pictures -> {out}" + (f"; {bad} not whole, or not in {private.STORE_DIR}" if bad else ""))
            return 0
    except (OSError, ValueError) as e:
        print(f"pictures: {e}", file=sys.stderr)
        return 1
    r = report(s, against)
    print(json.dumps(r, indent=1) if args.json else report_text(r, Path(args.against).name if args.against else ""))
    return 0
