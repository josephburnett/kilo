"""Sight, read back from a recording: the camera's frames, the stages' timing, what was not kept, and the pictures.

    python -m kilo.logs pictures FILE.krec [--against OTHER.krec] [--json]
    python -m kilo.logs pictures FILE.krec --export [--out DIR] [--kind raw|half|reduced]

The report: how many frames came and how many the worker missed; how many of the pictures' motions (MOTION) can be
used and what was wrong with the others; the points he followed, a picture over all pictures and over those that could
be used, and the pictures that could not, by reason; the light (SIGHT_LIGHT, LIGHT_RESIDUAL, EXPOSE, EXPOSURE_SET: how bright
the pictures were, how long the sensor gathered light for them, its gain and how often a picture came, what the mind asked
of it and what came of each write, how far the brightness was from what the setting should have given, and after how many
pictures a setting showed); how the sensor's registers read (EXPOSURE) and how long it took to ask it; each stage's runs, its time against its budget
(protocol/streams.toml [stages]) and the runs it skipped, by reason; the pictures there was no room for; and whether the
mind's loop is slower for it (the LOOP record: the seconds with stages running against the seconds without, or
against another recording's).

--export writes the pictures as PNG files outside the repository (default ~/kilo-logs/camera/<recording>/): the
repository's recordings hold only the pictures' digests, so the bytes come from the store (kilo.private).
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
    return {"pictures": f["pictures"], "used": f["used"], "tracks_mean": None if f["tracks"] is None else round(f["tracks"], 1),
            "tracks_all_mean": round(f["tracks_all"], 1), "begun": sum(t.begun for t in ts),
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


def _spread(v: list[float], places: int = 1) -> list[float] | None:
    """The tenth, the middle and the nine-tenths of them."""
    return [round(float(x), places) for x in np.percentile(v, [10, 50, 90])] if len(v) else None


def light(s: flight.Stream) -> dict[str, Any] | None:
    """The light of the pictures and what the camera was set to. From SIGHT_LIGHT where the recording has it (the exposure,
    gain and frame in force for each picture, as the loop of [loops.light] holds them), with what the loop asked (EXPOSE),
    what came of each write (EXPOSURE_SET) and what was left (LIGHT_RESIDUAL). An older recording: the brightness of POINTS
    and the registers as EXPOSURE read them, the sensor's own choice. None: neither."""
    ls = s.records("SIGHT_LIGHT")
    if not ls:
        ps = s.records("POINTS")
        said = [e for e in events.exposures(s) if e.shutter_ms is not None]
        if not ps:
            return None
        return {"by": "the sensor's own automatics", "pictures": len(ps), "level": _spread([p["level"] for p in ps], 0),
                "exposure_ms": [round(f(e.shutter_ms for e in said), 2) for f in (min, max)] if said else None,
                "gain": [round(f(e.gain for e in said), 2) for f in (min, max)] if said else None}
    F = P.LightFlags
    known = [x for x in ls if x["lines"]]
    ms = [x["lines"] * x["line_ns"] / 1e6 for x in known]
    period = [x["frame_lines"] * x["line_ns"] / 1e6 for x in known if x["frame_lines"]]
    own = float(P.MODEL_CAMERA_FRAME_LINES)
    sets = Counter(P.ExposeResult(r["result"]).name for r in s.records("EXPOSURE_SET"))
    res = s.records("LIGHT_RESIDUAL")
    off = [r["level"] / 16 for r in res]  # (grey levels; the noises too)
    noise = [x["noise"] / 16 for x in ls if x["noise"] != 0xFFFF]
    noise_off = [r["noise"] / 16 for r in res if r["noise"] != 0x7FFF]
    by_hand = sum(bool(x["flags"] & F.BY_HAND) for x in ls)
    return {"by": "the mind" if by_hand * 2 > len(ls) else "the sensor's own automatics", "pictures": len(ls), "by_hand": by_hand,
            "level": _spread([x["level"] for x in ls], 0), "bright": _spread([x["bright"] for x in ls], 0),
            "clipped": sum(bool(x["flags"] & F.CLIPPED) for x in ls), "at_most": sum(bool(x["flags"] & F.MOST) for x in ls),
            "exposure_ms": _spread(ms, 2), "gain": _spread([x["gain"] for x in known], 2),
            "between_ms": _spread(period, 1),
            "frames_long": {str(k): sum(round(x["frame_lines"] / own) == k for x in known if x["frame_lines"]) for k in (1, 2, 4)},
            "still": sum(bool(x["flags"] & F.STILL) for x in ls), "turn_px_s": _spread([x["turn"] for x in ls if x["flags"] & F.TURN], 0),
            "may_dps": _spread([x["may"] for x in ls if x["may"]], 0), "needs_ms": _spread([x["needs"] * 16 / 1000 for x in ls if x["needs"]], 1),
            "asked": dict(Counter(P.LightWhy(r["why"]).name for r in s.records("EXPOSE")).most_common()), "sets": dict(sets),
            "residual": {"pictures": len(off), "rms": round(float(np.sqrt(np.mean(np.square(off)))), 2) if off else None,
                         "lag_pictures": dict(sorted(Counter(r["lag"] for r in res if r["lag"] != 0xFF).items())),
                         "deaf_most": max((r["deaf"] for r in res), default=0)},
            "noise": {"pictures": len(noise), "measured": _spread(noise, 2), "model": _spread([e["noise"] / 16 for e in s.records("LIGHT_EXPECTED")], 2),
                      "less_model_rms": round(float(np.sqrt(np.mean(np.square(noise_off)))), 2) if noise_off else None}}


def unused(s: flight.Stream) -> dict[str, int]:
    """The pictures no new corners were taken from, by reason (POINTS say: too dark, or smeared past `points`' bound; tracks are
    followed through more smear than that, and the pictures they were not followed in are tracks()' `says`)."""
    return dict(Counter(P.TracksSay(p["say"]).name for p in s.records("POINTS") if p["say"] != P.TracksSay.OK).most_common())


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
            "stages": stages(s), "motion": motion(s), "tracks": tracks(s), "light": light(s), "unused": unused(s),
            "exposure": exposed, "exposure_none": none, "receiver": receiver(s),
            "pictures": pics,
            "shed": {k: {"count": n, "why": why.get(k, [])} for k, n in shed.items()},
            "loop_with": loop(s, True), "loop_without": loop(against) if against is not None else loop(s, False)}


def light_text(x: dict[str, Any] | None, unused: dict[str, int], lead: str = "light       ") -> list[str]:
    """The light's lines of a report (this one's, and `kilo.logs sight`'s)."""
    if x is None:
        return []
    three = lambda v, unit="": "not known" if v is None else f"{v[1]:g}{unit} (a tenth under {v[0]:g}, a tenth over {v[2]:g})"  # noqa: E731
    out = [f"{lead}{x['pictures']} pictures, set by {x['by']}: brightness {three(x['level'])} of 255"
           + (f"; no new corners taken from: {', '.join(f'{n} {k.lower()}' for k, n in unused.items())}" if unused else "; new corners taken from every one")]
    if "frames_long" not in x:
        if x["exposure_ms"]:
            out.append(f"{lead}the sensor gathered light for {x['exposure_ms'][0]:g} to {x['exposure_ms'][1]:g} ms, gain {x['gain'][0]:g} to {x['gain'][1]:g}")
        return out
    long = x["frames_long"]
    out.append(f"{lead}gathered for {three(x['exposure_ms'], ' ms')}, gain {three(x['gain'])}; a picture every {three(x['between_ms'], ' ms')}: "
               f"{long['1']} at the frame's own length, {long['2']} at twice, {long['4']} at four times; {x['still']} with him still; "
               f"{x['clipped']} clipped, {x['at_most']} with nothing more to give")
    out.append(f"{lead}he may turn at {three(x['may_dps'], ' deg/s')} (a picture needs {three(x['needs_ms'], ' ms')} of light while he turns)")
    asked = ", ".join(f"{n} {k.lower()}" for k, n in x["asked"].items()) or "none"
    sets = ", ".join(f"{n} {k.lower()}" for k, n in x["sets"].items()) or "none"
    out.append(f"{lead}settings asked: {asked}; writes to the sensor: {sets}")
    r, n = x["residual"], x["noise"]
    lags = ", ".join(f"{c} after {k}" for k, c in r["lag_pictures"].items()) or "no step seen"
    out.append(f"{lead}brightness less what the setting should have given: {r['rms']} grey levels rms over {r['pictures']} pictures; a step "
               f"showed, in pictures after it was asked: {lags} (the model: {P.LOOP_LIGHT_LAG_PICTURES}); {r['deaf_most']} in a row not answered at most")
    if n["pictures"]:
        out.append(f"{lead}noise between two still pictures: {three(n['measured'])} grey levels in {n['pictures']} pairs; the model has "
                   f"{three(n['model'])} (LIGHT_EXPECTED, every picture); measured less the model's: {n['less_model_rms']} rms")
    return out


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
        out.append(f"tracks      {t['pictures']} pictures: {t['tracks_all_mean']} tracks a picture over all of them, {t['tracks_mean']} over the "
                   f"{t['used']} that could be used ({t['points_mean']} new corners found); {t['begun']} begun, "
                   f"{t['dropped']} dropped, a track seen in {t['seen_pictures_middle']} pictures (the middle one); {t['marked']} marked as moving "
                   f"otherwise than the turn; said: " + ", ".join(f"{k} {v}" for k, v in t["says"].items())
                   + f"; smeared {t['smeared_px_most']} px at most")
    out += light_text(r["light"], r["unused"])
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
