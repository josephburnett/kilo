"""A trick run from the flight recorder (kilo.logs.flight): what the trick did against what the model expected, and
the metrics of the run.

``kilo runs --host --fetch N`` writes a ``.krec`` per run and prints this
analysis for a trick; ``kilo log trick FILE [--csv OUT] [--json] [--plot
OUT.png]`` prints it again (``kilo log run FILE`` picks walk or trick).

What it reads of a trick, by the run's id (protocol/wire.toml "The typed records"; a recording from before them gives
the same through the one reader): its PLAY records (kilo.logs.events), the keyframes' times (PLAY_FRAME) counted from
its start on the body (PLAY_START), each remote key and what became of it, every
TELEMETRY, and every other frame and log line, from 2 s before to 2 s after. After a stop the TELEMETRY is the
landing's, not the keyframes'.

The prediction is the watch's: where the model had him at each reading (EXPECTED), and how far off he was (RESIDUAL);
in a recording without them what the replay makes of its keys (kilo.logs.watch). Pitch here is NOSE UP + (TELEMETRY's
own is nose DOWN +), roll TELEMETRY's (right side up +); an error is measured - expected. Before the play, after a stop
and where the model says nothing there is none.

Metrics (``analyze``): per keyframe the measured and predicted pitch (and
roll, when predicted) at its end, the mean and largest error over its move and hold; the largest pitch
and roll rates (the IMU's, deg/s) and when; the tip-over onset: the first
time the error stays beyond ``threshold_deg`` (default 8) for ``onset_s``
(default 0.2 s), or the roll beyond it, with the time, the keyframe and the
direction (back: more nose up than the model, forward: less, left/right:
rolled); the lowest battery; how it ended and, if a key stopped it, which.
"""

from __future__ import annotations

import csv
import functools
import json
import math
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from kilo.logs import events, flight, proto2
from kilo.protocol import kilo_protocol as P
from kilo.tricks.model import REPEAT_FOREVER as FOREVER, phase_ticks, play_order

TICK_US = P.TICK_MS * 1000
A16 = 16.0
THRESHOLD_DEG = 8.0
ONSET_S = 0.2

CSV_FIELDS = (
    "t_s", "uptime_s", "since_play_s", "mode", "flags", "keyframe", "keyframe_name", "body_keyframe",
    "nose_up_deg", "pred_nose_up_deg", "err_deg", "pitch_deg", "roll_deg", "rate_pitch_dps", "rate_roll_dps",
    "batt_mv", "dist_mm", "pred_roll_deg", "roll_err_deg",
)


@dataclass
class Keyframe:
    index: int
    name: str
    start_s: float        # from the play
    move_end_s: float
    end_s: float          # the hold's end
    dur: int
    hold: int


@dataclass
class TrickRun:
    run: flight.RunSpan
    stream: flight.Stream
    event: Any = None     # the play as kilo.logs.events reads it (None: a run that is not one: the self-measurement)
    end: dict[str, Any] = field(default_factory=dict)  # how it ended: reason, why, battery_mv ...
    frames: list[dict[str, Any]] = field(default_factory=list)  # its keyframes (PLAY_FRAME)
    loop: tuple[int, int, int] = (0, 0, 0)   # from, to, times more (PLAY_START)
    play_us: int | None = None
    end_us: int | None = None
    stop_us: int | None = None  # stopped by a guard or a key (the landing's keys from here)
    keys: list[tuple[int, str]] = field(default_factory=list)  # (t_us, text)
    telemetry: list[tuple[int, Any]] = field(default_factory=list)
    lo_us: int = 0        # the span's start (CSV times count from it)

    @property
    def name(self) -> str:
        return self.event.trick if self.event is not None else "self-measurement"

    @functools.cached_property
    def expected(self) -> dict[int, Any]:
        """The watch's sample (events.WatchSample) of each reading it compared, by the TELEMETRY's tick."""
        from kilo.logs import watch

        if self.play_us is None or self.event is None:
            return {}
        end = self.end_us if self.end_us is not None else math.inf
        mine = [w for w in events.watch(self.stream) if self.play_us <= w.t_us <= end]
        return {w.tick: w for w in mine or watch.Asked(*self.stream.rec.ask(self.play_us, True)).run()}

    def against(self, t_us: int, m: Any) -> tuple[Any, Any]:
        """(nose up, roll) the model expected at a reading, each with the error: ((deg, deg), (deg, deg)); None where it
        says nothing."""
        w = self.expected.get(m.tick) if self.play_us is not None and t_us >= self.play_us else None
        if w is None or (self.stop_us or self.end_us or t_us) < t_us:
            return None, None
        return ((-w.expected[1], -w.off[1]) if w.predicted[1] else None,
                (w.expected[0], w.off[0]) if w.predicted[0] else None)


def trick_run(s: flight.Stream, run: flight.RunSpan | None = None) -> TrickRun:
    if run is None:
        run = next((r for r in s.runs if r.kind == "trick"), None)
        if run is None:
            raise ValueError("no trick in this recording")
    lo, hi = flight.span_of(s, run)
    part = s.between(lo, hi)
    begin = run.begin_us if run.begin_us is not None else lo
    end = run.end_us if run.end_us is not None else hi
    tr = TrickRun(run=run, stream=part, lo_us=lo)
    e = tr.event = next((p for p in events.plays(s) if p.run == run.id), None)
    if e is not None:
        tr.play_us, tr.stop_us, tr.end_us = e.play_us, e.stop_us, e.end_us
        if e.end_us is not None:
            tr.end = {"reason": e.reason, "elapsed_ms": e.elapsed_ms, "expected_ticks": e.expected_ticks,
                      "battery_mv": e.end_battery_mv, "why": e.why}
    elif m := next(iter(s.records("MEASURE_END", run.id)), None):
        tr.end_us = m["t_us"]
        tr.end = {"reason": P.MeasureEnd(m["reason"]).name, "battery_mv": m["battery_mv"], "why": m["why"]}
    tr.frames = part.records("PLAY_FRAME", run.id)
    for x in part.records("PLAY_START", run.id):
        tr.loop = (x["loop_start"], x["loop_end"], x["repeats"])
    ks = [k for k in events.keys(part) if begin <= k.t_us <= end]
    tr.keys = [(k.t_us, f"{k.grid} (0x{(k.arg or 0) & 0xFF:02X}, {k.label})") for k in ks if k.outcome == "ACCEPTED"]
    if not tr.keys:  # an older mind: the remote's outcomes
        tr.keys = [(k.t_us, f"remote {k.grid} (0x{(k.arg or 0) & 0xFF:02X}, {k.label}){' repeat' if k.repeat else ''}: "
                            f"{k.detail}") for k in ks]
    tr.telemetry = part.telemetry()
    return tr


def keyframes(tr: TrickRun) -> list[Keyframe]:
    """The keyframes in play order with their times from the play (a move
    of phase_ticks(dur) then a hold of phase_ticks(hold), at the run's
    speed)."""
    if not tr.frames:
        return []
    ls, le, rep = tr.loop
    speed = (tr.event.speed if tr.event is not None else None) or 64
    n = len(tr.frames)
    out, t = [], 0
    for k in play_order(n, ls, le, rep if rep != FOREVER else 1) if le < n else range(n):
        f = tr.frames[k]
        mv, hd = phase_ticks(f["dur"], speed), phase_ticks(f["hold"], speed)
        out.append(Keyframe(k, f["name"] or f"frame {k}", t * TICK_US / 1e6, (t + mv) * TICK_US / 1e6,
                            (t + mv + hd) * TICK_US / 1e6, f["dur"], f["hold"]))
        t += mv + hd
    return out


def playing(tr: TrickRun, kfs: list[Keyframe], t_us: int) -> Keyframe | None:
    """The keyframe playing at a time; None before the play, and once it ended or was stopped (the landing's keys)."""
    if not kfs or tr.play_us is None or t_us < tr.play_us or any(x is not None and t_us > x for x in (tr.end_us, tr.stop_us)):
        return None
    return next((k for k in kfs if (t_us - tr.play_us) / 1e6 < k.end_s), kfs[-1])


def rows(tr: TrickRun) -> list[dict[str, Any]]:
    """One row per TELEMETRY in the run's span (CSV_FIELDS)."""
    kfs = keyframes(tr)
    old = proto2.is_proto2(tr.stream.frames)
    out = []
    for t, m in tr.telemetry:
        since = None if tr.play_us is None else (t - tr.play_us) / 1e6
        kf = playing(tr, kfs, t)
        nose_up, side = tr.against(t, m)
        nose = -m.pitch / A16
        roll = m.roll / A16
        r = {
            "t_s": round((t - tr.lo_us) / 1e6, 3), "uptime_s": round(tr.stream.uptime_s(t), 3),
            "since_play_s": None if since is None else round(since, 3),
            "mode": proto2.mode_name(m.mode),
            "flags": m.flags, "keyframe": None if kf is None else kf.index,
            "keyframe_name": None if kf is None else kf.name,
            "body_keyframe": proto2.body_keyframe(m, old),
            "nose_up_deg": round(nose, 3), "pred_nose_up_deg": None if nose_up is None else round(nose_up[0], 3),
            "err_deg": None if nose_up is None else round(nose_up[1], 3),
            "pitch_deg": m.pitch / A16, "roll_deg": m.roll / A16,
            "rate_pitch_dps": m.rate_pitch / A16, "rate_roll_dps": m.rate_roll / A16,
            "batt_mv": m.batt_mv, "dist_mm": m.dist_mm,
            "pred_roll_deg": None if side is None else round(side[0], 3),
            "roll_err_deg": None if side is None else round(side[1], 3),
        }
        out.append(r)
    return out


def _onset(rs: list[dict[str, Any]], threshold: float, hold_s: float) -> dict[str, Any] | None:
    """The first time the pitch error or the roll stays beyond threshold for hold_s."""
    run_start: dict[str, tuple[float, dict[str, Any]] | None] = {"pitch": None, "roll": None}
    for r in rs:
        if r["since_play_s"] is None or r["err_deg"] is None:
            run_start = {"pitch": None, "roll": None}
            continue
        for axis, v in (("pitch", r["err_deg"]), ("roll", r["roll_deg"])):
            if abs(v) > threshold:
                if run_start[axis] is None:
                    run_start[axis] = (r["t_s"], r)
                t0, r0 = run_start[axis]
                if r["t_s"] - t0 >= hold_s - 1e-9:
                    if axis == "pitch":
                        way = "back (more nose up than the model)" if r0["err_deg"] > 0 else \
                              "forward (less nose up than the model)"
                    else:  # roll + = the right side up: it goes over to its left
                        way = "left" if r0["roll_deg"] > 0 else "right"
                    return {"t_s": r0["t_s"], "since_play_s": r0["since_play_s"], "axis": axis, "direction": way,
                            "keyframe": r0["keyframe"], "keyframe_name": r0["keyframe_name"],
                            "err_deg": r0["err_deg"], "roll_deg": r0["roll_deg"],
                            "nose_up_deg": r0["nose_up_deg"], "pred_nose_up_deg": r0["pred_nose_up_deg"]}
            else:
                run_start[axis] = None
    return None


def analyze(tr: TrickRun, threshold_deg: float = THRESHOLD_DEG,
            onset_s: float = ONSET_S) -> dict[str, Any]:
    kfs = keyframes(tr)
    rs = rows(tr)
    out: dict[str, Any] = {
        "path": tr.stream.meta.get("path"), "run": tr.run.id, "trick": tr.name,
        "start": {} if tr.event is None else {k: getattr(tr.event, k) for k in ("by", "speed", "mirror", "design", "battery_mv", "mode")},
        "end": tr.end, "keys": [{"t_s": round((t - tr.lo_us) / 1e6, 3), "text": k}
                                                     for t, k in tr.keys],
        "played": tr.play_us is not None, "has_prediction": any(r["pred_nose_up_deg"] is not None for r in rs),
        "telemetry": len(rs), "threshold_deg": threshold_deg, "onset_s": onset_s,
    }
    if tr.play_us is not None:
        out["play_t_s"] = round((tr.play_us - tr.lo_us) / 1e6, 3)
    if tr.end_us is not None:
        out["end_t_s"] = round((tr.end_us - tr.lo_us) / 1e6, 3)
    # stopped by: the last key before the end
    if tr.keys and tr.end.get("reason") in ("STOPPED", "PREEMPTED"):
        out["stopped_by"] = tr.keys[-1][1]
    in_run = [r for r in rs if r["since_play_s"] is not None and r["pred_nose_up_deg"] is not None]
    per = []
    for i, k in enumerate(kfs):
        sel = [r for r in rs if r["keyframe"] == k.index and r["since_play_s"] is not None and k.start_s <= r["since_play_s"] < k.end_s]
        errs = [r["err_deg"] for r in sel if r["err_deg"] is not None]
        last = sel[-1] if sel else None
        per.append({"index": k.index, "name": k.name, "start_s": round(k.start_s, 3), "end_s": round(k.end_s, 3),
                    "move_ticks": k.dur, "hold_ticks": k.hold, "pred_end_deg": None if last is None else last["pred_nose_up_deg"],
                    "meas_end_deg": None if last is None else last["nose_up_deg"],
                    "samples": len(sel), "mean_err_deg": round(sum(errs) / len(errs), 2) if errs else None,
                    "max_err_deg": round(max(errs, key=abs), 2) if errs else None,
                    "pred_roll_end_deg": None if last is None else last["pred_roll_deg"],
                    "meas_roll_end_deg": None if last is None else last["roll_deg"],
                    "reached": bool(sel)})
    out["keyframes"] = per
    out["has_roll_prediction"] = any(r["pred_roll_deg"] is not None for r in rs)
    rerrs = [r["roll_err_deg"] for r in in_run if r["roll_err_deg"] is not None]
    if rerrs:
        out["roll_error"] = {"samples": len(rerrs), "mean_deg": round(sum(rerrs) / len(rerrs), 2),
                             "max_deg": round(max(rerrs, key=abs), 2),
                             "rms_deg": round(math.sqrt(sum(e * e for e in rerrs) / len(rerrs)), 2)}
    errs = [r["err_deg"] for r in in_run]
    if errs:
        out["error"] = {"samples": len(errs), "mean_deg": round(sum(errs) / len(errs), 2),
                        "max_deg": round(max(errs, key=abs), 2),
                        "rms_deg": round(math.sqrt(sum(e * e for e in errs) / len(errs)), 2)}
    played = [r for r in rs if r["since_play_s"] is not None and (tr.end_us is None or r["since_play_s"] <= (
        tr.end_us - tr.play_us) / 1e6)]
    if played:
        mp = max(played, key=lambda r: abs(r["rate_pitch_dps"]))
        mr = max(played, key=lambda r: abs(r["rate_roll_dps"]))
        out["peak"] = {"nose_up_deg": max(r["nose_up_deg"] for r in played),
                       "roll_deg": round(max((r["roll_deg"] for r in played), key=abs), 2),
                       "rate_pitch_dps": mp["rate_pitch_dps"], "rate_pitch_t_s": mp["t_s"],
                       "rate_roll_dps": mr["rate_roll_dps"], "rate_roll_t_s": mr["t_s"]}
    out["tip_over"] = _onset(rs, threshold_deg, onset_s)
    batt = [r["batt_mv"] for r in rs if r["batt_mv"]]
    out["battery"] = {"min_mv": min(batt) if batt else None, "start_mv": tr.event.battery_mv if tr.event is not None else None,
                      "end_mv": tr.end.get("battery_mv")}
    falls = [f for f in tr.stream.frames if f.direction == "rx" and isinstance(f.msg, P.Event)
             and f.msg.code == P.EventCode.FELL]
    out["fell_events"] = [round((f.t_us - tr.lo_us) / 1e6, 3) for f in falls]
    from kilo.core.recording import joint_travel

    travel = [f for f in tr.stream.frames if f.direction == "rx" and isinstance(f.msg, P.Event)
              and f.msg.code == P.EventCode.JOINT_TRAVEL]
    out["travel_events"] = [(round((f.t_us - tr.lo_us) / 1e6, 3),) + joint_travel(f.msg.arg) for f in travel]
    return out


def format_analysis(a: dict[str, Any]) -> str:
    st, en = a.get("start", {}), a.get("end", {})
    L = [f"{a.get('path') or 'trick'}: trick run {a['run']}: {a['trick']}, by {st.get('by', '?')}"]
    L.append(f"  start   battery {st.get('battery_mv') or '?'} mV, mode {st.get('mode') or '?'}, speed "
             f"{st.get('speed') or '?'}/64{', mirrored' if st.get('mirror') else ''}")
    why = f": {en['why']}" if en.get("why") else ""
    L.append(f"  end     {en.get('reason', '?')}{why}; {en.get('elapsed_ms', '?')} ms after the play (expected "
             f"{en.get('expected_ticks', '?')} ticks), battery {en.get('battery_mv', '?')} mV")
    if a.get("stopped_by"):
        L.append(f"  stopped by  {a['stopped_by']}")
    for k in a.get("keys", []):
        L.append(f"  key     {k['t_s']:7.2f}s {k['text']}")
    if not a.get("played"):
        L.append("  not played")
        return "\n".join(L)
    if not a.get("has_prediction"):
        L.append("  no prediction: no reading of the watch's, no POSE keys to ask the model of")
    L.append("  keyframes (nose up, deg; error = measured - predicted over the move and hold)")
    roll = a.get("has_roll_prediction")
    L.append("     #  name          start    end   predicted measured   mean err  max err"
             + ("   roll: predicted measured" if roll else ""))
    for k in a.get("keyframes", []):
        def f(v: Any, fmt: str = "+7.1f") -> str:
            return "      -" if v is None else format(v, fmt)
        L.append(f"    {k['index']:2d}  {k['name'][:12]:12s} {k['start_s']:6.2f} {k['end_s']:6.2f}   {f(k['pred_end_deg'])}"
                 f"  {f(k['meas_end_deg'])}   {f(k['mean_err_deg'], '+7.2f')}  {f(k['max_err_deg'], '+7.2f')}"
                 + (f"         {f(k.get('pred_roll_end_deg'))}  {f(k.get('meas_roll_end_deg'))}" if roll else "")
                 + ("" if k["reached"] else "  (not reached)"))
    e = a.get("error")
    if e:
        L.append(f"  error   {e['samples']} ticks: mean {e['mean_deg']:+.2f} rms {e['rms_deg']:.2f} largest "
                 f"{e['max_deg']:+.2f} deg")
    e = a.get("roll_error")
    if e:
        L.append(f"  roll error {e['samples']} ticks: mean {e['mean_deg']:+.2f} rms {e['rms_deg']:.2f} largest "
                 f"{e['max_deg']:+.2f} deg (measured - predicted, right side up +)")
    pk = a.get("peak")
    if pk:
        L.append(f"  peak    nose up {pk['nose_up_deg']:+.1f} deg, roll {pk['roll_deg']:+.1f} deg; pitch rate "
                 f"{pk['rate_pitch_dps']:+.0f} deg/s at {pk['rate_pitch_t_s']:.2f}s, roll rate "
                 f"{pk['rate_roll_dps']:+.0f} deg/s at {pk['rate_roll_t_s']:.2f}s")
    tip = a.get("tip_over")
    if tip:
        L.append(f"  TIP-OVER onset at {tip['t_s']:.2f}s ({tip['since_play_s']:.2f} s into the play), keyframe "
                 f"{tip['keyframe']} {tip['keyframe_name']}: {tip['axis']} {tip['direction']}; error "
                 f"{tip['err_deg']:+.1f} deg, roll {tip['roll_deg']:+.1f} (beyond {a['threshold_deg']:g} deg for "
                 f"{a['onset_s']:g} s)")
    else:
        L.append(f"  tip-over  none (error and roll within {a['threshold_deg']:g} deg)")
    if a.get("fell_events"):
        L.append("  FELL    body EVENT at " + ", ".join(f"{t:.2f}s" for t in a["fell_events"]))
    for t, j, cut in a.get("travel_events", []):
        L.append(f"  TRAVEL  {t:.2f}s joint {j} asked {cut:+.2f} deg past the end of its servo's travel: it stopped "
                 "there (body EVENT JOINT_TRAVEL)")
    b = a.get("battery", {})
    L.append(f"  battery lowest {b.get('min_mv')} mV")
    return "\n".join(L)


def write_csv(rs: list[dict[str, Any]], path: str | Path) -> Path:
    path = Path(path)
    with open(path, "w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(CSV_FIELDS)
        for r in rs:
            wr.writerow(["" if r[k] is None else r[k] for k in CSV_FIELDS])
    return path


def plot(rs: list[dict[str, Any]], out: str | Path, title: str = "") -> tuple[Path, str]:
    out = Path(out)
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        p = write_csv(rs, out.with_suffix(".csv"))
        return p, f"wrote CSV {p} (matplotlib is not installed)"
    t = [r["t_s"] for r in rs]

    def col(k: str) -> list[float]:
        return [math.nan if r[k] is None else float(r[k]) for r in rs]
    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(11, 8))
    ax[0].plot(t, col("pred_nose_up_deg"), lw=1, label="predicted nose up")
    ax[0].plot(t, col("nose_up_deg"), lw=1, label="measured nose up")
    ax[0].set_ylabel("°")
    ax[1].plot(t, col("err_deg"), lw=1, label="error (nose up)")
    ax[1].plot(t, col("roll_deg"), lw=1, label="roll")
    ax[1].set_ylabel("°")
    ax[2].plot(t, col("rate_pitch_dps"), lw=1, label="pitch rate")
    ax[2].plot(t, col("rate_roll_dps"), lw=1, label="roll rate")
    ax[2].set_ylabel("°/s")
    ax[2].set_xlabel("t (s) since the recording's start")
    for a_ in ax:
        a_.legend(fontsize=7, loc="upper right")
        a_.grid(True, alpha=0.3)
    ax[0].set_title(title, fontsize=9)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)
    return out, f"wrote {out}"


def to_json(a: dict[str, Any]) -> str:
    return json.dumps(a, indent=1)
