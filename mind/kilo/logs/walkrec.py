"""A walk out of a recording: per tick, what the plan predicted and what the body measured.

``load(FILE)`` gives the walk in a flight recording (.krec: kilo.logs.flight), or in a .kwalk, what minds before
the flight recorder (host.walk_format 1) made: one walk's records alone, its times from its start.

``kilo log walk FILE [--csv OUT] [--plot OUT.png] [--json]`` is the
analysis: per tick (``tick_table``) what the plan predicted and what the
body measured, the difference, the body's correction, the support and held
flags, the legs in the air, the stability margin and how early each POSE
arrived; and a summary (``summarize``): RMS and largest error per axis, the
constant offset (an IMU mounted off level, a mass misplaced), the servo lag
(as the error tracker estimates it, and from the attitude without lag), the
error by gait phase (which legs are in the air), the time the corrections
were held, the smallest margin, holds, catches and waits.

Angles are degrees: pitch nose down +, roll right side up + (TELEMETRY's
convention). error = measured - predicted, where predicted is what the POSE
frame for that tick carried (the attitude the planner expects a servo lag
after the feet move); the body's reference (``ref_*``) is that prediction
while its balance is on.
"""

from __future__ import annotations

import csv
import math
from collections import Counter, defaultdict
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from kilo.core import recording
from kilo.logs import proto2
from kilo.planner.model import LEG_NAMES
from kilo.protocol import kilo_protocol as P

A16 = 16.0
LEGS = LEG_NAMES


# ---- records ----------------------------------------------------------------------

@dataclass
class Frame:
    t_us: int
    direction: str  # "rx" (body -> mind) or "tx"
    type: int
    seq: int
    payload: bytes
    msg: Any = None    # decoded, or None (unknown type, bad length)
    old: bool = False  # protocol 2's (kilo.logs.proto2)

    @property
    def name(self) -> str:
        return proto2.type_name(self.type, self.old)


@dataclass
class Walk:
    meta: dict[str, Any] = field(default_factory=dict)
    frames: list[Frame] = field(default_factory=list)
    plans: list[tuple[int, Any]] = field(default_factory=list)     # (t_us, P.WalkPlan)
    planner: list[tuple[int, Any]] = field(default_factory=list)   # (t_us, P.WalkPlanner)
    stream: Any = None        # the kilo.logs.flight Stream it is in, its span
    run: int | None = None    # None: the recording is this walk's alone
    lo_us: int = 0            # its times count from here
    bad: int = 0  # records that did not parse (a cut-off tail)

    def of(self, name: str) -> list[dict[str, Any]]:
        """Its records of a kind by name (WALK_BEGIN, WALK_GOAL, WALK_TIMING ...), as kilo.logs.flight records()."""
        return [] if self.stream is None else [dict(r, t_us=r["t_us"] - self.lo_us) for r in self.stream.records(name, self.run)]

    def one(self, name: str) -> dict[str, Any] | None:
        """The last of them."""
        return next(reversed(self.of(name)), None)

    @property
    def build(self) -> str:
        """The mind that walked him."""
        b = self.one("WALK_BEGIN")
        return f"{b['mind_build']:08x}" if b and b["mind_build"] else str(self.meta.get("mind_build", "?"))

    def settings(self) -> list[tuple[int, dict[str, Any] | None]]:
        """What the plan walked with, from which tick on, in tick order (WALK_TIMING); None: from there it stopped."""
        return sorted([(r["tick"], r) for r in self.of("WALK_TIMING")] + [(r["tick"], None) for r in self.of("WALK_STOP")],
                      key=lambda s: s[0])


def way(r: dict[str, Any]) -> str:
    """A WALK_GOAL's or WALK_TIMING's direction, as it is asked for ("forward")."""
    return P.WalkDirection(r["direction"]).name.lower()


def walk_in(s: Any) -> Walk:
    """The walk a recording holds (kilo.logs.flight.Stream): host.walk_format 1 is a walk's records alone, its
    times from its start; else the run the meta's ``walk.id`` names, or the first walk."""
    from kilo.logs import flight

    if s.rec.says["bare"]:
        return Walk(dict(s.meta), s.frames, s.plans, s.planner, s, bad=s.bad_records)
    want = (s.meta.get("walk") or {}).get("id")
    return flight.walk_of(s, next((r for r in s.runs if r.kind == "walk" and (want is None or r.id == (want & 0xFFFFF))), None))


def load(path: str | Path) -> Walk:
    """The walk in a .kwalk or a .krec."""
    from kilo.logs import flight

    return walk_in(flight.load(path))


def to_logdata(w: Walk, path: str | Path) -> Any:
    """A kilo.logs.reader.LogData of the walk (TELEMETRY samples and EVENTs)."""
    from kilo.link import consts
    from kilo.logs.reader import LogData, LogEvent, sample_from_fields

    data = LogData(Path(path), "recording", meta=dict(w.meta))
    for f in w.frames:
        data.kinds[f.direction] += 1
        (data.rx_types if f.direction == "rx" else data.tx_types)[f.name] += 1
        if f.direction != "rx" or f.msg is None:
            continue
        t = f.t_us / 1e6
        if isinstance(f.msg, P.Telemetry):
            data.samples.append(sample_from_fields(t, f.msg))
        elif isinstance(f.msg, P.Event):
            data.events.append(LogEvent(t, consts.EVENTS.get(f.msg.code, str(f.msg.code)), f.msg.arg,
                                        f.msg.tick, f.msg.epoch))
    return data


# ---- per tick ----------------------------------------------------------------------

def _unwrap(raw: int, ref: int) -> int:
    """The tick nearest ref whose low 16 bits are raw."""
    return ref + ((raw - ref + 0x8000) & 0xFFFF) - 0x8000


def _legs(bits: int) -> str:
    names = [LEGS[i] for i in range(4) if bits & (1 << i)]
    return "+".join(names) if names else "none"


TABLE_FIELDS = (
    "tick", "t_ms", "mode", "lifting", "support_plan", "support_body", "held", "balance",
    "pred_pitch", "pred_roll", "meas_pitch", "meas_roll", "err_pitch", "err_roll",
    "plan_pitch", "plan_roll", "ref_pitch", "ref_roll", "corr_pitch", "corr_roll",
    "margin_mm", "pose_sent_ms", "telem_ms", "lead_ms", "pose_queued", "rate_pitch", "rate_roll",
)


def tick_table(w: Walk) -> list[dict[str, Any]]:
    """One row per body tick from the first planned tick to the last
    TELEMETRY: the plan (PLAN, POSE; FEET in protocol 2) joined with what the body reported for
    that tick (TELEMETRY.tick). Missing parts are None (a tick planned but
    skipped, a TELEMETRY dropped)."""
    if not w.plans:
        return []
    ref = w.plans[0][1].tick
    plan: dict[int, tuple[int, Any]] = {}
    for t, p in w.plans:
        plan[p.tick] = (t, p)
    feet: dict[int, tuple[int, Any]] = {}
    tel: dict[int, tuple[int, Any]] = {}
    last = ref
    for f in w.frames:
        if f.msg is None:
            continue
        if f.direction == "tx" and proto2.is_stream(f.msg):
            k = _unwrap(f.msg.tick, last)
            feet.setdefault(k, (f.t_us, f.msg))
        elif f.direction == "rx" and isinstance(f.msg, P.Telemetry):
            k = _unwrap(f.msg.tick, last)
            last = k
            tel[k] = (f.t_us, f.msg)
    first = min(plan)
    end = max([k for k in tel if k >= first] + [max(plan)])
    rows = []
    for k in range(first, end + 1):
        pt = plan.get(k)
        ft = feet.get(k)
        tt = tel.get(k)
        if pt is None and tt is None:
            continue
        p = pt[1] if pt else None
        fm = ft[1] if ft else None
        tm = tt[1] if tt else None
        r: dict[str, Any] = {k2: None for k2 in TABLE_FIELDS}
        r["tick"] = k
        if p is not None:
            r["lifting"] = _legs(p.lifting)
            r["support_plan"] = p.support
            r["plan_pitch"], r["plan_roll"] = p.plan_pitch / A16, p.plan_roll / A16
            r["margin_mm"] = None if p.margin == -32768 else p.margin / 10.0
            r["pred_pitch"], r["pred_roll"] = p.pitch / A16, p.roll / A16
        if fm is not None:  # what the body was sent (clamped to the field's range)
            r["pred_pitch"], r["pred_roll"] = fm.pitch / A16, fm.roll / A16
            r["support_plan"] = fm.support
            r["pose_sent_ms"] = round(ft[0] / 1000, 3)
        if tm is not None:
            flags = P.TelemetryFlags(tm.flags)
            r["t_ms"] = r["telem_ms"] = round(tt[0] / 1000, 3)
            r["mode"] = proto2.mode_name(tm.mode)
            r["meas_pitch"], r["meas_roll"] = tm.pitch / A16, tm.roll / A16
            r["ref_pitch"], r["ref_roll"] = tm.ref_pitch / A16, tm.ref_roll / A16
            r["corr_pitch"], r["corr_roll"] = tm.corr_pitch / A16, tm.corr_roll / A16
            r["rate_pitch"], r["rate_roll"] = tm.rate_pitch / A16, tm.rate_roll / A16
            r["support_body"] = tm.support
            r["held"] = int(bool(flags & P.TelemetryFlags.BALANCE_HELD))
            r["balance"] = int(bool(flags & P.TelemetryFlags.BALANCE_ACTIVE))
            r["pose_queued"] = tm.pose_queued
            if r["pred_pitch"] is not None:
                r["err_pitch"] = r["meas_pitch"] - r["pred_pitch"]
                r["err_roll"] = r["meas_roll"] - r["pred_roll"]
            if r["pose_sent_ms"] is not None:
                r["lead_ms"] = round(r["telem_ms"] - r["pose_sent_ms"], 3)
        elif r["pose_sent_ms"] is not None:
            r["t_ms"] = r["pose_sent_ms"]
        rows.append(r)
    return rows


def write_csv(rows: list[dict[str, Any]], path: str | Path) -> Path:
    path = Path(path)
    with open(path, "w", newline="") as fh:
        wr = csv.writer(fh)
        wr.writerow(TABLE_FIELDS)
        for r in rows:
            wr.writerow(["" if r[k] is None else (f"{r[k]:.4g}" if isinstance(r[k], float) else r[k])
                         for k in TABLE_FIELDS])
    return path


# ---- the summary ----------------------------------------------------------------------

def _rms(xs: list[float]) -> float | None:
    return math.sqrt(sum(x * x for x in xs) / len(xs)) if xs else None


def _r(v: float | None, n: int = 2) -> float | None:
    return None if v is None else round(v, n)


def summarize(w: Walk, rows: list[dict[str, Any]] | None = None) -> dict[str, Any]:
    from kilo import engine

    rows = tick_table(w) if rows is None else rows
    goals, begin, end = w.of("WALK_GOAL"), w.one("WALK_BEGIN"), w.one("WALK_END")
    timings = w.of("WALK_TIMING")
    gait = [r for r in rows if r["mode"] == "STREAM" and r["err_pitch"] is not None]
    out: dict[str, Any] = {
        "path": w.meta.get("path"), "id": w.run, "build": w.build, "begin": begin,
        "asked": next((g for g in goals if g["step"] == P.WalkGoalStep.SETUP), None),
        "walked": next((t for t in timings if t["begins"]), None),
        "changes": sorted([dict(r, what=what, t_s=round(r["t_us"] / 1e6, 3)) for what, rs in (
            ("change", [g for g in goals if g["step"] == P.WalkGoalStep.CHANGE]),
            ("queued", [g for g in goals if g["step"] == P.WalkGoalStep.QUEUED]),
            ("timing", [t for t in timings if not t["begins"]]), ("stop", w.of("WALK_STOP"))) for r in rs],
            key=lambda c: c["t_us"]),
        "end": end, "tracker": w.one("WALK_ERROR"),
        "frames": dict(Counter(f"{f.direction} {f.name}" for f in w.frames)),
        "ticks_planned": len(w.plans), "ticks_sent": sum(1 for _, p in w.plans if p.sent),
        "ticks_gait": len(gait), "bad_records": w.bad,
    }
    if w.frames:
        out["duration_s"] = round((w.frames[-1].t_us - w.frames[0].t_us) / 1e6, 3)
    if not gait:
        out["error"] = None
        return out
    ep = [r["err_pitch"] for r in gait]
    er = [r["err_roll"] for r in gait]
    off_p, off_r = sum(ep) / len(ep), sum(er) / len(er)
    out["error"] = {
        "samples": len(gait),
        "rms_pitch": _r(_rms(ep)), "rms_roll": _r(_rms(er)),
        "max_pitch": _r(max(ep, key=abs)), "max_roll": _r(max(er, key=abs)),
        "offset_pitch": _r(off_p), "offset_roll": _r(off_r),
        "rms_pitch_less_offset": _r(_rms([e - off_p for e in ep])),
        "rms_roll_less_offset": _r(_rms([e - off_r for e in er])),
        "meas_mean_pitch": _r(sum(r["meas_pitch"] for r in gait) / len(gait)),
        "meas_mean_roll": _r(sum(r["meas_roll"] for r in gait) / len(gait)),
        "pred_mean_pitch": _r(sum(r["pred_pitch"] for r in gait) / len(gait)),
        "pred_mean_roll": _r(sum(r["pred_roll"] for r in gait) / len(gait)),
    }
    # the mind's estimate over the whole walk (the lag is relative to the model's servo lag, + = the servos slower)
    est = engine.walk_error((r["tick"], r["meas_pitch"], r["meas_roll"], r["pred_pitch"], r["pred_roll"],
                             r["corr_pitch"] or 0.0, r["corr_roll"] or 0.0) for r in gait)
    out["estimate"] = est
    lag_model = begin["servo_lag"] if begin else None
    # the servo lag outright: the attitude without lag (plan_*) against the measured one
    kr, qr = engine.lag_ticks([(r["tick"], r["meas_roll"], r["plan_roll"]) for r in gait if r["plan_roll"] is not None])
    kp, qp = engine.lag_ticks([(r["tick"], r["meas_pitch"], r["plan_pitch"]) for r in gait
                               if r["plan_pitch"] is not None])
    out["lag"] = {
        "model_ms": lag_model,
        "tracker_vs_model_ms": est.get("lag_ms") if est else None,
        "from_plan_roll_ms": None if kr is None else kr * P.TICK_MS, "quality_roll": qr,
        "from_plan_pitch_ms": None if kp is None else kp * P.TICK_MS, "quality_pitch": qp,
    }
    # by gait phase: which legs are in the air
    by: dict[str, list[dict[str, Any]]] = defaultdict(list)
    for r in gait:
        by[r["lifting"] or "?"].append(r)
    out["by_phase"] = {
        k: {"ticks": len(v),
            "mean_pitch": _r(sum(x["err_pitch"] for x in v) / len(v)),
            "mean_roll": _r(sum(x["err_roll"] for x in v) / len(v)),
            "rms_pitch": _r(_rms([x["err_pitch"] for x in v])), "rms_roll": _r(_rms([x["err_roll"] for x in v])),
            "corr_pitch": _r(sum(x["corr_pitch"] or 0 for x in v) / len(v)),
            "corr_roll": _r(sum(x["corr_roll"] or 0 for x in v) / len(v))}
        for k, v in sorted(by.items(), key=lambda kv: (-len(kv[1]), kv[0]))}
    held = [r for r in gait if r["held"]]
    out["held"] = {"ticks": len(held), "seconds": round(len(held) * (P.TICK_MS / 1000), 2),
                   "fraction": round(len(held) / len(gait), 3)}
    out["balance_active_fraction"] = round(sum(1 for r in gait if r["balance"]) / len(gait), 3)
    cp = [r["corr_pitch"] for r in gait if r["corr_pitch"] is not None]
    cr = [r["corr_roll"] for r in gait if r["corr_roll"] is not None]
    out["correction"] = {"mean_pitch": _r(sum(cp) / len(cp)) if cp else None,
                         "mean_roll": _r(sum(cr) / len(cr)) if cr else None,
                         "max_pitch": _r(max(cp, key=abs)) if cp else None,
                         "max_roll": _r(max(cr, key=abs)) if cr else None}
    one_up = [p.margin / 10.0 for _, p in w.plans if p.margin != -32768 and bin(p.lifting).count("1") == 1]
    out["margin"] = {"min_one_leg_up_mm": _r(min(one_up), 1) if one_up else None,
                     "planner_min_mm": end["min_margin"] if end and end["min_margin"] > -3276 else None}
    leads = [r["lead_ms"] for r in gait if r["lead_ms"] is not None]
    if leads:
        out["lead_ms"] = {"min": _r(min(leads), 1), "mean": _r(sum(leads) / len(leads), 1), "max": _r(max(leads), 1)}
    if end:
        out["planner"] = {k: end[k] for k in ("holds", "catches", "waits")}
        out["planner"]["events"] = [{"t_s": round(t / 1e6, 3), "tick": q.tick, "holds": q.holds, "catches": q.catches,
                                     "waits": q.waits} for t, q in w.planner[:200]]
    return out


def format_summary(s: dict[str, Any]) -> str:
    begin, asked, st, en = s["begin"] or {}, s["asked"], s["walked"], s["end"]
    L = [f"{s.get('path') or 'walk'}: walk {s['id'] if s['id'] is not None else '?'} (mind {s['build']}, "
         f"body {begin.get('body_build', 0):08x})"]

    def goal(g: dict[str, Any]) -> str:
        speed = f"{g['speed_asked']:g} mm/s" if g["speed_asked"] >= 0 else "the gait's own"
        return f"{g['gait']} {way(g)} speed {speed}" + (f" steer {g['steer']:+g}" if g["steer"] else "")

    def timing(t: dict[str, Any]) -> str:
        return (f"{t['gait']} {way(t)} {t['speed']:g} mm/s" + (f" steer {t['steer']:+g}" if t["steer"] else "")
                + f", stride {t['stride']:g} mm, period {t['period']:g} ms, swing {t['swing_ticks']} ticks"
                + (f" (going over to {t['pending']})" if t["pending"] else ""))
    if asked:
        L.append(f"  asked   {goal(asked)}, balance {'on' if asked['balance'] else 'off'}")
    if st:
        L.append(f"  walked  {timing(st)}")
    if begin:
        L.append(f"  model   servo lag {begin['servo_lag']:g} ms + {begin['servo_tau']:g} ms first-order")
    for c in s["changes"]:
        said = timing(c) if c["what"] == "timing" else f"tick {c['tick']}{', the quick stop' if c['quick'] else ''}" \
            if c["what"] == "stop" else goal(c)
        L.append(f"  {c['t_s']:7.2f}s {c['what']}: {said}")
    L.append("  end     not in the recording" if not en else
             f"  end     {en['reason'] or '?'} ({'ok' if en['ok'] else 'not ok'}); sent {en['sent']} skipped {en['skipped']} "
             f"underruns {en['underruns']}; holds {en['holds']} catches {en['catches']} waits {en['waits']}")
    L.append(f"  ticks   {s['ticks_planned']} planned, {s['ticks_sent']} sent, {s['ticks_gait']} measured in STREAM"
             + (f"; {s['duration_s']:.1f} s recorded" if "duration_s" in s else ""))
    e = s.get("error")
    if not e:
        L.append("  error   no STREAM telemetry with a prediction")
        return "\n".join(L)
    L.append(f"  error   (measured - predicted, deg, {e['samples']} ticks)")
    L.append(f"          pitch rms {e['rms_pitch']:.2f} max {e['max_pitch']:+.2f} offset {e['offset_pitch']:+.2f} "
             f"(rms less offset {e['rms_pitch_less_offset']:.2f})")
    L.append(f"          roll  rms {e['rms_roll']:.2f} max {e['max_roll']:+.2f} offset {e['offset_roll']:+.2f} "
             f"(rms less offset {e['rms_roll_less_offset']:.2f})")
    L.append(f"          measured mean pitch {e['meas_mean_pitch']:+.2f} roll {e['meas_mean_roll']:+.2f}; "
             f"predicted mean pitch {e['pred_mean_pitch']:+.2f} roll {e['pred_mean_roll']:+.2f}")
    lag = s.get("lag", {})

    def ms(v: Any) -> str:
        return "-" if v is None else f"{v:+.0f} ms"
    L.append(f"  lag     model {lag.get('model_ms')} ms; tracker: {ms(lag.get('tracker_vs_model_ms'))} vs the model; "
             f"from the plan without lag: roll {'-' if lag.get('from_plan_roll_ms') is None else lag['from_plan_roll_ms']}"
             f" ms (r {lag.get('quality_roll')}), pitch "
             f"{'-' if lag.get('from_plan_pitch_ms') is None else lag['from_plan_pitch_ms']} ms (r {lag.get('quality_pitch')})")
    tr = s.get("tracker") or {}
    if tr:
        L.append("  tracker (the mind's, last 4 s) " + " ".join(f"{k}={v:g}" for k, v in tr.items() if k not in ("t_us", "run")))
    L.append("  by phase (legs in the air): ticks, mean / rms error pitch, roll; mean correction pitch, roll")
    for k, v in s.get("by_phase", {}).items():
        L.append(f"    {k:8s} {v['ticks']:5d}  {v['mean_pitch']:+6.2f} / {v['rms_pitch']:5.2f}  "
                 f"{v['mean_roll']:+6.2f} / {v['rms_roll']:5.2f}   corr {v['corr_pitch']:+6.2f} {v['corr_roll']:+6.2f}")
    h, c = s.get("held", {}), s.get("correction", {})
    L.append(f"  held    {h.get('ticks')} ticks ({h.get('seconds')} s, {h.get('fraction', 0):.0%} of STREAM); balance "
             f"active {s.get('balance_active_fraction', 0):.0%}")
    L.append(f"  correction mean pitch {c.get('mean_pitch')} roll {c.get('mean_roll')}, largest pitch "
             f"{c.get('max_pitch')} roll {c.get('max_roll')} deg")
    m = s.get("margin", {})
    L.append(f"  margin  smallest with one leg up {m.get('min_one_leg_up_mm')} mm (the planner's {m.get('planner_min_mm')})")
    if "lead_ms" in s:
        ld = s["lead_ms"]
        L.append(f"  lead    POSE sent to its tick reported: min {ld['min']} mean {ld['mean']} max {ld['max']} ms")
    return "\n".join(L)


def plot(rows: list[dict[str, Any]], out: str | Path, title: str = "") -> tuple[Path, str]:
    """PNG: predicted vs measured pitch and roll, the error, the correction,
    held / legs in the air. CSV instead without matplotlib."""
    out = Path(out)
    try:
        import matplotlib

        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        p = write_csv(rows, out.with_suffix(".csv"))
        return p, f"wrote CSV {p} (matplotlib is not installed)"
    t = [(r["t_ms"] or 0) / 1000 for r in rows]

    def col(k: str) -> list[float]:
        return [math.nan if r[k] is None else float(r[k]) for r in rows]
    fig, ax = plt.subplots(4, 1, sharex=True, figsize=(11, 9))
    for i, axis in enumerate(("pitch", "roll")):
        ax[i].plot(t, col(f"pred_{axis}"), lw=1, label="predicted (POSE)")
        ax[i].plot(t, col(f"meas_{axis}"), lw=1, label="measured")
        ax[i].plot(t, col(f"plan_{axis}"), lw=0.8, ls=":", label="plan, no lag")
        ax[i].set_ylabel(f"{axis} °")
        ax[i].legend(fontsize=7, loc="upper right")
        ax[i].grid(True, alpha=0.3)
    ax[2].plot(t, col("err_pitch"), lw=1, label="error pitch")
    ax[2].plot(t, col("err_roll"), lw=1, label="error roll")
    ax[2].plot(t, col("corr_pitch"), lw=0.8, ls="--", label="correction pitch")
    ax[2].plot(t, col("corr_roll"), lw=0.8, ls="--", label="correction roll")
    ax[2].set_ylabel("°")
    ax[2].legend(fontsize=7, loc="upper right")
    ax[2].grid(True, alpha=0.3)
    ax[3].step(t, col("held"), lw=1, where="post", label="held")
    lift = [math.nan if r["lifting"] is None else (0 if r["lifting"] == "none" else len(r["lifting"].split("+")))
            for r in rows]
    ax[3].step(t, lift, lw=1, where="post", label="legs in the air")
    ax[3].plot(t, [math.nan if v is None else v / 10 for v in col("margin_mm")], lw=0.8, label="margin / 10 mm")
    ax[3].set_xlabel("t (s) since the recording's start")
    ax[3].legend(fontsize=7, loc="upper right")
    ax[3].grid(True, alpha=0.3)
    ax[0].set_title(title, fontsize=9)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    plt.close(fig)
    return out, f"wrote {out}"


def info_dict(info: Any) -> dict[str, Any]:
    """A P.HostWalkInfo as plain data, its text split into its key=value fields."""
    d = {k: v for k, v in P.to_dict(info).items() if k != "text"}
    text = bytes(info.text).decode("ascii", "replace")
    word, fields = recording.mark(("x " + text.replace("end=", "reason=", 1)).encode())
    if "reason" in fields:
        fields["end"] = fields.pop("reason")
    d["text"] = text
    d.update(fields)
    d["flags"] = [f.name for f in P.WalkFlags if info.flags & f]
    return d
