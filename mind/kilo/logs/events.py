"""What the mind decided, as typed events, from any flight recording: the one place that reads it.

A recording holds each decision as a record (protocol/wire.toml "The typed records"): each request and its
answer, a play's begin, stop, verdict and end, each remote key's arrival and outcome, the state estimate's
changes, the behaviour's choices, the loop's second, the build, the Pi's supply, and what the watch compared
on every reading. What a mind recorded before a record existed holds none of that kind, except that the
sentences of the oldest (boots 1 to 31 in data/) are made into those records by the reader
(kernel/mind/record/old_text.h). Every analysis asks this module, which only names the records' numbers;
nothing here reads the log.

    plays(s)       PlayEvent per trick play (runs, the alive layer's small moves, the refused)
    keys(s)        KeyEvent per remote key outcome (and arrival, in a typed recording)
    states(s)      StateEvent per change of the state estimate
    postures(s)    PostureEvent per change of Kilo's posture: what was asked and by whom, what he is, down
                   (posture_at(ps, t): the one at a moment)
    activities(s)  ActivityEvent per change of who has the body
    wants(s)       WantEvent per change of the wish (what he was asked to end up doing)
    frames(s)      (t_us, seq) of each camera frame: when its last pixel had arrived
    timings(s)     TimingEvent per run of a stage, or why it did not run
    sheds(s)       ShedEvent: records not kept for want of room, the count so far
    pictures(s, kind)  the reduced or raw pictures, put together from their parts
    cameras(s)     CameraEvent per change of the camera's state (never its pictures)
    choices(s)     ChoiceEvent per behaviour choice
    loops(s)       LoopEvent per second (the loop's timing, the link's and the line's errors)
    boot(s)        BootInfo: the mind's build and options
    hellos(s)      HelloEvent per HELLO from the body (its frame, else its line)
    body_stats(s)  StatsEvent per STATS answer from the body (its frame, else its line)
    pi_power(s)    PiPowerEvent per change of the Pi's supply flags, or the Pi started again under the board
    watch(s)       WatchSample per reading the watch compared (typed recordings only)
    sleeps(s)      light sleep's starts and ends
    typed(s)       True when the recording has the typed records

Units: angles in degrees, loads in kg cm, times in microseconds of the mind's clock (``t_us``).
"""

from __future__ import annotations

import bisect
from dataclasses import dataclass, field
from typing import Any, Callable, Iterable

from kilo.core import recording
from kilo.logs import flight
from kilo.protocol import kilo_protocol as P

R = P.WalkRecord
A16 = 16.0


def typed(s: flight.Stream) -> bool:
    """Whether the mind that made the recording wrote typed records (host.walk_format 3 or later)."""
    return bool(s.rec.says["typed"])


# ---- plays ---------------------------------------------------------------------------------------

@dataclass
class PlayEvent:
    trick: str
    run: int                      # the run's id; 0: a play without a run (the alive layer's small moves)
    begin_us: int                 # asked (the run's start; a play without a run: its start)
    play_us: int | None = None    # its start on the body (the keyframes' times count from here)
    base_tick: int | None = None  # the body tick (low 16 bits) its keys count from
    end_us: int | None = None
    reason: str = "?"             # DONE STOPPED PREEMPTED FELL FAILED REFUSED; "?" its end not in the data
    why: str = ""
    speed: int | None = None      # 1/64
    mirror: bool = False
    design: int | None = None
    by: str = "other"             # remote, laptop, other
    battery_mv: int | None = None  # at its start
    mode: str | None = None
    end_battery_mv: int | None = None
    elapsed_ms: int | None = None
    expected_ticks: int | None = None
    stop_us: int | None = None    # stopped (the watch, or a stop asked): from here the keys are the way down
    #                               (its PLAY_STOP, or an older run's "stop" MARK; none before those)
    watch_stop_us: int | None = None  # the watch stopped it, here (its PLAY_STOP, or its "stopping" line)
    stop_cause: str | None = None  # WATCH, ASKED, REPLACED (a newer key's move: host.walk_format 7)
    stop_why: str = ""
    landing: tuple[int, int] | None = None  # the frame playing when it stopped, the frame the landing went on from
    verdict: dict[str, Any] | None = None   # what the watch saw (worst_deg, roll, model_roll, nose_up,
    #                                         model_nose_up, frame, at_ms, off_balance, refused, reached, and
    #                                         refused_by the check of the model's, and
    #                                         with the predictor's load: load_kgcm, over_s, adapted,
    #                                         joint, load_frame, margin_mm)
    reached: int = -1      # the last frame he got to, and the frame of its largest servo load: the verdict's,
    load_frame: int = -1   # else an older mind's words; -1 not known


def _verdict(p: dict[str, Any]) -> dict[str, Any] | None:
    if not p["has_verdict"]:
        return None
    d: dict[str, Any] = {"off_balance": bool(p["off_balance"]), "refused": bool(p["refused"]),
                         "reached": p["reached"] if p["reached"] >= 0 else None}
    if p["refused_by"]:
        d["refused_by"] = P.MoveCheck(p["refused_by"]).name
    if p["has_worst"]:
        d.update(at_ms=p["worst_at_ms"], frame=p["worst_frame"],
                 **{k: p[k] for k in ("worst_deg", "roll", "model_roll", "nose_up", "model_nose_up")})
    if p["predicted"]:
        d.update(overload=bool(p["overload"]), joint=p["load_joint"] if p["load_joint"] >= 0 else None,
                 load_frame=p["load_frame"] if p["load_frame"] >= 0 else None,
                 margin_mm=p["margin_mm"] if p["margin_mm"] > -3276.8 else None,
                 **{k: p[k] for k in ("load_kgcm", "over_s", "adapted")})
    return d


def plays(s: flight.Stream) -> list[PlayEvent]:
    """Every trick play in the recording, in time order (kernel/mind/record/plays.h puts each together)."""
    def there(v: int) -> int | None:
        return None if v < 0 else v

    known = flight._known
    return [PlayEvent(
        p["trick"], p["run"], p["begin_us"], known(p["play_us"]), there(p["base_tick"]), known(p["end_us"]), p["reason"],
        p["why"], there(p["speed"]), bool(p["mirror"]), there(p["design"]), _name(P.PlayBy, p["by"]).lower(),
        there(p["battery_mv"]), p["mode"] or None, there(p["end_battery_mv"]), there(p["elapsed_ms"]),
        there(p["expected_ticks"]), known(p["stop_us"]), known(p["watch_stop_us"]),
        P.StopCause(p["stop_cause"]).name if p["stop_cause"] >= 0 else None, p["stop_why"],
        (p["land_from"], p["land_to"]) if p["landing"] else None, _verdict(p), p["reached"], p["load_frame"])
        for p in s.rec.plays(s._lo, s._hi)]


# ---- keys ----------------------------------------------------------------------------------------

@dataclass
class KeyEvent:
    t_us: int
    grid: str          # "B3" ("?": a key of no table entry; "laptop": the laptop's TRICK)
    label: str
    outcome: str       # ACCEPTED DONE REFUSED IGNORED NO_ACTION CANCELLED REPLACED; DROPPED (minds before
    #                    host.walk_format 7: the queue of keys)
    reason: str        # NONE OTHER LAPTOP DISTANCE_GUARD BATTERY USB_POWER FROZEN FALLEN MODEL NO_BODY WALK
    detail: str = ""
    arg: int | None = None
    repeat: bool = False


def keys(s: flight.Stream) -> list[KeyEvent]:
    """Every remote key's outcome, and its arrival (ACCEPTED), in time order. A held key's repeats are in the
    oldest recordings only (a later one has their EVENT frames)."""
    return [KeyEvent(r.t_us, r.texts["grid"] or "?", r.texts["label"], P.KeyOutcome(r.rec.outcome).name,
                     P.KeyReason(r.rec.reason).name, r.texts["detail"], r.rec.arg, bool(r.rec.arg & 0x100))
            for r in s.of(R.KEY)]


# ---- the requests: every move asked of the one path ----------------------------------------------

@dataclass
class RequestEvent:
    t_us: int
    asker: str         # KEY LAPTOP BEHAVIOUR IDLE INTENT GUARD SLEEP MEASURE MIND
    what: str          # PLAY WALK POSTURE MAKE
    accepted: bool
    reason: str        # NONE when accepted; else as a key's (enum key_reason)
    check: str         # PLANNED HELD UNCHECKED LIMP: what judged the motion it makes
    name: str          # the trick, the gait, the posture, the move made
    detail: str = ""   # refused: why
    posture: str | None = None  # POSTURE: which (enum posture)
    id: int = 0        # PLAY: the player's play; MAKE: the maker's ticket


def requests(s: flight.Stream) -> list[RequestEvent]:
    """Every move asked of the request path (kernel/mind/request/request.h), in time order: who asked, what, the
    answer, and what judged the motion (UNCHECKED: the board's own posture change, no prediction or watch). A
    recording before host.walk_format 4 has none."""
    out = []
    for r in s.of(R.REQUEST):
        q = r.rec
        out.append(RequestEvent(r.t_us, P.RequestAsker(q.asker).name, P.RequestWhat(q.what).name, bool(q.accepted),
                                P.KeyReason(q.reason).name, P.RequestCheck(q.check).name, r.texts.get("name", ""),
                                r.texts.get("detail", ""),
                                P.Posture(q.posture).name if q.what == P.RequestWhat.POSTURE and q.posture != 255 else None,
                                q.id))
    return out


# ---- Kilo's posture and who has the body (kernel state/sensed.h, state/activity.h) -----------------

@dataclass
class PostureEvent:
    """One POSTURE record: the posture as the mind held it from here on."""
    t_us: int
    state: str               # is: the state estimate (enum estimate_state)
    before: str              # ... the one before (at the change that set it)
    confidence: int
    resting: str             # ... the last upright or fallen state it held
    down: bool               # the mind's one "down" (state/sensed.h down())
    reflex: bool             # the board's fall reflex holds him
    posture: str | None      # asked: the posture (enum posture), None for none
    asked: str               # ... as the estimate's prior: none stand sit rest limp
    source: str              # ... where it comes from: NONE GOAL PLAY_END REFLEX
    asker: str | None        # ... who asked (enum request_asker), None for the board or nobody
    pitch_deg: float         # the reading at the estimate's change
    roll_deg: float

    def is_posture(self) -> str | None:
        """What he is as a posture name (stand, sit, rest), None when the estimate has him in none."""
        return {"STANDING": "stand", "SITTING": "sit", "RESTING": "rest"}.get(self.state)


def postures(s: flight.Stream) -> list[PostureEvent]:
    """Every POSTURE record, in time order. A recording before host.walk_format 6 has none."""
    out = []
    for r in s.of(R.POSTURE):
        q = r.rec
        out.append(PostureEvent(
            r.t_us, P.EstimateState(q.state).name, P.EstimateState(q.before).name, q.confidence,
            P.EstimateState(q.resting).name, bool(q.down), bool(q.reflex),
            P.Posture(q.posture).name.lower() if q.posture in P.Posture._value2member_map_ else None,
            P.EstimateCmd(q.asked).name.lower(), P.PostureSource(q.source).name,
            P.RequestAsker(q.asker).name if q.asker in P.RequestAsker._value2member_map_ else None,
            q.pitch / A16, q.roll / A16))
    return out


def posture_at(ps: list[PostureEvent], t_us: int) -> PostureEvent | None:
    """The posture as the mind held it at t_us (the last record at or before it), None before the first."""
    i = bisect.bisect_right([p.t_us for p in ps], t_us)
    return ps[i - 1] if i > 0 else None


@dataclass
class ActivityEvent:
    """One ACTIVITY record: who had the body from here on."""
    t_us: int
    holder: str              # enum activity: IDLE TRICK WALK POSTURE_MOVE GET_UP MEASURE ...
    asker: str | None        # who asked the move under way (enum request_asker)
    flags: list[str]         # everything that had the body (flags activity_flags)
    name: str                # the move under way (the trick, the gait, the posture asked)


def activities(s: flight.Stream) -> list[ActivityEvent]:
    """Every ACTIVITY record, in time order. A recording before host.walk_format 6 has none."""
    out = []
    for r in s.of(R.ACTIVITY):
        q = r.rec
        flags = [f.name for f in P.ActivityFlags if int(q.flags) & int(f)]
        out.append(ActivityEvent(r.t_us, P.Activity(q.holder).name,
                                 P.RequestAsker(q.asker).name if q.asker in P.RequestAsker._value2member_map_ else None,
                                 flags, r.texts.get("name", "")))
    return out


@dataclass
class WantEvent:
    """One WANT record: the wish (kernel state/want.h), what a key or the laptop asked him to end up doing,
    as it changed: asked, a step on its way, and how it ended."""
    t_us: int
    step: str                # enum want_step: ASKED STOPPING GETTING_UP STANDING_UP MAKING, or its end STARTED
    #                          REFUSED REPLACED CLEARED
    kind: str                # enum want_kind: POSTURE TRICK WALK GET_UP MODE
    asker: str | None        # KEY or LAPTOP (enum request_asker)
    reason: str              # REFUSED: why (enum key_reason); else NONE
    grid: str                # the key ("B3"), or "laptop"
    name: str                # what was asked: the trick, the posture, the gait
    since_us: int            # when it was asked (the mind's clock)
    detail: str = ""         # its end in the mind's words (refused: why; replaced by ...)

    @property
    def ended(self) -> bool:
        return self.step in ("STARTED", "REFUSED", "REPLACED", "CLEARED")


def wants(s: flight.Stream) -> list[WantEvent]:
    """Every WANT record, in time order. A recording before host.walk_format 7 has none (its keys queued)."""
    out = []
    for r in s.of(R.WANT):
        q = r.rec
        out.append(WantEvent(r.t_us, P.WantStep(q.step).name, P.WantKind(q.kind).name,
                             P.RequestAsker(q.asker).name if q.asker in P.RequestAsker._value2member_map_ else None,
                             P.KeyReason(q.reason).name, r.texts.get("grid", ""), r.texts.get("name", ""),
                             q.since_ms * 1000, r.texts.get("detail", "")))
    return out


@dataclass
class CameraEvent:
    """One CAMERA record: the camera (kernel camera/camera.h) as it changed. The first is what the start found."""
    t_us: int
    state: str               # enum camera_state: ABSENT STARTING CAPTURING FAILED
    error: str               # enum camera_error; NONE
    sensor: int              # its chip id, 0: none read
    format: str              # enum camera_format
    width: int
    height: int
    fps: int


def cameras(s: flight.Stream) -> list[CameraEvent]:
    """Every CAMERA record, in time order. A recording before host.walk_format 8 has none."""
    return [CameraEvent(r.t_us, P.CameraState(r.rec.state).name, P.CameraError(r.rec.error).name, r.rec.sensor,
                        P.CameraFormat(r.rec.format).name, r.rec.width, r.rec.height, r.rec.fps)
            for r in s.of(R.CAMERA)]


# ---- what the camera sends, and the stages that look at it ------------------------------------------

@dataclass
class TimingEvent:
    """One TIMING record: a stage's run, or why it did not run."""
    t_us: int                # when it began, or would have
    stage: str               # a row of kilo_streams.STAGES
    result: str              # enum stage_result
    seq: int                 # its input's (the frame's)
    took_us: int

    @property
    def ran(self) -> bool:
        return self.result in ("RAN", "OVERRAN")


@dataclass
class ShedEvent:
    """One SHED record: records of a kind not kept, or kept again."""
    t_us: int
    kind: str                # enum walk_record
    why: str                 # enum shed_why
    seq: int
    count: int               # since boot


@dataclass
class PictureEvent:
    """One picture, from its parts."""
    kind: str                # REDUCED, RAW
    seq: int                 # the frame's
    width: int
    height: int
    format: str              # enum camera_format
    bytes: int
    parts: list[flight.PicturePart]

    @property
    def whole(self) -> bool:
        at = 0
        for p in self.parts:
            if p.head.offset != at:
                return False
            at += p.size
        return at == self.bytes

    def data(self, get: Callable[[bytes], bytes]) -> bytes:
        """Its bytes; get(sha256) gives a part the recording holds only the digest of. ValueError: not whole."""
        if not self.whole:
            raise ValueError(f"{self.kind} {self.seq}: a part of it is not in the recording")
        return b"".join(p.data if p.data is not None else get(p.sha256) for p in self.parts)


def _name(e: Any, v: int) -> str:
    return e(v).name if v in e._value2member_map_ else str(v)


def frames(s: flight.Stream) -> list[tuple[int, int]]:
    """(when its last pixel had arrived, seq) of every camera frame the worker got to."""
    return [(r.rec.t_us_hi << 32 | r.rec.t_us_lo, r.rec.seq) for r in s.of(R.FRAME)]


def timings(s: flight.Stream) -> list[TimingEvent]:
    def begun(t: int, start: int) -> int:  # the record's u32 on the recording's clock: the time next to t
        return t + ((start - t + (1 << 31)) & 0xFFFFFFFF) - (1 << 31)

    return [TimingEvent(begun(r.t_us, r.rec.start_us), _name(P.Stage, r.rec.stage).lower(),
                        _name(P.StageResult, r.rec.result), r.rec.seq, r.rec.took_us) for r in s.of(R.TIMING)]


def sheds(s: flight.Stream) -> list[ShedEvent]:
    return [ShedEvent(r.t_us, _name(R, r.rec.kind), _name(P.ShedWhy, r.rec.why), r.rec.seq, r.rec.count)
            for r in s.of(R.SHED)]


def pictures(s: flight.Stream, kind: int) -> list[PictureEvent]:
    """The pictures of a kind (REDUCED, RAW), by their frame."""
    out: dict[int, PictureEvent] = {}
    for p in s.parts:
        if p.kind == kind:
            h = p.head
            out.setdefault(h.seq, PictureEvent(R(kind).name, h.seq, h.width, h.height, _name(P.CameraFormat, h.format),
                                               h.bytes, [])).parts.append(p)
    return list(out.values())


# ---- the state estimate, the behaviour -----------------------------------------------------------

@dataclass
class StateEvent:
    t_us: int
    state: str
    before: str
    asked: str
    confidence: int
    pitch_deg: float
    roll_deg: float


def states(s: flight.Stream) -> list[StateEvent]:
    """Every change of the state estimate: from the POSTURE records (host.walk_format 6: the records where
    its state changed), or the STATE records before them."""
    out, prev = [], None
    for e in postures(s):
        if (e.state != e.before) if prev is None else (e.state != prev):
            out.append(StateEvent(e.t_us, e.state, e.before, e.asked, e.confidence, e.pitch_deg, e.roll_deg))
        prev = e.state
    if prev is not None:
        return out
    return [StateEvent(r.t_us, P.EstimateState(r.rec.state).name, P.EstimateState(r.rec.before).name,
                       P.EstimateCmd(r.rec.asked).name.lower(), r.rec.confidence, r.rec.pitch / A16, r.rec.roll / A16)
            for r in s.of(R.STATE)]


@dataclass
class ChoiceEvent:
    t_us: int
    chosen: str
    reason: str
    energy: int
    curiosity: int
    sociability: int
    arousal: int


def choices(s: flight.Stream) -> list[ChoiceEvent]:
    return [ChoiceEvent(r.t_us, r.texts["chosen"], r.texts["reason"], r.rec.energy, r.rec.curiosity,
                        r.rec.sociability, r.rec.arousal) for r in s.of(R.CHOICE)]


# ---- the loop, the build, the body's answers, the Pi's supply ------------------------------------

@dataclass
class LoopEvent:
    t_us: int
    passes: int
    period_max_us: int
    period_mean_us: int
    work_max_us: int
    light_sleep: bool = False
    decode_errors: int | None = None  # since boot
    crc_errors: int | None = None
    cobs_errors: int | None = None
    overflow_errors: int | None = None
    line_breaks: int | None = None
    line_overruns: int | None = None  # the FIFO's and the RX ring's
    work_mean_us: int | None = None   # (the sentences do not say)


def loops(s: flight.Stream) -> list[LoopEvent]:
    """The loop's seconds (an older recording's: only while the mind kept its status lines)."""
    def said(v: int) -> int | None:  # (all ones: its line did not say)
        return None if v == 0xFFFFFFFF else v

    return [LoopEvent(r.t_us, r.rec.passes, r.rec.period_max, r.rec.period_mean, r.rec.work_max,
                      bool(r.rec.flags & P.LoopFlags.LIGHT_SLEEP), said(r.rec.decode_errors), said(r.rec.crc_errors),
                      said(r.rec.cobs_errors), said(r.rec.overflow_errors), said(r.rec.line_break),
                      None if said(r.rec.fifo_overruns) is None else r.rec.fifo_overruns + r.rec.ring_full,
                      said(r.rec.work_mean)) for r in s.of(R.LOOP)]


@dataclass
class BootInfo:
    t_us: int
    build: str                    # 8 hex digits
    options: dict[str, str] = field(default_factory=dict)  # REAR_UP=1 ... (the build's KILO_ options)
    marker: str = ""
    notes: list[str] = field(default_factory=list)  # older minds' first line: its words in parentheses


def boot(s: flight.Stream) -> BootInfo | None:
    """The mind's build and options: its BOOT record."""
    for r in s.of(R.BOOT):
        b = r.rec
        opts = {k.upper(): str(getattr(b, k)) for k in ("behaviour", "record_save", "light_sleep", "sound",
                                                         "mdns", "boot_probe", "planner_bench") if getattr(b, k) != 255}
        marker = r.texts["marker"]
        if r.made:  # an older mind's line: what it said in brackets
            return BootInfo(r.t_us, f"{b.build:08x}", opts, "", [x for x in marker.split("; ") if x])
        return BootInfo(r.t_us, f"{b.build:08x}", opts, marker)
    return None


@dataclass
class HelloEvent:
    t_us: int
    proto: str          # "3.4"
    build: str          # 8 hex digits
    reset_cause: str


def _answers(s: flight.Stream, msg: int, cls: Any) -> list[tuple[int, Any]]:
    """The body's frames of a type; a saved log's: made of its lines."""
    i = s._items(R.RX)
    at = i["t_us"][i["msg"] == msg].tolist()
    return [(t, m) for t, m in zip(at, cls.rows(s.rec.rows(R.RX, msg))) if s._lo <= t <= s._hi]


def hellos(s: flight.Stream) -> list[HelloEvent]:
    """Each HELLO the body sent."""
    return [HelloEvent(t, f"{m.proto_major}.{m.proto_minor}", f"{m.fw_build:08x}",
                       P.ResetCause(m.reset_cause).name if m.reset_cause in P.ResetCause._value2member_map_ else "?")
            for t, m in _answers(s, P.MsgId.HELLO, P.Hello)]


@dataclass
class StatsEvent:
    t_us: int
    uptime_s: int
    overruns: int
    max_tick_us: int
    pose_dropped: int
    pose_underruns: int
    batt_scale_pm: int


def body_stats(s: flight.Stream) -> list[StatsEvent]:
    """Each STATS the body answered."""
    return [StatsEvent(t, m.uptime_s, m.overruns, m.max_tick_us, m.pose_dropped, m.pose_underruns, m.batt_scale_pm)
            for t, m in _answers(s, P.MsgId.STATS, P.Stats)]


@dataclass
class PiPowerEvent:
    t_us: int
    event: str          # FIRST NOW BETWEEN BACK RESTARTED
    throttled: int | None
    under_voltage: bool  # now (NOW) or between two looks (BETWEEN)


def pi_power(s: flight.Stream) -> list[PiPowerEvent]:
    out = []
    for r in s.of(R.PI_POWER):
        e, bits = P.PiPowerEvent(r.rec.event).name, r.rec.throttled
        uv = (e == "NOW" and bool(bits & 1)) or (e == "BETWEEN" and bool(bits & 0x10000))
        out.append(PiPowerEvent(r.t_us, e, None if e == "RESTARTED" else bits, uv))
    return out


def sleeps(s: flight.Stream) -> list[tuple[int, bool]]:
    """Light sleep's starts (True) and ends (False)."""
    out = []
    for x in s.rec.sleeps(s._lo, s._hi):
        out += [(t, on) for t, on in ((x["begin_us"], True), (x["end_us"], False)) if t != recording.NO_TIME]
    return out


# ---- the watch -----------------------------------------------------------------------------------

@dataclass
class WatchSample:
    """What the watch made of one reading of a play. Pairs: the roll, TELEMETRY's pitch (nose down +), deg."""
    t_us: int
    tick: int            # the TELEMETRY's it judged
    at_ms: int           # the watch's clock (the play's, less holds)
    frame: int
    expected: tuple[float, float]
    off: tuple[float, float]    # the reading less that (RESIDUAL), and how fast it changes, deg/s
    rate: tuple[float, float]
    ahead: tuple[float, float]  # past the attitudes the move passes through, after the projection
    room: tuple[float, float]
    takes: tuple[bool, bool]    # the board takes the error back that way
    watched: bool        # a rule judged it
    past: bool
    over: int            # readings past the room in a row
    action: str | None = None   # enum watch_action; None: a recording that does not say (WATCH)
    rule: str = "NONE"          # enum watch_rule, and the axis it is about
    axis: int = 0


@dataclass
class Off:
    """One RESIDUAL, with what its EXPECTED says of the moment: how far off the model he was, whatever moved him."""
    t_us: int
    tick: int
    move: str            # enum watch_move: PLAY LANDING WAY_BACK WALK
    frame: int
    predicted: tuple[bool, bool]  # the model predicts that axis (a walk's roll it does not)
    off: tuple[float, float]      # the roll, TELEMETRY's pitch: deg
    rate: tuple[float, float]     # deg/s
    grown: tuple[float, float]    # deg, while the board's correction acts


def offs(s: flight.Stream) -> list[Off]:
    """Every RESIDUAL, in time order; none before host.walk_format 10."""
    out, e, t = [], None, 0
    for r in s.typed:
        if r.kind == R.EXPECTED:
            e, t = r.rec, r.t_us
        elif r.kind == R.RESIDUAL and e is not None and e.tick == r.rec.tick:
            q = r.rec
            out.append(Off(t, q.tick, P.WatchMove(e.move).name, e.frame,
                           (bool(e.flags & P.ExpectedFlags.ROLL), bool(e.flags & P.ExpectedFlags.PITCH)),
                           (q.roll / A16, q.pitch / A16), (q.rate_roll / A16, q.rate_pitch / A16),
                           (q.grown_roll / A16, q.grown_pitch / A16)))
    return out


def watch(s: flight.Stream) -> list[WatchSample]:
    """Each reading of a play the mind's watch compared (kernel/mind/record/plays.h Watched); none in a recording
    before the typed records. Before RESIDUAL (WATCH) how far off he was is the TELEMETRY less what was expected."""
    recorded = {(o.t_us, o.tick): o for o in offs(s)}
    tel = [] if recorded else s.telemetry()
    out: list[WatchSample] = []
    n = 0
    for w in s.rec.watched(s._lo, s._hi):
        o = recorded.get((w["t_us"], w["tick"]))
        while n < len(tel) and tel[n][0] <= w["t_us"]:
            n += 1
        m = next((m for _, m in reversed(tel[max(0, n - 5):n]) if m.tick == w["tick"]), None)
        if o is not None:
            off, rate = o.off, o.rate
        elif m is not None:
            off = (m.roll / A16 - w["expected"][0], m.pitch / A16 - w["expected"][1])
            b = out[-1] if out else None
            dt = (w["t_us"] - b.t_us) / 1e6 if b is not None and w["t_us"] - b.t_us < 200_000 else 0.0
            rate = ((off[0] - b.off[0]) / dt, (off[1] - b.off[1]) / dt) if b is not None and dt > 0 else (0.0, 0.0)
        else:
            continue
        out.append(WatchSample(w["t_us"], w["tick"], w["at_ms"], w["frame"], tuple(w["expected"]), off, rate,
                               tuple(w["ahead"]), tuple(w["room"]), tuple(map(bool, w["takes"])), bool(w["watched"]),
                               bool(w["past"]), w["over"], P.WatchAction(w["action"]).name if w["action"] >= 0 else None,
                               P.WatchRule(w["rule"]).name, w["axis"]))
    return out


def watched_again(seen: Iterable[tuple[int, P.RecExpected, P.RecResidual, P.RecJudged]]) -> list[WatchSample]:
    """The same of the watch run again (kilo.logs.stages.watched)."""
    G = P.JudgedFlags
    return [WatchSample(t, e.tick, e.at_ms, e.frame, (e.roll / A16, e.pitch / A16), (r.roll / A16, r.pitch / A16),
                        (r.rate_roll / A16, r.rate_pitch / A16), (j.ahead_roll / A16, j.ahead_pitch / A16),
                        (j.room_roll / A16, j.room_pitch / A16), (bool(j.flags & G.TAKES_ROLL), bool(j.flags & G.TAKES_PITCH)),
                        bool(j.flags & G.WATCHED), bool(j.flags & G.PAST), j.over, P.WatchAction(j.action).name,
                        P.WatchRule(j.rule).name, j.axis) for t, e, r, j in seen]
