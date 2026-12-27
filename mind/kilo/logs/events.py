"""What the mind decided, as typed events, from any flight recording: the one place that reads it.

A recording made by a mind with the typed records (host.walk_format 3 or later, 4 adding each request, 5 the battery (read by kilo.logs.battery.PackAtRest), 6 Kilo's posture and who has the body, 7 the wish, 8 the camera, 9 its frames and pictures, the stages' timing and what was shed:
protocol/wire.toml "The typed records", kernel/mind/record/recorder.h) holds each decision as data: each
request and its answer, a play's begin, stop, verdict and
end, each remote key's arrival and outcome, the state estimate's changes, the behaviour's choices, the
loop's second, the build, the Pi's supply, and what the watch compared on every reading. A recording made
before them (boots 1 to 31 in data/) holds the same facts as log sentences and MARK lines. Every analysis
asks this module, and gets the same events from either; the text is read here and nowhere else.

    plays(s)       PlayEvent per trick play (runs, the alive layer's small moves, the refused)
    keys(s)        KeyEvent per remote key outcome (and arrival, in a typed recording)
    states(s)      StateEvent per change of the state estimate
    postures(s)    PostureEvent per change of Kilo's posture: what was asked and by whom, what he is, down
                   (posture_at(ps, t): the one at a moment)
    activities(s)  ActivityEvent per change of who has the body
    wants(s)       WantEvent per change of the wish (what he was asked to end up doing)
    frames(s)      (t_us, seq) of each camera frame: when its last pixel had arrived
    timings(s)     TimingEvent per run of a stage, or why it did not run
    times(s)       TimesEvent per second and stage of the control loop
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
    sleeps(s)      light sleep's starts and ends (its log lines: no typed record yet)
    off_path_words(why)  an older rear-up guard's numbers from its words
    typed(s)       True when the recording has the typed records

Units: angles in degrees, loads in kg cm, times in microseconds of the mind's clock (``t_us``).
"""

from __future__ import annotations

import bisect
import re
from dataclasses import dataclass, field
from typing import Any, Callable

from kilo.logs import flight
from kilo.protocol import kilo_protocol as P

R = P.WalkRecord
A16 = 16.0


def typed(s: flight.Stream) -> bool:
    """Whether the recording holds the typed records (a mind of host.walk_format 3 or later). A stretch of
    such a recording with none in it holds no sentences to read either: the same empty answer."""
    return bool(s.typed)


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
    source: str = "typed"
    marks: dict[str, str] = field(default_factory=dict)      # an older recording's trick MARK fields as they are
    end_marks: dict[str, str] = field(default_factory=dict)  # ... and its end MARK's
    ended_line: bool = field(default=False, repr=False)   # (reading an older recording: its end line seen)


def _mode(v: int) -> str | None:
    return None if v == 0xFF else P.Mode(v).name if v in P.Mode._value2member_map_ else str(v)


def _verdict_typed(v: Any) -> dict[str, Any]:
    d: dict[str, Any] = {"off_balance": bool(v.off_balance), "refused": bool(v.refused), "reached": v.reached}
    if v.has_worst:
        d.update(worst_deg=v.worst / A16, at_ms=v.worst_at_ms, frame=v.worst_frame, roll=v.roll / A16,
                 model_roll=v.model_roll / A16, nose_up=v.nose_up / A16, model_nose_up=v.model_nose_up / A16)
    if v.predicted:
        d.update(load_kgcm=v.load / 100, over_s=v.over / 100, overload=bool(v.overload), adapted=v.adapted,
                 joint=v.load_joint, load_frame=v.load_frame, margin_mm=v.margin / 10)
    return d


def _verdict_mind(v: Any, tel: dict[int, Any], expected: dict[int, Any]) -> dict[str, Any]:
    """A VERDICT record; the worst reading's own numbers from the TELEMETRY and the EXPECTED it names by tick."""
    d: dict[str, Any] = {"off_balance": bool(v.off_balance), "refused": v.refused != P.MoveCheck.NONE,
                         "reached": v.reached}
    if v.refused != P.MoveCheck.NONE:
        d["refused_by"] = P.MoveCheck(v.refused).name
    if v.has_worst:
        d.update(worst_deg=abs(v.worst) / A16, axis="pitch" if v.worst_axis else "roll", at_ms=v.worst_at_ms,
                 frame=v.worst_frame)
        m, e = tel.get(v.worst_tick), expected.get(v.worst_tick)
        if m is not None and e is not None:
            d.update(roll=m.roll / A16, model_roll=e.roll / A16, nose_up=-m.pitch / A16, model_nose_up=-e.pitch / A16)
    if v.loaded:
        d.update(load_kgcm=v.load / 100, over_s=v.over / 100, adapted=v.adapted, joint=v.load_joint,
                 load_frame=v.load_frame, margin_mm=v.margin / 10)
    return d


def _verdict_text(f: dict[str, str]) -> dict[str, Any]:
    def num(k: str, scale: float = 1.0) -> float | None:
        try:
            return int(f[k]) / scale
        except (KeyError, ValueError):
            return None
    d: dict[str, Any] = {"off_balance": f.get("off_balance") == "1", "refused": f.get("refused") == "1",
                         "reached": None if num("reached") is None else int(num("reached"))}
    if "worst" in f:
        d.update(worst_deg=num("worst", 10), at_ms=int(num("at_ms") or 0), frame=int(num("frame") or 0),
                 roll=num("roll", 10), model_roll=num("model_roll", 10), nose_up=num("nose_up", 10),
                 model_nose_up=num("model_nose_up", 10))
    if "load" in f:
        d.update(load_kgcm=num("load", 100), over_s=num("over", 100), overload=f.get("overload") == "1",
                 adapted=int(num("adapted") or 0), joint=None if num("joint") is None else int(num("joint")),
                 load_frame=None if num("load_frame") is None else int(num("load_frame")), margin_mm=num("margin", 10))
    return d


def _play_marks(s: flight.Stream, p: PlayEvent) -> None:
    """The play's start on the body: its "play" MARK (and the tick its keys count from)."""
    hi = p.end_us if p.end_us is not None else p.begin_us + 60_000_000
    m = next((m for m in s.marks if m.word == "play" and p.begin_us <= m.t_us <= hi), None)
    if m is not None:
        p.play_us = m.t_us
        if m.fields.get("tick", "").isdigit():
            p.base_tick = int(m.fields["tick"])


def _plays_typed(s: flight.Stream) -> list[PlayEvent]:
    out: list[PlayEvent] = []
    open_: dict[int, PlayEvent] = {}  # by run (0: the one without a run)
    expected = s.of(R.EXPECTED)
    tel = s.telemetry() if expected else []
    for r in s.typed:
        if r.kind == R.PLAY_BEGIN:
            b = r.rec
            p = PlayEvent(r.texts.get("trick", "?"), b.run, r.t_us, speed=b.speed or None, mirror=bool(b.mirror),
                          design=b.design or None, by=P.PlayBy(b.by).name.lower() if b.by in P.PlayBy._value2member_map_ else "other",
                          battery_mv=b.battery_mv or None, mode=_mode(b.mode))
            out.append(p)
            open_[b.run] = p
        elif r.kind in (R.PLAY_STOP, R.PLAY_VERDICT, R.VERDICT, R.PLAY_END) and r.rec.run in open_:
            p = open_[r.rec.run]
            if r.kind == R.PLAY_STOP:
                p.stop_us, p.stop_cause = r.t_us, P.StopCause(r.rec.cause).name
                p.stop_why = r.texts.get("why", "")
                if r.rec.cause == P.StopCause.WATCH:
                    p.watch_stop_us = r.t_us
                if r.rec.landing:
                    p.landing = (r.rec.land_from, r.rec.land_to)
            elif r.kind == R.PLAY_VERDICT:
                p.verdict = _verdict_typed(r.rec)
            elif r.kind == R.VERDICT:
                near = (p.begin_us, r.t_us)  # (a tick is 16 bits: this play's)
                p.verdict = _verdict_mind(r.rec, {m.tick: m for t, m in tel if near[0] <= t <= near[1]},
                                          {x.rec.tick: x.rec for x in expected if near[0] <= x.t_us <= near[1]})
            else:
                e = r.rec
                p.end_us, p.reason, p.why = r.t_us, P.PlayEnd(e.reason).name, r.texts.get("why", "")
                p.end_battery_mv, p.elapsed_ms, p.expected_ticks = e.battery_mv or None, e.elapsed_ms, e.expected_ticks
                del open_[e.run]
    for p in out:
        _play_marks(s, p)
        if p.run == 0 and p.play_us is None:
            p.play_us = p.begin_us
    return out


# the log's sentences of a play (the trick player's), for recordings before the typed records
_PLAYING = re.compile(r"^trick (\S+): playing \(id (\d+), speed (\d+)/64(, mirrored)?(?:, design (\d+))?\)"
                      r"(?:, from body tick (\d+))?")
_DONE_LINE = re.compile(r"^trick (\S+): (DONE|STOPPED|PREEMPTED|FELL|TRICK_DONE \w+) after (\d+) ms(?: \(expected (\d+) ticks)?")
_FAIL_LINE = re.compile(r"^trick (\S+): (refused: .*|no link.*|the body .*|POSE .*)")
_NEAR_US = 50_000  # an older recorder wrote a run's trick MARK just after the player's "playing" line
_STOPPING = re.compile(r"^trick (\S+): (.*): stopping$")
_LANDING = re.compile(r"^trick (\S+): landing: from (\S*) the planned way down")


def _plays_text(s: flight.Stream) -> list[PlayEvent]:
    out: list[PlayEvent] = []
    marks = s.marks
    # the runs: their MARK lines
    for i, m in enumerate(marks):
        if m.word != "trick" or "trick" not in m.fields:
            continue
        f = m.fields
        p = PlayEvent(f["trick"], int(f.get("id", "0") or 0), m.t_us, speed=int(f["speed"]) if "speed" in f else None,
                      mirror=f.get("mirror") == "1", design=int(f["design"]) if "design" in f else None,
                      by=f.get("by", "other"), battery_mv=int(f["battery_mv"]) if "battery_mv" in f else None,
                      mode=f.get("mode"), source="text", marks=dict(f))
        nxt = next((x.t_us for x in marks[i + 1:] if x.word == "trick"), None)
        run = s.run(p.run) if p.run else None
        last = run.end_us + 1000 if run is not None and run.end_us is not None else None  # its end MARK by then
        for x in marks[i + 1:]:
            if p.end_us is not None:  # ended: its watch MARK may come in the same moment
                if x.word == "watch" and x.t_us <= p.end_us + 1000 and p.verdict is None:
                    p.verdict = _verdict_text(x.fields)
                if x.t_us > p.end_us + 1000:
                    break
                continue
            if nxt is not None and x.t_us >= nxt and not (x.word == "end" or (x.word == "watch" and x.t_us == nxt)):
                break  # (an older recorder wrote the end and the watch in the moment the next run began)
            if x.word == "play" and p.play_us is None:
                p.play_us = x.t_us
            elif x.word == "stop" and p.stop_us is None:
                p.stop_us = x.t_us
            elif x.word == "watch":
                p.verdict = _verdict_text(x.fields)
            elif x.word == "end" and ("elapsed_ms" in x.fields or (last is not None and x.t_us <= last)):
                g = x.fields
                p.end_us, p.reason, p.why = x.t_us, g.get("reason", "?"), g.get("why", "")
                p.elapsed_ms = int(g["elapsed_ms"]) if g.get("elapsed_ms", "").isdigit() else None
                p.expected_ticks = int(g["expected_ticks"]) if g.get("expected_ticks", "").isdigit() else None
                p.end_battery_mv = int(g["battery_mv"]) if g.get("battery_mv", "").isdigit() else None
                p.end_marks = dict(g)
        out.append(p)
    # the plays the runs do not hold (the alive layer's, a recording without MARKs): the player's lines
    _log_plays([(g.t_us, g.text) for g in s.logs], out)
    for m in s.marks:  # the alive layer's asking (its MARK): the play's begin; where no play's lines follow,
        if m.word != "alive":  # asked, not known to play
            continue
        p = next((p for p in out if not p.run and p.begin_us == p.play_us and 0 <= p.begin_us - m.t_us <= _NEAR_US), None)
        if p is not None:
            p.begin_us = m.t_us
        else:
            out.append(PlayEvent(m.fields.get("trick", "alive"), 0, m.t_us, source="text"))
    out.sort(key=lambda p: p.begin_us)
    return out


def _log_plays(lines: list[tuple[int, str]], out: list[PlayEvent]) -> None:
    """The plays in the player's log lines, joined to the runs already in out (their MARKs')."""
    cur: PlayEvent | None = None
    for t_us, t in lines:
        g = _Line(t_us, t)
        if mt := _PLAYING.match(t):
            inside = next((p for p in out if p.run and p.trick == mt.group(1) and p.begin_us - _NEAR_US <= g.t_us
                           and (p.end_us is None or g.t_us <= p.end_us)), None)
            if inside is not None:
                cur = inside
                if cur.play_us is None:
                    cur.play_us = g.t_us
                cur.base_tick = int(mt.group(6)) if mt.group(6) else None
                continue
            cur = PlayEvent(mt.group(1), 0, g.t_us, play_us=g.t_us, speed=int(mt.group(3)), mirror=bool(mt.group(4)),
                            design=int(mt.group(5)) if mt.group(5) else None, source="text",
                            base_tick=int(mt.group(6)) if mt.group(6) else None)
            out.append(cur)
            continue
        if cur is None:
            continue
        if (m := _STOPPING.match(t)) and m.group(1) == cur.trick and not cur.stop_why:
            cur.stop_why = m.group(2)
            cur.stop_cause = "WATCH"
            cur.watch_stop_us = g.t_us
            if cur.run == 0 and cur.stop_us is None:
                cur.stop_us = g.t_us
        elif (m := _LANDING.match(t)) and m.group(1) == cur.trick:
            cur.landing = (-1, -1)  # (the frames' names only: their numbers are the typed record's)
        elif not cur.ended_line:  # the player's own words for how it ended (an older run's end MARK could differ)
            if (m := _DONE_LINE.match(t)) and m.group(1) == cur.trick:
                cur.ended_line = True
                said = m.group(2).replace("TRICK_DONE ", "")
                if cur.reason not in ("?", said):  # the MARK disagreed (an older recorder's): the player's words
                    cur.elapsed_ms = cur.expected_ticks = None
                    cur.why = ""
                cur.reason = said
                cur.end_us = cur.end_us if cur.end_us is not None and cur.run else g.t_us
                cur.elapsed_ms = int(m.group(3)) if cur.elapsed_ms is None else cur.elapsed_ms
                if cur.expected_ticks is None and m.group(4):
                    cur.expected_ticks = int(m.group(4))
            elif (m := _FAIL_LINE.match(t)) and m.group(1) == cur.trick:
                cur.ended_line = True
                cur.reason = "REFUSED" if m.group(2).startswith("refused") else "FAILED"
                cur.end_us = cur.end_us if cur.end_us is not None and cur.run else g.t_us
                cur.why = cur.why or m.group(2)
    for p in out:
        if p.stop_us is not None and p.stop_cause is None:
            p.stop_cause = "ASKED"
    out.sort(key=lambda p: p.begin_us)


@dataclass
class _Line:
    t_us: int
    text: str


def plays(s: flight.Stream) -> list[PlayEvent]:
    """Every trick play in the recording, in time order."""
    return _plays_typed(s) if typed(s) else _plays_text(s)


def plays_in_log(lines: list[tuple[int, str]]) -> list[PlayEvent]:
    """The plays a saved log's text holds (a card's log with no recording beside it): its lines alone."""
    out: list[PlayEvent] = []
    _log_plays(lines, out)
    return out


_OFF_PATH = re.compile(r"off the path in [\w:]+: (?:nose up )?(-?[\d.]+)(?: deg)?, the model (-?[\d.]+)")


def off_path_words(why: str) -> tuple[float, float] | None:
    """The nose up and the model's in an older rear-up guard's words ("off the path in rear: nose up 20.1, the
    model 31.0"), which recordings before the watch's one rule hold; None for any other why."""
    m = _OFF_PATH.search(why or "")
    return (float(m.group(1)), float(m.group(2))) if m else None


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
    source: str = "typed"


_KEY_MARK = re.compile(r"^(\S+) \((0x[0-9A-Fa-f]+)(?:, (.*?))?\)( repeat)?$")
_KEY_LINE = re.compile(r"^remote (\S+) \((0x[0-9A-Fa-f]+)(?:, (.*?))?\)( repeat)?: (.*)$")


# A key's move the model refused: "<trick> refused: <why>"; older minds' rear-up said "rear_up failed: <why>"
# (their recordings only: a mind with the one request path words every trick key's refusal alike).
_MODEL_REFUSED_OLD = ("rear_up failed",)


def _key_outcome_text(did: str) -> tuple[str, str]:
    low = did.lower()
    if low.startswith("ignored"):
        return "IGNORED", "NONE"
    if low.startswith("no action"):
        return "NO_ACTION", "NONE"
    if low.startswith("dropped"):
        return "DROPPED", "NONE"
    if low.startswith("cancelled"):
        return "CANCELLED", "NONE"
    if low.startswith("replaced by"):
        return "REPLACED", "NONE"
    refused = ("refused" in low or " failed" in low or low.startswith("walk failed") or "failed:" in low)
    if not refused:
        return "DONE", "NONE"
    for word, why in (("laptop client", "LAPTOP"), ("distance guard", "DISTANCE_GUARD"), ("usb power", "USB_POWER"),
                      ("frozen", "FROZEN"), ("gets him up", "FALLEN"), ("telemetry", "NO_BODY"),
                      ("battery", "BATTERY"), ("walk failed", "WALK")):
        if word in low:
            return "REFUSED", why
    return "REFUSED", "MODEL" if " refused: " in low or any(w in low for w in _MODEL_REFUSED_OLD) else "OTHER"


def keys(s: flight.Stream) -> list[KeyEvent]:
    """Every remote key's outcome (and, in a typed recording, its arrival: ACCEPTED), in time order. A held
    key's repeats are in the old recordings' text only (a typed one has their EVENT frames)."""
    if typed(s):
        out = []
        for r in s.of(R.KEY):
            k = r.rec
            out.append(KeyEvent(r.t_us, r.texts.get("grid", "?"), r.texts.get("label", ""), P.KeyOutcome(k.outcome).name,
                                P.KeyReason(k.reason).name, r.texts.get("detail", ""), k.arg, bool(k.arg & 0x100)))
        return out
    out = keys_in_log([(g.t_us, g.text) for g in s.logs])
    for m in s.marks:  # a key's arrival inside a run (its MARK)
        if m.word == "key" and (k := _KEY_MARK.match(m.fields.get("text", ""))):
            out.append(KeyEvent(m.t_us, k.group(1), k.group(3) or "", "ACCEPTED", "NONE", "", int(k.group(2), 16),
                                bool(k.group(4)), "text"))
    out.sort(key=lambda k: k.t_us)
    return out


def keys_in_log(lines: list[tuple[int, str]]) -> list[KeyEvent]:
    """The key outcomes a log's text holds (a recording before the typed records, or a saved log)."""
    out = []
    for t_us, text in lines:
        g = _Line(t_us, text)
        m = _KEY_LINE.match(g.text)
        if not m:
            continue
        grid, code, label, rep, did = m.groups()
        outcome, reason = _key_outcome_text(did)
        out.append(KeyEvent(g.t_us, grid, label or "", outcome, reason, did, int(code, 16), bool(rep), "text"))
    return out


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


# ---- Kilo's posture and who has the body (kernel state/posture.h, state/activity.h) -----------------

@dataclass
class PostureEvent:
    """One POSTURE record: the posture as the mind held it from here on."""
    t_us: int
    state: str               # is: the state estimate (enum estimate_state)
    before: str              # ... the one before (at the change that set it)
    confidence: int
    resting: str             # ... the last upright or fallen state it held
    down: bool               # the mind's one "down" (state/posture.h down())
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


@dataclass
class TimesEvent:
    """One TIMES record: a second's runs of a stage of the control loop (one over its budget is a TIMING)."""
    t_us: int
    stage: str
    runs: int
    sum_us: int
    max_us: int


def times(s: flight.Stream) -> list[TimesEvent]:
    return [TimesEvent(r.t_us, _name(P.Stage, r.rec.stage).lower(), r.rec.runs, r.rec.sum_us, r.rec.max_us)
            for r in s.of(R.TIMES)]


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


_STATE_LINE = re.compile(r"^state: (\S+) -> (\S+) \(pitch ([-+\d.]+) roll ([-+\d.]+), asked (\S+), confidence (\d+)\)")


def states(s: flight.Stream) -> list[StateEvent]:
    """Every change of the state estimate: from the POSTURE records (host.walk_format 6: the records where
    its state changed), the STATE records before them, or the log's sentences before the typed records."""
    if typed(s):
        ps = postures(s)
        if ps:
            out, prev = [], None
            for e in ps:
                if (e.state != e.before) if prev is None else (e.state != prev):
                    out.append(StateEvent(e.t_us, e.state, e.before, e.asked, e.confidence, e.pitch_deg, e.roll_deg))
                prev = e.state
            return out
        return [StateEvent(r.t_us, P.EstimateState(r.rec.state).name, P.EstimateState(r.rec.before).name,
                           P.EstimateCmd(r.rec.asked).name.lower(), r.rec.confidence, r.rec.pitch / A16, r.rec.roll / A16)
                for r in s.of(R.STATE)]
    out = []
    marks = [m for m in s.marks if m.word == "state" and "to" in m.fields]
    if marks:
        for m in marks:
            f = m.fields
            out.append(StateEvent(m.t_us, f["to"], f.get("from", "?"), f.get("asked", "none"),
                                  int(f.get("confidence", "0")), int(f.get("pitch_a16", "0")) / A16,
                                  int(f.get("roll_a16", "0")) / A16))
        return out
    for g in s.logs:
        if m := _STATE_LINE.match(g.text):
            out.append(StateEvent(g.t_us, m.group(2), m.group(1), m.group(5), int(m.group(6)), float(m.group(3)),
                                  float(m.group(4))))
    return out


@dataclass
class ChoiceEvent:
    t_us: int
    chosen: str
    reason: str
    energy: int
    curiosity: int
    sociability: int
    arousal: int


_CHOICE_LINE = re.compile(r"^behaviour: (\S+) \((.*?)\) energy (\d+)% curiosity (\d+)% sociability (\d+)% arousal (\d+)%")


def choices(s: flight.Stream) -> list[ChoiceEvent]:
    if typed(s):
        return [ChoiceEvent(r.t_us, r.texts.get("chosen", ""), r.texts.get("reason", ""), r.rec.energy, r.rec.curiosity,
                            r.rec.sociability, r.rec.arousal) for r in s.of(R.CHOICE)]
    return [ChoiceEvent(g.t_us, m.group(1), m.group(2), *(int(m.group(i)) for i in range(3, 7)))
            for g in s.logs if (m := _CHOICE_LINE.match(g.text))]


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


_LOOP_LINE = re.compile(r"^loop (\d+)/s: period max (\d+) mean (\d+) us, work max (\d+)")
_LINK_LINE = re.compile(r"decode errors (\d+) \(crc (\d+) cobs (\d+) overflow (\d+)\)")
_LINE_LINE = re.compile(r"^PL011 line errors: break (\d+) overrun (\d+)")


def loops(s: flight.Stream) -> list[LoopEvent]:
    """The loop's seconds (status lines: in a recording only while they were kept)."""
    if typed(s):
        return [LoopEvent(r.t_us, r.rec.passes, r.rec.period_max, r.rec.period_mean, r.rec.work_max,
                          bool(r.rec.flags & P.LoopFlags.LIGHT_SLEEP), r.rec.decode_errors, r.rec.crc_errors,
                          r.rec.cobs_errors, r.rec.overflow_errors, r.rec.line_break,
                          r.rec.fifo_overruns + r.rec.ring_full, r.rec.work_mean) for r in s.of(R.LOOP)]
    out: list[LoopEvent] = []
    link: tuple[int, ...] | None = None
    line: tuple[int, int] | None = None
    for g in s.logs:  # each second: the link's line, the line errors' (when any), then the loop's
        if m := _LINK_LINE.search(g.text):
            link = tuple(int(x) for x in m.groups())
        elif m := _LINE_LINE.match(g.text):
            line = (int(m.group(1)), int(m.group(2)))
        elif m := _LOOP_LINE.match(g.text):
            e = LoopEvent(g.t_us, int(m.group(1)), int(m.group(2)), int(m.group(3)), int(m.group(4)),
                          g.text.endswith("(light sleep)"))
            if link is not None:
                e.decode_errors, e.crc_errors, e.cobs_errors, e.overflow_errors = link
            if line is not None:
                e.line_breaks, e.line_overruns = line
            out.append(e)
    return out


@dataclass
class BootInfo:
    t_us: int
    build: str                    # 8 hex digits
    options: dict[str, str] = field(default_factory=dict)  # REAR_UP=1 ... (the build's KILO_ options)
    marker: str = ""
    notes: list[str] = field(default_factory=list)  # older minds' first line: its words in parentheses


_MIND_LINE = re.compile(r"Kilo mind, build (\w+)((?: \([^)]*\))*)")
_OPTIONS = re.compile(r", options ((?:[A-Z_]+=\S+ ?)+)")


def boot(s: flight.Stream | None, lines: list[str] | None = None) -> BootInfo | None:
    """The mind's build and options: its BOOT record, else its first line (lines: a card log's text, for a
    recording that does not reach back to the boot, or a saved log alone: s None)."""
    for r in (s.of(R.BOOT) if s is not None else []):
        b = r.rec
        opts = {k.upper(): str(getattr(b, k)) for k in ("behaviour", "record_save", "light_sleep", "sound",
                                                         "mdns", "boot_probe", "planner_bench")}
        return BootInfo(r.t_us, f"{b.build:08x}", opts, r.texts.get("marker", ""))
    for t_us, text in [(g.t_us, g.text) for g in (s.logs if s is not None else [])] + [(0, x) for x in (lines or [])]:
        if m := _MIND_LINE.search(text):
            info = BootInfo(t_us, m.group(1))
            info.notes = [o for o in re.findall(r"\(([^)]*)\)", m.group(2)) if not o.startswith("KILO-MIND-")]
            if o := _OPTIONS.search(text):
                info.options = dict(x.split("=", 1) for x in o.group(1).split())
            return info
    return None


@dataclass
class HelloEvent:
    t_us: int
    proto: str          # "3.4"
    build: str          # 8 hex digits
    reset_cause: str


_HELLO_LINE = re.compile(r"HELLO proto ([\d.]+) build (\w+)(?: reset (\w+))?")


def hellos(s: flight.Stream) -> list[HelloEvent]:
    """Each HELLO the body sent (its frame; a recording whose frames could not be decoded: the log's line)."""
    out = []
    for f in s.frames:
        if f.direction == "rx" and type(f.msg).__name__ == "Hello" and hasattr(f.msg, "fw_build"):
            m = f.msg
            cause = getattr(m, "reset_cause", None)
            name = P.ResetCause(cause).name if cause in P.ResetCause._value2member_map_ else str(cause)
            out.append(HelloEvent(f.t_us, f"{m.proto_major}.{m.proto_minor}", f"{m.fw_build:08x}", name))
    if out:
        return out
    return hellos_in_log([(g.t_us, g.text) for g in s.logs])


def hellos_in_log(lines: list[tuple[int, str]]) -> list[HelloEvent]:
    """The HELLOs a log's text holds (a saved log, or a recording whose HELLO frames could not be read)."""
    return [HelloEvent(t, m.group(1), m.group(2), m.group(3) or "?") for t, x in lines if (m := _HELLO_LINE.search(x))]


@dataclass
class StatsEvent:
    t_us: int
    uptime_s: int
    overruns: int
    max_tick_us: int
    pose_dropped: int
    pose_underruns: int
    batt_scale_pm: int


_STATS_LINE = re.compile(r"^body STATS: uptime (\d+) s overruns (\d+) max tick (\d+) us .*pose_dropped (\d+) "
                         r"pose_underruns (\d+)(?: batt_scale (\d+) pm)?")


def body_stats(s: flight.Stream) -> list[StatsEvent]:
    """Each STATS the body answered (its frame; else the log's line)."""
    out = []
    for f in s.frames:
        if f.direction == "rx" and isinstance(f.msg, P.Stats):
            m = f.msg
            out.append(StatsEvent(f.t_us, m.uptime_s, m.overruns, m.max_tick_us, m.pose_dropped, m.pose_underruns,
                                  getattr(m, "batt_scale_pm", 0)))
    if out:
        return out
    return [StatsEvent(g.t_us, *(int(m.group(i) or 0) for i in range(1, 7)))
            for g in s.logs if (m := _STATS_LINE.match(g.text))]


@dataclass
class PiPowerEvent:
    t_us: int
    event: str          # FIRST NOW BETWEEN BACK RESTARTED
    throttled: int | None
    under_voltage: bool  # now (NOW) or between two looks (BETWEEN)
    text: str = ""


_PI_FLAG = re.compile(r"^power: the Pi's supply: (.*?) (now|between two looks, gone now) \(get_throttled (0x[0-9a-f]+)\)")
_PI_BACK = re.compile(r"^power: the Pi's supply: (back, nothing now|no under-voltage) \(get_throttled (0x[0-9a-f]+)\)")
_PI_RESTART = re.compile(r"^power: the Pi started again while the board kept its power")


def pi_power(s: flight.Stream) -> list[PiPowerEvent]:
    if typed(s):
        out = []
        for r in s.of(R.PI_POWER):
            e = P.PiPowerEvent(r.rec.event).name
            bits = r.rec.throttled
            uv = (e == "NOW" and bool(bits & 1)) or (e == "BETWEEN" and bool(bits & 0x10000))
            out.append(PiPowerEvent(r.t_us, e, bits, uv))
        return out
    out = []
    for g in s.logs:
        t = g.text
        if m := _PI_FLAG.match(t):
            e = "NOW" if m.group(2) == "now" else "BETWEEN"
            out.append(PiPowerEvent(g.t_us, e, int(m.group(3), 16), "under-voltage" in m.group(1), t))
        elif m := _PI_BACK.match(t):
            out.append(PiPowerEvent(g.t_us, "BACK" if m.group(1).startswith("back") else "FIRST", int(m.group(2), 16),
                                    False, t))
        elif _PI_RESTART.match(t):
            out.append(PiPowerEvent(g.t_us, "RESTARTED", None, False, t))
    return out


def sleeps(s: flight.Stream) -> list[tuple[int, bool]]:
    """Light sleep's starts (True) and ends (False). From its log lines in every recording: the sleep's own
    code (kernel/mind/power/sleep.cpp) writes no typed record yet."""
    return sorted((g.t_us, g.text.startswith("power: light sleep (")) for g in s.logs
                  if g.text.startswith(("power: light sleep (", "power: awake (")))


# ---- the watch -----------------------------------------------------------------------------------

@dataclass
class WatchSample:
    """What the watch made of one reading of a play. Pairs: the roll, TELEMETRY's pitch (nose down +), deg."""
    t_us: int
    tick: int            # the TELEMETRY's it judged
    at_ms: int           # the watch's clock (the play's, less holds)
    frame: int
    expected: tuple[float, float]
    ahead: tuple[float, float]  # past the attitudes the move passes through, after the projection
    room: tuple[float, float]
    takes: tuple[bool, bool]    # the board takes the error back that way
    watched: bool        # a rule judged it
    past: bool
    over: int            # readings past the room in a row
    action: str | None = None   # enum watch_action; None: a recording that does not say (WATCH)
    rule: str = "NONE"          # enum watch_rule, and the axis it is about
    axis: int = 0


def watch(s: flight.Stream) -> list[WatchSample]:
    """Each reading of a play the mind's watch compared (a typed recording; none before): EXPECTED and, by its tick,
    JUDGED; WATCH in recordings before host.walk_format 10. A stop's landing and the walks are not among them."""
    F, G = P.WatchFlags, P.JudgedFlags
    out = []
    for r in s.of(R.WATCH):
        w = r.rec
        out.append(WatchSample(r.t_us, w.tick, w.watch_ms, w.frame, (w.roll_model / A16, -w.nose_model / A16),
                               (w.ahead_roll / A16, w.ahead_pitch / A16), (w.room_roll / A16, w.room_pitch / A16),
                               (bool(w.flags & F.TAKES_ROLL), bool(w.flags & F.TAKES_PITCH)), bool(w.flags & F.WATCHED),
                               bool(w.flags & F.PAST), w.over))
    judged = {(r.t_us // 1_000_000, r.rec.tick): r.rec for r in s.of(R.JUDGED)}
    for r in s.of(R.EXPECTED):
        e = r.rec
        if e.move != P.WatchMove.PLAY:
            continue
        x = WatchSample(r.t_us, e.tick, e.at_ms, e.frame, (e.roll / A16, e.pitch / A16), (0.0, 0.0), (0.0, 0.0),
                        (False, False), False, False, 0, "NONE")
        j = next((judged[k] for k in ((r.t_us // 1_000_000 + d, e.tick) for d in (0, 1)) if k in judged), None)
        if j is not None:
            x.ahead, x.room = (j.ahead_roll / A16, j.ahead_pitch / A16), (j.room_roll / A16, j.room_pitch / A16)
            x.watched = bool(j.flags & G.WATCHED)
            x.takes, x.past, x.over = (bool(j.flags & G.TAKES_ROLL), bool(j.flags & G.TAKES_PITCH)), bool(j.flags & G.PAST), j.over
            x.action, x.rule, x.axis = P.WatchAction(j.action).name, P.WatchRule(j.rule).name, j.axis
        out.append(x)
    return out


def watched_again(seen: list[Any], times: list[int]) -> list[WatchSample]:
    """The same of the watch run again (kilo.engine.watch), its readings at ``times``."""
    G = P.JudgedFlags
    return [WatchSample(t, w.tick, w.at_ms, w.frame, tuple(w.expected), tuple(w.ahead), tuple(w.room),
                        (bool(w.flags & G.TAKES_ROLL), bool(w.flags & G.TAKES_PITCH)), bool(w.flags & G.WATCHED), bool(w.flags & G.PAST), w.over,
                        P.WatchAction(w.action).name, P.WatchRule(w.rule).name, w.axis)
            for t, w in zip(times, seen) if w.frame >= 0]
