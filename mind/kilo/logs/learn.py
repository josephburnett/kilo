"""``kilo log learn FILE|DIR ...``: what every recording can still teach the body model, six readings made
from the same extraction of each boot. The whole-boot check (kilo.logs.boot) prints them for its boot; this
command reads them over every recording it is handed (whole boots and run files, each play, each stretch and
each trot diagonal counted once) and says when they are too few to fit.

1. **strength**: a servo is weaker on a low pack, and ``[model.servo] hold_kgcm`` has no voltage in it. Per
   play with a predicted servo load: its peak load (the most any leg servo carries at any point along the
   move by the model, the number the player logs; not the load where a sagging play gave way, which may
   be lower and later: kilo.measure.hold's give load), which servo, the seconds
   past hold_kgcm, the pack at rest before it and its lowest during it, and whether it held (never left the
   model's band) or gave way (OFF BALANCE, a guard's stop on its attitude, a fall). A play that held bounds
   the strength from below at its voltage; one that gave way bounds it from above only if the load caused
   it, which nothing in the recording says. With enough of both at high load over a wide enough range of
   voltage, a logistic fit of "gave way" against load and voltage gives the load a servo gives way at
   against the pack's voltage (its slope and the uncertainty of both); otherwise it prints how many there
   are and what would make a fit.
2. **margin**: the margin a move keeps from the tipping edge is chosen per kind of move (7.5 mm a posture
   move, 3 mm the rear-up). Per play: the least margin the model gave it, how it ended (held, off balance,
   fell; a play stopped by a key says nothing and is left out of the separation) and its largest departure
   from the model's attitude, and the predictor's verdict when it was asked again (it tips: the move is
   refused today). The separation: the largest margin at which a play fell or went off balance, the smallest
   at which one held, and how many of each, over the moves on the one path; a margin that separates them is a
   candidate for one rule for every move, an overlap says there is none. The moves with their own path and
   checks (the rear-up: kilo.logs.watch OWN_PATH) are listed apart: they go over by the servos giving way and
   the stand's lean, which their own checks judge, not by the margin. The verdict's count beside it: how many
   that went over it refuses and how many that held.
3. **charge**: ``[battery] curve_mv/curve_pct`` is an estimate. Per boot (a recording that holds the boot's
   start): the pack at rest (the kernel's RestedBattery: the highest reading of the last 20 s) every 10 s,
   against the time since boot in each power state (asleep, limp, lying, sitting, standing, walking, a
   move). There is no current sensor; time in a state is the work there is. The moves' dips are not
   counted: the filtered reading climbs back after each, so a dip is the load's sag, not charge used.
   The pack falls faster for the same work the emptier it is, and the states are not spread evenly over
   its charge (light sleep comes late in a boot, on a low pack), so a fall per state that ignores the
   level credits the pack's steepening to whichever state sits low. The fit therefore takes each 10 s
   step's fall as the state's fall on a full pack (the reading at LEVEL_MV[0] or more) times the
   steepening at the step's level, one factor per band of LEVEL_MV, fitted together over every step of
   every boot; a step across a change of the servos' power is left out (the reading steps there). The
   spread of each number is that of the same fit over the boots drawn again (BOOTSTRAP_N times), since the
   readings of one boot are not independent. The factors are the pack's own curve, relative: they are
   set beside the spec's curve's steepness in the same bands. Each spell of one state of SPELL_MIN_S or
   more (its rested readings its own) is listed with its fall: the direct evidence the fit pools. Each
   boot's curve (the rested voltage every 10 s) is in ``--json``; it can replace the estimate only when
   one boot covers COVER_FRAC of the curve's range, and the table says whether one does (nothing writes the
   spec: the curve's shape is read off by hand).
4. **corrections**: the board corrects his balance in each pose it holds and reports by how much (TELEMETRY
   corr_pitch, corr_roll), and how far he is from its reference (pitch, roll less ref_pitch, ref_roll). A
   correction that always goes the same way in a pose is a model error in that direction. Per held pose
   (STAND, SIT, REST, STANCE held still; a walk by gait and speed; a held frame of a trick) the mean and
   spread of both over every hold, and the poses whose mean is off zero beyond its spread, with the model
   number each points at. Nose up +, roll right side up + throughout.
5. **poses**: every held pose of every trick, posture move and small move against today's model: per play, each
   run of frames on one support (four feet, a foot up, the hind feet and the tail) held RUN_MIN_S or more, the
   measured nose up and roll over it less the predictor's (asked again with the play's keys from the posture he
   started in: kilo.engine.predict, the model in protocol/spec.toml now), by move and support: the residual
   that the centre of mass to the side, the tilt sensor's offset and the servos' give must account for
   (docs/known-gaps-worklist.md, "Centre of mass to the side", "Tilt sensor offset", "Lean on three legs").
6. **rock**: the trot lands each pair where the model's pendulum says the diagonal ends upright
   (``[model.travel] trot_rock_extra_ms``). Per straight trot (by the kernel's build, direction, speed, stride,
   swing and lift): the tip its diagonals end with (rock_tip), its spread, where its pairs landed, the
   pendulum's tip there and the difference; the rms over the trots the number is fitted to (ROCK_FITTED) and
   the number that fits them best, and the longer swings' mean difference apart.
   ``mind/tests/fixtures/trot_rock.json`` holds the same over every recorded trot.
6. **walks**: how he turns, goes and rocks against ``[model.travel]`` (kilo.logs.walks). Per stretch of each walk
   at one setting: the gyro's yaw against what the streamed feet ask (the model's share of their "wheels" plus
   the gait's own turn), the own turn the stretch shows (the left pull), the roll and nose-up swing per step
   cycle against the plan's, the board's correction, the pack; per walk toward a wall the ground fraction
   (kilo.logs.wall). Then per gait and motion the share and own turn fitted over the engine's walks, the own
   turn by boot and against speed and the pack, and the ground fraction per gait.
   ``mind/tests/fixtures/walks.json`` holds the same over every recorded walk.

Fixtures (mind/tests/fixtures: plays of boots whose recordings are on another machine) join the strength
and margin readings unless ``--no-fixtures``: the predictor (``kilo.engine.predict``, the kernel's own,
through engine-judge) asked for each one's frames gives its margin and servo load. A recording of the same
boot and play, when handed, replaces the fixture's play.
"""

from __future__ import annotations

import json
import math
import re
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Any

from kilo.logs import battery
from kilo.protocol import kilo_protocol as _P

A16 = 16.0
POSE_REF_MAX_A16 = 480  # POSE pitch and roll go out within +-30 deg (spec POSE: range -480..480): its end is no reference
SERVOS = 1 << 2        # TELEMETRY flags SERVOS_POWERED
NO_BATTERY = 1 << 9
STREAM_FLAG = 1 << 3
FIXTURES = Path(__file__).resolve().parents[2] / "tests" / "fixtures"
JOINT = ("pan", "tilt", "tail", "lf shoulder", "rf shoulder", "rb shoulder", "lb shoulder", "lf knee", "rf knee",
         "rb knee", "lb knee")  # canonical ids 0..10, as the mind's watch MARK and the predictor give them

# strength: a fit needs this many plays that held and that gave way at more than HIGH_LOAD of hold_kgcm,
# over voltages at least SPAN_MV apart
STRENGTH_MIN_EACH = 5
HIGH_LOAD = 0.5
SPAN_MV = 300
# margin: a separation is proposed only with this many plays that held and that went over
MARGIN_MIN_EACH = 5
# charge
STEP_S = 10            # a rested reading every 10 s
STATE_MIN_S = 120      # a state's slope (and a level's factor) needs this much time over all boots
COVER_FRAC = 0.7       # a measured curve needs a boot spanning this share of the curve's mV range
LEVEL_MV = (7700, 7500, 7300)  # the levels' lower edges: the full pack (the reference), then each band below
SPELL_MIN_S = 40       # a spell of one state this long is listed (its rested readings from 20 s in)
BOOTSTRAP_N = 200      # the fit again over the boots drawn again: the spread of its numbers
BOOTSTRAP_MIN = 5      # with fewer boots there is no spread
# corrections
SETTLE_S = 1.5         # a posture counts as held this long after the last move or posture change
WALK_SETTLE_S = 1.0    # a walk's first second (and after each change) is its start, not its stance
HOLD_MIN_S = 0.6       # a hold shorter than this is not counted
STILL_DPS = 8.0        # held still: both rates under this
MIN_HOLDS = 3          # a pose's mean is judged with this many holds or more
MIN_OFF_DEG = 0.3      # and only when its mean is at least this (the readings are 1/16 degree)
# poses
SERVO_TICKS = round((_P.MODEL_SERVO_LAG_MS + _P.MODEL_SERVO_TAU_MS) / _P.TICK_MS)  # a key's angles reached: its servos' dead time and lag
RUN_MIN_S = 0.5        # a run of frames on one support counts when held this long (from its first key, the lag on)
SUPPORT = {0b01111: "four feet", 0b01110: "left front up", 0b01101: "right front up", 0b01011: "right hind up",
           0b00111: "left hind up", 0b11100: "hind feet and tail", 0b01100: "hind feet"}  # POSE support bits


def _flags(m: Any) -> int:
    return int(getattr(m, "flags", 0) or 0)


def boot_of(s: Any) -> int | None:
    """The boot a recording is of (its blocks' boot number), None when it holds several."""
    boots = {b.boot for b in s.blocks if not b.problem or b.problem == "cut"}
    return boots.pop() if len(boots) == 1 else None


def _battery(tel: list[tuple[int, Any]]) -> list[tuple[int, int]]:
    return [(t, int(m.batt_mv)) for t, m in tel if m.batt_mv and not (_flags(m) & NO_BATTERY)]


def rested_at(bat: list[tuple[int, int]], t_us: int) -> int | None:
    """The pack at rest before t_us: the highest reading of the RESTED_S before it (kernel RestedBattery)."""
    w = [v for t, v in bat if t_us - battery.RESTED_S * 1_000_000 <= t < t_us]
    return max(w) if w else None


# ---- the plays -----------------------------------------------------------------------------------

@dataclass
class PlayFact:
    move: str
    boot: int
    t_us: int
    uptime_s: float
    reason: str                 # how the mind ended it: DONE, STOPPED, FELL, PREEMPTED, FAILED, ?
    outcome: str                # held, off balance, fell, stopped (a key, the behaviour), failed
    why: str = ""
    run: int | None = None      # the run id (the trick MARK's), when known
    rested_mv: int | None = None
    low_mv: int | None = None
    load_kgcm: float | None = None
    load_joint: str | None = None
    over_s: float | None = None
    margin_mm: float | None = None
    numbers_from: str = ""      # where load and margin come from
    worst_deg: float | None = None    # the largest |measured - model| on either axis
    worst_nose_up: float | None = None  # signed, measured - model
    worst_roll: float | None = None
    source: str = ""
    own_path: bool = False             # a move with its own path and checks (kilo.logs.watch OWN_PATH)
    tips: bool | None = None           # the predictor asked again: he tips (refused today); None: not asked

    @property
    def key(self) -> tuple[int, int]:
        return (self.boot, self.t_us)


_GUARD_STOP = re.compile(r"trick (\S+): (.*): stopping")


def plays_of(s: Any, source: str = "", judged: list[tuple[Any, dict[str, Any]]] | None = None) -> list[PlayFact]:
    """Every trick play in a recording (kilo.logs.watch's plays, the alive layer's small moves too) with what
    the strength and margin readings need. ``judged``: the watch's judgements when the caller has them."""
    from kilo.logs import watch
    from kilo.protocol import kilo_protocol as P

    boot = boot_of(s)
    if boot is None:
        return []
    if judged is None:
        judged = [(p, watch.judge(p)) for p in watch.plays(s)]
    tel = s.telemetry()
    bat = _battery(tel)
    fell_at = [f.t_us for f in s.frames if f.direction == "rx" and isinstance(f.msg, P.Event)
               and f.msg.code == P.EventCode.FELL]
    trick_marks = [m for m in s.marks if m.word == "trick"]
    out: list[PlayFact] = []
    for p, j in judged:
        if p.reason in ("FAILED", "REFUSED"):
            continue
        end = p.end_us if p.end_us is not None else p.t_us
        why = ""
        for g in s.logs:
            if p.t_us <= g.t_us <= end + 50_000 and (m := _GUARD_STOP.search(g.text)) and m.group(1) == p.name:
                why = m.group(2)
        for mk in s.marks:
            if mk.word == "end" and abs(mk.t_us - end) < 50_000 and mk.fields.get("why"):
                why = why or mk.fields["why"]
        w = p.watch or {}
        off = bool(j.get("off_balance")) or w.get("off_balance") == "1"
        fell = p.reason == "FELL" or any(p.t_us <= t <= end + 500_000 for t in fell_at)
        if fell:
            outcome = "fell"
        elif off or (why and p.reason == "STOPPED" and not why.startswith(("a key", "key"))):
            outcome = "off balance"
        elif p.reason == "DONE":
            outcome = "held"
        else:
            outcome = "stopped"
        run = next((int(m.fields["id"]) for m in trick_marks
                    if m.fields.get("trick") == p.name and m.fields.get("id", "").isdigit()
                    and p.t_us - 2_000_000 <= m.t_us <= p.t_us), None)
        f = PlayFact(p.name, boot, p.t_us, round(s.uptime_s(p.t_us), 2), p.reason, outcome, why, run,
                     rested_at(bat, p.t_us), None, source=source, own_path=p.name in watch.OWN_PATH)
        asked = "the predictor" in j.get("source", "")  # the verdict and numbers today's predictor's, asked again
        if asked:
            f.tips = bool(j.get("tips"))
        during = [v for t, v in bat if p.t_us <= t <= end + int(battery.POST_S * 1e6)]
        f.low_mv = min(during) if during else None
        if "load" in w:
            f.load_kgcm = int(w["load"]) / 100
            f.over_s = int(w.get("over", "0")) / 100
            jt = w.get("joint")
            f.load_joint = JOINT[int(jt)] if jt is not None and jt.lstrip("-").isdigit() and 0 <= int(jt) < 11 else None
            f.numbers_from = "the mind's watch"
        if "margin" in w:
            f.margin_mm = int(w["margin"]) / 10
        nums = j.get("numbers")
        today = asked and nums is not None
        if not today and p.keys and j.get("start") and not any(k.flags & int(P.PoseFlags.FALL_OK) for k in p.keys):
            # the watch went by the mind's own prediction (the model of its build): today's predictor asked again
            # for the margin and the verdict, which are today's model's
            try:
                _, v = watch._asked(p, watch.start_posture(j["start"]["nose_up"], j["start"]["roll"]))
                nums, today = v["numbers"], True
                if p.name not in watch.OWN_PATH:
                    f.tips = bool(v.get("tips"))
            except Exception:  # noqa: BLE001 - no engine-judge here: the mind's numbers only
                pass
        if nums:
            if f.load_kgcm is None and nums.get("load_kgcm"):
                f.load_kgcm = round(nums["load_kgcm"], 2)
                f.over_s = round(nums.get("over_s", 0.0), 2)
                lj = nums.get("load_joint")
                f.load_joint = JOINT[lj] if isinstance(lj, int) and 0 <= lj < 11 else None
            if (today or f.margin_mm is None) and nums.get("margin") is not None:
                f.margin_mm = round(nums["margin"], 1)
            f.numbers_from = (f.numbers_from + " and " if f.numbers_from else "") + "the predictor asked again"
        ax = j.get("axes")
        if ax:
            f.worst_nose_up, f.worst_roll = ax["nose_up"]["worst"], ax["roll"]["worst"]
            f.worst_deg = round(max(abs(f.worst_nose_up), abs(f.worst_roll)), 1)
        elif "worst" in w:  # the mind's own (tenths of a degree): the worst reading and the model's there
            f.worst_deg = int(w["worst"]) / 10
            if all(k in w for k in ("nose_up", "model_nose_up", "roll", "model_roll")):
                f.worst_nose_up = (int(w["nose_up"]) - int(w["model_nose_up"])) / 10
                f.worst_roll = (int(w["roll"]) - int(w["model_roll"])) / 10
        elif isinstance(j.get("worst"), (int, float)):
            f.worst_deg, f.worst_roll = j["worst"], j.get("worst_roll")
        out.append(f)
    return out


# ---- the fixtures ---------------------------------------------------------------------------------

def _stop_frame(durs_holds: list[tuple[int, int]], stop_s: float | None) -> int:
    """The frame in progress at stop_s (from the play), the last when None or after it."""
    if stop_s is None:
        return len(durs_holds) - 1
    t = 0.0
    for i, (d, h) in enumerate(durs_holds):
        t += (d + h) * 0.02
        if stop_s < t:
            return i
    return len(durs_holds) - 1


def _ask(frames: list[tuple[int, int, int, list]], nose_up0: float, roll0: float) -> dict[str, Any]:
    from kilo import engine
    from kilo.logs import watch

    return engine.predict(frames=frames, start=watch.start_posture(nose_up0, roll0))


def fixture_plays(root: Path = FIXTURES) -> tuple[list[PlayFact], list[str]]:
    """The plays the fixtures hold (boots whose recordings are not on this machine, and the protocol 2
    rear-ups whose recordings hold no keys), each with the predictor's margin and servo load for its frames
    up to the one it stopped in. Returns the plays and what could not be read."""
    from kilo.logs import watch
    from kilo.tricks.model import CANONICAL, JOINT_NAMES

    out: list[PlayFact] = []
    bad: list[str] = []

    def add(move: str, boot: int, uptime: float | None, run: int | None, outcome: str, why: str,
            frames: list[tuple[int, int, int, list]], stop_s: float | None, series: list, mv: int | None,
            src: str) -> None:
        k = _stop_frame([(d, h) for d, h, _, _ in frames], stop_s)
        try:
            r = _ask(frames[:k + 1], series[0][0], series[0][1])
        except (ValueError, OSError) as e:
            bad.append(f"{src}: {e}")
            return
        lj = r.get("load_joint")
        out.append(PlayFact(move, boot, -1 if uptime is None else int(uptime * 1e6), uptime or 0.0, "?", outcome, why,
                            run, mv, None, round(r["load_kgcm"], 2), JOINT[lj] if isinstance(lj, int) and 0 <= lj < 11
                            else None, round(r["over_s"], 2), round(r["margin"], 1),
                            "the predictor asked again (fixture)", None, None, None, src, own_path=move in watch.OWN_PATH,
                            tips=bool(r.get("tips"))))

    def joints(f: dict) -> list:
        return [f["joints"][JOINT_NAMES[j]] for j in CANONICAL]

    def ease(v: Any) -> int:
        return 1 if v in (1, "cosine") else 0

    try:
        d = json.loads((root / "rear_up_2026_11_17.json").read_text())
        fr = [(f["dur"], f["hold"], 1, joints(f)) for f in d["frames"]]
        for i, r in enumerate(d["runs"]):
            ser = [(x[1], x[2], x[0]) for x in r["series_since_play_s_nose_up_roll"]]
            add("rear_up", 2, (22.07, 45.69)[i] if i < 2 else None, i + 1, "fell", "the owner saw it tip over", fr, None,
                ser, None, "rear_up_2026_11_17.json")
        d = json.loads((root / "rear_up_2026_11_21.json").read_text())
        for r in d["runs"]:
            fr = [(f["dur"], f["hold"], 1, joints(f)) for f in r["frames"]]
            m = re.match(r"run-b(\d+)-(\d+)s", r["file"])
            boot = int(m.group(1)) if m else 11  # run-2026...: boot 11's run files (the fixture says so)
            up = float(m.group(2)) if m else None
            run = int(re.search(r"trick-(\d+)", r["file"]).group(1))
            ser = [(x[1], x[2], x[0]) for x in r["series_t_nose_up_roll"]]
            add("rear_up", boot, up, run, "off balance", r["note"].split(", ", 1)[-1], fr, r["end_s"], ser, None,
                "rear_up_2026_11_21.json")
        d = json.loads((root / "rear_up_2026_12_01_b20.json").read_text())
        tr = d["trick"]
        fr = [(f["dur"], f["hold"], ease(f["easing"]), joints(f)) for f in tr["frames"]]
        for p in d["plays"]:
            up = float(re.search(r"b20-(\d+)s", p["recording"]).group(1))
            ser = [(x[1], x[2], x[0]) for x in p["t_nose_up_roll"]]
            add("rear_up", 20, up, None, "off balance", "its guard 'up': nose up short of its window", fr, 4.92, ser,
                None, "rear_up_2026_12_01_b20.json")
        d = json.loads((root / "rear_up_2026_12_02_b21.json").read_text())
        fr = [(f["dur"], f["hold"], ease(f["easing"]), f["angles"]) for f in d["frames"]]
        for p in d["plays"]:
            up = float(re.search(r"b21-(\d+)s", p["recording"]).group(1))
            ser = [(x[1], x[2], x[0]) for x in p["t_nose_up_roll_mv"]]
            mv = max([x[3] for x in p["t_nose_up_roll_mv"] if x[0] <= 0] or [None])
            add("rear_up", 21, up, None, "off balance", p["stopped_by"], fr, p["stopped_s"], ser, mv,
                "rear_up_2026_12_02_b21.json")
        d = json.loads((root / "rear_up_2026_12_02_b22.json").read_text())
        by = {f["name"]: f for f in d["frames"]}
        fr = [(by[n]["dur"], by[n]["hold"], ease(by[n]["easing"]), by[n]["angles"]) for n in d["played"]]
        for p in d["plays"]:
            up = float(re.search(r"b22-(\d+)s", p["file"]).group(1))
            ser = [(x[1], x[2], x[0]) for x in p["t_nose_up_roll_yaw_limited"]]
            add("rear_up", 22, up, None, "off balance", p["stopped_by"], fr, p["guard_s"], ser, p.get("battery_mv"),
                "rear_up_2026_12_02_b22.json")
        d = json.loads((root / "rear_up_2026_12_04_b25.json").read_text())
        fr = [(f["dur"], f["hold"], ease(f["easing"]), f["angles"]) for f in d["frames"]]
        for p in d["plays"]:
            ser = [(x[1], x[2], x[0]) for x in p["t_nose_up_roll_rate"]]
            add("rear_up", 25, None, p["run"], "off balance", p["stopped_by"], fr, p["elapsed_ms"] / 1000, ser,
                p.get("battery_mv"), "rear_up_2026_12_04_b25.json")
        for name, outcome in (("pee_2026_12_01_b21.json", None), ("wash_face_2026_12_01_b21.json", None)):
            fx = json.loads((root / name).read_text())
            p = watch.from_fixture(fx)
            j = watch.judge(p)
            nums = j.get("numbers") or {}
            ax = j.get("axes") or {}
            off = bool(j.get("off_balance"))
            # the mind's clock from its start: the card's recording's uptime, so its own play replaces this
            f = PlayFact(p.name, 21, p.t_us, round(p.t_us / 1e6, 2), p.reason,
                         "off balance" if off else "held" if p.reason == "DONE" else "stopped", source=name,
                         numbers_from="the predictor asked again (fixture)", own_path=p.name in watch.OWN_PATH)
            if j.get("source", "").startswith("the predictor"):
                f.tips = bool(j.get("tips"))
            f.load_kgcm = round(nums.get("load_kgcm", 0.0), 2) if nums else None
            f.over_s = round(nums.get("over_s", 0.0), 2) if nums else None
            lj = nums.get("load_joint")
            f.load_joint = JOINT[lj] if isinstance(lj, int) and 0 <= lj < 11 else None
            f.margin_mm = round(nums["margin"], 1) if nums.get("margin") is not None else None
            if ax:
                f.worst_nose_up, f.worst_roll = ax["nose_up"]["worst"], ax["roll"]["worst"]
                f.worst_deg = round(max(abs(f.worst_nose_up), abs(f.worst_roll)), 1)
            out.append(f)
    except (OSError, KeyError, ValueError, AttributeError) as e:
        bad.append(f"fixtures: {e}")
    return out, bad


def merge_fixtures(plays: list[PlayFact], fixtures: list[PlayFact]) -> list[PlayFact]:
    """The recordings' plays and the fixtures' with a recording's play of the same boot and move (within 5 s,
    or the same run) taking the fixture's place when the recording has the numbers; else the fixture's."""
    out = list(plays)
    for fx in fixtures:
        same = [p for p in plays if p.boot == fx.boot and p.move.startswith(fx.move.split("_")[0])
                and ((fx.run is not None and p.run == fx.run)
                     or (fx.t_us >= 0 and abs(p.uptime_s - fx.uptime_s) < 5.0))]
        if any(p.margin_mm is not None for p in same):
            continue
        for p in same:
            out.remove(p)
        out.append(fx)
    return out


# ---- 1. strength ----------------------------------------------------------------------------------

_OFF_PATH = re.compile(r"off the path in [\w:]+: (?:nose up )?(-?[\d.]+)(?: deg)?, the model (-?[\d.]+)")


def held_or_sagged(p: PlayFact) -> str:
    """What a play says of the servos' strength: "held" (it never left the model's band, or it rose above
    the model's nose up: the legs carried him at least as far as asked), "sagged" (it left the band with the
    nose up below the model's: the guard's words when it has them, else its largest departure, on the nose-up
    axis), or "-" (it left it on the roll, rose without the guard saying so, or fell: a fall's own swing hides
    which way the servos went; nothing about strength)."""
    if p.outcome == "held":
        return "held"
    if p.outcome not in ("off balance", "fell"):
        return "-"
    if "short of" in p.why:
        return "sagged"
    m = _OFF_PATH.search(p.why)
    if m:
        return "sagged" if float(m.group(1)) < float(m.group(2)) else "held"
    if (p.outcome == "off balance" and p.worst_nose_up is not None and p.worst_roll is not None
            and p.worst_nose_up < 0 and abs(p.worst_nose_up) >= abs(p.worst_roll)):
        return "sagged"
    return "-"


def strength(plays: list[PlayFact], hold_kgcm: float) -> dict[str, Any]:
    """The plays with a predicted load: the table, and the fit of where a servo gives way against the pack's
    voltage when there are enough (else why not)."""
    rows = [p for p in plays if p.load_kgcm is not None and p.outcome in ("held", "off balance", "fell")]
    rows.sort(key=lambda p: (-(p.load_kgcm or 0), p.boot, p.t_us))
    hi = HIGH_LOAD * hold_kgcm
    held = [p for p in rows if held_or_sagged(p) == "held" and p.load_kgcm >= hi and p.rested_mv]
    gave = [p for p in rows if held_or_sagged(p) == "sagged" and p.load_kgcm >= hi and p.rested_mv]
    mvs = [p.rested_mv for p in held + gave]
    out: dict[str, Any] = {"hold_kgcm": hold_kgcm,
                           "plays": [dict(asdict(p), strength=held_or_sagged(p)) for p in rows],
                           "held_high": len(held), "gave_high": len(gave),
                           "mv_span": (max(mvs) - min(mvs)) if mvs else 0}
    bounds: dict[str, Any] = {}
    if held:
        bounds["held_most_kgcm"] = max(p.load_kgcm for p in held)
    if gave:
        bounds["gave_least_kgcm"] = min(p.load_kgcm for p in gave)
    out["bounds"] = bounds
    if len(held) < STRENGTH_MIN_EACH or len(gave) < STRENGTH_MIN_EACH or out["mv_span"] < SPAN_MV:
        out["fit"] = None
        out["why"] = (f"{len(held)} plays held and {len(gave)} sagged with a peak load of {hi:.2f} kg cm or more "
                      f"with the pack known, over {out['mv_span']} mV: too few to fit (a fit needs {STRENGTH_MIN_EACH} of each over "
                      f"{SPAN_MV} mV)")
        return out
    if max(p.load_kgcm for p in held) < min(p.load_kgcm for p in gave):
        out["fit"] = {"separates": True}  # the load alone parts them: no finite fit, the bracket is the answer
        return out
    out["fit"] = _logistic([(p.load_kgcm, p.rested_mv, held_or_sagged(p) == "sagged") for p in held + gave])
    return out


def _logistic(pts: list[tuple[float, int, bool]]) -> dict[str, Any]:
    """P(gave way) = 1 / (1 + exp(-(w0 + w1 load + w2 (mV - 7400) / 1000))): the load it gives way at, at
    7400 mV, and its change per volt, with their standard errors (the inverse Hessian, the delta method).
    A clean separation has no finite fit: then the bracket."""
    import numpy as np

    X = np.array([[1.0, a, (v - 7400) / 1000] for a, v, _ in pts])
    y = np.array([1.0 if g else 0.0 for _, _, g in pts])
    w = np.zeros(3)
    for _ in range(50):
        p = 1 / (1 + np.exp(-X @ w))
        H = X.T @ (X * (p * (1 - p))[:, None]) + 1e-6 * np.eye(3)
        step = np.linalg.solve(H, X.T @ (y - p))
        w += step
        if np.max(np.abs(step)) < 1e-8:
            break
    if not np.all(np.isfinite(w)) or abs(w[1]) > 1e3 or abs(w[1]) < 1e-9:
        return {"separates": True}
    p = 1 / (1 + np.exp(-X @ w))
    cov = np.linalg.inv(X.T @ (X * (p * (1 - p))[:, None]) + 1e-9 * np.eye(3))
    at = -w[0] / w[1]
    per_v = -w[2] / w[1]
    g_at = np.array([-1 / w[1], w[0] / w[1] ** 2, 0.0])
    g_pv = np.array([0.0, w[2] / w[1] ** 2, -1 / w[1]])
    return {"separates": False, "kgcm_at_7400": round(float(at), 2), "kgcm_at_7400_sd": round(float(math.sqrt(g_at @ cov @ g_at)), 2),
            "kgcm_per_volt": round(float(per_v), 2), "kgcm_per_volt_sd": round(float(math.sqrt(g_pv @ cov @ g_pv)), 2)}


# ---- 2. margin ------------------------------------------------------------------------------------

def margin(plays: list[PlayFact]) -> dict[str, Any]:
    """The margin each play kept and how it ended; the separation over the moves on the one path (those with
    their own path apart, counted), and the predictor's verdict against the outcome where it was asked."""
    every = [p for p in plays if p.margin_mm is not None and p.outcome in ("held", "off balance", "fell")]
    every.sort(key=lambda p: (p.margin_mm, p.boot, p.t_us))
    rows = [p for p in every if not p.own_path]
    held = [p for p in rows if p.outcome == "held"]
    over = [p for p in rows if p.outcome != "held"]
    own = [p for p in every if p.own_path]
    out: dict[str, Any] = {"plays": [asdict(p) for p in every], "held": len(held), "over": len(over),
                           "no_margin": sum(1 for p in plays if p.margin_mm is None and p.outcome in
                                            ("held", "off balance", "fell")),
                           "own_path": {"held": sum(1 for p in own if p.outcome == "held"),
                                        "over": sum(1 for p in own if p.outcome != "held")}}
    asked = [p for p in rows if p.tips is not None]
    out["verdict"] = {"asked": len(asked),
                      "over_refused": sum(1 for p in asked if p.tips and p.outcome != "held"),
                      "over_passed": sum(1 for p in asked if not p.tips and p.outcome != "held"),
                      "held_refused": sum(1 for p in asked if p.tips and p.outcome == "held"),
                      "held_passed": sum(1 for p in asked if not p.tips and p.outcome == "held")}
    out["over_most_mm"] = max((p.margin_mm for p in over), default=None)
    out["held_least_mm"] = min((p.margin_mm for p in held), default=None)
    if out["over_most_mm"] is not None and out["held_least_mm"] is not None:
        out["overlap"] = out["over_most_mm"] >= out["held_least_mm"]
        out["in_overlap"] = sum(1 for p in rows if out["held_least_mm"] <= p.margin_mm <= out["over_most_mm"])
    else:
        out["overlap"] = None
    if len(held) < MARGIN_MIN_EACH or len(over) < MARGIN_MIN_EACH:
        out["rule"] = None
        out["why"] = (f"{len(held)} plays held and {len(over)} went over with a margin known: too few to choose a "
                      f"rule (it needs {MARGIN_MIN_EACH} of each)")
    elif out["overlap"]:
        out["rule"] = None
        out["why"] = (f"no margin separates them: plays went over at up to {out['over_most_mm']:.1f} mm and held from "
                      f"{out['held_least_mm']:.1f} mm ({out['in_overlap']} plays in between)")
    else:
        out["rule"] = round(out["over_most_mm"] + (out["held_least_mm"] - out["over_most_mm"]) / 2, 1)
        out["why"] = (f"every play that went over had {out['over_most_mm']:.1f} mm or less, every one that held "
                      f"{out['held_least_mm']:.1f} or more: a rule of {out['rule']:.1f} mm separates them")
    return out


# ---- 3. charge ------------------------------------------------------------------------------------

STATES = ("asleep", "limp", "lying", "sitting", "standing", "walking", "move")


def _posture_of(nose_up: float, roll: float) -> str:
    from kilo.logs import watch

    return {"rest": "lying", "sit": "sitting", "stand": "standing"}[watch.start_posture(nose_up, roll)]


@dataclass
class Spell:
    state: str
    start_s: float      # since boot
    span_s: float
    first_mv: int       # the rested reading RESTED_S into it (the first all its own), and at its end
    last_mv: int
    mv_per_min: float   # the least-squares fall of its rested readings


@dataclass
class BootCharge:
    boot: int
    source: str
    span_s: float
    points: list[tuple[float, int, dict[str, float]]] = field(default_factory=list)  # (s since boot, rested mV, s per state)
    servo_steps: list[float] = field(default_factory=list)  # s since boot at which the servos' power changed
    spells: list[Spell] = field(default_factory=list)

    @property
    def first_mv(self) -> int:
        return self.points[0][1]

    @property
    def last_mv(self) -> int:
        return self.points[-1][1]


def states_of(s: Any) -> list[tuple[int, str, int]]:
    """Each TELEMETRY as (t_us, power state, batt_mv or 0): asleep (the mind's light sleep, by its power
    lines), limp (servos off), walking (a walk run or the body's STREAM), move (a trick play), and with the
    servos on and still: lying, sitting or standing by the last SET_POSTURE (STANCE is standing), else by the
    attitude (nearest the posture the model has). The posture asked comes first: Kilo has lain in REST level,
    as he stands (the model has him rolled 8 deg), and the attitude alone counts that as standing."""
    from kilo.logs import proto2, watch
    from kilo.protocol import kilo_protocol as P

    asked = {int(P.Posture.REST): "lying", int(P.Posture.SIT): "sitting", int(P.Posture.STAND): "standing",
             int(P.Posture.STANCE): "standing"}
    sets = [(f.t_us, int(f.msg.posture)) for f in s.frames if f.direction == "tx" and isinstance(f.msg, P.SetPosture)]
    sleeps = sorted((g.t_us, g.text.startswith("power: light sleep (")) for g in s.logs
                    if g.text.startswith(("power: light sleep (", "power: awake (")))
    walks = [(r.begin_us, r.end_us) for r in s.runs if r.kind == "walk" and r.begin_us is not None]
    moves = [(p.t_us, p.end_us if p.end_us is not None else p.t_us) for p in watch.plays(s)]
    moves += [(r.begin_us, r.end_us) for r in s.runs if r.kind == "trick" and r.begin_us is not None]
    out = []
    si, asleep = 0, False
    pi, last_posture = 0, None
    for t, m in s.telemetry():
        while si < len(sleeps) and sleeps[si][0] <= t:
            asleep = sleeps[si][1]
            si += 1
        while pi < len(sets) and sets[pi][0] <= t:
            last_posture = sets[pi][1]
            pi += 1
        mode = proto2.mode_name(int(m.mode))
        mv = 0 if (_flags(m) & NO_BATTERY) else int(m.batt_mv or 0)
        if asleep:
            st = "asleep"
        elif any(a <= t <= (b if b is not None else t) for a, b in walks) or mode in ("STREAM", "GAIT"):
            st = "walking"
        elif any(a <= t <= (b if b is not None else t) for a, b in moves) or mode in ("TRICK", "FALLEN", "RECOVERING"):
            st = "move"
        elif mode in ("LIMP", "LINK_LOST", "BOOT", "LOW_BATT") or not (_flags(m) & SERVOS):
            st = "limp"
        else:
            st = asked.get(last_posture) or _posture_of(-m.pitch / A16, m.roll / A16)
        out.append((t, st, mv))
    return out


def charge_of(s: Any, source: str = "") -> BootCharge | None:
    """The boot's rested voltage every STEP_S against the time spent in each state since the boot's start;
    None when the recording does not hold the boot's start."""
    boot = boot_of(s)
    if boot is None or not any(b.seq == 0 and (not b.problem or b.problem == "cut") for b in s.blocks):
        return None
    st = states_of(s)
    if not st:
        return None
    t_boot = st[0][0] - int(s.uptime_s(st[0][0]) * 1e6)  # the mind's start
    bat = [(t, mv) for t, _, mv in st if mv]
    if not bat:
        return None
    bc = BootCharge(boot, source, round((st[-1][0] - st[0][0]) / 1e6, 1))
    spent = dict.fromkeys(STATES, 0.0)
    prev_t = st[0][0]
    nxt = st[0][0] + battery.RESTED_S * 1_000_000
    for t, state, _ in st:
        spent[state] += min(1.0, (t - prev_t) / 1e6)  # a gap in the recording counts at most a second
        prev_t = t
        if t >= nxt:
            r = rested_at(bat, t + 1)
            if r is not None:
                bc.points.append((round((t - t_boot) / 1e6, 1), r, {k: round(v, 1) for k, v in spent.items()}))
            nxt = t + STEP_S * 1_000_000
    powered = [(t, bool(_flags(m) & SERVOS)) for t, m in s.telemetry()]
    bc.servo_steps = [round((t - t_boot) / 1e6, 1) for (_, a), (t, b) in zip(powered, powered[1:]) if a != b]
    bc.spells = _spells(st, bat, t_boot)
    return bc if bc.points else None


def _spells(st: list[tuple[int, str, int]], bat: list[tuple[int, int]], t_boot: int) -> list[Spell]:
    """Each stretch of one state of SPELL_MIN_S or more (a gap of more than a second ends it) with its rested
    readings every STEP_S from RESTED_S into it (from there the window holds that state alone)."""
    import numpy as np

    runs: list[list] = []
    for t, state, _ in st:
        if runs and runs[-1][0] == state and t - runs[-1][2] <= 1_000_000:
            runs[-1][2] = t
        else:
            runs.append([state, t, t])
    out = []
    for state, a, b in runs:
        if b - a < SPELL_MIN_S * 1_000_000:
            continue
        pts = []
        t = a + battery.RESTED_S * 1_000_000
        while t <= b:
            r = rested_at(bat, t + 1)
            if r is not None:
                pts.append((t / 6e7, r))
            t += STEP_S * 1_000_000
        if len(pts) < 3:
            continue
        slope = float(np.polyfit([p[0] for p in pts], [float(p[1]) for p in pts], 1)[0])
        out.append(Spell(state, round((a - t_boot) / 1e6, 1), round((b - a) / 1e6, 1), pts[0][1], pts[-1][1],
                         round(-slope, 1)))
    return out


def curve_pct(mv: float, spec: dict[str, Any]) -> float:
    import numpy as np

    return float(np.interp(mv, spec["curve_mv"], spec["curve_pct"]))


def level_of(mv: float) -> int:
    """The band of LEVEL_MV a rested reading is in: 0 the full pack, then down."""
    return next((i for i, e in enumerate(LEVEL_MV) if mv >= e), len(LEVEL_MV))


NLEVELS = len(LEVEL_MV) + 1


def level_names() -> list[str]:
    return [f"{LEVEL_MV[0]}+"] + [f"{LEVEL_MV[i]}..{LEVEL_MV[i - 1]}" for i in range(1, len(LEVEL_MV))] + \
        [f"<{LEVEL_MV[-1]}"]


@dataclass
class _Stretch:
    """Rested readings of one boot with no change of the servos' power among them (the reading steps at
    one): each reading and the minutes since the stretch's first in each state at each level."""
    boot: int  # index into the boots
    mv: list[float] = field(default_factory=list)
    work: list[dict[tuple[str, int], float]] = field(default_factory=list)


def _stretches(boots: list[BootCharge]) -> tuple[list[_Stretch], float]:
    """Each boot's readings cut where the servos' power changed (within RESTED_S before a 10 s step's end,
    or in it), the level of each step its mean reading's; and the seconds of the steps cut out."""
    out, left = [], 0.0
    for bi, b in enumerate(boots):
        cur = None
        for i, (t1, v1, s1) in enumerate(b.points):
            if cur is not None:
                t0, v0, s0 = b.points[i - 1]
                if any(t0 - battery.RESTED_S < x <= t1 for x in b.servo_steps):
                    left += t1 - t0
                    cur = None
                else:
                    w = dict(cur.work[-1])
                    lv = level_of((v0 + v1) / 2)
                    for k in STATES:
                        if s1[k] > s0[k]:
                            w[(k, lv)] = w.get((k, lv), 0.0) + (s1[k] - s0[k]) / 60
                    cur.mv.append(v1)
                    cur.work.append(w)
                    continue
            cur = _Stretch(bi, [v1], [{}])
            out.append(cur)
    return [s for s in out if len(s.mv) > 1], left


def _fit_levels(stretches: list[_Stretch], used: list[str], levels: list[int]) -> tuple[list[float], list[float]]:
    """Each reading = its stretch's start less the sum over the steps since of the step's level's factor x
    (each state's fall on a full pack x the minutes in it); the full pack's factor 1 and those of the levels
    not in ``levels`` held at 1. Alternating least squares: the starts and the states' falls with the factors
    held, then the starts and the factors with the falls held."""
    import numpy as np

    n = len(stretches)
    rows = [(si, w) for si, s in enumerate(stretches) for w in s.work]
    y = np.array([v for s in stretches for v in s.mv], float)
    one = np.zeros((len(rows), n))
    for i, (si, _) in enumerate(rows):
        one[i, si] = 1.0
    W = np.array([[[w.get((k, j), 0.0) for j in range(NLEVELS)] for k in used] for _, w in rows])  # rows x states x levels
    f = np.ones(NLEVELS)
    r = np.zeros(len(used))
    for _ in range(100):
        X = np.hstack([one, -(W * f[None, None, :]).sum(axis=2)])
        r = np.linalg.lstsq(X, y, rcond=None)[0][n:]
        old = f.copy()
        if levels:
            per = (W * r[None, :, None]).sum(axis=1)  # rows x levels: the work at each level, mV at a full pack
            fixed = sum(per[:, j] for j in range(NLEVELS) if j not in levels)
            c = np.linalg.lstsq(np.hstack([one, -per[:, levels]]), y + fixed, rcond=None)[0][n:]
            for j, v in zip(levels, c):
                f[j] = v
        if np.max(np.abs(f - old)) < 1e-4:
            break
    return [float(x) for x in r], [float(x) for x in f]


def _fittable(stretches: list[_Stretch], states: list[str] | None = None) -> tuple[list[str], list[int]]:
    """The states with STATE_MIN_S over the stretches, and the levels below the full pack whose factor they
    tell: STATE_MIN_S in that level of states that also have STATE_MIN_S on the full pack."""
    at = {(k, j): 0.0 for k in STATES for j in range(NLEVELS)}
    for s in stretches:
        for key, m in s.work[-1].items():
            at[key] += m * 60
    used = [k for k in (states or STATES) if sum(at[(k, j)] for j in range(NLEVELS)) >= STATE_MIN_S]
    anchored = [k for k in used if at[(k, 0)] >= STATE_MIN_S]
    levels = [j for j in range(1, NLEVELS) if sum(at[(k, j)] for k in anchored) >= STATE_MIN_S]
    return used, levels


def charge(boots: list[BootCharge], spec_battery: dict[str, Any]) -> dict[str, Any]:
    """Per boot: its span, the rested voltage first and last and the time in each state; its spells of one
    state; over all: each state's fall on a full pack and the pack's steepening at each level below (with
    their spread over the boots drawn again), where each state's seconds lie, the range covered."""
    import numpy as np

    per = []
    for b in boots:
        last = b.points[-1][2]
        per.append({"boot": b.boot, "source": b.source, "span_s": b.span_s, "first_mv": b.first_mv,
                    "last_mv": b.last_mv, "first_pct": round(curve_pct(b.first_mv, spec_battery)),
                    "last_pct": round(curve_pct(b.last_mv, spec_battery)), "seconds": {k: v for k, v in last.items() if v},
                    "curve": [(t, mv) for t, mv, _ in b.points]})
    stretches, left = _stretches(boots)
    total = dict.fromkeys(STATES, 0.0)
    for s in stretches:
        for (k, _), m in s.work[-1].items():
            total[k] += m * 60
    used, levels = _fittable(stretches)
    names = level_names()
    out: dict[str, Any] = {"boots": per, "seconds": {k: round(v) for k, v in total.items() if v}, "slopes": {},
                           "states_fitted": used, "levels": names, "left_out_s": round(left),
                           "spells": [dict(asdict(sp), boot=b.boot) for b in boots for sp in b.spells]}
    lo_mv, hi_mv = spec_battery["curve_mv"][0], spec_battery["curve_mv"][-1]
    widest = max((b.first_mv - b.last_mv for b in boots), default=0)
    out["widest_mv"] = widest
    out["curve_span_mv"] = hi_mv - lo_mv
    out["curve_enough"] = widest >= COVER_FRAC * (hi_mv - lo_mv)
    if not used or sum(len(s.mv) - 1 for s in stretches) < len(used) + len(levels) + 3:
        out["why"] = (f"{len(boots)} boots, no state with {STATE_MIN_S} s or more: too few to fit" if not used else
                      "too few rested readings to fit")
        return out
    r, f = _fit_levels(stretches, used, levels)
    # the spread: the same fit over the boots drawn again (a state or level a draw cannot tell: not counted);
    # half the range of the middle 68 % of the draws (a few draws without a boot that anchors a number are
    # wild, and a standard deviation would be theirs)
    draws_r: list[list[float]] = []
    draws_f: list[list[float]] = []
    if len(boots) >= BOOTSTRAP_MIN:
        by_boot: dict[int, list[_Stretch]] = {}
        for s in stretches:
            by_boot.setdefault(s.boot, []).append(s)
        rng = np.random.default_rng(0)
        for _ in range(BOOTSTRAP_N):
            pick = rng.integers(0, len(boots), len(boots))
            again = [s for bi in pick for s in by_boot.get(int(bi), [])]
            u, lv = _fittable(again, used)
            rr, ff = _fit_levels(again, u, lv) if u else ([], [])
            draws_r.append([rr[u.index(k)] if k in u else math.nan for k in used])
            draws_f.append([ff[j] if j in lv else math.nan for j in range(NLEVELS)])

    def sd(draws: list[list[float]], i: int) -> float | None:
        xs = [d[i] for d in draws if not math.isnan(d[i])]
        if len(xs) < BOOTSTRAP_N // 2:
            return None
        lo, hi = np.percentile(xs, [16, 84])
        return round(float(hi - lo) / 2, 2)

    seconds_at: dict[str, list[tuple[float, float]]] = {k: [] for k in used}
    for b in boots:
        for (_, v0, s0), (_, v1, s1) in zip(b.points, b.points[1:]):
            for k in used:
                if s1[k] - s0[k] > 0:
                    seconds_at[k].append(((v0 + v1) / 2, s1[k] - s0[k]))
    for i, k in enumerate(used):
        xs = sorted(seconds_at[k])
        cum = np.cumsum([w for _, w in xs])

        def q(p: float) -> int:
            return int(round(xs[int(np.searchsorted(cum, p * cum[-1]))][0]))

        full = sum(s.work[-1].get((k, 0), 0.0) * 60 for s in stretches)
        # its seconds at a level whose factor the fit could not tell (held at 1): there its number is its
        # fall where it was, not on a full pack
        untold = sum(m * 60 for s in stretches for (kk, j), m in s.work[-1].items()
                     if kk == k and j and j not in levels)
        out["slopes"][k] = {"mv_per_min": round(r[i], 1), "mv_per_min_sd": sd(draws_r, i) if draws_r else None,
                            "mv_quartiles": [q(0.25), q(0.5), q(0.75)], "full_s": round(full),
                            "untold_s": round(untold)}
    # the spec's curve's steepness in each level (mV per %), against the full pack's
    curve = spec_battery["curve_mv"]
    edges = [curve[-1], *LEVEL_MV, curve[0]]

    def steep(hi: float, lo: float) -> float:
        return (hi - lo) / max(1e-9, curve_pct(hi, spec_battery) - curve_pct(lo, spec_battery))

    ref = steep(edges[0], edges[1])
    out["level_factors"] = [{"level": names[j], "factor": round(f[j], 2),
                             "sd": sd(draws_f, j) if draws_f and j else None, "fitted": j == 0 or j in levels,
                             "spec": round(steep(edges[j], edges[j + 1]) / ref, 2)} for j in range(NLEVELS)]
    return out


# ---- 4. corrections -------------------------------------------------------------------------------

@dataclass
class Hold:
    pose: str
    kind: str          # posture, walk, frame
    boot: int
    t_us: int
    s: float
    n: int
    corr_nose_up: float
    corr_roll: float
    off_nose_up: float | None   # measured - reference (None: no reference: the balance off)
    off_roll: float | None
    source: str = ""


def holds_of(s: Any, source: str = "") -> list[Hold]:
    """The stretches in which the board held one pose still: a posture (its last SET_POSTURE, or the
    nearest by attitude; SETTLE_S after the last move, servos on, still), a walk's stance by gait and asked
    speed (its first WALK_SETTLE_S and after each change left out), a trick's held frame (the hold of a
    frame of HOLD_MIN_S or more, from its move's end plus 0.3 s)."""
    from kilo.logs import proto2, trickrec, watch
    from kilo.protocol import kilo_protocol as P

    boot = boot_of(s)
    if boot is None:
        return []
    tel = s.telemetry()
    label: dict[int, tuple[str, str]] = {}
    busy: list[tuple[int, int]] = []
    # walks: gait and speed from the setup and change MARKs
    for r in s.runs:
        if r.kind != "walk" or r.begin_us is None:
            continue
        end = r.end_us if r.end_us is not None else (s.t_last_us or r.begin_us)
        busy.append((r.begin_us - 200_000, end + 1_000_000))
        steps = sorted((m.t_us, m.fields) for m in s.marks
                       if m.word in ("setup", "change") and r.begin_us - 100_000 <= m.t_us <= end)
        for i, (t0, f) in enumerate(steps):
            t1 = steps[i + 1][0] if i + 1 < len(steps) else end
            try:
                spd = f"{float(f.get('speed_asked', '0')):.0f} mm/s"
            except ValueError:
                spd = "?"
            name = f"walk {f.get('pattern', '?')} {f.get('dir', '')} {spd}".replace("  ", " ")
            for t, m in tel:
                if t0 + WALK_SETTLE_S * 1e6 <= t <= t1 - 300_000:
                    label[t] = (name, "walk")
    # tricks: their held frames
    for r in s.runs:
        if r.kind != "trick" or r.begin_us is None:
            continue
        end = r.end_us if r.end_us is not None else r.begin_us
        busy.append((r.begin_us - 200_000, end + 1_000_000))
        try:
            tr = trickrec.trick_run(s, r)
        except (ValueError, KeyError):
            continue
        if tr.play_us is None:
            continue
        name = tr.start.get("trick", "trick")
        stop = tr.stop_us or tr.end_us or end
        for kf in trickrec.keyframes(tr):
            a = tr.play_us + int((kf.move_end_s + 0.3) * 1e6)
            b = min(tr.play_us + int(kf.end_s * 1e6), stop)
            if b - a < HOLD_MIN_S * 1e6:
                continue
            for t, m in tel:
                if a <= t <= b:
                    label[t] = (f"{name} {kf.name}", "frame")
    for p in watch.plays(s):
        busy.append((p.t_us - 200_000, (p.end_us or p.t_us) + 1_000_000))
    # postures: the last SET_POSTURE, settled
    sets = [(f.t_us, int(f.msg.posture)) for f in s.frames if f.direction == "tx" and isinstance(f.msg, P.SetPosture)]
    names = {v: k for k, v in P.Posture.__members__.items()}
    events = sorted([a for a, _ in busy] + [b for _, b in busy] + [t for t, _ in sets])
    si = 0
    last_posture: int | None = None
    for t, m in tel:
        while si < len(sets) and sets[si][0] <= t:
            last_posture = sets[si][1]
            si += 1
        if t in label or any(a <= t <= b for a, b in busy):
            continue
        if proto2.mode_name(int(m.mode)) != "IDLE" or not (_flags(m) & SERVOS):
            continue
        if any(0 <= t - e < SETTLE_S * 1e6 for e in events):
            continue
        if abs(m.rate_pitch) / A16 > STILL_DPS or abs(m.rate_roll) / A16 > STILL_DPS:
            continue
        nm = names.get(last_posture) if last_posture is not None else None
        if nm in (None, "LIMP", "CALIB", "ZERO"):
            nm = {"lying": "REST", "sitting": "SIT", "standing": "STAND"}[_posture_of(-m.pitch / A16, m.roll / A16)] + \
                " (by attitude)"
        label[t] = (nm, "posture")
    # contiguous stretches of one label
    out: list[Hold] = []
    cur: list[tuple[int, Any]] = []
    cur_lab: tuple[str, str] | None = None

    def close() -> None:
        if not cur or cur_lab is None:
            return
        span = (cur[-1][0] - cur[0][0]) / 1e6
        if span < HOLD_MIN_S:
            return
        ms = [m for _, m in cur]
        refd = [m for m in ms if m.ref_pitch or m.ref_roll]
        # a reference at POSE's range (+-30 deg) is the range's end, not the model's attitude (the rear-up's
        # stand, 57 nose up, goes out as 30): no reference for that axis
        rp = [m for m in refd if abs(m.ref_pitch) < POSE_REF_MAX_A16]
        rr = [m for m in refd if abs(m.ref_roll) < POSE_REF_MAX_A16]
        n = len(ms)
        out.append(Hold(cur_lab[0], cur_lab[1], boot, cur[0][0], round(span, 2), n,
                        round(sum(-m.corr_pitch for m in ms) / A16 / n, 3), round(sum(m.corr_roll for m in ms) / A16 / n, 3),
                        round(sum(-(m.pitch - m.ref_pitch) for m in rp) / A16 / len(rp), 3) if rp else None,
                        round(sum(m.roll - m.ref_roll for m in rr) / A16 / len(rr), 3) if rr else None, source))

    prev_t = None
    for t, m in tel:
        lab = label.get(t)
        if lab != cur_lab or (prev_t is not None and t - prev_t > 200_000):
            close()
            cur, cur_lab = [], lab
        if lab is not None:
            cur.append((t, m))
        prev_t = t
    close()
    return out


# the model number each pose's lasting offset points at, by the kind of pose and the axis
POINTS = {
    ("posture", "nose_up"): "[model.correction] imu_pitch_deg, or the legs' lengths front against hind (item 6)",
    ("posture", "roll"): "[model.correction] imu_roll_deg or leg_dz_mm (items 6, 13)",
    ("walk", "nose_up"): "[model.correction] imu_pitch_deg, com_dx_mm (item 6)",
    ("walk", "roll"): "com_dy_mm, leg_dz_mm, a leg's zero: the left pull (item 13)",
    ("frame", "nose_up"): "com_dx_mm, com_dz_mm, the give of the legs carrying him (items 12, 15)",
    ("frame", "roll"): "com_dy_mm, the give of the legs carrying him on three legs, or on two and the tail "
                       "([model.correction] tripod_lean_deg; items 5, 15)",
}


def corrections(holds: list[Hold]) -> dict[str, Any]:
    """Per pose: holds, readings, the mean and spread (between holds) of the correction and of measured -
    reference; the poses whose mean is off zero beyond its spread, with what each points at."""
    by: dict[str, list[Hold]] = {}
    for h in holds:
        by.setdefault(h.pose, []).append(h)
    rows = []
    for pose, hs in sorted(by.items(), key=lambda x: (-len(x[1]), x[0])):
        row: dict[str, Any] = {"pose": pose, "kind": hs[0].kind, "holds": len(hs), "s": round(sum(h.s for h in hs), 1),
                               "readings": sum(h.n for h in hs), "off_zero": []}
        for what in ("corr_nose_up", "corr_roll", "off_nose_up", "off_roll"):
            xs = [getattr(h, what) for h in hs if getattr(h, what) is not None]
            if not xs:
                continue
            mean = sum(xs) / len(xs)
            sd = math.sqrt(sum((x - mean) ** 2 for x in xs) / (len(xs) - 1)) if len(xs) > 1 else None
            row[what] = {"mean": round(mean, 2), "sd": None if sd is None else round(sd, 2), "holds": len(xs)}
            if (len(xs) >= MIN_HOLDS and sd is not None and abs(mean) >= MIN_OFF_DEG
                    and abs(mean) > 2 * sd / math.sqrt(len(xs))):
                ax = "nose_up" if what.endswith("nose_up") else "roll"
                row["off_zero"].append({"what": what, "mean": round(mean, 2), "points_at": POINTS[(row["kind"], ax)]})
        rows.append(row)
    return {"poses": rows, "holds": len(holds)}


# ---- 5. the held poses against today's model -----------------------------------------------------

@dataclass
class HeldRun:
    """A run of a play's frames on one support, held: what he read over it less what today's model predicts."""
    move: str
    boot: int
    t_us: int
    frames: tuple[int, int]
    support: int
    s: float
    n: int
    model_nose_up: float
    model_roll: float
    d_nose_up: float
    d_roll: float
    outcome: str
    source: str = ""


def held_runs(s: Any, source: str = "") -> list[HeldRun]:
    """Every play with keys in a recording, asked again of today's predictor from the posture he started in
    (kilo.logs.watch._asked), cut into runs of frames on one support: each run held RUN_MIN_S or more gives
    the mean of his readings over it (from its first key, the servos' lag on, to its last) less the mean of the
    predictor's frames in it. A play that went over is cut where it left the model's band."""
    from kilo.logs import watch
    from kilo.protocol import kilo_protocol as P

    boot = boot_of(s)
    if boot is None:
        return []
    out: list[HeldRun] = []
    for p in watch.plays(s):
        if p.reason in ("FAILED", "REFUSED") or not p.keys or any(k.flags & int(P.PoseFlags.FALL_OK) for k in p.keys):
            continue
        tel = [(t, m) for t, m in p.telemetry if p.end_us is None or t <= p.end_us]
        if not tel:
            continue
        start = watch.start_posture(-tel[0][1].pitch / A16, tel[0][1].roll / A16)
        try:
            pred, verdict = watch._asked(p, start)
        except Exception:  # noqa: BLE001 - no engine-judge here: no poses
            return out
        j = watch.judge(p)
        cut = None
        if j.get("onset"):
            cut = p.t_us + int(j["onset"]["at_s"] * 1e6)
        outcome = "held" if p.reason == "DONE" and not j.get("off_balance") else             "off balance" if j.get("off_balance") else "stopped"
        idx = watch._key_frames(p.keys)
        k0 = p.keys[0].tick
        first: dict[int, int] = {}
        last: dict[int, int] = {}
        for i, k in enumerate(p.keys):
            first.setdefault(idx[i], k.tick)
            last[idx[i]] = k.tick
        reads = [(watch._unwrap(m.tick, k0), -m.pitch / A16, m.roll / A16) for t, m in tel if cut is None or t < cut]
        n = min(len(first), len(pred))
        f = 0
        while f < n:
            sup = pred[f]["support"]
            g = f
            while g + 1 < n and pred[g + 1]["support"] == sup:
                g += 1
            lo, hi = first[f] + SERVO_TICKS, last[g] + SERVO_TICKS
            w = [(a, b) for tk, a, b in reads if lo <= tk <= hi]
            if (hi - lo) * 0.02 >= RUN_MIN_S and len(w) >= 3:
                mn = sum(-pred[k]["pitch"] for k in range(f, g + 1)) / (g - f + 1)
                mr = sum(pred[k]["roll"] for k in range(f, g + 1)) / (g - f + 1)
                out.append(HeldRun(p.name, boot, p.t_us, (f, g), sup, round((hi - lo) * 0.02, 2), len(w), round(mn, 2),
                                   round(mr, 2), round(sum(a for a, _ in w) / len(w) - mn, 2),
                                   round(sum(b for _, b in w) / len(w) - mr, 2), outcome, source))
            f = g + 1
    return out


def poses(runs: list[HeldRun]) -> dict[str, Any]:
    """The held runs by move and support: plays, the model's mean attitude, measured - model (mean, spread)."""
    by: dict[tuple[str, int], list[HeldRun]] = {}
    for r in runs:
        by.setdefault((r.move, r.support), []).append(r)
    rows = []
    for (move, sup), rs in sorted(by.items(), key=lambda x: (x[0][0], x[0][1])):
        row: dict[str, Any] = {"move": move, "support": SUPPORT.get(sup, f"support {sup}"), "runs": len(rs),
                               "boots": sorted({r.boot for r in rs}), "s": round(sum(r.s for r in rs), 1),
                               "model_nose_up": round(sum(r.model_nose_up for r in rs) / len(rs), 1),
                               "model_roll": round(sum(r.model_roll for r in rs) / len(rs), 1)}
        for what in ("d_nose_up", "d_roll"):
            xs = [getattr(r, what) for r in rs]
            mean = sum(xs) / len(xs)
            sd = math.sqrt(sum((x - mean) ** 2 for x in xs) / (len(xs) - 1)) if len(xs) > 1 else None
            row[what] = {"mean": round(mean, 2), "sd": None if sd is None else round(sd, 2)}
        rows.append(row)
    return {"poses": rows, "runs": len(runs)}


# ---- the trot's rock ------------------------------------------------------------------------------
# A trot's diagonal: the plan's two-foot ticks of one pair, from a four-foot tick to the next.
AIR_LF_RB, AIR_RF_LB = 0b1010, 0b0101   # the plan's support bits (LF RF RB LB) with that pair in the air
ROCK_SETTLE_TICKS = 30   # a diagonal counts this long after its speed was set
ROCK_MIN = 4             # a group's tip is read with this many diagonals or more
ROCK_RESAMPLE = 200      # its spread: the tip over this many resamplings of its diagonals
ROCK_FITTED = (8, 8)     # the trots trot_rock_extra_ms is fitted to: an 8-tick swing lifting the feet 8 mm


@dataclass
class Diagonal:
    """One diagonal of a straight trot: the measured roll from the tick before it to two after its pair's
    next four-foot tick (swing_ticks + 4 ticks), where its standing pair had landed and how high the pair
    in the air lifted."""
    boot: int | None
    build: str
    source: str
    tick: int
    direction: str
    speed_mm_s: float
    stride_mm: float
    swing_ticks: int
    lift_mm: float
    land_mm: float
    sign: int            # +1: LF and RB in the air (the front foot in the air is the left)
    roll: list[float]

    @property
    def key(self) -> tuple:
        """The same diagonal in two files (a whole boot and its run's file) has the same readings."""
        return (self.direction, self.speed_mm_s, self.sign, tuple(round(r, 3) for r in self.roll))


def _feet_by_tick(w: Any) -> dict[int, tuple[list, list]]:
    """The streamed feet (x, z per leg) by body tick, as walkrec.tick_table counts the ticks."""
    from kilo.logs import proto2, walkrec

    if not w.plans:
        return {}
    last = w.plans[0][1].tick
    feet: dict[int, tuple[list, list]] = {}
    for f in w.frames:
        if f.msg is None:
            continue
        if f.direction == "tx" and proto2.is_stream(f.msg):
            feet.setdefault(walkrec._unwrap(f.msg.tick, last), proto2.feet_of(f.msg))
        elif f.direction == "rx" and isinstance(f.msg, walkrec.P.Telemetry):
            last = walkrec._unwrap(f.msg.tick, last)
    return feet


def diagonals_of(w: Any, boot: int | None = None, source: str = "") -> list[Diagonal]:
    """Every diagonal of a straight, unsteered trot in a walk (walkrec.Walk) ROCK_SETTLE_TICKS or more after
    its speed was set, whole and streamed. Its swing is the plan's: its two-foot ticks and the touchdown."""
    from kilo.logs import walkrec

    rows = walkrec.tick_table(w)
    if not rows:
        return []
    feet = _feet_by_tick(w)
    wm = w.mark("walk")
    build = (wm.fields.get("mind_build") if wm else None) or str(w.meta.get("mind_build", "?"))
    segs: list[tuple[int, dict[str, str] | None]] = sorted(
        [(int(m.fields["tick"]), m.fields) for m in w.marks if m.word in ("stream", "timing")]
        + [(int(m.fields["tick"]), None) for m in w.marks if m.word == "stop"], key=lambda s: s[0])
    by = {r["tick"]: r for r in rows}
    out: list[Diagonal] = []
    for r in rows:
        k, sup = r["tick"], r["support_plan"]
        prev = by.get(k - 1)
        if prev is None or sup not in (AIR_LF_RB, AIR_RF_LB) or prev["support_plan"] != 0xF:
            continue
        lab = None
        for i, (t, f) in enumerate(segs):
            end = segs[i + 1][0] if i + 1 < len(segs) else 1 << 62
            if t + ROCK_SETTLE_TICKS <= k and k + 10 < end:
                lab = f
        if (lab is None or lab.get("pattern") not in ("trot", "longtrot") or lab.get("dir") not in ("forward", "back")
                or float(lab.get("steer", 0) or 0) != 0):
            continue
        two = 0
        while by.get(k + two) is not None and by[k + two]["support_plan"] == sup:
            two += 1
        swing = two + 1
        seg = [by.get(k - 1 + i) for i in range(swing + 4)]
        if any(s is None or s["meas_roll"] is None or s["mode"] != "STREAM" for s in seg):
            continue
        down = [i for i in range(4) if sup >> i & 1]
        air = [i for i in range(4) if not sup >> i & 1]
        touch, before = feet.get(k - 2), feet.get(k - 1)     # the standing pair's touchdown; four feet down
        lifted = [feet.get(k + i) for i in range(two)]
        if touch is None or before is None or any(f is None for f in lifted) \
                or any(v is None for v in touch[0] + before[1]) or any(f[1][i] is None for f in lifted for i in air):
            continue
        out.append(Diagonal(
            boot, build, source, k, lab["dir"], float(lab.get("speed", 0)), float(lab.get("stride_mm", 0)), swing,
            sum(before[1][i] - min(f[1][i] for f in lifted) for i in air) / len(air),
            sum(touch[0][i] for i in down) / len(down),
            1 if sup == AIR_LF_RB else -1, [s["meas_roll"] for s in seg]))
    return out


def rock_tip(diags: list[Diagonal]) -> float:
    """The tip the diagonals end with (deg of roll, + toward the front foot in the air): each one's roll, its
    mean taken out and signed by which pair is in the air, averaged tick by tick; half that average's swing,
    signed by where it is two ticks after the touchdown against where it started."""
    n, w = len(diags[0].roll), diags[0].swing_ticks
    m = [sum(d.sign * (d.roll[i] - sum(d.roll) / n) for d in diags) / len(diags) for i in range(n)]
    return (max(m) - min(m)) / 2 * (1 if m[w + 1] > m[0] else -1)


def rock_catch(groups: list[dict[str, Any]], model: Any, extra_ms: float | None = None) -> tuple[float, float]:
    """(rms, catch): the pendulum's tips against the groups' at the extra_ms given (the model's), held softly
    at the catch that fits them best, where the lifted feet catch him (catch x tanh(tip / catch))."""
    best = (math.inf, 0.0)
    for i in range(51):
        c = 1.5 + 0.05 * i
        e = [g["tip_deg"] - c * math.tanh(model.trot_rock_deg(
            g["swing_ticks"], g["speed_mm_s"] * (1 if g["dir"] == "forward" else -1), g["land_mm"], extra_ms) / c)
            for g in groups]
        r = math.sqrt(sum(x * x for x in e) / len(e)) if e else math.inf
        if r < best[0]:
            best = (r, c)
    return best


def rock(diags: list[Diagonal], model: Any = None) -> dict[str, Any]:
    """The trot's rock against the model ([model.travel] trot_rock_extra_ms): the diagonals grouped by the
    kernel that made them (its build), direction, speed, stride, swing and lift; per group with ROCK_MIN or
    more its tip, the tip's spread over resamplings of its diagonals, where its pairs landed, and the
    pendulum's tip at the model's number with the catch that fits the ROCK_FITTED groups best. Those are the
    trots the number is fitted to: their rms, and the number that fits them best, are given apart from the
    longer swings' (worklist "The trot's rock")."""
    import random

    from kilo.planner.model import BodyModel

    m = model or BodyModel()
    by: dict[tuple, list[Diagonal]] = {}
    for d in diags:
        by.setdefault((d.build, d.direction, d.speed_mm_s, d.stride_mm, d.swing_ticks, round(d.lift_mm)), []).append(d)
    rng = random.Random(1)
    groups = []
    for (build, direction, v, s, w, lift), ds in sorted(by.items()):
        if len(ds) < ROCK_MIN:
            continue
        tips = [rock_tip([rng.choice(ds) for _ in ds]) for _ in range(ROCK_RESAMPLE)]
        mean = sum(tips) / len(tips)
        groups.append({"build": build, "boots": sorted({d.boot for d in ds if d.boot is not None}), "dir": direction,
                       "speed_mm_s": v, "stride_mm": s, "swing_ticks": w, "lift_mm": lift, "diagonals": len(ds),
                       "land_mm": round(sum(d.land_mm for d in ds) / len(ds), 2), "tip_deg": round(rock_tip(ds), 2),
                       "tip_sd_deg": round(math.sqrt(sum((t - mean) ** 2 for t in tips) / len(tips)), 2)})
    out: dict[str, Any] = {"extra_ms": m.trot_rock_extra_ms, "groups": groups, "few": len(diags) - sum(
        g["diagonals"] for g in groups)}
    if not groups:
        out["why"] = f"no straight trot with {ROCK_MIN} diagonals or more at one speed"
        return out
    short = [g for g in groups if (g["swing_ticks"], g["lift_mm"]) == ROCK_FITTED]
    catch = rock_catch(short or groups, m)[1]   # the catch the 8-tick swing's groups give, when there are any
    for g in groups:
        v = g["speed_mm_s"] * (1 if g["dir"] == "forward" else -1)
        g["model_deg"] = round(catch * math.tanh(m.trot_rock_deg(g["swing_ticks"], v, g["land_mm"]) / catch), 2)
        g["off_deg"] = round(g["tip_deg"] - g["model_deg"], 2)
    out.update(catch_deg=round(catch, 2),
               rms_deg=round(math.sqrt(sum(g["off_deg"] ** 2 for g in groups) / len(groups)), 2))
    if short:
        out["short_rms_deg"] = round(math.sqrt(sum(g["off_deg"] ** 2 for g in short) / len(short)), 2)
    if len(short) >= 3:
        fit = min((rock_catch(short, m, float(e))[0], e) for e in range(0, 201, 2))
        out["short_best_extra_ms"] = fit[1]
        out["short_best_rms_deg"] = round(fit[0], 2)
    else:
        out["why"] = f"{len(short)} group(s) of 8-tick trots: a fit of trot_rock_extra_ms needs 3 or more"
    longer = [g for g in groups if g["swing_ticks"] > ROCK_FITTED[0]]
    if longer:
        out["long_mean_off_deg"] = round(sum(g["off_deg"] for g in longer) / len(longer), 2)
    return out


# ---- reading recordings -------------------------------------------------------------------------

@dataclass
class Readings:
    plays: list[PlayFact] = field(default_factory=list)
    charges: list[BootCharge] = field(default_factory=list)
    holds: list[Hold] = field(default_factory=list)
    diagonals: list[Diagonal] = field(default_factory=list)
    walks: list[Any] = field(default_factory=list)   # kilo.logs.walks.WalkFact
    runs: list[HeldRun] = field(default_factory=list)
    bad: list[str] = field(default_factory=list)
    files: int = 0


def read_stream(s: Any, source: str = "", judged: list | None = None) -> Readings:
    r = Readings(files=1)
    r.plays = plays_of(s, source, judged)
    bc = charge_of(s, source)
    if bc is not None:
        r.charges.append(bc)
    r.holds = holds_of(s, source)
    r.runs = held_runs(s, source)
    from kilo.logs import flight, walks

    for run in s.runs:
        if run.kind == "walk":
            r.diagonals += diagonals_of(flight.walk_of(s, run), boot_of(s), source)
    r.walks = walks.facts_of(s)
    return r


def _walk_weight(f: Any) -> tuple:
    """Of two files' copies of one walk, the one read more fully: more stretches with a yaw, more seconds."""
    return (sum(r.yaw_dps is not None for r in f.rows), sum(r.seconds for r in f.rows), f.wall is not None)


def collect(paths: list[str | Path]) -> Readings:
    """Every recording named (folders searched), each play, boot and hold once: a play by (boot, its start),
    a boot's charge from the file that spans most of it, a hold's stretch of the boot once (once_each)."""
    from kilo.logs import flight

    plays: dict[tuple[int, int], PlayFact] = {}
    charges: dict[int, BootCharge] = {}
    holds: list[Hold] = []
    diagonals: dict[tuple, Diagonal] = {}
    walks: dict[tuple, Any] = {}
    runs: dict[tuple, HeldRun] = {}
    out = Readings()
    for path in battery.recordings(paths):
        try:
            s = flight.load(path)
        except (OSError, ValueError) as e:
            out.bad.append(f"{path}: {e}")
            continue
        out.files += 1
        r = read_stream(s, str(path))
        for p in r.plays:
            had = plays.get(p.key)
            if had is None or (had.margin_mm is None and p.margin_mm is not None) or \
                    (had.load_kgcm is None and p.load_kgcm is not None):
                plays[p.key] = p
        for b in r.charges:
            if b.boot not in charges or b.span_s > charges[b.boot].span_s:
                charges[b.boot] = b
        holds += r.holds
        for d in r.diagonals:
            diagonals.setdefault(d.key, d)
        for f in r.walks:   # a walk by its boot and run (a whole boot and the run's own file hold the same)
            k = (f.boot, f.run)
            if k not in walks or _walk_weight(f) > _walk_weight(walks[k]):
                walks[k] = f
        for h in r.runs:
            runs.setdefault((h.boot, h.t_us, h.frames), h)
    out.plays = [plays[k] for k in sorted(plays)]
    out.charges = [charges[k] for k in sorted(charges)]
    out.holds = once_each(holds)
    out.diagonals = list(diagonals.values())
    out.walks = [walks[k] for k in sorted(walks, key=lambda k: (k[0] or 0, k[1]))]
    out.runs = [runs[k] for k in sorted(runs)]
    return out


def once_each(holds: list[Hold]) -> list[Hold]:
    """The holds with each stretch of a boot once. Files of one boot (its whole recording, its run files,
    copies) can each hold the same stretch, starting where the file does and named by what the file holds
    (a run file without the SET_POSTURE before it names the posture by the attitude): of the holds of a boot
    that overlap in time, the one named by the posture asked, then the one with the most readings."""
    kept: list[Hold] = []
    for h in sorted(holds, key=lambda h: (h.boot, h.pose.endswith("(by attitude)"), -h.n, h.t_us, h.source)):
        end = h.t_us + h.s * 1e6
        if not any(k.boot == h.boot and k.t_us < end and h.t_us < k.t_us + k.s * 1e6 for k in kept):
            kept.append(h)
    return sorted(kept, key=lambda h: (h.boot, h.t_us, h.pose))


def spec_numbers(spec: Path | None = None) -> dict[str, Any]:
    import tomllib

    d = tomllib.loads((spec or battery.SPEC).read_text())
    return {"hold_kgcm": d["model"]["servo"]["hold_kgcm"], "battery": d["battery"]}


def report(r: Readings, fixtures: bool = True, spec: Path | None = None) -> dict[str, Any]:
    nums = spec_numbers(spec)
    plays = r.plays
    fx_bad: list[str] = []
    if fixtures:
        fx, fx_bad = fixture_plays()
        plays = merge_fixtures(plays, fx)
    from kilo.logs import walks

    return {"files": r.files, "unreadable": r.bad + fx_bad, "fixtures": fixtures,
            "strength": strength(plays, nums["hold_kgcm"]), "margin": margin(plays),
            "charge": charge(r.charges, nums["battery"]), "corrections": corrections(r.holds),
            "poses": poses(r.runs), "rock": rock(r.diagonals), "walks": walks.report(r.walks)}


# ---- the tables -----------------------------------------------------------------------------------

def _f(v: Any, fmt: str = "{:.2f}") -> str:
    return "-" if v is None else fmt.format(v)


def _who(p: dict[str, Any]) -> str:
    return f"b{p['boot']}" + (f" {p['uptime_s']:.0f}s" if p["t_us"] >= 0 else f" run {p['run']}")


SECTIONS = ("strength", "margin", "charge", "corrections", "poses", "rock", "walks")


def format_report(d: dict[str, Any], sections: tuple[str, ...] = SECTIONS) -> str:
    L: list[str] = []
    if "strength" in sections:
        st = d["strength"]
        L += ["", f"strength against voltage ([model.servo] hold_kgcm {st['hold_kgcm']}): "
                  + ("the plays with a predicted peak load (the most any leg servo carries along the move by the "
                     "model; a play that sagged may have given way at less, later)" if st["plays"]
                     else "no play with a predicted load")]
        if st["plays"]:
            L += ["| play | move | peak load kg cm | servo | s past hold | at rest mV | lowest mV | outcome | strength | "
                  "numbers from |", "|---|---|---|---|---|---|---|---|---|---|"]
        for p in st["plays"]:
            L.append(f"| {_who(p)} | {p['move']} | {_f(p['load_kgcm'])} | {p['load_joint'] or '-'} | {_f(p['over_s'])} | "
                     f"{_f(p['rested_mv'], '{}')} | {_f(p['low_mv'], '{}')} | {p['outcome']}"
                     f"{' (' + p['why'][:48] + ')' if p['why'] else ''} | {p['strength']} | {p['numbers_from']} |")
        b = st["bounds"]
        L.append(f"with the pack known, a peak load of {HIGH_LOAD * st['hold_kgcm']:.2f} kg cm or more: held with a "
                 f"peak up to {_f(b.get('held_most_kgcm'))} kg cm, sagged with a peak from {_f(b.get('gave_least_kgcm'))}")
        f = st.get("fit")
        if f is None:
            L.append(st["why"])
        elif f.get("separates"):
            L.append("the plays separate cleanly by peak load: no finite fit; the bracket above is the answer")
        else:
            L.append(f"fit: sags with a peak load of {f['kgcm_at_7400']} +- {f['kgcm_at_7400_sd']} kg cm at 7400 mV, "
                     f"{f['kgcm_per_volt']:+} +- {f['kgcm_per_volt_sd']} kg cm per volt")
    if "margin" in sections:
        mg = d["margin"]
        L += ["", "tipping margin: " + ("the least margin the model gave each play, and how it ended" if mg["plays"]
                                        else "no play with a margin known")]
        if mg["plays"]:
            L += ["| play | move | margin mm | outcome | worst off the model deg (nose up / roll) | verdict today | "
                  "numbers from |", "|---|---|---|---|---|---|---|"]
        for p in mg["plays"]:
            w = "-" if p["worst_deg"] is None else (
                f"{p['worst_deg']:.1f}" + (f" ({p['worst_nose_up']:+.1f} / {p['worst_roll']:+.1f})"
                                           if p["worst_nose_up"] is not None else ""))
            v = "own path" if p.get("own_path") else "-" if p.get("tips") is None else "tips" if p["tips"] else "plays"
            L.append(f"| {_who(p)} | {p['move']} | {p['margin_mm']:.1f} | {p['outcome']}"
                     f"{' (' + p['why'][:40] + ')' if p['why'] else ''} | {w} | {v} | {p['numbers_from']} |")
        L.append(f"on the one path: held {mg['held']} (least margin {_f(mg['held_least_mm'], '{:.1f}')} mm), went over "
                 f"{mg['over']} (most margin {_f(mg['over_most_mm'], '{:.1f}')} mm); {mg['no_margin']} plays with no "
                 f"margin known (recordings without the watch's margin or the keys to ask the predictor)")
        L.append(mg["why"])
        o = mg.get("own_path") or {}
        if o.get("held") or o.get("over"):
            L.append(f"moves with their own path and checks (the rear-up), apart: {o['held']} held, {o['over']} went over "
                     "(by the servos giving way and the stand's lean: worklist items 2, 18 to 22)")
        v = mg.get("verdict") or {}
        if v.get("asked"):
            L.append(f"the predictor's verdict today, asked again for {v['asked']} of them: of those that went over it "
                     f"refuses {v['over_refused']} and plays {v['over_passed']}; of those that held it refuses "
                     f"{v['held_refused']} and plays {v['held_passed']}")
    if "charge" in sections:
        ch = d["charge"]
        L += ["", "the pack's charge: the rested voltage against the time in each state since boot",
              "| boot | recorded s | rested mV first -> last | % by the spec's curve | s per state |", "|---|---|---|---|---|"]
        for b in ch["boots"]:
            L.append(f"| b{b['boot']} | {b['span_s']:.0f} | {b['first_mv']} -> {b['last_mv']} | {b['first_pct']} -> "
                     f"{b['last_pct']} | {', '.join(f'{k} {v:.0f}' for k, v in b['seconds'].items())} |")
        if ch.get("spells"):
            L += [f"spells of one state of {SPELL_MIN_S} s or more (the rested readings from {battery.RESTED_S} s in), "
                  "by state and the pack's level:",
                  "| boot | state | from s | s | rested mV first -> last | fall mV/min |", "|---|---|---|---|---|---|"]
            for sp in sorted(ch["spells"], key=lambda x: (STATES.index(x["state"]), -x["first_mv"])):
                L.append(f"| b{sp['boot']} | {sp['state']} | {sp['start_s']:.0f} | {sp['span_s']:.0f} | {sp['first_mv']} -> "
                         f"{sp['last_mv']} | {sp['mv_per_min']:.0f} |")
        if ch["slopes"]:
            names = ch["levels"]
            sds = [v["mv_per_min_sd"] for v in ch["slopes"].values()]
            L.append(f"the rested voltage's fall per state on a full pack ({names[0]} mV), each 10 s step's fall that "
                     f"times its level's factor (one fit over every step of every boot; {ch['left_out_s']} s across a "
                     "change of the servos' power left out"
                     + ("; +- the spread over the boots drawn again)" if any(x is not None for x in sds) else
                        "; too few boots for a spread)") + ":")
            for k, v in ch["slopes"].items():
                q1, q2, q3 = v["mv_quartiles"]
                where = f"its seconds at {q1}..{q3} mV, median {q2}"
                if v["full_s"] < STATE_MIN_S:
                    where += f"; {v['full_s']} s on a full pack: " + (
                        "its number there rests on the factors" if not v["untold_s"] else
                        f"{v['untold_s']} s at a level whose factor is not told, so in part its fall where it was")
                L.append(f"  {k} {v['mv_per_min']:.1f}" + ("" if v["mv_per_min_sd"] is None else f" +- {v['mv_per_min_sd']:.1f}")
                         + f" mV/min ({where})")
            L.append("the pack's fall for the same work at each level, against a full pack (fitted; the spec's curve, "
                     "its mV per % against its full pack's): " + "; ".join(
                         f"{x['level']} " + (f"{x['factor']:.2f}" + ("" if x["sd"] is None else f" +- {x['sd']:.2f}")
                                             if x["fitted"] else "not told")
                         + f" (spec {x['spec']:.2f})" for x in ch["level_factors"]))
            L.append(f"  (walking longer than {battery.RESTED_S} s the reading is under load, so the walking fall holds "
                     "its sag)")
            lying, stand = ch["slopes"].get("lying"), ch["slopes"].get("standing")
            if lying and stand:
                L.append(f"lying with the servos on against standing (worklist item 25): {lying['mv_per_min']:.1f} against "
                         f"{stand['mv_per_min']:.1f} mV/min by the fit; the spells above are the direct comparison")
            else:
                L.append(f"lying with the servos on against standing (worklist item 25): {ch['seconds'].get('lying', 0)} s lying, "
                         f"{ch['seconds'].get('standing', 0)} s standing; a fall needs {STATE_MIN_S} s of each")
        elif ch.get("why"):
            L.append(ch["why"])
        L.append(f"the widest boot spans {ch['widest_mv']} mV of the curve's {ch['curve_span_mv']}"
                 + (": enough to measure the curve (each boot's curve: --json)" if ch["curve_enough"] else
                    f": not enough to measure the curve (it needs {COVER_FRAC:.0%} of its range in one boot)"))
    if "corrections" in sections:
        co = d["corrections"]
        L += ["", "the board's corrections per held pose (deg, nose up + / roll right side up +; mean +- spread between holds)",
              "| pose | holds | s | correction nose up | correction roll | measured - reference nose up | roll | off zero |",
              "|---|---|---|---|---|---|---|---|"]

        def ms(x: dict | None) -> str:
            return "-" if not x else f"{x['mean']:+.2f}" + ("" if x["sd"] is None else f" +- {x['sd']:.2f}")

        for p in co["poses"]:
            off = "; ".join(f"{o['what']} {o['mean']:+.2f}: {o['points_at']}" for o in p["off_zero"]) or "-"
            L.append(f"| {p['pose']} | {p['holds']} | {p['s']:.0f} | {ms(p.get('corr_nose_up'))} | {ms(p.get('corr_roll'))} | "
                     f"{ms(p.get('off_nose_up'))} | {ms(p.get('off_roll'))} | {off} |")
        if not co["poses"]:
            L.append("no held pose in these recordings")
    if "poses" in sections and "poses" in d:
        po = d["poses"]
        L += ["", "every held pose against today's model: each run of a play's frames on one support held "
                  f"{RUN_MIN_S} s or more, measured - model (deg, nose up + / roll right side up +; mean +- spread "
                  "between runs)"]
        if po["poses"]:
            L += ["| move | support | runs | boots | model nose up | model roll | measured - model nose up | roll |",
                  "|---|---|---|---|---|---|---|---|"]

        def mr(x: dict) -> str:
            return f"{x['mean']:+.2f}" + ("" if x["sd"] is None else f" +- {x['sd']:.2f}")

        for p in po["poses"]:
            L.append(f"| {p['move']} | {p['support']} | {p['runs']} | {','.join(map(str, p['boots']))} | "
                     f"{p['model_nose_up']:+.1f} | {p['model_roll']:+.1f} | {mr(p['d_nose_up'])} | {mr(p['d_roll'])} |")
        if not po["poses"]:
            L.append("no held run in these recordings (or no engine-judge to ask)")
    if "rock" in sections and "rock" in d:
        rk = d["rock"]
        L += ["", f"the trot's rock against the model's pendulum ([model.travel] trot_rock_extra_ms {rk['extra_ms']}): "
                  "the tip each diagonal ends with (deg of roll, + toward the front foot in the air)"]
        if rk["groups"]:
            L += ["| build | boots | dir | mm/s | stride mm | swing | lift mm | diagonals | landed mm | tip | spread | "
                  "model | measured - model |", "|---|---|---|---|---|---|---|---|---|---|---|---|---|"]
        for g in rk["groups"]:
            L.append(f"| {g['build']} | {','.join(map(str, g['boots'])) or '-'} | {g['dir']} | {g['speed_mm_s']:.1f} | "
                     f"{g['stride_mm']:.1f} | {g['swing_ticks']} | {g['lift_mm']} | {g['diagonals']} | "
                     f"{g['land_mm']:+.1f} | {g['tip_deg']:+.2f} | {g['tip_sd_deg']:.2f} | {g['model_deg']:+.2f} | "
                     f"{g['off_deg']:+.2f} |")
        if rk["groups"]:
            L.append(f"all groups: {rk['rms_deg']:.2f} deg rms (the feet's catch {rk['catch_deg']:.2f} deg); the 8-tick "
                     f"swing lifting 8 mm: {_f(rk.get('short_rms_deg'))}"
                     + (f", best at trot_rock_extra_ms {rk['short_best_extra_ms']} ({rk['short_best_rms_deg']:.2f} rms)"
                        if "short_best_extra_ms" in rk else ""))
            if "long_mean_off_deg" in rk:
                L.append(f"the longer swings: measured - model {rk['long_mean_off_deg']:+.2f} deg on average "
                         "(worklist \"The trot's rock\")")
        if rk.get("why"):
            L.append(rk["why"])
        if rk.get("few"):
            L.append(f"{rk['few']} diagonals in groups of fewer than {ROCK_MIN} are not counted")
    if "walks" in sections and "walks" in d:
        from kilo.logs import walks

        L += ["", walks.format_report(d["walks"])]
    for b in d.get("unreadable", []):
        L.append(f"unreadable: {b}")
    return "\n".join(L).lstrip("\n")


def main(args: Any) -> int:
    r = collect(args.files)
    d = report(r, fixtures=not args.no_fixtures, spec=Path(args.spec) if args.spec else None)
    if args.json:
        print(json.dumps(d, indent=1, default=str))
    else:
        only = tuple(args.only.split(",")) if args.only else SECTIONS
        print(f"{r.files} recordings, {len(r.plays)} plays, {len(r.charges)} whole boots, {len(r.holds)} held poses, "
              f"{len(r.diagonals)} trot diagonals, {len(r.walks)} walks"
              + (" (and the fixtures' plays)" if not args.no_fixtures else ""))
        print(format_report(d, only))
    return 0
