"""One record in words: what the mind decided and what befell him, a line each, for whoever reads it as it happens
(`kilo log --host`), in a saved boot's log read later (`kilo log --previous`, `kilo record decode --log`) and in the reports
of a boot (kilo.logs.boot, kilo.logs.decode). The mind composes no sentence of what a record holds; this is the one place
that does.

    rows(s)          (t_us, kind, row) of every record shown live, in the order they were made: a row is the record's fields, each in
                     its unit, its enums by name, and its texts; an EVENT of the board's is a row of kind EVENT
    line(kind, row)  the row in words; None: nothing in it for a person (a request granted)
    view(s)          a boot's log: the mind's own lines and, marked R, those rows in words, as they are shown live

A line is for a person and may change: tools and tests read the rows.
"""

from __future__ import annotations

import math
from typing import Any, Callable

import numpy as np

from kilo.core import recording
from kilo.core.recording import joint_travel
from kilo.logs import flight, proto2
from kilo.protocol import kilo_protocol as P
from kilo.protocol.kilo_streams import STREAMS

KINDS = tuple(dict.fromkeys(s.record for s in STREAMS.values() if s.live and not s.msg))


def named(kind: str, r: dict[str, Any]) -> dict[str, Any]:
    """A record's row with its enums by name (a number no enum has, from another build, as it is)."""
    out = dict(r)
    for k, e in P.RECORD_ENUMS.get(kind, {}).items():
        if out[k] in e._value2member_map_:
            out[k] = e(out[k]).name
    return out


def rows(s: flight.Stream) -> list[tuple[int, str, dict[str, Any]]]:
    """(A record the reader made of an older recording's line is not one: the line itself is there.)"""
    out = []
    items = s.rec.items
    made = items["flags"] & recording.MADE != 0
    for kind in KINDS:
        out += [(n, r["t_us"], kind, named(kind, r)) for n, r in zip(np.flatnonzero(items["kind"] == P.WalkRecord[kind]).tolist(), s.rec.records(kind))
                if not made[n]]
    # the board's EVENTs but the keys (each is a KEY of the mind's)
    at = np.flatnonzero((items["kind"] == P.WalkRecord.RX) & (items["msg"] == P.MsgId.EVENT) & ~made).tolist()
    for n, f in zip(at, (f for f in (s._whole or s).frames if f.direction == "rx" and f.type == P.MsgId.EVENT)):
        if isinstance(f.msg, P.Event) and f.msg.code != P.EventCode.IR_KEY:
            out.append((n, f.t_us, "EVENT", {"code": proto2.event_name(f.msg.code), "arg": f.msg.arg}))
    return [(t, kind, row) for _, t, kind, row in sorted(out, key=lambda x: x[0]) if s._lo <= t <= s._hi]


def low(name: Any) -> str:
    return str(name).lower().replace("_", " ")


def _because(why: str) -> str:
    return f": {why}" if why else ""


def _reason(r: dict[str, Any]) -> str:
    """Why, by the record's code, and its own words."""
    code = "" if r["reason"] in ("NONE", "OTHER") else f" ({low(r['reason'])})"
    return code + _because(r["detail"])


def key(r: dict[str, Any]) -> str:
    """What became of a key."""
    return low(r["outcome"]) + _reason(r)


def _key(r: dict[str, Any]) -> str | None:
    if r["outcome"] == "ACCEPTED":  # (its outcome follows)
        return None
    return f"key {r['grid'] or '?'} (0x{r['arg'] & 0xFF:02X}{', ' + r['label'] if r['label'] else ''}): {key(r)}"


def _asker(v: int | str) -> str:
    return low(P.RequestAsker(v).name) if v in P.RequestAsker._value2member_map_ else low(v)


def _request(r: dict[str, Any]) -> str | None:
    who = f"{low(r['what'])} {r['name']} asked by {_asker(r['asker'])}"
    if r["what"] == "RELEASE":
        return None if r["reason"] == "NONE" else f"{r['name']} of {_asker(r['asker'])} ended{_reason(r)}"
    return None if r["accepted"] else f"{who}: refused{_reason(r)}"


def _sight_session(r: dict[str, Any]) -> str:
    if r["event"] == "BEGAN":
        return f"sight session: every picture is recorded for {r['for_s']} s"
    return f"sight session over ({low(r['event'])}) after {r['for_s']} s, {r['pictures']} pictures"


def _sight_use(r: dict[str, Any]) -> str:
    by = low(r["by"]).replace("|", " and ") if r["by"] not in (0, "0", "") else ""
    return f"sight in use ({by}): pictures are recorded" if by else f"sight no longer in use ({low(r['why'])}): no picture is recorded"


def _map_file(r: dict[str, Any]) -> str:
    holds = f"{r['keys']} keyframes, {r['landmarks']} landmarks"
    return {"NONE": "map: the card has none, he begins a new one", "LOADED": f"map: the card's is his ({holds}); he is somewhere in it",
            "OTHER_VERSION": "map: the card's is of another version: set aside, he begins a new one",
            "DAMAGED": "map: the card's is damaged: set aside, he begins a new one", "SAVED": f"map saved on the card ({holds})",
            "NO_CARD": "map: no card to read one from, he begins a new one", "SAVE_FAILED": "map NOT saved: the card did not take it", "CLEARED": "map forgotten: he begins a new one",
            "LOAD_FAILED": "map: the card's was not taken in (the estimator's core stopped): set aside, no map in this boot"}[r["event"]]


def _core_fault(r: dict[str, Any]) -> str:
    core = {2: "sight's core", 3: "the core that works out where he is"}.get(r["core"], f"core {r['core']}")
    stage = P.Stage(r["stage"]).name.lower() if r["stage"] in P.Stage._value2member_map_ else "no stage"
    how = {"HUNG": f"a turn of its work did not end in {r['ms']} ms", "NOT_STARTED": "it did not start"}.get(r["kind"], f"{low(r['kind'])} at 0x{r['pc']:x}")
    return f"{core} has FAILED ({how}, in {stage}): nothing runs on it until the next start; all else goes on"


def _exposure_set(r: dict[str, Any]) -> str | None:
    """What came of setting the camera's exposure: said when it did not go as asked (each picture's is in EXPOSURE)."""
    return {"REFUSED": f"camera: the sensor did not answer the exposure asked ({r['tries']} writes so far)",
            "DIFFERS": f"camera: the sensor read back another exposure than asked ({r['tries']} writes so far)",
            "GAVE_UP": "camera: the mind has given up setting the exposure: the sensor chooses it until the next start",
            "OWN_LEFT": "camera: the sensor chooses the exposure"}.get(r["result"])


def _act(r: dict[str, Any]) -> str:
    """What the exploring mode did (kernel/mind/behaviour/explore.h)."""
    what = low(r["act"])
    return {"MODE_ON": "exploring: begun", "MODE_OFF": "exploring: ended" + (f" ({low(r['reason'])})" if r["reason"] not in (0, "NONE") else ""), "ASKED": "exploring: a look around asked for",
            "BEGAN": f"exploring: {what}",
            "DONE": f"exploring: {what} done in {r['took']:.1f} s: {r['expected'] + r['off']:.0f} cells' worth more known, {r['expected']:.0f} expected",
            "REFUSED": f"exploring: {what} refused ({low(r['reason'])})", "STOPPED": f"exploring: {what} stopped by another",
            "TIMEOUT": f"exploring: {what} given up: it took too long",
            "UNSAFE": f"exploring: {what} not done: the floor he knows from where he stands does not hold his feet for it",
            "STALE": f"exploring: {what} stopped: where he is was told too long ago", "LOST": f"exploring: {what} stopped: he does not know where he is",
            "JUMPED": f"exploring: {what} stopped: his place was moved under him"}[r["event"]]


def _off_feet(r: dict[str, Any]) -> str:
    """What moves him that his steps do not explain (kernel/mind/state/reading.h OffFeet)."""
    return {"NONE": "on his own feet again", "FALL": "off his feet: a fall", "HAND": "off his feet: a hand has him", "PLAY": "off his feet: a trick or a get-up plays",
            "LIMP": "off his feet: his servos are off", "POSED": "sitting, or on his way to it or back, by a posture of his own: his feet stay where they stand"}[r["by"]]


def _guard(r: dict[str, Any]) -> str:
    at = "nothing seen" if r["range"] < 0 else f"{r['range']} mm"
    if r["event"] == "SWITCHED":
        return f"guard: switched {'on' if r['on'] else 'off'}"
    if r["event"] == "ZONE":
        return f"guard: into {low(r['zone'])} at {at}"
    return f"guard: {low(r['action'])} at {at}, {low(r['zone'])}" + "".join(f", {k} {r[k]}" for k in ("why", "gait") if r[k])


def _intent(r: dict[str, Any]) -> str:
    to = f"to {low(r['goal'])}: "
    if r["event"] == "GAVE_UP":
        return to + f"gave up as {low(r['state'])} after {r['steps']} steps: {r['why']}"
    return to + f"{low(r['event'])}, {low(r['state'])}" + _because(r["why"])


def _step(r: dict[str, Any]) -> str:
    what = f"step {r['step']} ({r['move'] or 'the board'}) "
    if not r["ended"]:
        return what + f"from {low(r['state'])} to {low(r['to'])}"
    return what + f"ended {low(r['state'])}" + ("" if r["state"] == r["to"] else f", meant {low(r['to'])}")


def _get_up(r: dict[str, Any]) -> str:
    return f"get-up try {r['try_n']} over his {'left' if r['left'] else 'right'} side: " + (
        ("up" if r["up"] else "not up") if r["judged"] else
        f"{r['start']} deg to go, {r['best']} at best; still {r['still']}, catch {r['catch']} +{r['catch_wait']} ms")


def _way_tips(r: dict[str, Any]) -> str:
    return (f"{low(r['state'])} to {low(r['to'])}: {r['tried']} ways tip him, the best tips him onto his {r['point']} in frame {r['frame']}"
            + ("" if r["shift"] == "NONE" else f" with his weight {r['off']:g} mm {low(r['shift'])}") + ("; none that keeps his weight inside holds: the least bad is taken" if r["none"] else ""))


def _travel(r: dict[str, Any]) -> str:
    return f"joint past its travel: {r['move']} frame {r['frame']}: joint {r['joint']} asked {r['asked']} deg, reaches {r['reached']:g}"


def _settled(r: dict[str, Any]) -> str:
    held = f"after {r['waited_ms'] / 1000:.1f} s, {r['failed']} of {r['compared']} readings failed against the accelerometer"
    off = f", the last by {r['off_pitch'] / 256:+.1f} deg pitch, {r['off_roll'] / 256:+.1f} roll" if r["failed"] else ""
    return "attitude: " + {
        "WAITS": "waited for: the motion sensor has just started",
        "AGREED": f"to be believed {held}{off}",
        "TAKEN": f"never confirmed, taken as it is {held}{off}",
        "PROVEN": f"confirmed after all {held}{off}",
        "UNSEEN": "believed, not confirmed: nobody saw how the board's wait ended",
        "FAULT": "NOT to be believed: the motion sensor has FAILED; he only lies down",
    }.get(r["how"], low(r["how"]))


def _posture(r: dict[str, Any]) -> str:
    return f"he is {low(r['state'])}: pitch {r['pitch']:+.1f}, roll {r['roll']:+.1f}, asked {low(r['asked'])}"


def _pack(r: dict[str, Any]) -> str:
    return f"{r['move']} refused for the battery: {r['mv']} mV{' at rest' if r['at_rest'] else ''}, needs {r['need_mv']} ({r['plays']} plays)"


def _silence(r: dict[str, Any]) -> str:
    why = {"PASS": f"{r['part'] or 'a pass'} took {r['part_ms']} ms", "FLASH": "the board was being flashed",
           "UPDATE": "a kernel update was writing the card", "RUNNER": "the behaviour runner stood still"}.get(r["why"], low(r["why"]))
    return f"the board heard NOTHING of the mind for {r['ms'] / 1000:.2f} s: {why}"


CHANGE_REFUSED = (P.HostResultCode.BUSY, P.HostResultCode.NOT_LYING)  # what a CHANGE is refused with
CHANGES = {"FLASH": "flashing the board", "UPDATE": "writing a new kernel to his card"}


def change(what: str, code: str, why: str = "", as_he_is: bool = False) -> str:
    """The board flashed or a kernel written (enum change_what), as it begins or is refused (enum host_result_code): the
    record's words, and what `kilo update` and `kilo flash` say when the mind refuses them."""
    if code == "OK":
        return f"{CHANGES[what]}: begins, the mind silent to the board meanwhile" + (", whether he lies or not (forced)" if as_he_is else "")
    return f"{CHANGES[what]}: refused ({low(code)})" + _because(why or ("he must lie first: the board is left alone meanwhile" if code == "NOT_LYING" else ""))


# No board heard, and nothing says he is up (enum lies of LYING).
NO_BOARD = {P.Lies.NOT_HEARD: "no board is heard, so whether he lies is not known: going on, for a board without firmware that works is mended this way",
            P.Lies.LOST_LYING: "the board is not heard any more; he lay when it last was: going on"}


def not_lying(why: str) -> str:
    """Why he does not lie though it was asked (enum key_reason of LYING and MAINTENANCE_STATUS)."""
    return {"STOPPED": "A7 stopped him on the way down", "OTHER": "nothing is laying him down",
            "FALLEN": "he has fallen and lies on a side, his back or his end",
            "NO_BODY": "his board fell silent while he was up, and he may still be: look at him, and if he lies, again with --as-he-is"}.get(why, f"lying down was refused ({low(why)})")


def _landing(r: dict[str, Any]) -> str:
    return f"he came down hard: turning {math.hypot(r['rate_pitch'], r['rate_roll']):.0f} deg/s, then {r['jolt']:.1f} g"


def _event(r: dict[str, Any]) -> str | None:
    if r["code"] in ("POSE_REACHED", "BOOT") or (r["code"] == "STREAM_STOPPED" and r["arg"] == 0):
        return None  # (as planned; a start says itself: HELLO, SETTLED)
    if r["code"] == "JOINT_TRAVEL":
        joint, cut = joint_travel(r["arg"])
        return f"board: joint {joint} stopped at the end of its travel, {cut:+.1f} deg short"
    return f"board: {low(r['code'])}" + (f" {r['arg']}" if r["arg"] else "")


WORDS: dict[str, Callable[[dict[str, Any]], str | None]] = {
    "KEY": _key, "REQUEST": _request, "GUARD": _guard, "INTENT": _intent, "INTENT_STEP": _step, "GET_UP": _get_up,
    "WAY_TIPS": _way_tips, "TRAVEL": _travel, "SETTLED": _settled, "HARD_LANDING": _landing, "POSTURE": _posture, "PACK_REFUSAL": _pack, "SILENCE": _silence, "EVENT": _event,
    "SIGHT_SESSION": _sight_session, "SIGHT_USE": _sight_use, "MAP_FILE": _map_file, "ACT": _act, "OFF_FEET": _off_feet, "CORE_FAULT": _core_fault, "EXPOSURE_SET": _exposure_set,
    "START": lambda r: None,
    "PLAY_BEGIN": lambda r: f"plays {r['trick']}{', mirrored' if r['mirror'] else ''}",
    "PLAY_STOP": lambda r: f"{r['trick']} stopped ({low(r['cause'])}{', OFF BALANCE' if r['off_balance'] else ''})" + _because(r["why"]),
    "PLAY_END": lambda r: f"{r['trick']} {low(r['reason'])} after {r['elapsed_ms'] / 1000:.1f} s" + _because(r["why"]),
    "WALK_GOAL": lambda r: f"walk {low(r['step'])}: {r['gait']} {low(r['direction'])}",
    "WALK_END": lambda r: "walk ended" + _because(r["reason"]),
    "MEASURE_END": lambda r: f"self-measurement ended ({low(r['reason'])})" + _because(r["why"]),
    "PERCEPT": lambda r: "he perceives " + " ".join(x for x in (low(r["percept"]), low(r["direction"]).replace("none", "")) if x),
    "SIGNAL": lambda r: f"eyes: {low(r['name'])}" + _because(r["why"]),
    "SOUND": lambda r: f"sound {r['name']}" + _because(r["why"]),
    "TRICK_CHOICE": lambda r: f"random trick {r['trick']} {low(r['event'])}" + _because(r["why"]),
    "CHOICE": lambda r: f"behaviour: {low(r['chosen'])}" + _because(r["reason"]),
    "CHANGE": lambda r: change(r["what"], str(r["code"]), r["why"], bool(r["as_he_is"])),
    "RESTART": lambda r: f"restart asked by {low(r['by'])}{', at rest first' if r['rest'] else ''}",
}


def line(kind: str, row: dict[str, Any]) -> str | None:
    return WORDS[kind](row)


class Teller:
    """The rows of one stretch in turn: line(), and what he is only when it is another than he was last said to be (a POSTURE
    is recorded also when only what was asked of him changed)."""

    def __init__(self) -> None:
        self.state = ""

    def line(self, kind: str, row: dict[str, Any]) -> str | None:
        if kind == "POSTURE":
            if row["state"] == self.state:
                return None
            self.state = row["state"]
        return line(kind, row)


def stamped(ms: int, tag: str, text: str) -> str:
    """A line of the log as it is shown: the mind's time, the line's level or R (a record), the text."""
    return f"{ms // 1000:6d}.{ms % 1000:03d} {tag} {text}"


def shows_records(level: int) -> bool:
    """Whether a log shown from this level on has the records among its lines (warn and above: the mind's lines alone)."""
    return level <= P.LogLevel.INFO


def view(s: flight.Stream | None, saved: flight.Stream | None = None, level: int = P.LogLevel.DEBUG) -> list[str]:
    """A boot's log as `kilo log --host` shows it: s, its recording (None: there is none), whose uptimes are the log's
    (flight.on_log_clock). saved: the text log saved with it (flight.of_log), whose lines then stand for the recording's: it
    has those from before the recorder began, and not the counters of every second (its lines of metrics, M, are not the log's)."""
    lines: list[tuple[int, str, str]] = []
    if saved is not None:
        lines = [(g.t_us // 1000, g.tag, g.text) for g in saved.logs if level <= g.level <= P.LogLevel.ERROR]
    elif s is not None:
        lines = [(s.log_ms(g.t_us), g.tag, g.text) for g in s.logs if g.level >= level]
    if s is not None and shows_records(level):
        teller = Teller()
        told = ((t, teller.line(kind, row)) for t, kind, row in rows(s))
        lines += [(s.log_ms(t), "R", text) for t, text in told if text]
    return [stamped(*x) for x in sorted(lines, key=lambda x: x[0])]
