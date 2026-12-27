"""A recorded play run through the mind's own watch (kernel/mind/watch/stages.h, by kilo.engine.watch): its keys
as the frames they were, with what the predictor says of each now, and its readings."""

from __future__ import annotations

from kilo import engine
from kilo.logs import flight
from kilo.logs import watch as W
from kilo.protocol import kilo_protocol as P


def frames_of(p: W.Play) -> list[dict]:
    """The play's kc_watch_frames. down: the rear-up's own way down (kernel/mind/engine/rear.h lands from its
    "lower" on): from the first frame past its stand that the model has less than halfway up."""
    start = p.start or W.start_posture(-p.telemetry[0][1].pitch / 16, p.telemetry[0][1].roll / 16)
    keys, _ = W.predict_keys(p, start)
    asked, _ = W._asked(p, start)
    idx = W._key_frames(p.keys)
    out = []
    for f, (dur, hold, eased, _) in enumerate(W._frames(p.keys)):
        mine = [keys[i] for i in range(len(idx)) if idx[i] == f]
        pitch, roll, _, support, room = mine[-1]
        u, kp, kr = mine[0][2] or (0.0, 0.0, 0.0)
        out.append({"dur": dur, "hold": hold, "eased": eased, "support": support, "pitch": pitch, "roll": roll,
                    "wide": asked[f]["wide"], "knot_u": u, "knot_pitch": kp, "knot_roll": kr, "room": room})
    out[0]["dur"] += p.keys[0].tick - base_of(p) - 1  # the way into the first pose begins with the play
    top = min(range(len(out)), key=lambda f: out[f]["pitch"])
    down = next((f for f in range(top, len(out)) if out[f]["pitch"] > out[top]["pitch"] / 2), len(out))
    for f, v in enumerate(out):
        v["down"] = int(p.name == "rear_up" and f >= down)
        v["dur"], v["hold"] = min(255, v["dur"]), min(255, v["hold"])
    return out


def base_of(p: W.Play) -> int:
    """The body's tick the play's keys count from, unwrapped."""
    return p.keys[0].tick - 1 if p.base_tick is None else W._unwrap(p.base_tick, p.keys[0].tick)


def readings_of(p: W.Play) -> list[tuple[int, int, int, int]]:
    end = p.end_us if p.end_us is not None else 1 << 62
    base = base_of(p)
    return [(W._unwrap(m.tick, base) - base, m.tick, m.pitch, m.roll) for t, m in p.telemetry if p.t_us <= t <= end]


def run(p: W.Play, move: int = int(P.WatchMove.PLAY)) -> list:
    return engine.watch(frames_of(p), readings_of(p), move=move)


def first_stop(seen: list):
    return next((w for w in seen if w.action == int(P.WatchAction.STOP)), None)


def rear_ups(path) -> list[W.Play]:
    return [p for p in W.plays(flight.load(str(path))) if p.name == "rear_up" and p.keys]
