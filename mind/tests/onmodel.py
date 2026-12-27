"""Made-up readings of a play for the tests: where the mind's watch expects him (the servos' dead time and lag
through the model's path: kernel/mind/tricks/model.h GuardWatch), so a test puts him on the model, or off it by a
number it knows."""

from kilo import engine


def expected(frames: list[dict], ticks, nose_up: float, roll: float) -> list[tuple[float, float]]:
    """(nose up, roll), deg, expected at each tick since the play, which began at ``nose_up`` and ``roll``.
    ``frames``: kilo.engine.watch's (dur, hold, eased, pitch, roll, the knot)."""
    fs = [dict({"support": 0xF, "room": (90.0,) * 4}, **f) for f in frames]
    start = (round(-nose_up * 16), round(roll * 16))
    return [(w.nose_model / 16, w.roll_model / 16) for w in engine.watch(fs, [(t, t, *start) for t in ticks])]
