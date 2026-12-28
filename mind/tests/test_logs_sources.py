"""His sources held against each other over his recordings (kilo.logs.sources; kernel/mind/cross, kernel/mind/learn/lag.h).
That made motions with known errors give those errors back is the kernel's own test (test_cross.cpp); here: his boots."""

import copy
import math
import sys
from pathlib import Path

import pytest

from kilo.core import recording
from kilo.logs import flight, sources, stages
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
from built import Tape

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "protocol"))
import gen  # noqa: E402  protocol/gen.py

R = P.WalkRecord


@pytest.fixture(scope="module")
def b44():
    return sources.measure(REPO / "data" / "rec-card-b44.krec")


def test_the_gyro_and_the_attitude_agree_and_so_do_the_keys_and_the_joints(b44):
    r = b44["residuals"]
    for axis in ("tilt pitch", "tilt roll"):
        assert r[axis]["n"] > 400 and abs(r[axis]["middle"]) < 0.1 and r[axis]["spread"] < 0.3, r[axis]
    assert r["joints"]["n"] > 300 and r["joints"]["middle"] == r["joints"]["spread"] == 0
    assert b44["clock"]["rates_unlike"] == 0
    lag = {x["name"]: x for x in b44["lags"]}
    assert abs(lag["gyro roll"]["scale"] - 1) < 0.02 and lag["gyro roll"]["corr"] > 0.99
    assert abs(lag["joints"]["lag_ms"]) < P.TICK_MS / 4 and lag["distance"]["lag_ms"] is None  # (his walks do not tell it)


def test_a_disagreement_is_told_with_its_time(b44):
    """The legs are where their keys say; the head, held elsewhere while a stream plays, is not where the mind has it."""
    off = {x["joint"] for x in b44["disagree"] if x["what"] == "joints"}
    assert off and off <= {"pan", "tilt"}
    assert all(x["t_s"] > 0 and abs(x["off"]) > sources.limits()["joint_deg"] for x in b44["disagree"] if x["what"] == "joints")
    text = sources.report_text(b44)
    assert "DISAGREE" in text and "nan" not in text


def test_the_models_lags_are_the_recordings():
    """(python -m kilo.logs refresh tells the same; here with a few boots, each by itself)"""
    told = kilo_spec.load()["sources"]["gyro"]["lag_ms"]
    for boot in (18, 23, 44):
        rec = recording.Recording(flight.read_file(REPO / "data" / f"rec-card-b{boot}.krec")[1])
        got = [x["lag_ms"] for x in sources.lags(rec) if x["source"] == "gyro" and x["lag_ms"] is not None]
        assert got and all(abs(ms - told) < 5 for ms in got), (boot, got)


def test_the_attitude_agrees_with_the_accelerometer_in_every_posture_recorded_and_its_zeros_are_the_models():
    """What the board's settle test has to go by: the direction agrees within its limit, however long the accelerometer
    has gravity; and with the model's zeros taken off that is one length in all of them."""
    rows = [x for b in (32, 36, 37, 42, 44, 45)
            for x in sources.gravities(recording.Recording(flight.read_file(REPO / "data" / f"rec-card-b{b}.krec")[1]))]
    lies = {x["lies"] for x in rows}
    assert {"LEVEL", "NOSE_UP", "ON_BACK"} <= lies
    many = [x for x in rows if x["n"] >= 10]
    assert many and all(x["off_deg"] < 0.5 < sources.limits()["gravity_deg"] for x in many)
    lengths = {x["lies"]: x["g"] for x in rows if x["n"] >= 4}
    assert lengths["ON_BACK"] - lengths["NOSE_UP"] > 0.03
    zeroed = [x["zeroed_g"] for x in rows if x["n"] >= 4]
    assert max(zeroed) - min(zeroed) < 0.015, zeroed
    zeros, g, left = sources.zeros(rows)
    told = kilo_spec.load()["sources"]["gyro"]["accel_offset_counts"]
    assert abs(zeros[0] - told[0]) < 150 and abs(zeros[2] - told[2]) < 100 and abs(g - 1) < 0.02 and left < 0.01, (zeros, g, left)
    assert sources.zeros(rows[:4]) is None


def rocking(fmt: int, leave_out: int | None = None, wrong: bool = False) -> recording.Recording:
    """He rocks; the recording has what the checks said, or lacks one, or says one wrong."""
    def tape() -> Tape:
        t = Tape()
        t.typed(999_999, R.START, P.RecStart(walk_format=fmt))
        for i in range(400):
            s, w = i * 0.04, 2 * math.pi * 0.7
            t.frame(1_000_000 + 40_000 * i, "rx", P.Telemetry(tick=2 * i, mode=P.Mode.IDLE, roll=round(16 * 10 * math.sin(w * s)),
                                                              rate_roll=round(16 * 10 * w * math.cos(w * s))))
        return t

    out, k = tape(), 0
    for _, at, _, _, made in stages.replay(stages.records(tape().stream().rec)):
        for kind, p in (made or {}).items():
            rec = P.RECORDS[kind][0].unpack(p)
            k += 1
            if k == leave_out:
                continue
            if wrong and kind == R.TILT_RESIDUAL and k > 20:
                rec.roll += 700
            out.typed(at + 1, kind, rec)
    return out.stream().rec


def test_what_he_recorded_of_a_check_is_held_to_what_it_makes_of_the_readings_again():
    def unlike(rec):
        return [u for u in stages.report(rec.blocks_data)["unlike"] if u["record"] in {k.name for k in stages.CHECKS}]

    whole = rocking(P.HOST_WALK_FORMAT)
    n = stages.report(whole.blocks_data)["records"]
    assert n["TILT_RESIDUAL"] == n["TILT_EXPECTED"] > 30 and n["BOARD_CLOCK"] > 10 and not unlike(whole)
    assert not unlike(rocking(19)) and not unlike(rocking(19, leave_out=9))
    (gone,) = unlike(rocking(P.HOST_WALK_FORMAT, leave_out=9))
    assert gone["recorded_replayed"] == {"recorded": (0, 1)}
    assert {u["record"] for u in unlike(rocking(P.HOST_WALK_FORMAT, wrong=True))} == {"TILT_RESIDUAL"}
    worst = sources.residuals(whole)["residuals"]["tilt roll"]["worst"]
    assert abs(worst) < 0.5


def test_a_source_without_its_word_is_refused():
    spec = gen.load_spec()

    def why(change) -> str:
        s = {**spec, "sources": copy.deepcopy(spec["sources"])}
        change(s["sources"])
        with pytest.raises(gen.SpecError) as e:
            gen.check_sources(s)
        return str(e.value)

    assert "camera" in why(lambda s: s.pop("camera"))
    assert "not measured, so it is 0" in why(lambda s: s["camera"].update(lag_ms=70.0))
    assert "says" in why(lambda s: s["gyro"]["says"].pop("lag"))
    assert "name begins with a word" in why(lambda s: s["pi"].update(strength_mv=1.0))
    assert "with its number" in why(lambda s: s["pi"]["says"].update(offset="MEASURED: by nobody"))
