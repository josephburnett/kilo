"""The floor's echo as his recordings have it (kilo.logs.floor; kernel/mind/learn/floor.h through the core library): which
boots say a rule and which do not, and what a boot's row holds."""

from __future__ import annotations

from pathlib import Path

import pytest

from kilo.log import DEFAULT_DIR
from kilo.logs import flight, floor
from kilo.protocol import kilo_protocol as P

DATA = Path(DEFAULT_DIR)


def _boot(n: int):
    path = DATA / f"rec-card-b{n}.krec"
    if not path.exists():
        pytest.skip(f"{path.name} is not in data/")
    return flight.load(path)


def test_a_boot_with_looks_down_says_a_rule():
    """Boot 58: he stood with his head down on the wood floor, look after look. Its readings say a rule, with both of its
    numbers, that leaves less of them than a boot's rule may; and the model's own rule is asked about the same readings."""
    s = _boot(58)
    d = floor.asked(s.rec, floor.model_rule())
    row = floor.says(s.rec)
    assert d["readings"] >= P.LOOP_FLOOR_READINGS_MIN and d["looks"] >= 3 and d["looked"] > d["readings"] and d["any"]
    assert d["down_lo"] <= d["down_hi"] and d["under"] >= 0 and d["over"] >= 0
    assert d["left_with_mm"] >= d["left_mm"] - 1e-9  # (no rule leaves less than the fitted one)
    # (the tests' body has another neck than his: which angles the beam had, and so whether the fit is taken, is the live
    # model's to say; here, that a row is what the fit says)
    assert (row is None) == (d["left_mm"] > P.LOOP_FLOOR_LEFT_MOST_MM)
    if row is not None:
        assert row["late"] is not None and (row["answer"] is not None) == bool(d["told_answer"]) and row["readings"] == d["readings"]
    heard = floor.readings(s.rec, floor.model_rule())
    assert len(heard) == d["readings"] and all(r["mm"] > 0 and r["down"] > P.MODEL_SENSOR_ULTRASONIC_FLOOR_TILT_DEG for r in heard)
    # every reading that counts was taken standing: as high as the standing posture has the sensor, not as lying does
    assert min(r["high"] for r in heard) > 55


def test_lying_with_the_head_down_says_nothing():
    """Boot 44: lying, with the board saying the standing posture, the sensor read the floor for seconds. That is not a
    reading taken standing: the stage goes by what the board put out for his legs."""
    s = _boot(44)
    d = floor.asked(s.rec)
    assert d["readings"] == 0 and floor.says(s.rec) is None


def test_the_report_tells_what_was_read():
    r = floor.report(DATA / "rec-card-b58.krec") if (DATA / "rec-card-b58.krec").exists() else pytest.skip("no boot 58")
    text = floor.text(r)
    assert r["by_down"] and sum(b["n"] for b in r["by_down"]) == r["readings"]
    assert text.splitlines()[0] == "rec-card-b58.krec" and len(text.splitlines()) >= 4
