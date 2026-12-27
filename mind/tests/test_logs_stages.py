"""A recording run through the mind's stages again (kilo.logs.stages, kernel/host/core/replay.h). That what he recorded
comes out the same is the kernel's own test (test_record, test_vision, check_sight.py); here: his recordings."""

from pathlib import Path

import pytest

from kilo.logs import flight, stages
from kilo.protocol import kilo_protocol as P

BOOT = Path(__file__).resolve().parents[2] / "data" / "rec-card-b45.krec"


@pytest.fixture(scope="module")
def data() -> bytes:
    return flight.read_file(BOOT)[1]


def test_every_reading_goes_through(data):
    r = stages.report(data)
    assert r["readings"] == len(flight.parse_blocks(data).telemetry())
    assert r["records"]["POSTURE"] and r["records"]["BATTERY"] and r["moved"] == 0  # (the pictures are not here)
    # most of what he recorded is what today's numbers make of it, whatever has been tuned since
    assert len(r["unlike"]) <= 0.2 * sum(r["records"].values())


def test_other_numbers_give_other_beliefs(data):
    r = stages.report(data, {"loops.battery.rested_window_s": 1})
    assert any(u["record"] == "BATTERY" for u in r["unlike"])
    with pytest.raises(ValueError, match="loops.battery.no_such"):
        stages.report(data, {"loops.battery.no_such": 1})


def test_how_still_he_is_is_the_minds_word(data):
    """Each reading by itself: held under both bounds' rates, by the model's numbers."""
    tel = flight.parse_blocks(data).telemetry()
    says = [(bool(r.still_level), bool(r.still_held)) for r in stages.readings(tel)]
    tilt = [max(abs(m.rate_pitch), abs(m.rate_roll)) / 16 for _, m in tel]
    assert says == [(x < P.LOOP_STILL_LEVEL_DPS, x < P.LOOP_STILL_HELD_DPS) for x in tilt] and len(set(says)) == 3
