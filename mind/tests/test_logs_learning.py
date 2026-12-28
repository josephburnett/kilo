"""The learning stages over his recordings (kilo.logs.learning; [learning] in protocol/streams.toml): what they make is kept and
read back, every learned number has its stage and what it rests on, and data/ holds it."""

from __future__ import annotations

import copy
import importlib
import math
import re
import sys
from pathlib import Path

import pytest

from kilo.log import DEFAULT_DIR
from kilo.logs import bounds, flight, learning
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
from kilo.protocol.kilo_streams import LEARNING

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / "protocol"))
import gen  # noqa: E402  protocol/gen.py


@pytest.fixture(scope="module")
def spec():
    return gen.load_spec()


def refused(spec, change) -> str:
    s = {**spec, "learning": copy.deepcopy(spec["learning"]), "evidence": copy.deepcopy(spec["evidence"])}
    change(s)
    with pytest.raises(gen.SpecError) as e:
        gen.check_learning(s)
    return str(e.value)


def test_every_learned_number_has_one_stage(spec):
    assert len(gen.learned_numbers(spec)) > 30
    assert "one stage of [learning] sets" in refused(spec, lambda s: s["learning"].pop("body_fit"))
    assert "one stage of [learning] sets" in refused(spec, lambda s: s["learning"]["rock_fit"].update(sets=["model.travel.*"]))
    assert "no such stream" in refused(spec, lambda s: s["learning"]["need_learn"].update(of=["PLAY_DREAMS"]))
    assert "nothing reads" in refused(spec, lambda s: s["learning"]["rock_fit"].update(of=["WALK_SHOWS"]))
    # What "held" means goes by the watch's bounds: nothing made of it may set one, straight from it or through a stage between.
    assert "was judged" in refused(spec, lambda s: s["learning"]["limits_learn"].update(sets=["limits", "loops.watch.losing_band_deg"]))
    assert "was judged" in refused(spec, lambda s: s["learning"]["play_shows"].update(sets=["loops.watch"]))
    between = {**spec["learning"]["play_shows"], "of": ["PLAY_SHOWS"], "makes": ["PLAY_MORE"]}
    assert "was judged" in refused(spec, lambda s: (between.pop("goes_by", None), s["learning"].update(
        between=between, last={**spec["learning"]["limits_learn"], "of": ["PLAY_MORE"], "sets": ["loops.watch.over_readings"]})))
    assert "no such number" in refused(spec, lambda s: s["learning"]["play_shows"].update(goes_by=["loops.wotch"]))
    assert "by (the stage that sets it)" in refused(spec, lambda s: s["evidence"]["battery.draw"].update(by="turn_learn"))


def test_the_code_a_stage_names_is_there():
    for st in LEARNING.values():
        for p in st.code:
            assert (REPO / p).is_file(), f"{st.name}: {p}"
        if st.fn:
            module, name = st.fn.split(".")
            assert callable(getattr(importlib.import_module(f"kilo.logs.{module}"), name)), st.fn


def test_what_a_boot_shows_is_kept_and_read_back_the_same():
    kept = learning.over_boots([DEFAULT_DIR / "rec-card-b37.krec"])
    assert list(kept.bodies) == [37] and kept.bodies[37] == 2 and not kept.bad
    assert {m for s in LEARNING.values() for m in s.makes} - set(kept.rows) <= {"PLAY_UNDRAWN"}
    again = learning.Kept.read(kept.text())
    assert again.bodies == kept.bodies and again.rows == kept.rows and again.text() == kept.text()


def test_a_number_that_tells_a_boot_left_out_no_better_than_none_is_told():
    e = {"by": "turn_learn", "bodies": [2], "boots": [40, 41, 42], "n": 9, "what": "stretches", "unit": "deg/s"}
    good = {**e, **learning.leaves_middle([4.0, 4.2, 3.8], 4.0)}
    assert good["left_out"] < 0.4 < 3.9 < good["nothing"] and not learning.cautions("x", {k: v for k, v in good.items() if k != "told"})
    # one that is as often one way as the other
    bad = {**e, **learning.leaves_middle([4.0, -4.0, 0.5], 0.0)}
    assert any("no better" in c for c in learning.cautions("x", bad))
    assert any("body he has now" in c for c in learning.cautions("x", {**good, "bodies": [1]}))
    assert any("1 boot" in c for c in learning.cautions("x", {**good, "boots": [40]}))
    # one boot: nothing is left to learn from without it
    assert "left_out" not in learning.leaves_middle([4.0], 4.0)


def test_worse_is_by_more_than_its_own_spread():
    was = {"left_out": 1.0, "left_out_sd": 0.3}
    assert not learning.worse({"left_out": 1.0 + 0.3 * P.LOOP_EVIDENCE_WORSE_SDS}, was)
    assert learning.worse({"left_out": 1.01 + 0.3 * P.LOOP_EVIDENCE_WORSE_SDS}, was)
    assert not learning.worse({"left_out": 9.0}, None) and not learning.worse({}, was)


@pytest.mark.parametrize("boot", (38, 44))
def test_the_bounds_stand_to_the_residuals_of_a_real_boot(boot):
    """Boots 38 (standing and lying) and 44 (full of moves): a bound is passed when the farthest residual lies past it, and
    lying about the pack is well within the run card's."""
    (s,) = [s for _, s in flight.boots([DEFAULT_DIR / f"rec-card-b{boot}.krec"])]
    of = {r["number"]: r for r in bounds.leaves(s)}
    pack = of["loops.card.pack_off_mv"]
    assert pack["n"] > 1000 and (pack["past"] > 0) == (pack["most"] > P.LOOP_CARD_PACK_OFF_MV)
    assert boot != 38 or pack["most"] < P.LOOP_CARD_PACK_OFF_MV
    for r in of.values():
        assert 0 <= r["past"] <= r["n"] and r["usual"] <= r["most"] and math.isfinite(r["most"])
        assert re.fullmatch(r"loops(\.[a-z_]+){2}", r["number"])


def test_the_evidence_in_the_spec_is_of_boots_that_are_kept():
    kept = learning.Kept.read((DEFAULT_DIR / learning.KEPT).read_text())
    rows = kilo_spec.load()["evidence"]
    assert {"limits.plays", "battery.draw", "battery.pack", "model.travel.trot_yaw_dps", "sources.gyro.lag_ms"} <= set(rows)
    for k, e in rows.items():
        assert set(e["boots"]) <= set(kept.bodies) and set(e["bodies"]) == {kept.bodies[b] for b in e["boots"]}, k
