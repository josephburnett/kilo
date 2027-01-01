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
from kilo.logs import bounds, flight, learning, scores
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
    assert "one stage of [learning] sets" in refused(spec, lambda s: s["learning"]["limits_learn"].update(sets=["model.travel.*"]))
    assert "no such stream" in refused(spec, lambda s: s["learning"]["need_learn"].update(of=["PLAY_DREAMS"]))
    assert "nothing reads" in refused(spec, lambda s: s["learning"]["limits_learn"].update(of=["WALK_SHOWS"]))
    # What "held" means goes by the watch's bounds: nothing made of it may set one, straight from it or through a stage between.
    assert "was judged" in refused(spec, lambda s: s["learning"]["limits_learn"].update(sets=["limits", "loops.watch.losing_band_deg"]))
    assert "was judged" in refused(spec, lambda s: s["learning"]["play_shows"].update(sets=["loops.watch"]))
    between = {**spec["learning"]["play_shows"], "of": ["PLAY_SHOWS"], "makes": ["PLAY_MORE"]}
    assert "was judged" in refused(spec, lambda s: (between.update(goes_by=[]), s["learning"].update(
        between=between, last={**spec["learning"]["limits_learn"], "of": ["PLAY_MORE"], "sets": ["loops.watch.over_readings"]})))
    assert "no such number" in refused(spec, lambda s: s["learning"]["play_shows"].update(goes_by=["loops.wotch"]))
    assert "by (the stage that sets or tells it)" in refused(spec, lambda s: s["evidence"]["battery.draw"].update(by="turn_learn"))


def test_the_code_a_stage_names_is_there():
    for st in LEARNING.values():
        for p in st.code:
            assert (REPO / p).is_file(), f"{st.name}: {p}"
        if st.fn:
            module, name = st.fn.split(".")
            assert callable(getattr(importlib.import_module(f"kilo.logs.{module}"), name)), st.fn


def names(patterns, number) -> bool:
    return bool(gen.kilo_spec.goes_by(patterns, [number]))


def test_a_stage_names_the_numbers_its_code_reads(spec):
    """What a stage reads and does not say would leave its rows stale unseen. Its C++ says a number by its table; a stage that runs
    the mind's own stages over the recording reads theirs."""
    tables = lambda files: {t.lower() for f in files for t in re.findall(r"\bloops\.([a-z_]+)\b|\bKILO_LOOP_([A-Z]+(?:_UP|_FACE)?)_", f.read_text())  # noqa: E731
                            for t in t if t and t.lower() in spec["loops"]}
    flat = gen.kilo_spec.flat(spec)
    mind = tables(p for d in ("state", "perception", "power", "cross", "watch") for p in (REPO / "kernel/mind" / d).glob("*.*")) - {"sleep"}
    for st in LEARNING.values():
        if not st.fn:
            continue
        code = [q for p in st.code if p.endswith(".cpp") for q in (REPO / p, (REPO / p).with_suffix(".h")) if q.exists()]
        reads = tables(code) | (mind if st.name in ("pack_sags", "pack_charges", "walk_shows", "source_lags", "loop_leaves", "gain_tries") else set())
        lost = [t for t in reads if not any(names(st.goes_by, f"loops.{t}.{k}") for k in spec["loops"][t] if f"loops.{t}.{k}" in flat)]
        assert not lost, f"{st.name}: goes_by: {lost}"


def test_only_the_stages_whose_inputs_changed_are_run_again(tmp_path):
    """A boot learned twice from the same runs nothing; the servos' answer changed runs those that go by it and nothing else; the
    boot's recording changed runs them all."""
    rec = tmp_path / "rec-card-b37.krec"
    raw = (DEFAULT_DIR / rec.name).read_bytes()
    rec.write_bytes(raw)
    text = kilo_spec.LEARNED.read_text()
    other = text.replace("servo_tau_ms = 70\n", "servo_tau_ms = 71\n", 1)
    assert other != text
    stages = [s for s in LEARNING.values() if s.over == "boot" and s.name not in ("body_tries", "gain_tries")]

    def run(learned, was, known):
        learner = learning.Learner(learned, known)
        kept = learning.over_boots([tmp_path], learned, [s.name for s in stages], learner, was)
        return kept, learner
    first, learner = run(text, learning.Kept(), "")
    assert set(learner.ran) == {s.name for s in stages}
    same, again = run(text, learning.Kept.read(first.text()), learner.text())
    assert not again.ran and same.text() == first.text()
    _, turned = run(other, same, learner.text())
    theirs = {s.name for s in stages if names(s.goes_by, "model.servo_tau_ms")}
    assert set(turned.ran) == theirs and 0 < len(theirs) < len(stages)
    assert [why for of in turned.ran.values() for why in of] == ["number model.servo_tau_ms changed"] * len(theirs)
    rec.write_bytes(raw[:len(raw) // 2])
    _, cut = run(text, same, learner.text())
    assert set(cut.ran) == {s.name for s in stages}


def test_what_a_boot_shows_is_kept_and_read_back_the_same():
    kept = learning.over_boots([DEFAULT_DIR / "rec-card-b37.krec"])
    assert list(kept.bodies) == [37] and kept.bodies[37] == 2 and not kept.bad
    assert {m for s in LEARNING.values() for m in s.makes} - set(kept.rows) <= {"PLAY_UNDRAWN", "NECK_TURNS", "FLOOR_ECHOES"}  # (no picture in that boot says a neck, and no look down the floor's echo)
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
    of = {"boots": [40, 41], "bodies": [2]}
    was = {**of, "left_out": 1.0, "left_out_sd": 0.25}
    assert not learning.ruled({**of, "left_out": 1.0 + 0.25 * P.LOOP_EVIDENCE_WORSE_SDS}, was).worse
    assert learning.ruled({**of, "left_out": 1.01 + 0.25 * P.LOOP_EVIDENCE_WORSE_SDS}, was).worse
    assert not learning.ruled({**of, "left_out": 9.0}).worse and not learning.ruled(of, was).worse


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


def test_a_scored_number_s_row_is_of_the_values_tried():
    """Boot 42 lay and stood: what the pack's following leaves of it with each value; the model's value is the middle one."""
    (s,) = [s for _, s in flight.boots([DEFAULT_DIR / "rec-card-b42.krec"])]
    rows = {r["number"]: r for r in scores.tries(s)}
    r = rows["loops.battery.follow_s"]
    assert r["at"] == [P.LOOP_BATTERY_FOLLOW_S * x for x in P.LOOP_SCORE_TRIED] and len(set(r["n"])) == 1 and r["n"][0] > 1000
    assert len(set(r["square"])) == len(r["square"])   # (each value ran the stage by itself)
    assert not any(k.startswith("model.sway") for k in rows)  # (he did not walk)


def test_the_evidence_in_the_spec_is_of_boots_that_are_kept():
    kept = learning.Kept.read((DEFAULT_DIR / learning.KEPT).read_text())
    rows = kilo_spec.load()["evidence"]
    assert {"limits.plays", "battery.draw", "battery.pack", "model.travel.trot_yaw_dps", "sources.gyro.lag_ms"} <= set(rows)
    for k, e in rows.items():
        assert set(e["boots"]) <= set(kept.bodies) and set(e["bodies"]) == {kept.bodies[b] for b in e["boots"]}, k
