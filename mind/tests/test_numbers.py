"""How much of the model is measured (kilo.numbers), from the standings the generator holds every number to."""

from __future__ import annotations

import functools
import tomllib
from collections import Counter
from pathlib import Path

import pytest

from kilo import core, numbers, typed
from kilo.log import DEFAULT_DIR
from kilo.logs import flight
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
from kilo.protocol.kilo_streams import LEARNING


def test_the_table_counts_every_number_once():
    rows = numbers.counts()
    total = sum(rows.values(), Counter())
    assert sum(total.values()) == len(P.STANDING) and total == Counter(word for word, _ in P.STANDING.values())
    assert rows["loops.still"]["MEASURED"] >= 3 and rows["battery"]["LEARNED"] > 10
    # of the stages' budgets only what a slice of a move costs has been seen on Kilo
    assert {k for k, (word, _) in P.STANDING.items() if k.startswith("stages.") and word == "MEASURED"} == {"stages.move_make.budget_us", "stages.move_predict.budget_us"}


def test_every_chosen_number_is_found_by_its_item(capsys):
    for key, (word, _) in P.STANDING.items():
        assert word != "CHOSEN" or numbers.items(key), key
    assert numbers.main(["item", "204"]) == 0
    assert capsys.readouterr().out.split()[0] == "stages.arbiter.budget_us"
    assert numbers.main(["loops.nothing"]) == 1


def test_every_chosen_number_waits_for_a_run_the_laptop_or_nothing_planned():
    """The account is whole, and data/plan.toml names only numbers there are."""
    of = numbers.chosen()
    told = [k for by in of.values() for keys in by.values() for k in keys]
    assert sorted(told) == sorted(k for k, (word, _) in P.STANDING.items() if word == "CHOSEN")
    learned = {k for s in LEARNING.values() for k in s.sets}
    spec = kilo_spec.load()["sources"]  # (an offset nobody measured has no number yet)
    for r in numbers.rows():
        for p in (*r.sets, *r.records):
            assert any(kilo_spec.named(k, [p]) or k.startswith(p + ".") for k in P.STANDING) or p in learned or any(p.startswith(k) for k in learned) \
                or (p.startswith("sources.") and p.split(".")[2].split("_")[0] in spec[p.split(".")[1]]["says"]), \
                f"plan: {r.name}: {p}: no number"
    assert numbers.waits_for("stages.arbiter.budget_us") == ("set", ["first_seconds"])
    assert numbers.waits_for("loops.fit.ridge")[0] == "laptop" and numbers.waits_for("loops.walk.gate_deg")[0] == "recorded"


# ---- the numbers typed in the code (kilo.typed, protocol/typed.toml) ----------------------------------------------

def test_no_number_is_typed_that_is_not_on_the_list():
    assert typed.differences(typed.found(), typed.listed()) == []


def test_the_scan_finds_what_it_says_and_a_change_of_a_listed_file():
    cpp = ('constexpr uint64_t kWaitUs = 6000000;  // 7 in a comment\n  if (tilt > 12) return;\n  double level = 0.8;\n  x *= (real)0.9;\n'
           '  for (int leg = 0; leg < 4; leg++) f("5 > 6", 0xFF);\n  worst = 1e9;\n  if (n == 1) go(ticks(20));\n')
    assert list(typed.in_cpp(cpp)) == [(1, 6000000), (2, 12), (3, 0.8), (4, 0.9)]
    assert [v for _, v in typed.in_python("WAIT_S = 5.0\ndef f(n=12):\n    return n > 3 or n < -40 or n * 0.25 or g(7)\n")] == [5, 12, 40, 0.25]
    table = {"a.cpp": {"sizes": [12], typed.OWED: [0.8]}}
    assert typed.differences({"a.cpp": [(1, 12.0), (2, 0.8)]}, table) == []
    assert len(typed.differences({"a.cpp": [(1, 13.0), (2, 0.8)]}, table)) == 2  # (the new one, and the one that is gone)
    assert len(typed.differences({"b.cpp": [(1, 5.0)]}, table)) == 3
    # made anew, a new literal has no reason, in a listed file or another, and fails until it is given one
    have = {"a.cpp": [(1, 12.0), (2, 0.8), (3, 12.0)], "b.cpp": [(1, 5.0)]}
    made = tomllib.loads(typed.written(have, table, "# head"))
    assert made == {"a.cpp": {"sizes": [12], "owed": [0.8], "": [12]}, "b.cpp": {"": [5]}}
    assert len(typed.differences(have, made)) == 2
    made["a.cpp"]["a second size"], made["b.cpp"]["steps"] = made["a.cpp"].pop(""), made["b.cpp"].pop("")
    assert typed.differences(have, made) == [] and tomllib.loads(typed.written(have, made, "# head")) == made


def test_no_folder_is_left_out():
    seen = {str(Path(p).parent) for p in typed.files()}
    assert {"kernel/mind/flash", "kernel/mind/net", "kernel/mind/third_party/monocypher", "mind/kilo/tools", "mind/kilo/link"} <= seen


# ---- another number reaches the code ------------------------------------------------------------------------------

def test_a_built_in_number_is_refused_with_why():
    ok = core.lib().kc_numbers_ok
    for key in ("postures.stand.angles.3", "loops.walk.weight_horizon_ticks", "loops.card.near_deg"):
        with pytest.raises(ValueError, match="cannot be set"):
            core.with_numbers({key: 1}, ok)
    with pytest.raises(ValueError, match="no number"):
        core.with_numbers({"loops.no.such": 1}, ok)
    assert core.with_numbers({"loops.eyes.flashes": 5, "loops.rear_up.tuck_deg.1": 3}, ok) == 1


@functools.cache
def _boot(numbers: tuple[tuple[str, float], ...] = ()) -> list[dict]:
    return flight.load(DEFAULT_DIR / "rec-card-b44.krec").rec.moves(dict(numbers))


@pytest.mark.parametrize("key, value, shows", [("loops.change.rate_deg_per_tick", 1.5, "same_times"), ("loops.foresee.share_mm", 0.1, "edge_mm"),
                                              ("loops.watch.com_uncertain_mm", 9.0, "tip_shift")])
def test_another_number_makes_the_recorded_plays_otherwise(key, value, shows):
    """The makers, the rest finder and the predictor work on the numbers they are given."""
    assert [p[shows] for p in _boot(((key, value),))] != [p[shows] for p in _boot()]
