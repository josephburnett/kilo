"""How much of the model is measured (kilo.numbers), from the standings the generator holds every number to."""

from __future__ import annotations

from collections import Counter

from kilo import numbers
from kilo.protocol import kilo_protocol as P


def test_the_table_counts_every_number_once():
    rows = numbers.counts()
    total = sum(rows.values(), Counter())
    assert sum(total.values()) == len(P.STANDING) and total == Counter(word for word, _ in P.STANDING.values())
    assert rows["loops.still"]["MEASURED"] >= 3 and rows["battery"]["LEARNED"] > 10 and rows["stages"]["MEASURED"] == 0


def test_every_chosen_number_is_found_by_its_item(capsys):
    for key, (word, _) in P.STANDING.items():
        assert word != "CHOSEN" or numbers.items(key), key
    assert numbers.main(["item", "204"]) == 0
    assert capsys.readouterr().out.split()[0] == "stages.arbiter.budget_us"
    assert numbers.main(["loops.nothing"]) == 1
