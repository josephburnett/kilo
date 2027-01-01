"""The measurements the model still lacks (data/plan.toml, kilo.logs.plan): which a recording has answered."""

from __future__ import annotations

import re

import pytest

from kilo.log import DEFAULT_DIR
from kilo.logs import learning, plan
from kilo.protocol import kilo_protocol as P

NOW, BEFORE = P.BODY, P.BODY - 1


def _kept(rows, bodies):
    return learning.Kept(bodies, rows)


def test_the_plan_reads_and_its_items_are_on_the_worklist():
    rows = plan.read(DEFAULT_DIR)
    worklist = (DEFAULT_DIR.parent / "docs" / "known-gaps-worklist.md").read_text()
    there = {int(n) for n in re.findall(r"^(\d+)\. \*\*", worklist, re.M)}
    assert len(rows) > 20
    for r in rows:
        assert r.items and set(r.items) <= there, f"{r.name}: {set(r.items) - there} not on the worklist"
        assert r.do.endswith(".") and not re.search(r"[_`]|\.py|python|\bkrec\b", r.do + r.what), f"{r.name}: said to the owner"


def test_an_answer_counts_only_from_the_body_he_has():
    test = {"of": "PLAY_SHOWS", "where": {"move": "hi", "outcome": "held"}, "n": 2}
    hi = {"move": "hi", "outcome": "held"}
    assert not plan.shown(test, _kept({"PLAY_SHOWS": {30: [hi, hi]}}, {30: BEFORE}))
    assert plan.shown({**test, "any_body": True}, _kept({"PLAY_SHOWS": {30: [hi, hi]}}, {30: BEFORE}))
    assert plan.shown(test, _kept({"PLAY_SHOWS": {40: [hi], 41: [hi]}}, {40: NOW, 41: NOW}))
    assert not plan.shown(test, _kept({"PLAY_SHOWS": {40: [hi], 41: [dict(hi, outcome="fell")]}}, {40: NOW, 41: NOW}))
    assert not plan.shown({**test, "n": 1, "boots": 2}, _kept({"PLAY_SHOWS": {40: [hi, hi]}}, {40: NOW}))


def test_bounds_sums_formats_and_rows_inside_a_row():
    walk = lambda **k: {"rows": [dict({"gait": "walk", "seconds": 5.0, "steer": 0.0}, **k)]}  # noqa: E731
    kept = _kept({"WALK_SHOWS": {40: [walk(), walk(steer=0.5)], 41: [walk(seconds=30.0)]},
                  "BOOT_HOLDS": {40: [{"format": 24, "records": {"SWAY": 10}}], 41: [{"format": 20, "records": {}}]}}, {40: NOW, 41: NOW})
    rows = {"of": "WALK_SHOWS.rows", "where": {"gait": "walk"}}
    assert plan.shown({**rows, "sum": {"seconds": 40}}, kept) and not plan.shown({**rows, "sum": {"seconds": 41}}, kept)
    assert plan.shown({**rows, "where": {"steer": {"least": 0.1}}}, kept) and not plan.shown({**rows, "where": {"steer": {"most": -0.1}}}, kept)
    assert not plan.shown({**rows, "sum": {"seconds": 40}, "from_format": 24}, kept)
    assert plan.shown({"of": "BOOT_HOLDS", "where": {"records.SWAY": {"least": 10}}}, kept)


def test_a_fetch_says_what_it_answered(tmp_path):
    (tmp_path / plan.PLAN).write_text('[his_wave]\nitems = [1]\nwhat = "that he waves"\ndo = "Press A3."\nminutes = 1\nwith = "floor"\nsets = []\n'
                                      'tool = "a look"\nanswered = [{ of = "PLAY_SHOWS", where = { move = "hi" } }]\n')
    before = _kept({}, {40: NOW}).text()
    now = _kept({"PLAY_SHOWS": {41: [{"move": "hi"}]}}, {40: NOW, 41: NOW}).text()
    (line,) = plan.newly(tmp_path, before, now)
    assert "his_wave" in line
    assert plan.newly(tmp_path, now, now) == [] and plan.newly(tmp_path, "", now) == [line]


def test_a_row_that_waits_for_a_stream_nobody_makes_is_refused(tmp_path):
    row = '[x]\nitems = [1]\nwhat = "w"\ndo = "D."\nminutes = 1\nwith = "floor"\nsets = []\ntool = "t"\nanswered = [{ of = "NOTHING" }]\n'
    (tmp_path / plan.PLAN).write_text(row)
    with pytest.raises(ValueError, match="stream of"):
        plan.read(tmp_path)
