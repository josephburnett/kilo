"""The evidence of what he has been shown to do (kilo.logs.limits): from recordings whose plays are known, and its text in
learned.toml."""

import json
import subprocess
import sys

import pytest

from kilo import engine
from kilo.logs import flight, learning, limits
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec

DATA = kilo_spec.DIR.parent / "data"
HIND = P.ServoGroup.HIND_SHOULDER
LEVELS = len(P.MODEL_SERVO_LOAD_LEVELS_KGCM)


def evidence(paths, of: int = P.BODY) -> limits.Evidence:
    """The recordings' plays as the mind has them, the loads of the body ``of``."""
    rows, bodies = {}, {}
    for boot, s in flight.boots(paths):
        rows[boot], bodies[boot] = limits.shows(s, of=of), s.rec.says["body"]
    return limits.tally(rows, bodies)


def balance(ev: limits.Evidence, move: str, body: int, design: int, start: str = "STAND") -> dict:
    (row,) = [r for r in ev.plays if (r["move"], r["body"], r["design"], r["from"]) == (move, body, design, start)]
    return row


def test_plays_whose_legs_gave_are_evidence_against():
    """Boot 20's rear-ups: in three he did not rise (the watch's NOT_UP). The hind shoulders are what gave, and no play
    of it is evidence that they hold."""
    ev = evidence(sorted(DATA.glob("run-b20-*-trick-*.krec")), of=1)
    assert {(r["move"], r["group"]) for r in ev.gave} == {("rear_up", HIND)}
    assert sum(len(r["boots"]) for r in ev.gave) == 3 and {b for r in ev.gave for b in r["boots"]} == {20}
    assert not any(r["move"] == "rear_up" for r in ev.held)
    for r in ev.gave + ev.held:
        assert len(r["past_s"]) == LEVELS and r["past_s"] == sorted(r["past_s"], reverse=True) and r["past_s"][0] > 0


def test_a_play_stopped_on_the_way_up_says_nothing_of_the_servos():
    """Boot 21's rear-ups were stopped before the rise was over: no evidence of what the hind shoulders hold."""
    ev = evidence(sorted(DATA.glob("run-b21-*-trick-*.krec")), of=1)
    assert not ev.gave and not any(r["move"] == "rear_up" for r in ev.held)


def test_a_play_that_ran_to_its_end_is_evidence_for():
    """Boot 34's rear-up ran to its end: his balance held, and his hind shoulders held what the predictor says of the
    keys that were played; the same asked again is held, and no more than that is claimed."""
    ev = evidence([DATA / "rec-card-b34.krec"], of=1)
    assert not ev.gave
    b = balance(ev, "rear_up", 1, P.MOVE_DESIGNS["rear_up"])
    assert (b["held"], b["off"], b["fell"], b["gave"], b["boots"]) == (1, 0, 0, 0, [34])
    row, = [r for r in ev.held if r["move"] == "rear_up" and r["group"] == HIND]
    rows = [(r["group"], 0, len(r["boots"]), r["past_s"]) for r in ev.held]
    asks = [[0.0] * LEVELS for _ in P.ServoGroup]
    asks[HIND] = list(row["past_s"])
    assert engine.limit(asks, rows)["says"] == P.LimitSays.HELD
    asks[HIND] = [x + 2 for x in row["past_s"]]
    assert engine.limit(asks, rows)["says"] == P.LimitSays.UNTRIED


def test_another_body_s_plays_are_history_and_no_credit():
    """Boot 34 is of the body before the new pack: its plays are counted under that body, and what its servos carried
    is no evidence for the one he has."""
    ev = evidence([DATA / "rec-card-b34.krec"])
    assert P.BODY != 1 and not ev.held and not ev.gave
    assert {r["body"] for r in ev.plays} == {1}
    ev = evidence([DATA / "rec-card-b37.krec"])
    assert {r["body"] for r in ev.plays} == {2} and any(r["move"] == "rear_up" for r in ev.held)


def test_a_fall_after_the_stop_is_the_play_s():
    """Boot 26's first "hi" was stopped and went over 1.6 s after it had ended, never upright between: it fell."""
    ev = evidence([DATA / "rec-card-b26.krec"])
    assert sum(r["fell"] for r in ev.plays if r["move"] == "hi") == 2


def test_a_play_that_came_back_past_what_the_watch_allows_is_not_held():
    """Boot 32's second "hi" ran to its end 21 degrees off the model: today's watch stops it, so it is no evidence that he
    holds the move; the first, inside what is allowed, is, and says how far off he came."""
    ev = evidence([DATA / "rec-card-b32.krec"])
    b = balance(ev, "hi", 1, 1)
    assert (b["held"], b["off"], b["fell"]) == (1, 1, 0) and 5 < b["off_deg"] < 15


def test_the_same_play_in_two_files_counts_once():
    one = evidence([DATA / "rec-card-b34.krec"])
    assert evidence([DATA / "rec-card-b34.krec", *sorted(DATA.glob("run-b34-*-trick-*.krec"))]) == one


def test_it_is_written_in_place():
    learned = kilo_spec.LEARNED.read_text()
    ev = limits.Evidence([{"move": "hi", "group": HIND, "past_s": [1.0] + [0.0] * (LEVELS - 1), "boots": [3, 5]}], [],
                         [{"move": "hi", "body": 1, "design": 1, "from": "SIT", "held": 1, "off": 0, "fell": 1, "gave": 0, "off_deg": 2.5, "boots": [3, 5]}])
    out = limits.with_evidence(learned, ev)
    spec = kilo_spec.load(out)
    assert spec["limits"]["load_held"] == [{"move": "hi", "group": "HIND_SHOULDER", "plays": 2, "first_boot": 3,
                                            "last_boot": 5, "past_s": [1.0] + [0.0] * (LEVELS - 1)}]
    assert spec["limits"]["load_gave"] == [] and spec["limits"]["body"] == P.BODY
    assert spec["limits"]["plays"] == [{"move": "hi", "body": 1, "design": 1, "from": "SIT", "held": 1, "off": 0, "fell": 1, "gave": 0, "off_deg": 2.5,
                                        "first_boot": 3, "last_boot": 5}]
    assert limits.with_evidence(out, limits.Evidence()) == limits.with_evidence(learned, limits.Evidence())
    assert spec["battery"] == kilo_spec.load(learned)["battery"]
    with pytest.raises(ValueError):
        limits.with_evidence("[model]\n", ev)


def _played(move: str, outcome: str, **more) -> dict:
    return {"t_us": 0, "move": move, "design": 1, "from": "STAND", "outcome": outcome, "legs": "-", **more}


def test_a_play_is_put_to_the_other_boots():
    """He held "hi" in two boots and fell in it twice in a third: that boot's falls were to play as held, and with its falls
    known the others' plays are refused."""
    rows = {1: [_played("hi", "held")], 2: [_played("hi", "held")], 3: [_played("hi", "fell"), _played("hi", "fell")], 4: [_played("kick", "held")]}
    j = {(x.boot, x.play["outcome"]): (x.says, x.wrong) for x in limits.judged(rows, dict.fromkeys(rows, 1), "balance")}
    assert j[1, "held"] == j[2, "held"] == (P.LimitSays.FAILS, "refused") and j[3, "fell"] == (P.LimitSays.HELD, "allowed")
    assert j[4, "held"] == (P.LimitSays.PROBE, "")
    # a play the watch stopped failed as a fall does; of another posture they say nothing of each other
    stopped = {1: [_played("hi", "held")], 2: [_played("hi", "off balance")], 3: [_played("hi", "lurched", **{"from": "SIT"})]}
    j = {x.boot: (x.says, x.wrong) for x in limits.judged(stopped, dict.fromkeys(stopped, 1), "balance")}
    assert j == {1: (P.LimitSays.FAILS, "refused"), 2: (P.LimitSays.HELD, "allowed"), 3: (P.LimitSays.PROBE, "")}
    # of another body they say nothing of each other
    assert {x.says for x in limits.judged(rows, {1: 1, 2: 1, 3: 2, 4: 1}, "balance")} == {P.LimitSays.HELD, P.LimitSays.PROBE}
    # his servos: what one boot held, another's asks as much of; one that asked far more held untried
    past = lambda n, s: {HIND.name: [s] * n + [0.0] * (LEVELS - n)}  # noqa: E731
    loads = {1: [_played("a", "held", legs="held", past_s=past(4, 2.0))], 2: [_played("b", "held", legs="held", past_s=past(4, 1.0))],
             3: [_played("c", "held", legs="held", past_s=past(8, 3.0))]}
    says = {x.play["move"]: (x.says, x.wrong) for x in limits.judged(loads, dict.fromkeys(loads, P.BODY), "loads")}
    assert says["b"] == (P.LimitSays.HELD, "") and says["c"] == (P.LimitSays.UNTRIED, "")


def test_a_limit_on_few_plays_is_told_as_thin_and_is_a_limit_all_the_same():
    asks = [[0.0] * LEVELS for _ in P.ServoGroup]
    asks[HIND][0] = 1.0
    for plays, thin in ((P.LOOP_EVIDENCE_THIN_PLAYS - 1, True), (P.LOOP_EVIDENCE_THIN_PLAYS, False)):
        says = engine.limit(asks, [(HIND, 0, plays, asks[HIND])])
        assert says["says"] == P.LimitSays.HELD and says["thin"] == thin


def test_the_evidence_kept_of_the_data_is_the_mind_s():
    """[limits] is what the plays kept in data/learned.json add up to."""
    kept = learning.Kept.read((DATA / learning.KEPT).read_text())
    learned = kilo_spec.LEARNED.read_text()
    assert limits.with_evidence(learned, limits.tally(kept.of("PLAY_SHOWS"), kept.bodies)) == learned


def test_how_far_the_limits_can_be_trusted_is_kept_and_told():
    """The plays of data/ the other boots' evidence was wrong of: as many as [evidence] says, each told with the plays it rested on."""
    kept, e = learning.Kept.read((DATA / learning.KEPT).read_text()), learning.evidence()["limits.plays"]
    j = limits.judged(kept.of("PLAY_SHOWS"), kept.bodies, "balance")
    wrong = [x for x in j if x.wrong]
    assert e["n"] == len(j) and e["wrong_allowed"] == sum(x.wrong == "allowed" for x in j) and e["wrong_refused"] == sum(x.wrong == "refused" for x in j)
    assert e["left_out"] == pytest.approx(len(wrong) / len(j), abs=0.001) and len(limits.misjudged(kept)) == 2 + len(wrong)
    for x in wrong:
        assert (x.play["outcome"] != "held") == (x.wrong == "allowed") and (x.held if x.wrong == "allowed" else x.gave) > 0
    # of the plays allowed as held, by the held plays that rested on: all of them, each once
    assert sum(x["plays"] for x in limits.by_plays(kept)) == sum(x.says == P.LimitSays.HELD for x in j)
    assert sum(x["fell"] for x in limits.by_plays(kept)) == e["wrong_allowed"]


def test_what_each_move_rests_on():
    """On his model as it is, by the plays of data/ (a process of its own: the tests' model is frozen): a move allowed rests on plays of
    his body in its design now, and one on fewer than the rule's count is said to be thin."""
    r = subprocess.run([sys.executable, "-m", "kilo.logs", "limits", "--json"], capture_output=True, text=True, check=True)
    rows, plays = {(x["move"], x["from"]): x for x in json.loads(r.stdout)["rests"]}, kilo_spec.load()["limits"]["plays"]
    assert {"HOLDS", "PROBE", "FAILS"} == {x["expects"] for x in rows.values()}
    for x in rows.values():
        mine = [p for p in plays if (p["move"], p["body"], p["design"], p["from"]) == (x["move"], P.BODY, x["design"], x["from"])]
        assert (x["plays"] or 0) == sum(p["held"] + p["off"] + p["fell"] for p in mine) and bool(x["boots"]) == bool(mine)
        assert x["thin"] or not x["plays"] or x["plays"] >= P.LOOP_EVIDENCE_THIN_PLAYS
        assert x["servos"] != "HELD" or x["servos_plays"] >= len(x["servos_boots"]) > 0
    # a move whose plays from there, as it is made now, failed as often as they held is expected to fail; of one with none nothing is known
    for x in rows.values():
        mine = [p for p in plays if (p["move"], p["body"], p["design"], p["from"]) == (x["move"], P.BODY, x["design"], x["from"])]
        if x["design"] and mine:
            held, failed = mine[0]["held"], mine[0]["off"] + mine[0]["fell"]
            assert not failed or (x["expects"] == "FAILS") == (held <= P.LOOP_EVIDENCE_FELL_SHARE * failed), x
        assert mine or not x["design"] or x["expects"] != "HOLDS", x
    assert rows["come_here", "SIT"]["expects"] == "FAILS"  # stopped each of three times


def test_a_play_counts_for_the_move_it_is():
    """Boot 51: the pee from sitting plays as "pee_sit", and he fell in it: a fall in the pee, from sitting. He was stopped in
    come_here three times, all from sitting."""
    ev = evidence([DATA / "rec-card-b51.krec"], of=2)
    pee = balance(ev, "pee", 2, 1, "SIT")
    assert (pee["held"], pee["off"], pee["fell"]) == (0, 0, 1)
    come = balance(ev, "come_here", 2, 1, "SIT")
    assert (come["held"], come["off"], come["fell"]) == (0, 3, 0)
    assert balance(ev, "scratch", 2, 1, "REST")["held"] == balance(ev, "scratch", 2, 1, "STAND")["held"] == 1


def test_every_name_a_recording_has_is_a_move_s():
    """No play of data/ goes uncounted because nobody knows its name; one that is no move's is told."""
    kept = learning.Kept.read((DATA / learning.KEPT).read_text())
    assert limits.no_design(kept) == []
    plays = [r for of in kept.of("PLAY_SHOWS").values() for r in of]
    assert {r["move"] for r in plays if r["design"]} <= set(P.MOVE_DESIGNS) and not {r["move"] for r in plays if not r["design"]} & set(P.MOVE_DESIGNS) - {"be_resting"}  # (which had no number then)
    assert engine.move_of("pee_sit") == ("pee", P.MOVE_DESIGNS["pee"], True) and engine.move_of("alive_sit") == ("alive_sit", 0, True)
    assert engine.move_of("a new move") == ("a new move", 0, False)


def test_a_failure_refuses_the_design_it_was_in():
    """The pee of design 1 fell in its one play from sitting (boot 51): that design is refused there. What is made otherwise
    since is another move to the evidence: it has no play, and is a first try."""
    fell = [p for p in kilo_spec.load()["limits"]["plays"] if (p["move"], p["body"], p["from"]) == ("pee", 2, "SIT") and p["design"] == 1]
    assert [(p["held"], p["off"], p["fell"]) for p in fell] == [(0, 0, 1)]
    row = {**_played("pee", "fell", **{"from": "SIT"})}
    for design, says in ((1, P.LimitSays.FAILS), (2, P.LimitSays.PROBE)):
        rows = {51: [row], 52: [{**row, "design": design}]}
        assert limits.judged(rows, dict.fromkeys(rows, 2), "balance")[1].says == says
