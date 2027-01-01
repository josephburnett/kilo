"""The recorded plays made again by today's planner and put to the one check (kilo.logs.moves; kernel/host/core/moves.cpp)."""

from pathlib import Path

import pytest

from kilo import engine
from kilo.logs import flight, moves
from kilo.protocol import kilo_protocol as P

DATA = Path(__file__).resolve().parents[2] / "data"


def plays(boot: int) -> list[dict]:
    return moves.of(flight.load(DATA / f"rec-card-b{boot}.krec"), str(boot))


@pytest.mark.parametrize("boot", [32, 44])
def test_the_poses_sent_are_made_again(boot):
    named = [p for p in plays(boot) if p["made"] not in ("he has it no more", "its draw is not recorded") and not p["old_design"]]
    assert len(named) >= 5 and {p["made"] for p in named} == {"same"}
    # a way that took longer than it is made: the watch held the keys, or he was stopped before its end
    assert all(p["same_times"] == 1 or p["holds"] > 0 or p["reason"] != "DONE" for p in named)


def test_a_move_made_otherwise_since_is_told():
    old = {p["trick"]: p for p in plays(22) if p["made"] == "other poses" and not p["old_design"]}
    # the left front leg was sent past the end of its servos' travel then
    assert set(old) == {"butt_up", "dig"} and old["butt_up"]["first_diff"] > 0 and old["butt_up"]["most_diff"] > 0


def test_the_check_says_what_it_finds_and_what_it_expects():
    by = {p["trick"]: p for b in (24, 32, 37, 44) for p in plays(b)}
    rear = by["rear_up"]
    assert rear["refused"] == "NONE" and rear["expects"] != "NOT_SAID" and rear["edge_mm"] >= 3
    scratch = next(p for b in range(19, 39) if (DATA / f"rec-card-b{b}.krec").exists() for p in plays(b) if p["trick"] == "scratch")
    # the model with his weight 3 mm to the left has him over, and his plays have him hold it
    assert scratch["found"] & P.MoveFound.TIPS and scratch["found"] & P.MoveFound.CORNER
    assert scratch["refused"] == "NONE" and scratch["expects"] == "HOLDS" and scratch["tip"] == "lf_hip" and scratch["outcome"] == "held"
    hi = by["hi"]
    assert hi["ways"] >= 8 and hi["stop_tips"] == 0 and hi["stop_edge_mm"] > 3


def test_a_row_a_move():
    rows = {(r["move"], r["from"]): r for r in moves.table(plays(44))}
    r = rows["rear_up", "stand"]
    assert r["plays"] == 2 and r["same_times"] + r["held_up"] == 2 and r["outcomes"] == {"held": 1, "fell": 1}
    assert "rear_up from stand: 2 plays" in moves.text([r]) and sum(sum(c.values()) for c in r["expects"].values()) == 2


def test_a_move_he_has_no_more_is_said_to_be_one():
    pee = [p for p in plays(21) if p["trick"] == "alive_pee_sit"]
    assert len(pee) == 2 and {p["made"] for p in pee} == {"he has it no more"} and {(p["refused"], p["expects"]) for p in pee} == {("NONE", "FAILS")}
    assert "a move he has no more" in moves.text(moves.table(pee))


def test_a_recording_s_moves_are_made_again_of_what_kilo_had():
    """Boot 51: every ask comes out again as his maker made it, the small moves' dice too, and what the model and the check said
    of each play is said again, by the numbers and the recorded plays of the build that ran. A move of another design than
    its maker makes now is told as one, and is the only kind that is not."""
    s = flight.load(DATA / "rec-card-b51.krec")
    then = {(b["trick"], b["design"]) for b in s.records("PLAY_BEGIN")}
    gone = {name for name, design in then if engine.move_of(name)[1] not in (0, design)}  # (the way to lying had no number then)
    makes = [m for m in moves.makes_of(s) if m["made"]]
    assert len(makes) == 62 and all(m["alike"] or m["other_design"] for m in makes)
    assert {m["move"] for m in makes if m["other_design"]} == {engine.move_of(n)[0] for n in gone}
    plays = moves.of(s)
    assert {p["trick"] for p in plays if p["other_design"]} == gone and all(p["again"] == -1 for p in plays if p["other_design"])
    again = [p for p in plays if p["again"] >= 0]
    assert len(again) > 40 and all(p["again"] for p in again)


def test_a_move_made_without_all_it_is_meant_to_have_is_shown():
    """MADE misses, in the account of the asks: on Kilo, and made again today."""
    ask = {"maker": int(P.MoveMaker.WAY), "made": 1, "alike": 1, "other_design": 0, "steps": 9, "passes": 1, "t_us": 0, "differs": "", "move": "be_resting"}
    text = moves.asks_text([{**ask, "misses": 1, "misses_now": 0}, {**ask, "misses": 1, "misses_now": 0}, {**ask, "misses": 0, "misses_now": 0}])
    assert "be_resting, 2 times: 1 missed on Kilo, 0 made again today" in text
    assert "missed" not in moves.asks_text([{**ask, "misses": 0, "misses_now": 0}])
