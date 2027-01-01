"""A move whose keys changed gets a new design number (protocol/model.toml [designs]): every recorded play of today's number
is made again by today's maker, and has the poses that were sent (kilo.logs.moves)."""

from pathlib import Path

from kilo.logs import flight, moves

DATA = Path(__file__).resolve().parents[2] / "data"

# (boot, move): plays of today's number that are not made as they were sent, and why no number says so. A play of a body he
# has no more, of a move changed before this test was: docs/known-gaps-worklist.md, item 262. Nothing is added here for a
# move that is changed: its number is raised. A change of the body model that moves a pose is the same design: added with
# the model's number that changed.
KNOWN = {
    ("22", "dig"): "the left front leg cut to its servos' reach since",
    ("22", "butt_up"): "the left front leg cut to its servos' reach since",
    ("26", "hi"): "the engine's way back since",
}


def test_a_move_that_changed_has_another_number():
    plays = [p | {"card": f.stem.removeprefix("rec-card-b")} for f in sorted(DATA.glob("rec-card-b*.krec"))
             for p in moves.of(flight.load(f), f.name)]
    assert {p["trick"] for p in plays if p["made"] == "same"} >= {"hi", "scratch", "rear_up", "be_standing", "stretch_sit", "paw_wash_sit"}
    found = {(p["card"], p["trick"]): f"{p['trick']} from frame {p['first_diff']}, up to {p['most_diff']:.0f} deg" for p in moves.unraised(plays)}
    new = {k: v for k, v in found.items() if k not in KNOWN}
    assert not new, f"raise their number in [designs], or say which number of the model moved them: {new}"
    assert not set(KNOWN) - set(found), "made as they were sent again: take them off"


def test_a_changed_maker_is_caught():
    """The rule itself: the same play, had its maker given it other poses."""
    rear = [p for p in moves.of(flight.load(DATA / "rec-card-b44.krec"), "44") if p["trick"] == "rear_up"]
    assert rear and not moves.unraised(rear)
    assert moves.unraised([p | {"made": "other poses"} for p in rear]) and not moves.unraised([p | {"made": "other poses", "design": 3} for p in rear])
