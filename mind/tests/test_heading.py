"""The heading hold (kernel/mind/engine/heading.h) in a closed loop: the kernel's own engine walks him, the board's
own code balances him, he stands on the dynamics' floor (enginejudge.walked), and his right feet hardly grip it, so
he turns left, as Kilo does. That it is grip that turns Kilo is not known, and the floor here turns him half as fast
(docs/known-gaps-worklist.md, "He pulls to the left"). The gyro's yaw rate goes back to the hold as on Kilo.

``python mind/tests/enginejudge.py heading`` prints the table of every gait and speed."""

from __future__ import annotations

import numpy as np
import pytest

from kilo.logs import walks
from kilo.protocol import kilo_protocol as P

from enginejudge import N, SLIPS, rms, walked

MIRROR = N.with_(mu_at=(("lf_foot", 0.15), ("lb_foot", 0.15)))


@pytest.fixture(scope="module")
def walk58():
    return walked("walk", 58.0, SLIPS, ticks=1200, hold=False), walked("walk", 58.0, SLIPS, ticks=1200)


def test_the_recorded_walk_pulls_left_too(walk58):
    """Boot 25's walk, ahead at four speeds: what he turned that his feet did not ask, to the left in every stretch,
    2.4 deg/s and more; the hold steered it off to the right. The simulated floor's turn has its side, not its size."""
    path = next(f for f in walks.data_files() if f.name == "rec-card-b25.krec")
    rows = [r for f in walks.collect([path]) for r in f.rows if (r.gait, r.dir) == ("walk", "forward")]
    own = [r.own_dps(walks.live_model()) for r in rows]
    assert len(own) >= 4 and min(own) > 2.0 and all(r.wheels_dps < 0 for r in rows), own
    assert 1.5 < walk58[0].part(450).yaw < min(own)


def test_without_the_hold_he_turns_toward_the_side_that_grips_and_with_it_he_goes_straight(walk58):
    free, held = walk58
    assert not free.fell and not held.fell
    assert free.part(450).yaw > 1.5
    assert abs(held.part(450).yaw) < 0.2 * abs(free.part(450).yaw)
    assert abs(held.did[-1, 7]) < 10  # the heading he started with
    trim, learned, _ = held.held[-1]
    assert learned > 1 and -P.LOOP_HEADING_TRIM_MAX < trim < 0  # his own turn learned, and steered off


def test_the_hold_does_not_upset_the_balance(walk58):
    """The hold's steering costs 0.53 deg rms of roll (0.93 without it, 1.46 with) and 0.19 of pitch."""
    f, h = (w.part(450) for w in walk58)
    assert (h.swing < f.swing + 0.7).all(), (f.swing, h.swing)
    assert (rms(h.error) < rms(f.error) + 0.6).all(), (rms(f.error), rms(h.error))
    assert h.margin > f.margin - 1


@pytest.mark.parametrize("gait,speed", [("trot", 57.6), ("crawl", 22.2), ("walk", 23.2)])
def test_every_gait_settles(gait, speed):
    free, held = (walked(gait, speed, SLIPS, ticks=1300, hold=hold).part(800) for hold in (False, True))
    assert not held.fell and abs(held.yaw) < 0.5 and abs(held.yaw) < 0.5 * abs(free.yaw), (free.yaw, held.yaw)


def test_the_other_side_slipping_is_the_mirror():
    held = walked("walk", 58.0, MIRROR, ticks=900)
    assert held.held[-1][1] < -1 and held.held[-1][0] > 0 and abs(held.part(450).yaw) < 0.6


def test_a_steer_changes_the_heading_held():
    """Steering left for 4 s: he turns, and from the steer's end he holds the new heading."""
    held = walked("walk", 58.0, SLIPS, ticks=1300, at=((300, "steer", 0.5), (500, "steer", 0.0)))
    heading = held.did[:, 7]
    assert heading[520] - heading[300] > 5
    assert abs(heading[1290] - heading[560]) < 5


def test_a_learned_turn_starts_straight(walk58):
    """A walk that starts from the last walk's learned own turn does not turn while the hold learns."""
    learned = walk58[1].held[-1][1]
    again = walked("walk", 58.0, SLIPS, ticks=400, learned=learned).part(60)
    assert again.held[0][1] == pytest.approx(learned, abs=0.5) and abs(again.yaw) < 0.5


def test_a_gyro_offset_left_in_is_walked_off():
    """An offset the hold is not told about (0.5 deg/s) curves him by that much, no more: why the
    walker learns it while he stands still."""
    assert walked("walk", 58.0, SLIPS, ticks=1300, bias=0.5).part(800).yaw == pytest.approx(-0.5, abs=0.3)


@pytest.mark.parametrize("direction,sign", [("left", 1), ("right", -1)])
def test_a_turn_in_place_comes_out_as_planned(direction, sign):
    """Turning in place (A6, C6): without the hold he turns short of the plan's rate, with it at the plan's rate."""
    free, held = (walked("walk", 58.0, N, ticks=1300, direction=direction, hold=hold).part(800) for hold in (False, True))
    plan = np.mean([h[2] for h in held.held])
    assert not held.fell and 14.0 < sign * plan < 16.5
    assert held.yaw == pytest.approx(plan, abs=0.7) and sign * free.yaw < sign * plan - 2, (free.yaw, held.yaw, plan)
    assert abs(held.held[-1][0]) < P.LOOP_HEADING_TRIM_MAX
