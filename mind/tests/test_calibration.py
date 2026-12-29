"""kilo.calibration (each joint's reach with its offset, what is asked of it)
and `kilo cal` (cli_cal) on a fake host link: the tables against the body's
C sources, and the numbers `kilo cal show` prints."""

from __future__ import annotations

import argparse
import json
import math
import re
from pathlib import Path

import pytest

from kilo import calibration as C
from kilo import cli_cal
from kilo.log import DEFAULT_DIR
from kilo.logs import flight, watch
from kilo.protocol import kilo_protocol as P
from kilo.protocol import kilo_spec
from kilo.planner.model import BodyModel, zeros_in

BODY = Path(__file__).resolve().parents[2] / "body" / "src" / "core"


def kilo_offsets_a16(czp=BodyModel().czp) -> list[int]:
    """A calibration, the model's, as the board reports it (CAL_VALUES)."""
    offs = [0] * 16
    for j in C.DRIVEN:
        offs[j] = round(C.offset_from_czp(j, czp[j]) * 16)
    return offs


# ---- the tables against the body's sources ------------------------------------------------------
def test_joint_table_matches_joints_cpp():
    src = (BODY / "joints.cpp").read_text()
    rows = re.findall(r"\{(\d+), (-?\d+), (-?\d+), KILO_JOINT_\w+_LO, KILO_JOINT_\w+_HI\},\s*// (\d+)", src)
    got = {int(j): (int(ch), int(d), int(m)) for ch, d, m, j in rows}
    for j in C.DRIVEN:
        assert got[j] == (C.JOINT_CHANNEL[j], C.JOINT_DIR[j], C.JOINT_MID[j]), j


def test_postures_are_the_spec_table():
    # posture.cpp builds its table from the spec's (KILO_POSTURE_TABLE_INIT), as the mind's engine does
    src = (BODY / "posture.cpp").read_text()
    assert "KILO_POSTURE_TABLE_INIT" in src and "{{" not in src.split("KILO_POSTURE_TABLE_INIT")[0].split("POSTURES")[-1]
    assert list(C.POSTURES) == ["rest", "sit", "stand", "calib"]


def test_reach_is_the_models():
    offs = kilo_offsets_a16()
    for j in C.DRIVEN:
        assert C.reach(j, offs[j] / 16) == pytest.approx(BodyModel().joint_reach(j), abs=1e-6)


def test_the_zeros_are_what_the_board_reported():
    """In every recording in which the board reports its calibration, its servos' zeros are the live model's, and in
    the boots of [[old_zeros]] those of its table (kilo.planner.model zeros_in)."""
    spec = kilo_spec.load()
    said = {b["boot"]: {j: C.zero_deg(j, b["calibration"][j]) for j in C.DRIVEN}
            for b in json.loads((DEFAULT_DIR / "index.json").read_text())["boots"] if b["calibration"]}
    czp = spec["model"]["servo"]["czp"]
    assert said and all(z == {j: zeros_in(b, czp)[j] for j in C.DRIVEN} for b, z in said.items()), said
    for z in spec["old_zeros"]:  # each row is of a boot that reports it, and no longer so
        assert z["last_boot"] in said and czp[z["joint"]] != z["czp"], z


def test_the_rest_he_lay_in_is_the_one_his_boot_is_read_with():
    """He ended every recorded way to lying (boots 51 and 52, and the newest) nearer the attitude its boot is read with
    ([[old_postures]] up to its last boot, the model's after) than the other: a boot made with an older build moves last_boot."""
    *was, last = P.OLD_POSTURES["rest"]
    boots = [b["boot"] for b in json.loads((DEFAULT_DIR / "index.json").read_text())["boots"]]
    seen = 0
    for boot in sorted({51, 52, *boots[-2:]}):
        path = DEFAULT_DIR / f"rec-card-b{boot}.krec"
        if not path.exists():
            continue
        for p in watch.plays(flight.load(path)):
            if p.name == "be_resting" and p.reason == "DONE":
                m = p.telemetry[-1][1]
                off = [math.hypot(m.pitch / 16 - pitch, m.roll / 16 - roll) for pitch, roll in (was, P.POSTURE_ATTITUDE["rest"])]
                assert off[boot > last] < off[boot <= last], (boot, p.t_us, m.pitch / 16, m.roll / 16)
                seen += 1
    assert seen >= 4


def test_asked_table_is_current():
    assert C.compute_asked() == C.ASKED, "stale: python -m kilo.calibration, paste into kilo/calibration.py"


# ---- the numbers pinned -------------------------------------------------------------------------
def test_the_right_hind_shoulder():
    offs = kilo_offsets_a16()
    assert offs[11] == 2 * 16 and C.offset_from_czp(10, zeros_in(5)[10]) == -16
    assert C.reach(10, -16) == pytest.approx((-57.3, 100.0), abs=0.05)  # SIT and the rear-up ask -80
    # what would reach the joint limit forward (-80) and +100 at once (the old rc asked that): +6.7 .. +9.1
    assert C.offsets_covering(10, -80, 100) == pytest.approx((6.69, 9.12), abs=0.01)
    assert C.offsets_covering(10, -80, 0) == pytest.approx((6.69, 25.0), abs=0.01)
    # offset 0 is not the servo's centre for this joint: 1696 us at angle 0; 1500 us is at +17.9
    assert C.pulse_us(10, 0, 0) == pytest.approx(1696.3, abs=0.1)
    assert C.pulse_us(10, 0, 17.9) == pytest.approx(1500, abs=1)
    # the target of the re-seat, +16: angle 0 at 1521 us; any final offset +7 .. +25 reaches -80
    assert C.pulse_us(10, 0, 16) == pytest.approx(1520.9, abs=0.1)
    for o in (7, 16, 25):
        assert C.reach(10, o)[0] == -80.0
    assert C.reach(10, 25)[1] == pytest.approx(84.1, abs=0.05) and C.reach(10, 7)[1] == 100.0


def test_show_flags_every_short_joint():
    text = "\n".join(C.range_lines(kilo_offsets_a16(zeros_in(5))))  # as he was: the right hind upper leg short too
    assert "joint 12 (left front lower leg): -60 (handstand) stops at -32.3" in text  # (and no posture asks past it)
    assert "joint 10 (right hind upper leg): -80 (SIT) stops at -57.3" in text
    assert "joint 10: an offset of +6.7 .. +25.0 reaches all the postures and gaits ask" in text  # (rc's +100 went with it)
    flagged = {int(m) for m in re.findall(r"^ ?(\d+) \w+ .*SHORT$", text, re.M)}
    # (9: only the old rc asked it past its reach; 0, 2 and 13: the original's tricks the engine plays:
    # play dead's head, angry's and cheers' tail, boxing's right front knee)
    assert flagged == {0, 2, 8, 10, 11, 12, 13, 14}
    assert not re.search(r"^ ?10 \w+ .*SHORT$", "\n".join(C.range_lines(kilo_offsets_a16())), re.M)
    ok = list(C.ranges([0] * 16))
    assert all(r.reach[0] <= r.reach[1] for r in ok)


# ---- kilo cal on a fake host link ---------------------------------------------------------------
class FakeHost:
    def cal(self):
        return P.HostCalStatus(offset=kilo_offsets_a16())


def test_cli_show(capsys):
    assert cli_cal.cmd_cal_host(argparse.Namespace(cal_cmd="show"), FakeHost()) == 0
    assert "10 rb_shoulder" in capsys.readouterr().out
