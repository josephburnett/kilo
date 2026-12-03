"""The trick model (§3e) and the reader of the original firmware's skill file (legacy/InstinctNybble.h)."""

from __future__ import annotations

import json
from pathlib import Path

import pytest

from kilo.protocol import kilo_link_codec as C
from kilo.protocol import kilo_protocol as P
from kilo.tricks import legacy
from kilo.tricks.skills import ENGINE_SKILLS
from kilo.tricks.model import (CANONICAL, JOINT_LIMITS, JOINT_NAMES, KEYFRAME_SIZE, MAX_FRAMES, UNUSED, Easing,
                               Keyframe, Posture, Trick, TrickError, TrickFlags, TrickHeader, Trigger, WireKeyframe,
                               pose, trick_id_for)

REPO = Path(__file__).resolve().parents[2]

UP = (0, 0, 0, 0, 0, 0, 0, 0, 30, 30, -30, -30, 30, 30, -30, -30)


@pytest.fixture(scope="module")
def skills():
    return legacy.parse_file()


def _from_rows(s) -> Trick:
    """The original's rows as keyframes (whole degrees, in the joint limits; any timing): for the model's
    own tests (mirror, speed, the wire). The engine plays the original's tricks itself (engine/skill.h)."""
    frames = []
    for k in range(len(s.frames)):
        a: list = [None] * 16
        for j in CANONICAL:
            lo, hi = JOINT_LIMITS[j]
            a[j] = min(hi, max(lo, s.angles(k)[j]))
        frames.append(Keyframe(tuple(a), dur=5, hold=2))
    return Trick(s.name, tuple(frames))


@pytest.fixture(scope="module")
def lib(skills):
    """A few of the original's tricks as keyframes."""
    return {n: _from_rows(skills[t]) for n, t in (("hi", "hi"), ("sniff", "snf"), ("wash_face", "wsf"),
                                                    ("pee", "pee"), ("stand", "up"))}


def kf(angles=UP, **kw):
    return Keyframe(pose(angles), **kw)


# ---------------------------------------------------------------------------
# Legacy parser

SYNTHETIC = """
// a comment, and a fake array in a comment: const int8_t no[] PROGMEM = { 1, 0, 0, 1, };
const int8_t pst[] PROGMEM = {
1, -5, 12, 2,
    1,   2,   3,   0,   0,   0,   0,   0,  10,  11, -12, -13,  14,  15, -16, -17,};
const int8_t gt[] PROGMEM = {
2, 0, 3, 1,
  41,  46, -56, -24,  11,   1, -16, -13,
  39,  57, -57, -23,  11,   3, -18, -15,
};
const int8_t bh[] PROGMEM = { /* inline */
-3, 0, 0, 1,
 1, 2, 200,
    0, -20, -65,   0,   0,   0,   0,   0,  30,  30, -60, -60,  60,  60,  45,  45,	 8, 1, 0, 0,
   35, -15, -86,   0,  -3,  -3,   3,   3, -75,  43, -60, -72,  40,  53,  60,   6,	 0, 4, -2, 30,
    0,   0,   0,   0,   0,   0,   0,   0,  30,  30, -30, -30,  30,  30, -30, -30,	16, 0, 0, 0,
};
  const char* skillNameWithType[]={"pstI","gtN","bhI",};
"""


def test_parse_synthetic():
    s = legacy.parse_text(SYNTHETIC)
    assert list(s) == ["pst", "gt", "bh"]
    p, g, b = s["pst"], s["gt"], s["bh"]
    assert (p.kind, p.roll, p.pitch, p.angle_ratio, p.skill_type) == ("posture", -5, 12, 2, "I")
    assert p.angles(0)[8] == 20 and p.angles(0)[15] == -34        # ratio 2 doubles
    assert g.kind == "gait" and g.skill_type == "N" and len(g.frames) == 2
    assert g.angles(1) == (None,) * 8 + (39, 57, -57, -23, 11, 3, -18, -15)  # 8-DOF -> joints 8-15
    assert b.kind == "behaviour" and b.loop == (1, 2, 200)        # 200 stored as int8 -56
    assert b.extras == [(8, 1, 0, 0), (0, 4, -2, 30), (16, 0, 0, 0)]


def test_parser_round_trip(skills):
    for s in list(legacy.parse_text(SYNTHETIC).values()) + list(skills.values()):
        again = legacy.parse_text(s.to_c())[s.name]
        assert again.skill_type == ""                # to_c() writes the array only
        again.skill_type = s.skill_type
        assert again == s
        assert legacy.LegacySkill.from_array(s.name, s.to_array(), s.skill_type) == s


def test_parser_rejects_bad_length():
    with pytest.raises(ValueError):
        legacy.LegacySkill.from_array("x", [1, 0, 0, 1] + [0] * 15)
    with pytest.raises(ValueError):
        legacy.LegacySkill.from_array("x", [-1, 0, 0, 1, 0, 0, 0] + [0] * 16)


def test_speed_delay_mapping():
    assert legacy.speed_to_ticks(60, 0) == 1
    assert legacy.speed_to_ticks(0, 8) == 1
    # 60 deg at speed 8 = 2 deg/step -> 30 steps, 31 passes x 7.4 ms = 229 ms -> 11 ticks
    assert legacy.transform_passes(60, 8) == 31 and legacy.transform_passes(61, 8) == 32  # round half away
    assert legacy.speed_to_ticks(60, 8) == 11
    assert legacy.transform_passes(0, 8) == 1 and legacy.speed_to_ticks(0, 8) == 1
    assert legacy.delay_to_ticks(0) == 0
    assert legacy.delay_to_ticks(2) == 5
    assert legacy.delay_to_ticks(-4) == 10


def test_legacy_file_facts(skills):
    """What the legacy Nybble table holds (Appendix C5)."""
    assert len(skills) == 47
    assert all(s.angle_ratio == 1 for s in skills.values())
    assert not any(e[2] for s in skills.values() for e in s.extras)   # no IMU triggers
    counts = sorted((abs(s.period), n) for n, s in skills.items() if s.period < 0)
    assert counts[-3:] == [(10, "hds"), (11, "dg"), (22, "cmh")]


def test_json_round_trip(lib):
    for t in lib.values():
        again = Trick.from_json(t.to_json())
        assert again == t and again.notes == t.notes
        assert json.loads(t.to_json())["name"] == t.name


# ---------------------------------------------------------------------------
# Model

def test_mirror_involution_and_swaps(lib):
    for t in lib.values():
        assert t.mirror().mirror() == t
    a = tuple(range(16))
    m = Keyframe(pose(a)).mirror().angles
    assert m[0] == 0 and m[1] == 1 and m[2] == -2
    assert (m[8], m[9], m[10], m[11]) == (9, 8, 11, 10)
    assert (m[12], m[13], m[14], m[15]) == (13, 12, 15, 14)
    assert m[3:8] == (None,) * 5
    t = Trick("x", (Keyframe(pose(a)),), expected_roll=7, expected_pitch=5)
    assert (t.mirror().expected_roll, t.mirror().expected_pitch) == (-7, 5)


def test_mirror_matches_legacy_rule(skills):
    """Mirror the raw legacy rows with Skill::mirror()'s exact loop and compare."""
    s = skills["hi"]
    rows = [list(r) for r in s.frames]
    for r in rows:                                   # period <= 1 branch
        r[0], r[2] = -r[0], -r[2]
        for col in range(2, 8):
            r[2 * col], r[2 * col + 1] = r[2 * col + 1], r[2 * col]
    t = _from_rows(s).mirror()
    for k, r in enumerate(rows):
        for j in CANONICAL:
            lo, hi = JOINT_LIMITS[j]
            assert t.frames[k].angles[j] == min(hi, max(lo, r[j]))  # pairs share limits


def test_speed(lib):
    hi = lib["wash_face"]
    fast = hi.speed(2)
    assert [f.dur for f in fast.frames] == [max(1, (f.dur + 1) // 2) for f in hi.frames]
    assert hi.speed(1) == hi
    assert all(f.dur >= 1 for f in hi.speed(100).frames)
    with pytest.raises(TrickError):
        hi.speed(0.01)
    with pytest.raises(ValueError):
        hi.speed(0)


def test_validation():
    good = Trick("ok", [kf()] * MAX_FRAMES)  # 24 (the body's old store, docs §3h)
    good.validate()
    with pytest.raises(TrickError, match=f"{MAX_FRAMES + 1} frames"):
        Trick("big", [kf()] * (MAX_FRAMES + 1)).validate()
    with pytest.raises(TrickError, match="lf_knee 121"):
        Trick("lim", [Keyframe.from_joints({"lf_knee": 121})]).validate()
    with pytest.raises(TrickError, match="head_tilt -81"):
        Trick("lim", [Keyframe.from_joints({"head_tilt": -81})]).validate()
    Trick("edge", [Keyframe.from_joints({"head_tilt": -80, "lf_knee": 120})]).validate()
    with pytest.raises(TrickError, match="not a driven joint"):
        Trick("j5", [Keyframe.from_joints({5: 0, 8: 0})]).validate()
    with pytest.raises(TrickError, match="dur 0"):
        Trick("d", [kf(dur=0)]).validate()
    with pytest.raises(TrickError, match="loop"):
        Trick("l", [kf()] * 2, loop_start=1, loop_end=2).validate()


def test_joint_table_matches_spec():
    """JOINT_LIMITS comes from the spec; the hand-written names, wire order and
    unused slots must agree with its [[joints]] table too."""
    driven = [j for j in P.JOINT_INFO.values() if j.driven]
    assert CANONICAL == tuple(j.id for j in driven) and len(CANONICAL) == P.JOINT_COUNT
    assert JOINT_NAMES == {j.id: j.name for j in driven}
    assert UNUSED == tuple(j.id for j in P.JOINT_INFO.values() if not j.driven)
    assert JOINT_LIMITS == {j.id: (j.lo, j.hi) for j in driven}


def test_frame_encode_decode():
    f = Keyframe.from_joints({"head_pan": 10, "tail": -5.6, "lb_knee": -120},
                             dur=7, hold=3, easing=Easing.LINEAR, balance=True)
    b = f.encode()
    assert len(b) == 14
    assert b[:3] == bytes([7, 3, 0 | 4])
    assert b[3] == 10 and b[4] == 0x80 and b[5] == (256 - 6) and b[13] == 256 - 120
    g = Keyframe.decode(b)
    assert g.angles[2] == -6 and g.angles[1] is None and g.balance and g.easing == Easing.LINEAR
    assert Keyframe.decode(g.encode()) == g


def test_trick_encode_decode(lib):
    """The packed header and frames (as the flight recorder keeps a trick's) round-trip, with their
    identity."""
    for t in lib.values():
        begin = t.begin(9)
        data = t.encode_frames()
        assert len(data) == KEYFRAME_SIZE * len(t.frames) and len(begin.pack()) == TrickHeader.SIZE
        back = Trick.from_wire(TrickHeader.unpack(begin.pack()), data, name=t.name,
                               expected_roll=t.expected_roll, expected_pitch=t.expected_pitch)
        assert back == t
        frames = [WireKeyframe.unpack(data[i:i + KEYFRAME_SIZE]) for i in range(0, len(data), KEYFRAME_SIZE)]
        assert Trick.from_wire(begin, frames, name=t.name, expected_roll=t.expected_roll,
                               expected_pitch=t.expected_pitch) == t
        assert t.crc16() == C.crc16(data) and 1 <= trick_id_for(t) <= 254


def test_packed_header_layout():
    """The 11 B header (the body's TRICK_BEGIN of protocol 2, kept as the
    kernel's table layout): trick_id, n_frames, loop_start, loop_end,
    repeats, joint_mask u16, flags, end_posture, exp_roll, exp_pitch."""
    t = Trick("v", [Keyframe.from_joints(dict.fromkeys(CANONICAL, 0), dur=1)] * 3, loop_start=1, loop_end=2,
              repeats=4, balance=True, fall_ok=True, end_posture=Posture.SIT, expected_roll=-3, expected_pitch=5)
    assert t.begin(7).pack() == bytes([7, 3, 1, 2, 4, 0x07, 0xFF, 3, int(Posture.SIT), 0xFD, 5])
    assert TrickFlags.BALANCE | TrickFlags.FALL_OK == t.flags == 3


def test_engine_skills_match_the_mind():
    """kilo.tricks.skills.ENGINE_SKILLS is the mind's table (kernel/mind/engine/skill_table.cpp), name and
    token, in order."""
    import re
    src = (Path(__file__).resolve().parents[2] / "kernel/mind/engine/skill_table.cpp").read_text()
    rows = re.findall(r'\{"(\w+)", "(\w+)", "[^"]*", original::\w+\}', src)
    assert rows == list(ENGINE_SKILLS.items())
    assert all(t in legacy.parse_file() for t in ENGINE_SKILLS.values())
