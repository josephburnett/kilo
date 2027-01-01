"""Parser for the legacy OpenCat skill tables (legacy/InstinctNybble.h).

Array layout (legacy/skill.h dataLen()/formatSkill(), all int8):

    header  period, roll, pitch, angle_ratio            (4 B)
            + loop_start, loop_end, loop_cycles         (3 B more if period < 0)
    frames  |period| rows of
              period == 1  posture    16 angles (joints 0-15)
              period  > 1  gait        8 angles (joints 8-15 only)
              period  < 0  behaviour  16 angles + speed, delay, trigger axis, trigger angle

- roll/pitch are expectedRollPitch[0]/[1] (the header's roll comes first;
  Skill::info() mislabels them "pitch,roll").
- angle_ratio 2 means every stored angle is half the real one.
- Loop bytes are read as unsigned (`byte loopCycle[3]`).
- speed: transform() is called with speedRatio = speed / 4.0 and moves in
  steps = round(maxDiff / speedRatio) steps, where maxDiff is the largest
  change of ALL 16 joints (the head and the never-driven 3-7 too) from
  where calibratedPWM() last left them; it makes steps + 1 passes
  (s = 0..steps), each writing all 16 joints with cosine easing; speed <= 0
  jumps straight to the frame (one pass).
- delay: delay(|delay| * 50) ms after the frame arrives.
- trigger axis != 0: block until ypr[|axis|] crosses `angle` in the direction
  of sign(axis).
- Behaviour loop: frames loop_start..loop_end are played loop_cycles times in
  total (0 and 1 = once; >= 129 wraps int8 negative = forever). A loop_end of
  0 never loops (`c != 0` in perform()). On a repeat loop_start is entered
  from loop_end's pose, not from the frame before it.
- After a behaviour the last frame is held as a posture.

The mind's movement engine plays the original's rows itself (kernel/mind/engine/skill.h: the same
timing); this module reads the file for the laptop's tools (the calibration's table of asked angles,
kilo.calibration; the tests that hold the engine's table of skills to the file).
"""

from __future__ import annotations

import re
from dataclasses import dataclass, field
from pathlib import Path

from kilo.protocol import kilo_protocol as P

from .model import TICK_MS, _round

DOF = 16
WALKING_DOF = 8

# Duration of one legacy transform() pass: 16 x (a cos(), float maths,
# calibratedPWM()'s EEPROM reads and one PCA9685 write at 500 kHz I2C), with
# the IR receiver's 50 us timer interrupt taking its share. From the code
# with typical ATmega328P costs: 5.6 / 7.4 / 10.2 ms (fast / central / slow).
# The central figure; no film of the
# legacy firmware has calibrated it.
LEGACY_STEP_MS = P.LOOP_TRICKS_LEGACY_STEP_US / 1000
# Legacy delay byte unit: delay(|delay| * 50) ms.
LEGACY_DELAY_MS = P.LOOP_TRICKS_LEGACY_DELAY_MS
# Legacy postures move from wherever the robot is at 2 deg/step; the start is
# unknown, so a posture trick uses the body's default posture transition.
POSTURE_DUR_TICKS = P.PARAMS_BY_NAME["POSTURE_TICKS"].default  # the body's default posture transition
DEFAULT_PATH = Path(__file__).resolve().parents[3] / "legacy" / "InstinctNybble.h"

@dataclass
class LegacySkill:
    """One raw skill array, values exactly as stored."""
    name: str
    period: int
    roll: int
    pitch: int
    angle_ratio: int = 1
    loop: tuple | None = None                       # (start, end, cycles), behaviours only
    frames: list = field(default_factory=list)      # stored angles, 16 or 8 per row
    extras: list = field(default_factory=list)      # (speed, delay, trig_axis, trig_angle) per row
    skill_type: str = ""                            # 'I' instinct / 'N' newbility, from skillNameWithType

    @property
    def kind(self) -> str:
        return "posture" if self.period == 1 else ("gait" if self.period > 1 else "behaviour")

    @property
    def frame_size(self) -> int:
        return DOF if self.period == 1 else (WALKING_DOF if self.period > 1 else DOF + 4)

    def angles(self, k: int) -> tuple:
        """Real angles of row k in the 16 joint slots (None = not in the row)."""
        row = [v * self.angle_ratio for v in self.frames[k]]
        if self.period > 1:
            return (None,) * (DOF - WALKING_DOF) + tuple(row)
        return tuple(row)

    @classmethod
    def from_array(cls, name: str, data: list[int], skill_type: str = "") -> "LegacySkill":
        data = [int(v) for v in data]
        if not data:
            raise ValueError(f"{name}: empty array")
        period = data[0]
        if period == 0:
            raise ValueError(f"{name}: period 0")
        hdr = 4 if period > 0 else 7
        size = DOF if period == 1 else (WALKING_DOF if period > 1 else DOF + 4)
        want = hdr + abs(period) * size
        if len(data) != want:
            raise ValueError(f"{name}: {len(data)} values, period {period} needs {want}")
        s = cls(name=name, period=period, roll=data[1], pitch=data[2], angle_ratio=data[3],
                skill_type=skill_type)
        if period < 0:
            s.loop = tuple(v & 0xFF for v in data[4:7])
        for k in range(abs(period)):
            row = data[hdr + k * size: hdr + (k + 1) * size]
            if period < 0:
                s.frames.append(row[:DOF])
                s.extras.append(tuple(row[DOF:]))
            else:
                s.frames.append(row)
        return s

    def to_array(self) -> list[int]:
        out = [self.period, self.roll, self.pitch, self.angle_ratio]
        if self.period < 0:
            out += [v if v < 128 else v - 256 for v in self.loop]
        for k, row in enumerate(self.frames):
            out += list(row)
            if self.period < 0:
                out += list(self.extras[k])
        return out

    def to_c(self) -> str:
        """The array as a C definition in the InstinctNybble.h style."""
        a = self.to_array()
        hdr = 4 if self.period > 0 else 7
        lines = [f"const int8_t {self.name}[] PROGMEM = {{ ", ", ".join(map(str, a[:4])) + ","]
        if self.period < 0:
            lines.append(" " + ", ".join(map(str, a[4:7])) + ", ")
        size = self.frame_size
        for k in range(abs(self.period)):
            row = a[hdr + k * size: hdr + (k + 1) * size]
            lines.append("  " + ", ".join(f"{v:3d}" for v in row) + ",")
        lines.append("};")
        return "\n".join(lines) + "\n"


_ARRAY_RE = re.compile(r"const\s+int8_t\s+(\w+)\s*\[\s*\]\s*PROGMEM\s*=\s*\{(.*?)\}\s*;", re.S)
_NAMES_RE = re.compile(r"skillNameWithType\s*\[\s*\]\s*=\s*\{(.*?)\}\s*;", re.S)


def _strip_comments(text: str) -> str:
    text = re.sub(r"/\*.*?\*/", " ", text, flags=re.S)
    return re.sub(r"//[^\n]*", " ", text)


def parse_text(text: str) -> dict[str, LegacySkill]:
    """All skill arrays in a legacy Instinct*.h text, by array name, in file order."""
    text = _strip_comments(text)
    types: dict[str, str] = {}
    m = _NAMES_RE.search(text)
    if m:
        for tok in re.findall(r'"(\w+)"', m.group(1)):
            types[tok[:-1]] = tok[-1]
    out: dict[str, LegacySkill] = {}
    for m in _ARRAY_RE.finditer(text):
        name = m.group(1)
        vals = [int(v) for v in m.group(2).replace("\n", " ").split(",") if v.strip()]
        out[name] = LegacySkill.from_array(name, vals, types.get(name, ""))
    return out


def parse_file(path: str | Path = DEFAULT_PATH) -> dict[str, LegacySkill]:
    return parse_text(Path(path).read_text())


# ---------------------------------------------------------------------------
# The original firmware's timing (the engine's, kernel/mind/engine/skill.cpp, is the same)

def transform_passes(max_diff: float, speed: int) -> int:
    """Passes legacy transform() makes for a frame whose largest joint change
    is ``max_diff`` deg at ``speed``: round(max_diff / (speed/4)) + 1 (the
    Arduino round(), half away from zero); one for speed <= 0 (a jump)."""
    if speed <= 0:
        return 1
    return _round(max_diff / (speed / 4.0)) + 1


def passes_to_ticks(passes: int) -> int:
    """Kilo ticks (20 ms) for ``passes`` legacy passes at LEGACY_STEP_MS, to the nearest tick, >= 1."""
    return max(1, _round(passes * LEGACY_STEP_MS / TICK_MS))


def speed_to_ticks(max_diff: float, speed: int) -> int:
    """Keyframe dur in ticks for a legacy frame: its transform() passes at
    LEGACY_STEP_MS each; speed <= 0 (a jump) -> 1."""
    return 1 if speed <= 0 else passes_to_ticks(transform_passes(max_diff, speed))


def delay_to_ticks(delay: int) -> int:
    """Legacy delay(|delay|·50 ms) → hold ticks, rounded half up."""
    return _round(abs(delay) * LEGACY_DELAY_MS / TICK_MS)
