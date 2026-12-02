"""The kitchen-scale run (docs/self-measurement.md, "With you: the kitchen
scale"): how high Kilo's centre of mass is, and how far to the side, from what
a kitchen scale under one side's feet reads while that side is level with the
other and while the other side stands a little higher.

Kilo holds the calibration posture (C5 once: every joint at 0, the upper legs
straight down, the lower legs level; the board's balance is off there). With
the feet of one side on the scale (``side`` "left" or "right"), the share of
his weight W the scale carries is

    F / W = 1/2 + s (y + h tan(roll)) / T

s +1 for his left side on the scale, -1 for the right; y the centre of mass to
his left of the middle; h its height above the floor; T the feet's spacing
left to right ([model] track); roll the tilt sensor's (TELEMETRY: + left side
down), less its mounting ([model.correction] imu_roll_deg). Raising the other
side tips him toward the scale (or away) and moves the weight on it by
W h tan(roll) / T: that is the height. A straight-line fit over every reading
gives y and h and their +- (from the scatter about the line, at least what a
gram and a tenth of a degree of reading allow).

    kilo model scale --weight 358 --reading left,180,-0.4 --reading left,229,7.9 ...

The height is above the floor in that posture; the model's ``com_dz_mm``
correction is the measured height less the model's own for the same posture
(its feet 45 mm below the shoulder axles, the lower legs on the floor, their
underside foot_r_mm lower).
"""

from __future__ import annotations

import math
from dataclasses import dataclass

import numpy as np

from kilo.planner.model import BodyModel

CALIB_X = (50.0, 50.0, -50.0, -50.0)   # the calibration posture's feet (fk of every joint at 0): x, z mm
CALIB_Z = (45.0, 45.0, 45.0, 45.0)
GRAM_SD = 1.0                          # a kitchen scale's reading
ROLL_SD = 0.1                          # deg: the tilt sensor read by eye off kilo monitor


@dataclass
class Reading:
    side: str          # "left" or "right": the side whose feet are on the scale
    grams: float
    roll_deg: float    # TELEMETRY's roll as read


@dataclass
class ScaleFit:
    h_mm: float        # the centre of mass above the floor
    h_pm: float
    y_mm: float        # ...to his left
    y_pm: float
    model_h_mm: float  # the model's height in the same posture
    com_dz_mm: float   # the correction this says: com_dz_mm moved by (h - model_h)
    n: int


def parse(s: str) -> Reading:
    side, g, r = (p.strip() for p in s.split(","))
    if side not in ("left", "right"):
        raise ValueError(f"--reading {s}: the side is 'left' or 'right'")
    return Reading(side, float(g), float(r))


def model_height(model: BodyModel) -> float:
    """The model's centre of mass above the floor in the calibration posture."""
    _, _, cz = model.com(CALIB_X, CALIB_Z)
    return cz + CALIB_Z[0] + model.foot_r_mm


def fit(readings: list[Reading], weight_g: float, model: BodyModel | None = None) -> ScaleFit:
    model = model or BodyModel()
    T = model.track_mm
    rows, rhs, sd = [], [], []
    for r in readings:
        s = 1.0 if r.side == "left" else -1.0
        t = math.tan(math.radians(r.roll_deg - model.imu_roll_deg))
        rows.append((1.0, t))
        rhs.append(s * (r.grams / weight_g - 0.5) * T)
        h_guess = model_height(model)
        sd.append(math.hypot(GRAM_SD / weight_g * T, h_guess * math.radians(ROLL_SD)))
    A, b = np.array(rows), np.array(rhs)
    if len(readings) < 2 or np.ptp(A[:, 1]) < math.tan(math.radians(2.0)):
        raise ValueError("the scale needs readings at two tilts at least 2 degrees apart (one side raised)")
    sol, *_ = np.linalg.lstsq(A, b, rcond=None)
    res = b - A @ sol
    dof = max(len(b) - 2, 1)
    s2 = max(float(res @ res) / dof, float(np.mean(np.square(sd))))
    cov = s2 * np.linalg.inv(A.T @ A)
    y, h = float(sol[0]), float(sol[1])
    mh = model_height(model)
    return ScaleFit(h, math.sqrt(cov[1, 1]), y, math.sqrt(cov[0, 0]), mh, model.com_dz_mm + (h - mh), len(readings))


def format_fit(f: ScaleFit, model: BodyModel | None = None) -> str:
    model = model or BodyModel()
    return "\n".join([
        f"centre of mass {f.h_mm:.1f} +- {f.h_pm:.1f} mm above the floor in the calibration posture "
        f"(the model: {f.model_h_mm:.1f}); {f.y_mm:+.1f} +- {f.y_pm:.1f} mm to his left (the model: "
        f"{model.com_dy_mm:+.1f}); {f.n} readings",
        f"[model.correction] com_dz_mm: {model.com_dz_mm:.1f} -> {f.com_dz_mm:.1f} if you take it "
        f"({'differs' if abs(f.h_mm - f.model_h_mm) > 2 * f.h_pm else 'matches'} the model at 2 +-)",
    ])
