"""Finger gap <-> position command, see e0509_gripper_description/docs/gripper_width_calibration.md.

W(c) = 2 (xd + r cos(theta0 + k (c + pulse_offset))) + width_offset   [mm]

xd, r, theta0: Notion circle fit of the finger linkage. k, pulse_offset, width_offset:
stock-fingertip ruler sweep of 2026-12-26 (13 points, 52..666 pulses), constrained so the
tips touch (W = 0) at 734 pulses. Residual rms 0.19 mm, max 0.45 mm.
These three are setup-specific: re-check after any gripper, robot, fingertip or control
software change.
"""
from dataclasses import dataclass
import math


@dataclass
class WidthModel:
    xd: float = 4.446124
    r: float = 56.302390
    theta0: float = 0.532602
    k: float = 0.00149850
    pulse_offset: float = 29.7269
    width_offset: float = 3.0496

    def width_mm(self, pulse):
        return 2.0 * (self.xd + self.r * math.cos(self.theta0 + self.k * (pulse + self.pulse_offset))) \
            + self.width_offset

    def pulse_for_width(self, width_mm):
        c = ((width_mm - self.width_offset) / 2.0 - self.xd) / self.r
        c = max(-1.0, min(1.0, c))
        return round((math.acos(c) - self.theta0) / self.k - self.pulse_offset)
