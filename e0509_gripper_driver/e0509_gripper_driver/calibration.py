"""Finger gap <-> position command, see e0509_gripper_description/docs/gripper_width_calibration.md.

W(c) = 2 (xd + r cos(theta0 + k (c + pulse_offset)))   [mm]
The pulse offset is setup-specific: re-check it after any gripper, robot, fingertip
or control software change.
"""
from dataclasses import dataclass
import math


@dataclass
class WidthModel:
    xd: float = 4.446124
    r: float = 56.302390
    theta0: float = 0.532602
    k: float = 0.00151819
    pulse_offset: float = 11.0

    def width_mm(self, pulse):
        return 2.0 * (self.xd + self.r * math.cos(self.theta0 + self.k * (pulse + self.pulse_offset)))

    def pulse_for_width(self, width_mm):
        c = (width_mm / 2.0 - self.xd) / self.r
        c = max(-1.0, min(1.0, c))
        return round((math.acos(c) - self.theta0) / self.k - self.pulse_offset)
