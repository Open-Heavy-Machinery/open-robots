# SPDX-License-Identifier: Apache-2.0
"""Inverse kinematics of any base on rollers, from a description of each wheel.

Frame: x forward, y left, z up. A twist is (vx, vy, wz) in m/s and rad/s.

A wheel stands at (x, y). Its heading is the direction it rolls in, from x
towards y. At the floor, a roller's axis makes the angle `roller` with the
wheel's axle: +45 or -45 degrees on a mecanum wheel, 90 on an omni wheel.

The roller spins freely about its axis, so the floor holds the wheel only
along that axis, d. No slip along d gives the wheel's speed:

    w = d . (v + wz x p) / (R sin(roller))

One formula, so a new base is a new list of wheels and not new code.
"""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Wheel:
    name: str
    x: float        # m, from the base's centre
    y: float        # m
    heading: float  # rad
    roller: float   # rad, from the axle to the roller's axis at the floor
    radius: float   # m

    def __post_init__(self):
        if self.radius <= 0:
            raise ValueError(f"wheel {self.name}: the radius must be positive")
        if abs(math.sin(self.roller)) < 1e-6:
            raise ValueError(f"wheel {self.name}: with the rollers along the axle, turning the wheel moves nothing")


def wheel_speeds(wheels, twist):
    """The speed of each wheel, in rad/s, that moves the base with `twist`."""
    vx, vy, wz = twist
    out = []
    for w in wheels:
        s, c = math.sin(w.roller), math.cos(w.roller)
        dx = s * math.cos(w.heading) - c * math.sin(w.heading)
        dy = s * math.sin(w.heading) + c * math.cos(w.heading)
        out.append((dx * (vx - wz * w.y) + dy * (vy + wz * w.x)) / (w.radius * s))
    return out
