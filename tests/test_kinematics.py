# SPDX-License-Identifier: Apache-2.0
"""One formula for every base, checked against each base's own, written out by hand."""
import math
import pathlib
import sys
import unittest

sys.path.insert(0, str(pathlib.Path(__file__).resolve().parent.parent))
from open_robots import model
from open_robots.kinematics import Wheel, wheel_speeds

TWISTS = [(0.5, 0, 0), (0, 0.5, 0), (0, 0, 1.0), (0.3, -0.2, 0.5), (-0.1, 0.4, -1.2)]


def ring(n, first_deg, arm, radius):
    """n omni wheels evenly around the centre, each rolling anticlockwise."""
    out = []
    for i in range(n):
        t = math.radians(first_deg + 360 * i / n)
        out.append(Wheel(f"w{i}", arm * math.cos(t), arm * math.sin(t), t + math.pi / 2, math.pi / 2, radius))
    return out


class Kinematics(unittest.TestCase):
    def check(self, wheels, by_hand):
        for t in TWISTS:
            for got, want in zip(wheel_speeds(wheels, t), by_hand(*t), strict=True):
                self.assertAlmostEqual(got, want, places=12)

    def test_mecanum4_is_the_textbook_formula(self):
        wheels = model.wheels(model.load_profile("mecanum4"))
        self.assertEqual([w.name for w in wheels], ["fl", "fr", "rl", "rr"])
        r, k = 0.0762, 0.195 + 0.195
        self.check(wheels, lambda vx, vy, wz: [(vx - vy - k * wz) / r, (vx + vy + k * wz) / r,
                                               (vx + vy - k * wz) / r, (vx - vy + k * wz) / r])

    def test_omni_wheels_on_a_ring(self):
        for n, first in ((3, 90), (4, 45)):
            arm, r = 0.2, 0.05
            angles = [math.radians(first + 360 * i / n) for i in range(n)]
            self.check(ring(n, first, arm, r), lambda vx, vy, wz: [
                (-math.sin(a) * vx + math.cos(a) * vy + arm * wz) / r for a in angles])

    def test_a_wheel_that_cannot_push_is_refused(self):
        with self.assertRaises(ValueError):
            Wheel("w", 0, 0, 0, 0, 0.05)
        with self.assertRaises(ValueError):
            Wheel("w", 0, 0, 0, math.pi / 4, 0)


if __name__ == "__main__":
    unittest.main()
