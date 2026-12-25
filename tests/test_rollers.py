# SPDX-License-Identifier: Apache-2.0
"""mecanum4 in MuJoCo moves as its kinematics say, because its rollers roll.

The tolerance, 5 % at constant speed, was fixed before this test was written
(open-robots #1). It is not to be loosened to make a run pass.
"""
import copy
import math
import pathlib
import subprocess
import sys
import unittest

ROOT = pathlib.Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
from open_robots import model, sim

TOLERANCE_PERCENT = 5.0
TWISTS = [(0.5, 0, 0), (0, 0.5, 0), (0, 0, 1.0), (-0.3, 0, 0), (0, -0.1, 0), (0.35, 0.35, 0), (0.3, -0.2, 0.5)]
PROFILE = model.load_profile("mecanum4")
WHEELS = model.wheels(PROFILE)
ARM = max(math.hypot(w.x, w.y) for w in WHEELS)


def error(twist, profile=PROFILE, free_rollers=True):
    run = sim.Run(model.mjcf(profile, free_rollers=free_rollers), WHEELS, twist)
    got = sim.measure(run)
    return got, sim.error_percent(got, twist, ARM)


def md5_of_a_run():
    run = sim.Run(model.mjcf(PROFILE), WHEELS, (0.3, -0.2, 0.5))
    for _ in range(2000):
        run.step()
    return run.md5()


class Rollers(unittest.TestCase):
    def test_moves_as_the_kinematics_say(self):
        for twist in TWISTS:
            with self.subTest(twist=twist):
                got, e = error(twist)
                print(f"  {str(twist):18} moved ({got[0]:+.4f}, {got[1]:+.4f}, {got[2]:+.4f})  error {e:.2f} %")
                self.assertLess(e, TOLERANCE_PERCENT)

    def test_estimated_values_do_not_decide_the_result(self):
        for key, values in (("floor_friction", (0.3, 1.2)), ("body_mass_kg", (10, 60))):
            for value in values:
                with self.subTest(key=key, value=value):
                    p = copy.deepcopy(PROFILE)
                    p[key]["value"] = value
                    _, e = error((0, 0.5, 0), p)
                    print(f"  {key} {value}: error {e:.2f} %")
                    self.assertLess(e, TOLERANCE_PERCENT)

    def test_control_without_roller_joints_it_cannot_move_sideways(self):
        # The joints are left out. A huge damping would not hold the rollers:
        # MuJoCo's contact solver does not count it.
        got, e = error((0, 0.5, 0), free_rollers=False)
        print(f"  rollers fixed: moved {got[1]:+.4f} m/s sideways, error {e:.0f} %")
        self.assertGreater(e, 90)

    def test_two_runs_are_the_same_bit_for_bit(self):
        cmd = [sys.executable, "-E", "-s", __file__, "--md5"]
        one, two = (subprocess.run(cmd, check=True, capture_output=True, text=True).stdout for _ in range(2))
        print("  md5 of a run:", one.strip())
        self.assertEqual(one, two)
        self.assertEqual(len(one.strip()), 32)


if __name__ == "__main__":
    if sys.argv[1:] == ["--md5"]:
        print(md5_of_a_run())
    else:
        unittest.main()
