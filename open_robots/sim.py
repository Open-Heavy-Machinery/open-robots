# SPDX-License-Identifier: Apache-2.0
"""Runs a robot's model with a constant twist and measures how it moves."""
import hashlib
import math
import pathlib
import sys

import mujoco
import numpy as np

from .kinematics import wheel_speeds

_WANTED = next(line.split("==")[1].split()[0]
               for line in (pathlib.Path(__file__).parents[1] / "requirements.txt").read_text().splitlines()
               if line.startswith("mujoco=="))
if mujoco.__version__ != _WANTED:
    sys.exit(f"open-robots needs MuJoCo {_WANTED}, but Python loaded {mujoco.__version__} from {mujoco.__file__}.\n"
             "Activate the virtual environment. If it is active, PYTHONPATH (ROS sets it) is hiding its packages: "
             "run `unset PYTHONPATH`, then `pip install -r requirements.txt` again.")


class Run:
    """One simulated run. The wheels' speeds ramp up to the twist's over `ramp` seconds."""

    def __init__(self, xml, wheels, twist, ramp=0.5):
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.data = mujoco.MjData(self.model)
        self.target = np.array(wheel_speeds(wheels, twist))
        self.ramp = ramp
        self._base = self.model.body("base").id
        self._md5 = hashlib.md5()

    def step(self):
        share = 1.0 if self.ramp <= 0 else min(1.0, self.data.time / self.ramp)
        self.data.ctrl[:] = self.target * share
        mujoco.mj_step(self.model, self.data)
        self._md5.update(self.data.qpos.tobytes())
        if self.data.warning.number.any():
            raise RuntimeError(f"MuJoCo warned at t = {self.data.time:.3f} s: the run is not valid")

    def pose(self):
        """x, y in metres and yaw in radians, in (-pi, pi]."""
        q = self.data.xquat[self._base]
        yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
        return self.data.xpos[self._base][0], self.data.xpos[self._base][1], yaw

    def md5(self):
        """Of every position of every step: two runs are the same only if this is."""
        return self._md5.hexdigest()


def measure(run, seconds=3.0, settle=1.0):
    """The mean twist in the base's own frame, after `settle` seconds."""
    dt = run.model.opt.timestep
    for _ in range(round(settle / dt)):
        run.step()
    total, last = np.zeros(3), run.pose()
    n = round(seconds / dt)
    for _ in range(n):
        run.step()
        now = run.pose()
        dx, dy = now[0] - last[0], now[1] - last[1]
        dyaw = math.remainder(now[2] - last[2], 2 * math.pi)
        c, s = math.cos(last[2] + dyaw / 2), math.sin(last[2] + dyaw / 2)
        total += (c * dx + s * dy, -s * dx + c * dy, dyaw)
        last = now
    return total / (n * dt)


def error_percent(measured, twist, arm):
    """The worse of the linear and the turning error, in % of the twist's size.

    Turning counts as the speed it gives a point `arm` metres from the centre."""
    size = max(math.hypot(twist[0], twist[1]), abs(twist[2]) * arm)
    linear = math.hypot(measured[0] - twist[0], measured[1] - twist[1])
    return 100 * max(linear, abs(measured[2] - twist[2]) * arm) / size
