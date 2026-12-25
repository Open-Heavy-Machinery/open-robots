# SPDX-License-Identifier: Apache-2.0
"""Runs a robot's model with a constant twist and measures how it moves."""
import hashlib
import math
import pathlib
import sys
import threading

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


def pose(data, body):
    """x, y in metres and yaw in radians, in (-pi, pi]."""
    q = data.xquat[body]
    yaw = math.atan2(2 * (q[0] * q[3] + q[1] * q[2]), 1 - 2 * (q[2] ** 2 + q[3] ** 2))
    return data.xpos[body][0], data.xpos[body][1], yaw


class Travel:
    """How far the base has gone forward, to its left and round, each in its own moving frame."""

    def __init__(self, start):
        self.total, self._last = np.zeros(3), start

    def update(self, now):
        last, self._last = self._last, now
        dx, dy = now[0] - last[0], now[1] - last[1]
        dyaw = math.remainder(now[2] - last[2], 2 * math.pi)
        c, s = math.cos(last[2] + dyaw / 2), math.sin(last[2] + dyaw / 2)
        self.total += (c * dx + s * dy, -s * dx + c * dy, dyaw)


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
        return pose(self.data, self._base)

    def md5(self):
        """Of every position of every step: two runs are the same only if this is."""
        return self._md5.hexdigest()


def measure(run, seconds=3.0, settle=1.0):
    """The mean twist in the base's own frame, after `settle` seconds."""
    dt = run.model.opt.timestep
    for _ in range(round(settle / dt)):
        run.step()
    travel = Travel(run.pose())
    n = round(seconds / dt)
    for _ in range(n):
        run.step()
        travel.update(run.pose())
    return travel.total / (n * dt)


def wait_for_window():
    """After closing MuJoCo's window: it does not wait for the window's thread, and exiting before it crashes."""
    for thread in threading.enumerate():
        if thread is not threading.current_thread():
            thread.join(timeout=10)


def error_percent(measured, twist, arm):
    """The worse of the linear and the turning error, in % of the twist's size.

    Turning counts as the speed it gives a point `arm` metres from the centre."""
    size = max(math.hypot(twist[0], twist[1]), abs(twist[2]) * arm)
    linear = math.hypot(measured[0] - twist[0], measured[1] - twist[1])
    return 100 * max(linear, abs(measured[2] - twist[2]) * arm) / size
