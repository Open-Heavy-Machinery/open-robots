# SPDX-License-Identifier: Apache-2.0
"""The robot's body in MuJoCo, stepped by a bench through open-tick's co-simulation link.

The bench (build/mecanum4-sim) starts this program; it is not run by hand. At
each step the drives say what their motors do, MuJoCo advances one step, and
the motors' motion goes back. The bench owns time.
"""
import argparse
import math
import pathlib
import sys
import time

import mujoco

from . import model, sim

sys.path.append(str(pathlib.Path(__file__).resolve().parent.parent / "external" / "open-tick" / "tools" / "cosim"))
import otk_cosim  # noqa: E402

TURN = 2 * math.pi


class Body:
    def __init__(self, profile, view=False):
        self.wheels = [w["name"] for w in profile["wheels"]]
        self.ratio = model.motor_per_wheel(profile)
        self.gain = profile["servo_gain_nms"]["value"]
        self.drag = profile["unpowered_drag_nms"]["value"]
        self.model = mujoco.MjModel.from_xml_string(model.mjcf(profile))
        self.data = mujoco.MjData(self.model)
        joints = [self.model.joint(w) for w in self.wheels]
        self.q = [j.qposadr[0] for j in joints]
        self.v = [j.dofadr[0] for j in joints]
        self.base = self.model.body("base").id
        mujoco.mj_forward(self.model, self.data)
        self.travel = sim.Travel(sim.pose(self.data, self.base))
        self.view = open_window(self.model, self.data) if view else None
        self.next_sync = 0.0

    def step(self, _k, values):
        for i, ratio in enumerate(self.ratio):
            powered, speed = values[2 * i], values[2 * i + 1]
            # A powered motor holds its speed; the others only brake a little.
            self.model.actuator_gainprm[i, 0] = self.gain if powered else 0.0
            self.model.actuator_biasprm[i, 2] = -self.gain if powered else -self.drag
            self.data.ctrl[i] = speed * TURN / ratio
        if self.view:
            with self.view.lock():
                mujoco.mj_step(self.model, self.data)
            if time.monotonic() >= self.next_sync:
                self.view.sync()
                self.next_sync = time.monotonic() + 1 / 60
        else:
            mujoco.mj_step(self.model, self.data)
        if self.data.warning.number.any():
            raise RuntimeError(f"MuJoCo warned at t = {self.data.time:.3f} s: the run is not valid")
        self.travel.update(sim.pose(self.data, self.base))
        out = []
        for q, v, ratio in zip(self.q, self.v, self.ratio):
            out += [float(self.data.qpos[q]) * ratio / TURN, float(self.data.qvel[v]) * ratio / TURN]
        closed = self.view is not None and not self.view.is_running()
        return out + [float(t) for t in self.travel.total] + [1.0 if closed else 0.0]


def open_window(m, d):
    import mujoco.viewer
    view = mujoco.viewer.launch_passive(m, d)
    with view.lock():
        view.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
        view.cam.trackbodyid = m.body("base").id
        view.cam.distance, view.cam.elevation, view.cam.azimuth = 1.8, -30, 140
    return view


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("robot")
    ap.add_argument("--view", action="store_true", help="show the robot in a window")
    a = ap.parse_args()
    body = Body(model.load_profile(a.robot), a.view)
    peer = otk_cosim.Peer(
        step_ns=round(body.model.opt.timestep * 1e9),
        to_peer=[f"{w}.{x}" for w in body.wheels for x in ("powered", "motor_rev_s")],
        to_bench=[f"{w}.{x}" for w in body.wheels for x in ("motor_rev", "motor_rev_s")]
        + ["base.forward_m", "base.left_m", "base.turned_rad", "window_closed"])
    code = peer.run(body.step)
    if body.view:
        body.view.close()
        sim.wait_for_window()
    return code


if __name__ == "__main__":
    raise SystemExit(main())
