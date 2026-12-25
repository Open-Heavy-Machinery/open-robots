#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Drive a robot with a constant twist: in MuJoCo's window, or measured without one.

    python drive.py --vy 0.3            0.3 m/s to the left, in a window
    python drive.py --vy 0.3 --measure  no window: prints the motion against the kinematics
"""
import argparse
import math
import threading
import time

from open_robots import model, sim


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--robot", default="mecanum4")
    ap.add_argument("--vx", type=float, default=0.0, help="m/s, forward")
    ap.add_argument("--vy", type=float, default=0.0, help="m/s, to the left")
    ap.add_argument("--wz", type=float, default=0.0, help="rad/s, anticlockwise from above")
    ap.add_argument("--measure", action="store_true", help="no window; print the measured motion")
    ap.add_argument("--seconds", type=float, default=0.0, help="close the window after this long (0: when you close it)")
    a = ap.parse_args()
    twist = (a.vx, a.vy, a.wz)
    if twist == (0, 0, 0):
        twist = (0.2, 0.2, 0.4)
        print("no twist given: vx 0.2 m/s, vy 0.2 m/s, wz 0.4 rad/s")
    profile = model.load_profile(a.robot)
    wheels = model.wheels(profile)
    run = sim.Run(model.mjcf(profile), wheels, twist)
    print("wheel speeds:", ", ".join(f"{w.name} {s:+.2f} rad/s" for w, s in zip(wheels, run.target)))
    if a.measure:
        got = sim.measure(run)
        arm = max(math.hypot(w.x, w.y) for w in wheels)
        print("asked:   vx {:+.3f} m/s, vy {:+.3f} m/s, wz {:+.3f} rad/s".format(*twist))
        print("moved:   vx {:+.3f} m/s, vy {:+.3f} m/s, wz {:+.3f} rad/s".format(*got))
        print(f"error:   {sim.error_percent(got, twist, arm):.2f} %")
        return
    import mujoco.viewer
    with mujoco.viewer.launch_passive(run.model, run.data) as view:
        with view.lock():
            view.cam.type = mujoco.mjtCamera.mjCAMERA_TRACKING
            view.cam.trackbodyid = run.model.body("base").id
            view.cam.distance, view.cam.elevation, view.cam.azimuth = 1.8, -30, 140
        start = time.monotonic()
        while view.is_running() and (a.seconds <= 0 or run.data.time < a.seconds):
            with view.lock():
                while run.data.time < time.monotonic() - start and (a.seconds <= 0 or run.data.time < a.seconds):
                    run.step()
            view.sync()
            time.sleep(1 / 120)
    for thread in threading.enumerate():    # MuJoCo does not wait for its window's thread; exiting before it crashes
        if thread is not threading.current_thread():
            thread.join(timeout=10)
    print(f"window closed after {run.data.time:.1f} s of simulated time")


if __name__ == "__main__":
    main()
