# SPDX-License-Identifier: Apache-2.0
"""A robot's profile (robots/<name>/profile.json) and its MuJoCo model.

The model, and the header that tells the C programs about the wheels, are
written from the profile, never by hand:

    python -m open_robots.model mecanum4            writes mecanum4.xml and mecanum4.h
    python -m open_robots.model mecanum4 --check    exit 1 if it is out of date

Each roller is a free-spinning ellipsoid. Its length is chosen so that it
follows the wheel's round envelope at the contact: a^2 = b (R - b) / sin^2(roller),
with b the roller's radius and R the wheel's. The rollers touch the floor
and nothing else. Each wheel has a velocity servo, which stands in for the
motor and its drive.
"""
import json
import math
import pathlib
import sys

from .kinematics import Wheel

ROOT = pathlib.Path(__file__).resolve().parent.parent


def paths(name):
    d = ROOT / "robots" / name
    return d / "profile.json", d / f"{name}.xml", d / f"{name}.h"


def load_profile(name):
    return json.loads(paths(name)[0].read_text(encoding="utf-8"))


def wheels(profile):
    r = profile["wheel_radius_m"]["value"]
    return [Wheel(w["name"], w["x_m"], w["y_m"], math.radians(w["heading_deg"]), math.radians(w["roller_deg"]), r)
            for w in profile["wheels"]]


def motor_per_wheel(profile):
    """Turns of each motor for one forward turn of its wheel, with its sign."""
    return [w["motor_sign"] * profile["gear_ratio"]["value"] for w in profile["wheels"]]


def _n(*values):
    # + 0.0 turns -0.0 into 0.0
    return " ".join(f"{round(v, 9) + 0.0:.9g}" for v in values)


def mjcf(profile, free_rollers=True, timestep=0.001):
    """The model's XML. free_rollers=False leaves out the rollers' joints: a test's control."""
    v = {k: e["value"] for k, e in profile.items() if isinstance(e, dict) and "value" in e}
    b, n = v["roller_radius_m"], v["rollers_per_wheel"]
    hx, hy, hz = v["body_half_size_m"]
    radius = v["wheel_radius_m"]
    out = [
        f"<!-- Written by open_robots/model.py from robots/{profile['name']}/profile.json. Do not edit. -->",
        f'<mujoco model="{profile["name"]}">',
        f'  <option timestep="{timestep}" integrator="implicitfast" cone="elliptic" impratio="10"/>',
        '  <statistic center="0 0 0.1" extent="0.8"/>',
        '  <visual><map shadowclip="1.5"/><quality shadowsize="4096"/><headlight ambient=".3 .3 .3" diffuse=".35 .35 .35" specular="0 0 0"/></visual>',
        '  <asset>',
        '    <texture name="grid" type="2d" builtin="checker" rgb1=".86 .88 .9" rgb2=".78 .8 .83" width="256" height="256"/>',
        '    <material name="grid" texture="grid" texrepeat="4 4" texuniform="true"/>',
        '    <texture type="skybox" builtin="gradient" rgb1="1 1 1" rgb2=".8 .87 .95" width="256" height="256"/>',
        '  </asset>',
        '  <worldbody>',
        f'    <geom name="floor" type="plane" size="0 0 1" material="grid" contype="0" conaffinity="1" friction="{v["floor_friction"]} 0.005 0.0001"/>',
        f'    <body name="base" pos="{_n(0, 0, radius)}">',
        '      <freejoint name="base"/>',
        '      <light mode="trackcom" pos="0 0 2" dir="0 0 -1" directional="true" diffuse=".45 .45 .45" specular=".1 .1 .1"/>',
        f'      <geom type="box" size="{_n(hx, hy, hz)}" pos="{_n(0, 0, hz)}" mass="{v["body_mass_kg"]}" contype="0" conaffinity="0" rgba=".27 .58 .97 1"/>',
        f'      <geom type="box" size="{_n(0.02, 0.05, 0.01)}" pos="{_n(hx - 0.03, 0, 2 * hz)}" mass="0" contype="0" conaffinity="0" rgba=".94 .53 .24 1"/>',
    ]
    for w in wheels(profile):
        s, c = math.sin(w.roller), math.cos(w.roller)
        a = math.sqrt(b * (w.radius - b)) / abs(s)
        out += [
            f'      <body name="{w.name}" pos="{_n(w.x, w.y, 0)}" quat="{_n(math.cos(w.heading / 2), 0, 0, math.sin(w.heading / 2))}">',
            f'        <joint name="{w.name}" axis="0 1 0" armature="{v["hub_armature_kgm2"]}"/>',
            f'        <geom type="cylinder" size="{_n(w.radius - 2 * b, 0.02)}" zaxis="0 1 0" mass="{v["hub_mass_kg"]}" contype="0" conaffinity="0" rgba=".35 .38 .42 1"/>',
        ]
        for i in range(n):
            p = 2 * math.pi * i / n
            joint = f'<joint name="{w.name}_r{i}" axis="0 0 1" damping="1e-5"/>' if free_rollers else ""
            out.append(
                f'        <body pos="{_n(-(w.radius - b) * math.sin(p), 0, -(w.radius - b) * math.cos(p))}"'
                f' zaxis="{_n(s * math.cos(p), c, -s * math.sin(p))}">{joint}'
                f'<geom type="ellipsoid" size="{_n(b, b, a)}" mass="{v["roller_mass_kg"]}" contype="1" conaffinity="0" rgba=".15 .16 .18 1"/></body>')
        out.append('      </body>')
    out += ['    </body>', '  </worldbody>', '  <actuator>']
    out += [f'    <velocity name="{w.name}" joint="{w.name}" kv="{v["servo_gain_nms"]}"/>' for w in wheels(profile)]
    out += ['  </actuator>', '</mujoco>', '']
    return "\n".join(out)


def header(profile):
    """The wheels and their motors, for the C programs."""
    name = profile["name"]
    up = name.upper()
    rows = [f'    {{"{w.name}", {w.x!r}, {w.y!r}, {w.heading!r}, {w.roller!r}, {w.radius!r}, {float(m)!r}, {p["can_node"]}}},'
            for w, m, p in zip(wheels(profile), motor_per_wheel(profile), profile["wheels"])]
    return "\n".join([
        "/* SPDX-License-Identifier: Apache-2.0 */",
        f"/* Written by open_robots/model.py from robots/{name}/profile.json. Do not edit. */",
        f"#ifndef OPEN_ROBOTS_{up}_H", f"#define OPEN_ROBOTS_{up}_H", "",
        '#include "wheel.h"', "",
        f"#define {up}_WHEELS {len(rows)}",
        f"#define {up}_VEL_RAMP {float(profile['vel_ramp_rev_s2']['value'])!r} /* rev/s^2 of the motor */", "",
        "/* name, x and y in m, heading and roller in rad, radius in m, motor turns per wheel turn, CAN node */",
        f"static const OrWheel {up}[{up}_WHEELS] = {{", *rows, "};", "", "#endif", ""])


def main(argv):
    if len(argv) not in (1, 2) or argv[1:] not in ([], ["--check"]):
        sys.exit("usage: python -m open_robots.model <robot> [--check]")
    profile = load_profile(argv[0])
    for path, text in zip(paths(argv[0])[1:], (mjcf(profile), header(profile))):
        if argv[1:]:
            if not path.exists() or path.read_text(encoding="utf-8") != text:
                sys.exit(f"{path.relative_to(ROOT)} is not what its profile gives: run python -m open_robots.model {argv[0]}")
            print(f"{path.relative_to(ROOT)} matches its profile")
        else:
            path.write_text(text, encoding="utf-8")
            print(f"wrote {path.relative_to(ROOT)}")


if __name__ == "__main__":
    main(sys.argv[1:])
