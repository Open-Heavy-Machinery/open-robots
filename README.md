# open-robots

Simulated robots you drive as you would drive the real one: by commanding their motors. The first is a four-wheel mecanum base in [MuJoCo](https://mujoco.org), with every roller modelled. It is part of [Open Heavy Machinery](https://open-heavy-machinery.github.io).

**It is early.** Today there are two separate pieces: a base that moves when you give its wheels a speed, and simulated ODrive motor controllers that you command over CAN. Joining them is what [v0.1](https://github.com/Open-Heavy-Machinery/open-robots/issues/1) is for. Anything marked *(planned)* does not exist yet.

![The mecanum4 base in MuJoCo: a blue box on four wheels, each with twelve black rollers at 45 degrees](docs/images/mecanum4.png)

## Try it

On Linux, with CPython 3.10 to 3.12:

```bash
git clone https://github.com/Open-Heavy-Machinery/open-robots.git && cd open-robots
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt

python drive.py --vy 0.3             # slides to the left at 0.3 m/s, in a window
python drive.py --vy 0.3 --measure   # no window: compares the motion with the kinematics
```

`--vx` is forward, `--vy` is to the left and `--wz` turns; combine them as you like.

**If you use ROS,** run `unset PYTHONPATH` before `pip install`, and in every terminal where you use open-robots. ROS sets it, and it hides the packages of the virtual environment. `drive.py` stops and says so if it finds another MuJoCo.

## Command a drive over CAN

You need CMake, a C compiler and `can-utils`. Creating the virtual bus needs sudo, once per boot:

```bash
git submodule update --init
cmake -S . -B build && cmake --build build
sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0

build/odrive-s1-sim vcan0 --node 40
```

In another terminal, command it as you would a real ODrive:

```bash
cansend vcan0 507#0800000000000000   # closed loop control
cansend vcan0 50D#0000004000000000   # 2 rev/s
candump vcan0,509:7FF                # its position and speed, every 10 ms
```

The motor is an ideal shaft with no load. [What the drive simulates, and what it does not](drives/odrive_s1/README.md).

## What it is for

A robot fails for many reasons at once: a loose connector, a wrong sign, a late message. In simulation the hardware is known to be good. A failure there is in the logic, and you can repeat it.

open-robots is built from parts, so that a new robot is a new combination and not new code:

| Part | Today | Next *(planned)* |
|---|---|---|
| **Actuators and sensors**, each a simulated device with a profile of its numbers | ideal speed servos; `odrive_s1`, over CAN | an IMU; PWM motors with encoders |
| **Robots**, which combine them | `mecanum4` | bases with three and four omni wheels |
| **Reference controllers**, so everything runs before you bring yours | the inverse kinematics of any base on mecanum or omni wheels | a controller on the bus |

## How it will fit *(planned)*

```mermaid
flowchart LR
    fw["<b>Your controller</b><br/>you write this"]
    bus(["<b>CAN bus</b><br/>virtual first"])
    subgraph sim ["The simulated robot, on the PC"]
        drives["4 ODrive S1<br/><i>open-robots</i>"]
        base["Mecanum base in MuJoCo<br/><i>open-robots</i>"]
        clock["Clock, scenarios, oracle<br/><i>open-tick</i>"]
    end
    fw <-- "turn at 4 rad/s / turning at 4 rad/s" --> bus
    bus <--> drives
    drives <-. "lockstep" .-> base
    clock -.- drives
    classDef yours fill:#f0883e33,stroke:#f0883e,stroke-width:3px
    classDef here stroke:#8b949e,stroke-width:4px
    class fw yours
    class drives,base here
    style sim fill:#4493f811,stroke:#4493f8,stroke-dasharray:6 6
```

*Your controller (orange) against the simulated robot (blue). The boxes with the thick grey border are this repository. The drives and the base exist today; the lockstep between them does not.*

## How far to trust it

- **It follows its kinematics within 5 %** at constant speed on a flat floor. CI checks this on every change, along with a control: with the rollers fixed, the base cannot move sideways.
- **It has not been compared with a real robot.** The wheel's size and position come from the omnidirectional base of [RoBorregos](https://github.com/RoBorregos/home-custom-base). The masses, the friction and the rollers are estimates. [The profile](robots/mecanum4/profile.json) says which is which.

## Documents

| To… | Read |
|---|---|
| know what comes next | [ROADMAP.md](ROADMAP.md) |
| run the checks, or add a robot | [CONTRIBUTING.md](CONTRIBUTING.md) |

Apache-2.0 ([LICENSE](LICENSE)).
