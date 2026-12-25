# open-robots

Simulated robots you drive as you would drive the real one: by commanding their motors. The first is a four-wheel mecanum base in [MuJoCo](https://mujoco.org), with every roller modelled. It is part of [Open Heavy Machinery](https://open-heavy-machinery.github.io).

**It is early.** Today a controller can drive the base over CAN, through four simulated ODrive motor controllers, and that is all there is: no sensors, and no comparison with a real robot yet. Anything marked *(planned)* does not exist yet.

![The mecanum4 base in MuJoCo: a blue box on four wheels, each with twelve black rollers at 45 degrees](docs/images/mecanum4.png)

## Try it

On Linux, with CPython 3.10 to 3.12, CMake and a C compiler:

```bash
git clone --recurse-submodules https://github.com/Open-Heavy-Machinery/open-robots.git && cd open-robots
python3 -m venv .venv && source .venv/bin/activate
```

Your prompt now starts with `(.venv)`. If it does not, stop: `pip` would install into your own Python. Activate it again in every new terminal.

```bash
pip install -r requirements.txt
cmake -S . -B build && cmake --build build
```

**If you use ROS,** run `unset PYTHONPATH` before `pip install`, and in every terminal where you use open-robots. ROS sets it, and it hides the packages of the virtual environment. The programs stop and say so if they find another MuJoCo.

Create a virtual CAN bus, once per boot, and put the robot on it:

```bash
sudo modprobe vcan && sudo ip link add dev vcan0 type vcan && sudo ip link set up vcan0
build/mecanum4-sim --can vcan0 --view
```

In another terminal, start the reference controller:

```bash
build/mecanum4-control vcan0 --vy 0.3    # slides to the left at 0.3 m/s; Ctrl+C stops it
```

`--vx` is forward, `--vy` is to the left and `--wz` turns; combine them as you like. `candump vcan0` shows the conversation.

## Use your own controller

`mecanum4-control` knows nothing that is not on the bus, so your program can take its place. Each wheel has an ODrive S1 at the node of the [robot's profile](robots/mecanum4/profile.json): front left 40, front right 34, rear left 33, rear right 36. The motors turn 9 times per turn of the wheel, and the two on the left are mounted the other way round. [What a simulated drive answers, and what it does not](drives/odrive_s1/README.md).

For a single motor without a robot, `build/odrive-s1-sim vcan0 --node 40` puts a drive with an ideal shaft on the bus.

## Test without a bus

The same robot runs in memory, as fast as the computer can and with the same result every time:

```bash
build/mecanum4-sim --scenario scenarios/mecanum4/axes.csv --criteria scenarios/mecanum4/axes.accept.csv
```

The scenario says what to ask of the robot and when; the criteria say what must happen. The command fails if one does not. With `--can vcan0` the same criteria grade your controller. `--frames` saves every CAN frame and `--trace` every movement.

## What it is for

A robot fails for many reasons at once: a loose connector, a wrong sign, a late message. In simulation the hardware is known to be good. A failure there is in the logic, and you can repeat it.

open-robots is built from parts, so that a new robot is a new combination and not new code:

| Part | Today | Next *(planned)* |
|---|---|---|
| **Actuators and sensors**, each a simulated device with a profile of its numbers | `odrive_s1`, over CAN | an IMU; PWM motors with encoders |
| **Robots**, which combine them | `mecanum4` | bases with three and four omni wheels |
| **Reference controllers**, so everything runs before you bring yours | one for any base on mecanum or omni wheels with ODrive S1 | |

## How it fits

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

*Your controller (orange) against the simulated robot (blue). The boxes with the thick grey border are this repository. They advance together, one millisecond at a time.*

## How far to trust it

- **It follows its kinematics within 5 %** at constant speed on a flat floor. CI checks this on every change, along with a control: with the rollers fixed, the base cannot move sideways.
- **It has not been compared with a real robot.** The wheel's size and position come from the omnidirectional base of [RoBorregos](https://github.com/RoBorregos/home-custom-base). So do the motors' nodes, gear ratio and ramp. The masses, the friction, the rollers and how the base rolls on without power are estimates. [The profile](robots/mecanum4/profile.json) says which is which.

## Documents

| To… | Read |
|---|---|
| know what comes next | [ROADMAP.md](ROADMAP.md) |
| run the checks, or add a robot | [CONTRIBUTING.md](CONTRIBUTING.md) |

Apache-2.0 ([LICENSE](LICENSE)).
