# Roadmap

What is being built now is in the family's [public roadmap](https://github.com/orgs/Open-Heavy-Machinery/projects/1). This page says where open-robots is going. Everything unticked is *(planned)*.

## v0.1: a robot that moves over CAN

The requirement and the acceptance criteria are in [#1](https://github.com/Open-Heavy-Machinery/open-robots/issues/1).

- [x] `mecanum4` in MuJoCo, with its rollers, following its kinematics within 5 %
- [x] One inverse kinematics for any base on mecanum or omni wheels
- [x] `odrive_s1`: a simulated ODrive S1 that speaks CANSimple
- [x] The base and its four drives in lockstep, through [open-tick](https://github.com/Open-Heavy-Machinery/open-tick)'s co-simulation link
- [x] A reference controller, and the bench in memory and on `vcan`

## After v0.1

- **v0.2, the robot senses and fails:** a first IMU, other basic sensors, and the drive's watchdog and errors. A controller can then be tested against a device that stops answering.
- **v0.3, the same drives moving a robot in Gazebo.** Many teams already run their ROS 2 stack there. Their robot would then move because their controller commanded its motors over CAN, and not because the simulator was told where to go. The simulated drives do not depend on MuJoCo, so that they can be reused here.
- **Motors driven by PWM and direction,** with encoders.
- **Bases with three and four omni wheels.** The kinematics cover them already.
- **Real robots,** with their own meshes and electronics, in a repository of their own: `open-omni`.

## Further on: real pins

A controller on a real board should be able to drive the simulated robot through the wires it would use on the real one. Each actuator would be instantiated on its own, on the transport it needs:

- **A drive on CAN** is one more node on the bus. Four ODrives need one CAN bus and four node IDs.
- **A generic motor** needs PWM and direction read from the controller's pins, and encoder edges sent back. With a two-channel encoder that is four signals per motor, 16 for a four-wheel base.

The board that reads and writes those pins (a Raspberry Pi Pico or an FPGA) belongs to open-tick, whose [roadmap](https://github.com/Open-Heavy-Machinery/open-tick/blob/main/ROADMAP.md) has the bridges. open-robots brings the motors, the encoders and the robot behind them.
