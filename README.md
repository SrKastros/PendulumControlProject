# Pendulum Control

[![CI](https://github.com/SrKastros/PendulumControlProject/actions/workflows/ci.yml/badge.svg)](https://github.com/SrKastros/PendulumControlProject/actions/workflows/ci.yml)

A double pendulum robot to print, build and test control algorithms on. Both joints are driven and turn without end. An algorithm
sends the same command to MuJoCo, Isaac Lab, Gazebo and the motor drive of the real robot, also through ROS 2.

<p align="center">
  <img width="62%" alt="The robot: printed tower on a square base, two links in front, two rails with four printed feet" src="docs/media/build/hero.jpg">
  <img width="34%" alt="The links go up, fold, stretch out level and turn without end in MuJoCo" src="docs/media/tour.gif">
</p>

> **Nobody has built this yet.** Everything is calculated or simulated. Have someone qualified check it before you use it.

## Try it

On Ubuntu 24.04:

```sh
sudo apt install g++ cmake ninja-build pkg-config \
    libeigen3-dev nlohmann-json3-dev libgtest-dev libcpp-httplib-dev
cmake -S . -B build -G Ninja && cmake --build build
./build/pendulum_rig
```

Open <http://localhost:8080>. Check **Simulation** and wait for **Ready**. The built-in model starts hanging and confirms its reference automatically. Press **Start motors** and then **Both up**. Use **Stop motors** to end the simulation's motion.

See the [command contract](docs/es/contrato.md), [digital mechanical and electrical audit](docs/es/auditoria-fisica.md) and [validation results](docs/es/validacion.md) in Spanish.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/operator-screen-dark.png">
  <img width="100%" alt="Operator screen: both links, their angles, start and stop buttons, motion commands, simulated faults and live charts" src="docs/media/operator-screen-light.png">
</picture>

## Simulate and train

| Where | Start the robot | Drive it |
| --- | --- | --- |
| Built in | | `./build/pendulum_rig` |
| MuJoCo | `pendulum-lab serve --view` | `./build/pendulum_rig --backend link` |
| Isaac Lab | `pendulum-lab serve --sim isaac` | the same |
| Gazebo | `simulators/gazebo/run.sh` | the same |
| ROS 2, with any of them | | `ros2 launch pendulum_ros pendulum.launch.py` |

```sh
pip install -e 'python[mujoco]'
pendulum-lab train                        # --install replaces config/policy_rl.json
./build/pendulum_sim --controller all     # compare: pid, mpc, neural, cascade, rl
```

## Guides

| | |
| --- | --- |
| **Learn control with it:** PID, LQR, MPC, imitation, reinforcement | [curso](curso/README.md), in Spanish |
| Simulate, train, add your algorithm | [simulation](docs/simulation.md) · [español](docs/es/simular.md) |
| Use ROS 2 | [ros2](docs/ros2.md) |
| Print and build | [build](docs/build.md) · [español](docs/es/construir.md) · [parts to buy](hardware/parts.csv) · [wiring](docs/wiring.md) |
| Start the real robot | **[safety](docs/safety.md)** · [XDrive](docs/xdrive.md) · [first start and PID position test](docs/bring-up.md) · [what to measure](docs/assumptions.md) |
| Understand it | [code](docs/architecture.md) · [maths](docs/model.md) · [strength](docs/strength.md) |
| Change the 3D model | [hardware](hardware/README.md) |

## The robot

| | |
| --- | --- |
| Motors | Two 5010, 360 KV, in the tower, each with a 3.75 to 1 belt drive: 0.40 N·m at each joint |
| Links | 139.7 mm and 110 mm, printed in PETG |
| Electronics | Makerbase XDrive 3.6 (copy of the ODrive 3.6), Raspberry Pi 3 with CAN board, two AS5048A encoders, closed 24 V supply |
| Size | Base 214 x 214 mm, about 550 mm high with the arm up, about 4.2 kg |
| Cost | About 324 EUR, without motors, ODrive, Raspberry Pi, belts, 6705 bearings and shipping |
