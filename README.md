# Pendulum Control

[![CI](https://github.com/SrKastros/PendulumControlProject/actions/workflows/ci.yml/badge.svg)](https://github.com/SrKastros/PendulumControlProject/actions/workflows/ci.yml)

A small double pendulum robot that you can print and build. Both joints are driven and turn without
end, because both motors stay in the tower and no wire crosses a joint. All electronics are in the
base. This repository holds everything: the printed parts, the parts list, the building guide, the
physics, five controllers in C++20, the safety layer, the operator screen, and models with a training package for MuJoCo,
Isaac Lab and Gazebo.

**[Build it step by step](docs/build.md)** · **[Constrúyelo paso a paso](docs/es/construir.md)** ·
[Parts list](hardware/parts.csv) · [Wiring](docs/wiring.md) · [Does it hold?](docs/strength.md) · **[Simulate and train](docs/simulation.md)** · **[Simular y entrenar](docs/es/simular.md)**

<p align="center">
  <img width="62%" alt="The robot: printed tower on a square base, two links in front, two rails with four printed feet" src="docs/media/build/hero.jpg">
  <img width="34%" alt="The links go up, fold, stretch out level and turn without end in MuJoCo" src="docs/media/tour.gif">
</p>

> **Nobody has built this yet.** Sizes come from datasheets and sellers' pages, loads are calculated
> and every motion is simulated. Have someone qualified check the design before you use it.
> [docs/assumptions.md](docs/assumptions.md) lists what to measure on your own parts.

## Try it without hardware

You need Ubuntu 24.04, or another Linux with the same packages.

```sh
sudo apt install g++ cmake ninja-build pkg-config \
    libeigen3-dev nlohmann-json3-dev libgtest-dev libcpp-httplib-dev
cmake -S . -B build -G Ninja
cmake --build build
./build/pendulum_rig
```

Open <http://localhost:8080>, press **Both links hang straight and still**, wait for **Ready** and press
**Start motors**. Then move or spin each link, cut the CAN cable or unplug an encoder, and watch how the robot reacts.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/operator-screen-dark.png">
  <img width="100%" alt="Operator screen: both links, their angles, start and stop buttons, motion commands, simulated faults and live charts" src="docs/media/operator-screen-light.png">
</picture>

## Simulate and train

Every algorithm sends the same command, in every simulator and to the ODrive: angle, speed or torque of both links, in the modes of
the ODrive. It passes through the same safety layer, driver and CAN messages each time, and only the last step differs.

| Where | Start the robot | Drive it |
| --- | --- | --- |
| Built in | | `./build/pendulum_rig` |
| MuJoCo | `pendulum-lab serve --view` | `./build/pendulum_rig --backend link` |
| Isaac Lab | `pendulum-lab serve --sim isaac` | the same |
| Gazebo | `simulators/gazebo/run.sh` | the same |
| Real robot | | `./build/pendulum_rig --backend odrive`, after [the first start](docs/bring-up.md) |

Train a policy in MuJoCo on a normal computer, or in Isaac Lab on an NVIDIA GPU, and let it follow the tour:

```sh
pip install -e 'python[mujoco]'
pendulum-lab train --install
./build/pendulum_sim --controller rl
```

[docs/simulation.md](docs/simulation.md) explains the installation, the task, and how to try your own algorithm.

## The robot

| Part | Used here |
| --- | --- |
| Motors | Two 5010, 360 KV, each behind a printed 3.75 to 1 belt drive: 0.40 N·m at each joint |
| Links | 139.7 mm and 110 mm, printed solid in PETG |
| Printed parts | Twenty-three designs, 29 pieces, about 2.3 kg of PETG, on a 220 mm printer |
| Bought mechanical parts | GT2 belts, thin bearings 6707, 6705 and 6702, two rails, screws and inserts. All come in their final size: nothing is sawn, filed or drilled |
| Shafts | Printed, 35, 25 and 15 mm thick, each on two bearings. Every pulley turns round a bearing, so belts do not bend the shafts. A steel M5 with a lock nut runs through the two thinner ones |
| Sensors | One AS5048A magnetic encoder at each motor, in a pocket with a screwed clip. The magnet is locked in its own cap |
| Mount | Two aluminium rails of 500 mm under the base, joined to an H by a printed crosspiece, with a printed foot and rubber on each end. Nothing is fixed to the table |
| Electronics | ODrive 3.6 clone, Raspberry Pi 3 with a CAN board, closed 24 V 5 A supply, all in the base |
| Safety | Stop button that cuts the motor supply, brake resistor with a thermal cut-out. No screen: keep 2.5 m away |
| Size and mass | Base 214 x 214 mm, feet 508 x 298 mm, about 550 mm high with the arm up. About 4.2 kg, estimated from the 3D model |
| Cost | About 324 EUR in Spain without motors, ODrive, Raspberry Pi, belts, 6705 bearings and shipping. Most prices are estimates |

<p align="center">
  <img width="49%" alt="Electronics on the floor of the base with labels" src="docs/media/build/electronics_en.jpg">
  <img width="49%" alt="All parts of the robot in their order" src="docs/media/build/exploded_en.jpg">
</p>

## The controllers

All follow the same smooth reference. All but `rl` start from the torque that the model asks for:

| Controller | Idea | Largest error, link 1 / link 2 |
| --- | --- | --- |
| `pid` | A PID on each angle, through the mass matrix of the model | 0.30° / 0.28° |
| `mpc` | Plans 0.1 s ahead within the torque limits | 0.36° / 0.38° |
| `neural` | Network of 1,408 weights trained to imitate the MPC | 0.35° / 0.39° |
| `cascade` | Sends angles; the loops inside the ODrive do the rest | 1.39° / 1.39° |
| `rl` | Network trained by reinforcement learning, without the model | 0.59° / 0.69° |

Simulated with encoder noise and one period of delay, during a tour of 14 s: up, folded, level, and
turning in opposite ways at 5 rad/s. The numbers leave out belt stretch and encoder error, which add a
few tenths of a degree or more on a real robot. Reproduce them with `./build/pendulum_sim --controller all`.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/controllers-dark.svg">
  <img width="100%" alt="Angles of both links and torques over time for every controller, simulated in MuJoCo" src="docs/media/controllers-light.svg">
</picture>

## Status

| Part | Checked | Real robot |
| --- | --- | --- |
| Mechanism | Fits, full turns and the order of assembly in the 3D model | Not built |
| Strength | Finite elements and hand calculations, [results](docs/strength.md) | Not tested |
| Model and controllers | Tests, and comparison with MuJoCo, Isaac Lab and Gazebo | Not run |
| Training | In MuJoCo on a processor. Isaac Lab only for a short test, without a GPU | Not run |
| Safety layer | More than 40 fault and recovery tests for each firmware version | Not run |
| Wiring | Every wire checked against pin tables and software settings | Not built |

## Safety

Read [docs/safety.md](docs/safety.md) before you connect a motor.

- The program never starts the motors by itself, and one class checks every command before it is sent.
- A stop takes the torque away. It does not brake: **the arm falls.**
- There is no screen, and a broken link would fly sideways or up. Wear safety glasses, stand behind the robot beside the
  stop button, and keep everybody 2.5 m away in front and at the sides.
- It stands on its own feet. A pull of 0.9 kg at the tip of the raised arm tips it over, so nobody may lean on it.
- This is a laboratory robot, not a certified machine.

`pendulum_rig --backend odrive` moves real motors. It refuses to start until both encoder zeros have been
measured. Follow [docs/bring-up.md](docs/bring-up.md) stage by stage.

## Guides

| To | Read |
| --- | --- |
| Print and build the robot | [docs/build.md](docs/build.md), [en español](docs/es/construir.md) |
| Buy the parts | [hardware/parts.csv](hardware/parts.csv) |
| Wire it | [docs/wiring.md](docs/wiring.md) |
| Start it for the first time | [docs/bring-up.md](docs/bring-up.md) |
| Know what can go wrong and what stops it | [docs/safety.md](docs/safety.md) |
| See the loads and stresses | [docs/strength.md](docs/strength.md) |
| See which values are guesses | [docs/assumptions.md](docs/assumptions.md) |
| Follow the maths | [docs/model.md](docs/model.md) |
| Simulate, train and try your own algorithm | [docs/simulation.md](docs/simulation.md), [en español](docs/es/simular.md) |
| Find your way in the code | [docs/architecture.md](docs/architecture.md) |
| Change the 3D model | [hardware/README.md](hardware/README.md) |
| Take over the project | [docs/HANDOFF.md](docs/HANDOFF.md) |

## Development

| Task | Command |
| --- | --- |
| All C++ tests | `ctest --test-dir build --output-on-failure` |
| Strict build, sanitizers | configure with `-DPENDULUM_WARNINGS_AS_ERRORS=ON`, `-DPENDULUM_SANITIZE=ON` |
| Reference documentation | install `doxygen`, configure with `-DPENDULUM_BUILD_DOCS=ON`, build `docs`, open `build/docs/html/index.html` |
| MuJoCo comparison | configure with `-DPENDULUM_MUJOCO_DIR=<folder of the mujoco Python package>`, run `./build/pendulum_mujoco` |
| Python package | `pip install -e "python[mujoco,test]"`, then `pytest python/tests` |
| The control program on a simulator | `tools/check_link.sh pendulum-lab serve` |
| Train the networks again | `./build/train_policy` (one minute), `pendulum-lab train --install` (20 minutes on four cores) |
| 3D model, printable files, checks | see [hardware/README.md](hardware/README.md) |
| Film and charts on this page | `./build/pendulum_mujoco runs && python tools/make_media.py runs` |

CI runs the tests with GCC, with Clang and sanitizers and on 64-bit Arm. It also runs the wiring, setup and geometry checks and
the MuJoCo comparison, trains for a moment in MuJoCo and Isaac Lab, and lets the control program drive the tour on MuJoCo, Isaac
Lab and Gazebo.
