# Pendulum Control

[![CI](https://github.com/SrKastros/PendulumControlProject/actions/workflows/ci.yml/badge.svg)](https://github.com/SrKastros/PendulumControlProject/actions/workflows/ci.yml)

One small motor swings a double pendulum upright and balances it there. The motor turns the upper
link; the lower link swings freely. This repository holds all of it: the 3D-printed mechanism, the
physics, three controllers in C++20, the safety layer, the ODrive driver and the operator screen.

<p align="center">
  <img width="480" alt="A double pendulum swings up from hanging and balances in MuJoCo" src="docs/media/balance.gif">
</p>

> **Nothing here has run on a real motor yet.** Every result below comes from simulation. That one
> motor drives the shoulder, that the elbow is free and that each joint has an encoder are
> assumptions, and so are several motor values. [docs/assumptions.md](docs/assumptions.md) lists
> them, with how to check each.

## Try it

You need Ubuntu 24.04, or another Linux with the same packages. No hardware is involved.

```sh
sudo apt install g++ cmake ninja-build pkg-config \
    libeigen3-dev nlohmann-json3-dev libgtest-dev libcpp-httplib-dev
cmake -S . -B build -G Ninja
cmake --build build
./build/pendulum_rig
```

Open <http://localhost:8080>, wait for **Ready**, and press **Start motor**. Then push the lower
link, cut the CAN cable or unplug the elbow encoder, and watch how the rig reacts.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/operator-screen-dark.png">
  <img width="100%" alt="Operator screen: angles of both links, state, start and stop buttons, simulated faults and live charts" src="docs/media/operator-screen-light.png">
</picture>

## Status

| Part | Simulation | Real rig |
| --- | --- | --- |
| Model, controllers | Tested, and compared with MuJoCo | Not run |
| Safety layer | More than 40 fault and recovery tests, for each firmware version | Not run |
| ODrive, encoder and stop button drivers | Messages tested against the protocol | Not run |
| Mechanism | Fits, clearances and masses tested in CAD, MuJoCo and Gazebo | Not built |

## The three controllers

The motor gives at most 0.10 N·m, and holding the upper link level already takes 0.08 N·m. So the
links have to be swung up. All controllers follow the same planned swing-up, which takes 2.4 s and
turns the shoulder 187° at most. Then they balance:

| Controller | Idea | Largest sway | With 1° error in the elbow's zero |
| --- | --- | --- | --- |
| `pid` | PID on the upper link and PD on the lower one | 1.6° | 1.5° |
| `mpc` | Plans 50 steps ahead within the torque limit | 1.4° | 6.6° |
| `neural` | Network of 1,248 weights trained to imitate the MPC | 1.4° | 6.1° |

After a fall, each lets the links settle, turns the shoulder back so that its cable unwinds, and
tries again.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/controllers-dark.svg">
  <img width="100%" alt="Angles of both links and motor torque over time for the three controllers, simulated in MuJoCo" src="docs/media/controllers-light.svg">
</picture>

These runs include encoder noise and resolution, and the table also one period of delay. Reproduce
the table with `./build/pendulum_sim --controller all`, and its last column by adding
`--elbow-zero 1`.

## Hardware

| Part | Used here |
| --- | --- |
| Motor | 5010, 360 KV (NEM TBL-5010KV360 or ReadyToSky), upper link fixed straight to it |
| Drive | ODrive 3.6 clone, assumed to be Makerbase, 24 V, firmware 0.5.1 |
| Links | Carbon tubes, 150 mm and 200 mm, 63 g and 28 g, with ball bearings at the elbow |
| Encoders | One AS5048A magnetic encoder on each joint |
| Computer | Raspberry Pi 4 or 5 with an isolated CAN board, 500 Hz loop |
| Supply | Mean Well LRS-150-24, the type found in 3D printers, with a brake resistor and a stop button that cuts the power |
| Housing | Steel box for all electronics, with the motor module on its front |

<p align="center">
  <img width="49%" alt="The rig: steel box on a baseboard, motor module at its front and two carbon links hanging" src="hardware/pictures/double-pendulum.png">
  <img width="42%" alt="The open box from above: supply, drive, computer, contactor, resistors and every cable" src="hardware/pictures/electronics-box.png">
</p>

Every part has a link in the [parts list](hardware/parts.csv). The printable parts, STEP file and
simulator models are in [hardware](hardware/README.md).

## Safety

Read [docs/safety.md](docs/safety.md) before connecting a motor. In short: the program never starts
the motor by itself, one class checks every torque before it is sent, and any fault turns the motor
off until a person clears it. The shoulder cable must not wind up, so the program counts turns and
asks a person to look at the cable before the first run. The stop button must cut the motor power
without help from software.
This is a laboratory rig, not a certified machine.

`pendulum_rig --backend odrive` moves a real motor. It refuses to start until both encoder zeros
have been measured. Follow [docs/bring-up.md](docs/bring-up.md) stage by stage.

## Guides

| To | Read |
| --- | --- |
| Follow the maths from the Lagrangian to the controllers | [docs/model.md](docs/model.md) |
| Find your way in the code | [docs/architecture.md](docs/architecture.md) |
| Know what can go wrong and what stops it | [docs/safety.md](docs/safety.md) |
| Buy the parts | [hardware/parts.csv](hardware/parts.csv) |
| Wire the rig | [docs/wiring.md](docs/wiring.md) |
| Start the real rig | [docs/bring-up.md](docs/bring-up.md) |
| See which values are guesses | [docs/assumptions.md](docs/assumptions.md) |
| Print and assemble the mechanism | [hardware/README.md](hardware/README.md) |
| Take over the project | [docs/HANDOFF.md](docs/HANDOFF.md) |

## Development

| Task | Command |
| --- | --- |
| All C++ tests | `ctest --test-dir build --output-on-failure` |
| Strict build, sanitizers | configure with `-DPENDULUM_WARNINGS_AS_ERRORS=ON`, `-DPENDULUM_SANITIZE=ON` |
| Reference documentation | install `doxygen`, configure with `-DPENDULUM_BUILD_DOCS=ON`, build `docs`, open `build/docs/html/index.html` |
| MuJoCo comparison | configure with `-DPENDULUM_MUJOCO_DIR=<folder of the mujoco Python package>`, run `./build/pendulum_mujoco` |
| Plan the swing-up again | `./build/plan_swing_up` (about ten seconds) |
| Train the network again | `./build/train_policy` (about one minute) |
| 3D model and its tests | see [hardware/README.md](hardware/README.md) |
| Pictures on this page | `./build/pendulum_mujoco runs && python tools/make_media.py runs` |

CI runs all of this except the training and the pictures, with GCC, with Clang and sanitizers, and
on 64-bit Arm. The Gazebo tests need Gazebo Harmonic and are skipped there.
