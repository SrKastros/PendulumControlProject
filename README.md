# Pendulum Control

[![CI](https://github.com/SrKastros/PendulumControlProject/actions/workflows/ci.yml/badge.svg)](https://github.com/SrKastros/PendulumControlProject/actions/workflows/ci.yml)

A small motor swings a 250 mm arm upright and balances it there. This repository holds all of it:
the 3D-printed mechanism, the physics, four controllers in C++20, the safety layer, the ODrive
driver and the operator screen.

![Two controllers bring the arm upright in MuJoCo: MPC in 0.6 s with full torque, energy swing-up in 1.4 s with 40% torque](docs/media/balance.gif)

> **Nothing here has run on a real motor yet.** Every result below comes from simulation. Several
> motor and mechanism values are assumed. They are listed in one place, with how to check each:
> [docs/assumptions.md](docs/assumptions.md).

## Try it

You need Ubuntu 24.04, or another Linux with the same packages. No hardware is involved.

```sh
sudo apt install g++ cmake ninja-build pkg-config \
    libeigen3-dev nlohmann-json3-dev libgtest-dev libcpp-httplib-dev
cmake -S . -B build -G Ninja
cmake --build build
./build/pendulum_rig
```

Open <http://localhost:8080>, wait for **Ready**, and press **Start motor**. Then push the arm, cut
the CAN cable or freeze the encoder, and watch how the rig reacts.

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/operator-screen-dark.png">
  <img width="100%" alt="Operator screen: arm angle, state, start and stop buttons, simulated faults and live charts" src="docs/media/operator-screen-light.png">
</picture>

## Status

| Part | Simulation | Real rig |
| --- | --- | --- |
| Model, controllers | Tested, and compared with MuJoCo | Not run |
| Safety layer | About 40 fault and recovery tests, for each firmware version | Not run |
| ODrive, encoder and stop button drivers | Messages tested against the protocol | Not run |
| Mechanism | Fits, clearances and masses tested in CAD, MuJoCo and Gazebo | Not built |

## The four controllers

All start with the arm hanging, on a motor that gives at most 0.10 N·m. Holding the arm level takes
0.072 N·m.

| Controller | Idea | Settles in | Good for |
| --- | --- | --- | --- |
| `pid` | Three gains from pole placement | 1.97 s | The simplest baseline |
| `mpc` | Plans 50 steps ahead within the torque limit | 0.65 s | Default choice |
| `neural` | Network of 1,184 weights trained to imitate the MPC | 0.77 s | Trying learned control |
| `swingup` | Pumps energy with 40% torque, then the MPC catches the arm | 1.35 s | Weak motors |

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="docs/media/controllers-dark.svg">
  <img width="100%" alt="Angle and torque over time for the four controllers, simulated in MuJoCo" src="docs/media/controllers-light.svg">
</picture>

The times include encoder noise and one period of delay. Reproduce them with
`./build/pendulum_sim --controller all --start 180`. The curves come from the MuJoCo runs, which
have neither. The network has no memory, so dry friction can hold it up to about 1° off upright.
The others remove that error.

## Hardware

| Part | Used here |
| --- | --- |
| Motor | ReadyToSky 5010, 360 KV, arm fixed straight to it |
| Drive | ODrive 3.6 clone, assumed to be Makerbase, 24 V, firmware 0.5.1 |
| Encoder | AS5048A magnetic encoder behind the motor; a second one on the arm is supported |
| Computer | Raspberry Pi 4 or 5 with an isolated CAN board, 500 Hz loop |
| Supply | 24 V, at least 5 A, with a brake resistor and a stop button that cuts the power |

The printable parts, STEP file and simulator models are in [hardware](hardware/README.md).

## Safety

Read [docs/safety.md](docs/safety.md) before connecting a motor. In short: the program never starts
the motor by itself, one class checks every torque before it is sent, and any fault turns the motor
off until a person clears it. The stop button must cut the motor power without help from software.
This is a laboratory rig, not a certified machine.

`pendulum_rig --backend odrive` moves a real motor. It refuses to start until the encoder zero has
been measured. Follow [docs/bring-up.md](docs/bring-up.md) stage by stage.

## Guides

| To | Read |
| --- | --- |
| Follow the maths from the Lagrangian to the controllers | [docs/model.md](docs/model.md) |
| Find your way in the code | [docs/architecture.md](docs/architecture.md) |
| Know what can go wrong and what stops it | [docs/safety.md](docs/safety.md) |
| Wire and start the real rig | [docs/bring-up.md](docs/bring-up.md) |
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
| Train the network again | `./build/train_policy` (about one minute) |
| 3D model and its tests | see [hardware/README.md](hardware/README.md) |
| Pictures on this page | `./build/pendulum_mujoco runs && python tools/make_media.py runs` |

CI runs all of this except the training and the pictures, with GCC, with Clang and sanitizers, and
on 64-bit Arm. The Gazebo tests need Gazebo Harmonic and are skipped there.
