---
name: pendulum-cpp-repo
description: Change, test, document or audit the C++ code, the Python training package, the simulators, the operator screen, the CI or the README of this pendulum repository.
---

# Pendulum C++ repository

Read `docs/architecture.md` first. It has the folders, the control cycle and where each number lives.

## Rules that must hold

- The same `ControlLoop`, controllers and supervisor run on the simulated and the real rig. Never add a branch on "real" above the `Backend`.
- Every algorithm returns a `JointCommand`, whose modes are those of the ODrive. Every backend, simulated or real, receives it through `CanDrive` as the same CAN messages. A new simulator gets a `LinkServer`, not a driver of its own.
- Speed and position modes stay locked on real motors until `allowed_on_real_motors` in `config/drive.json` says otherwise. Never set it yourself.
- There is one command, `JointCommand`, and one state, `hw::RobotState`. Screen, log and ROS 2 are written from them. A new field also goes into `ros2/pendulum_msgs` and `apps/rig/ros_bridge.cpp`.
- ROS 2 is a part of `pendulum_rig`, never a second program. On real motors it cannot start them.
- `SafetySupervisor` decides every command. `MotorDrive::send()` is called with its decision, or with a stop. Nothing else may transmit on CAN: on firmware 0.5.1 even a request feeds the drive's watchdog.
- No allocation, lock, file or network access in the control loop. Pass data out through `RingBuffer`.
- SI units, zero hanging down, counter-clockwise positive. Convert only in the driver.
- Both links turn without end, and no cable crosses a joint. Angles keep their full turns in the state, logs and supervisor. Do not add a travel limit.
- With two motors, one fault stops both. Check limits for each joint, and the supply and brake for the sum of both.
- Torques, friction and limits are given at the links. `CanDrive` divides by the belt ratio.
- Sizes live in `hardware/cad/params.py`. Never edit files in `hardware/generated`, `hardware/analysis/results` or `hardware/electrical/cables.csv`.
- Never use `-ffast-math`: it breaks the checks for NaN.
- The operator screen shows state, faults and limits in words, never by colour alone. Stop always works and asks nothing.

## Changing the mechanism

When the design moves to other motors, links or sensors, change in this order and keep the tests passing at each step: `hardware/cad/params.py`, the equations in `docs/model.md`, the plant and its energy and MuJoCo tests, the driver and its axes, limits and fault cases, controllers, screen, then documents. Remove code and files of the old design instead of leaving both, unless the owner wants both.

## After a change

| Changed | Also do |
| --- | --- |
| Supervisor or driver | Add a case to `tests/fault_injection.cpp`. Remove the check and see that the case fails. Update the table in `docs/safety.md` |
| `hardware/cad/params.py` or `parts.py` | Every step of the table in `hardware/README.md`, then `./build/train_policy`, the tests and `./build/pendulum_mujoco` |
| Controller tuning | `./build/pendulum_sim --controller all` and `./build/pendulum_mujoco`, then update the results in `docs/model.md` and `docs/simulation.md`. After a change to the MPC, also run `./build/train_policy`: the network imitates it |
| Public header | Build the `docs` target. Undocumented items fail it. Give units as `[N m]` |
| `drive_law.cpp`, `policy_controller.cpp`, `reference_generator.cpp` | The same in `python/pendulum_lab/drive.py` or `task.py`, then `pytest python/tests`. If the observations change, also change the name of the file format and train again |
| `python/pendulum_lab` | `ruff format`, `ruff check`, `pytest python/tests` and `tools/check_link.sh pendulum-lab serve` |
| Mechanism or friction, for the policy of `rl` | `pendulum-lab train --install`, then `pendulum-lab evaluate` and `./build/pendulum_sim --controller all` |
| Gazebo plug-in | `tools/check_link.sh simulators/gazebo/run.sh -s` |
| `ros2/`, `ros_bridge.cpp` | `cd ros2 && colcon build && . install/setup.sh && ../tools/check_ros.sh` |
| Operator screen | Look at it in a browser, light and dark, wide and narrow |

## Checks

```sh
cmake -S . -B build -G Ninja -DPENDULUM_WARNINGS_AS_ERRORS=ON -DPENDULUM_BUILD_DOCS=ON
cmake --build build && ctest --test-dir build --output-on-failure -j 4
cmake --build build --target docs
git ls-files '*.cpp' '*.hpp' ':!.claude' | xargs clang-format-18 --dry-run --Werror
```

`.github/workflows/ci.yml` also runs sanitizers, `clang-tidy`, 64-bit Arm, the 3D model, the Python package and the control program on MuJoCo, Isaac Lab, Gazebo and ROS 2.

## Audit order

1. Can any path reach the motor without the supervisor?
2. Units, signs and frames at each boundary.
3. Allocation, locks, exceptions or logging in the loop.
4. Data races between loop, telemetry and server. Build with `-fsanitize=thread` and use the screen.
5. Agreement between CAD, configuration, simulators and `docs/model.md`.
6. Tests that would still pass if the code were wrong. Break a sign and see that a test fails.

Say what was run and what was only read. Never call something proven on hardware from simulation.
