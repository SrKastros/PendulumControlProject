# Architecture

The simulated and the real robot run the same controllers, safety supervisor, control loop and ODrive driver. Only the last step differs.

```mermaid
flowchart LR
    screen["Operator screen<br>ui/"] <--> server["Server and log<br>apps/rig/"] <--> loop["ControlLoop<br>250 Hz"]
    ros["ROS 2 nodes"] <--> bridge["RosBridge<br>apps/rig/"] <--> loop
    loop --> controller["Reference, observer,<br>controller"]
    controller -->|JointCommand| supervisor["SafetySupervisor<br>last word"]
    supervisor --> can["CanDrive<br>ODrive messages"]
    can --> real["SocketCanBus<br>XDrive 3.6"]
    can --> sim["SimulatedBus<br>links in C++ or MuJoCo"]
    can --> link["LinkClient<br>MuJoCo, Isaac Lab or Gazebo"]
```

| Folder | Content |
| --- | --- |
| `include/pendulum`, `src` | Model, observer, motion, controllers. No I/O except reading files |
| `.../hw` | Supervisor, control loop, ODrive driver, stop button |
| `.../sim` | Simulated ODrive, CAN cable and faults, link to other simulators, C interface for Python |
| `apps` | `pendulum_rig` runs the robot, `pendulum_sim` compares controllers, `pendulum_mujoco` checks the model, `train_policy` trains `neural` |
| `ros2` | Messages, launch file and example node; builds `pendulum_rig` with ROS 2 |
| `python` | `pendulum-lab`: trains, evaluates, exports and serves MuJoCo or Isaac Lab |
| `simulators/gazebo` | Plug-in and world |
| `ui`, `config`, `tests` | Operator screen; limits, calibration and network weights; C++ tests |
| `hardware` | 3D model, strength, wiring, ODrive setup, and the files generated from them |

## Two messages

| | Content | C++ | ROS 2 | Python |
| --- | --- | --- | --- | --- |
| **Command** | Mode, and angle, speed and torque of both links | `JointCommand` | `pendulum_msgs/JointCommand` | `JointCommand` |
| **State** | Angles, speeds, torques, reference, last command, supply, mode and faults | `hw::RobotState` | `pendulum_msgs/RobotState` | from ROS 2 |

Screen, log and ROS 2 are written from the same `RobotState`. Every simulator and the real drive receive the command as the same CAN
messages. During training, thousands of robots run at once in tensors: they use the Python `JointCommand` and a copy of the drive's
control law, which a test compares with C++.

## One cycle

Every 4 ms `ControlLoop::cycle()` reads the drive, lets the supervisor check it, updates observer, reference and controller, lets the
supervisor limit the command or stop, and sends it. It takes no locks and the controllers allocate no memory. Files and network belong to
other threads.

## Where each number lives

| Number | File |
| --- | --- |
| Sizes of every part | `hardware/cad/params.py` |
| Masses, friction, torque and speed limit | `hardware/generated/plant_parameters.json`, written by `hardware/analysis/plant.py` |
| Encoder zeros, limits, firmware, gains of the loops in the drive | `config/drive.json` |
| Time limits and tolerances of the supervisor | `include/pendulum/hw/safety_supervisor.hpp` |
| Controller tuning | `src/controllers.cpp`, `include/pendulum/controllers.hpp` |
| Limits inside the drive | `hardware/odrive/setup_odrive.py` |

## Conventions

- SI units. Zero hangs down, π is upright, counter-clockwise from the front is positive.
- State: `[link 1 angle, link 2 angle, link 1 speed, link 2 speed]`. Both angles are absolute, because motor 2 turns link 2 against the
  tower. In the code link 1 is `upper` and link 2 is `lower`.
- Torques and limits are given at the links. Only `CanDrive` converts to the motor.
- Speed and position commands stay locked on the real robot until `allowed_on_real_motors` is set, after tuning.

## Development

| Task | Command |
| --- | --- |
| C++ tests | `ctest --test-dir build --output-on-failure` |
| Strict build, sanitizers | `-DPENDULUM_WARNINGS_AS_ERRORS=ON`, `-DPENDULUM_SANITIZE=ON` |
| Reference documentation | `-DPENDULUM_BUILD_DOCS=ON`, build `docs`, open `build/docs/html/index.html` |
| MuJoCo inside the C++ programs | `-DPENDULUM_MUJOCO_DIR=<folder of the mujoco Python package>` |
| Python tests | `pip install -e "python[mujoco,test]"`, then `pytest python/tests` |
| Whole program on a simulator | `tools/check_link.sh pendulum-lab serve` |
| Film and charts | `./build/pendulum_mujoco runs && python tools/make_media.py runs` |

To add a controller or a simulator, see [simulation.md](simulation.md#try-your-own-algorithm). For another drive or stop button, implement
`MotorDrive` or `EstopContact` and create it in `apps/rig/backend.cpp`.
