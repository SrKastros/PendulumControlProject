# Simulate and train

All simulators take the same commands as the ODrive, so an algorithm that you try here can go to the robot without a change.
En español: [es/simular.md](es/simular.md).

| Simulator | Use it for |
| --- | --- |
| Built in | The operator screen and quick comparisons |
| MuJoCo | Training on a computer without GPU |
| Isaac Lab | Training with thousands of robots on an NVIDIA GPU |
| Gazebo | A world with other models and sensors |

[ROS 2](ros2.md) works with all of them.

## One command for everything

A controller returns one `JointCommand` every 4 ms, for both links, in SI units at the links. Its mode has the same number and
the same meaning as `control_mode` in the ODrive:

| Mode | The drive follows | Also used | CAN message of the ODrive |
| --- | --- | --- | --- |
| `torque`, 1 | `torque` | | `0x00E` Set_Input_Torque |
| `velocity`, 2 | `velocity` | `torque` is added | `0x00D` Set_Input_Vel |
| `position`, 3 | `position` | `velocity` and `torque` are added | `0x00C` Set_Input_Pos |

`CanDrive` writes these messages, and in a simulation a simulated ODrive reads them. So supervisor, driver, messages and drive loops are
those of the real robot.

```mermaid
flowchart LR
    controller["Controller"] -->|JointCommand| supervisor["SafetySupervisor"] --> can["CanDrive"]
    can -->|CAN messages| odrive["XDrive 3.6<br>real motors"]
    can -->|"the same CAN messages"| model["OdriveModel"]
    model -->|torque at the links| physics["built in, MuJoCo,<br>Gazebo or Isaac Lab"]
```

On the real robot only `torque` is allowed until someone has tuned the loops inside the drive.

## Install

Build the C++ project as the [README](../README.md) shows. Then, with Python 3.12, in one environment per simulator, because
Isaac Lab brings its own MuJoCo and RSL-RL:

```sh
pip install -e 'python[mujoco]'                          # MuJoCo, needs no GPU
```

```sh
pip install uv                                           # Isaac Lab 3.1, in another environment
uv pip install --prerelease allow -e 'python[isaac]'
```

Isaac Lab runs here without Isaac Sim, on the Newton engine with the MuJoCo-Warp solver, its default. For training you want an
NVIDIA GPU; the [installation guide](https://isaac-sim.github.io/IsaacLab/main/source/setup/installation/index.html) names the
driver. For PhysX, install Isaac Sim as that guide says.

For Gazebo install [Harmonic or Jetty](https://gazebosim.org/docs/latest/install/) and build its plug-in:

```sh
cmake -S . -B build -G Ninja -DPENDULUM_BUILD_GAZEBO=ON && cmake --build build
```

## Run the robot in a simulator

Start one simulator:

```sh
pendulum-lab serve --view                # MuJoCo
pendulum-lab serve --sim isaac           # Isaac Lab
simulators/gazebo/run.sh                 # Gazebo; -s without a window
```

Then, in a second terminal, the same program that moves the real robot:

```sh
./build/pendulum_rig --backend link
```

Open <http://localhost:8080>. With `--headless 14` it drives a tour without the screen and says how well the links followed.
`tools/check_link.sh pendulum-lab serve` does that with every controller.

Both programs wait for each other in every period, so the result does not depend on the speed of the computer. If you start
MuJoCo inside the program instead, with `--backend mujoco`, the simulated faults of the operator screen work too.

## Train a policy

```sh
pendulum-lab train                                       # MuJoCo
pendulum-lab train --sim isaac --device cuda:0 --robots 4096
```

The folder `logs` receives the checkpoints, the curves for `tensorboard --logdir logs` and `policy.json`. With `--install`, that file
becomes `config/policy_rl.json`, which the controller `rl` loads. Check it before you use it:

```sh
pendulum-lab evaluate                                    # many different robots, unseen goals
pendulum-lab evaluate --sim isaac --device cuda:0        # in the simulator that did not train it
./build/pendulum_sim --controller all                    # against the other controllers
./build/pendulum_mujoco
```

Isaac Lab's own command works as well:

```sh
isaaclab train --rl_library rsl_rl --task Pendulum-Tracking-Direct \
    --external_callback pendulum_lab.isaac_env.register
pendulum-lab export logs/rsl_rl/pendulum_tracking/RUN/model_399.pt
```

### The task

Both links follow the smooth motion of `ReferenceGenerator`. New goals arrive every 0.5 to 3.5 s: an angle, or a speed without
end. An episode lasts 10 s, or ends when a link is 34° off or faster than 16 rad/s.

| | What | Where |
| --- | --- | --- |
| Observation | 16 numbers, from the same state observer as in the C++ program: errors of angle and speed, sine and cosine of both angles, speed and acceleration of the goal, integral of the error, last action | `task.py`, `policy_controller.cpp` |
| Action | Two numbers from -1 to 1. They become torque, speed or angle of a `JointCommand`, as `--mode` says | same |
| Reward | Less angle and speed error, a bonus below 1°, a cost for changing the action that grows during the training | `Rewards` in `task.py` |
| Critic | Sees also the true state and everything random, only during training | `task.py` |
| Algorithm | PPO of [RSL-RL](https://github.com/leggedrobotics/rsl_rl), network of 64 and 64 neurons | `train.py` |

Every robot differs from the model, so that the policy does not depend on numbers nobody has measured yet:

| Quantity | Range |
| --- | --- |
| Mass and inertia of each link | 0.85 to 1.15 times |
| Friction | 0.4 to 2 times |
| Torque of each motor | 0.9 to 1.1 times |
| Delay of a command | 0 to 6 ms |
| Outside torque | up to 0.03 and 0.01 N·m |
| Error of each zero | up to 0.3° |

Belt stretch, cogging and heat are not simulated. Measure friction, masses and the torque constant on the finished robot and
centre these ranges on them before a policy trained here moves a motor.

## Try your own algorithm

| You want to | Do this |
| --- | --- |
| Learn how each of them works | The [course](../curso/README.md), in Spanish: eight lessons with a demo each |
| Try an idea in a few lines of Python | `pendulum_lab.bench.Bench().run(law)`: one robot in MuJoCo with the drive and observer of the C++ library |
| Write a controller in C++ | Derive from `Controller`, or from `FeedbackLaw` if it only corrects errors, and add its name to `src/controllers.cpp`. Every simulator and the operator screen then offer it |
| Write it as a ROS 2 node, in any language | [ros2.md](ros2.md) |
| Train with another library | `MujocoEnv` steps thousands of robots with tensors. `gym.make("PendulumTracking-v0")` after `import pendulum_lab.gym_env` is one robot for Gymnasium |
| Use a C++ controller from Python | `pendulum_lab.link.Controller("mpc")` |
| Load a network that you trained elsewhere | Write a `Policy` with `policy.save()`. It takes any number of dense layers with `elu`, `tanh` or `relu` |
| Connect another simulator | Use `LinkServer` in C++, or `pendulum_lab.link.Server` in Python. `serve.py` is an example of a few lines |

## Results

The masses, sizes and friction of all simulators come from the 3D model through `hardware/analysis/plant.py`. MuJoCo and the equations
agree within 1 % in acceleration and 0.2° in motion.

Largest error of either link on a tour of 14 s: up, folded, level, turning in opposite ways, and down. The whole program ran, with its
safety layer and noisy encoders:

| Controller | MuJoCo | Isaac Lab | Gazebo |
| --- | --- | --- | --- |
| `pid` | 0.24° | 0.18° | 0.19° |
| `mpc` | 0.34° | 0.25° | 0.26° |
| `neural` | 0.35° | 0.28° | 0.27° |
| `cascade` | 0.30° | 0.30° | 0.30° |
| `rl` | 0.51° | 0.51° | 0.51° |

<picture>
  <source media="(prefers-color-scheme: dark)" srcset="media/controllers-dark.svg">
  <img width="100%" alt="Angles of both links and torques over time for every controller, simulated in MuJoCo" src="media/controllers-light.svg">
</picture>

`config/policy_rl.json` learned in MuJoCo in about 11 minutes on four processor cores. On random robots half of its errors stay below 0.2°
and 99 % below 0.9°.

**Its torque is as quiet as that of the MPC:** from one period to the next it changes by 6.5 and 2.3 mN·m, against 13.2 and 2.2. The
policy before it changed by 22.7 and 21.9. Two things made the difference: the cost `Rewards.quiet` grows during the training, and the
random part of the actions keeps a minimum, or the policy stops learning. The price is a larger error on a heavier robot. Raise
`Rewards.quiet` if a motor hums, and lower it if the links lag.

Not tried: a GPU, PhysX, and Isaac Sim. Gazebo was run without its window.
