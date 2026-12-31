# ROS 2

`pendulum_rig` itself speaks ROS 2. There is no second program and no second set of messages: the same controllers, safety supervisor
and drive messages run behind it, in every simulator and on the real robot. Made for ROS 2 Jazzy on Ubuntu 24.04.

```mermaid
flowchart LR
    node["Your node"] -->|JointCommand| rig["pendulum_rig<br>supervisor"] -->|RobotState| node
    rig --> drive["built in, MuJoCo, Isaac Lab,<br>Gazebo or XDrive"]
```

## Start

Install the packages of the [README](../README.md) and [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html). Then:

```sh
. /opt/ros/jazzy/setup.sh
cd ros2 && colcon build && . install/setup.sh
ros2 launch pendulum_ros pendulum.launch.py                 # backend:=link for MuJoCo, Isaac Lab or Gazebo
```

In a second terminal, after the same two setup files:

```sh
ros2 service call /pendulum/start std_srvs/srv/Trigger
ros2 topic pub --once /pendulum/motion pendulum_msgs/msg/MotionCommand "{link: 0, value: 1.57}"
ros2 topic echo /pendulum/state
```

## Topics and services

| Name | Type | Use |
| --- | --- | --- |
| `/pendulum/state` | [`RobotState`](../ros2/pendulum_msgs/msg/RobotState.msg) | Published every 4 ms |
| `/pendulum/joint_command` | [`JointCommand`](../ros2/pendulum_msgs/msg/JointCommand.msg) | Your algorithm, while `external` is selected |
| `/pendulum/motion` | [`MotionCommand`](../ros2/pendulum_msgs/msg/MotionCommand.msg) | Moves the reference of one link |
| `/pendulum/select_controller` | `SelectController` | `pid`, `mpc`, `neural`, `cascade`, `rl` or `external`, while the motors are off |
| `/pendulum/start`, `clear_fault`, `confirm_hanging` | `Trigger` | As on the operator screen. Simulation only |
| `/pendulum/stop`, `lower` | `Trigger` | As on the operator screen |

Angles, units and signs are those of the [conventions](architecture.md#conventions).

## Your own algorithm

[`external_pid.py`](../ros2/pendulum_ros/scripts/external_pid.py) is a complete example. Copy it and change `compute`:

```sh
ros2 launch pendulum_ros pendulum.launch.py controller:=external
ros2 run pendulum_ros external_pid.py
```

- Answer every `RobotState` with one `JointCommand`. Follow `reference_position`: the supervisor stops a link that is 34° away from it.
- The mode is fixed at the start: `--external-mode torque`, `velocity` or `position`.
- Send commands before you press start. After 100 ms without one, or 20 ms on the real robot, the motors stop.
- Only one node may send. A second one is ignored.

Your node works one period later than a built-in controller, so tune it a little softer. In simulation the example stays within
3.5° and the built-in MPC within 0.3°.

## On the real robot

ROS 2 messages can come from someone who does not see the robot. So there only the [operator screen](../README.md#try-it) starts the motors,
and it has to stay open. Stopping works from both. Python is not made for steady 4 ms cycles: a late command stops the motors. This has
only run in simulation.

`tools/check_ros.sh` tests all of this, with `--backend link` on another simulator.
