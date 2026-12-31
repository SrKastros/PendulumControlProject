#!/usr/bin/env python3
"""Example of an algorithm in its own ROS 2 node: a PID for each joint that also carries the weight.

It reads every RobotState and answers with one JointCommand. Copy it and change ``compute``.

    ros2 run pendulum_ros external_pid.py
"""

import json
from pathlib import Path

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from pendulum_msgs.msg import JointCommand, RobotState
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

PERIOD = 0.004  # [s]
BANDWIDTH = 15.0  # speed at which an error disappears [rad/s]


class Pid:
    """Torque at each link that makes it follow its reference."""

    def __init__(self) -> None:
        """Reads masses and lengths from the file that the 3D model writes."""
        share = Path(get_package_share_directory("pendulum_ros"))
        rig = json.loads((share / "plant_parameters.json").read_text(encoding="utf-8"))
        upper, lower, length = rig["upper"], rig["lower"], rig["upper_length"]
        # Link 1 also carries link 2, as if its mass sat at the elbow.
        moment = [
            upper["mass"] * upper["joint_to_com"] + lower["mass"] * length,
            lower["mass"] * lower["joint_to_com"],
        ]
        self.weight = rig["gravity"] * np.array(moment)
        self.inertia = np.array(
            [
                link["inertia_about_com"]
                + link["mass"] * link["joint_to_com"] ** 2
                + link["drive_inertia"]
                for link in (upper, lower)
            ]
        ) + np.array([lower["mass"] * length**2, 0.0])
        self.limit = rig["torque_limit"]
        self.integral = np.zeros(2)

    def compute(self, state: RobotState) -> JointCommand:
        """Returns the torques for the next period."""
        error = np.array(state.reference_position) - np.array(state.position)
        speed_error = np.array(state.reference_velocity) - np.array(state.velocity)
        if state.mode == RobotState.ACTIVE:
            self.integral += error * PERIOD
        else:
            self.integral[:] = 0.0
        # All three poles at the bandwidth.
        acceleration = (
            np.array(state.reference_acceleration)
            + 3 * BANDWIDTH * speed_error
            + 3 * BANDWIDTH**2 * error
            + BANDWIDTH**3 * self.integral
        )
        torque = self.inertia * acceleration + self.weight * np.sin(state.position)
        return JointCommand(
            mode=JointCommand.TORQUE, torque=np.clip(torque, -self.limit, self.limit)
        )


def main() -> None:
    """Answers every state with a command until the program ends."""
    rclpy.init()
    node = Node("external_pid")
    pid = Pid()
    commands = node.create_publisher(JointCommand, "/pendulum/joint_command", 1)
    node.create_subscription(
        RobotState, "/pendulum/state", lambda state: commands.publish(pid.compute(state)), 1
    )
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == "__main__":
    main()
