"""Starts the control program with its ROS 2 interface.

ros2 launch pendulum_ros pendulum.launch.py backend:=link controller:=external
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """Lists the options of pendulum_rig that are offered here, and the program."""
    return LaunchDescription(
        [
            DeclareLaunchArgument("backend", default_value="sim", description="sim, link or odrive"),
            DeclareLaunchArgument("controller", default_value="mpc"),
            DeclareLaunchArgument("port", default_value="8080", description="operator screen"),
            Node(
                package="pendulum_ros",
                executable="pendulum_rig",
                output="screen",
                arguments=[
                    "--ros",
                    "--backend", LaunchConfiguration("backend"),
                    "--controller", LaunchConfiguration("controller"),
                    "--port", LaunchConfiguration("port"),
                ],
            ),
        ]
    )
