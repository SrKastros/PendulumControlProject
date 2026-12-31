#!/usr/bin/env python3
"""Drives a simulated robot through ROS 2 alone and checks the answers. Exit code 0 means good.

    ros2 launch pendulum_ros pendulum.launch.py &
    ros2 run pendulum_ros external_pid.py &
    ros2 run pendulum_ros check_ros.py
"""

import sys
import time

import rclpy
from pendulum_msgs.msg import JointCommand, MotionCommand, RobotState
from pendulum_msgs.srv import SelectController
from rclpy.node import Node
from std_srvs.srv import Trigger

ALLOWED = 0.12  # largest distance from the reference [rad]


class Check(Node):
    """Waits for what should happen."""

    def __init__(self) -> None:
        """Connects to the program."""
        super().__init__("check_ros")
        self.state = None
        self.count = 0
        self.worst = 0.0
        self.create_subscription(RobotState, "/pendulum/state", self.receive, 50)
        self.motion = self.create_publisher(MotionCommand, "/pendulum/motion", 10)

    def receive(self, state: RobotState) -> None:
        """Keeps the newest state and the largest error."""
        self.state = state
        self.count += 1
        if state.mode == RobotState.ACTIVE:
            pairs = zip(state.position, state.reference_position, strict=True)
            self.worst = max(self.worst, *(abs(a - b) for a, b in pairs))

    def wait(self, what: str, condition, seconds: float = 15.0) -> None:
        """Fails if a condition does not come true in time."""
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self.state is not None and condition(self.state):
                print(f"good: {what}")
                return
        state = self.state
        seen = f"mode {state.mode}, faults '{state.fault_names}'" if state else "no state at all"
        sys.exit(f"NOT GOOD: {what}; {seen}")

    def call(self, service: str, kind=Trigger, **fields) -> None:
        """Calls a service of the program and expects success."""
        client = self.create_client(kind, f"/pendulum/{service}")
        if not client.wait_for_service(15.0):
            sys.exit(f"NOT GOOD: no service {service}")
        answer = client.call_async(kind.Request(**fields))
        rclpy.spin_until_future_complete(self, answer, timeout_sec=5.0)
        if answer.result() is None or not answer.result().success:
            sys.exit(f"NOT GOOD: {service} was refused: {answer.result()}")

    def drive(self, controller: str) -> None:
        """Starts the motors, moves both links and stops."""
        self.worst = 0.0
        self.call("select_controller", SelectController, name=controller)
        self.wait(f"{controller} selected", lambda s: s.controller == controller)
        self.call("start")
        self.wait("motors run", lambda s: s.mode == RobotState.ACTIVE)
        for link, value in ((0, 2.0), (1, -1.0)):
            self.motion.publish(MotionCommand(link=link, value=value))
        self.wait(
            "both links arrived",
            lambda s: abs(s.position[0] - 2.0) < 0.05 and abs(s.position[1] + 1.0) < 0.05,
        )
        if self.worst > ALLOWED:
            sys.exit(f"NOT GOOD: {controller} was {self.worst:.3f} rad off")
        print(f"good: {controller} stayed within {self.worst:.3f} rad")
        self.call("lower")
        self.wait("both links down, motors off", lambda s: s.mode == RobotState.FAULT)
        self.clear()

    def clear(self) -> None:
        """Clears the fault."""
        time.sleep(0.2)
        self.call("clear_fault")
        self.wait("fault cleared", lambda s: s.mode == RobotState.DISARMED and not s.faults)


def main() -> None:
    """Runs all checks."""
    rclpy.init()
    check = Check()
    check.wait("the robot reports", lambda s: s.homed and s.mode == RobotState.DISARMED)
    if check.count_publishers("/pendulum/motion") != 1:
        sys.exit("NOT GOOD: another node sends motions")

    start, before = time.monotonic(), check.count
    while time.monotonic() < start + 1.0:
        rclpy.spin_once(check, timeout_sec=0.05)
    print(f"{check.count - before} states in one second")

    check.drive("mpc")
    check.wait("external_pid.py runs", lambda _: check.count_publishers("/pendulum/joint_command"))
    check.drive("external")

    # A second node must not get between the first one and the robot.
    intruder = check.create_publisher(JointCommand, "/pendulum/joint_command", 1)
    check.call("start")
    check.wait("motors run", lambda s: s.mode == RobotState.ACTIVE)
    end = time.monotonic() + 1.0
    while time.monotonic() < end:
        intruder.publish(JointCommand(mode=JointCommand.TORQUE, torque=[0.4, 0.4]))
        rclpy.spin_once(check, timeout_sec=0.01)
    check.wait(
        "a second sender is ignored",
        lambda s: s.mode == RobotState.ACTIVE and abs(s.position[0]) < 0.05,
        1.0,
    )
    check.call("stop")
    check.wait("stopped", lambda s: s.mode == RobotState.FAULT)


if __name__ == "__main__":
    main()
