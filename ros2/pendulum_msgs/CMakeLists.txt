cmake_minimum_required(VERSION 3.22)
project(pendulum_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
rosidl_generate_interfaces(
  ${PROJECT_NAME} msg/JointCommand.msg msg/RobotState.msg msg/MotionCommand.msg
  srv/SelectController.srv DEPENDENCIES std_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
