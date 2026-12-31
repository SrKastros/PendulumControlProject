# Builds the programs of this repository with their ROS 2 interface:
#
#   cd ros2 && colcon build && . install/setup.sh
#   ros2 launch pendulum_ros pendulum.launch.py
cmake_minimum_required(VERSION 3.22)
project(pendulum_ros)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
find_package(ament_cmake REQUIRED)
set(PENDULUM_BUILD_ROS ON)
add_subdirectory(../.. pendulum)

install(TARGETS pendulum_rig DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/external_pid.py scripts/check_ros.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES ../../hardware/generated/plant_parameters.json DESTINATION share/${PROJECT_NAME})
ament_package()
