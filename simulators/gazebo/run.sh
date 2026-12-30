#!/bin/sh
# Starts Gazebo with the double pendulum. Then start: build/pendulum_rig --backend link
#
#   simulators/gazebo/run.sh           with a window
#   simulators/gazebo/run.sh -s        without a window
#
# PENDULUM_BUILD names the build folder if it is not build/, PENDULUM_WORLD another world.
set -eu
root=$(cd "$(dirname "$0")/../.." && pwd)
build=${PENDULUM_BUILD:-$root/build}
export GZ_SIM_RESOURCE_PATH="$root/hardware/generated/gazebo:$root/hardware/generated${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
export GZ_SIM_SYSTEM_PLUGIN_PATH="$build${GZ_SIM_SYSTEM_PLUGIN_PATH:+:$GZ_SIM_SYSTEM_PLUGIN_PATH}"
exec gz sim -r "$@" "${PENDULUM_WORLD:-$root/simulators/gazebo/worlds/pendulum.sdf}"
