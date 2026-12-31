#!/bin/bash
# Drives a simulated robot through ROS 2 alone: with a controller of the program, then with a node of its own.
# Build and source ros2/ first. Takes the options of pendulum_rig, such as --backend link.
set -u
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-47}
programs=$(ros2 pkg prefix pendulum_ros)/lib/pendulum_ros
log=$(mktemp)
"$programs/pendulum_rig" --ros --port 8099 "$@" >"$log" 2>&1 &
rig=$!
"$programs/external_pid.py" >>"$log" 2>&1 &
pid=$!
stop() {
  kill "$rig" "$pid" 2>/dev/null
  wait "$rig" "$pid" 2>/dev/null
}
trap stop EXIT
timeout 120 "$programs/check_ros.py"
result=$?
[ $result = 0 ] || cat "$log"
exit $result
