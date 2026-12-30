#!/bin/sh
# Starts a simulator and lets the control program drive the whole tour on it, with every controller.
#
#   tools/check_link.sh pendulum-lab serve
#   tools/check_link.sh pendulum-lab serve --sim isaac
#   tools/check_link.sh simulators/gazebo/run.sh -s
#
# CONTROLLERS names the controllers to try. RIG is the program, build/pendulum_rig by default.
set -u
rig=${RIG:-$(dirname "$0")/../build/pendulum_rig}
log=$(mktemp)
"$@" >"$log" 2>&1 &
server=$!
stop() {
  kill "$server" 2>/dev/null
  wait "$server" 2>/dev/null
  rm -f "$log"
}
trap stop EXIT

ready=no
for _ in $(seq 1 60); do
  # Half a second at rest: only finds out whether the simulator answers.
  if "$rig" --backend link --controller pid --headless 0.5 >/dev/null 2>&1; then
    ready=yes
    break
  fi
  if ! kill -0 "$server" 2>/dev/null; then break; fi
  sleep 1
done
if [ $ready = no ]; then
  echo "The simulator does not answer. It said:"
  tail -n 40 "$log"
  exit 1
fi
result=0
for controller in ${CONTROLLERS:-pid mpc neural cascade rl}; do
  printf '%-8s ' "$controller"
  "$rig" --backend link --controller "$controller" --headless 14 || result=1
done
exit $result
