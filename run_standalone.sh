#!/usr/bin/env bash
# Standalone Go2 (no ROS 2 / quad-sdk needed): gz-sim + gait controller.
# Usage: ./run_standalone.sh [--headless-test]
#   GUI mode: opens gz sim, drive with: gz topic -t /model/go2/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.5}'
#   Topics: /model/go2/cmd_vel, /model/go2/posture (height m, <0 lie), /model/go2/jump (1), /model/go2/gait (0 trot, 1 walk)
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GZ_SIM_RESOURCE_PATH="$DIR/src/go2_sim/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
PY="${GO2_PYTHON:-python3}"
if [ "$1" = "--headless-test" ]; then
  exec "$PY" "$DIR/src/go2_sim/scripts/sim_test.py" all
fi
"$PY" "$DIR/src/go2_sim/scripts/gait_controller.py" &
CTL=$!
trap 'kill $CTL 2>/dev/null || true' EXIT
gz sim "$DIR/src/go2_sim/worlds/standalone_world.sdf"
