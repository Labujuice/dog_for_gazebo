#!/usr/bin/env bash
# Standalone Go2 (no ROS 2 / quad-sdk needed): gz-sim + gait controller.
# Usage: ./run_standalone.sh [--headless-test]
#   GUI mode: opens gz sim, drive with: gz topic -t /model/go2/cmd_vel -m gz.msgs.Twist -p 'linear: {x: 0.5}'
#   Topics: /model/go2/cmd_vel, /model/go2/posture (height m, <0 lie), /model/go2/jump (1), /model/go2/gait (0 trot, 1 walk)
set -e
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
export GZ_SIM_RESOURCE_PATH="$DIR/src/go2_sim/models${GZ_SIM_RESOURCE_PATH:+:$GZ_SIM_RESOURCE_PATH}"
PY="${GO2_PYTHON:-python3}"
MODE="${1:-}"

has_gz8() {
  "$PY" -c "import gz.transport13, gz.sim8" >/dev/null 2>&1 || return 1
  if [ "$MODE" != "--headless-test" ]; then
    command -v gz >/dev/null 2>&1 || return 1
    gz sim --version 2>/dev/null | grep -Eq 'version 8\.' || return 1
  fi
}

if ! has_gz8; then
  if [ -f /opt/ros/jazzy/setup.bash ]; then
    # shellcheck disable=SC1091
    source /opt/ros/jazzy/setup.bash
  fi
fi

if ! has_gz8; then
  echo "Error: standalone Go2 requires gz-sim 8.x and Python bindings (gz.sim8, gz.transport13)." >&2
  echo "Host Gazebo Garden 7.9 (gz.sim7 only, no gz.transport13) won't work." >&2
  echo "Run inside ROS 2 Jazzy (after 'source /opt/ros/jazzy/setup.bash') or the go2-quadruped-control:latest Docker image." >&2
  exit 1
fi

if [ "$MODE" = "--headless-test" ]; then
  exec "$PY" "$DIR/src/go2_sim/scripts/sim_test.py" all
fi

"$PY" "$DIR/src/go2_sim/scripts/gait_controller.py" &
CTL=$!
GZ=""
cleanup() {
  if [ -n "$CTL" ]; then
    kill "$CTL" 2>/dev/null || true
    wait "$CTL" 2>/dev/null || true
    CTL=""
  fi
  if [ -n "$GZ" ]; then
    kill "$GZ" 2>/dev/null || true
    wait "$GZ" 2>/dev/null || true
    GZ=""
  fi
}
trap cleanup EXIT
trap 'cleanup; exit 143' TERM
trap 'cleanup; exit 130' INT
gz sim "$DIR/src/go2_sim/worlds/standalone_world.sdf" &
GZ=$!
wait "$GZ"
