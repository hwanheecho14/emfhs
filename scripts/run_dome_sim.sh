#!/usr/bin/env bash
set -e

# Clean up any leftover Gazebo processes to prevent port 11345 bind error
killall -9 gzserver gzclient 2>/dev/null || true
sleep 0.5

source /opt/ros/humble/setup.bash

# Auto-detect ROS 2 workspace install/setup.bash regardless of username or workspace folder name
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS_SETUP=""
for cand in \
  "$SCRIPT_DIR/../../../install/setup.bash" \
  "$SCRIPT_DIR/../../../../setup.bash" \
  "$HOME/ROS2_WS/install/setup.bash" \
  "$HOME/ros2_ws/install/setup.bash"; do
  if [ -f "$cand" ]; then
    WS_SETUP="$cand"
    break
  fi
done

if [ -z "$WS_SETUP" ]; then
  echo "[ERROR] install/setup.bash not found! Run 'colcon build --packages-select drone_intercept_sim' first." >&2
  exit 1
fi

source "$WS_SETUP"
export DISPLAY="${DISPLAY:-:0}"
exec ros2 launch drone_intercept_sim dome_defense.launch.py "$@"
