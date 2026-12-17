#!/usr/bin/env bash
# Source this from scripts; preserve the robot's ROS domain and middleware.
PROJECT3_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "${S100_RUNTIME_ENV:-/opt/runtime/env.bash}" ]]; then
  source "${S100_RUNTIME_ENV:-/opt/runtime/env.bash}"
elif [[ -f /opt/ros/humble/setup.bash ]]; then
  source /opt/ros/humble/setup.bash
fi
if [[ ! -f "$PROJECT3_ROOT/install/setup.bash" ]]; then
  echo "请先运行 $PROJECT3_ROOT/build.sh" >&2
  return 1
fi
source "$PROJECT3_ROOT/install/setup.bash"
